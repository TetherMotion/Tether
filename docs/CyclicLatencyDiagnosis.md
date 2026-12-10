# Diagnosing cyclic realtime latency and jitter

When a cyclic PDO exchange misbehaves at kilohertz rates, the decisive
question is always:

> Was the cyclic thread late, or was the packet late?

This document describes how to measure and separate the two, what causes
each, and how to mitigate.  Tether ships several complementary
instruments for this:

- **Cyclic executive stats** (`Master::getCyclicLoopStats()`,
  `Master::cyclicHealth()`) — always-on counters: wake overshoot, cycle
  work time, missed deadlines, wire loss, WKC errors, RTT min/avg/max.
  First stop for any investigation; zero cost.
- **RT latency histograms** (`Master::rtHistograms()`, opt-in) — the two
  full distributions described below, separating thread scheduling from
  the packet pipeline.  The main subject of this document because they
  capture the *shape* of rare events that counters only count.
- **The jitter report** in the examples and the wire-RTT probe at loop
  start — coarse but immediate.

The histograms are allocation-free and lock-free nanosecond distributions
instrumenting the cyclic fast path (`Master::startCyclicLoop`).
Recording is strictly opt-in.  When disabled, every instrumented site costs
exactly one atomic load; there is no allocation, no locking, and no
system-call interaction on the realtime thread in either state.

## The two measurements

### `tx_thread_jitter` — cyclic-thread wake lateness

Recorded once per cycle in `CyclicExecutive`: the time between the
cycle's absolute deadline and the moment the cyclic thread actually woke
(`woke − deadline`, clamped to 1 ns for on-time/early wakes so the sample
count tracks the cycle count).

This is the **scheduling** component of TX timing jitter.  Everything the
thread does afterwards — including the wire send — inherits this offset.
A healthy hard-isolated setup shows a tight distribution with a p99 in the
low tens of µs and no tail beyond ~100 µs.

### `tx_to_rx_delay` — same-packet TX→RX round trip

Recorded per in-generation cyclic LRW datagram in
`LogicalAddressManager::cyclicCollect()`: the time from the cycle's send
to the kernel RX timestamp of the matching reply.

Because EtherCAT slaves forward frames in dedicated hardware (sub-µs per
slave), this round trip is dominated by the **host side**:

```
send() syscall → kernel TX path → NIC queue → wire
    → slaves forward in hardware (negligible) →
    wire → NIC RX → kernel IRQ/softirq → kernel RX timestamp
```

It is an *imperfect* proxy: it does not include userspace RX-thread
scheduling past the kernel stamp, and it is measured from the cycle send
point rather than the exact per-frame TX instant (multi-slice images share
one send timestamp).  But it cleanly separates "the packet pipeline was
slow" from "the thread was late", which is the diagnostically decisive
split.

### Reading the combination

| `tx_thread_jitter` | `tx_to_rx_delay` | Diagnosis |
|---|---|---|
| heavy tail | low | Scheduling/wake latency — CPU isolation, RT throttle, page faults.  The wire/NIC is innocent. |
| low | heavy tail | Kernel TX/NIC/IRQ-RX path — driver, USB bus, softirq starvation, coalescing.  Thread scheduling is innocent. |
| heavy tail | heavy tail | Systemic host stall — memory reclaim, driver-level block, whole-CPU preemption, thermal throttling. |
| no tail, but high *baseline* | high baseline, low spread | Constant high latency, not jitter — power management (EEE, USB autosuspend), coalescing, or a structurally slow link (see below). |

`tools/plot_rt_histograms.py` prints exactly this comparison automatically.

## API usage

```cpp
#include "tether/ethercat/Master.hpp"

// Enable before starting the loop (recording site is one atomic load
// when disabled, so enabling first costs nothing measurable).
master.rtHistograms().reset();
master.rtHistograms().setEnabled(true);

master.startCyclicLoop(cfg);
// ... cyclic operation ...
master.stopCyclicLoop();

master.rtHistograms().setEnabled(false);
if (!master.rtHistograms().writeCsv("rt_histograms.csv")) {
    // errno is preserved across writeCsv — log strerror(errno);
    // typical causes: unwritable working directory.
}
```

`RtHistogram` is log2-scaled with 1 ns resolution: bucket *b* covers
`[2^(b+4), 2^(b+5))` ns, plus under/overflow buckets.  `snapshot()` is
thread-safe for reading while recording (approximate under concurrency —
fine for statistics); `reset()` restarts accumulation.  Percentile and
min/mean/max accessors are available on the snapshot for programmatic
evaluation without CSV export.

### CSV format

Long format, one row per non-empty bucket, plus a `_summary` row per
metric carrying count/mean/min/max/p50/p90/p99/p99.9:

```
metric,bucket_index,bucket_lower_ns,bucket_upper_ns,count
tx_thread_jitter,9,8192,16384,2441
tx_thread_jitter_summary,,,,10000;mean_ns=...
```

### CLI in the ESC211 examples

All `tether_minimal_example_*` binaries support:

```
--rt-histograms              enable recording
--histogram-out PATH         CSV output (default rt_histograms.csv)
```

### Visualization

```
python3 tools/plot_rt_histograms.py rt_histograms.csv [--out plot.png]
python3 tools/plot_rt_histograms.py baseline.csv stress.csv \
    --labels baseline stressng --out compare.png
```

Log-log histograms with threshold markers (1 µs – 50 ms), percentiles,
tail shares at 100 µs/1 ms/10 ms/50 ms, and the automatic two-metric
diagnosis table above.

## What causes what — and how to mitigate

### `tx_thread_jitter` heavy tail (wake lateness)

| Cause | Signature | Mitigation |
|---|---|---|
| CPU not actually isolated | jitter scales with system load | verify `/sys/devices/system/cpu/isolated`, use `--cpu-isolation`, check `cyclic_exec: sched_class=Auto → ...` log line |
| RT throttling | rare ~50 ms quantized stalls | isolated CPU makes this moot; otherwise `kernel.sched_rt_runtime_us = -1` (with caution) |
| Other FIFO threads on the same core | periodic contention pattern | give the cyclic thread its own core; move RX-poll/motion threads elsewhere |
| Page faults (no memory locking) | stalls correlate with I/O or memory pressure | `CyclicLoopConfig::lowLatency()` locks the process image; avoid allocation/string formatting in cyclic callbacks |
| Kernel in `preempt=voluntary`/`lazy` mode | uniformly elevated baseline + tail | `echo full \| sudo tee /sys/kernel/debug/sched/preempt`, or boot with `preempt=full`; PREEMPT_RT for hard guarantees |

### `tx_to_rx_delay` heavy tail (packet pipeline lateness)

| Cause | Signature | Mitigation |
|---|---|---|
| NIC IRQ/softirq on a stressed housekeeping core | tail grows under CPU stress | IRQ affinity steering (`--cpu-isolation` does this), or isolate the IRQ core |
| USB Ethernet adapter | high baseline (hundreds of µs) + ms-scale outliers | use native Ethernet; check USB bus sharing (SSDs!); disable USB autosuspend |
| RX interrupt coalescing | quantized delays at fixed µs steps | `ethtool -C eth0 adaptive-rx off rx-usecs 0` |
| EEE (Energy Efficient Ethernet) | latency after idle gaps | `ethtool --set-eee eth0 eee off` |

### Constant high latency (elevated baseline, no tail)

A uniformly high `tx_to_rx_delay` baseline is *not* jitter — it is a
structural link property.  Typical examples: a USB NIC adding a fixed
few-hundred-µs transfer cost, or power management adding wake latency to
the first frames after idle.  The cyclic loop measures the wire RTT at
startup and refuses to run when it cannot fit the RX budget
(`rx_budget_ns`, default 80% of the cycle):

```
cyclic loop: RX budget 800000 ns cannot cover measured wire RTT
2266000 ns + headroom within a 1000 us cycle
```

A cold-link measurement can be dominated by power-management wake latency
rather than the true steady-state RTT — disable EEE/USB autosuspend and
remeasure before concluding the link is too slow.  A healthy direct
EtherCAT link costs tens of µs even through many slaves (hardware
forwarding).  If the steady-state RTT genuinely exceeds the budget,
either raise the cycle period (`lowLatency(2000)` for 500 Hz) or fix the
physical path — no tuning of the host can make a 2.2 ms round trip fit a
1 ms cycle.

### Interaction effects worth knowing

- **Legacy path contamination**: any steady-state use of the legacy
  router-based exchange (`exchangeAll()`, `dc().start()`,
  `startRealtimeMotionControlLoop()`) adds a second LRW stream with 10 ms
  waiter timeouts and poll-thread coupling.  The cyclic fast path exists
  to eliminate exactly this; check that steady-state datagrams use
  fastpath indices (`0x9C..0xFF`) if you suspect fallback.
- **Thermal throttling** (Raspberry Pi): sustained load downclocks all
  cores including isolated ones.  `vcgencmd get_throttled` before/after
  a run.
- **Memory pressure**: direct reclaim can stall any thread in the
  process, isolated or not.  `mlockall` (in `lowLatency`) covers paging,
  not reclaim — keep the cyclic callback allocation-free.

## Recording overhead

Disabled: one atomic load per recording site per cycle (two sites).
Enabled: one additional atomic increment per record — a few nanoseconds.
Neither state allocates, locks, or syscalls on the cyclic thread.
Export/reset/snapshot run on non-realtime threads only.
