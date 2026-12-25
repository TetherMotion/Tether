# Reducing Cyclic Jitter — a practical guide

This is the operator's companion to
[CyclicRealtimeTransport](CyclicRealtimeTransport.md).  That document explains
*how* the cyclic datapath is built; this one tells you **what to actually do**
when `max_jitter_us` or `missed_deadlines` are too high.

The loop budget is absolute: at 1 kHz you have 1000 µs per cycle, at 4 kHz
250 µs.  Jitter comes from exactly three places — **waking up late**
(scheduler/kernel), **working too long** (your code inside the cycle), and
**waiting on the wire too long** (NIC/driver/network).  The steps below are
ordered cheapest-first and map onto those three sources.  Do them in order;
each step only pays off if the earlier ones hold.

Every mitigation in Tether is **best-effort and loud**: a failed capability
probe, mlock, SCHED_FIFO or CPU claim logs a warning and the loop runs on
degraded.  The first debugging instrument is therefore *your own startup
log* — read it before tuning anything else.

---

## Step 0 — Measure before you tune

You cannot tell "wakes up late" from "wire is slow" without numbers.  Two
tools give them to you: the built-in statistics, and standalone benchmarks
that don't involve your application at all.

### Standalone measurement (no slaves needed)

```bash
cmake --build build --target realtime_diagnostics -j8
sudo ./build/bin/realtime_diagnostics -i eth0
```

This sweeps loop frequency × SCHED_FIFO priority × CPU affinity and prints
per-row cycle jitter (mean/max/stddev), `sendto()` latency and CPU% — the
OS/NIC floor your application can never beat.  Add `--slave N` for real
round-trip TX→RX timing against a real slave at position N.

For an application-independent baseline of *pure scheduler* jitter, use
`cyclictest` (rt-tests package):

```bash
# 250 µs period on CPU 3, FIFO 80, ~25 s — approximates a 4 kHz cycle
sudo cyclictest -m -p80 -a 3 -t1 -i 250 -l 100000
```

If cyclictest already shows excursions >> 50 µs, no amount of application
tuning will fix them — skip to Steps 3–4 (kernel, isolation, NIC).

### The loop's own counters

While `startCyclicLoop` runs, snapshot three views:

```cpp
auto es = master.getCyclicLoopStats();   // CyclicExecutive::Stats
auto h  = master.cyclicHealth();         // protocol/wire health
auto* ch = master.cyclicChannel();       // ICyclicChannel* (may be null)
```

| Field | Measures | Bad when |
|---|---|---|
| `es.jitter.max_jitter_us`, `avg_jitter_us` | wake-time deviation from the nominal period | ≫ a few µs on isolated cores, ≫ 50 µs on shared ones |
| `es.missed_deadlines` | cycles that started *after* their deadline | > 0 in steady state |
| `es.max_cycle_work_us` | longest single-cycle work burst | anywhere near `cycle_period_us` |
| `es.max_wake_overshoot_ns`, `avg_wake_overshoot_ns` | how late each tick's wake arrived vs its deadline — the sleep path's own jitter, separate from work and wire | ≫ a few µs with HybridSpin on an isolated core; tens-of-µs+ with Nanosleep under contention — that's expected, not a bug |
| `es.jitter.warning_count` / `critical_count` | threshold crossings (`JitterConfig`: warn = period/2, crit = 2×period) | any persistent growth |
| `h.rtt_us_min/avg/max` | wire round-trip (send → kernel RX stamp) | `rtt_us_max` ≫ `rtt_us_min`, or avg near `rx_budget_ns` |
| `h.wire_loss` | datagrams not back before the cycle deadline | > 0 |
| `h.stale_responses` | replies that arrived *late* (after deadline) | rising — splits "late" from "lost" |
| `h.rx_bank_drops` / `h.kernel_rx_drops` | local RX starvation (socket bank held / kernel tp_drops) | > 0 |
| `h.slices_stuck_stale` | slices whose RTT exceeds a whole period | > 0 |
| `ch->txDeferred()` | TX ring kicks deferred (frame left late) | > 0 at cyclic rates |
| `ch->backendName()` / `zeroCopy()` | which datapath you actually got | `nullptr` channel or `SocketIO` when you expected `PacketRing` |

`CyclicHealth::describe()` formats the whole thing for logs.
`master.cyclicChannel()` also confirms which backend you ended up on —
`Auto` mode falls back ring → socket → software and *logs it*, but checking
`backendName()` is how you know for sure.

### Read the kernel before the loop

```cpp
auto info = Tether::Platform::detectRealtimeKernel();
// info.is_realtime        → PREEMPT_RT
// info.is_low_latency     → full preempt or RT
// info.active_preempt_mode→ "full"/"lazy"/"voluntary"/"none"
```

or hard-fail at startup with
`ensureRealtimeKernelOrExit(RealtimeRequirement::HardRealtime)` if your
deployment demands RT.  Everything the cyclic thread does is bounded by what
the kernel underneath it can preempt — check this first so "the kernel can't
do it" doesn't masquerade as an application bug.

---

## Step 1 — Get the privileges right

Almost every mitigation needs a capability.  A missing one never fails the
loop — it logs a warning and silently *keeps* the jitter you were trying to
remove.

| Capability | Unlocks |
|---|---|
| `CAP_NET_RAW` | AF_PACKET sockets — the whole cyclic channel (ring + socket backends), BPF demux |
| `CAP_SYS_NICE` | `SCHED_FIFO`, CPU affinity pinning |
| `CAP_IPC_LOCK` (or `RLIMIT_MEMLOCK`) | `mlockall`/`mlock` — page-fault elimination |
| `CAP_NET_ADMIN` | disabling EEE (`nicDisableEee`), veth, some ethtool writes |
| cgroupfs and `/proc/irq` write access — normally root or `CAP_DAC_OVERRIDE` | `cpu_isolation.create_cpuset` (cgroup **v2** isolated partition, legacy v1 fallback) and successful automatic `steer_irqs` (/proc/irq rewriting). `CAP_SYS_ADMIN` alone does **not** bypass the root-owned cgroupfs/proc file permissions on typical systems |

Ways to grant them, in order of preference for production:

```bash
# 1. systemd unit — the clean deployment answer
[Service]
AmbientCapabilities=CAP_NET_RAW CAP_SYS_NICE CAP_IPC_LOCK CAP_NET_ADMIN
CapabilityBoundingSet=CAP_NET_RAW CAP_SYS_NICE CAP_IPC_LOCK CAP_NET_ADMIN
LimitMEMLOCK=infinity
ExecStart=/usr/local/bin/your_app
# Add CAP_DAC_OVERRIDE to both capability lists only when runtime cpuset
# creation / IRQ steering is required; it bypasses filesystem permissions.

# 2. File capabilities — no root shell needed
sudo setcap 'cap_net_raw,cap_sys_nice,cap_ipc_lock,cap_net_admin=+ep' ./your_app
# For hard runtime CPU isolation add cap_dac_override to the list.

# 3. runec — dev convenience (setuid helpers keeping your uid)
runec ./your_app                  # NET_RAW+NET_ADMIN+SYS_NICE only
runec-cpuisolate ./your_app       # same + CAP_DAC_OVERRIDE for cpuset/IRQ writes

# 4. sudo — simplest, widest blast radius
sudo ./your_app
```

`create_cpuset` and effective IRQ steering need write access to root-owned
cgroupfs and `/proc/irq` control files — normally root or `CAP_DAC_OVERRIDE`.
`runec-cpuisolate` is the separate runec variant for exactly this development
use case (`make cpuisolate && sudo make install-cpuisolate` in the runec
source tree).  IRQ steering is automatic by default but strictly best-effort:
under plain `runec` or a capability set lacking `CAP_DAC_OVERRIDE` it only
emits a warning and never fails the claim or loop.  `create_cpuset` likewise
degrades to affinity-only with a warning, which is still better than nothing.

There are two transparent launch modes:

```bash
# Direct mode — smallest operational footprint.
runec-cpuisolate ./your_app

# Brokered high-security mode — the application does not carry DAC override.
runec-cpuisolate tether-cpuisolate-wrapper -- ./your_app
```

In direct mode Tether cannot remove `CAP_DAC_OVERRIDE` permanently because
final release must restore `/proc/irq` masks, migrate the process back, and
remove root-level cgroup directories.  It instead removes the capability from
the effective, inheritable, and ambient sets on threads entering CpuIsolation
outside scoped setup/adoption/release/IRQ operations while keeping it permitted for teardown.  This reduces accidental
or casual misuse and prevents ordinary child execs from inheriting it, but it
is not a security boundary: the same process can legally re-enable a
permitted capability.

`tether-cpuisolate-wrapper` is the security-separated mode.  The small parent
broker pre-creates the cgroup-v2 pair and keeps `CAP_DAC_OVERRIDE`; the real
application is executed without that capability in its effective, permitted,
inheritable, or ambient sets and with `no_new_privs=1`, so executing a
setuid/capability-enabled helper later cannot reacquire it.  The broker
services only Tether's narrow operations: entering/restoring the housekeeping
cgroup, adopting validated RT thread IDs into the isolated partition,
releasing the partition, and steering/restoring IRQ affinities (rejecting IRQ
masks that overlap the isolated cpuset).  It passes `CAP_NET_RAW`,
`CAP_NET_ADMIN`, and `CAP_SYS_NICE` by default; use `--no-net-raw`,
`--no-net-admin`, or `--no-sys-nice` to narrow those independently.  The
broker parent keeps the target's capability set in its own permitted set
because kernel cpuset migration performs target-security checks, but enables
those capabilities only around brokered operations.  Because the broker
outlives the application, it also restores IRQ masks and removes the cgroup
pair even when the application dies with `SIGKILL`.  Wrapper mode currently
provides the cgroup-v2 backend; strict legacy v1 mode still requires direct
privileges.  It is privilege separation for DAC-sensitive host files, not a
complete sandbox of the same-user application.

---

## Step 2 — Turn on the application-side knobs

No OS changes required; this is pure `CyclicLoopConfig`.  Start from the
preset, then push further:

```cpp
auto cfg = EtherCAT::CyclicLoopConfig::lowLatency(1000);  // Split + CPU isolation
// lowLatency() deliberately stays conservative — for a tuned deployment:

cfg.wire_mode  = CyclicWireMode::Auto;        // ring → socket → software
cfg.image_mode = ImageMode::DoubleBuffered;   // see trade-offs below
cfg.exchange_placement = ExchangePlacement::Split;

// Wake path — the defaults ARE the shared-CPU profile: Nanosleep +
// sched_class=Auto (Deadline on shared CPUs).  Busy-waiting only pays
// off on a CPU that is genuinely yours:
//   cfg.exec.sleep_mode     = CyclicExecutive::SleepMode::HybridSpin;
//   cfg.exec.spin_window_us = 50;         // ISOLATED CPU ONLY — see below
cfg.exec.dl_auto_measure = true;              // CBS runtime = P99_work × 2
cfg.exec.priority        = 80;                // used by the FIFO fallback

// CPU claiming (runtime isolation without reboot)
cfg.cpu_isolation.enabled      = true;
cfg.cpu_isolation.cyclic_cpu   = -1;          // auto: prefer isolated, skip CPU0
cfg.cpu_isolation.create_cpuset = true;       // root/CAP_DAC_OVERRIDE: cgroup v2 isolated cpuset (v1 fallback)
cfg.cpu_isolation.isolate_siblings = true;    // opt-in: reserve the whole SMT core
cfg.cpu_isolation.steer_irqs    = true;       // default: best-effort IRQ steering

// RX latency — busy-poll inside the deadline instead of sleeping.
// ISOLATED CPU ONLY: every spin ns is charged against the
// SCHED_DEADLINE runtime Auto picks on shared CPUs.
//   cfg.rx_spin_ns   = 30'000;   // ring memory-poll
//   cfg.slot_spin_ns = 10'000;   // deposit-seq spin before ppoll

// Memory — defaults already lock image/slots and prefault the stack
cfg.memory_lock.lock_all_process = true;      // optional: whole-process mlockall

master.startCyclicLoop(cfg);
```

On a shared CPU (`isolcpus=` absent, cpuset claim failed), every
busy-wait knob should stay at its default **0/Nanosleep**: a spinning RT
thread can itself be preempted, so it burns CPU for protection that
evaporates exactly when load appears — and under `SCHED_DEADLINE` (what
Auto resolves to there) each spin ns is charged against the thread's own
CBS runtime.  The startup log tells you which side Auto picked; the
exec also warns when Deadline and a nonzero spin budget collide.

The knobs, what they cost, and when to use them:

| Knob | Effect | Cost / caveat |
|---|---|---|
| `wire_mode = Auto` | kernel PACKET_MMAP ring = zero-copy RX, kernel timestamps | needs `CAP_NET_RAW`; verify `backendName()` |
| `image_mode` | Buffered → DoubleBuffered → Triple → Direct/Rotating: fewer copies, stronger writer contract | Rotating = zero copies but *full-refresh every cycle* and needs a channel; Direct can tear unaligned >4 B fields; DoubleBuffered is the safe default for partial writers |
| `exchange_placement = Split` | send in Exchange phase, collect in PostExchange — wire RTT overlaps your in-between phases | inputs are one phase older for in-loop readers; use `Atomic` if your motion callback needs *this* cycle's inputs |
| `SplitLate` | collect in Diagnostics — maximum overlap | only for external motion sources; in-loop readers always see previous-cycle inputs |
| `sleep_mode = HybridSpin` | sleep to `spin_window_us` before the tick, then busy-poll | **isolated CPUs only**: on a contended CPU the spin itself gets preempted (pays the cost, loses the benefit); under SCHED_DEADLINE the tail is folded into the CBS budget — the exec warns |
| `sched_class = Auto` (default) | FIFO when the cyclic CPU is hard-isolated (`isolcpus=`, an isolated cgroup2 partition, or a cpuset created by `create_cpuset`), Deadline otherwise — FIFO on a shared CPU is exposed to `sched_rt_runtime_us` throttling (~50 ms dequeues) | verify the `sched_class=Auto → …` startup log; force either side with `Fifo`/`Deadline` |
| `sched_class = Deadline` | SCHED_DEADLINE CBS: guaranteed runtime per period on a *vanilla* kernel; a runaway RT thread gets throttled, not the system | needs `CONFIG_SCHED_DEADLINE`; runtime≈period fails admission (`EBUSY`) → falls back to FIFO |
| `dl_auto_measure` | measures P99 work duration for `dl_measure_cycles` (512) on FIFO first, then sets runtime = P99 × (1 + `dl_margin_pct`/100) + the HybridSpin tail if configured | check `es.dl_runtime_ns`/`es.deadline_active` after startup |
| `exec.disable_rt_throttle` | root: writes `-1` to `sched_rt_runtime_us` at thread start — no more ~50 ms RT-group dequeues | **isolated CPUs only** — on a shared CPU a runaway RT task then starves the core with no recovery window; the exec warns when written non-isolated |
| `exec.in_cycle_spin_ns` | forwarded `rx_spin_ns + slot_spin_ns` so the exec can warn when spins meet a Deadline runtime | informational — set by `startCyclicLoop`/`startAsyncLoop`, not a user knob |
| `cpu_isolation.*` | runtime CPU claims; `create_cpuset` auto-selects a cgroup **v2 threaded isolated partition** (preferred) and falls back to the legacy cgroup v1 `cpu_exclusive` cpuset. RT threads join the partition individually; opt-in `isolate_siblings` reserves hyperthread siblings so the whole physical core can be isolated; `steer_irqs` automatically moves IRQ affinities off claimed CPUs | claims without a cpuset/`isolcpus=` are *reservations* — other tasks still preempt; `create_cpuset` needs cgroupfs write access (normally root or `CAP_DAC_OVERRIDE`). The v2 backend temporarily moves the process into a root-level housekeeping cgroup, so systemd-cgroup accounting/limits can be bypassed while active; v1 additionally cannot fully fence parent/root-cpuset tasks |
| `rx_spin_ns` / `slot_spin_ns` | busy-poll the ring/deposit word instead of ppoll — DMA writes are visible with zero syscalls | **isolated CPUs only** — pure CPU burn inside the deadline AND charged to the SCHED_DEADLINE runtime on shared CPUs; keep `rx_spin_ns` ≪ `rx_budget_ns` |
| `memory_lock.*` | page faults are 1–10 µs each and can recur forever under memory pressure | all sections default on except `lock_all_process` (heaviest) |
| `exec.low_timer_slack` | `PR_SET_TIMERSLACK=1ns` — kills the kernel's ~50 µs default slack on sleeps | default on; only matters on the non-RT fallback path |
| `exec.stack_prefault_bytes` | pre-touches the cyclic thread's stack | default 128 KiB, on |
| `rx_budget_ns` | collect deadline for the wire reply; 0 = 80 % of cycle | must exceed real RTT — measure `rtt_us_*`; a VLAN hop or switch can push RTT well past 500 µs |

### Validate the isolation empirically — the commissioning gate

Do not commission a realtime machine blind: cgroup availability, kernel
version, systemd layout, IRQ topology and SMT configuration differ per
machine, so what worked on one host proves nothing on the next.  The
Linux-only `cpu_isolation_test` tool is the **gate** — run it on every new
deployment before trusting any cyclic latency numbers, and treat anything
but a pass as a deployment bug to fix first.  The full mechanism reference
is in [CyclicRealtimeTransport §8.3 — CpuIsolation](CyclicRealtimeTransport.md).

The test claims a CPU exactly the way the application would, then attacks
it with an **independent external process** (forked before the cpuset
exists, so it never joins the isolated cgroup) that explicitly requests the
reserved CPUs.  Three independent proofs run under 0 %, 50 % and 100 %
generated load:

* **CPU-load proof** — continuous ALU noise; verifies the scheduler never
  executes the adversary on the reserved CPUs and quantifies worker
  throughput retention.
* **Memory-bandwidth proof** — non-temporal-store ping-pong over large
  buffers (`--mem-buffer-mb`) pressuring CPU-to-DRAM bandwidth with little
  CPU use; catches cache/memory contention that pure CPU load misses.
* **Cyclic latency/jitter proof** — independent of throughput: the worker
  switches into the same production realtime primitives as the cyclic
  executive — `IDeadlineTimer` absolute-deadline sleep (optionally the
  hybrid spin tail via `--cyclic-spin-us`) plus `RealtimeJitterMonitor`
  criteria (warning = 50 % of period, critical = 200 %) — and measures
  wake latency, missed deadlines and jitter at **1 kHz, 4 kHz and 10 kHz**
  during every load phase (`--cyclic-ms` per window, `--no-cyclic`
  disables).

```bash
cmake --build build --target cpu_isolation_test -j8
runec-cpuisolate ./build/bin/tether-cpuisolate-wrapper -- \
    ./build/bin/cpu_isolation_test --cpu 7                            # brokered mode (production-representative)
runec-cpuisolate ./build/bin/cpu_isolation_test --cpu 7              # direct mode
runec-cpuisolate ./build/bin/cpu_isolation_test --cpu 7 --isolate-siblings
./build/bin/cpu_isolation_test --cpu 7 --no-cpuset --report-only     # affinity-only control
```

The output is a series of colored UTF-8 verdict tables.  What matters:

| Table | Pass when |
|---|---|
| **Claim** | `Hard isolated: yes` — otherwise everything below is affinity evidence, not isolation evidence |
| **CPU-load / memory-bandwidth phases** | `Noise on reserved` is **0** in every phase; worker retention stays high |
| **Cyclic latency & jitter** | no missed deadlines, no critical cycles; max wake latency within your cycle budget at the intended rate |
| **Isolation assessment** | verdict `SCHEDULER-ISOLATED` |

The verdicts are deliberately honest about missing isolation:
`ISOLATION-UNAVAILABLE` means the cpuset could not be created — fix
privileges/cgroup setup and do **not** read the timing numbers as
isolation results; `INTERFERENCE` means the adversary executed on reserved
CPUs despite a successful claim; `TEST-INCOMPLETE` means the measurement
itself failed.  Exit status: 0 = zero adversarial execution on reserved
CPUs, 2 = interference or unavailable isolation, `--report-only` always
exits 0 for data collection.  The `--no-cpuset` control run is the
informative baseline: it shows how badly latency, jitter and throughput
degrade *without* hard isolation on the same machine — and therefore what
the cpuset actually buys.  If the isolated run shows deadline misses even
at 0 % load, the machine itself (firmware SMIs, hardware) is not
realtime-suitable and no software configuration will fix that.

---

## Step 3 — Fix the operating system

If `realtime_diagnostics`/`cyclictest` show a bad floor, the problem is below
your process.  Ordered by impact:

1. **Kernel preemption.**  `detectRealtimeKernel()` tells you what you have.
   `PREEMPT_RT` > full preempt (`PREEMPT_DYNAMIC` active mode `full`) >
   low-latency desktop > generic.  You do **not** strictly need RT:
   `SCHED_DEADLINE` reserves CPU budget on a vanilla kernel.  But for
   worst-case-bound 4 kHz work on a busy machine, PREEMPT_RT is the answer —
   install the distro RT kernel (`linux-rt`, `linux-image-rt-amd64`, the RT
   Raspberry Pi OS kernel) or a PREEMPT_DYNAMIC kernel booted `preempt=full`.

2. **CPU frequency.**  Frequency ramping is wake jitter:

   ```bash
   # all cores, or at least the cyclic CPU
   for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
       echo performance | sudo tee "$g"
   done
   ```

   On Intel, pinning `scaling_min_freq` near `scaling_max_freq` removes ramp
   latency entirely.  On a Pi, `force_turbo=1` in config.txt does the same.

3. **Deep C-states.**  Waking a core out of C6 costs tens of µs.  Options:
   `intel_idle.max_cstate=1` (or `processor.max_cstate=1`) on the kernel
   command line, or keep a `/dev/cpu_dma_latency` fd open at 0 µs from your
   process.  On Pi-class SoCs this is mostly a non-issue.

4. **CPU isolation — use Tether's cpuset backend.**  This is the
   recommended no-reboot path and it's already configured in Step 2:
   `cpu_isolation.enabled` + `create_cpuset`, running with cgroupfs write
   access (normally root or `CAP_DAC_OVERRIDE`).  IRQ steering
   is attempted automatically by default.  On SMT systems, opt in to
   `isolate_siblings`: Tether reads each logical CPU's
   `topology/thread_siblings_list`, auto-selection prefers a physical core
   whose complete sibling group is free, and the sibling CPUs are reserved
   into the same cpuset/IRQ-exclusion set even though the RT thread remains
   pinned only to its primary logical CPU.  The cost is deliberate: those
   sibling logical CPUs are removed from general system capacity while the
   cpuset claim is active.  This is best-effort — unavailable siblings
   degrade with a warning rather than denying the claim.  Auto
   selection first creates a per-process cgroup **v2 threaded isolated
   partition** covering the claimed CPUs.  Tether creates a
   housekeeping sibling for the process's ordinary threads, moves RT
   threads into the isolated partition through `cgroup.threads`, shrinks
   or removes the partition as claims are released, and restores process
   membership/IRQ masks on final release.  On legacy hybrid systems it
   falls back to the v1 `/sys/fs/cgroup/cpuset/tether_rt` `cpu_exclusive`
   cpuset; v1 can migrate threads, but it does **not** fully fence tasks
   already in the parent/root cpuset, so it is weaker than v2.

   The v2 backend has an important deployment caveat: per-thread migration
   requires the process to leave its original domain cgroup (usually a
   systemd service/scope) and enter Tether's root-level housekeeping cgroup
   while isolation is active.  Tether attempts to move it back on release,
   but the original cgroup may already have been garbage-collected; in that
   case the process falls back to the cgroup root.  Do not combine this
   with strict systemd resource-control expectations without testing the
   unit.  Automatic `steer_irqs` keeps interrupts off the same cores when
   permitted and restores the original masks on release.  If the process is
   `SIGKILL`ed in direct/unbrokered mode, empty cgroup directories can
   outlive it and keep CPUs isolated until the next privileged Tether cpuset
   setup reaps them (or an administrator removes them) — `atexit` cannot run
   for SIGKILL.  IRQ mask restoration also cannot run after a direct-mode
   SIGKILL; because IRQ affinities are global and have no per-process
   ownership, they may need administrator restoration after such a crash.
   Brokered `tether-cpuisolate-wrapper` mode avoids both crash-cleanup
   problems because the broker parent performs final cleanup after the child
   dies.

   Only if the residual floor still isn't low enough, go deeper with
   boot-time `isolcpus=` — it additionally removes the CPU from the
   scheduler domains and combines with `nohz_full`/`rcu_nocbs`:

   ```
   isolcpus=domain,3 nohz_full=3 rcu_nocbs=3 irqaffinity=0-2
   ```

   `isolcpus=domain` removes the CPU from the scheduler domains; `nohz_full`
   stops the tick; `rcu_nocbs` offloads RCU callbacks; `irqaffinity` seeds
   default IRQ placement away from it.  Tether detects kernel-isolated CPUs
   via `/sys/devices/system/cpu/isolated` and prefers them automatically
   (`prefer_isolated`, default on) — the same Step-2 config picks them up
   with no extra work.

5. **IRQs.**  Disable `irqbalance` (or ban the cyclic CPU in its config), or
   let the default automatic `cpu_isolation.steer_irqs` rewrite
   `/proc/irq/*/smp_affinity_list` at runtime — it saves originals, restores
   them on release, and only warns when permission or IRQ restrictions prevent
   it.  Set it to `false` to opt out.  To do it by hand:

   ```bash
   for f in /proc/irq/*/smp_affinity_list; do echo 0-2 | sudo tee "$f"; done
   ```

   Keep CPU0 for housekeeping — `avoid_cpu0` (default) exists because CPU0
   takes the default IRQ landing and boot-time bookkeeping.

6. **The rest of the machine.**  Anything that runs can preempt: desktop
   environments, browser tabs, cron jobs, `updatedb`, packagekit.  On a
   dedicated controller keep the housekeeping load near zero.  Memory
   pressure is a jitter source too — prefault + mlock cover your own pages,
   but a swapping system stalls everything else around you.

---

## Step 4 — Fix the NIC and the wire

* **Dedicated NIC.**  Run EtherCAT on its own interface — not the LAN port
  carrying SSH/HTTP updates.  The kernel BPF demux stops async *EtherCAT*
  traffic from waking the cyclic thread, but a busy NIC still generates
  interrupts, softirq load and driver contention on your core.  Prefer PCIe
  NICs; USB NICs add USB scheduling jitter on every frame — usable at 1 kHz,
  a problem at 4 kHz.

* **EEE.**  Energy-Efficient Ethernet puts the PHY to sleep between bursts;
  LPI exit latency lands directly in your RTT as jitter.  `LinuxEthernet`
  probes it at init (`nicLatencyCheck`, default on) and tries to disable it
  (`nicDisableEee`, default on — needs `CAP_NET_ADMIN`).  If the warning
  persists:

  ```bash
  sudo ethtool --set-eee eth0 eee off
  ```

* **RX interrupt coalescing.**  Batched interrupts mean your cyclic response
  waits for the batch timer.  The init probe *warns* but doesn't change it:

  ```bash
  sudo ethtool -C eth0 rx-usecs 0 rx-frames 1
  ```

* **Direct link or dedicated segment.**  A switch between master and slaves
  adds queueing delay to RTT — usually fine, but measure it (`rtt_us_*`) and
  size `rx_budget_ns` above it.  Check the link is actually full-duplex and
  at expected speed (`ethtool eth0`).

* **Frame size vs. cycle budget.**  One max-size frame ≈ 120 µs on the wire
  at 100 Mbit/s.  At 4 kHz (250 µs) an image beyond ~2 slices/frames is
  physically infeasible regardless of software — shrink the image, drop to
  1 kHz, or use 1 Gbit (≈12 µs/frame) before blaming the scheduler.

---

## Step 5 — Keep the cycle work clean

The fastest scheduler in the world can't save a 300 µs task inside a 250 µs
cycle.  Rules for anything that runs in the cyclic thread (phase tasks,
`motion_in_loop` callback, exchange code):

* **No allocation, no I/O, no logging, no mutexes.**  `max_cycle_work_us`
  is your budget tracker — check it after any task addition.
* **Register everything before `start()`.**  `addTask` is not RT-safe.
* **Placement honesty.**  `Split`/`SplitLate` overlap the wire round-trip
  with your phases — free latency hiding — but in-loop readers see older
  inputs.  Controllers that need this cycle's inputs: `Atomic`.
* **Honor the image-mode contract.**  `TripleBuffered`/`Rotating` need a
  full refresh of `[0, outputBytes())` every cycle — a stalled writer sends
  stale bytes *by design*.  `DoubleBuffered` partial writers use
  `beginWrite()`/`commitOutputs()` for multi-field consistency.
* **DC placement.**  `DedicatedThread` (default) puts sync frames on their
  own higher-priority deadline thread — keep `dc_cpu` on a *different*
  claimed CPU than `cyclic_cpu`, and leave `dc_priority` above `priority`.
* **External motion source?**  `motion_in_loop = false` +
  `shm_image_name` moves the motion compute out of the cyclic thread
  entirely — the strongest possible work reduction.

---

## Step 6 — Read the residual signature

Still jittery?  The counters tell you which of the three sources remains:

| Observation | Points at | Do next |
|---|---|---|
| `max_jitter_us`/`max_wake_overshoot_ns` high, `missed_deadlines` ≈ 0 | wake latency | CPU isolation/cpuset, governor, C-states, PREEMPT_RT; HybridSpin only once the CPU is actually isolated |
| `missed_deadlines` rising + `max_cycle_work_us` near period | work overrun | shrink in-cycle work, move to `shm`/external motion, SplitLate |
| `wire_loss` ↑ while `stale_responses` ≈ 0 | frames not returning | link/switch/cabling, slave OP state, FMMU map |
| `wire_loss` ≈ `stale_responses` | replies late, not lost | `rtt_us_max` vs `rx_budget_ns`; NIC jitter, IRQ placement, EEE |
| `rtt_us_max` ≫ `rtt_us_min` | wire-side jitter | EEE, coalescing, shared NIC, switch queueing |
| `rx_bank_drops` > 0 | local bank exhaustion | a consumer is leaking `rxHold`s — audit view lifetimes |
| `kernel_rx_drops` (tp_drops) > 0 | ring not drained fast enough | collect happening too late — earlier `collect_phase`, CPU starvation |
| `txDeferred` > 0 | TX ring couldn't kick in time | a deadline event — CPU starvation or ring congestion |
| `slices_stuck_stale` > 0 | RTT > one full period | `rx_budget_ns`, cycle rate vs wire speed, image too big |
| `deadline_active == false` after requesting Deadline | CBS admission failed | `dl_runtime_ns` ≈ period on a busy CPU — isolate or use Fifo |
| `backendName()` = `SocketIO`/`nullptr` | channel fallback | missing `CAP_NET_RAW`, UDP encap, non-Linux — check startup log |

---

## Deployment checklists

**Minimum (unprivileged, dev box):**
`setcap 'cap_net_raw,cap_sys_nice=+ep'` on the binary → `lowLatency()` +
`image_mode = DoubleBuffered` → read startup warnings → check
`backendName()` and `jitter.max_jitter_us`.

**Recommended (root, no reboot):**
everything above + `cpu_isolation.create_cpuset` (with automatic best-effort
IRQ steering) +
`sched_class = Auto` (the default picks Deadline on non-isolated CPUs,
FIFO on isolated ones — check the `sched_class=Auto → …` log line) +
verify EEE off and coalescing off (the init warnings tell you) +
`performance` governor.  Only when the log confirms an isolated CPU:
add `HybridSpin`, `rx_spin_ns`, `slot_spin_ns`, and optionally
`exec.disable_rt_throttle` — they're dedicated-CPU tools, not
shared-CPU tools.  **Gate the deployment on `cpu_isolation_test`** (see
Step 2): it must print `SCHEDULER-ISOLATED` with zero noise-on-reserved
samples and clean 1/4/10 kHz cyclic latency/jitter windows before any
latency number of the real application is trusted.

**Maximum (production 4 kHz):**
PREEMPT_RT kernel + governor pinned + dedicated PCIe NIC on its own
segment + all of Recommended + `lock_all_process` + alarm on
`missed_deadlines`, `wire_loss`, `txDeferred`, `kernel_rx_drops` in your
supervisor.  If the exclusive cpuset still leaves a residual floor, add
`isolcpus=domain,N nohz_full=N rcu_nocbs=N irqaffinity=…` at the kernel
command line — `prefer_isolated` finds it automatically.

**Then iterate:** change one thing at a time, re-run under load
(`stress-ng --cpu $(nproc) --io 2` in a separate shell), and keep what
measurably helps.  The reference point on a suitable deployment:
~10–30 µs worst-case wake jitter at a 250 µs period — vs. occasional
100 µs+ excursions on an untuned system.
