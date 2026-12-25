# Platform & RT Primitives (`tether/platform`)

`include/tether/platform/` is the thin portability + real-time layer
Tether uses underneath the EtherCAT cyclic path. Most users never touch
it directly — the master and drivers pick implementations via
`Platform.hpp` — but it matters when you write custom cyclic code or
debug jitter.

## What's in it

| Header | Purpose |
|---|---|
| `Platform.hpp` | OS detection + `Clock` abstraction (monotonic time, `delayMilliseconds`) |
| `RtMemory.hpp` | `mlockall`, per-region `lockMemory`/`unlockMemory`, `prefaultMemory`, `prefaultCurrentStack`, timer slack |
| `CpuIsolation.hpp` | `CpuIsolation` — claim isolated CPUs, steer IRQs off them, adopt the current thread |
| `CancellableLoop.hpp` | `runCancellableLoop(cancel, duration, interval, body)` helper |
| `AtomicWait.hpp` | Lock-free `atomicWait`/`atomicWake*` on `std::atomic<uint32_t>` (Linux futex / Windows `WaitOnAddress`) |
| `IDeadlineTimer.hpp` / `IPlatformTimer.hpp` | `IDeadlineTimer` — phase-aligned periodic wake-up with `Tick{deadline_ns, woke_ns, missed}` |
| `MessageQueue.hpp` | Inter-thread queue primitive |
| `PiMutex.hpp` | PI-controller mutex (priority-inheritance aware mutex wrapper) |
| `PosixSocket.hpp` | Socket helpers |
| `EspCompat.hpp` | ESP32/embedded shims |

## Lock-free utilities (`tether/utils`)

The cyclic path also leans on a set of allocation-free, lock-free
helpers in `include/tether/utils/`:

| Header | Purpose |
|---|---|
| `SPSCRing.hpp` | `SPSCRing<T, N>` — single-producer/single-consumer ring for cyclic data handoff |
| `SPSCByteRing.hpp` | Byte-oriented variant used by IO streaming |
| `SeqLockBuffer.hpp` | `SeqLockBuffer<T>` — seqlock for atomic multi-word reads (writer updates, readers retry) |
| `SpinBarrier.hpp` | `SpinBarrier` — sense-reversing barrier for cyclic thread rendezvous |
| `RtHistogram.hpp` | `RtHistogram` — fixed-bucket latency histogram; `record(ns)` on the hot path, `Snapshot` off it |
| `FaultInterlock.hpp` | `FaultInterlock` — multi-member fault voting/inhibit for redundant axes |
| `SignalHandler.hpp` | `SignalHandler` — SIGINT/SIGTERM → `stop_requested()` for clean shutdown |
| `Crc.hpp` | `crc16`/`crc32` helpers |
| `StateChangeLogger.hpp`, `StreamPrint.hpp`, `ByteUtils.hpp`, `EventSource.hpp`, `FramedChild.hpp`, `FramePump.hpp`, `PDO.hpp`, `ColoredBitsetFormatter.hpp` | Logging/formatting/framing helpers |

```cpp
// SPSC handoff between IO thread and cyclic thread:
SPSCRing<CyclicFrame, 64> ring;
ring.produce([&](CyclicFrame& slot){ slot = next_frame; });  // producer
ring.drain([&](const CyclicFrame& slot){ apply(slot); }, 8); // consumer

// Latency histogram on the cyclic path:
RtHistogram hist;
hist.record(cycle_ns);            // hot path — no allocation
auto snap = hist.snapshot();      // off the hot path
```

These are the building blocks behind `CyclicLatencyDiagnosis` and
the IO streaming path — see [IO Protocol Streaming](IOProtocolStreaming.md).

## Real-time memory: `RtMemory.hpp`

The cyclic path must not page fault. The typical setup:

```cpp
#include "tether/platform/RtMemory.hpp"

// Pin everything (or selected regions) resident before RT start:
Tether::Platform::lockAllMemory(true);          // mlockall + fault-in
// or finer-grained:
Tether::Platform::lockMemory(addr, len);
Tether::Platform::prefaultCurrentStack(64 * 1024);
Tether::Platform::setCurrentThreadTimerSlack(50'000);  // 50 µs slack
```

`MemoryLockSections` (the config struct) lets you choose which regions
to lock: process image, cyclic slot bank, stack prefault, etc.
`configureRtAllocator()` switches the allocator used by cyclic buffers.

## CPU isolation: `CpuIsolation.hpp`

```cpp
EtherCAT::Platform::CpuIsolation iso;
auto spec = EtherCAT::Platform::CpuIsolation::Spec{};
spec.prefer_isolated = true;   // prefer isolcpus-managed cores
spec.avoid_cpu0      = true;
spec.steer_irqs      = true;   // move IRQ affinities off claimed CPUs
int cpu = iso.claim(spec);     // returns a CPU index, or <0
iso.adoptCurrentThread(cpu);   // pin *this* thread to it
// ... later:
iso.release(cpu);
```

`Claim` reports how hard the isolation is: `kernel_isolated`
(isolcpus), `cpuset_isolated` (cgroup), `irqs_steered` —
`hardIsolated()` tells you whether it's real isolation or best-effort.

## Deadline timer: `IDeadlineTimer.hpp`

For cyclic loops that need phase-aligned deadlines rather than
`sleep`-based periods:

```cpp
std::unique_ptr<EtherCAT::Platform::IDeadlineTimer> timer = /* impl */;
timer->start(period_ns);            // or startAt(first_deadline, period)
EtherCAT::Platform::IDeadlineTimer::Tick tick;
while (timer->waitNext(tick)) {
    // tick.deadline_ns  — when this tick was scheduled
    // tick.woke_ns      — when we actually woke (jitter = woke - deadline)
    // tick.missed       — deadlines skipped due to overrun
}
```

This is the primitive behind jitter measurement in
[Reducing Cyclic Jitter](ReducingCyclicJitter.md) /
[Cyclic Latency Diagnosis](CyclicLatencyDiagnosis.md).

## Caveats

- **Linux-first.** `RtMemory`/`CpuIsolation`/`AtomicWait` are POSIX;
  `EspCompat.hpp` is the embedded escape hatch. Windows support is
  partial (see `AtomicWait`'s `WaitOnAddress` fallback).
- **mlockall needs privileges.** `CAP_IPC_LOCK`/root or
  `ulimit -l` raised; `lockAllMemory(false)` is the non-fatal variant.
- **Isolation is best-effort unless the kernel agrees.** A claimed CPU
  without `isolcpus`/cgroup backing is only soft-isolated — check
  `Claim::hardIsolated()` before claiming real-time guarantees.
- **Timer slack matters.** Linux's default timer slack (~50 µs) can
  blur deadline wake-ups; `setCurrentThreadTimerSlack` tightens it on
  the RT thread.

## See also

- [EtherCAT Stack](EtherCATStack.md) — the cyclic executive that uses these
- [Reducing Cyclic Jitter](ReducingCyclicJitter.md), [Cyclic Latency Diagnosis](CyclicLatencyDiagnosis.md)
- `include/tether/platform/` — per-header docs
