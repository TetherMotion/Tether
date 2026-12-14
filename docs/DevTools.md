# Dev & Diagnostics Tools

Three small `tether/` subsystems exist purely for development,
debugging and testing. None are needed at runtime.

## Destabilizer (`tether/destabilizer`) — adversarial robustness search

`DestabilizerEngine` searches for parameter/perturbation combinations
that push a simulated system outside its safe operating envelope —
automated "find the worst case" testing for control designs.

```cpp
#include "tether/destabilizer/DestabilizerEngine.hpp"
#include "tether/simulation/AllSystems.hpp"

DestabilizerEngine engine;
engine.configure(DestabilizerConfig{ /* perturbation channels,
                                       metrics, optimizer, limits */ });
engine.setController(std::make_shared<MySimController>());
engine.setProgressCallback([](double frac){ /* UI update */ });
engine.setAbortCheck([]{ return userPressedStop; });

DestabilizerResult res = engine.run();   // blocking; or start()/pause()/resume()/abort()
// res: best-found θ, achieved metric, Verdict (stable / marginal / unstable)
```

Configuration pieces (`DestabilizerTypes.hpp`):

- `PerturbationChannel` + `ChannelConstraints` — which parameters may
  vary and within what bounds (`PerturbationType` selects the
  perturbation model).
- `WeightedMetric` + `MetricType` — what "bad" means (overshoot,
  settling time, constraint violation…); weights combine them.
- `SafeSetBound` — the boundary the search tries to cross.
- `OptimizerConfig` (`OptimizerType`, `centralDifferences`) — the
  search strategy over the parameter vector θ.
- `DestabilizerConfig` — threads, iterations, `earlyStop`,
  `deterministicMode`, `warmStart`.

The engine is built on `tether/simulation` (`SimulationEngine`,
`AllSystems.hpp`) — see [Simulation](Simulation.md).

## Packet interpreters (`tether/packet_interpreters`) — wire decoding

Thin, self-contained decoders that turn raw EtherCAT datagram payloads
into human-readable strings for logging and debugging. Each header
mirrors the wire structs from `ethercat/raw/internal.hpp` without
pulling in the master:

- `CoE.hpp` — CoE mailbox (SDO init/upload/download/abort PDUs)
- (sibling headers cover the other mailbox protocols)

Use them when you have a pcap or a logged frame and want to know what
it *meant*, not just its bytes.

## Packet loggers (`tether/packetloggers`) — pcap capture

`PacketLogger.hpp` is the front end; `pcap/` has the implementation:

- `PCAPWriter.hpp` / `PCAPLogger.hpp` — write EtherCAT frames to a
  classic pcap file (`PCAPLoggerConfig.hpp` for snaplen/linktype).
- `PCAPNGReader.hpp` — read pcapng captures back.
- `FrameFormatter.hpp` / `FrameInterpreter.hpp` — render frames for
  display; pair with `packet_interpreters/` for decoded output.

Typical use: enable capture around a failing cyclic exchange, then
open the `.pcap` in Wireshark — the EtherCAT dissector there does the
heavy lifting; Tether's logger just needs to get the bytes out with
timestamps.

## Caveats

- **Destabilizer is compute-hungry.** It runs many closed-loop
  simulations per iteration — budget wall-clock time, use
  `deterministicMode` for reproducibility, and `setAbortCheck` for
  long searches.
- **Interpreters are diagnostic-only.** They parse best-effort and
  tolerate malformed input, but they are not a substitute for the real
  protocol stacks — don't build control logic on them.
- **pcap is for post-mortem, not real-time.** Writing every cyclic
  frame at 1 kHz will not keep up; log mailbox/SDO traffic or sample.

## See also

- [EtherCAT Stack](EtherCATStack.md) — the protocols being decoded/logged
- [Simulation](Simulation.md) — the engine Destabilizer drives
- `include/tether/destabilizer/`, `packet_interpreters/`, `packetloggers/`
