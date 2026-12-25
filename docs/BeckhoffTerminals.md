# Beckhoff EtherCAT Terminals (`tether/Beckhoff`)

`include/tether/Beckhoff/` contains typed drivers for Beckhoff
EtherCAT terminals (EL/EP series I/O, drives, comm and safety
modules). Instead of hand-mapping PDOs and SyncManager windows, each
driver exposes a typed channel API — `setOutput(bit)`,
`readInput(channel)` — while handling the ESC/SII/COE plumbing for
you.

## Picking a driver

| Need | Driver(s) |
|---|---|
| Digital outputs | `OutputTerminal.hpp`, `MultiOutputTerminal.hpp` (chains of packed-bit modules) |
| Digital inputs | `InputTerminal.hpp`, `MultiInputTerminal.hpp` |
| Position inputs (encoder counters) | `PositionInputTerminal.hpp`, `MultiPositionInputTerminal.hpp` |
| Analog I/O | `AnalogInputTerminal.hpp`, `AnalogOutputTerminal.hpp`, `MultiAnalog*`, `MultiEL1014`/`MultiEL2004` (specific part numbers) |
| PWM / pulse train | `PwmTerminal.hpp`, `PulseTrainTerminal.hpp` |
| Stepper / DC motor | `StepperTerminal.hpp`, `DcMotorTerminal.hpp` |
| Compact drive (EL70x servo) | `CompactDriveTerminal.hpp` |
| Power metering | `PowerMeterTerminal.hpp` |
| Comms module (EL/ES serial) | `CommTerminal.hpp` |
| Mixed signal | `CombinedIoTerminal.hpp`, `MultiCombinedIoTerminal.hpp` |
| Oversampling | `OversamplingTerminal.hpp` |
| Functional safety (FSoE terminal) | `SafetyTerminal.hpp` |

`TerminalBase.hpp` holds the shared machinery: PDO group setup,
physical address assignment, mailbox/SII access, and state-machine
driving. `TerminalTypes.hpp` defines `DeviceIdentity`,
`DeviceMatcher`, `StartOptions` and friends. All drivers inherit the
`I*Terminal` interfaces (`IInputTerminal.hpp`, `IOutputTerminal.hpp`,
`IAnalogInputTerminal.hpp`, …) so terminal-agnostic code can consume
them.

## Usage pattern

Drivers come in two flavours: **single-terminal** (bound to one
slaves' module) and **multi-** variants that scan a whole bus chain
of the same terminal family and pack channels into one LRW image.

```cpp
#include "tether/Beckhoff/MultiOutputTerminal.hpp"

Tether::ethercat::Master& master = /* already brought up */;
Beckhoff::MultiOutputTerminal outs(master);

// Discover every known packed digital-output terminal on the bus.
auto found = outs.detect();
if (!found) { /* handle */ }

outs.start();                       // SAFE-OP → OP → RT loop
// ... in your cyclic path:
outs.setOnly(9);                    // all outputs off except bit 9
outs.set(12, true);                 // bit 12 on (packed-bit layout)
outs.stop();                        // outputs off, RT loop stopped
```

For custom or unrecognized terminals, pass a `DeviceMatcher` list or
an explicit `attach()` of a discovered slave to `detect(...)` —
see `MultiOutputTerminal.hpp`'s header comment for the full
overload set (`knownDevices()`, `shallowScan()`,
`DiscoveredSlave`).

Each module reports `slaveIndex()`, `channelCount()`, `bitOffset()`,
and `module()` metadata (device name, bit count); `lastErrorModule()`
plus `errorToString()` pinpoint which terminal in the chain failed.

## How it fits together

- Drivers own a `Master::createPdoGroup` + `LogicalAddressManager`
  allocation and request SAFE-OP/OP themselves — you do not call
  `PdoMapper` or the state machine directly for these terminals.
- `TerminalBase::startLoopIfManaged` means `start()` is safe to call
  even when the application manages its own cyclic loop — the driver
  only spins up the realtime loop if it started it.
- Terminal channels map onto the same process-image/LRW plumbing as
  generic PDO groups ([EtherCAT Stack](EtherCATStack.md)), so Beckhoff
  terminals coexist with hand-rolled PDO mappings in one image.

## Caveats

- **Detection is by vendor/product identity.** A terminal whose SII
  advertises an unexpected identity needs a `DeviceMatcher`/manual
  `attach()` — or it will simply not be found by `detect()`.
- **Bit packing order matters.** `setOnly`/`set` use the packed bit
  layout across modules; check `bitOffset(i)`/`channelCount()` when
  mixing module widths (e.g. 8-bit and 16-bit terminals in one
  chain).
- **Safety terminals** (`SafetyTerminal.hpp`) bridge to
  FSoE — see [FSoE](FSoE.md) for the safety layer underneath.
- **Not all EL parts are covered.** The header list above is the
  authoritative catalog; if a part has no header, fall back to the
  generic PDO/CoE API in [EtherCAT Stack](EtherCATStack.md).

## See also

- [EtherCAT Stack](EtherCATStack.md) — the bus layer these drivers sit on
- [CiA Profiles & Drives](CiAProfiles.md) — generic profile machinery for non-Beckhoff devices
- `include/tether/Beckhoff/` — per-terminal header docs
