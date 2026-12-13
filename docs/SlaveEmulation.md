# Slave Emulation & Virtual ESC

Tether can act as an EtherCAT **slave**, not just a master — useful for
hardware-free integration testing, simulating drives for the Klipper
stack, and standing up virtual device fleets. Two separate mechanisms
exist, at different fidelity levels:

| Mechanism | Location | Fidelity | Use for |
|---|---|---|---|
| `SlaveCore` + `slave/profiles/*` | `include/tether/slave/` | Full ESC + AL state machine + SII + mailbox + DC + watchdogs | Real slave on a wire (raw socket / FIFO / in-process), profile-accurate devices |
| `NetworkEmulator` + `SlaveEmulator` | `include/tether/ethercat/` | Frame-level emulation: registers, AL state, SII, FMMU, DC, error injection | Fast in-process virtual bus for master tests |

## `SlaveCore` — a complete software slave

`slave/core/SlaveCore.hpp` implements a full ESC application-layer
slave: AL state machine, SyncManager/FMMU handling, SII EEPROM,
mailbox protocols, DC, watchdogs — driven by `processFrame()`.

```cpp
#include "tether/slave/core/SlaveCore.hpp"
#include "tether/slave/mailbox/IMailboxHandler.hpp"

EtherCAT::slave::SlaveConfig cfg;
cfg.identity.vendorId      = 0x000022D2;
cfg.identity.productCode   = 0x00000301;
cfg.identity.deviceName    = "SOMANET-Circulo";
cfg.mailboxOutSize         = 128;      // SM0 master→slave
cfg.mailboxInSize          = 128;      // SM1 slave→master
cfg.mailboxProtocol        = 0x000C;   // CoE (+EoE bits as needed)
cfg.rxPdoSize              = 64;
cfg.txPdoSize              = 64;
cfg.supportsDC             = true;
cfg.defaultCycleTime       = 1'000'000; // ns

auto slave = std::make_unique<EtherCAT::slave::SlaveCore>(cfg);

// Optional: CoE object dictionary so the master can SDO into the slave.
auto od = EtherCAT::slave::createObjectDictionary();
od->registerObject({0x1018, 0x01,
    EtherCAT::slave::ODDataType::Unsigned32, 32,
    static_cast<uint8_t>(EtherCAT::slave::ODAccessType::ReadOnly),
    "Vendor ID", cfg.identity.vendorId});
slave->setObjectDictionary(od);
slave->addMailboxHandler(EtherCAT::slave::createCoEHandler(od));

slave->start();
```

Every received Ethernet frame goes through `processFrame()` and
returns the response bytes (empty = no response). `SlaveCore` is
decomposed into sub-managers you can also use directly:
`StateManager` (AL states), `WatchdogManager`, `SIIEmulator` +
`SIIStateSlave`, `SMConfigSlave`/`FMMUConfigSlave`,
`DCStateSlave`, `ESCConfig`, `SlaveErrorBehavior` (configurable
critical/non-critical error responses), and `SlaveLogger`
(category-filtered, lock-free RT-safe logging).

### Transport: how frames reach `processFrame()`

`slave/hal/ISlaveHAL.hpp` defines the slave-side HAL with three
factories:

```cpp
auto hal = EtherCAT::slave::createDirectSlaveHAL();    // in-process unit test
auto hal = EtherCAT::slave::createFIFOSlaveHAL();     // POSIX FIFO IPC
auto hal = EtherCAT::slave::createNetworkSlaveHAL();  // raw-socket NIC
```

The maintained example, `examples/slave_emulator.cpp`, shows the
network pattern without `ISlaveHAL`: it brings up a
`HostEtherNetSession` on a real interface, attaches the BPF
encapsulation filter, registers an RX callback that feeds frames to
`slaveCore->processFrame()` and transmits the response back through
the Ethernet HAL, then runs the normal poll thread. Run a real
`EtherCAT::Master` against it and it looks like any other slave.

### Profile slaves

`slave/profiles/` provides ready-made device personalities deriving
from `ProfileSlave`:

| Class | Device |
|---|---|
| `CiA401Slave` | Generic digital/analog I/O module |
| `CiA402Slave` | Servo drive — full IEC 61800-7-201 state machine, PP/PV/PT/HM/IP/CSP/CSV/CST modes, controlword/statusword, motion hooks (`getStatusWord`, `setControlWord`, `setActualPosition`, `setModesOfOperation`, `toState`, …) |
| `CiA404Slave` … `CiA430Slave` | Measuring device, PLC, encoder, valve, inclinometer, lift, energy meter |

```cpp
auto drive = std::make_unique<EtherCAT::Slave::CiA402Slave>(1);
drive->setConfiguredAddress(0x1001);
drive->setVendorId(0x00000001);
drive->setProductCode(0x00402000);
drive->configureSyncManager(2, 0x1100, 8,
    EtherCAT::Slave::SyncManagerType::Output, true);   // SM2 RxPDO
drive->configureSyncManager(3, 0x1000, 8,
    EtherCAT::Slave::SyncManagerType::Input, true);    // SM3 TxPDO
drive->configureFMMU(0, 0x1000, 8, 0x1100, 0x0, true, true);
drive->configureFMMU(1, 0x1100, 8, 0x1000, 0x0, true, false);
```

Mailbox: `slave/mailbox/IMailboxHandler.hpp` + `createCoEHandler(od)`
(CoE/SDO), with `IObjectDictionary`/`ODEntryInfo` describing entries.
`BeckhoffExactEmulator.hpp` adds bit-exact Beckhoff ESI process-image
semantics on top (encoder counters, terminal bit layouts).

## `NetworkEmulator` — virtual bus in-process

`ethercat/NetworkEmulator.hpp` + `ethercat/SlaveEmulator.hpp` are a
lighter-weight emulator aimed at master-side testing: it owns a list
of `SlaveEmulator`s and routes whole Ethernet frames to them
(`processFrame()` → response bytes). Each `SlaveEmulator` models one
bus position with registers (APRD/APWR, FPRD/FPWR, logical/FMMU
access, SII read/write), AL state, DC state, and an optional CiA402
drive state.

```cpp
EtherCAT::Emulator::NetworkEmulator net;
net.addSlave(std::make_unique<EtherCAT::SlaveEmulator>());
net.getSlave(0)->setPosition(0);
net.getSlave(0)->setConfiguredAddress(0x1000);
net.getSlave(0)->enableCiA402(true);

auto resp = net.processFrame(frame, len);   // route one frame
net.simulate(1000);                          // advance 1 ms
net.setGlobalErrorInjection({.inject_wkc_error = true});
auto st = net.getStats();                    // frames/datagrams/wkc errors
```

`ErrorInjection` (per-slave via `setErrorInjection`, or network-wide)
covers AL errors, WKC errors, timeouts, DC drift and sync errors —
the fault-injection counterpart of `tether_destabilizer`.
`SlaveEmulator` also exposes test introspection (peek/poke SM buffers).

## Virtual fleets

`examples/beckhoff_slave_chain.cpp` chains ten
`EtherCAT::slave::CiA401Slave` instances (two EK1100 couplers +
EL1004/EL2004/EL3104/EL4104 terminals from `examples/common/
BeckhoffFleet.hpp`) into a complete virtual bus. Frames are exchanged
one at a time in chain order; the example serves the fleet over **UDP**
(default — no privileges) or a **veth pair** (`--iface`, raw L2) and
optionally exposes the I/O over the tether IO protocol. The matching
master side is `examples/ethercat_fleet_probe.cpp`.

## Caveats

- **Fidelity differs.** `NetworkEmulator`/`SlaveEmulator` is a frame
  router — fast and good for master logic tests, but it does not run
  the full ESC/AL machinery. `SlaveCore` is the faithful one; use it
  when the slave's state-machine or mailbox behaviour matters.
- **Mailbox needs an object dictionary.** A `SlaveCore` without
  `setObjectDictionary`/`addMailboxHandler` answers SDO with
  not-supported — register `0x1018` identity entries at minimum or
  discovery tools will see an incomplete device.
- **Station address is assigned by the master** during the bus scan
  (APRD/APWR) — you configure identity, not the final address.
- **The loopback examples `simple_slave.cpp`/`cia402_drive.cpp` are
  stale** (they reference a removed `slave/hal/LoopbackHAL.hpp` and
  are not built targets). Use `slave_emulator` (network) or the
  `ISlaveHAL` factories for new work.
- **DC emulation is partial** — `SlaveEmulator::advanceDCTime` and
  `DCStateSlave` model drift/jump detection, but a virtual slave will
  not reproduce every ESC DC corner case; verify timing-critical DC
  behaviour on hardware.
- Emulated slaves are for **testing only** — do not present a
  `SlaveCore`-based device as a safety-rated node; its FSoE/safety
  behaviour is whatever you program into it.

## See also

- [EtherCAT Stack](EtherCATStack.md) — the master side these slaves talk to
- [CiA Profiles & Drive Wrappers](CiAProfiles.md) — the master-side profile layer
- [FSoE](FSoE.md) — `FSoESlave`/`SafeMotionServoEmulator` for safety-channel emulation
- [EtherCAT BPF Filtering](EtherCATBPFFiltering.md) — the ingress filter `slave_emulator` attaches
- `examples/slave_emulator.cpp`, `examples/beckhoff_slave_chain.cpp`,
  `examples/ethercat_fleet_probe.cpp`
