# CiA Profiles & Drive Wrappers

Tether implements the CiA device-profile application layers on top of the
raw `EtherCAT::Master`: constants and object-dictionary layouts for each
profile, device classes that speak SDO/PDO to conforming slaves, and
vendor-specific drive wrappers for the servos used on real machines.

```
include/tether/profiles/   profile definitions + device classes
include/tether/drives/     vendor drive wrappers (PDO maps, registers,
                           initializers, fault handlers)
include/tether/Beckhoff/   Beckhoff terminal drivers (see
                           BeckhoffTerminals.md)
```

## Profile catalogue

Each `profiles/ciaNNN/` directory contains a `*Defs.hpp` (profile
constants: object indices, state enumerations, bit masks) plus, where
useful, a device class.

| Profile | Directory | Device class | Covers |
|---|---|---|---|
| CiA 301 | `cia301/` | `SlaveIdentity` | Slave identification objects (0x1018 identity, device type) |
| CiA 401 | `cia401/` | `IOModule` | Generic digital/analog I/O modules, edge events, thresholds |
| CiA 402 | `cia402/` | `CiA402Drive` + `DS402Master` | Servo drives — the largest profile, see below |
| CiA 404 | `cia404/` | `MeasuringDevice` | Measuring instruments, alarms, value channels |
| CiA 405 | `cia405/` | `PLCDevice` | PLCs — program/task/variable inspection |
| CiA 406 | `cia406/` | `Encoder` | Encoders incl. the extended "Unknown" state |
| CiA 408 | `cia408/` | `ValveController` | Hydraulic/pneumatic valve control incl. dither |
| CiA 410 | `cia410/` | `InclinometerController` | Inclinometers — angle/velocity/acceleration |
| CiA 417 | `cia417/` | `LiftController` | Elevator/lift control |
| CiA 430 | `cia430/` | `EnergyMeter` | Energy measurement |

The non-402 device classes are mailbox-centric: they take a per-slave
`CoE::CoEManager&` (or slave address) and expose typed SDO access plus
profile-specific operations and event callbacks.

```cpp
#include "tether/profiles/cia430/CiA430Meter.hpp"

EtherCAT::EnergyMeter meter(master.sdoManager(slave_index));
auto volts = meter.readVoltage(1);   // profile-specific typed read
```

Use `profiles/ciaNNN/*Defs.hpp` directly when you only need the object
dictionary constants (parameter indices like `0x60xx` for 402, state
masks, mode enumerations) without the device class.

## CiA 402 drives

The 402 profile is the motion-control core of Tether. Three layers:

```
EtherCAT::Master            raw wire/master (see EtherCATStack.md)
        └─ EtherCAT::DS402Master     owns the Master + drive table + loops
              └─ EtherCAT::CiA402Drive   one per managed slave
```

### `DS402Master` — the usual entry point

```cpp
#include "tether/profiles/cia402/DS402Master.hpp"

EtherCAT::DS402Master master;         // owns an EtherCAT::Master
// ... bring up the host session on master.ethercatMaster() ...

EtherCAT::DS402Master::DriveConfiguration cfg;
cfg.slave_index   = 0;
cfg.operating_mode = 8;               // CSP
master.configureDrive(cfg);
master.enableDrive(0);
```

Key `DS402Master` API:

| Method | Purpose |
|---|---|
| `ethercatMaster()` | The underlying `EtherCAT::Master` (discovery, SDO, DC, loops) |
| `configureDrive(cfg)` / `configureDrives(vec)` | Register a slave as a managed 402 drive |
| `ensureDrive(idx)` | Get-or-create the `CiA402Drive` without full config |
| `enableDrive(idx)` / `disableDrive(idx)` / `enableAllDrives()` | CiA402 state-machine enable/disable |
| `driveBySlaveIndex(idx)` / `driveAt(i)` | Access the per-drive object |
| `setSlaveAsDS402 / NonDS402 / DynaDrive` | Role tags for mixed buses |
| `addMotionController<RxPDO>(idx, target, source, scale)` | Attach a cyclic setpoint source |
| `addCyclicTask(task, phase, prio)` | Run arbitrary work in the cyclic phases |
| `startCyclicLoop(CyclicLoopConfig)` | Deadline-driven executive (preferred) |
| `startCyclicLoopScoped(cfg)` | RAII variant — guard stops the loop on destruction |
| `startDistributedClocks(cfg)` | Legacy DC + RT-loop path (do not mix with `startCyclicLoop`) |
| `enableSlaveRecovery(cfg, driveConfigs)` | Automatic re-init of dropped drives |

`CyclicTarget` is `Position` (CSP), `Velocity` (CSV) or `Torque` (CST) —
it selects the operating mode and which setpoint field the controller
writes each cycle.

### `CiA402Drive` — per-axis object

```cpp
auto* drive = master.driveBySlaveIndex(0);
drive->setModeCSP();                     // or setModeCSV/setModeCST/
                                         // setModePP/setModeHM
drive->setOperatingMode(8);              // raw CiA402 mode id

// Typed PDO access — the mapping type comes from the vendor wrapper:
auto* tx = drive->txPDO<AS715N_TxPDO_1B04>();
auto* rx = drive->rxPDO<AS715N_RxPDO_1704>();
rx->target_position = 12345;

// One-shot transitions:
drive->transitionToOp(assignment);       // SM/FMMU + PDOs + OP
drive->homeToCurrentPosition();          // set home = current position
```

`setOperatingMode` prefers the PDO path once `setOpmodePDOOffset()` has
configured the mode byte's offset in the process image; otherwise it
falls back to an SDO download (`setOperatingModeSDO`).

### Motion controllers

Setpoints come from `tether::common::ISetpointSource` implementations
(`tether/control/` — `SineMotionController`, planners, etc.) wrapped in
`DS402Master::GenericDriveMotionController<RxPDO>`:

```cpp
auto sine = std::make_unique<tether::control::SineMotionController>(cfg);
master.addMotionController<AS715N_RxPDO_1704>(
    0, EtherCAT::DS402Master::CyclicTarget::Position,
    std::move(sine), /*scale=*/1.0);
```

Each cycle the controller writes `controlword`, `modes_of_operation`
and the active setpoint (`target_position`/`target_velocity`/
`target_torque` depending on `CyclicTarget`) into the RxPDO. The
controlword is re-asserted every cycle — one-shot SDO/PDO writes cannot
leave a stale value on the wire. Adds/removes are deferred to the loop
thread while the cyclic loop runs, so they are safe to call at any
time; a custom `IDriveMotionController` can log or transform PDOs per
cycle (see `examples/as715n_sine_motion.cpp`'s `CsvLogController`).

### Enabling a drive

The CiA402 state machine (Not-ready → Ready-to-switch-on → Switched-on →
Operation-enabled, plus Fault) is driven through the controlword
(`0x0006` shutdown → `0x0007` switch-on → `0x000F` enable-operation) by
`enableDrive()`/`disableDrive()`. `CiA402StateMachine.hpp` and
`CiA402StateUtils.hpp` provide the transition tables and statusword
decoders; `HomingHandler.hpp`/`HomingModes.hpp` implement the homing
modes; `ElectronicGearing.hpp` and `MultiAxisPath.hpp` cover gearing
and multi-axis paths.

## Vendor drive wrappers (`include/tether/drives/`)

Vendor wrappers supply what the generic 402 layer cannot know: the
exact PDO layouts the drive ships, its manufacturer object dictionary,
its fault codes, and its quirks.

| Wrapper | Device | Contents |
|---|---|---|
| `AS715N/` | ANCTL AS715N | `AS715NDriveInitializer`, `AS715NPDO` (RxPDO `0x1704`/`0x1705`, TxPDO `0x1B04`/`0x1B05`…), `Registers/`, `AS715NError` table, `AS715NFaultHandler` |
| `Synapticon/` | SOMANET Node / Circulo / Circulo 7 SafeMotion | Full manufacturer OD (0x2000–0x2705), safety registers, `BrakeControl`, `SafetyDiagnostics`, `EncoderResolution`, `SynapticonDriveInitializer` |
| `DynaDrive/` | DynaDrive | `DynaDrivePDO`, `Registers/`; `profiles/cia402/DynaDriveController.hpp` motion controller |
| `NexcobotESC211/` | Nexcobot ESC211 integrated drive | PDO + registers, `ConfigManager`/`ConfigRecoveryHandler`, `RSAPInformationProcessor`/`RSAPMonitoringProcessor` (SdoObjectPoller-based status readers), `SafetyStateMachineManager`, CRC verification |
| `PBLR81FGF/` | PBLR81FGF | `PBLR81FGFPDO` |
| `RP20/` | RP20 module | `RP20Device`, `RP20Module`, PDO + registers |

### Typical per-vendor flow

```cpp
EtherCAT::DS402Master master;
// ... start host session, discover, start cyclic loop ...

EtherCAT::Drives::AS715N::AS715NDriveInitializer init(master, slave_idx, TAG);
const auto assignment = EtherCAT::Drives::AS715N_pdo::makePDOAssignment(
    EtherCAT::Drives::AS715N_pdo::RxPDO_1704,
    EtherCAT::Drives::AS715N_pdo::TxPDO_1B04);
if (!init.init(assignment))      { /* SM/FMMU + PDOs + OP failed */ }
if (!init.drive().setOperatingMode(
        static_cast<int8_t>(EtherCAT::CiA402::OperatingMode::CyclicSyncVelocity))) {}
if (!init.enableDrive())         { /* CiA402 enable failed */ }
```

`init()` runs: reset to INIT → mailbox from SII → PRE-OP → PDO/SM/FMMU
configuration → SAFE-OP → OP. `enableDrive()` then walks the 402
state machine. Each step is also callable individually for custom
flows. `SynapticonDriveInitializer` and the DynaDrive path follow the
same shape.

Vendor fault handling is typed: `AS715NError::parse(code)` maps the
manufacturer extended error word to a name/description;
`AS715NFaultHandler::{checkFault, resetFault, handleNoSyncError}`
implement the vendor-specific reset sequence (the AS715N does **not**
clear faults via the standard controlword reset bit). Synapticon has
`SafetyDiagnostics`/`DriveSafetyPoll` for its SafeMotion status.

### `CiA402Tuning`

`drives/CiA402Tuning.hpp` holds drive-agnostic tuning helpers that write
the standard 0x60xx/0x23xx/0x37xx parameters through `CoEManager` —
useful for applying the same tuning profile across vendors.

## ETG.5000 modular devices (`include/tether/etg5000/`)

ETG.5000.1 is the EtherCAT Technology Group profile for **modular
devices with hot-swappable I/O modules** — the slave-side counterpart
of the terminal model in [Beckhoff Terminals](BeckhoffTerminals.md),
but for third-party modular blocks. `ETG5000ModularDevice.hpp`
provides `ETG5000::ModularDevice`, bound to a slave's `CoEManager`:

```cpp
ETG5000::ModularDevice dev(coe_manager);
dev.initialize();

// Declare the expected module set (slot, type, vendor/product IDs):
dev.setExpectedConfiguration({
    { /*slot*/ 0, ETG5000::ModuleType::DigitalInput,  vendor, product},
    { /*slot*/ 1, ETG5000::ModuleType::AnalogInput,   vendor, product,
      /*optional=*/false, /*allow_compatible=*/true },
});
dev.scanModules();            // detect what's actually plugged in
dev.validateConfiguration();  // missing/mismatched/extra slots

// Cyclic side — feed TxPDO bytes in, take RxPDO bytes out:
dev.processTxPDO(rx_bytes, rx_len);
size_t n = dev.prepareRxPDO(tx_buf, sizeof(tx_buf));

// Per-slot data (runs over the module's process image):
dev.readModuleInput(slot, buf, len);
dev.writeModuleOutput(slot, buf, len);
```

Hot-swap and diagnostics surface through `DeviceState`/`ModuleState`
(statusword bits like `ConfigMismatch`, `ModuleError`, `HotSwapEvent`)
and callbacks: `setModuleEventCallback` (insert/remove/operational),
`setConfigChangeCallback`, `setDiagnosticCallback`,
`setErrorCallback`. `enableModule(slot)`, `resetModuleErrors`,
`resetModuleToDefaults` cover recovery.

`ETG5000Defs.hpp` holds the object-dictionary layout (index ranges
0xF000–0xF05F for module config/identity/diagnostics/process data/
parameters) — read it when integrating a device whose module layout
differs from the assumptions baked into `ModularDevice`.

## Caveats

- **Cyclic exchange must be running before `enableDrive()`.** The
  PRE-OP→SAFE-OP→OP transition requires live PDO exchange (slave PDI
  watchdogs and the OP request both depend on process data). Start the
  cyclic loop first, then configure/enable drives — the
  `as715n_sine_motion.cpp` example shows the ordering.
- **Do not mix loop models.** `startCyclicLoop()` and
  `startDistributedClocks()` each own a PDO exchange; running both puts
  two streams on the wire. Prefer `CyclicLoopConfig::dc_config` so the
  executive manages DC itself.
- **PDO fields the controller doesn't write stay at their last
  value.** Torque limits, max profile velocity and similar fields in
  the RxPDO must be initialised once after mapping (the AS715N example
  sets `positive_torque_limit`/`max_profile_velocity` explicitly) or
  the drive clamps output to zero.
- **Mode byte offset.** `setOperatingModePDO` needs
  `setOpmodePDOOffset()` configured for the drive's TxPDO layout;
  without it the call transparently uses SDO.
- **Vendor PDO assignments are not interchangeable.** `makePDOAssignment`
  / `makeDefaultPDOAssignment` select the mapping the wrapper was built
  for; verify `txPDO<T>()`/`rxPDO<T>()` types match the assignment.
- **Mailbox must be configured before SDO.** The initializers do this
  from SII; on exotic devices use `master.setMailboxOverride(...)`.

## See also

- [EtherCAT Master Stack](EtherCATStack.md) — `Master`, loops, DC, SDO
- [PDO Interaction Modes](PDOModes.md) / [Custom PDO Entries](CustomPDOEntries.md)
- [LiveTune](LiveTune.md) — runtime tuning
- [Motion](motion/Architecture.md) — planners feeding `ISetpointSource`
- `examples/as715n_*`, `examples/synapticon_*`, `examples/dynadrive_*`,
  `examples/pblr81fgf_*`, `examples/real_cia402_example.cpp`
- `examples/DS402ExampleSupport.hpp` — shared host-session helpers
