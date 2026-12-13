# EtherCAT Master Stack

This document is the map of Tether's EtherCAT master layer
(`include/tether/ethercat/`, namespace `EtherCAT`). It shows the typical
bring-up sequence and the API surface you will touch, then points to the
detailed topic documents for each subsystem.

If you only want to blink an LED or jog an axis, skip to
[The short way: device drivers](#the-short-way-device-drivers). The raw
`Master` API is what the drivers are built on — read it when you need
something the drivers do not cover.

## The short way: device drivers

For common industrial hardware Tether ships ready-made device drivers
that perform the whole INIT → PRE-OP → SAFE-OP → OP sequence for you:

- **Beckhoff terminals** (`tether/Beckhoff/*`): digital/analog I/O,
  stepper/DC-motor terminals, oversampling, safety terminals, power
  meters — detected by vendor/product ID from the discovered chain.
- **CiA-402 drives** (`tether/drives/*`): AS715N, DynaDrive, Synapticon,
  and the ESC211 integrated drive — see [CiA Profiles & Drive
  Wrappers](CiAProfiles.md).

```cpp
#include "tether/ethercat/HostSetup.hpp"   // bring-up helpers
#include "tether/Beckhoff/MultiOutputTerminal.hpp"

EtherCAT::HostEtherNetSession session;
EtherCAT::Master master;
EtherCAT::EncapsulationConfig encap;   // default: raw EtherType 0x88A4

if (!EtherCAT::bringUpHost(session, master, "eth0", encap, "myapp"))
    return 1;
EtherCAT::HostSessionGuard guard(session, [&] { master.stop(); });

auto slaves = master.discovery().discover(EtherCAT::DiscoveryOption::All);

EtherCAT::Beckhoff::MultiOutputTerminal<> outs(master);
if (auto n = outs.detect(EtherCAT::Beckhoff::Devices::kOutputTerminals,
                         slaves); !n || *n == 0) {
    // no matching terminal on the bus
}
if (auto r = outs.start(); !r) { /* bring-up failed */ }

outs.setOnly(0);          // light output channel 0
// ... cyclic exchange runs on the master's RT loop ...
outs.stop();              // all outputs off
```

`bringUpHost()` (in `tether/ethercat/HostSetup.hpp`) is a convenience
wrapper — it initialises the Ethernet HAL, attaches the encapsulation
(VLAN/UDP/BPF), starts the RX poll thread, starts the master, and wires
`SignalHandler` cancellation to `master.requestCancel()`. The individual
steps (`initHostEthernet`, `setupEncapsulation`, `startHostPollThread`,
`startHostMaster`) are public if you need finer control. `HostSessionGuard`
is an RAII cleanup object: declare it right after bring-up and before
other resources so early returns still shut everything down in the right
order.

## The `Master` object

`EtherCAT::Master` (`include/tether/ethercat/Master.hpp`) owns one
EtherCAT master instance: the wire socket, packet routing, slave
discovery, and every sub-manager below. It is non-copyable and
non-movable — hold it by value as a stable member or on the heap (the
cyclic loop captures `this`).

```cpp
EtherCAT::MasterConfig cfg;
cfg.discovery_timeout_ms = 5000;   // slow-booting chains need more
EtherCAT::Master master(cfg);
```

### Bring-up sequence

The canonical raw sequence (also documented in the `Master` class
comment):

```cpp
master.start(iface, src_mac);                    // 1. open the wire
auto slaves = master.discovery().discover();     // 2. enumerate
master.autoConfigureMailbox(0);                  // 3. mailbox for SDO
master.configureProcessDataSyncManagersFromSii(1); // 4. SM2/SM3
master.pdo().addEntry(...);                      // 5. map PDOs
master.startCyclicLoop();                        // 6. cyclic exchange
master.requestSlaveApplicationLayerState(1, 0x08); // 7. OP
```

Most applications never write this by hand — the device drivers and
`examples/common/` helpers do. Write it yourself when you are bringing up
a device with no driver, or when you need control the drivers abstract
away.

### Sub-managers

Everything hangs off `master`:

| Accessor | Type | Purpose |
|---|---|---|
| `master.discovery()` | `SlaveDiscoveryManager&` | Enumerate slaves and read SII/ESI data |
| `master.pdo()` | `PDOManager&` | Process-data mapping and exchange (see [PDO Interaction Modes](PDOModes.md), [Custom PDO Entries](CustomPDOEntries.md), [PDO Address Space](PDOAddressSpace.md)) |
| `master.logicalAddressManager()` | `LogicalAddressManager&` | LRW logical-address mode for large process images (see [Partial LRW exchange](../AGENTS.md) notes and `IOProtocolStreaming.md`) |
| `master.sdoManager(i)` | `CoE::CoEManager&` | Mailbox SDO access per slave — CoE uploads/downloads, object-dictionary entries |
| `master.dc()` | `DCManager&` | Distributed Clocks |
| `master.foe()` / `voe()` / `eoe()` | managers | FoE / VoE / Ethernet-over-EtherCAT mailbox protocols |
| `master.faults()` | `FaultDetector&` | Wire-level fault detection |
| `master.statusPoller()` | `SlaveStatusPoller&` | Periodic AL-status polling |
| `master.slaveSupervisor()` | `SlaveSupervisor&` | Automatic slave recovery (see below) |

```cpp
// SDO read of object 0x1018:01 (vendor ID) from slave 0
auto& coe = master.sdoManager(0);
if (auto r = coe.readU32(0x1018, 0x01)) {
    uint32_t vendor = *r;
}
```

`CoEManager` offers sync reads/writes (`readSync`, `writeSync`,
typed `readU8/U16/U32/I32`, `writeU8/U16/U32/I32`), async
`std::future` variants, and object-dictionary-driven `readEntry`/
`writeEntry`. After a failed sync call, `coe.lastSdoAbortCode()`
distinguishes a definitive slave rejection (non-zero CoE abort code —
never retried) from a transport/timeout error.

### Cyclic exchange loops

Four loop models, all mutually exclusive where they overlap:

| Loop | Entry point | Use when |
|---|---|---|
| Cyclic executive | `master.startCyclicLoop(CyclicLoopConfig)` | Fixed-period exchange; the production path. Phases: DC sync → PreExchange → Exchange → PostExchange → MotionControl → Diagnostics |
| Legacy RT loop | `startRealtimeMotionControlLoop(cb)` + `setMotionControlCallback` | Simpler callback-driven loop; `cb(dt)` returns false to stop |
| Polling loop | `startPollingMotionControlLoop(cfg)` | Non-RT-paced exchange for development |
| Async loop | `master.startAsyncLoop(AsyncLoopConfig)` | Send-on-change I/O; no fixed period |
| Queue mode | `pdo.configureQueueMode()` + `master.startQueueModeLoop()` | Async producer/consumer over lock-free queues — see [PDO Interaction Modes](PDOModes.md) |

```cpp
EtherCAT::CyclicLoopConfig cyc = EtherCAT::CyclicLoopConfig::lowLatency(1000);
// 1 kHz, split send/collect, CPU isolation + memory locking opt-ins
master.setMotionControlCallback([](double dt) { /* controller */ return true; });
if (!master.startCyclicLoop(cyc)) { /* failed */ }
```

`CyclicLoopConfig::dc_config` lets `startCyclicLoop()` initialise
distributed clocks itself — setting it implies DC synchronisation and
removes the "call `initializeDistributedClocks()` first" ordering trap.
When you manage DC yourself, use `master.dc().init(cfg)` +
`master.dc().start()` and **do not** also drive DC through
`DS402Master::startDistributedClocks()` — that legacy path owns a
second PDO exchange (see [CiA Profiles & Drive Wrappers](CiAProfiles.md)).

See [Cyclic Real-time Transport](CyclicRealtimeTransport.md),
[Reducing Cyclic Jitter](ReducingCyclicJitter.md), and
[Cyclic Latency Diagnosis](CyclicLatencyDiagnosis.md) for tuning and
debugging.

### Distributed Clocks

```cpp
EtherCAT::DC::DCConfig dc_cfg = EtherCAT::DC::DCConfig::defaults();
dc_cfg.cycle_period_us       = 1000;        // 1 kHz cycle
dc_cfg.sync_interval_cycles  = 10;          // sync every 10 cycles
dc_cfg.sync0_cycle_time_ns   = 1'000'000;   // 1 ms SYNC0
dc_cfg.enable_sync0          = true;
if (!master.dc().init(dc_cfg)) { /* ... */ }
master.dc().start();
```

`master.dc()` forwards to the `EtherCATDC` implementation
(`DCManager` is a thin per-master wrapper so multiple masters can coexist).
DC assigns the bus a common clock, distributes the cycle timing, and —
when driven by the cyclic executive — emits sync frames on schedule.

### Mailbox configuration

Before any SDO traffic, each slave's mailbox SyncManagers must be
configured. In order of preference:

1. `master.autoConfigureMailbox(slave)` — reads the mailbox SMs from the
   slave's SII EEPROM, validates them, and programs the ESC.
2. `master.configureMailboxFromSii(index, ...)` — lower-level variant.
3. `master.setMailboxOverride(...)` — force explicit register
   addresses/lengths (e.g. values taken from a vendor XML/ESI).
4. `master.forceMailboxDefaults(slave)` — test helper: conservative
   defaults when SII probing fails.

`MasterConfig::enable_mailbox_fallback` (or
`master.setEnableMailboxFallback(true)`) opts into automatically falling
back to mailbox defaults when SII probing fails, and
`master.setMailboxFallbackCallback(cb)` notifies you when it happens.

### Discovery

`master.discovery()` returns a `SlaveDiscoveryManager`:

```cpp
auto slaves = master.discovery().discover();                    // everything
auto slaves = master.discovery().discover({DiscoveryOption::VendorId,
                                           DiscoveryOption::ProductCode});
auto slave  = master.discovery().discoverOne(3);                // one node
auto fut    = master.discovery().discoverAsync();               // non-blocking
```

`DiscoveryOption` selects which SII fields to read (`VendorId`,
`ProductCode`, device name, sync managers, PDO lists, mailbox config,
`All`). Cheaper options skip EEPROM reads. Each `DiscoveredSlave`
carries index, vendor/product IDs, name, SM table, PDOs and mailbox
info — enough for drivers to verify identity without re-reading SII.
For a fast "is anyone there" check use `master.discoverSlaveCount()`
(BRD scan only, no SII reads) or `hasAtLeastNSlaves(n)`.

### SII / ESI

- **SII** (Slave Information Interface) is the EEPROM inside every ESC.
  `master.slave(i).sii()` exposes the per-slave `SIIManager` when
  `TETHER_ENABLE_SII` is on; `master.siiReadString(i, n, ...)` reads
  SII strings. See [SII EEPROM](#sii-eeprom) below.
- **ESI** is the XML device description. `ESIParser`/`ESIFile`
  (`ethercat/ESIParser.hpp`, `ESIFile.hpp`) parse vendor XML;
  `master.configureProcessDataSyncManagersFromESI(esi, addr)` and
  `master.autoConfigureMailbox(esi, addr)` accept ESI data in place of
  SII. See [Extract ESI](EXTRACT_ESI.md).

### Slave supervision and recovery

`master.slaveSupervisor()` (`SlaveSupervisor`) watches AL-status and
mailbox health and can automatically recover a dropped slave: it
suspends the slave, forces it back to INIT, re-runs the bring-up
sequence, and notifies listeners. Configure via
`supervisor().configure(RecoveryConfig{...})`, install an
`ISlaveRecoveryHandler` for custom recovery, and register
`IRecoveryEventListener`s for status. `master.faults()` and
`master.statusPoller()` feed it. See AGENTS.md "EtherCAT Slave
Supervision and Automatic Recovery" for the trigger/recovery flow.

### Register-level escape hatch

When no higher-level API fits:

```cpp
master.writeRegister(slave_addr, reg_addr, value);
master.readRegister(slave_addr, reg_addr, buf, len);
master.sendDatagram(cmd, idx, adp, ado, data, len, roundtrip);
uint16_t wkc = master.lastWkc();   // 0 = slave did not answer
```

### Multiple masters

`Master` is an instance — several can coexist in one process (e.g. two
physical ports, or a simulated second bus). Each owns its interface,
queues and sub-managers. `ethercat/NetworkEmulator.hpp` and the
`slave/` stack can stand up a virtual second master for testing — see
[Slave Emulation](SlaveEmulation.md).

## SII EEPROM

Every ESC carries an EEPROM with identity strings, SyncManager/PDO
definitions and mailbox configuration — the slave's self-description.
Tether reads it during discovery (`DiscoveryOption::All`) and caches it
in `DiscoveredSlave`. The `tether/sii/` library provides the parser and
manager (`SIIParser`, `SIIManager`, `SIIReader`, `SIILogger`,
`EEPROMReactor`); `CachedSIIReader` in `ethercat/` avoids re-reading.
`tools/extract_esi` dumps the SII content as XML-style ESI — see
[Extract ESI](EXTRACT_ESI.md).

## Encapsulation and transport

EtherCAT frames normally ride Ethernet directly (EtherType `0x88A4`).
Tether also supports:

- **EtherCAT-over-UDP** (port 34980) — compile-time
  `TETHER_ENABLE_UDP_ENCAPSULATION`, runtime
  `master.setUdpEncapsulation(cfg)`. See
  [EtherCAT Encapsulation](EtherCATEncapsulation.md).
- **VLAN routing** — multiple masters or VLAN-tagged segments via
  `VLANRouter`; handled inside `setupEncapsulation`.
- **cBPF ingress filtering** — the kernel-side filter that keeps
  non-EtherCAT traffic off the socket. See
  [EtherCAT BPF Filtering](EtherCATBPFFiltering.md).
- **Proxy forwarding** — inject/consume PDO frames from a foreign
  master's process image via `master.setProxyForwarding(cfg)`.

## PDO data paths

`PDOManager` has three interaction modes — Direct, Queue, Callback —
selected per instance; see [PDO Interaction Modes](PDOModes.md) for the
decision guide and examples. Mapping itself is covered by
[Custom PDO Entries](CustomPDOEntries.md) and
[PDO Address Space](PDOAddressSpace.md); the wire-level exchange by
[Cyclic Real-time Transport](CyclicRealtimeTransport.md).

## Error handling conventions

- Most `Master`/sub-manager methods return `bool` or `tether::Result`.
- After a failed mailbox/SDO op, check `master.lastCoeSdoAbortCode()`
  (definitive slave rejection) and `master.lastWkc()` (0 = no answer).
- Cyclic health is exposed via `master.cyclicHealth()`.
- `master.requestCancel()` + `isCancelRequested()` provide cooperative
  cancellation that long mailbox waits honour.

## See also

- [PDO Interaction Modes](PDOModes.md)
- [Custom PDO Entries](CustomPDOEntries.md)
- [PDO Address Space](PDOAddressSpace.md)
- [PDOModes](PDOModes.md) · [Multi-Drive Initialization](MultiDriveInitialization.md)
- [Cyclic Real-time Transport](CyclicRealtimeTransport.md)
- [Reducing Cyclic Jitter](ReducingCyclicJitter.md)
- [Cyclic Latency Diagnosis](CyclicLatencyDiagnosis.md)
- [EtherCAT Encapsulation](EtherCATEncapsulation.md)
- [EtherCAT BPF Filtering](EtherCATBPFFiltering.md)
- [FSoE CRC Resync](FSoECrcResync.md)
- [HAL Porting Guide](HAL_PORTING_GUIDE.md)
- [Extract ESI](EXTRACT_ESI.md)
- [Cross Compiling](CrossCompiling.md)
- `include/tether/ethercat/Master.hpp` — class reference and bring-up comment
- `include/tether/ethercat/HostSetup.hpp` — host bring-up helpers
- `examples/` — every `beckhoff_*` example shows the full flow
