# Fail-Safe over EtherCAT (FSoE)

`include/tether/fsoe/` (namespace `FSoE`, plus `FSoE::Synapticon`) is
Tether's implementation of the FSoE black-channel safety protocol
(ETG.5100) — safety-related communication up to SIL3/PLe carried inside
ordinary EtherCAT frames. It covers both ends: the **master side** that
drives the FSoE state machine, the **slave side** for emulation and
testing, and the **tooling** for relays, monitors and wire debugging.

FSoE is *not* the same as the drive's CiA402 state machine — a drive can
be in Operation-enabled while its FSoE channel is in FailSafe. The two
safety layers are independent and both must be healthy for a motion
command to be safe.

## The two ways FSoE rides the bus

FSoE PDUs travel inside the EtherCAT process image, so there are two
integration styles:

1. **Inside the PDO mapping** — the FSoE command/response bytes are
   fields of dedicated safety PDOs (e.g. Synapticon SOMANET RxPDO
   `0x1700` / TxPDO `0x1B00`). Your cyclic task reads the command you
   wrote and decodes the slave's status every cycle. This is how the
   Synapticon examples work — see below.
2. **Managed connections** — `FSoEMaster` owns `FSoEMasterConnection`
   objects that implement the full master-side protocol state machine
   (Reset → Session → Connection → Parameter → Data) for you, either
   inline in the PDO exchange or on a dedicated thread.

## Synapticon SOMANET SafeMotion (recommended path)

The SOMANET drives used on Tether machines expose FSoE through fixed
PDO layouts and a vendor "SafeMotion" layer that Tether implements in
`fsoe/Synapticon/SafeMotionFSoE.hpp`:

- `MainInstance` — the master-side FSoE state machine, driven once per
  cyclic cycle. It builds the command frame into the RxPDO and parses
  the status frame from the TxPDO.
- `MainConfig` — slave/safety addresses, connection ID, watchdog,
  frame variant (`LW1` 31-byte vs `LW2` 35-byte status frames).
- `SafeMotionServoEmulator` / `ServoEmulatorConfig` — the slave-side
  emulation used in tests (safe position/velocity monitoring, STO/SS1/
  SS2/SOS/SLS/SBC gating, restart-acknowledge handling, CRC-model
  quirks).
- `MainLoopFeature` — an `ICyclicTask` that runs `MainInstance` inside
  a `DS402Master` cyclic loop.
- `FSoEPDODecoder` / `FSoEDebug` — decode and pretty-print the PDO
  frames; `FSoEMotionGate` gates motion on the safety state.

```cpp
#include "tether/fsoe/Synapticon/SafeMotionFSoE.hpp"

EtherCAT::Drives::Synapticon::SafeMotion::MainConfig cfg;
cfg.slave_address    = 0x0001;
cfg.safety_address   = 0x0001;
cfg.connection_id    = 0x1234;
cfg.watchdog_time_ms = 15;          // ms
cfg.feature_enabled  = true;
cfg.frame_variant    = EtherCAT::Drives::SynapticonPDO::FSoEFrameVariant::LW1;

EtherCAT::Drives::Synapticon::SafeMotion::MainInstance fsoe(cfg);
```

The canonical example is `examples/synapticon_fsoe_only.cpp`: it maps
**only** the safety PDOs (`0x1700`/`0x1B00`, no CiA402 process data) via
`configureMultiPDOs`, creates the `MainInstance`, runs it as a cyclic
task, and prints `getStatus()`/`getStats()` diagnostics. Related:
`synapticon_cst_fsoe.cpp` (FSoE alongside cyclic torque), and
`as715n_sine_motion_fsoe_native.cpp` for the AS715N variant.

Debug tracing is compile-free — runtime flags:

```
--debug fsoe        # high-level protocol trace
--debug fsoe-frame  # decoded PDO struct fields (on change)
--debug fsoe-raw    # trace + raw frame hex dumps (on change)
--debug fsoe-wire   # every-cycle wire dumps (firehose)
```

## `FSoEMaster` — generic master connections

For devices without a vendor SafeMotion layer, `FSoEMaster`
(`FSoEMaster.hpp`) manages a set of `FSoEMasterConnection`s, each a
complete master-side protocol engine with phase timeouts, watchdog,
CRC verification and recovery:

```cpp
FSoE::FSoEMaster master;

FSoE::MasterConnectionConfig cfg;
cfg.slave_addr            = 0x0001;
cfg.slave_safety_addr     = 0x0001;
cfg.connection_id         = 0x1234;
cfg.master_addr           = 0x0001;
cfg.watchdog_timeout_ms   = 200;
cfg.safety_level          = FSoE::SIL::SIL2;
cfg.input_size            = 14;    // safe-data bytes
cfg.output_size           = 14;
cfg.fail_safe_values      = { /* values sent on fail-safe */ };
cfg.app_parameters        = { /* Parameter-state app params */ };
cfg.auto_recovery_enabled = true;

int id = master.addConnection(cfg);
master.startAll();
```

Per-cycle or per-tick:

```cpp
master.update(current_time_ms);
bool ok = master.allOperational();   // every connection in Data state
bool fs = master.anyFailSafe();      // any channel in FailSafe
std::string diag = master.getDiagnostics();
```

Two transport modes:

- **Inline** — `master.enableInlineMode(regionMgr, scheduler)` maps each
  connection's FSoE PDU into the PDO regions via `PDORegionManager` and
  runs updates on the `CyclicTaskScheduler`. Preferred: FSoE shares the
  cyclic exchange, no extra wire traffic.
- **Dedicated thread** — `master.startDedicatedThread(transport,
  cycle_us)` runs a separate `RealtimeLoop` sending FSoE-only frames
  over an `IPDOTransport`.

`FSoEMasterConnection` exposes `getStatus()` (`MasterConnectionStatus`:
state, error code, session IDs, watchdog counter, `isOperational()`,
`isFailSafe()`) and `getStats()`, plus state-change/error callbacks
configured through the connection.

## `FSoESlave` — slave-side implementation

`FSoESlave` (`FSoESlave.hpp`) is the slave half of the protocol — used
by the emulators and by `slave/`-style test rigs. Configure with
`FSoESlaveConfig` (addresses, connection ID, SIL level, timeouts, safe
data sizes, fail-safe values, expected app parameters), then
`initialize()` and feed it frames. `SafeMotionServoEmulator::
toSlaveConfig()` converts the Synapticon emulator config into a
`FSoESlaveConfig`.

## Toolbox classes

| Class | Purpose |
|---|---|
| `FSoECRC` | CRC-16 per ETG.5100 §8.1.3.2 (custom per-byte update, two lookup tables, final XOR) |
| `FSoEDefs` | Command/state/error enums, `ConnectionState`, `ErrorCode`, `SIL` levels |
| `FSoEHelpers` | `fsoeCommandName()`, frame decode helpers |
| `TypedProcessData` | Typed safe-data encode/decode |
| `EmulatedChannel` | One FSoE channel living at byte offsets inside a shared PDO region (e.g. ESC211 SafetyPDU); master/slave sides share it through a mutex mailbox, auto-detecting the command offset |
| `FSoEChannelMonitor` | Per-channel connection-state tracking for black-channel relays — derives `ConnectionState` from the wire command byte |
| `FSoEFrameFilter` / `NoFSoEFilter` | Per-channel serialized frame filter adapting a slave's wire-frame variant to what the master's connection slot expects |
| `FSoERewriter` | Active black-channel bridge: extracts (command, safe data, Conn_Id) and re-serializes with a fresh CRC chain matching the receiving peer — for peers whose CRC chaining models differ |
| `FSoESafetyAddressResolver` | Recovers a slave's actual connID/safety address by brute-forcing the 65536 candidates against a CRC-rejected frame |
| `FSoEStatistics` | Frame/error counters |
| `FSoEDriveEmulator` (Synapticon) | Drive-level FSoE emulation |

## Caveats

- **CRC chaining models differ between vendors.** Some masters (e.g.
  ESC211) reset the CRC chain at state transitions; spec-conformant
  slaves inherit it across directions. `FSoERewriter`, the emulator's
  `reset_crc_on_state_transition`, and `FSoECrcResync.md` exist because
  of this — check which model your peer uses before debugging "CRC
  error" storms.
- **LW1 vs LW2 frame variants must match.** The status-frame size
  (31 vs 35 bytes, 14 vs 16 safe-data bytes) is configured on both
  sides (`frame_variant`, `safe_input_size_override`); a mismatch
  shifts every field.
- **`slave_response_delay_cycles` matters.** The slave's TxPDO always
  lags the master's RxPDO by ≥1 EtherCAT cycle; Synapticon runs FSoE
  slower still (~8 cycles). The master skips RX processing for this
  many cycles after a command change to avoid spurious fail-safes.
- **Sequence numbers**: ETG.5100 starts at 1, but some slaves expect
  `initial_seq_no = 0` for the initial Reset — both configs expose it.
- **Watchdog**: FSoE has its own watchdog independent of the drive's —
  a stalled cyclic loop puts the channel in FailSafe even if the drive
  stays enabled.
- **Bit polarity**: `command_active_high`, `invert_sto`, `invert_sos`
  exist because real devices disagree on whether demanded-function
  bits are one-active or zero-active.
- FSoE status is **evidence, not proof** — a passing channel does not
  by itself make a machine safety-rated; the safety concept (what the
  functions gate, diagnostics, proof tests) is an engineering exercise
  on top of this protocol layer.

## See also

- [FSoE CRC Resync](FSoECrcResync.md) — native CRC resynchronization
  deep-dive
- [EtherCAT Stack](EtherCATStack.md) — PDO exchange, cyclic loops, DC
- [CiA Profiles & Drive Wrappers](CiAProfiles.md) — Synapticon wrapper,
  `DS402Master` cyclic tasks
- `examples/synapticon_fsoe_only.cpp`, `synapticon_cst_fsoe.cpp`,
  `as715n_sine_motion_fsoe_native.cpp`, `beckhoff_safety_monitor.cpp`
- `include/tether/fsoe/` — per-header comments are thorough
