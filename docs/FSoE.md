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

## Beckhoff TwinSAFE terminals (EL19xx / EL29xx)

Findings from live bring-up against an EK1100 chain with EL1904
(safe input) and EL2904 (safe output), via `SafetyTerminal.hpp` and
`examples/beckhoff_safety_monitor.cpp`.

### Bring-up

- **Safety address** is the DIP-switch value, readable at CoE
  `0xF980:1` (u16). `--safety-addr 111` for the EL2904 (`0x006F`),
  `2` for the EL1904.
- **The Parameter phase must declare exactly the SR-AppParam length
  the slave expects — 8 bytes for EL19xx/EL29xx** (14-byte Parameter
  PDU: 2 comm-len + 2 watchdog + 2 app-len + 8 app-params).
  `SafetyTerminal::configure` defaults `app_parameters` to 8 zeroed
  bytes for Beckhoff vendor (`0x00000002`) slaves when the config
  leaves it empty.
  - Wrong declared *length* → slave echoes Parameter politely, then
    `Reset/InvalidCommand(0x01)` on the first ProcessData (or mid-
    Parameter past ~PDU 14 for oversized payloads).
  - Right length, wrong *content* → `Reset` with `data[0]=0x0E`,
    Beckhoff's documented "module error detected on EL290x".
- Result: **EL1904 runs fully operational** (cyclic ProcessData,
  live input bits). **EL2904 holds a stable Data-state connection
  but replies `FailSafeData` indefinitely** — correct behaviour, see
  below.

### EL2904 process image (verified via PDO assign/map SDOs)

- `0x1C12` = `0x1600` + `0x1601` → SM2 is 8 bytes:
  - `0x1600` (6 B): `0x7000:1` cmd (8b), `0x7001:1–4` the four safe
    output bits, 4-bit pad, `0x7000:2` CRC0 (16b), `0x7000:3` ConnID.
  - `0x1601` (2 B, SM2 tail): `0x7010:1–4` standard outputs + 12-bit
    pad. Poked via `rawOutput()[6..7]` — note `exchangeViaPDO`
    zero-fills the tail, so std bytes must be re-poked *after* each
    `exchange()` (`--std-bytes`).
- `0x1C13` = `0x1A00` → SM3 is 6 bytes: `0x6000:1` cmd, **8-bit pad
  (the data byte carries nothing on a pure output terminal)**,
  `0x6000:3` CRC0, `0x6000:4` ConnID. There is no status/ack bit in
  the slave→master direction; FailSafeData data byte is always 0.

### Observed CoE objects (EL2904, rev 0x00130000)

- `0x8000` — 4×u8 safety params (standard-outs/current-measure/test
  flags): all zero, **read-only** (`0x06010002` on write).
- `0x800E` — 16×u16 live status/diagnosis array; entries changed
  after the latch event (`:3` `0x6002`→`0xA002`, `:4` `0xE003`→
  `0xF003`).
- `0xA000` — 2×u16 live status (`0x0000`/`0x00E0` → `0x0004`/`0x0020`
  after latch).
- `0xF000`, `0xF008`, `0xF010`, `0xF050` — `0xF050:1`=`0x00000122`,
  `0xF050:2`=200 (watchdog ms), `0xF010:2`=200.
- `0xF880` — `:1` u32 `0x00260988` (same value as `0xF980:2`),
  `:2`=`0x1021`, `:3`=`0x0914`. **Writable but guarded**: write aborts
  `0x08000021` (local control) in both OP and SafeOp regardless of
  value — the formal parameter-injection path the TwinSAFE logic
  terminal would use.
- `0xF008` — u32, **writable** (verified: write + read-back). Its
  role is unknown (possibly a command/mode register); keep it at 0 —
  the EL1904 reads `0`.
- `0xF980` — `:1` safety address, `:2` 4-byte connection parameter.
- `0x6000`/`0x7000`/`0x7001`/`0x7010` — the PDO-mapped objects above,
  SDO-readable, output objects SDO-write-rejected.
- `0x10E0` (store code / project CRC) and `0x10F3` (diagnosis
  history) do **not** exist on this unit.

EL1904 (the fully operational input terminal) for comparison:
`0xF880:1`=`0xF980:2`=`0x0011D6B0` (device-specific, no `:2`/`:3`),
`0x8000` has only `:1`, `0xA000` identical baseline, `0xF008`=`0`.
It runs cyclic ProcessData with the same empty parameterization —
"no stored project" alone does not block an *input* terminal; the
output terminal's extra gate is a terminal error and/or the missing
ErrAck.

### App-parameter content validation

The slave validates app-param content incrementally during the
Parameter echo. Accepted: `00*8` and `2110140988092600` — the latter
is exactly `[0xF880:2 LE][0xF880:3 LE][0xF880:1 LE]`, i.e. the
slave's *stored* parameter blob echoed back. Rejected mid-Parameter
with `0x0E`: `8809260021101409` (same words, u32 first) and
`6F00...`. Even with the matching stored blob the slave stays in
FailSafeData — parameter content is necessary-but-not-sufficient.

### The pad nibble is live — and can latch the terminal

The 4 "padding" bits in the master→slave data byte are strictly
validated by the slave: data byte `0xFF` *and* `0x10` alone each made
the EL2904 **stop updating SM3 entirely** (frozen last frame, then
zeros) immediately after the first ProcessData — a latched internal
terminal error (Diag 3 lit + Diag 4 flashing = µC1 fault per the
EL2904 manual). It survives AL-INIT transitions and an ESC reset
(`0x0040` 'R','E','S'); `0x0041` (μC/PDI reset) is write-protected
and `0x1011` is absent. **Only a power cycle revives it.** Keep the
upper nibble at 0 (`--out-byte` ≤ `0x0F`) — there is no hidden
ErrAck bit in the pad nibble.

Ruled out while probing: driving `0x1601` standard outputs
(`--std-bytes`) is ignored because stored param "Standard outputs
active"=0; the master sending FailSafeData (`--failsafe`) changes
nothing; `0xF880` writes are rejected with `0x08000021` (local
control) in both OP and SafeOp.

### Why the EL2904 stays in FailSafeData

Per Beckhoff docs + the Synapticon FSoE FAQ (which describes this
exact symptom): TwinSAFE app params are **not stored** in the I/O
terminal — the TwinSAFE logic terminal (EL6900/EL6910) distributes
them to the terminals in the Parameter phase at *every* connection
start, and a failure **ErrAck** (plus `Run`) is required at startup
— driven via TwinSAFE group alias ports, not the FSoE payload. The
stored safety params (`0x8000`) are CoE read-only and no valid
project CRC exists on the device, so outputs hold safe state by
design.

Two more manual facts that matter here:

- **"Error acknowledge active" (default `false`)**: "terminal errors
  can only be reset by switching the power supply off and on again."
  Any latched terminal error (e.g. missing field voltage on the
  power contacts, output faults — Diag 2 flash codes 1–6) therefore
  holds the terminal in FailSafeData *permanently* until a power
  cycle with the fault removed. The EL2904 needs 24 V field voltage
  (Up) on its power contacts for output supervision; a bench setup
  without Up hits exactly this.
- Diag LEDs: Diag 1 (green) = TwinSAFE interface "in preparation",
  Diag 2 (red) = output/field-voltage errors (flash codes), Diag 3+4
  (red) = internal terminal faults (Diag 3 lit + Diag 4 flashing =
  µC1 error code + argument — the latch signature).

Remaining open vectors for unlocking outputs without a logic
terminal: writing the guarded `0xF880` parameter block (needs the
right unlock condition), or a valid project CRC — both normally
produced only by a TwinSAFE project activation.

### Monitor diagnostic flags (all in `beckhoff_safety_monitor`)

`--device`, `--safety-addr`, `--conn-id`, `--safe-in/out-bytes`,
`--safety-level`, `--watchdog-ms`, `--app-params "AA BB"`,
`--out0`, `--out-byte`, `--std-bytes "AA BB"`, `--failsafe`,
`--sdo-write IDX:SUB:HEX`, `--apwr ADO:HEX`, and debug channels
`fsoe`, `fsoe-raw` (wire hex), `fsoe-sequence`, `fsoe-crc`,
`coe-reads` (extended object/PDO-map dump).

## See also

- [FSoE CRC Resync](FSoECrcResync.md) — native CRC resynchronization
  deep-dive
- [EtherCAT Stack](EtherCATStack.md) — PDO exchange, cyclic loops, DC
- [CiA Profiles & Drive Wrappers](CiAProfiles.md) — Synapticon wrapper,
  `DS402Master` cyclic tasks
- `examples/synapticon_fsoe_only.cpp`, `synapticon_cst_fsoe.cpp`,
  `as715n_sine_motion_fsoe_native.cpp`, `beckhoff_safety_monitor.cpp`
- `include/tether/fsoe/` — per-header comments are thorough
