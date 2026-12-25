# Tether IO Protocol — Servo Testbench (`machine.servo.*`)

The Servo Magician testbench surface: analytic motion tests (circle,
step, chirp, …) executed against configured servo axes with live
ideal-vs-actual recording, stall detection, torque limits, run
persistence and retention. Served by `tether::io::servo::ServoTestService`
(`include/tether/io/ServoTestService.hpp`,
`src/io/ServoTestService.cpp`) on top of `tether::servo::TestExecutor`,
`RunStore`, `SimRig`/`DS402Rig` and the `tether::livetune` trajectory
catalog.

Schemas live in the `tether.servo.*` namespace
(`include/tether/io/ServoProfile.hpp`, `appendServoSchemas` +
`servoProfileManifest`). They merge into the same `SchemaCatalog` as the
`tether.cia402.*` machine profile — one `catalog.install(graph,
machineManifest + servoManifest)` call, exactly like
`examples/web_dashboard_example.cpp` does. `SchemaCatalog::install`
*replaces* the slot table; manifests must be merged before install, not
installed twice.

## Wire conventions

All `machine.servo.*` payloads use the shared tagged codec in
`tether/io/detail/TaggedWire.hpp` (the same encoding `machine.*` uses):

- **Tagged struct**: `count varint` then per field
  `key varint | length varint | payload`. Keys are the schema field
  numbers, emitted in ascending order.
- **Dynamic array**: `count varint` then per element
  `length varint | payload`.
- **Scalars**: little-endian fixed width (`u8`=1, `u16`=2, `u32`=4,
  `u64`/`i32`/`f64`=8 bytes; `bool`=1 byte 0/1).
- **Strings**: NUL-terminated bytes (`"text\0"`).
- **Bytes**: `length varint | raw bytes`.
- **Enums on the wire** are strings (state names), not integers.

These byte layouts are exactly what `validateSchemaValue` accepts for
the corresponding `StructEncoding::Tagged` / `DynamicArray` /
`Bytes` / `String` schema nodes — a handler that emits them passes
`Session::validateFunctionReturn` automatically.

## Functions

Roles follow the machine control matrix: `observer` < `operator` <
`technician`. Mutating functions additionally require the calling
session to hold the configured authority lease (default scope
`"machine"`, acquired via `machine.authority.acquire`) when a
`ControlAuthority` is attached. Rate limits (minimum interval between
calls, per function) are enforced server-side; a rejection returns
`success=false` with a `"rate limited"` message, not a transport error.

| Function | Role | Lease | Rate limit | Parameters → Return |
|---|---|---|---|---|
| `machine.servo.capabilities` | observer | — | — | → `CapabilitiesV1` |
| `machine.servo.tests.list` | observer | — | — | → bare `TestSpecV1[]` array |
| `machine.servo.axes.get` | observer | — | — | → `AxesResultV1` |
| `machine.servo.axes.configure` | technician | yes | 200 ms | `AxesConfigureRequestV1` → `AxesConfigureResultV1` |
| `machine.servo.validate` | observer | yes | 50 ms | `TestConfigV1` → `ValidationReportV1` |
| `machine.servo.arm` | technician | yes | 100 ms | `TestConfigV1` → `ControlResultV1` |
| `machine.servo.start` | technician | yes | 100 ms | → `ControlResultV1` |
| `machine.servo.pause` | technician | yes | — | → `ControlResultV1` |
| `machine.servo.resume` | technician | yes | — | → `ControlResultV1` |
| `machine.servo.abort` | technician | yes | — | `reason?` string → `ControlResultV1` |
| `machine.servo.override.set` | technician | yes | 20 ms | `factor f64` → `ControlResultV1` |
| `machine.servo.torquelimit.set` | technician | yes | 50 ms | `axis u8`, `percent f64` → `ControlResultV1` |
| `machine.servo.status` | observer | — | — | → `ExecStatusV1` |
| `machine.servo.runs.list` | observer | — | — | → `RunListV1` |
| `machine.servo.run.info` | observer | — | — | `run_id u64` → `RunInfoV1` |
| `machine.servo.run.export` | observer | — | — | `run_id u64`, `cursor? u64`, `max_bytes? u64` → `RunExportV1` |
| `machine.servo.run.delete` | technician | — | — | `run_id u64` → `ControlResultV1` |
| `machine.servo.run.pin` | operator | — | — | `run_id u64`, `pinned bool` → `ControlResultV1` |
| `machine.servo.run.compare` | observer | — | — | `CompareRequestV1` → `CompareResultV1` |
| `machine.servo.tune.analyze` | observer | — | — | `run_id u64`, `axis u64` → `TuneReportV1` |
| `machine.servo.heatmap.build` | observer | — | — | `HeatmapRequestV1` → `HeatmapGridV1` |
| `machine.servo.storage.get` | observer | — | — | → `StorageStatusV1` |
| `machine.servo.storage.configure` | technician | — | — | `max_runs?`, `max_total_bytes?`, `max_age_days?` u64 → `StorageStatusV1` |

`run.delete`, `run.pin` and `storage.configure` are retention/admin
operations — they require a role but **not** the motion lease (they
do not move the machine). Everything that can move an axis or change
the envelope requires the lease.

### `ControlResultV1` (shared verb result)

| Key | Type | Meaning |
|---|---|---|
| 1 | bool | `ok` — verb accepted |
| 2 | u64 | `run_id` — active run id (0 when none) |
| 3 | string | `state` — executor state after the call |
| 4 | string | `message` — detail or rejection reason |
| 5 | f64 | `applied_value` — numeric echo for set-verbs (override factor, torque %, 0/1 for pin) |

State names (`ExecStatusV1.state`, `ControlResultV1.state`):
`idle`, `armed`, `running`, `paused_user`, `stall_frozen`,
`completing`, `completed`, `aborted`, `faulted`.

End-state names (`RunListEntryV1.end_state`, `RunInfoV1.end_state`):
`none`, `completed`, `aborted_user`, `aborted_stall`, `aborted_lag`,
`faulted`, `interrupted`.

## Schema payloads

Field numbers below are the tagged-struct keys. `?` = optional field
(presence-checked by clients; encoders may omit empties where the
schema allows).

### `CapabilitiesV1`

| Key | Type | Meaning |
|---|---|---|
| 1 | u8 | `axis_count` |
| 2 | u32 | `schema_version` (`kServoProfileVersion`) |
| 3 | string[] | `axis_names` |
| 4 | string[] | `test_kind_names` |
| 5 | string | `data_dir` — run-store root |

### `TestSpecV1` (element of the `tests.list` array)

| Key | Type | Meaning |
|---|---|---|
| 1 | string | `kind` — stable wire id (`step`, `circle`, …) |
| 2 | string | `name` — unique catalog name |
| 3 | string | `title` |
| 4 | string | `description` |
| 5 | u8 | `min_axes` |
| 6 | u8 | `max_axes` |
| 7 | bool | `coordinated` — single shared τ |
| 8 | `TestParamV1[]` | `params` — form-generation specs |
| 9 | string[] | `recommended_plots` |
| 10 | string[] | `recommended_metrics` |

`TestParamV1`: `{1 key str, 2 label str, 3 unit str, 4 min f64,
5 max f64, 6 default f64, 7 integer_only bool}`.

### `TestConfigV1` (arm/validate argument)

| Key | Type | Meaning |
|---|---|---|
| 1 | string | `kind` — must match a `TestSpecV1.kind` |
| 2 | u8[] | `axes` — commanded axis indices (1..3, within `min/max_axes`) |
| 3 | u8[] | `observe_axes` — recorded-only axes |
| 4 | f64[3] | `center_mm` — geometry center (u,v,w) |
| 5 | `{key str, value f64}[]` | `params` — overrides vs `TestParamV1` defaults; unknown keys rejected |
| 6 | f64 | `duration_sec` |
| 7 | f64 | `sample_rate_hz` |

Executor-private params `torqueLimitPctAxis<N>` are stripped before
trajectory validation — use `torquelimit.set` for live changes.

### `ValidationReportV1`

| Key | Type | Meaning |
|---|---|---|
| 1 | bool | `ok` |
| 2 | string[] | `violations` |
| 3 | f64 | `peak_vel_mm_per_sec` |
| 4 | f64 | `peak_accel_mm_per_sec2` |
| 5 | f64 | `duration_sec` |
| 6 | u64 | `est_samples` |

### `AxesResultV1` / `AxesConfigureRequestV1` / `AxesConfigureResultV1`

`AxesResultV1` = `{1 AxisInfoV1[]}`.
`AxisInfoV1` = `{1 name str, 2 ScalingV1, 3 AxisLimitsV1, 4 AxisFeedbackV1}`.

`ScalingV1` = `{1 mm_per_revolution f64, 2 counts_per_revolution f64,
3 gear_ratio f64, 4 direction i32 (±1), 5 counts_per_mm f64 (derived,
read-only)}`.

`AxisLimitsV1` = `{1 min_position_mm, 2 max_position_mm,
3 max_velocity_mm_per_sec, 4 max_acceleration_mm_per_sec2,
5 max_torque_percent, 6 following_error_abort_mm,
7 stall_torque_fraction, 8 stall_velocity_eps_mm_per_sec,
9 stall_pause_after_ms, 10 stall_abort_after_ms}` — all f64, **all
required** when a limits object is sent (missing fields reject the
request; there is no partial update).

`AxisFeedbackV1` = `{1 position_mm f64, 2 velocity_mm_per_sec f64,
3 torque_percent f64, 4 enabled bool, 5 faulted bool,
6 statusword_raw u16}`.

`AxesConfigureRequestV1` = `{1 axis u8, 2 ScalingV1?, 3 AxisLimitsV1?}` —
at least one of scaling/limits required.
`AxesConfigureResultV1` = `{1 applied bool, 2 errors string[]}`.

### `ExecStatusV1` (status signal payload + `status` return)

| Key | Type | Meaning |
|---|---|---|
| 1 | string | `state` — see names above |
| 2 | u64 | `run_id` — **0 once the run seals** (status tracks the active run only) |
| 3 | f64 | `tau_sec` |
| 4 | f64 | `duration_sec` |
| 5 | f64 | `speed_override` |
| 6 | u8[] | `stalled` — per-axis 0/1 |
| 7 | u8[] | `frozen` — per-axis 0/1 |
| 8 | f64[] | `torque_limit_percent` — per-axis applied limits |
| 9 | string | `end_reason` — terminal detail, empty while live |
| 10 | u64 | `sample_count` — active run rows (0 after seal) |

### `RunListV1` / `RunInfoV1`

`RunListV1` = `{1 RunListEntryV1[]}` — newest first.
`RunListEntryV1` = `{1 run_id u64, 2 started_us u64, 3 ended_us u64,
4 end_state str, 5 test_name str, 6 axis_count u8, 7 sample_count u64,
8 total_bytes u64, 9 pinned bool, 10 partial bool}`.

`RunInfoV1` = `{1 run_id u64, 2 started_us u64, 3 ended_us u64,
4 end_state str, 5 pinned bool, 6 partial bool, 7 sealed bool,
8 TestConfigV1, 9 speed_override_final f64,
10 torque_limit_percent_per_axis f64[], 11 sample_count u64,
12 metric_scalars {key str, value f64}[],
13 metric_texts {key str, value str}[],
14 events {timestamp_us u64, kind str, detail str}[]}`.

### `RunExportV1`

| Key | Type | Meaning |
|---|---|---|
| 1 | bytes | `chunk` — raw `RunSample` rows, fixed stride, **byte-identical to the `.bin` payload** |
| 2 | u64 | `next_cursor` — row offset for the next call |
| 3 | u64 | `total_rows` |
| 4 | bool | `done` |

`run.export(run_id, cursor=0, max_bytes=262144)`: returns up to
`min(max_bytes, 512 KiB)` worth of rows per call (server-side cap keeps
the response under the 1 MiB message limit). Loop on `next_cursor`
until `done`.

`RunSample` wire layout (144 bytes, little-endian, no padding tricks —
see `include/tether/servo/RunRecord.hpp`):

| Offset | Size | Field |
|---|---|---|
| 0 | 8 | `timestampUs` u64 |
| 8 | 8 | `tauSec` f64 |
| 16 | 24 | `idealPosMm[3]` f64 |
| 40 | 24 | `actualPosMm[3]` f64 |
| 64 | 24 | `actualVelMmPerSec[3]` f64 |
| 88 | 24 | `torquePercent[3]` f64 |
| 112 | 24 | `lagMm[3]` f64 |
| 136 | 1 | `stallMask` u8 (bit i = axis i) |
| 137 | 1 | `freezeMask` u8 |
| 138 | 6 | tail padding to 8-byte alignment |

### `StorageStatusV1` / `CompareResultV1`

`StorageStatusV1` = `{1 data_dir str, 2 StoragePolicyV1, 3 used_bytes u64,
4 run_count u64}`.
`StoragePolicyV1` = `{1 max_runs u64, 2 max_total_bytes u64,
3 max_age_days u32, 4 used_bytes u64, 5 run_count u64}`.

`CompareRequestV1` = `{1 run_ids u64[]}` (2..16 runs).
`CompareResultV1` = `{1 metric_keys str[], 2 run_ids u64[],
3 rows {run_id u64, values f64[]}[]}` — `values[i]` aligns with
`metric_keys[i]`; NaN marks "metric absent for that run".

### `TuneReportV1`

`machine.servo.tune.analyze(run_id, axis)` runs LiveTune
`SystemIdentifier` server-side over the run's recorded
ideal/actual/velocity/torque series for one axis (stride-decimated to
≤32768 samples) and returns the identification results as flat
metric pairs — same `{key, value}` scalar/text encoding as
`RunInfoV1.metric_scalars`/`metric_texts`.

`TuneReportV1` = `{1 run_id u64, 2 axis u64, 3 scalars MetricScalarV1[],
4 texts MetricTextV1[]}`.

Scalar keys (all under `tune.`):

| Prefix | Keys |
|---|---|
| `tune.delay.*` | `transportSec`, `confidence`, `riseTimeSec`, `settlingTimeSec`, `overshootPct`, `crossCorrelation`, `valid` (0/1) |
| `tune.friction.*` | `coulomb`, `viscous`, `stribeckVelocity`, `rSquared`, `residualRMS`, `asymmetryRatio`, `symmetric` (0/1), `valid` (0/1) |
| `tune.tracking.*` | `overallScore`, `stabilityScore`, `responseScore`, `accuracyScore`, `steadyStateErrorMm`, `riseTimeSec`, `settlingTimeSec`, `overshootPct`, `dampingRatio`, `naturalFrequencyHz`, `suggestedKp/Ki/Kd` |
| `tune.dynamics.*` | `systemOrder`, `gain`, `timeConstantSec`, `naturalFrequencyHz`, `dampingRatio`, `bandwidthHz`, `phaseMarginDeg`, `gainMarginDb`, `valid` (0/1) |
| `tune.samplesUsed` | number of decimated samples fed to the identifier |

Text keys: `tune.friction.model` (best friction model name),
`tune.tracking.advice`, `tune.tracking.issues`,
`tune.tracking.recommendations`.

Note: `torquePercent` is used as the force proxy for the friction fit
and `tauSec` as the time base — results are diagnostic/display-only,
not physical-unit-accurate.

### `HeatmapRequestV1` / `HeatmapGridV1`

`machine.servo.heatmap.build(request)` aggregates samples from sealed
runs into a 2-D workspace performance grid (LiveTune `Heatmap2D`).

`HeatmapRequestV1` = `{1 run_ids u64[] (empty = all retained, newest
first, max 32), 2 plane u64 (0=XY 1=XZ 2=YZ), 3 metric u64
(0=mean tracking error [mm], 1=max tracking error [mm],
2=achieved speed [mm/s]), 4 resolution_mm f64 (0 = auto ~48 cells across
the span), 5 max_samples u64 (per-run cap, 0 = 50000)}`.

`HeatmapGridV1` = `{1 plane u64, 2 metric u64, 3 rows u64, 4 cols u64,
5 min_u f64, 6 max_u f64, 7 min_v f64, 8 max_v f64,
9 values f64[] (row-major; NaN = fewer than 3 samples in the cell —
encoded as `F64GridArrayV1`, a dedicated node capped at 70000 elements;
the shared `F64ArrayV1` only allows 16),
10 samples_used u64, 11 cells_valid u64, 12 run_count u64}`.

Bounds come from the **observed** position range of the aggregated
samples (padded), not the configured envelope. A plane axis with no
finite data collapses to a degenerate strip — single-axis machines get
a 1-D error-vs-position profile on XY/XZ. The u axis must have data or
the call fails. Grid size is capped at 256×256 cells; total fed samples
at 1M.

## Signals

| Signal | Payload | Notes |
|---|---|---|
| `machine.servo.status` | `ExecStatusV1` tagged struct, polled | Latest executor state; use for UI polling |
| `machine.servo.trace` | `Binary` — concatenated raw `RunSample` rows | Ring-bound stream source (`VarRingStreamSource`); rows are byte-identical to `run.export` chunks and `.bin` payloads. Only `io::Server` hosts bind ring sources; the Drogon WS path uses the polled status/trace signal. Empty while idle. |

## Persistence format (`<dataDir>/servo-runs/`)

`RunStore` treats its constructor argument as the **parent** directory
and appends `servo-runs/` internally — pass `--servo-data-dir X` and
runs land in `X/servo-runs/`.

Per run `run-<id>`:

- `run-<id>.bin` — `BinHeader` (24 bytes: magic, version, header size,
  row count, reserved — see `RunStore.cpp`) followed by fixed-stride
  `RunSample` rows. **Byte-identical to `run.export` chunk payloads.**
- `run-<id>.hdr` — JSON document mirroring `RunInfoV1` fields (config,
  events, metrics, flags). Rewritten atomically (temp + rename) at arm,
  on events, and at seal.

Lifecycle: files are created at `arm()`; a writer thread flushes sample
batches (~2×/s) so `tick()` stays allocation-free; headers rewrite at
seal. On startup `recoverFromDisk()` scans the directory:

- Complete sealed runs reload verbatim — `run.export` reproduces the
  exact bytes written before shutdown.
- Runs found unsealed (crash/kill mid-run) are marked `sealed` with
  `end_state=interrupted`, `partial=true`, torn trailing `.bin` rows
  truncated.
- Unparseable filesets are renamed `*.corrupt`, never silently dropped.
- Retention (`StoragePolicy`: `maxRuns`/`maxTotalBytes`/`maxAgeDays`)
  evicts oldest **unpinned** runs; `run.pin` exempts a run. Disk-full
  degradation never crashes an active run.

`run.info` field 4 reports the recovered `end_state`; field 6 `partial`
flags metrics computed on incomplete data.

## Example server

`examples/web_dashboard_example.cpp` enables the testbench by default
(`--no-servo-test` to disable) with `--axes N` (default 3, max
`kMaxServoAxes`) and `--servo-data-dir PATH` (default `./servo-data`).
The sim rig uses `SimulatedCiA402Drive` with `servoDynamics=true` —
CSP targets are tracked by a PD loop with torque saturation, so
ideal-vs-actual error, torque readings and stall detection are
meaningful. The service ticks at 1 kHz via `setTickerHz`.

## Client notes

- `tests.list` returns a **bare `DynamicArray`** of `TestSpecV1`, not a
  tagged struct — decode `[count varint][len varint][payload]*` directly.
- `axes.configure` limits objects must include **all ten** fields;
  there is no sparse/partial update on the wire.
- `status` clears `run_id`/`sample_count` at seal — poll `runs.list` /
  `run.info` for finished-run details.
- Rate limits are per-function-name and measured on the service clock
  (`setNowFn` injectable; steady_clock in production).
