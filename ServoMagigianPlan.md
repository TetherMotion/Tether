# Servo Magician — Implementation Plan

A servo-drive testing, visualization, and tuning workbench for the Tether IO
server + TetherWebUI, implemented as a first-class "view" (shell activity)
of the Tether Web UI, peer to the PLC IDE.

**Audience:** a junior developer implementing this end-to-end. Every step
names exact files, classes, wire formats, and acceptance criteria. Read the
"Orientation" part first; implement milestones strictly in order M0 → M8.

**Scope of the feature (user requirements, restated):**

1. "Servo Magician" is one view of the Tether Web UI; the PLC view is
   another. It uses "targeted sections" like the PLC UI (activity → sections
   two-level navigation).
2. Plotting is VolcanoPlot-over-WebGPU everywhere (the vendored WASM bundle
   already in TetherWebUI).
3. X/Y and X/Y/Z plots for multiple servo axes; geometry and position are
   entered interactively.
4. A large library of automatic tests (e.g. circles for precision).
   **Tether itself** implements the motion generators; tests are callable
   from the UI.
5. Live **and** historical curve viewing: ideal-vs-actual, time-series
   deviation plots, and whatever fits each test.
6. Automatic evaluation by metrics (reuse what Tether already has —
   LiveTune).
7. Numerical **and** visual comparison of multiple runs.
8. Works for 1..3 axis systems.
9. User-specified **hard limits** so the machine can never run into a wall
   at speed.
10. Low-speed "geometry check" motion with **live speed override**.
11. **Live torque-limited** motion (with speed override) so little energy
    is expended.
12. Stall awareness: if an axis does not move because max torque is
    insufficient, the motion target must **not** keep advancing — the
    executor registers the stall and auto-pauses the trajectory clock,
    per-axis where applicable.
13. User-entered gear ratios / unit conversion (rotations per mm, counts
    per revolution, direction) so real CNC-like machines move correctly.
14. **Persistence**: recorded runs (with config, samples, metrics, events)
    survive server restarts — decided by the user; see 2.8.
15. **Module reuse rule (user command)**: anything generally reusable
    **shall** be implemented as a feature of the appropriate existing
    Tether module — LiveTune for test/metrics/analysis math, `tether::motion`
    for motion-control primitives — not buried in the servo layer. The new
    `tether::servo` module is thin glue: execution engine, rig abstraction,
    recording/persistence, IO surface. When a needed function is missing or
    is trapped inside an offline tool (e.g. MachineTester's driver), the
    junior dev is explicitly mandated to **add the feature to the
    appropriate module** (extending that module's own tests), then consume
    it. See 2.0.

---

## Part 0 — Orientation: what already exists

Do not re-invent anything in this section. Read these files before writing
code; the plan references them by path throughout.

### 0.1 Repositories and build

| Repo | Path | Role |
|------|------|------|
| Tether | `~/dev/Tether` | C++23 server, IO protocol, motion, LiveTune |
| TetherWebUI | `~/dev/TetherWebUI` | Vite + TypeScript + Lit frontend |
| VolcanoPlot | `~/dev/VolcanoPlot` | Vulkan/WASM plot engine (web bundle is vendored into TetherWebUI) |

Tether build rules (from `AGENTS.md`, they are strict):

- Configure: `cmake -B build -DTETHER_ENABLE_KLIPPER=1`
- Build: `cmake --build build -j8` — **never** `-j$(nproc)` (OOM).
- Test binaries are `EXCLUDE_FROM_ALL`: always build the test target
  explicitly before running it, or you test a stale binary.
- Example server: `cmake --build build --target web_dashboard_example -j8`
  then `./build/bin/web_dashboard_example --web-root ../TetherWebUI/dist --verbose`.

TetherWebUI build/test:

- `cd ~/dev/TetherWebUI && npm run build` (tsc + vite → `dist/`)
- `npm test` (vitest), `npm run test:e2e` (Playwright; needs the example
  server), `npm run format:check`.

### 0.2 Server side (Tether) — relevant existing pieces

**IO protocol and services (study these):**

- `include/tether/io/MachineService.hpp` — the service pattern this plan
  copies. Functions are registered in the catalog with names like
  `machine.authority.acquire`, `machine.command`, `machine.capture.export`.
  Tagged-struct wire encoding helpers live in its `detail` namespace
  (`encodeTagged`, `parseTagged`, `fieldScalar`, `fieldString`,
  `fieldBytes`, `encodeArray`, `putVarint`). Operation progress is tracked
  by `OperationTracker` (states Queued/Running/Completed/Failed/Cancelled).
  Authority is lease-based (`machine.authority.*`); mutating calls check
  the lease token and the role.
- `docs/IOProtocol.md`, `docs/IOProtocolFunctions.md`,
  `docs/IOProtocolMachineControl.md`, `docs/IOProtocolStreaming.md`,
  `docs/IOProtocolWireFormat.md` — protocol docs. Streaming supports
  **ring-buffered producer-driven sources** (`include/tether/io/RingStreamSource.hpp`,
  `include/tether/utils/SPSCByteRing.hpp`) — this is how live test data
  leaves the real-time path with zero copies.
- `include/tether/io/Server.hpp`, `Session.hpp` — server/session;
  `Session::bindRingSource` is the ring-stream binding API.
- `examples/web_dashboard_example.cpp` — the dev server the UI is tested
  against. Currently serves the **read-only** simulated fleet
  (`SimulatedCiA402Fleet`) plus `SimulatedMachineService`. This is where
  Servo Magician gets its end-to-end harness.
- `include/tether/io/SimulatedCiA402Drive.hpp` — a **dynamic** simulated
  DS402 drive with the real object dictionary (0x6040/0x6041, modes
  PP/PV/HM/CSP/CSV/CST, torque/velocity/position actuals), clock-injected
  deterministic dynamics. **Important limitation found during planning:**
  in CSP mode it currently jumps `pos = targetPos` instantly (line ~276) —
  it has no servo lag, no following error, no torque saturation physics.
  Milestone M1 extends it (first-order lag + torque-limited acceleration),
  because stall detection and ideal-vs-actual plots are meaningless
  otherwise.
- `include/tether/io/DS402MachineAdapter.hpp` — real-machine bridge
  (EtherCAT `DS402Master` → machine services). Per-axis scaling already
  exists here as `positionScale`/`velocityScale` (application units per
  count) — Servo Magician's gear-ratio config feeds exactly this.
- `include/tether/profiles/cia402/DS402Master.hpp` — the real master;
  per-drive motion controllers, CSP/CSV/CST.
- CiA 402 object dictionary constants in
  `include/tether/profiles/cia402/CiA402Config.hpp`: `MaxTorque = 0x6072`,
  `TorqueActual = 0x6077`, `TargetTorque = 0x6071`, `MaxProfileVelocity =
  0x607F` (positive/negative torque limit objects 0x60E0/0x60E1 exist in
  the standard; add constants if missing).

**Motion generation / control:**

- `include/tether/motion/MotionGenerator.hpp` — single-drive generators
  (sine/trapezoid/S-curve) with start/pause/resume/update(dt) pattern.
  Time-parametrized — exactly the shape needed for speed override and
  stall-pause, but single-axis and drive-unit based.
- `include/tether/motion/Cia402MotionController.hpp` — multi-axis
  coordinated controller: `moveLinear/moveCircular/moveHelical`,
  `executePath`, and a **global speed factor override** (`setSpeedFactor`)
  — prior art for requirement 10.
- `include/tether/profiles/cia402/MultiAxisPath.hpp` — path geometry.

**LiveTune — the metrics/test library to reuse (do not rewrite):**

- `include/tether/livetune/MachineTester.hpp` — test catalog data types:
  `SingleAxisTestType` (Ramp/Sinusoid/SCurve/Step/Triangular/Trapezoidal),
  `MultiAxisTestType` (Circle/Ellipse/Helix/Lissajous/Square/RoundedSquare/
  DiagonalBox), `FrictionTestConfig`, `DelayTestConfig`, `PIDTestConfig`
  (incl. chirp), `TestResult` with `ErrorStatistics positionError/
  contourError`, circularity/radius/phase error, overshoot/rise/settling,
  friction coefficients. Trajectory generation and analysis implementations
  in `src/livetune/MachineTesterTrajectory.cpp`,
  `MachineTesterAnalysis.cpp`, `MachineTesterCore.cpp`.
  MachineTester itself is callback-based and offline — we reuse its
  **generators and analysis math**, not its driver loop.
- `docs/LiveTune.md` — feature catalog; `docs/ModelIdentification.md`.
- `include/tether/livetune/SystemIdentifier.hpp` — delay/friction/PID
  identification; `PathEvaluator.hpp`, `PathQualityGrader.hpp`,
  `CertifiedContourError.hpp` — contour-error metrics;
  `FFTProcessor.hpp` — error spectrum.
- `examples/machine_tester_01_basic.cpp` … `machine_tester_05_automated.cpp`
  — usage examples of the above.
- `include/tether/analysis/MachineLimitChecker.hpp` — prior art for
  checking motion against machine limits.

### 0.3 Web UI side (TetherWebUI) — relevant existing pieces

- Entry point `src/boards.ts` → `<tether-shell>` (`src/shell/app.ts`).
  The shell has an **activity bar**: `configure | program | debug` host
  the lazily-loaded PLC IDE (`src/plc/plc-ide.ts`, custom element
  `<tether-plc-ide>`), `operate` hosts board/tile dashboards. Servo
  Magician becomes a **new activity** hosting a new lazy element.
- PLC IDE navigation pattern to copy (`src/plc/plc-ide.ts` lines ~150–300):
  `SECTIONS: Record<Activity, {id, label, icon}[]>`, per-activity section
  list, `targetSection()` renderer, `navigate()` deep-linking, ⌘K palette
  integration in the shell. "Targeted sections" in the user's words = this
  two-level activity → section navigation.
- `src/data/hub.ts` — **DataHub**, the single owner of machine state:
  connection, catalog, services, lease, operations, streams. Tiles/elements
  subscribe to `HubTopic`s; they never poll the client themselves. Servo
  Magician extends this (new topic `'servo'`).
- `src/domain/machine-control.ts` — `MachineControlClient`: typed wrappers
  around InvokeEx function calls (`callFunction`/`callFunctionOrThrow`),
  capture/config/sdo/operation services. Mirror its tagged-struct codecs —
  field widths are mirrored by hand (see AGENTS.md note) and
  `src/e2e.test.ts` exercises them against a live server.
- `src/client.ts` — `TetherIOClient`: WebSocket transport, stream
  configuration (`configureStream`/`startStream`), `'stream'` events with
  `StreamRow`s, correlated InvokeEx.
- Plotting:
  - `src/vendor/volcanoplot.ts` — loader for the vendored VolcanoPlot WASM
    + WebGPU bundle in `public/vendor/volcanoplot/` (`bundle.mjs`,
    `volcanoplot.js/wasm/data`). `loadVolcanoPlot()` →
    `createCanvas(el)` → `VolcanoPlotCanvas` with matplotlib-style API.
    The full typed API surface is in `public/vendor/volcanoplot/volcano.d.ts`
    and includes `line`, `scatter`, `setData` (live updates!), `xlim/ylim`,
    `legend`, `colorbar`, `spectrum`, `plot3d`, `scatter3d`, `surface`,
    `wireframe`, `navcube`, `axhline/axvline`, subplots, interaction
    (zoom/pan) — everything needed for X/Y, X/Y/Z and analysis plots.
    **Check whether the vendored bundle is current** — refresh procedure
    is documented at the top of `src/vendor/volcanoplot.ts` (needs
    emscripten; if unavailable, open an issue/pr task — see M0).
  - `src/webgpu-scope.ts` — the 1 kHz ring-buffer oscilloscope. Fallback
    for raw scrolling time series if VolcanoPlot live updates prove too
    slow; user requirement is VolcanoPlot-first.
- `src/views/motion.ts` — authority lease panel, command dispatch,
  homing; Servo Magician reuses the lease flow (a lease **must** be held
  before arming tests).
- `src/views/drives.ts` + `src/views/machine-shell.ts` — the legacy
  monolith views (the "mess" the user refers to). We do not extend them;
  Servo Magician replaces their role. They remain until M8.
- Testing: vitest unit tests next to sources (`*.test.ts`); Playwright e2e
  in `e2e/`; `e2e/plc-ide.spec.ts` shows the multi-process pattern.

### 0.4 Glossary for the junior dev

- **CSP/CSV/CST**: CiA 402 cyclic synchronous position/velocity/torque
  modes — the drive receives a new setpoint every fieldbus cycle (e.g.
  1 ms).
- **Following error / lag**: target position − actual position (drive
  units or mm). Large lag = the servo can't keep up.
- **Contour error**: shortest distance from the actual position to the
  ideal path (multi-axis). Different from per-axis tracking error.
- **Feed/speed override**: scales the *trajectory clock*, so velocity
  scales linearly and acceleration quadratically with the factor. Position
  targets stay on the original geometric path at any override.
- **Ring stream**: server-side SPSC byte ring that the IO session drains
  in bulk onto the WebSocket — real-time safe producer, batched transport.
- **Lease / control authority**: only one client may command motion;
  `machine.authority.acquire` returns a token that must accompany mutating
  calls. Nothing in this project is a safety function — E-stop/STO are
  independent hardware.

---

## Part 1 — Target architecture

```
Browser (TetherWebUI)                         Machine server (Tether)
┌────────────────────────────┐   WebSocket    ┌──────────────────────────────┐
│ tether-shell               │   Tether IO v6 │ web_dashboard_example /      │
│  └ activity: servo         │◄──────────────►│ your machine server          │
│     └ <tether-servo-       │  InvokeEx /    │  └ MachineService            │
│        magician>           │  streams       │     └ machine.servo.*  ──────┼──┐
│        sections:           │                │        ServoTestService      │  │
│        setup/geometry/     │                │          (IO glue, authz,    │  │
│        tests/run/analysis/ │                │           validation)        │  │
│        compare/tune        │                └──────────────────────────────┘  │
│        plots: VolcanoPlot  │                                   │              │
│        (WASM+WebGPU)       │                ┌──────────────────▼───────────┐  │
└────────────────────────────┘                │ servo::TestExecutor          │  │
                                              │  tick(dt) state machine,     │  │
                                              │  speed override, stall       │  │
                                              │  detection, recording        │  │
                                              └───────┬───────────┬──────────┘  │
                                                      │ mm        │ samples     │
                                       ┌──────────────▼───┐   ┌───▼───────────┐ │
                                       │ servo::Rig       │   │ RunStore      │ │
                                       │ (axis scaling,   │   │ disk-backed,  │ │
                                       │  hard limits,    │   │ persistent    │ │
                                       │  torque limits)  │   │ across restart│ │
                                       └───┬──────────┬───┘   └───────────────┘ │
                                           │          │                         │
                              ┌────────────▼─┐  ┌─────▼──────────┐              │
                              │ DS402Master   │  │ SimulatedCiA402│             │
                              │ (real drives) │  │ Drive fleet    │             │
                              └───────────────┘  └────────────────┘             │
```

**Key architectural decisions (do not deviate without asking):**

1. **All test math is in machine units (mm, mm/s, seconds).** Conversion
   to/from drive counts happens in exactly one place: the per-axis scaling
   layer inside the rig. Metrics, plots, limits, geometry — all mm.
2. **The executor is tick-driven, not thread-owning.** `TestExecutor::
   tick(dtSeconds, nowUs)` is called from the cyclic task (real machines:
   the EtherCAT cyclic loop context or a dedicated servo-test thread at
   1 kHz; the example server: a dedicated 1 kHz thread). IO sessions only
   *configure* it and *arm/start/stop* it — they never run motion math.
   This mirrors how `Cia402MotionController::update(dt)` is driven.
3. **The trajectory clock is the single point of control.** Generators
   compute position as an analytic function of a monotonic trajectory time
   τ. Speed override scales dτ/dt. Stall-pause freezes τ globally
   (coordinated tests) or per-axis (independent-axis tests). This one
   mechanism implements requirements 10–12 cleanly.
4. **Safety is enforced server-side in the executor + rig, never in the
   browser.** The UI only *displays* limits. Hard workspace limits, velocity
   ceilings, torque-limit restoration, following-error aborts and the
   authority lease are all server-side.
5. **Data-driven test catalog.** The server publishes test descriptors
   (name, parameters with types/ranges/defaults/units, applicable axis
   counts, recommended plots + metrics). The UI renders forms and result
   dashboards generically — adding a test server-side requires no UI
   changes.
6. **Everything is testable without hardware** via the improved
   `SimulatedCiA402Drive` fleet in `web_dashboard_example`, exactly like
   the existing machine services.
7. **Reusable logic lands in the proper Tether module (user command).**
   Test-trajectory generation and metrics/analysis/identification math are
   **features of LiveTune** — where they don't exist there yet (analytic
   τ-parametrized evaluators, per-sample contour-error series, multi-run
   comparison statistics) they are *added to LiveTune* with LiveTune's own
   unit tests, then consumed. Motion-control primitives (stall detection,
   the overridable/freezable trajectory clock, axis unit scaling) are
   **features of `tether::motion`**. `tether::servo` contains only what is
   genuinely servo-testbench-specific: the execution engine, rig
   abstraction, recording/persistence, and the IO surface. Never copy-paste
   math into the servo layer; never duplicate a module function into the
   web UI beyond the deliberately mirrored trajectory evaluator (M1, shared
   test vectors).
8. **Runs are persisted to disk, crash-recoverable, and the on-disk format
   IS the wire format.** The sample file layout is byte-identical to the
   `machine.servo.run.export` chunk layout, and the header file is the
   same tagged encoding as `machine.servo.run.info` — one format everywhere,
   one codec per language, no translation layer. See 2.8.

---

## Part 2 — Server-side design (Tether, C++)

### 2.0 Module allocation — where each piece of logic belongs (user command)

**Reusable functions shall end up in LiveTune or other appropriate Tether
modules.** The junior dev is explicitly mandated — expected, even — to add
new features to those modules (with their own unit tests in the module's
existing test suites) rather than stuffing reusable logic into the servo
layer. Allocation:

| Logic | Module (namespace) | Why there |
|---|---|---|
| Analytic τ-parametrized test trajectories, test catalog math | **LiveTune** (`LiveTune::`) — new `AnalyticTrajectories.hpp` | test-pattern math is LiveTune's purpose; MachineTester consumes the same evaluators |
| Metrics: error statistics, contour error, circularity, step response, delay/friction/PID identification, error FFT, multi-run comparison statistics | **LiveTune** — mostly existing; add what's missing (2.8) | analysis is LiveTune's purpose |
| Axis scaling / gear-ratio unit conversion | **`tether::motion`** — `AxisScaling.hpp` | unit conversion is a motion-control primitive, usable by any controller |
| Stall detection, overridable/freezable trajectory clock | **`tether::motion`** — `StallDetector.hpp`, `TrajectoryClock.hpp` | generic servo-control primitives, independent of the test bench |
| Test execution engine, rig abstraction + rigs, recording, persistence, run store | **`tether::servo`** (new) | genuinely testbench-specific |
| `machine.servo.*` IO surface | **`tether::io`** | protocol glue, like MachineService |

When in doubt about placement, prefer the existing module — ask only if a
piece fits nowhere. Every addition to LiveTune/`tether::motion` must come
with doc updates (`docs/LiveTune.md`, and module headers) and must not
break that module's existing tests.

New/changed files (all in the Tether repo):

```
# --- additions to EXISTING modules (reusable features) ---
include/tether/livetune/
  AnalyticTrajectories.hpp   # IAnalyticTrajectory evaluators + factory + catalog specs
  RunComparison.hpp          # multi-run comparison statistics (new feature)
src/livetune/
  AnalyticTrajectories.cpp   # closed-form τ evaluators (ports MachineTester math)
  RunComparison.cpp
include/tether/motion/
  AxisScaling.hpp            # gear ratios, units, hard limits (data types)
  StallDetector.hpp          # per-axis stall state machine
  TrajectoryClock.hpp        # τ advancement: speed override + freeze/resume
src/motion/
  AxisScaling.cpp StallDetector.cpp TrajectoryClock.cpp

# --- the servo testbench module proper (thin glue) ---
include/tether/servo/
  TestExecutor.hpp           # the tick-driven execution engine
  RunRecord.hpp              # recording data model + metrics hookup
  RunStore.hpp               # persistent, disk-backed run history
  RunPersistence.hpp         # file format writer/reader + crash recovery
  Rig.hpp                    # IServoRig abstraction + scaling conversion
  SimRig.hpp                 # rig over SimulatedCiA402Drive fleet
src/servo/
  TestExecutor.cpp RunRecord.cpp RunStore.cpp RunPersistence.cpp SimRig.cpp
include/tether/io/ServoTestService.hpp   # machine.servo.* IO surface
src/io/ServoTestService.cpp

# --- tests ---
tests/livetune/...           # extend existing livetune suites: analytic-evaluator
                             # parity vs MachineTester, comparison statistics
tests/motion/...             # extend: axis scaling, stall detector, trajectory clock
tests/servo/
  test_executor.cpp test_runstore.cpp test_persistence.cpp test_metrics.cpp
tests/io/test_io_servo_service.cpp       # end-to-end over MessagePipeTransport
```

### 2.1 Axis scaling, gear ratios, units (`tether/motion/AxisScaling.hpp`) — requirement 13

This is a **feature of the `tether::motion` module** (module reuse rule):
unit conversion is needed by any motion controller, not just the testbench.

```cpp
namespace tether::motion {

/** User-entered mechanical configuration for one axis. */
struct AxisScalingConfig {
    // --- user input (UI section "Machine setup") ---
    double mmPerRevolution   = 5.0;    // leadscrew pitch / pinion circumference per motor rev [mm]
    double countsPerRevolution = 8192; // encoder counts per motor rev (after electronic gearing)
    double gearRatio         = 1.0;    // motor revs per output rev (gearbox), >= 0.001
    int    direction         = +1;     // +1 or -1 — flips sign of motion
    // --- derived (server computes, UI displays read-only) ---
    double countsPerMm() const {
        return (countsPerRevolution * gearRatio) / mmPerRevolution;
    }
};

class AxisScaling {
public:
    explicit AxisScaling(AxisScalingConfig cfg);
    // machine units → drive units
    int32_t mmToCounts(double mm) const;      // round-half-away, direction applied
    int32_t mmPerSecToCountsPerSec(double mmps) const;
    // drive units → machine units
    double countsToMm(int32_t counts) const;
    double countsPerSecToMmPerSec(int32_t cps) const;
    int16_t percentTorqueToRaw(double percent) const;  // 0.1% units, clamp ±1000
    double  rawTorqueToPercent(int16_t raw) const;
    // validation: non-zero pitch, counts>0, ratio in range; returns error string or nullopt
    static std::optional<std::string> validate(const AxisScalingConfig&);
};
}
```

Notes for the implementer:

- `positionScale` in `DS402AxisConfig` (Tether) is "application units per
  count" — the inverse of `countsPerMm()`. When the machine adapter is
  configured, keep both consistent or derive one from the other.
- Round-trip unit test: `countsToMm(mmToCounts(x)) ≈ x` within half a
  count for a sweep of values including negatives. Direction −1 must flip
  signs in both directions.

### 2.2 Hard limits / workspace envelope (`tether/motion/AxisScaling.hpp`) — requirement 9

These types live alongside `AxisScaling` in `tether::motion` — stall
detection (2.4) consumes them there, and any motion controller enforcing
software limits can reuse them.

```cpp
struct AxisLimits {
    double minPositionMm = -1e9;   // hard workspace floor — user MUST set for real machines
    double maxPositionMm = +1e9;
    double maxVelocityMmPerSec   = 500.0;   // ceiling, applied to generation
    double maxAccelerationMmPerSec2 = 5000.0;
    double maxTorquePercent      = 100.0;   // absolute ceiling the UI cannot exceed
    double followingErrorAbortMm  = 5.0;    // abort when lag exceeds this (per axis)
    double stallTorqueFraction    = 0.90;   // torque >= this × applied limit counts as saturated
    double stallVelocityEpsMmPerSec = 0.5;  // |actual vel| below this counts as "not moving"
    double stallPauseAfterMs      = 100.0;  // sustained stall time before τ freeze
    double stallAbortAfterMs      = 5000.0; // cumulative frozen time before aborting the run
};
struct MachineEnvelope {
    std::vector<AxisLimits> axes;   // 1..3 entries — matches axis count
    static std::optional<std::string> validate(const MachineEnvelope&, size_t axisCount);
};
```

Rules enforced server-side (each with a dedicated unit test):

1. `validate` refuses nonsensical envelopes (min ≥ max, non-positive
   ceilings, axis-count mismatch).
2. **Dry-run validation** (`servo.validate` function): the full trajectory
   is generated analytically before arming; any sample violating position
   limits → reject with a detailed violation list (first/last violation
   time, axis, value, limit). Velocity/acceleration peaks of the generated
   trajectory are computed and reported (informational even when passing).
3. **Runtime enforcement**: every emitted setpoint is clamp-checked —
   a setpoint outside [min,max] aborts the run immediately (this should be
   impossible after validation; treat it as a bug tripwire). Feedback
   within `hysteresis` of a limit while moving outward also aborts.
4. Speed override never raises velocity above `maxVelocityMmPerSec`:
   effective override is clamped to
   `min(userOverride, maxVel / trajectoryPeakVel)`.

### 2.3 Test geometry and generators (`tether/livetune/AnalyticTrajectories.hpp`) — requirement 4, 8

**This is new functionality added to LiveTune** (module reuse rule) —
test-pattern generation is LiveTune's core purpose. The existing
`MachineTester` generates offline sample vectors; the servo testbench needs
**analytic, τ-parametrized evaluators** of the same shapes. Implement them
in LiveTune as a first-class feature (`AnalyticTrajectories.hpp/.cpp`),
add LiveTune unit tests, and — where feasible — refactor MachineTester's
generators to evaluate these same functions per-sample so the math exists
exactly once. `docs/LiveTune.md` gets a new section documenting them.
All types below live in `namespace LiveTune`.

```cpp
enum class TestKind : uint8_t {
    // single-axis (axisCount requirement: 1+)
    Step, Ramp, Sinusoid, Triangular, Trapezoidal, SCurve,
    Chirp,             // frequency sweep — frequency-response/identification
    FrictionSweep,     // constant-velocity levels, both directions
    Reversal,          // backlash / reversal-spike test
    // multi-axis coordinated (2..3)
    Circle, Ellipse, Helix, Lissajous, Square, RoundedSquare, DiagonalBox,
};

struct TestParamSpec {           // self-description for the UI (requirement: data-driven forms)
    std::string key;             // "amplitudeMm"
    std::string label;           // "Amplitude"
    std::string unit;            // "mm" | "Hz" | "deg" | "" ...
    double minValue, maxValue, defaultValue;
    bool integerOnly = false;
};

struct TestSpec {
    TestKind kind;
    std::string name;            // "circle"
    std::string title;           // "Circle (planar precision)"
    std::string description;
    uint8_t minAxes, maxAxes;    // e.g. Circle: 2..2, Helix: 3..3, Sinusoid: 1..1
    bool coordinated;            // true → single shared τ; false → per-axis τ
    std::vector<TestParamSpec> params;
    std::vector<std::string> recommendedPlots;   // "xy-overlay" | "xyz-trace" |
        // "ideal-vs-actual" | "error-timeseries" | "contour-error" | "fft-error" |
        // "friction-curve" | "step-response" | "bode"
    std::vector<std::string> recommendedMetrics; // keys into MetricsResult
};

struct TestConfig {              // fully-specified instance, as submitted by the UI
    TestKind kind;
    std::vector<uint8_t> axes;   // axis indices participating (1..3), order matters
    std::array<double,3> centerMm {0,0,0};   // interactive geometry: center position
    std::map<std::string,double> params;     // validated against TestParamSpec
    double durationSec = 10.0;
    double sampleRateHz = 1000.0;            // executor tick rate is fixed; this is the recording rate divisor
};
```

**Generator interface** — analytic, τ-parametrized, exactly like
`MotionGenerator.hpp` but generalized (in `namespace LiveTune`):

```cpp
class IAnalyticTrajectory {
public:
    virtual ~IAnalyticTrajectory() = default;
    /** positions/velocities for all participating axes at trajectory time tau [s].
        out positions in mm relative to configured center. axisCount entries. */
    virtual void evaluate(double tau,
                          std::array<double,3>& posMm,
                          std::array<double,3>& velMmPerSec) const = 0;
    virtual double durationSec() const = 0;        // total nominal duration at override 1.0
    virtual bool isCoordinated() const = 0;
    // peaks over the whole trajectory — computed once at validation time
    virtual void peaks(std::array<double,3>& peakVel, std::array<double,3>& peakAccel) const = 0;
};
std::unique_ptr<IAnalyticTrajectory> makeAnalyticTrajectory(
    const TestConfig&, std::optional<std::string>& error);
```

Implementation guidance:

- Port the math from `src/livetune/MachineTesterTrajectory.cpp`
  (`generateSinusoid`, `generateCircle`, `generateHelix`, …) into closed-
  form τ-functions. Where MachineTester generates sample vectors, you
  write `evaluate(τ)` analytically — same math, on-demand evaluation.
  For profiles without closed form (S-curve, trapezoidal), implement the
  piecewise-analytic phases (acceleration/cruise/deceleration) as a
  function of τ — do **not** integrate numerically per tick (drift).
- FrictionSweep is a concatenation of constant-velocity segments with
  settle gaps — implement as a piecewise function with a precomputed
  segment time table.
- Chirp: `pos = center + A·sin(2π·(f0·τ + (f1−f0)/(2T)·τ²))`.
- Every generator gets a unit test **in the LiveTune test suite**:
  continuity (no jumps > ε between τ steps of 1/cycleRate), start/end at
  rest for bounded tests, peak velocity within analytic expectations, and
  circle radius error of the *generated ideal path* < 1e-9 mm. Add a parity
  test: for each shape, the analytic evaluator sampled at MachineTester's
  own sample times must match MachineTester's generated vectors (they are
  the same math — if they disagree, one of them is wrong; investigate,
  don't paper over).
- The TypeScript mirror (`src/servo/trajectory.ts`, M1.6/M4) is the one
  deliberate duplication, validated by shared JSON test vectors — it is
  what makes the client-side geometry preview trustworthy.

### 2.4 Stall detection + trajectory clock (`tether/motion/`) — requirement 12

Two **reusable `tether::motion` primitives** (module reuse rule — any
torque-limited motion controller needs these, not just the testbench):

```cpp
namespace tether::motion {

/** Per-axis stall state machine — fed every control tick. */
struct StallInputs {
    double lagMm;              // target - actual at this tick
    double actualVelMmPerSec;
    double torquePercent;      // raw torque actual, signed
    double appliedTorqueLimitPercent; // the limit currently applied to this axis
};
struct StallState {
    bool saturated = false;    // torque at limit
    bool stalled   = false;    // saturated AND |v| < eps AND lag significant
    double stalledSinceSec = 0.0;
    double cumulativeStallSec = 0.0;
};
class StallDetector {
public:
    explicit StallDetector(const AxisLimits&);
    StallState update(double dt, const StallInputs&);
    void reset();
};

/** The trajectory clock — the single point through which ALL time-driven
    motion advance flows. Reusable by any profile-following controller. */
class TrajectoryClock {
public:
    void reset();
    /** Advance by dt×override unless frozen. Returns the new tau. */
    double advance(double dtSeconds);
    void setOverride(double factor);   // live; caller clamps to envelope
    double override() const;
    /** freeze(true) holds tau constant (setpoints stop advancing);
        freeze(false) resumes from the frozen tau — never backwards. */
    void freeze(bool);
    bool frozen() const;
    double tau() const;
    double cumulativeFrozenSec() const;
};
} // namespace tether::motion
```

One clock instance per *independent* trajectory: a coordinated test has
exactly one shared clock; a parallel independent-axis test has one per
axis. The executor (2.5) owns the instances and the freeze policy —
the clock itself is policy-free.

Stall semantics (unit-test each bullet, in the `tether::motion` test suite):

- Saturated: `|torquePercent| >= stallTorqueFraction × appliedTorqueLimit`.
- Stalled: saturated AND `|actualVel| < stallVelocityEps` for longer than
  `stallPauseAfterMs` continuously. Use a small integrator, not a single
  sample — noisy velocity feedback must not flicker the state.
- `lag` growing is not strictly required once saturated-and-motionless —
  but require `|lag| > 4 × stallVelocityEps × stallPauseAfterMs/1000` so a
  drive sitting at target with residual torque does not count.
- The detector is **per-axis**. What freezing means depends on the test:
  - `coordinated == true` (circle/helix/…): there is one shared τ. If
    **any** participating axis stalls, τ freezes for the whole test —
    pausing only one axis would destroy the geometric path (a circle
    would become a line). Freeze = setpoints hold at τ-frozen values.
  - `coordinated == false` (independent single-axis tests running in
    parallel, friction sweeps): each axis has its own τ_i; only the
    stalled axis's clock freezes. Other axes continue.
- Recovery: when the axis catches up (`|lag|` shrinking AND `|actualVel|`
  above epsilon, or lag back inside `2 ×` the freeze-entry lag), τ resumes.
  The drive now has headroom because the frozen target stopped advancing
  while torque keeps pushing — this is exactly the user's requirement that
  the target must not run away from a stalled axis.
- Abort: `cumulativeStallSec` (including across multiple stall episodes)
  beyond `stallAbortAfterMs` → run ends in state `AbortedStall`.
- Every freeze/resume/abort is journaled into the run record (timeline
  events) and the machine event journal.

### 2.5 The executor (`TestExecutor.hpp`) — requirements 10, 11, 12

```cpp
enum class ExecState : uint8_t {
    Idle, Validating, Armed, Running, PausedClock /*stall-freeze*/, 
    Completing, Completed, Aborted, Faulted
};

class TestExecutor {
public:
    TestExecutor(IServoRig&, RunStore&, MachineEnvelope);
    // ---- IO-thread control surface (all mutex-protected, non-blocking) ----
    std::optional<std::string> validate(const TestConfig&);   // dry-run, fills validationReport
    std::optional<std::string> arm(const TestConfig&);        // requires lease-checked caller (IO layer)
    std::optional<std::string> start();
    void pause();        // user pause — freezes τ (all axes) but stays in control
    void resume();
    void abort(AbortReason);
    void setSpeedOverride(double factor);    // live, clamped to [0.01, min(2.0, velocity ceiling)]
    void setTorqueLimitPercent(uint8_t axis, double percent);  // live, clamped by AxisLimits::maxTorquePercent
    ExecStatus status() const;               // snapshot for IO status reads/streaming
    // ---- cyclic context ----
    void tick(double dtSeconds, uint64_t nowUs);   // THE ONLY entry from real-time context
private:
    // state machine implementation; generation; recording; stall evaluation
};
```

Behavior specification:

1. **Idle → Validating → Armed**: validation generates the entire
   trajectory analytically at the recording resolution (never at runtime
   cost — it's a dry run), checks the envelope (2.2), computes peaks, and
   stores a `ValidationReport` the UI can fetch. Arming writes torque
   limits (if configured), pre-positions nothing, latches the config.
2. **Armed → Running** on `start()`. Every tick:
   a. `tau += dt × speedOverride` (per-axis `tau_i` for independent tests).
   b. Evaluate trajectory at τ → setpoints in mm for each participating axis.
   c. Rig converts mm → counts and writes CSP/CSV setpoints.
   d. Rig reads feedback (position/velocity/torque in counts → mm).
   e. Non-participating axes are never written — but their feedback is
      still recorded if configured (`observeAxes`).
   f. Append one recording row to the active `RunRecord` ring buffer
      (fixed-size row: timestamp + per-axis ideal/actual/vel/torque/lag —
      sized for the machine's axis count).
   g. Feed stall detectors; if a freeze condition is active, τ does not
      advance next tick (state `PausedClock` — user-visible).
   h. Check abort conditions: following error > limit, feedback position
      at envelope edge, drive fault/disable, cumulative stall exceeded.
   i. τ ≥ duration → `Completing`: command a controlled stop (hold final
      position for settle time), then `Completed`; final metrics are
      computed, the run is sealed in the store.
3. **Torque limiting (requirement 11)**: `setTorqueLimitPercent` writes the
   drive's torque-limit object through the rig (SDO `0x6072` or PDO-mapped
   limit — see rig implementations), clamped to the axis hard ceiling.
   The original limit is read at arm time and **restored** on any terminal
   state (completed/aborted/faulted) — a test must never leave a machine
   torque-limited. Unit test this restore path explicitly.
4. **Speed override (requirement 10)**: `setSpeedOverride` takes effect on
   the next tick. Because position is an analytic function of τ, geometry
   is identical at any override — this is the "does the motion conform
   with geometry" check the user wants, at e.g. 5% speed.
5. **Non-participating safety**: if any *participating* axis drops out of
   OP/enabled mid-run → immediate abort + quickstop of all participants.
6. Time source: injected (`nowUs`) — deterministic in simulation.
7. The executor never allocates in `tick()` after `start()` — recording
   ring and row buffers are preallocated at arm time (size =
   `durationSec × recordingRate × rowBytes`, capped; over-long tests are
   chunked or rejected at validation with a clear message).

### 2.6 The rig abstraction (`Rig.hpp`, `SimRig.hpp`, later `DS402Rig.hpp`)

```cpp
struct AxisFeedback {
    double positionMm, velocityMmPerSec, torquePercent;
    bool enabled, faulted;
    uint16_t statuswordRaw;
};
class IServoRig {
public:
    virtual ~IServoRig() = default;
    virtual size_t axisCount() const = 0;
    virtual std::string axisName(size_t) const = 0;
    virtual const AxisScaling& scaling(size_t) const = 0;
    virtual std::optional<std::string> reconfigureScaling(size_t, const AxisScalingConfig&) = 0;
    // cyclic-context, non-blocking:
    virtual void writeSetpointCSP(size_t, double positionMm, double velocityFeedMmPerSec) = 0;
    virtual AxisFeedback readFeedback(size_t) = 0;
    // torque limits — blocking is fine, called from IO thread via executor control surface
    virtual std::optional<std::string> applyTorqueLimit(size_t, double percent) = 0;
    virtual std::optional<double> readTorqueLimit(size_t) = 0;
};
```

- `SimRig` adapts the `sim402::SimulatedCiA402Drive` fleet: setpoints go to
  object 0x607A in CSP mode (or velocity object in CSV), feedback reads
  0x6064/0x606C/0x6077. The sim's injectable clock keeps everything
  deterministic for tests.
- `DS402Rig` (M8, real hardware) adapts `EtherCAT::DS402Master` +
  `CiA402Drive`: PDO-mapped target position/velocity if the drive mapping
  allows (fast path), SDO otherwise (slow — document the constraint).
  Torque limits: object 0x6072 `MaxTorque` (+0x60E0/0x60E1 where the drive
  supports them). **Do not implement DS402Rig before M8** — the sim path
  must carry the whole feature first.

### 2.7 Simulated drive fidelity upgrade (M1 prerequisite)

Extend `include/tether/io/SimulatedCiA402Drive.hpp` so tests are
meaningful (currently CSP jumps instantly to target):

1. Add a per-axis second-order servo model in CSP/CSV: position/velocity
   state integrates toward the target with limited bandwidth — implement a
   simple cascaded P/PI position loop model with:
   - configurable loop bandwidth `kv` (1/s) and damping,
   - **torque saturation**: available acceleration is capped by
     `maxTorque` − load torque; when the demanded correction exceeds the
     cap, velocity/position fall behind → realistic following error.
   - configurable constant load torque + viscous friction per axis so
     torque-limited stall scenarios can be reproduced end-to-end.
   - noise-free deterministic integration (fixed-step Euler at the
     injected clock resolution is fine; document it).
2. Make torque actual (0x6077) reflect the loop effort, not zero.
3. Object 0x6072 (MaxTorque) must actually clamp the simulated torque.
4. Keep the old jump-to-target behavior behind a flag
   (`perfectCspTracking`, default off) in case existing tests depend on
   it — grep for dependents first (`tests/io/test_io_motion*` etc.).

### 2.8 Recording, metrics, history (`RunRecord.hpp`, `RunStore.hpp`) — requirements 5, 6, 7

```cpp
struct RunHeader {
    uint64_t runId;              // monotonic, server-side
    uint64_t startedUs, endedUs;
    TestConfig config;           // as-armed (including center, params)
    MachineEnvelope envelope;    // snapshot for audit
    double speedOverrideFinal;
    std::array<double,3> torqueLimitPercentPerAxis;
    ExecEndState endState;       // Completed | AbortedStall | AbortedLag | AbortedUser | Faulted
                                 // | Interrupted (crashed/killed mid-run — recovered at startup, 2.8.1)
    std::string endReason;
};
struct RunSample {               // fixed stride row; axisCount ≤ 3
    uint64_t timestampUs;
    double tauSec;
    // per participating axis i (arrays sized 3, unused = NaN):
    std::array<double,3> idealPosMm, actualPosMm, actualVelMmPerSec,
                         torquePercent, lagMm;
    uint8_t stallMask;           // bit i = axis i stalled this sample
    uint8_t freezeMask;          // bit i = axis i τ frozen
};
struct RunEvent { uint64_t timestampUs; std::string kind; std::string detail; };
struct MetricsResult {
    // per-axis: rms/max/p95/p99 lag; multi-axis: contour error rms/max;
    // circularity/radius/phase (circle family), overshoot/rise/settling (step),
    // detected delay, friction fit (friction sweep), bandwidth/-3dB (chirp)…
    std::map<std::string, double> scalars;      // flat key space, e.g. "axis0.lagRmsMm"
    std::map<std::string, std::string> texts;   // e.g. "diagnosis"
};
struct RunRecord {
    RunHeader header;
    std::vector<RunSample> samples;   // recording-rate rows, contiguous
    std::vector<RunEvent> events;
    MetricsResult metrics;            // filled at seal time
    bool sealed = false;
};
```

- `RunStore` is **persistent across server restarts** (requirement 14):
  disk-backed with a small in-memory index, thread-safe, with
  list/get/export(chunked)/delete/pin. Retention is policy-driven —
  see below.

### 2.8.1 Persistence design (`RunPersistence.hpp`) — requirement 14

**Core symmetry rule: the on-disk format IS the wire format.** One codec
per language, no translation layer:

- `<dataDir>/servo-runs/run-<runId>.hdr` — the run header file: exactly
  the tagged-struct encoding used by the `machine.servo.run.info`
  response (config, envelope, timestamps, end state, metrics, events).
- `<dataDir>/servo-runs/run-<runId>.bin` — the sample file: a fixed-size
  binary file header (magic `TSRUN01`, format version, row stride, axis
  count, row count written so far) followed by fixed-stride sample rows
  **byte-identical to `RunSample`** — i.e. identical to what
  `machine.servo.run.export` streams in chunks. Export is literally a
  file slice; the client-side decoder for exports also decodes downloaded
  raw files.

Lifecycle and crash safety:

1. **At arm time**: create `run-<id>.hdr` (state `incomplete`) and
   `run-<id>.bin` (header only). Write both with write-temp-then-rename
   semantics where applicable.
2. **During the run**: the executor keeps appending to the in-memory
   `RunRecord` (as before — real-time safe, preallocated). A **persistence
   writer thread** (part of `RunStore`, not the executor — `tick()` never
   does file I/O) wakes periodically (e.g. every 500 ms), copies newly
   appended samples, and flushes them to the `.bin` file, updating the
   row count in the file header. Writer lag is bounded; worst-case loss
   on crash is the unflushed tail — acceptable and documented.
3. **At seal time**: the writer thread finalizes the `.bin` tail, then
   rewrites the `.hdr` with final end state, metrics, and events —
   temp-file-then-rename so a crash mid-write never corrupts the
   previously sealed header.
4. **On startup**: `RunStore` scans `<dataDir>/servo-runs/`. Runs with a
   final header load normally. Runs whose header says `incomplete` (server
   crashed or was killed mid-run) are **recovered as state `Interrupted`**:
   the samples present in the `.bin` are kept (truncated to the last
   complete row — never trust a trailing partial row), metrics are
   computed on the partial data where meaningful (marked
   `metrics.partial = true`), and the run is fully viewable/comparable.
   A run directory with a corrupt or unreadable file set is quarantined
   (renamed `.corrupt`, journaled), never silently dropped.
5. **Retention**: configurable caps — `maxRuns` (default 200),
   `maxTotalBytes` (default 2 GB), `maxAgeDays` (default 30). Eviction is
   oldest-first among **unpinned** runs, enforced at seal time and
   startup. Users can pin runs (`machine.servo.run.pin`) — pinned runs
   are never auto-evicted. The configured axis scaling/envelope are
   snapshot in every header, so old runs remain interpretable even after
   machine config changes.
6. **Storage location**: server-configured (`--servo-data-dir` in the
   example, default `./servo-runs`; production embedders configure an
   absolute path). Exposed read-only via `machine.servo.storage.get`.
   Disk-full handling: if a flush fails, the run continues in memory, a
   journal event is emitted, and sealing degrades to memory-only with the
   error recorded in the header — never crash the executor for I/O
   errors.

```cpp
struct StoragePolicy {
    size_t   maxRuns       = 200;
    uint64_t maxTotalBytes = 2ull << 30;
    uint32_t maxAgeDays    = 30;
};
class RunStore {
public:
    RunStore(std::filesystem::path dataDir, StoragePolicy);
    // lifecycle — called by the executor/IO layer:
    uint64_t createRun(const RunHeader&);            // arm time
    void     appendSamples(uint64_t runId, ...);     // executor hot path (memory only)
    void     sealRun(uint64_t runId, MetricsResult, ExecEndState, std::string reason);
    // queries — IO layer:
    std::vector<RunListEntry> list() const;          // newest first, incl. interrupted/pinned flags
    std::optional<RunRecord>  get(uint64_t runId) const;   // lazy-loads samples on first access
    // export cursor reads directly from the .bin when sealed — no full materialization needed
    bool     remove(uint64_t runId);
    bool     setPinned(uint64_t runId, bool);
    void     recoverFromDisk();                      // startup scan, see above
};
```

- **Metrics evaluation at seal time** reuses LiveTune **and extends it
  where needed** (module reuse rule):
  `ErrorStatistics` math from livetune (`OnlineTuner`’s statistics),
  contour error via `PathEvaluator`/`CertifiedContourError` (mm-accurate,
  per-sample projection onto the ideal geometric path — for circle family
  use the analytic radius error), circularity/phase from
  `MachineTesterAnalysis.cpp`, step-response metrics from
  `analyzeStepResponse`, delay estimation via cross-correlation
  (`findDelay`), friction fit via `FrictionModel::fitFromData`, FFT of the
  lag channel via `FFTProcessor` for the error-spectrum plot.
  Only compute metrics applicable to the test kind (the `TestSpec`’s
  `recommendedMetrics` list tells you which).
  **Missing pieces are added to LiveTune proper** (with tests), notably:
  (a) a per-sample contour/tracking error *series* API (existing code
  aggregates; the UI needs the series itself for deviation plots),
  (b) `RunComparison.hpp` — multi-run comparison statistics: aligned
  metric tables, per-metric deltas vs a baseline run, and resampled
  overlay series (time- or τ-aligned) so both server and client can
  render numeric and visual comparisons from the same math.
- Export format: `machine.servo.run.export` serves chunks **directly from
  the persisted `.bin`** — same bytes on the wire as on disk. CSV/JSON
  rendering happens client-side (reuse/extend LiveTune's
  `TestDataExporter` if a server-side CSV export is wanted later — do not
  hand-roll CSV in the servo layer).

### 2.9 IO surface (`ServoTestService.hpp`) — the `machine.servo.*` namespace

Follow the `MachineService.hpp` registration pattern exactly: catalog
functions invoked via InvokeEx, tagged-struct request/response payloads,
lease + role checks first, rate limiting on mutating calls. Reuse the
`detail::` encode/parse helpers — factor them into a shared internal
header `include/tether/io/detail/TaggedWire.hpp` (move, don't duplicate;
update MachineService include).

| Function | Auth | Payload (request → response) | Notes |
|---|---|---|---|
| `machine.servo.capabilities` | any | `{}` → `{axisCount, testKinds[], schemaVersion}` | static discovery |
| `machine.servo.tests.list` | any | `{}` → array of `TestSpec` (2.3) | drives UI forms |
| `machine.servo.axes.get` | any | `{}` → per-axis `{scaling, limits, feedback snapshot}` | |
| `machine.servo.axes.configure` | technician+lease | `{axis, scaling?, limits?}` → `{applied, errors[]}` | validated; envelope validate must pass; journaled |
| `machine.servo.validate` | any w/ lease | `TestConfig` → `{ok, violations[], peaks, durationSec, estSamples}` | dry run, no motion |
| `machine.servo.arm` | technician+lease | `TestConfig` → `{operationId}` or error | runs validation again server-side |
| `machine.servo.start` | technician+lease | `{}` → `{operationId}` | arms must be current |
| `machine.servo.pause` / `.resume` / `.abort` | lease | `{}` → `{state}` | abort always accepted, even operator |
| `machine.servo.override.set` | lease | `{factor}` → `{appliedFactor}` | live; clamped |
| `machine.servo.torquelimit.set` | lease | `{axis, percent}` → `{appliedPercent}` | live; clamped; restore-on-end guaranteed |
| `machine.servo.status` | any | `{}` → full `ExecStatus` snapshot | also streamed, see below |
| `machine.servo.runs.list` | any | `{}` → `[{runId, startedUs, kind, endState, keyMetrics}]` | newest first |
| `machine.servo.run.info` | any | `{runId}` → header+metrics+events | no samples |
| `machine.servo.run.export` | any | `{runId, cursor, maxBytes}` → `{chunk, nextCursor, done}` | chunked samples |
| `machine.servo.run.delete` | technician | `{runId}` → `{}` | deletes files + index entry |
| `machine.servo.run.pin` | operator+ | `{runId, pinned}` → `{pinned}` | pinned runs exempt from retention eviction |
| `machine.servo.run.compare` | any | `{runIds[], }` → `{metricKeys[], values[][]}` | server-side comparison via LiveTune `RunComparison` |
| `machine.servo.storage.get` | any | `{}` → `{dataDir, policy, usedBytes, runCount}` | read-only storage status |
| `machine.servo.storage.configure` | technician | `{maxRuns?, maxTotalBytes?, maxAgeDays?}` → `{applied}` | retention policy; journaled |

Signals (streamable, for live view):

- `machine.servo.status` (polled, 5–10 Hz): state, τ progress, override,
  per-axis stall/freeze flags, active run id.
- **Live trace ring stream** `machine.servo.trace`: ring-bound stream
  (`Session::bindRingSource`, see `RingStreamSource.hpp`) with row layout
  exactly matching `RunSample` — the executor itself is the producer,
  writing through `RingRowWriter` in `tick()`. This gives live ideal-vs-
  actual at up to the cyclic rate with zero-copy drain, decimated
  client-side as needed. Because rows are fixed-layout, use the fixed-
  entry binding projection. Read `docs/IOProtocolStreaming.md` "Ring-bound
  vs polled sampling" first.

Operations integration: arm/start create entries in the existing
`OperationTracker` so the Operations table and progress reporting work
unchanged; abort/cancel map onto `machine.command.cancel` semantics.

### 2.10 Example server integration

`examples/web_dashboard_example.cpp`:

- Add `--axes N` (default 3), `--servo-test` (default on), and
  `--servo-data-dir PATH` (default `./servo-runs`) flags.
- Instantiate the sim fleet **with the upgraded dynamics** (2.7), the
  `SimRig`, `RunStore` (with `recoverFromDisk()` at startup so previously
  recorded runs are immediately visible), `TestExecutor`, and a dedicated
  1 kHz thread calling `executor.tick()`. Wire `ServoTestService` into
  the registry.
- The sim drives must be wired so that their controlword/state machine is
  controllable through the existing machine services (they already are via
  `machine.command`/SDO surface) — the UI setup section uses those to
  enable axes.
- Real machines: document (in `docs/ServoMagician.md`, M8) how an
  application embeds the same objects with `DS402Rig` inside its cyclic
  task, mirroring `DS402MachineAdapter` usage.

---

## Part 3 — Web UI design (TetherWebUI, TypeScript/Lit)

New files:

```
src/servo/
  servo-magician.ts        # <tether-servo-magician> root element, section nav
  servo-state.ts           # typed client codecs + ServoTestClient (mirrors tagged structs)
  servo-model.ts           # types: TestSpec, TestConfig, RunInfo, MetricsView…
  sections/
    setup.ts               # machine setup: axes, gearing, limits
    geometry.ts            # interactive geometry/position entry + workspace preview
    tests.ts               # test catalog browser + parameter forms + sequences
    run.ts                 # live run control + live plots + overrides + stall display
    analysis.ts            # run history + per-run metrics + plots + export
    compare.ts             # multi-run overlay + numeric comparison
    tune.ts                # (stretch) identification results + suggestions
  plots/
    volcano.ts             # VolcanoCanvas lifecycle wrapper (Lit-friendly)
    xy-plot.ts             # X/Y and X/Y/Z path overlay component
    timeseries-plot.ts     # ideal-vs-actual / error time series
    plot-theme.ts          # colors, axis labels, dark/light adaptation
  test (next to each): *.test.ts
e2e/servo-magician.spec.ts
```

### 3.1 Shell integration — "one view, peer of the PLC view"

In `src/shell/app.ts`:

- Add `'servo'` to `ShellActivity` and to `ACTIVITIES` with label
  **"Servo Magician"** and icon `wand` (check `src/icons.ts` for available
  names; add one if missing).
- Lazily import `../servo/servo-magician` exactly the way the PLC IDE is
  lazily imported; render `<tether-servo-magician>` in place of
  `<tether-plc-ide>` when `activity === 'servo'`; pass nothing — the
  element reads `DataHub` through the shared `TileElement` hub mechanism
  like tiles do.
- ⌘K palette: add the servo sections as jump targets (mirror how PLC
  sections are exposed via `SECTIONS`).

In `src/data/hub.ts`:

- Add topic `'servo'`; the hub gains a `servo` facade lazy-created after
  catalog discovery when `machine.servo.capabilities` exists. It owns:
  the `MachineControlClient`-style invoke wrappers, the live trace stream
  mux, and run-list caching. Absence of the service = the view renders a
  clear "server does not advertise servo testing" empty state, same
  pattern as other optional services.
- Streaming: reuse the existing single-stream mux — the live trace rows
  decode by the layout negotiated in the stream config; decimation for
  panes happens in the view, not the hub.

### 3.2 Root element + sections — the "targeted sections" pattern

`servo-magician.ts` mirrors the PLC IDE structure (study `plc-ide.ts`
lines ~150–300 and `targetSection()`): a lit element with a left section
nav (icon + label), a content region rendering the active section, and a
`section` query param/`navigate()` API for deep links. Sections:

```
setup      → Machine setup      (icon: sliders-horizontal)
geometry   → Geometry & position (icon: crosshair / move-3d)
tests      → Test library        (icon: flask-conical)
run        → Run & live view     (icon: play)
analysis   → Analysis            (icon: chart-line)
compare    → Compare runs        (icon: git-compare / layers)
tune       → Tuning              (icon: wrench)        [stretch: M7+]
```

Shared UI conventions (match the PLC IDE): dense dark-friendly panels,
forms with unit suffixes, explicit "apply" buttons (no implicit writes),
every mutating action shows lease state and is disabled without a lease,
danger actions (abort) always enabled, keyboard accessible.

### 3.3 Section: Setup (axes, gearing, limits) — requirements 9, 13

Contents:

1. **Axis cards** (one per server-reported axis): name, slave index,
   current feedback (position mm, velocity, torque %), drive state —
   reuse the interpretation logic style of `views/drives.ts` but compact.
   Enable/disable/homing shortcuts invoking the existing
   `machine.command` surface (reuse — do not duplicate — the motion
   lease panel from `views/motion.ts` embedded as a component at top).
2. **Gear-ratio editor** per axis: numeric inputs for
   `mm per revolution`, `counts per revolution`, `gear ratio`,
   `direction` (+1/−1 toggle); live derived readout `counts/mm` and
   round-trip sanity text ("1.000 mm → 1638.4 counts → 1.000 mm").
   Apply → `machine.servo.axes.configure`. Persist server-side; reflect
   in `machine.servo.axes.get` on load.
3. **Hard-limit editor** per axis: min/max position, max velocity,
   max acceleration, torque ceiling, following-error abort, stall tuning
   (advanced, collapsed by default). Big warning affordance: limits are
   machine-safety-critical; require a confirmation toggle "I understand
   these limits are enforced in software and are not a substitute for
   hardware limits" before first apply (store acknowledgment
   server-side in machine config so it survives reloads).
4. Envelope visualization mini-plot (VolcanoPlot): workspace box +
   current position dot, X/Y projection.

Acceptance: editing gearing changes the counts the sim drive receives for
the same mm setpoint — e2e-verifiable by exporting a run and checking
count-domain scaling.

### 3.4 Section: Geometry — interactive geometry & position entry — requirement 3

Purpose: define *where* tests happen.

1. **Workspace preview** — the centerpiece: a VolcanoPlot panel:
   - 2D X/Y for 2-axis configs, 3D (`plot3d`/`scatter3d` + `navcube` if
     available in the vendored bundle) for 3-axis configs.
   - Draws: machine envelope (box/rectangle), current actual position
     trace (live-updating via `setData` at poll rate), test-center marker,
     and a **preview of the configured test trajectory** (generated
     client-side by evaluating the same analytic definitions — implement
     the trajectory math *again* in TypeScript in `servo/trajectory.ts`,
     mirroring server math; validated by shared test vectors — see M5
     testing).
2. **Center entry** three ways: numeric X/Y/Z inputs; "capture current
   position" button (reads feedback once); click-to-place on the 2D plot
   (convert click coords via axes inverse-transform — VolcanoPlot
   interaction events; if the vendored bundle lacks hit-testing callbacks,
   fall back to numeric+capture only, and file a VolcanoPlot submodule
   task).
3. Extent/radius inputs belong to individual tests (Tests section) but
   the preview reacts live, so geometry entry and test parameters converge
   in this one plot.

### 3.5 Section: Tests — the automatic test library — requirement 4

1. Catalog fetched from `machine.servo.tests.list` — grouped list
   (single-axis / multi-axis / identification) with search; each entry
   shows title, description, required axes, applicability badges given the
   configured axis count.
2. Selecting a test renders a **parameter form generated from
   `TestParamSpec[]`** (label, unit, min/max/default, integer flag) — no
   per-test hardcoded UI. Validation inline.
3. Axis picker: which physical axes participate (respecting
   `minAxes..maxAxes`), with sensible defaults (X,Y / X,Y,Z).
4. **Validate (dry run)** button → `machine.servo.validate`; renders the
   report: pass/fail, violations list, peaks table, duration, sample count.
   Failed validation blocks arming in the UI (the server blocks it anyway).
5. **Sequences**: preset buttons "Quick calibration", "Full
   characterization", "Workspace mapping" (modeled on
   `MachineTester::createQuickCalibration` etc., but defined server-side
   as sequence descriptors so they evolve without UI changes — extend the
   catalog payload with `sequences[]`). Running a sequence enqueues tests
   one at a time with per-test results and an abort-all control.
6. "Run this test" → arms and deep-links to the Run section.

### 3.6 Section: Run — live control + live viewing — requirements 5, 10, 11, 12

Layout (dense control-room style, two columns on wide screens):

- **Control strip** (top): state badge (Idle/Armed/Running/Clock-paused/
  Completed/Aborted + reason), progress bar τ/duration, Start / Pause /
  Resume / **Abort** (always red, always enabled while running). Lease
  indicator — reuse the authority panel component.
- **Speed override slider** (requirement 10): logarithmic 1%–200%,
  default 100%, live-applies `machine.servo.override.set` on input
  (debounced 100 ms); numeric readout; a "geometry-check" preset button
  setting 5%.
- **Torque limit controls** (requirement 11): per-axis numeric+slider
  (percent of rated), live-applies `machine.servo.torquelimit.set`;
  ceiling markers from hard limits; restore-on-end note. Presets:
  100% / 50% / 25% / custom.
- **Stall/status indicators** (requirement 12): per-axis lamp row —
  enabled/fault/saturated/stalled/τ-frozen with tooltips; event log line
  ("axis Y stalled at τ=3.412 s — clock frozen", "recovered", …) fed by
  the status stream. A frozen-clock state must be visually loud (amber
  banner) because the machine *is still applying torque*.
- **Live plots** (VolcanoPlot first):
  - *X/Y (or X/Y/Z) trace*: ideal path (static, computed client-side)
    vs live actual positions appended as they stream — `line` +
    `setData` updates at ~20–30 Hz render rate regardless of sample rate.
  - *Ideal vs actual time series*: one subplot per axis, ideal + actual +
    lag shading (`fillBetween` if bundle supports; else draw lag as its
    own line).
  - *Deviation time series*: lag per axis, torque per axis — stacked
    subplots (`_vp_subplot` exists in the bundle ABI).
  - The set of visible plots is test-dependent: use `recommendedPlots`
    from the `TestSpec` to choose the layout generically.
  - Render loop: `requestAnimationFrame` → pull new samples from the hub
    trace buffer → `setData` → `renderIfStale()`. Ring-buffer client-side
    (keep e.g. 30 s window for live; full run lands in history anyway).
  - Fallback path: if `loadVolcanoPlot()` resolves undefined or WebGPU is
    unavailable, the bundle already falls back to Canvas2D; if even that
    fails, fall back to `webgpu-scope` for time series and degrade X/Y to
    a simple canvas plotter — log a console warning, keep working.

Acceptance: with the sim at default tuning, a circle test at 5% override
shows visibly better ideal-vs-actual agreement than at 100%; applying a
15% torque limit mid-run produces visible stall lamps, frozen τ periods,
and no runaway target.

### 3.7 Section: Analysis — historical viewing + metrics — requirements 5, 6

1. **Run list** (from `machine.servo.runs.list`): table with run id,
   test kind, time, duration, end state, 2–3 key metrics; refresh +
   auto-refresh while any run is active. Delete button (technician).
   Because runs are persistent (requirement 14), this list survives
   server restarts — make that visible: rows for `Interrupted` runs get a
   distinct badge ("interrupted — partial data") and **pin/unpin toggle**
   (bookmark icon) protecting runs from retention eviction
   (`machine.servo.run.pin`); a storage footer shows usage
   (`machine.servo.storage.get`: N runs, X of Y bytes).
2. Selecting a run loads `run.info` + paged `run.export` (progressively
   — first chunk renders fast, rest streams in).
3. **Metrics dashboard**: grouped cards driven by `recommendedMetrics`:
   scalars with units and pass/hint coloring (e.g. circularity, radius
   error, phase error, lag RMS/max/P95, contour error, overshoot,
   settling time, detected delay, friction coefficients, bandwidth).
   Include the run's events timeline.
4. **Plots** — per the test's `recommendedPlots`:
   - X/Y(Z) ideal-vs-actual overlay with start/end markers.
   - error time series (per-axis lag, contour error magnitude).
   - error FFT (`spectrum`/`psd` in the VolcanoPlot ABI).
   - friction curve (velocity vs torque with fitted Stribeck overlay) for
     friction tests; step-response annotated plot for step tests; bode-ish
     magnitude plot for chirp.
   - every plot is one `VolcanoCanvas` Lit component from `plots/volcano.ts`
     with declarative build instructions — write small builder functions
     per plot type so sections stay declarative.
5. **Export**: client-side CSV/JSON download of samples + metrics (the
   data is already client-side after export paging); also offer the raw
   binary record for support bundles (`buildSupportBundle` precedent in
   `domain/analysis.ts`).

### 3.8 Section: Compare — requirement 7

1. Multi-select up to 4 runs (checkboxes in a compact run table) —
   ideally same test kind; warn otherwise but allow.
2. **Visual comparison**: overlaid plots — same axes, distinct colors
   with per-run legend entries, both for X/Y overlays and error time
   series; small-multiples option (one subplot per run) as a toggle.
3. **Numerical comparison**: metrics table — rows = metric keys, columns
   = runs, with delta column vs the first-selected (baseline) run and
   green/red improvement coloring. Bar-chart summary of headline metrics
   (VolcanoPlot `bar`/`groupedBar`).
4. Use cases to verify in e2e: same test before/after a tuning change;
   same test at different overrides; circle at two different centers.

### 3.9 Section: Tune (stretch, M7/M8) — identification & suggestions

- Surface system-identification results (delay, friction model fit,
  bandwidth) computed server-side, and LiveTune-style suggestions
  (diagnosis/recommendation strings from `PIDAnalysis` where applicable).
- Display-only first iteration. Applying suggested parameter changes to
  drives (e.g. writing loop gains via SDO) is out of scope for this plan;
  note it as future work.

---

## Part 4 — Milestones with step-by-step tasks

Each milestone ends green: build + all tests passing. **Never start the
next milestone with red tests.** Time estimates are deliberately omitted —
finish each properly.

### M0 — Scaffolding and verification harness

**Goal:** decisions locked, dev loop proven end-to-end with a trivial
vertical slice (no motion yet).

1. Read the orientation docs (Part 0). In particular
   `docs/IOProtocolFunctions.md`, `docs/IOProtocolStreaming.md`,
   `docs/IOProtocolMachineControl.md`, and the MachineService
   implementation of `machine.capture.*` (the closest analog: configure →
   produce data → export chunks).
2. Check the vendored VolcanoPlot bundle version vs the
   `dependencies/VolcanoPlot` submodule in TetherWebUI. If the bundle
   lacks `plot3d`/`setData`/interaction needed in later milestones, either
   refresh it per the instructions in `src/vendor/volcanoplot.ts` or file
   a clearly-scoped task and design the plots layer to degrade
   gracefully. Record the decision in the commit message.
3. Create the directory skeletons (Part 2/Part 3 file lists) with empty
   but compiling translation units. Create `tests/servo/` CMake wiring —
   follow how `tests/io/` targets are declared in
   `tests/CMakeLists.txt` (or wherever `tether_io_client_tests` is set
   up); remember test binaries are `EXCLUDE_FROM_ALL`.
4. Reserve and document the `machine.servo.*` namespace: add a section
   to `docs/IOProtocolMachineControl.md` (or a new
   `docs/IOProtocolServoTest.md` linked from it) describing the
   namespaces, states, and wire types as designed in 2.9. Writing this
   first forces wire-format decisions before code.
5. Vertical slice proof: register a single no-op function
   `machine.servo.capabilities` returning `{axisCount:3, schemaVersion:1}`
   in `web_dashboard_example` and call it from a vitest in TetherWebUI
   using the real client against the running example (pattern:
   `src/e2e.test.ts`). This proves InvokeEx plumbing before any motion
   exists.

**Acceptance:** `cmake --build build -j8` green; new empty test targets
build; `npm test` green incl. the new capabilities test.

### M1 — Servo core in the proper modules: scaling, clock, geometry, sim fidelity

**Goal:** all pure-logic pieces with unit tests **in the module they
belong to** (module reuse rule, 2.0); no IO, no executor yet.

1. `tether::motion::AxisScaling` + validation + round-trip tests (2.1),
   added to the motion module's test suite.
2. `tether::motion::TrajectoryClock` (2.4) + tests: override scaling,
   freeze holds τ exactly, resume continues from frozen τ, cumulative
   frozen-time accounting, override changes mid-freeze.
3. `MachineEnvelope` validation (2.2) + tests.
4. **LiveTune feature** `IAnalyticTrajectory` implementations for the
   full catalog (2.3) + tests **in the LiveTune suite** (continuity,
   start/end rest, analytic peaks, circle radius exactness, parity with
   MachineTester's generated vectors). Port math from
   `src/livetune/MachineTesterTrajectory.cpp` — when in doubt, match its
   numerics and cite the line in a comment; refactor MachineTester to
   consume the analytic evaluators where feasible. Document the new
   feature in `docs/LiveTune.md`.
5. `TestSpec` catalog table (data-driven descriptors for every kind,
   params, recommended plots/metrics) + a test asserting every param key
   in every spec is consumed by its generator (catch typos).
6. Simulated drive fidelity upgrade (2.7): servo lag, torque saturation,
   load torque/friction, realistic 0x6077, 0x6072 enforcement, flag-gated
   legacy behavior. Extend `tests/io` sim tests: a CSP ramp now shows
   lag; a tight torque limit produces following error.
7. TypeScript trajectory mirror (`src/servo/trajectory.ts`) + shared test
   vectors: export a JSON file of (config, τ, expected positions) from a
   C++ test, consume it in a vitest — the two implementations must agree
   to 1e-9 mm. This is what makes the client-side preview trustworthy.

**Acceptance:** livetune + motion test suites green incl. the new
features; sim tests demonstrate lag and torque saturation; vector parity
green.

### M2 — Executor, stall detection, recording, persistence

1. `tether::motion::StallDetector` + state-transition tests (2.4) in the
   motion suite: saturation flicker rejection, freeze entry/exit,
   cumulative abort.
2. `TestExecutor` (2.5) against `SimRig` with the 1 kHz injected clock:
   - state machine transitions incl. all abort paths,
   - speed override live changes (geometry invariance: same positions per
     τ regardless of override history),
   - torque limit apply/restore incl. mid-run changes,
   - stall freeze per-axis vs coordinated semantics (use a friction-sweep-
     like independent test vs a circle),
   - recording rows complete and correctly timestamped,
   - hard-limit runtime enforcement (construct a case bypassing validation
     — the tripwire must fire).
3. `RunStore` + `RunPersistence` (2.8.1) tests:
   - round-trip: seal a run, construct a *new* RunStore on the same
     directory, `recoverFromDisk()` — header, metrics, events, and every
     sample byte-identical;
   - crash recovery: write an `incomplete` header + partial `.bin`
     (incl. a torn trailing row) → recovery yields state `Interrupted`,
     samples truncated to the last complete row, `metrics.partial = true`;
   - corrupt file quarantine; retention eviction (count/bytes/age) with
     pinned-run exemption; disk-full degradation never crashes;
   - chunked export cursor correctness, served from the `.bin` file.
4. Metrics at seal (2.8): wire LiveTune analyses, **adding the missing
   per-sample error-series API and `RunComparison` to LiveTune proper**
   with tests; verify on synthetic data with known answers (e.g. inject a
   constant lag → RMS lag equals it; circle with radius error →
   circularity metric matches analytic value).

**Acceptance:** `test_executor` simulates the user's exact scenarios —
including "torque-limited axis stalls, clock freezes, no runaway target,
resume after catch-up, abort after cumulative stall" — all green;
`test_persistence` proves restart survival and crash recovery.

### M3 — IO surface + example-server integration

1. Factor tagged-wire helpers into `detail/TaggedWire.hpp`; adjust
   `MachineService.hpp` includes (no behavior change; existing tests must
   stay green).
2. Implement `ServoTestService` (2.9): all functions incl. pin/storage,
   lease+role checks, rate limiting on mutating calls, operation-tracker
   integration, journaling. Follow `machine.capture.*` for chunking and
   `machine.authority.*` for lease checks.
3. Ring-stream live trace: bind via `Session::bindRingSource`; producer
   writes in `tick()`. Verify row layout matches `RunSample` exactly and
   is fixed-layout for the fixed-entry projection — the same bytes land
   in the `.bin` file (format symmetry, 2.8.1).
4. Wire everything in `web_dashboard_example` (`--axes N`,
   `--servo-data-dir`), 1 kHz thread, `recoverFromDisk()` at startup.
5. `tests/io/test_io_servo_service.cpp`: end-to-end over
   `MessagePipeTransport` (pattern: `tests/io/test_io_client_commands.cpp`)
   — configure scaling, validate, arm, start, step the sim clock, watch
   completion, list/info/export runs, pin, delete. Cover authz failures
   (no lease → arm rejected; operator role → configure rejected).
   Include a **restart test**: tear down the server object, reconstruct
   it on the same data dir, and confirm the completed run is still
   listable and exportable byte-for-byte.
6. Update `docs/IOProtocolServoTest.md` with the final wire formats
   (field keys, widths) — the doc written in M0 gets corrected to match
   reality; document the `.hdr`/`.bin` file formats in the same doc,
   explicitly stating they are byte-identical to the wire formats.

**Acceptance:** C++ e2e green incl. restart survival; manual smoke:
`tether_io_client` can invoke `machine.servo.tests.list` against the
running example.

### M4 — Web UI foundation + Setup + Geometry

1. `src/servo/servo-state.ts` — codecs + client facade. Mirror field
   widths exactly; extend `src/e2e.test.ts`-style contract coverage.
2. DataHub `'servo'` topic + trace stream muxing; absence-of-service
   empty state.
3. Shell activity registration, lazy element, ⌘K deep links,
   section-nav skeleton with empty section placeholders rendering.
4. Setup section (3.3) complete incl. gear-ratio editor, limits editor,
   acknowledgment flow, lease integration.
5. Geometry section (3.4) complete incl. VolcanoPlot workspace preview
   with live position trace and test-path preview (client-side trajectory
   math from M1.6), capture-position, numeric entry.
6. Unit tests (vitest) for codecs, form generation, scaling math; a
   Playwright smoke spec that opens the activity and sections against the
   example server.

**Acceptance:** a user can configure a simulated 3-axis machine's gearing
and limits and see the workspace preview with live position in the
browser; e2e green.

### M5 — Tests section + Run section (the core UX)

1. Tests section (3.5): catalog browser, generated forms, dry-run
   validation display, axis picker, sequences, deep link to Run.
2. Run section (3.6): control strip, override slider, torque controls,
   stall lamps/event line, live plots (X/Y live trace, ideal-vs-actual,
   deviation series) with the VolcanoPlot render loop and fallbacks.
3. Plot component library (`plots/`): `volcano.ts` wrapper with proper
   lifecycle (create on attach, `destroy()` on detach, resize observer,
   theme adaptation); typed builders per plot kind.
4. Vitest: form generation from spec, override debounce logic, buffer
   windowing; Playwright e2e: run a circle test end-to-end on the sim at
   low speed, assert completion state appears and plots render non-empty
   canvas pixels; run the torque-stall scenario and assert the
   clock-frozen banner appears (drive the sim into stall via the torque
   limit UI control itself).

**Acceptance:** the user's central workflows are operable in the browser
against the sim: geometry check at 5%, torque-limited run with automatic
stall pause, live ideal-vs-actual curves.

### M6 — Analysis + Compare

1. Analysis section (3.7): run list (incl. pin toggle, interrupted
   badges, storage footer), progressive export loading, metrics
   dashboard, per-test plot sets, CSV/JSON download.
2. Compare section (3.8): multi-select, overlays, small multiples,
   metrics delta table, grouped bars.
3. E2E: execute two runs at different overrides, compare them, verify
   delta table numbers against export data sampled in the test itself
   (compute expected RMS lag in the test from raw samples). Plus the
   persistence e2e: restart the example server process, reload the page,
   and assert the earlier runs are still listed and openable.

**Acceptance:** full visual + numeric comparison working in browser; all
tests green; run history demonstrably survives a server restart.

### M7 — Polish, sequences UX, Tune section (display-only), heatmaps

1. Sequence runner UX: progress across tests, per-test mini results,
   abort-all; server-side sequence descriptors (already in catalog from
   M5 if designed there — otherwise now).
2. Tune section (3.9) display-only.
3. (If time allows, otherwise defer) performance heatmap plots using
   LiveTune `PerformanceHeatmap` outputs over workspace sweeps —
   VolcanoPlot `heatmap`/`surface` visualize these naturally.
4. a11y pass, keyboard navigation, dark/light theme verification,
   `npm run format:check` clean.

### M8 — Real hardware path + hardening

1. `DS402Rig` implementation (2.6) + documentation
   (`docs/ServoMagician.md`) for embedding in real applications: cyclic
   integration, PDO vs SDO torque-limit paths, constraints (SDO writes
   are slow — torque limit changes take effect with mailbox latency;
   document honest numbers).
2. Hardware validation procedure document: checklist for first power-on
   with a real machine — limits verification order (verify scaling with a
   slow small move first, then envelope, then tests), rollback steps.
3. Legacy cleanup decision: the old `views/drives.ts`/`views/motion.ts`
   monolith surfaces stay or shrink — propose and execute after user
   review; do not silently delete.
4. Soak test: scripted overnight run of randomized valid test configs
   against the sim; memory-cap and disk-retention enforcement of
   `RunStore` verified (incl. eviction during the soak itself);
   stream stability over long sessions.
5. Final docs: update `docs/ServoMagician.md` (user-facing),
   TetherWebUI `README.md` feature list, and both repos' AGENTS.md with
   the new build/test entry points.

---

## Part 5 — Testing strategy summary

| Layer | Tooling | What must be true before merge |
|---|---|---|
| module features | gtest (`tests/livetune`, `tests/motion`) | analytic trajectories, scaling, stall detector, trajectory clock, comparison stats — in the module they belong to |
| servo core | gtest (`tests/servo`) | all pure logic incl. edge cases |
| executor | gtest + sim clock | deterministic end-to-end runs, all abort paths |
| persistence | gtest (`test_persistence`) | restart round-trip, crash recovery (torn rows, incomplete headers), retention/pinning, corrupt quarantine |
| IO service | gtest over MessagePipe | wire formats, authz, chunking, restart survival |
| TS units | vitest | codecs, forms, scaling, trajectory parity vectors |
| browser e2e | Playwright + example server | circle run, stall scenario, compare flow, **server restart mid-history → runs still listed** |
| format/lint | `npm run format:check`, tsc | clean |
| memory | RunStore cap test, long-run soak | no unbounded growth — memory or disk |

Remember the Tether-specific pitfalls (from AGENTS.md): always build test
targets explicitly before running (`EXCLUDE_FROM_ALL`); `-j8` max;
`AnalyticalExtrusionGcodeTest.RealGcode_KissenPunctperi` is machine-local
and not a CI test — do not copy that pattern; new tests must be
self-contained.

## Part 6 — Safety notes (non-negotiable)

- Nothing in this feature is a safety function. The UI must repeat the
  existing banner language; hard limits are software limits only.
- Server-side enforcement for everything; the browser is untrusted input.
- Torque-limit restore on terminal states is a hard requirement with a
  dedicated test.
- Abort must be honored in every state within one tick; quickstop
  participants on any drive fault.
- A run can only be armed with an authority lease; arming validates the
  full trajectory against the envelope even if the client claims it
  already validated.
- Rate-limit mutating IO calls as MachineService does; audit-journal
  every mutation with actor identity.

## Appendix A — Open questions to resolve with the user before M1

1. Axis count beyond 3 — the design caps at 3 participating axes per test
   (per requirements) but non-participating observation is specced; is
   observing more axes needed?
2. Should sequences support branching/loops, or is a linear list enough
   for v1? (Plan assumes linear.)
3. ~~Server-side persistence of runs across restarts?~~ **DECIDED (user):
   yes, full persistence — see 2.8.1.**
4. VolcanoPlot bundle refresh: is emscripten available on the build
   machine, or should missing features be upstreamed as a VolcanoPlot
   task first?
5. Units beyond mm (inch mode) — out of scope for v1?

## Appendix B — Reference implementation map (studying order)

1. `include/tether/io/MachineService.hpp` — service/capture/operations patterns
2. `docs/IOProtocolStreaming.md` + `include/tether/io/RingStreamSource.hpp` — live data path
3. `src/livetune/MachineTesterTrajectory.cpp` — generation math to port
4. `src/livetune/MachineTesterAnalysis.cpp` — metrics math to reuse
5. `include/tether/motion/Cia402MotionController.hpp` — speed-factor + coordination precedent
6. `src/plc/plc-ide.ts` (TetherWebUI) — activity/section architecture to mirror
7. `src/data/hub.ts`, `src/domain/machine-control.ts` (TetherWebUI) — client plumbing
8. `src/vendor/volcanoplot.ts` + `public/vendor/volcanoplot/volcano.d.ts` — plotting API
9. `src/webgpu-scope.ts` — high-rate streaming render fallback
10. `include/tether/io/SimulatedCiA402Drive.hpp` — the test double to upgrade
