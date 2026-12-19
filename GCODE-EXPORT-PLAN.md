# GCODE-EXPORT-PLAN.md — complete

Audit iteration 4: **all remaining work is done and verified.** The
certified G-code export implementation (`include/tether/export/`,
`src/export/`, `tests/export/`, `examples/gcode_motion_export.cpp`) meets
this plan's acceptance criteria. This file is retained only for the
accepted v1 limits below — lift any of them only via a new explicit plan.

## Verification (audit iteration 4, rebuilt binaries)

- **N1 — aux-event feed desync: fixed.** The aux-event branch of
  `emitZerosUpTo` now sets `lastF = qFeed` and `modalMotion = "G1"` with
  the tracker invariant comment (`src/export/GCodeEmitter.cpp` ~line 545).
  Regression test
  `GCodeEmitterTest.AuxEventFeedDoesNotDesynchronizeMotionFeed`
  (`tests/export/test_gcode_emitter.cpp:408`) covers all three variants:
  stale-feed equality (F800 must re-emit), differing feed (F900), and
  `minimizeModalWords = false`.
- **N2 — `modalMotion` tracker: fixed** together with N1; the invariant
  comment states that every emitted line changing machine modal state must
  update the corresponding tracker.
- **N3 — dialect scope: documented.** `GCodeDialect` doc in
  `include/tether/export/GCodeEmitter.hpp` states `RS274Tether` emits
  `G4 S<seconds>` (not LinuxCNC-compatible) and that Tether's interpreter
  reads `G4 P` as milliseconds; `GCodeInterpreter_gcodes.cpp` `case 4`
  carries the P-as-ms deviation comment. A separate `RS274LinuxCNC` dialect
  remains the correct design if LinuxCNC output is ever required.
- **N4 — `AGENTS.md` wording: updated.** The "Certified G-code export"
  section now states the §8.4.3 branch-and-bound gate is implemented and
  exact only for piecewise-linear input, the `lambdaFloor` resolution
  limit, and the updated pruning description (vertex-annulus probe,
  `disableReachPruning`).
- `tether_export_tests`: **167/167 pass** after rebuild.
- `tether_klipper_core_tests --gtest_filter='GcodeExportMoveParityTest.*'`:
  **4/4 pass** (the parity suite lives in the core binary — the features
  group regex does not match `test_gcode_export_move_parity.cpp`).
- `tether_klipper_host2_tests --gtest_filter='SerialLineControl.*'`:
  **4/4 pass**.
- Aux-event smoke test (`gcode_motion_export` on the §3 reproducer
  program): every motion block after an aux line carries its own explicit
  `F` word; E deltas conserve the input total (+0.7).

## Accepted v1 limits (documented — do not implement without a new plan)

- **Resolution-limited arc existence proof** (M1): arcs certifiable only
  inside λ-intervals narrower than `lambdaFloor` (≈1e-12·scale) or exactly
  at the tolerance boundary may be missed. Inherent to certified numerics,
  not a bug.
- **Curved input pieces**: the fixed-end arc existence proof covers
  piecewise-linear input only. For curved input the fitter may miss
  feasible arcs that span multiple curved pieces; the compressor honestly
  reports `exactOptimalWithinDeclaredModel = false` in that case.
  Strengthening requires curve-exact (non-chord) necessary conditions —
  a new research-grade task, not a fix.
- **Generic full-circle invention** for closed tessellated input remains
  disabled; full circles are candidates only through strict exact-circle
  recognition.
- **`coordinatePrecision < 9`** is rejected with `InvalidOptions`
  (spec-compliant). Lifting it requires deriving a conservative
  per-precision quantization allowance and reserving it from the user
  tolerance at compression time.
- **E-only moves without any XYZ word** (`G1 E-0.8`) are dropped by the
  interpreter before conversion and cannot become aux events; zero-length
  extrusion moves that repeat an axis word are captured. Documented
  parser limitation.
- **`G4 S` dwell / `G4 P`-as-ms parsing**: dialect tension, documented but
  intentionally unresolved in v1 (see N3 resolution above).
- **minCruiseRatio / full Klipper look-ahead queue modeling** is not
  implemented; the execution report carries
  `min_cruise_ratio_modeled: false` and `modelLabel` documents the
  pairwise-estimate nature.
- **Pressure advance / input shaping / nozzle pressure dynamics** are
  outside the export model entirely (nominal extrusion only).
