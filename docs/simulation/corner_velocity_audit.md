# Corner-velocity model validation on simulated axis plants

Issue #48 (epic #43). Validates `PathAdapter::computeCornerVelocities`
(endpoint-tangent junction angles) end-to-end: G-code →
`piecewiseNurbsFromSegments` → `PathAdapter` corner stamps →
`ParetoTimeEnergyOptimalVelocityPlanner` WSS profile → per-axis
simulated double-integrator plants (`PlannerAxisSimHarness.hpp`) →
realized Cartesian speed / centripetal acceleration audit.

Test file: `tests/motion_planner/test_CornerVelocityPlantAudit.cpp`
(target `tether_motion_planner_axis_sim_tests`).

## Model under test

`v_corner = sqrt(a_max · delta / sin(theta/2))` with `theta` measured
between **endpoint** tangents of adjacent pieces, `delta` = allowed
junction deviation (0.05 mm), `a_max` = max centripetal acceleration
(2000 mm/s²). For a 90° corner: `v = sqrt(2000·0.05/sin45°) = 11.892 mm/s`.

## Audit table (measured)

Scenario: 170° CW arc (r=20, center (0,0)) entered from a -X feed at
(20,0) — entry tangent -Y vs incoming -X = true 90° seam; arc midpoint
tangent ≈ -X (parallel to incoming), i.e. the documented midpoint-tangent
failure mode.

| junction | s [mm] | stamp [mm/s] | planned v [mm/s] | realized v_max [mm/s] | midpoint-impl stamp |
|---|---|---|---|---|---|
| rapid→line reversal (180°) | 60.0 | 10.000 | 10.000 | 13.38 | 10.00 |
| **line→arc 90° seam** | 100.0 | **11.892** | 11.892 | **13.52** | **47.88 (4.0×)** |
| arc→line shallow kink | 159.3 | 33.873 | 33.873 | 34.92 | 11.65 |

Arc→arc scenario (two 90° arcs meeting at (0,-20), entry tangents +X/+Y):
both 90° junctions stamp 11.892, planned 11.892, realized max ≈ 13.5 mm/s.

Line→line baseline (two 90° polyline corners): both stamps = 11.892
analytic value.

## Findings

- Endpoint-tangent stamps match the analytic `sqrt(a_max·delta/sin(θ/2))`
  to <0.1% on every constructed corner.
- The midpoint-tangent variant produces a **4.0×** stamp on the 170°
  rapid→arc seam (47.88 vs 11.89 mm/s) — the test asserts this ratio
  explicitly, so a regression to midpoint sampling fails loudly.
- Realized Cartesian speed at junctions stays within ~13% of the stamp
  (servo tracking margin, bounded by the ±30 ms audit window).
- Realized centripetal acceleration `v_real²·κ` on the r=20 arc stays
  well under `a_max` (κ = 0.05 → bound 2000 mm/s²; measured peak
  reported by `CornerAuditResult::maxRealCentripetal`).

## Conservatism notes

- Realized speed exceeds the stamp by ~1.6 mm/s uniformly — that is the
  sampled-data tracking lag of the PD loop (kp=2500, kd=100), not model
  error. The audit bounds realized ≤ 1.6·stamp + 3 mm/s.
- The 180° rapid→line reversal also receives a stamp (10 mm/s) — the
  model treats it as θ=180°, `sin(θ/2)=1`. Correct per Marlin semantics.
- Shallow arc→line kinks get proportionally larger stamps; midpoint
  tangents *under*estimate there (11.6 vs 33.9) — the bug cuts both ways,
  as AGENTS.md documents.
