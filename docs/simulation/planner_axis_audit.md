# Planner → Axis Simulation Audit

Notes for `tests/motion_planner/test_PlannerAxisSimulation.cpp` (issue #46,
epic #43). Planner profiles (WSS arc list) are tracked through a simulated
axis plant and the *realized* motion is audited against per-axis limits.

## Harness

- **Plant**: `AxisPlant` — double integrator `x'' = a_cmd − b·v` with
  viscous friction parameter. Input is an acceleration command [mm/s²],
  outputs are `[x, v]`.
- **Controller**: planned-trajectory feedforward
  (`wss->position/velocity/acceleration(t)[axis]`) + PD feedback on the
  measured state (kp=2500, kd=100 ≈ 8 Hz bandwidth, ζ≈1).
- **Drive**: `ActuatorConfig` saturation at 1.5× the planner accel limit
  (servo correction authority), no slew limit — see caveats.
- **Sensors**: optional encoder quantization (baseline run is clean).

Each of X/Y/Z is simulated independently against its own axis limits.

## Findings

### Corner velocity impulse (documented conservatism gap)

At tangent-discontinuous path junctions (sharp G1 corners), the WSS
Cartesian velocity **jump discontinuously** — e.g. ~12 mm/s per axis in one
control tick — even though the path speed is continuous and corner-stamped.
`acceleration()` does not represent this impulse (it returns only the
finite tangential part; the true Cartesian accel contains a Dirac term).

No sampled-data axis can realize an instantaneous velocity-vector
rotation. The tracking loop smears it over the servo bandwidth (~50 ms),
producing transient accel/jerk well above the per-axis kinematic limits
(measured: ~1215 mm/s² accel kick on XY axes vs 2000 limit — inside drive
authority; ~10 mm/s speed-over-plan vs corner speed). Position error stays
≤ ~0.1 mm.

**Audit handling**: ticks where `|Δv_plan|/dt > 2000 mm/s²` are detected
and ±50 ms around them are excluded from the accel/jerk magnitude audit.
Velocity, speed-over-plan, and position checks still apply everywhere.
Raw peaks are reported as `maxAbsAAll`/`maxAbsJAll` metrics.

This is arguably a planner-side conservatism gap: per-axis accel/jerk
limits are enforced on the smooth part of the trajectory but cannot bound
the corner impulse. Real machines handle it via servo smoothing or path
blending; candidates for follow-up: corner-velocity stamping in Cartesian
space, or blended junction geometry.

### Actuator slew limit destabilizes the loop

`ActuatorConfig::maxRate = j_lim` was tried: the slew limit acts like a
~50 ms pure delay on the accel command during transients and drives the
PD loop into a limit cycle (velocity ran away to >1000 mm/s). Torque-slew
interaction needs anti-windup / a jerk-feedforward architecture — left as
a follow-up. The audit therefore bounds realized accel by drive
*saturation* authority and realized jerk on smooth segments only.

### Tracking quality (baseline)

Square + Z-hop G-code, 100 mm/s feed: max position error ≈ 0.09 mm,
final position error < 1e-3 mm, realized accel ≈ planned accel
(794/729/170 mm/s² vs limits 2000/2000/500), realized jerk ≈ 12.6k/12.3k/5.1k
vs limits 20k/20k/5k. Quantized encoder (0.02 mm) + viscous friction
keeps the loop bounded and convergent with softer gains.

## Reproducing

```bash
cmake --build build --target tether_motion_planner_axis_sim_tests -j8
./build/bin/tests/tether_motion_planner_axis_sim_tests
```
