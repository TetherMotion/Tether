# Pressure Advance

## Overview

Pressure advance (PA) compensates for the compressibility of the molten
polymer in the hotend. Without compensation, the filament column acts as a
spring: extrusion pressure lags behind filament motion, causing
under-extrusion at the start of a print move and over-extrusion (oozing,
blobs) at the end. Pressure advance *pre-positions* the extruder ahead of
the nominal filament position in proportion to the instantaneous extrusion
velocity, building and releasing pressure in phase with the motion instead
of behind it.

The classic linear law (Klipper pressure advance) is

$$ \delta e(t) = \text{PA} \cdot v_e(t) $$

where `PA` is a time constant (typically 0.02–0.1 s for direct drive,
longer for Bowden setups) and $v_e$ the nominal filament velocity. The
physical extruder position is then

$$ p_{\text{phys}}(t) = e(t) + \text{PA} \cdot v_e(t) $$

Tether additionally implements non-Newtonian models (`power_law`,
`cross_wlf`) whose offsets are superlinear in flow rate — see
[NonNewtonianPressureAdvance.md](NonNewtonianPressureAdvance.md). The
velocity-planning coupling described below applies to the linear model;
the non-linear models share the same architectural pattern but their
planner-side coupling uses the linear coefficient as a conservative
linearization.

## The kinematic demand chain

Because the PA offset is proportional to *velocity*, the physical motion
the extruder hardware executes is differentiated into the next higher
derivative at every level:

$$
\begin{aligned}
p_{\text{phys}} &= e + c\,v_e \\
v_{\text{phys}} &= v_e + c\,a_e \\
a_{\text{phys}} &= a_e + c\,j_e \\
j_{\text{phys}} &= j_e + c\,s_e
\end{aligned}
$$

with coupling coefficient `c` (the PA value) and nominal filament
kinematics $v_e, a_e, j_e, s_e$ (velocity, acceleration, jerk, snap).

**This is the architecturally decisive property**: whatever limits the
velocity planner enforced on the *nominal* motion, the *physical* demand
exceeds them by `c` times the next derivative. Measured on a
representative high-speed print move (100 mm line, extrusion ratio 0.1,
200 mm/s, 3000 mm/s²):

| PA value | physical velocity demand | physical accel demand |
|----------|--------------------------|-----------------------|
| 0.05 s   | +3 % over nominal        | +8 % over nominal     |
| 0.10 s   | +13 % over nominal       | +32 % over nominal    |

The amplification is asymmetric in time: it *adds* to the demand during
acceleration phases and *subtracts* during deceleration (including the
physical reversal at end-of-extrusion that performs the pressure release).

The jerk-level amplification is proportionally the largest, but jerk
limits are motion-quality constraints rather than hardware-survival
constraints — stepper motors physically constrain velocity (speed/flux)
and acceleration (torque). Both are exactly the levels where the
amplification is moderate but significant.

## Smoothing

Real PA implementations do not feed the raw velocity into the offset —
they smooth it over a short window (default 40 ms) to avoid exciting the
extruder drive train at every velocity discontinuity. Tether implements
the exact upstream Klipper kernel, a **triangular-weighted** average:

$$
v_{\text{smoothed}}(t) = \frac{1}{h^2} \int_{t-h}^{t+h}
v_e(x)\,(h - |t - x|)\,dx, \qquad h = \frac{t_{\text{smooth}}}{2}
$$

Properties of this kernel:

- fixed $h^2$ normalization — velocity *outside* the loaded trajectory is
  zero (upstream null-move semantics), so smoothing genuinely dilutes
  velocity peaks near motion boundaries instead of renormalizing them
  away;
- positive and normalized, so it never amplifies: the smoothed signal's
  peaks are bounded by the raw signal's;
- commutes with differentiation, so the demand chain above applies to
  the smoothed kinematics identically.

Because convolution with the triangular kernel is a weighted average,
**evaluating constraints on the unsmoothed kinematics is conservative**
for planning purposes: smoothing only ever reduces peak demand.

## Implementation architecture

There are three independent PA application paths, plus the planner-side
coupling:

### 1. Host-emulation trapq path (upstream-compatible)

`ExtruderStepperKinematics` is a faithful port of upstream Klipper's
`kin_extruder.c` (pinned commit `ce7002be`). Pressure advance is applied
inside the extruder's trapq evaluation — step generation integrates

$$ \text{pos}(t) + \text{PA} \cdot \text{vel}(t) $$

with the triangular smoothing kernel evaluated in closed form over the
piecewise-polynomial trapq moves. This path is used when Tether emulates
the Klipper host side and is upstream-exact, including the
`can_pressure_advance` gate (PA applies only to moves that both extrude
and have X/Y motion — never to retractions).

### 2. MotionTranslator path (klipper wire protocol)

`MotionTranslator` applies PA as a post-planning position offset series
to the extruder axis of a finished `MotionPlan`. Two sub-paths:

- **analytical** (preferred): when the plan carries an analytical WSS
  profile, the smoothed offset is computed in closed form per arc — the
  triangular kernel times polynomial arc velocities is piecewise
  polynomial and integrated exactly;
- **sampled fallback**: for non-analytical profiles, a discrete
  triangular convolution over uniform time samples.

Both conserve filament exactly (net extrusion is invariant under PA; the
offset is zero at rest at both ends of a move).

### 3. Planner-side coupled constraints (this implementation)

The first two paths apply PA *after* planning — the planner never sees
the amplified demand. The third mechanism closes that gap: the Pareto
velocity planner's per-axis constraint evaluation can account for the
coupling so that the *physical* demand — not the nominal — stays within
the configured axis limits. See below.

### 4. Post-planning certification

`PhysicalDemandCertifier.hpp` evaluates the finished time-parameterized
profile and measures the exact instantaneous physical demand per axis —
no worst-case assumptions — reporting peaks, limit utilization, and
violations. This complements the conservative planner-side treatment with
exact information, and regression-tests its soundness.

## Coupled constraints in velocity planning

### Configuration

The coupling is configured per axis in `AxisLimits`:

```cpp
KinematicLimits<Dim, double> lim;
// ...
lim.axis.velocityFeedforward[3] = 0.05;   // PA coefficient [s] on the E axis
lim.axis.feedforwardRequiresOtherAxes[3] = true;  // classic PA gate
lim.axis.maxVelocity[3] = 45.0;           // REAL extruder hardware limits
lim.axis.maxAcceleration[3] = 800.0;
```

Properties of the design:

- **Arbitrary axes, arbitrary count.** Every axis carries its own
  coefficient. Multi-extruder machines assign one coefficient per
  extruder axis; auxiliary axes (A/B/C rotaries, syringe pumps, …)
  couple identically. Axes that are stationary on a piece contribute no
  coupling terms there (their tangent/curvature/jounce components are
  zero), so inactive tools exempt themselves automatically.
- **The other-axes gate** reproduces the upstream semantics: coupling is
  only enforced where at least one *other* axis moves significantly.
  Without the gate, extrusion-only moves (retractions) would face the
  full amplification — with realistic limits they would be nearly
  infeasible, because the PA term `c·a` at ramp start would consume most
  of the velocity budget before any actual velocity is reached. Upstream
  Klipper makes the same choice for the same reason.
- **Zero coefficient = classical behavior, bit-exact.** Uncoupled axes
  and uncoupled configurations follow the exact original code path.

### What the planner enforces

The constraint evaluation transforms the per-axis limits into constraints
on the physical quantities. In path coordinates (arc length `s`, path
velocity `v`, path accel `a`, path jerk `η`; tangent `T`, curvature
vector `κ⃗`, jounce `j⃗`):

**Velocity** — physical velocity demand must fit the axis limit:

$$ |v_{\text{phys},i}| = |T_i v + c\,(T_i a + \kappa_i v^2)| \le v_{\max,i} $$

The accel `a` is unknown when the velocity envelope is computed, so the
evaluation worst-cases it over the piece's own accel authority with sign
alignment:

$$ |T_i|\,v + |c\,T_i|\,a_{\text{budget}} + |c\,\kappa_i|\,v^2 \le v_{\max,i} $$

This is conservative during cruise (where `a = 0` and the coupling term
in fact vanishes) but sound everywhere, and it is folded into the
existing velocity-for-authority bisection in the authority-probe pass.

**Acceleration** — the physical accel constraint couples both control
variables:

$$ |(T_i + 3c\kappa_i v)\,a + (\kappa_i v^2 + c\,jounce_i v^3) + c\,T_i \eta|
   \le a_{\max,i} $$

Note how the effective coefficient of the tangential accel is no longer
the bare tangent `T_i` but `T_i + 3c\kappa_i v` — accelerating through a
curve physically changes the extruder's feedforward velocity demand.

The jerk `η` is not yet bounded when acceleration authority is evaluated
(the solver computes bounds acceleration-first), so its contribution is
worst-cased as a reserve `|c\,T_i|\,\eta_{\text{budget}}`. The budget is
the **pulse-realizable jerk** `min(j_{\text{bound}}, \sqrt{a_{\text{bound}}\,\sigma})`
— the peak jerk the pulse construction itself can command at the piece's
accel and snap budgets (see `makePulse()`), not the raw configured jerk
limit. This distinction matters physically: at the end of a jerk ramp
the acceleration is near its peak *and* the jerk is at its peak, so the
coincident worst case is genuine — but it is bounded by what snap-limited
pulses can actually produce. Using the raw jerk limit instead would make
realistic configurations infeasible outright (e.g. PA 0.08 s × tangent
fraction 0.1 × jerk 15000 mm/s³ would reserve 120 mm/s² of accel budget
before any motion is allowed). Since the initial accel budget is the
largest the piece can see, the reserve stays sound as the bounds tighten.

**Jerk** — the physical jerk adds `c` times snap:

$$ |j_{\text{nom},i}| \le j_{\max,i} - |c\,T_i|\,\sigma_{\text{budget}} $$

The tangential snap component `T_i·σ` is exact for straight-line motion
(the dominant extrusion geometry). Geometric snap contributions would
require fourth-order arc-length derivatives, which the path interface
does not expose — the same documented limitation that makes per-axis
snap limits generally infeasible in this solver.

### Degree-1 authority probes

A structural prerequisite fell out of this work: straight-line pieces
previously contributed **no interior evaluation points** to the authority
pass (their envelope candidates are endpoints only, and endpoints are
honoured by boundary speeds rather than the interior constraint
evaluation). Consequently per-axis acceleration and jerk limits were
never evaluated at all on straight pieces — the most common piece type in
printing. Since the constraint coefficients are position-invariant along
a straight piece, a single midpoint probe now represents the entire piece
exactly. This fix tightens constraint enforcement for *all* axes on
straight moves, independent of pressure advance.

### Conservativeness

The planner-side treatment is sound but conservative in three places:

1. velocity coupling assumes worst-case sign alignment of the accel term
   — during cruise the true contribution is zero;
2. the accel constraint reserves `|c·T|·η` at the full jerk budget
   although maximum jerk and maximum accel rarely coincide in time
   (during an accel plateau jerk is near zero; during jerk phases accel
   is small);
3. the jerk reserve neglects geometric snap components.

The exact post-planning certifier quantifies how much margin the
conservatism leaves: certify the finished plan and compare utilization —
if the planner was overly conservative for a particular machine, the
certified utilization will sit well below 1 and the axis limits can be
relaxed correspondingly.

Measured on the reference scenario (100 mm print move at ratio 0.1,
PA = 0.08 s, extruder accel limit 90 mm/s²): the uncoupled plan's
physical demand is 94.9 mm/s² — a real limit violation the planner could
not see — while the coupled plan certifies at 21.8 mm/s² at a cost of
~1.5× move duration. The gap between the necessary tightening (~5 %)
and the conservative tightening is the price of pre-planning worst-case
analysis; the certificate tells you exactly how much you paid. Users
who configure honest (lower) snap limits reduce the jerk reserve
directly, since the pulse-realizable jerk scales with
$\sqrt{a_{\text{bound}}\,\sigma}$.

## Non-linear compensation laws

All pressure-advance-family compensation models share one mathematical
form — a velocity-dependent position offset:

```
p_phys(t) = p(t) + f(v_e(t))
```

Linear PA is the degenerate case `f(v) = c·v`. The power-law and
Cross-WLF models are nonlinear instances whose derivatives enter the
demand chain at every order:

```
v_phys = v + f′(v)·a
a_phys = a + f′(v)·j + f″(v)·a²
j_phys = j + f′(v)·s + 3·f″(v)·a·j + f‴(v)·a³
```

### The FeedforwardLaw interface

`tether/motion_planner/FeedforwardLaw.hpp` is the mathematical interface
between the compensation system and the planning subsystem. A law object
evaluates the exact derivative jet `{f, f′, f″, f‴}` at any axis
velocity, plus worst-case coverage queries over a velocity transit
interval `(0, vMax]`:

- `evalAtMaxGain(vMax)` — the derivative jet at the velocity of maximum
  gain |f′| in the interval;
- `maxAbsSecondDeriv(vMax)` / `maxAbsThirdDeriv(vMax)` — worst |f″| and
  |f‴| over the interval, whose maxima generally occur at *different*
  velocities than the gain maximum.

Implementations: `LinearFeedforward` (constant jet), `PowerLawFeedforward`
(exact algebraic derivatives), `SplineFeedforwardLaw` (natural cubic
spline with exact piecewise-polynomial derivatives — the vehicle for
laws with no closed form).

### Why worst-case coverage is necessary

The planner's scalar-bound architecture assigns piece-uniform control
bounds, but a pulse transits a *range* of velocities. Instantaneous
evaluation at the probe velocity provably escapes: the compensation
clamp makes all derivatives exactly zero at cruise velocity, so the
entire amplification once disappeared from coverage (measured: uncoupled
violation persisted at 2.5× the accel limit). Worst-case coverage is
also not over-conservative here — the transited range genuinely includes
the low end during every accel/decel phase.

For the acceleration constraint the worst-case treatment is *rigorous*,
not heuristic: the demand-chain coefficients are linear in the law
curvature h = f″, so evaluating the quadratic slack inequality at both
sign extremes ±hmax covers every interior value exactly (any interior h
is a convex combination of the extremes and cannot exceed them in
magnitude). The cubic jerk term q·a³ is worst-cased as an additive
reserve on the constant side — sound by the triangle inequality.

### The acceleration constraint stays analytically solvable

With velocity-dependent coefficients frozen as scalars at each
evaluation point, the physical acceleration is *quadratic in the control
variable a*:

```
a_phys(a) = (h·T²)·a² + (T + 2h·T·κv² + 3g·κv)·a + (κv² + h·κ²v⁴ + g·jounce·v³)
```

— a quadratic slack inequality `|A2·a² + B·a + C| ≤ budget` whose
solution is an exact interval (or union) computed in closed form
(`quadraticSlackInterval`). The linear PA case is the degenerate
A2 = 0 instance and reproduces the original algebra bit-exactly. The
algebra is verified against brute-force numerical demand evaluation for
both shear-thinning (n < 1) and super-linear (n > 1) regimes.

### Power-law specifics

`f(v) = K·(A·v)ⁿ` for v > 0 (one-sided: zero offset for non-positive
flow, matching the application), clamped to ±maxCompensation.

**Low-end regularization.** For n < 1 the raw derivative f′ ∝ vⁿ⁻¹
diverges as v → 0 — and for n < 2 the curvature f″ ∝ vⁿ⁻² diverges for
any super-linear index too. Every real fluid is linear at low enough
shear (finite zero-shear viscosity — the power law is an idealization of
the shear-dominated regime only), so the law applies a linear low-end
continuation below `regularizationVelocity` (default 1 mm/s filament):
`f(v) = f(vReg)·v/vReg` — the secant through the origin, continuous in f
with the correct boundary condition f(0) = 0. Planning with the raw
divergent law is impossible in principle — unbounded gain is
unconstrainable by definition.

**Application-model boundary.** The application-side compensation
(`AnalyticalPowerLawPressureAdvance`, `ExtrusionPressureModels`) applies
the *raw* power law — including closed-form integrated offsets — without
the low-end continuation. The planner law is therefore a physically
motivated regularized model of what is applied, not a literal copy. The
residual mismatch is confined to filament velocities below ≈0.25·vReg
(where the raw gain exceeds the frozen secant gain); there, jerk-limited
profiles have small acceleration by construction — under constant-jerk
ramp-up v ∝ t² and a ∝ t, so the amplification product f′·a ∝ t²ⁿ⁻¹
stays bounded even in the raw model — and the smoothing kernel further
attenuates the spike. Certify with the certifier if your operating point
dwells in that region.

### Cross-WLF specifics

The Cross-WLF pressure-flow relation has no closed-form inversion (the
flow integral of the viscosity-shear coupling is implicit), so the law
is a `SplineFeedforwardLaw` fitted to the exact numerical inversion:
`f(v) = (βV_m/A_f)·P_LUT(A·v, T_melt)`, sampled on the LUT flow knots
plus interval midpoints. The spline reproduces the interpolant with
machine-precision interior fidelity and exact analytic derivatives —
strictly better than differentiating the bilinear runtime LUT, whose
derivatives are piecewise constant.

**Clamp truncation.** The application's offset is exactly constant beyond
the compensation clamp. Fitting the spline through the flat clamped
knots rings at the knee — a phantom curvature the true law does not
have, which the quadratic demand term h·a² amplifies into spurious
constraint masking or tightening (measured: phantom h ≈ −0.09 at the
first clamped knot dominating the demand at −184 of a 90 mm/s² budget).
`buildFeedforwardLaw` truncates the grid at the exact clamp-entry
velocity instead; the spline interpolates only the smooth unclamped
response and the law's constant extrapolation beyond the last knot
reproduces the clamp exactly.

**LUT provisioning.** The dispatcher's `setPressureAdvanceConfig` is the
single funnel: the translator lazily builds the {Q,T}→P table from the
configured rheology (`cross_wlf_tau_star`, `cross_wlf_flow_index`,
`cross_wlf_c1`, `cross_wlf_c2`, `cross_wlf_ref_temp`,
`cross_wlf_zero_shear_viscosity`, `nozzle_diameter`) when the caller
supplied none — flow axis 0.5–60 mm³/s geometric (beyond any realistic
hotend; out-of-range lookups clamp consistently in both application and
law), temperature axis 170–260 °C in 10 K steps. Both the application
side and the planner-side law then share the one instance. A prebuilt
table installed on the config takes precedence.

## Certification example

```cpp
#include <tether/motion_planner/PhysicalDemandCertifier.hpp>

auto plan = builder.build(segments, feedRate);
auto cert = MotionPlanner::certifyPhysicalDemand(plan, limits);

for (std::size_t i = 0; i < Dim; ++i) {
    const auto& r = cert.axes[i];
    if (r.coupling != 0.0) {
        std::printf("axis %zu: physical v %.1f (%.0f%% of limit), "
                    "a %.1f (%.0f%% of limit)\n",
                    i, r.peakPhysicalVelocity, 100 * r.velocityUtilization,
                    r.peakPhysicalAcceleration,
                    100 * r.accelerationUtilization);
    }
}
if (!cert.allWithinLimits) {
    // The physical motion violates a configured axis limit despite the
    // planner's conservative treatment — indicates unsound reserves or
    // a misconfigured coupling.
}
```

The certifier reproduces the other-axes gate, uses the profile's exact
instantaneous `v/a/j` outputs for velocity and acceleration demand, and
estimates physical jerk via finite-difference snap (approximate —
informational only).

## Configuration reference

### Runtime (Klipper-compatible)

| Key / command | Effect |
|---------------|--------|
| `[extruder] pressure_advance` | linear PA coefficient [s] |
| `[extruder] smooth_time` | smoothing window [s] (default 0.040) |
| `SET_PRESSURE_ADVANCE ADVANCE=<v> [SMOOTH_TIME=<v>]` | runtime adjustment |
| `pressure_advance_model` | `linear` / `power_law` / `cross_wlf` |

Upstream quirks reproduced for compatibility:

- `SMOOTH_TIME = 0` disables PA entirely in the host trapq path (the
  zero-width smoothing window bypasses the PA calculation upstream);
  the translator/analytical path instead treats it as "no smoothing".
- PA applies only to extruding moves with X/Y motion; retractions are
  never pressure-advanced.

### Planner coupling (C++ API)

| `AxisLimits` member | Effect |
|---------------------|--------|
| `velocityFeedforward[i]` | coupling coefficient `c` [s] per axis |
| `feedforwardRequiresOtherAxes[i]` | gate coupling on other-axis motion |
| `maxVelocity/maxAcceleration/maxJerk[i]` | interpreted as *physical* hardware limits when coupling is active |

## Klipper wire-protocol integration

When `TETHER_ENABLE_PRESSURE_ADVANCE` is compiled in and linear PA is
active (`pressure_advance > 0`), `KlippyInstance` wires the dispatcher
for coupled planning:

1. **Real extruder axis limits.** `max_extrude_only_velocity` becomes the
   E-axis velocity limit and `max_extrude_only_accel` (parsed like
   upstream) the E-axis acceleration limit — instead of the Cartesian
   copies all axes otherwise receive. Unlike upstream Klipper, which
   applies these only to extrusion-only moves and leaves printing moves
   entirely unconstrained on the extruder axis, Tether treats them as
   genuine hardware limits on every move, because that is what the
   stepper physically experiences. As a side effect this closes the
   upstream gap where retraction speed was effectively unconstrained in
   the dispatcher pipeline.
2. **Coupling coefficients.** `velocityFeedforward[3] = pressure_advance`
   with the other-axes gate set. This sync is centralized in
   `MotionDispatcher::setPressureAdvanceConfig`, so it applies equally at
   construction and to runtime `SET_PRESSURE_ADVANCE` / `M900` updates —
   coefficient re-tuning takes effect on the next move, and disabling PA
   (or zeroing the coefficient) clears the coupling again.
3. **Profiler switch.** The dispatcher normally uses the SCurve profiler
   for step-generation latency; SCurve enforces only path-level
   constraints and would silently ignore both the coupling and the
   per-axis extruder limits. While PA coupling is active the profiler
   switches to the coupling-aware Pareto analytical planner — limit
   correctness takes precedence — and reverts to the caller-configured
   profiler when PA disengages. Per-move planning cost is
   sub-millisecond for typical print moves (the large numbers quoted in
   project notes are whole-file offline batch figures). The active
   profiler and limits are inspectable at runtime through the
   dispatcher's `activeProfilerType()` / `activeLimits()` accessors.

Scope of the klipper-layer wiring: the dispatcher pipeline is fixed at
four axes (X, Y, Z, E), so the wiring targets axis index 3 with the
configured extruder's PA coefficient. The planner *core* is
dimension-generic — arbitrary axis counts, multiple coupled extruders,
auxiliary A/B/C-style axes — and that generality is exercised in the
regression tests (including a Dim=5 two-extruder instantiation). In
upstream-style multi-extruder setups only one extruder is active on a
toolhead at a time; runtime switching of the coupling coefficient with
the active tool is not currently plumbed through the dispatcher.

## Limitations

- The coupling is implemented in the Pareto analytical planner. The
  SCurve profiler enforces only path-level constraints — per-axis
  limits, coupled or not, do not apply there. Outside the klipper
  wiring described above (which switches profilers automatically when
  PA is configured), users of `MotionPlanBuilder` must select
  `ProfilerType::ParetoTimeEnergy` themselves for coupling to take
  effect; configuring coefficients with another profiler is silently
  inert.
- Non-linear PA models couple through their exact law objects — see
  "Non-linear compensation laws" above. The power-law planner law is
  low-end-regularized while the application applies the raw power law;
  the bounded residual mismatch at very low flow is documented there.
- The planner constrains the *unsmoothed* law. The application applies
  the triangular/box smoothing kernel on top, and smoothing with a
  positive kernel never increases peak magnitudes (the smoothed
  derivatives are averages of the raw ones), so this direction is
  conservative — at the price of some print time.
- The exactness of the coupled velocity/accel treatment is bounded by
  the scalar-bound architecture: pieces are planned as single
  accel/decel pulses with piece-wise constant (V, A, J) bounds, so
  within-piece variation of the coupling terms is covered by worst-case
  reserves rather than exact per-instant algebra. The certifier closes
  the loop with exact measurement.
- `maxCompensation` clamping in the application layer can introduce
  derivative discontinuities at clamp entry/exit; prefer planner-side
  coupling over clamp reliance.

## See also

- [NonNewtonianPressureAdvance.md](NonNewtonianPressureAdvance.md) —
  power-law and Cross-WLF compensation models
- [AnalyticalExtrusionCompensation.md](AnalyticalExtrusionCompensation.md) —
  analytical pipeline and WSS evaluation
- [RheologyModels.md](RheologyModels.md) — melt rheology background
