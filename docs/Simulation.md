# Simulation Engine (`tether/simulation`)

`include/tether/simulation/` (namespace `Simulation`) is Tether's
general-purpose dynamical-systems simulator: continuous-time ODE
plants, six integrators, sensor/actuator non-idealities, optional
feedback controllers, and time-series recording — used for control
development, system identification and hardware-free motion testing.

This page documents the mathematics. For the per-domain plant catalog
see `docs/simulation/`; `AllSystems.hpp` is the master include.

## Mathematical formulation

Every plant is a continuous-time state-space system

$$\dot{x} = f(t, x, u), \qquad y = g(t, x, u)$$

with $x \in \mathbb{R}^{n}$ (`stateDim()`), $u \in \mathbb{R}^{m}$
(`inputDim()`), $y \in \mathbb{R}^{p}$ (`outputDim()`), implemented by
`DynamicalSystem::dynamics()` / `output()`
(`include/tether/simulation/DynamicalSystem.hpp`). Quantities are SI
unless the plant documents otherwise; `stateNames()` /
`inputNames()` / `outputNames()` give the symbol for each channel.

Closed-loop operation wraps the plant in a sampled-data feedback
interconnection. Each `SimulationEngine::step()` executes, in order:

$$
y_{\text{true}} = g(t, x, u_{\text{open}})$$
$$\hat{y}_i = \mathcal{S}_i\big(y_{\text{true},i}, t\big) \quad
  \text{(sensor chain, one } \mathcal{S}_i \text{ per output)}$$
$$u_c = \mathcal{C}\big(t, \hat{y}, r, h\big) \quad
  \text{(controller, or open-loop } u_{\text{open}} \text{ if none)}$$
$$u_i = \mathcal{A}_i(u_{c,i}, h) \quad
  \text{(actuator chain, one } \mathcal{A}_i \text{ per input)}$$
$$u = u_{\mathcal{A}} + d(t, x) \quad
  \text{(external force, component-wise)}$$
$$x_{n+1} = \Phi_h\big(f(\cdot, \cdot, u),\, t,\, x_n\big)$$

where $\mathcal{S}_i$ is the `SensorModel` chain (noise →
quantization → saturation → sample-hold → delay), $\mathcal{C}$ is the
user's `SimController`, $\mathcal{A}_i$ is the `ActuatorModel` chain
(dead zone → backlash → rate limit → gain taper → clamp → hysteresis →
stiction), $d$ is `setExternalForce`, $h$ is the step actually taken,
and $\Phi_h$ is the chosen integrator. The recorded `SimStepResult`
carries `(t, x, y_true, u_0, \lVert r - \hat{y}\rVert_2)`.

### Reading the pipeline correctly

- **The plant output is evaluated before the controller runs.**
  `y_true = g(t, x, u_open)` uses the *open-loop* input, so when a
  `SimController` is set the recorded output reflects the previous
  effective input — there is an implicit one-step delay between the
  applied control and the sampled output.
- **`d(t, x)` adds to the actuator outputs, not to a force channel.**
  The external-force vector is summed component-wise into `u` (truncated
  to `min(u.size(), f.size())`). For a force-driven plant whose input
  *is* force this is what you want; for plants whose inputs are e.g.
  duty cycles, inject the disturbance through your controller or a
  wrapper plant instead.
- **`error` is open-loop tracking error** $\lVert r - \hat{y}\rVert_2$
  over `min(measured, reference)` channels — it is *not* the closed-loop
  error unless your controller is doing the tracking.

## Integrators (`Integrators.hpp`)

All integrators implement
`step(f, t, y, dt) → IntegratorStep{state, dt_used, error_estimate, accepted}`
where `f` is the `OdeFunction` $t,y \mapsto \dot y$ built by the engine.
`createIntegrator(method, atol, rtol)` is the factory; `SimConfig::method`
selects it.

| `IntegrationMethod` | Class | Order | Type | Notes |
|---|---|---|---|---|
| `EulerForward` | `EulerForwardIntegrator` | 1 | explicit | $y_{n+1} = y_n + h f_n$ |
| `RungeKutta4` (default) | `RungeKutta4Integrator` | 4 | explicit | Classical RK4 |
| `DormandPrinceRK45` | `DormandPrinceRK45Integrator` | 5(4) | explicit adaptive | Embedded error pair |
| `BogackiShampineRK23` | `BogackiShampineRK23Integrator` | 3(2) | explicit adaptive | Embedded error pair |
| `ImplicitTrapezoidal` | `ImplicitTrapezoidalIntegrator` | 2 | implicit | Fixed-point iteration |
| `BDF2` | `BDF2Integrator` | 2 | implicit | Fixed-point; first step falls back to trapezoidal |
| `EulerBackward`, `SDIRK4` | — | — | — | **Not implemented** — `createIntegrator` falls through to RK4 |

### Explicit schemes

**Forward Euler** — $y_{n+1} = y_n + h f(t_n, y_n)$. Conditionally
stable: for $\dot y = \lambda y$ it requires $|1 + h\lambda| \le 1$,
i.e. $h\lambda \in [-2, 0]$ for real negative $\lambda$. Cheap but
first-order; fine for non-stiff plants at small $h$.

**Classical RK4** — with $k_1 = f(t_n, y_n)$,
$k_2 = f(t_n + \tfrac h2, y_n + \tfrac h2 k_1)$,
$k_3 = f(t_n + \tfrac h2, y_n + \tfrac h2 k_2)$,
$k_4 = f(t_n + h, y_n + h k_3)$:

$$y_{n+1} = y_n + \frac{h}{6}\left(k_1 + 2k_2 + 2k_3 + k_4\right)$$

Fourth-order accurate, stability interval $h\lambda \in [-2.78, 0]$
on the negative real axis. The default method — four `f` evaluations
per step.

**Dormand–Prince RK45** — the 7-stage Dormand–Prince pair. The
5th-order solution uses weights
$(c_1, c_3, c_4, c_5, c_6) = (\tfrac{35}{384}, \tfrac{500}{1113},
\tfrac{125}{192}, -\tfrac{2187}{6784}, \tfrac{11}{84})$ on stages
$k_1, k_3, k_4, k_5, k_6$; a 7th evaluation $k_7 = f(t+h, y_{n+1})$
feeds the embedded 4th-order error estimate with coefficients
$e = (\tfrac{71}{57600}, -\tfrac{71}{16695}, \tfrac{71}{1920},
-\tfrac{17253}{339200}, \tfrac{22}{525}, -\tfrac{1}{40})$ on
$(k_1, k_3, k_4, k_5, k_6, k_7)$:

$$y_{n+1} = y_n + h\sum_i c_i k_i, \qquad
\mathrm{err}_i = h\sum_j e_j k_{j,i}$$

Each component is normalized by the mixed error weight
$\mathrm{sc}_i = \mathrm{atol} + \mathrm{rtol}\cdot\max(|y_i|, |y_{n+1,i}|)$
and the step is accepted iff $\max_i |\mathrm{err}_i| / \mathrm{sc}_i
\le 1$ (`atol`/`rtol` from `SimConfig::absTolerance` /
`relTolerance`, defaults $10^{-6}$). FSAL is *not* exploited — $k_7$
is discarded and the next step recomputes $k_1$.

**Bogacki–Shampine RK23** — the 4-stage pair: 3rd-order solution
$y_{n+1} = y_n + h(\tfrac{2}{9}k_1 + \tfrac{1}{3}k_2 + \tfrac{4}{9}k_3)$
against the embedded 2nd-order solution
$y^{(2)} = y_n + h(\tfrac{7}{24}k_1 + \tfrac{1}{4}k_2 +
\tfrac{1}{3}k_3 + \tfrac{1}{8}k_4)$, same normalized-error acceptance
test. Cheaper per step than RK45, lower order — useful for
non-stiff plants where RK4 is overkill but Euler is too crude.

### Implicit schemes (stiff systems)

**Implicit trapezoidal** — the A-stable second-order rule

$$y_{n+1} = y_n + \frac{h}{2}\big(f(t_n, y_n) + f(t_{n+1}, y_{n+1})\big)$$

solved by fixed-point iteration: seed $y^{(0)} = y_n + h f_n$ (one
Euler step), then iterate $y^{(k+1)} = y_n + \tfrac h2(f_n +
f(t_{n+1}, y^{(k)}))$ until $\max_i |y^{(k+1)}_i - y^{(k)}_i| <
\mathrm{tol}$ ($10^{-10}$) or `maxIter` (20) is hit. A-stable but not
L-stable — stiff decay modes produce slowly-decaying numerical
oscillation rather than being annihilated.

**BDF2** — backward differentiation formula of order 2:

$$\tfrac{3}{2}y_{n+1} - 2y_n + \tfrac{1}{2}y_{n-1} = h\, f(t_{n+1}, y_{n+1})$$

rearranged to the implemented fixed-point form
$y_{n+1} = \tfrac{4}{3}y_n - \tfrac{1}{3}y_{n-1} + \tfrac{2}{3}h
f(t_{n+1}, y_{n+1})$, seeded with the extrapolated guess
$\tfrac{4}{3}y_n - \tfrac{1}{3}y_{n-1}$. The first step has no
$y_{n-1}$, so the integrator transparently falls back to implicit
trapezoidal and primes `yPrev_`. Stiffly stable (A($\alpha$)-stable),
the usual choice for stiff decay.

### How the engine steps (`SimulationEngine::step`)

With `config_.adaptiveStep == false` (default): a single
`integrator_->step` of size `dt = config_.dt`, **unless**
`maxStepSize > 0 && maxStepSize < dt`, in which case the interval is
sub-cycled in `min(maxStepSize, remaining)` chunks — fixed-step
subcycling, *not* error control.

With `adaptiveStep == true` **and** an adaptive integrator (RK45/RK23):
up to 20 attempts, halving `dtTry` on each rejection; on acceptance the
step is taken at `dtTry` and `time_` advances by `dtTry` (so a rejected
step genuinely shortens the simulated interval). If every attempt fails
below `minStepSize`, one forced step at `minStepSize` is taken anyway.

> **Caveat — adaptiveStep is retry-only, not step-size control.**
> Each `step()` starts again at `config_.dt`; the error-based growth
> factor is computed but never applied (the assignment is commented out
> in `SimulationEngine.cpp`). Net effect: stiff transients get *smaller*
> steps where the error test fails, but the nominal step never grows
> back automatically — you still pay `config_.dt` resolution
> everywhere else. For genuine adaptive stepping drive `step()`
> manually and feed `dt` yourself.

## Sensor models (`SensorActuatorModels.hpp`)

`SensorModel::measure(v, t)` applies, **in this order**:

1. **Noise** — `v + \mathcal{N}(v, t)$` from `NoiseGenerator`.
2. **Quantization** — $v_q = Q\cdot\mathrm{round}(v/Q)$ when
   `quantization = Q > 0` (ADC resolution).
3. **Saturation** — clamp to `[saturationMin, saturationMax]`.
4. **Sample-and-hold** — when `sampleRate = f_s > 0`, the output holds
   the last value computed at least $1/f_s$ ago (zero-order hold).
5. **Delay** — look up the newest buffered sample with timestamp
   $\le t - \tau$, where $\tau = \texttt{delay} +
   |\mathcal{N}(0, \texttt{delayVariance})|$ (re-drawn each call);
   buffer capped at 1000 entries, oldest dropped.

`NoiseGenerator` is seeded `std::mt19937_64` (`NoiseParams::seed`,
default 42). Per `NoiseType`, with $w \sim \mathcal N(0,1)$ and
amplitude $a$:

| Type | Equation |
|---|---|
| `White` | $a\,w$ |
| `Brown` | $b_n = 0.999\,(b_{n-1} + 0.01\,a\,w_n)$ — leaky random walk |
| `Purple` | $a\,(w_n - w_{n-1})$ — differenced white noise (high-pass) |
| `Grey` | $0.7\,a\,w_n + 0.3\,a\,w_{n-1}$ — one-pole smoothed |
| `PeriodicGSM` | $a\,p(t)\,(0.5 + 0.5w)$, $p = \mathbb 1[\mathrm{frac}(ft) < 0.125]$ — 12.5 %-duty pulse train at $f$ (default 217 Hz) |
| `ActuatorDependent` | $a\,|u|\,g\,w$ — *see caveat* |
| `None` | $0$ |

> **Caveat:** the engine calls `measure(y, t)` without the
> `actuatorOutput` argument, so `ActuatorDependent` noise always sees
> $u = 0$ and produces exactly zero through `SimulationEngine`. Use it
> only when driving `SensorModel` directly.

## Actuator models

`ActuatorModel::apply(u_c, h)` applies, **in this order**:

1. **Dead zone** — $|u| < z \Rightarrow 0$, else $u - \mathrm{sgn}(u)z$.
2. **Backlash** — direction-reversal dead band of width $2b$ on a
   held state $s$: if $|u - s| > b$ then $s \leftarrow u -
   \mathrm{sgn}(u-s)\,b$; output $= s$.
3. **Rate limit** — only when `maxRate < 1e5`: clamp
   $|u - u_{\text{prev}}|/h \le \dot u_{\max}$.
4. **Reduced performance near limits** — when enabled, output is
   scaled by $\min(1, \rho/z, (1-\rho)/z)$ where $\rho$ is the
   normalized position in `[minOutput, maxOutput]` and $z$ is
   `perfReductionZone` — a smooth gain taper in the edge bands.
5. **Saturation** — clamp to `[minOutput, maxOutput]`.
6. **Fail-on-limit** — if enabled and the clamp engaged, `failed_` is
   set and all subsequent `apply()` return 0.
7. **Hysteresis** — same dead-band state pattern as backlash, width
   `hysteresis`.
8. **Stiction** — adds
   $F_{\text{stiction}}(\Delta u_{\text{out}}, 1, h)\cdot h$ where $F$
   is `FrictionParams::compute` (below); effectively a velocity-dependent
   disturbance force.

`hasFailed()` reports the fail-on-limit state; `reset()` clears all
internal states.

## Friction models (`FrictionParams::compute`)

Signature: `compute(velocity, normalForce, dt) → friction force`.
$\mu_s, \mu_k$ = static/kinetic coefficients, $N$ = normal force,
$v_s$ = `stribeckVelocity`, $p$ = `stribeckExponent`.

| Model | Force law |
|---|---|
| `None` | $0$ |
| `Coulomb` | $-\mathrm{sgn}(v)\,\mu_k N$ |
| `Viscous` | $-c\,v$ |
| `CoulombViscous` | $-\mathrm{sgn}(v)\,\mu_k N - c\,v$ |
| `Stribeck` | $-\mathrm{sgn}(v)\big[\mu_k + (\mu_s-\mu_k)e^{-(|v|/v_s)^p}\big]N - c\,v$ |
| `LuGre` | $\dot z = v - \dfrac{\sigma_0 |v|}{g(v)} z$, \; $F = -(\sigma_0 z + \sigma_1 \dot z + \sigma_2 v)$, \; $g(v) = \big[\mu_k + (\mu_s-\mu_k)e^{-(|v|/v_s)^p}\big]N$ |
| `Dahl` | $\dot z = v\big(1 - \sigma_0 z\,\mathrm{sgn}(v)/(\mu_k N)\big)$, \; $F = -\sigma_0 z$ |

`lugreState` is internal state mutated by `compute` — it persists
across calls, which is what makes LuGre/Dahl stateful (brisk friction
at reversals).

## Geometry helpers (`GeometryDesc`)

`geometries()` returns display/inertia descriptors per component —
used by the SysID benchmark tooling, not by the integrator. For
`GeometryShape` $S$ with mass $m$, radius $r$, length $l$, width $w$,
height $h$, inner radius $r_i$:

| Shape | `computeInertia()` | `computeArea()` |
|---|---|---|
| `PointMass` | $0$ | $0$ |
| `Sphere` | $\tfrac25 m r^2$ | $\pi r^2$ |
| `SolidCylinder` | $\tfrac12 m r^2$ | $2 r l$ |
| `HollowCylinder` | $\tfrac12 m (r^2 + r_i^2)$ | $2 r l$ |
| `SolidCuboid` | $m(w^2 + h^2)/12$ | $w h$ |
| `ThinRod` | $m l^2/12$ | $w l$ |
| `ThinDisk` | $\tfrac12 m r^2$ | $\pi r^2$ |
| `Cone` | $\tfrac{3}{10} m r^2$ | $\pi r^2$ |
| `Custom` | $m r^2$ ($r$ = gyration radius) | $w h$ |

(The cuboid "inertia" is a scalar lumped approximation — it is *not*
the proper inertia tensor; do not feed it into Lagrangian models.)

## Linearization (`DynamicalSystem::linearize`)

Computes the continuous-time Jacobians at an operating point
$(x_0, u_0)$ by central differences with $\varepsilon = 10^{-6}$:

$$A_{ij} = \frac{\partial f_i}{\partial x_j} =
  \frac{f_i(x_0 + \varepsilon e_j, u_0) - f_i(x_0 - \varepsilon e_j, u_0)}{2\varepsilon},
\quad B, C, D \text{ likewise}$$

Outputs are resized row-major: $A$ is $n \times n$, $B$ is $n \times m$,
$C$ is $p \times n$, $D$ is $p \times m$. This is the bridge to
`ModelIdentification` and classical loop shaping.

## Metrics (`computeMetrics` / `computeBodePlot`)

`computeMetrics(record, reference, outputIndex)` produces
`PerformanceMetrics` over the recorded *true* outputs:

- $\mathrm{iae} = \int |e|\,dt$, $\mathrm{ise} = \int e^2\,dt$,
  $\mathrm{itae} = \int t\,|e|\,dt$, with $e = r - y$
- `riseTime` — first sample time with $y \ge 0.9\,r$ (note: this is
  time-to-90%, not the classical 10–90% rise time)
- `overshoot`/`undershoot` — $(\max y - r)/r \cdot 100\%$ /
  $(r - \min y)/r \cdot 100\%$ (signed conventions; `max(0,·)`)
- `steadyStateError` — mean $|e|$ over the last 10 % of samples
- `settlingTime` — first time after which $|e|$ stays within 2 % of $r$
- `maxControl`, `controlEnergy = \int u_0^2 dt` — first control channel
- `phaseMargin`/`gainMargin` — fields exist but are **not computed**
  by `computeMetrics` (use `computeBodePlot` for frequency-domain data)

`computeBodePlot(record, ...)` extracts magnitude/phase vs. frequency
from a recorded run for loop analysis.

## `SimConfig` reference

| Field | Default | Meaning |
|---|---|---|
| `dt` | 0.001 s | Nominal step $h$ |
| `totalTime` | 10 s | Run duration |
| `method` | `RungeKutta4` | `IntegrationMethod` |
| `absTolerance`, `relTolerance` | 1e-6 | Mixed error weights for adaptive pairs |
| `maxStepSize` | 5e-5 | Sub-cycle chunk when $< dt$ (fixed stepping) |
| `minStepSize` | 1e-8 | Floor for adaptive retry halving |
| `adaptiveStep` | false | Enable reject-and-halve retry |
| `airResistance` | disabled | $F_d = \tfrac12 \rho C_d A v^2$ drag helper for mechanical plants |

## Caveats

- **Stiff plants need implicit methods.** Explicit RK4 on a stiff
  plant (small electrical time constants, tight servo loops) will
  either need tiny `dt` or produce instability; use
  `ImplicitTrapezoidal`/`BDF2` and watch fixed-point convergence
  (`maxIter`/`tol` are constructor args the factory does not expose —
  construct the integrator yourself if you need to tune them).
- **`EulerBackward`/`SDIRK4` silently become RK4.** The enum advertises
  them but `createIntegrator` has no case — you get classical RK4 with
  no warning.
- **Adaptive stepping never grows $h$.** See the pipeline note above.
- **Sensors see no actuator signal.** `ActuatorDependent` noise is
  inert through the engine.
- **Output lags control by one step** in closed loop.
- **Noise is seeded but platform-dependent** — `std::normal_distribution`
  is not guaranteed bit-identical across STL implementations; set
  `NoiseParams::seed` for reproducibility *within* a build.
- **`FrictionParams` is stateful** — reuse of one `FrictionParams`
  across `ActuatorModel`s carries `lugreState` between them.

## The plants

85 system headers under `systems/<domain>/` (umbrella headers per
domain, master include `AllSystems.hpp`). Each implements the
`DynamicalSystem` contract above; `ParametricSystem` adds the named
`ParamMap` storage most plants use. Per-domain catalogs with the
governing equations:

- [Mechanical systems](simulation/mechanical_systems.md)
- [Rotational systems](simulation/rotational_systems.md)
- [Aerospace systems](simulation/aerospace_systems.md)
- [Thermal systems](simulation/thermal_systems.md)
- [Fluid systems](simulation/fluid_systems.md)
- [Electrical systems](simulation/electrical_systems.md)
- [Optical systems](simulation/optical_systems.md) *(new)*
- [Chemical systems](simulation/chemical_systems.md)
- [Biological systems](simulation/biological_systems.md)
- [Chaotic systems](simulation/chaotic_systems.md)
- [Delay-dominated systems](simulation/delay_systems.md)

Header-only helpers that are *not* `DynamicalSystem`s:
`systems/mechanical/HomingAxisSimulator.hpp` (homing state machine:
seek → bounce → re-approach → settle) and
`LinearMoveSimulator.hpp` (trapezoidal/jerk-limited point-to-point
move generator); `SerialChainRigidBodyPlant.hpp` *is* a plant but
integrates `tether::kinematics::SerialChain` via recursive
Newton–Euler (RNEA) with semi-implicit Euler at a configurable
physics rate rather than the `SimulationEngine` integrators.

`drives/CascadedServoDriveEmulator.hpp` is a separate axis: a
drive-side servo model (P-PI / PI-P cascade, deadbeat torque loop,
16 kHz pipeline delay, encoder quantization) for drive-in-the-loop
testing — see `ServoDriveOperationMode`, `ServoDriveCommand`,
`ServoDriveFeedback`. `networks/CyclicFrameLink.hpp` models cyclic
frame transport timing.

## See also

- `docs/simulation/` — per-domain plant catalogs with equations
- [Model Identification](ModelIdentification.md) — `tether::identification`, the main consumer
- [Control](control/ControllerGuide.md) — controllers for `SimController`
- [DevTools](DevTools.md) — destabilizer adversarial search over these plants
- `examples/` — simulation-backed examples
