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
y_{\text{true}} = g(t, x, u_{\text{held}})$$
$$\hat{y}_i = \mathcal{S}_i\big(y_{\text{true},i}, t,\, u_{\text{held},i}\big)
  \quad \text{(sensor chain, one } \mathcal{S}_i \text{ per output)}$$
$$u_c = \mathcal{C}\big(t, \hat{y}, r, h_{\text{plan}}\big) \quad
  \text{(controller, or open-loop } u_{\text{open}} \text{ if none)}$$
$$u_i = \mathcal{A}_i(u_{c,i}, h_{\text{plan}}) \quad
  \text{(actuator chain, one } \mathcal{A}_i \text{ per input)}$$
$$u = u_{\mathcal{A}} + d(t, x) \quad
  \text{(external force, component-wise)}$$
$$x_{n+1} = \Phi_h\big(f(\cdot, \cdot, u),\, t,\, x_n\big)$$
$$y_{\text{rec}} = g(t + h,\, x_{n+1},\, u)$$

where $\mathcal{S}_i$ is the `SensorModel` chain (noise →
quantization → saturation → sample-hold → delay), $\mathcal{C}$ is the
user's `SimController`, $\mathcal{A}_i$ is the `ActuatorModel` chain
(dead zone → backlash → rate limit → gain taper → clamp → hysteresis →
stiction), $d$ is `setExternalForce`, $h$ is the step actually taken,
$u_{\text{held}}$ is the input applied during the *previous* interval
(sampled-data semantics — see below), $h_{\text{plan}}$ is the planned
step size passed to controller/actuators, and $\Phi_h$ is the chosen
integrator. The recorded `SimStepResult` carries
`(t, x, y_{\text{rec}}, u_0, \lVert r - \hat{y}\rVert_2, h_{\text{used}},
\hat{y}, u)` — see `dtUsed`, `measuredOutput`, `appliedInput`.

### Reading the pipeline correctly

- **Sampled-data semantics.** The measurement at step $k$ is
  $y_k = g(t_k, x_k, u_{k-1})$ — evaluated with the input held during the
  previous interval, exactly as a real sensor would see it. The
  controller output $u_k$ applies to the *next* interval. There is an
  implicit one-step delay between applied control and sampled output;
  this is intentional and matches digital control.
- **Recorded output is end-of-step.** `SimStepResult::output` (and
  `SimulationRecord::outputs`) is $g(t_{k+1}, x_{k+1}, u_k)$ — it pairs
  causally with `appliedInput`/`appliedInputs` at the same index, which
  is the correct $(u, y)$ pairing for `tether::identification`.
  `measuredOutput`/`measuredOutputs` instead holds $\hat{y}_k$, the
  post-sensor value the controller actually saw at step start.
- **`d(t, x)` adds to the actuator outputs, not to a force channel.**
  The external-force vector is summed component-wise into $u$ (truncated
  to `min(u.size(), f.size())`). For a force-driven plant whose input
  *is* force this is what you want; for plants whose inputs are e.g.
  duty cycles, inject the disturbance through your controller or a
  wrapper plant instead.
- **Actuator-dependent noise works through the engine.** The third
  argument of `SensorModel::measure` receives the held plant input on
  the matching channel, so `NoiseType::ActuatorDependent` produces
  $a\,|u|\,g\,w$ as documented.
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
| `EulerBackward` | `EulerBackwardIntegrator` | 1 | implicit | Fixed-point; L-stable, positive for decay modes |
| `SDIRK4` | `SDIRK4Integrator` | 4 | implicit | 5-stage SDIRK, stiffly accurate, L-stable; fixed-point stage solves |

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

**Backward Euler** — the first-order implicit rule
$y_{n+1} = y_n + h f(t_{n+1}, y_{n+1})$ by fixed-point iteration, seeded
with one forward-Euler step. L-stable: for $y' = \lambda y$ the stability
function is $1/(1 - h\lambda)$, so decay modes are annihilated rather
than oscillated (unlike trapezoidal).

**SDIRK4** — a 5-stage, fourth-order, stiffly accurate, L-stable
singly-diagonally-implicit RK method ($\gamma = 1/4$ on every diagonal).
Each stage solves
$Y_i = y_n + h\sum_{j<i} a_{ij} F_j + h\gamma f(t + c_i h, Y_i)$
sequentially by fixed-point iteration; because $b$ equals the last row
of $A$, $y_{n+1} = Y_5$. Accuracy is genuine order 4 on smooth problems
(pinned by a convergence-order test); the fixed-point stage solves share
the same convergence limit as the other implicit integrators — see
Caveats.

### How the engine steps (`SimulationEngine::step`)

With `config_.adaptiveStep == false` (default): a single
`integrator_->step` of size `dt = config_.dt`, **unless**
`maxStepSize > 0 && maxStepSize < dt`, in which case the interval is
sub-cycled in `min(maxStepSize, remaining)` chunks — fixed-step
subcycling, *not* error control.

With `adaptiveStep == true` **and** an adaptive integrator (RK45/RK23):
genuine step-size control. A persistent trial step `adaptiveDt_`
(initialised to `config_.dt` on `initialize()`/`reset()`) drives each
`step()`; on rejection the trial is halved (down to `minStepSize`, below
which a forced minimum step is taken anyway), and on acceptance a
proportional-integral update grows or shrinks it for the *next* step:

$$h_{n+1} = h_n \cdot \operatorname{clamp}\!\big(0.9\,
\mathrm{err}^{-1/(p+1)},\; 0.2,\; 5.0\big),
\qquad h_{n+1} \in [\texttt{minStepSize},\; \texttt{dt}]$$

with $p$ the embedded pair's lower order (RK45 → $1/5$, RK23 → $1/3$).
The upper bound is `config_.dt`: the nominal step remains the sampling
interval for controller/sensors, and adaptivity recovers *toward* it
after stiff transients instead of staying pinned at the smallest
rejected size (the previous behavior). The trial step is additionally
clamped to the remaining `totalTime`, so adaptive runs never integrate
past the horizon. If 20 rejections occur without reaching
`minStepSize`, a forced minimum step is taken rather than silently
advancing time without integrating.

## Sensor models (`SensorActuatorModels.hpp`)

`SensorModel::measure(v, t, u_act)` applies, **in this order**:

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
| `ActuatorDependent` | $a\,|u_{\text{act}}|\,g\,w$ — $u_{\text{act}}$ is the `actuatorOutput` argument (the held plant input when driven by `SimulationEngine`) |
| `None` | $0$ |

> When driving `SensorModel` directly, pass the actuator output as the
> third `measure()` argument; through `SimulationEngine` it receives the
> held plant input automatically.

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
| `adaptiveStep` | false | Enable embedded-error step-size control (RK45/RK23), bounded by `dt` |
| `airResistance` | disabled | $F_d = \tfrac12 \rho C_d A v^2$ drag helper for mechanical plants |

## Caveats

- **Stiff plants need implicit methods — within the fixed-point limit.**
  All implicit integrators here (`ImplicitTrapezoidal`, `BDF2`,
  `EulerBackward`, `SDIRK4`) solve their stage equations by fixed-point
  iteration, which converges only while $h\gamma|\lambda_{\max}|$ is
  moderate (roughly $< 1$ for the diagonal coefficient $\gamma$). They
  are L-stable/A-stable in exact arithmetic but the *iteration* diverges
  on very stiff problems — reduce `dt` or `maxIter`/`tol` tuning via
  direct integrator construction (the factory does not expose them).
- **Adaptive stepping is bounded by `dt`.** `adaptiveDt_` lives in
  $[\texttt{minStepSize}, \texttt{dt}]$: it shrinks through stiff
  transients and recovers toward the nominal step, but never exceeds
  `config_.dt` — the nominal step is the controller/sensor sampling
  interval. For genuinely larger integration steps, raise `dt`.
- **Implicit stage solves may hit `maxIter`.** Fixed-point iteration
  exits silently at `maxIter_` without reporting non-convergence; check
  results on stiff problems.
- **Noise is seeded but platform-dependent** — `std::normal_distribution`
  is not guaranteed bit-identical across STL implementations; set
  `NoiseParams::seed` for reproducibility *within* a build.
- **`FrictionParams` is stateful** — reuse of one `FrictionParams`
  across `ActuatorModel`s carries `lugreState` between them.
- **Record conventions** — `outputs[k]` is the end-of-step plant output
  $g(t_{k+1}, x_{k+1}, u_k)$ pairing with `appliedInputs[k]`;
  `measuredOutputs[k]` is the post-sensor measurement $\hat y_k$ the
  controller saw (one step behind). `controlInputs` still carries only
  the first post-actuator command channel as a scalar — use
  `appliedInputs` for the full plant input vector.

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

### CyclicFrameLink impairment vs. EtherCAT/FSoE supervision

`tests/ethercat/test_cyclic_link_supervision.cpp` exercises the link's
seeded jitter/drop model against the real supervision stack:

- **Determinism**: same `seed` reproduces identical drop/jitter streams.
- **Telemetry contract**: fixed transport delay shifts phase but keeps
  the receiver update interval stationary (invisible to
  `receiverOutputTelemetry`); jitter makes the interval wander; loss
  grows `updateAgeSec`/`ageSec` and stalls/jumps the sequence number.
- **Supervisor**: sustained feedback starvation (mapped to the AL-status
  event the stack raises on WKC/sync loss) drives
  `SlaveSupervisor::handleStatusEvent` through suspend → recover →
  resume; a healthy link triggers nothing.
- **FSoE**: the master↔slave CRC chain is *lock-step bidirectional* —
  each direction's frame CRC inherits the other direction's last CRC0,
  so frame delivery must stay in exchange order. Timestamp jitter is
  harmless; master→slave frame loss diverges the slave RX chain
  permanently unless `FSoESlaveConfig::crcResyncEnabled` is set, in
  which case `resyncSolveSeed` recovers on the next frame (verified:
  3-frame burst → 80/80 accepted). Slave→master loss has no master-side
  resync — the connection fails safe by design.

## See also

- `docs/simulation/` — per-domain plant catalogs with equations
- [Model Identification](ModelIdentification.md) — `tether::identification`, the main consumer
- [Control](control/ControllerGuide.md) — controllers for `SimController`
- [DevTools](DevTools.md) — destabilizer adversarial search over these plants
- `examples/` — simulation-backed examples
