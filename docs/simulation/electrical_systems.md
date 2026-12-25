# Electrical Systems

Power-electronics and grid plants under
`include/tether/simulation/systems/electrical/`. See
[Simulation](../Simulation.md) for the engine math.

## DC-DC converters

All three are averaged (continuous) models with inductor current
$i_L$ and capacitor voltage $v_C$ states; input is duty cycle $d$
(clamped per converter), optionally a second input for variable input
voltage.

### BuckConverter — `BuckConverter.hpp`

$$L\dot\imath_L = dV_{in} - v_C - R_L i_L, \qquad
C\dot v_C = i_L - v_C/R$$

Step-down, $d \in [0,1]$.

### BoostConverter — `BoostConverter.hpp`

$$L\dot\imath_L = V_{in} - R_L i_L - (1-d)v_C, \qquad
C\dot v_C = (1-d)i_L - v_C/R$$

Step-up, $d \in [0, 0.99]$.

### BuckBoostConverter — `BuckBoostConverter.hpp`

$$L\dot\imath_L = dV_{in} - R_L i_L - (1-d)v_C, \qquad
C\dot v_C = (1-d)i_L - v_C/R$$

Inverting buck-boost, $d \in [0, 0.95]$; second input overrides
$V_{in}$ for variable-source studies.

These are the canonical **bilinear/polytopic** plants — the products
$d\cdot i_L$ and $d\cdot v_C$ make them the standard LPV benchmark.

## ActivePowerFilter — `ActivePowerFilter.hpp`

States `[i_f, v_{dc}]` — shunt active filter current and DC-link
voltage; input modulation index $d \in [-1,1]$:

$$L\dot\imath_f = \sqrt2 V_g - d\,v_{dc} - Ri_f, \qquad
C\dot v_{dc} = d\,i_f$$

The $d\cdot v_{dc}$ and $d\cdot i_f$ products are the same bilinear
structure as the converters.

## PhaseLockLoop — `PhaseLockLoop.hpp`

States `[phase_error, integrator, vco_phase]` — 2nd-order PLL loop;
input is the measured frequency $f_{in}$:

$$\text{PD: } pe = \sin(2\pi f_{in} t - \phi_{vco}), \quad
\dot{(\text{err})} = pe - \text{phase\_error}, \quad
\dot{\text{int}} = \text{phase\_error}$$
$$\dot\phi_{vco} = K_v(K_p\,\text{phase\_error} + K_i\,\text{integrator}) + 2\pi f_{ref}$$

PI loop filter + VCO — the standard synchronization benchmark;
cycle slips and pull-in range are the interesting phenomena.

## PowerGridFrequency — `PowerGridFrequency.hpp`

States `[Δf, P_m, P_{valve}]` — grid frequency deviation, turbine
mechanical power, governor valve; input load disturbance $\Delta P_L$:

$$2H\,\Delta\dot f = P_m - \Delta P_L - D\Delta f$$
$$T_t\dot P_m = P_{valve} - P_m, \qquad
T_g\dot P_{valve} = -\Delta f/R - P_{valve}$$

Swing equation + turbine/governor lags — the standard power-system
frequency-regulation benchmark (droop $R$, damping $D$, inertia $H$).

## When to use which

- **LPV / gain-scheduled control** → the three converters +
  `ActivePowerFilter` (bilinear $d\times$state terms).
- **Synchronization / tracking** → `PhaseLockLoop`.
- **Grid-level frequency control** → `PowerGridFrequency`.

## Identification notes

Converter models are LPV benchmarks — try LPV-SS ID on the duty-cycle
dependency. The PLL is a good nonlinear phase-tracking ID case. Grid
frequency is a slow, well-damped third-order system — easy ARX, but
check identifiability of $H, D, T_t, T_g, R$ separately (they appear
as ratios in the transfer function).

## Caveats

- Averaged models — no switching ripple, no discrete-time PWM
  effects; add `ActuatorConfig` rate limits / dead time if you need
  them.
- Converter models assume continuous conduction mode (CCM) — no DCM
  at light load.
- `PhaseLockLoop` uses a sinusoidal phase-detector approximation
  (valid near lock, not during acquisition).
- `PowerGridFrequency` is a single-machine infinite-bus model — no
  network dynamics, no voltage/reactive power.
