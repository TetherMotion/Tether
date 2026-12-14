# Rotational Systems

Motor, flywheel, shaft and reaction-wheel plants under
`include/tether/simulation/systems/rotational/`. See
[Simulation](../Simulation.md) for the engine math.

## DC motor family

All share the armature + rotor equations; `DCMotorSpeed` drops the
angle state, `DCMotorPosition` keeps it.

States `[ω, i]` (speed) / `[θ, ω, i]` (position); input `V` [V]:

$$L\dot\imath = V - Ri - K_e\omega, \qquad
J\dot\omega = K_t i - b\omega, \qquad \dot\theta = \omega$$

`K_t` = torque constant, `K_e` = back-EMF constant (ideally
$K_t = K_e$ in SI), `R,L` armature, `J` rotor inertia, `b` viscous
friction. The electrical time constant $L/R$ is typically much faster
than the mechanical $J/b$ — a two-time-scale stiff-ish plant.

- **`DCMotorSpeed`** — speed regulation; output `ω`.
- **`DCMotorPosition`** — position control; output `θ`.

### FlywheelEnergyStorage — `FlywheelEnergyStorage.hpp`

Identical motor equations with flywheel parameters
(`J_fw, R_fw, L_fw, Kt_fw, Ke_fw, b_fw`) — energy storage /
ride-through studies. Stored energy $E = \tfrac12 J\omega^2$.

## Mechanical power transmission

### DiskDriveHead — `DiskDriveHead.hpp`

States `[x, v, x_r, v_r]` — actuator mass coupled through
spring-damper `K_r, b_r` to a resonance mode (head-flex mode):

$$J_v\dot v = K_t V - b_v v - K_r(x - x_r) - b_r(v - v_r)$$
$$J_r\dot v_r = K_r(x - x_r) + b_r(v - v_r)$$

The two-mass resonance is what limits HDD servo bandwidth.

### FlexibleShaft — `FlexibleShaft.hpp`

States `[θ_m, ω_m, θ_l, ω_l]` — motor and load inertias coupled by a
torsional spring `K_s` + damper `D_s`, input motor torque $\tau$:

$$J_m\dot\omega_m = \tau - K_s(\theta_m{-}\theta_l) - D_s(\omega_m{-}\omega_l) - b_m\omega_m$$
$$J_l\dot\omega_l = K_s(\theta_m{-}\theta_l) + D_s(\omega_m{-}\omega_l) - b_l\omega_l$$

Classic two-inertia resonance benchmark ($\ddot\theta_m - \ddot\theta_l$
twist dynamics).

## Spacecraft attitude

### ReactionWheelSingleAxis — `ReactionWheelSingleAxis.hpp`

States `[θ, ω, ω_w, i]` — spacecraft angle/velocity + wheel speed +
armature current, input wheel voltage $V$:

$$\dot\theta = \omega, \quad J_s\dot\omega = -K_t i \;(\text{reaction torque}),$$
$$J_w\dot\omega_w = K_t i - b_w\omega_w, \quad
L\dot\imath = V - Ri - K_e\omega_w$$

Total angular momentum conserved: $J_s\omega + J_w\omega_w = \text{const}$
in the absence of external torque — the wheel speeds up as the bus
de-speeds.

### ReactionWheel2D — `ReactionWheel2D.hpp`

States `[θ_x, ω_x, ω_wx, θ_y, ω_y, ω_wy]` — two decoupled axes, inputs
$(\tau_x, \tau_y)$ applied directly as wheel torque commands (no
electrical states): $J_{s,i}\dot\omega_i = -K_t\tau_i$,
$J_w\dot\omega_{wi} = K_t\tau_i - b_w\omega_{wi}$.

### ControlMomentGyroscope — `ControlMomentGyroscope.hpp`

States `[θ, ω, δ_g, δ̇_g]` — spacecraft + control-moment gyroscope.
Gimbal torque $\tau_g$ drives the gimbal; the gyroscopic output torque
on the bus is

$$\tau_{\text{out}} = h_w\,\dot\delta_g\cos\delta_g, \qquad
J_s\dot\omega = -\tau_{\text{out}}, \qquad
J_g\ddot\delta_g = \tau_g - b_g\dot\delta_g$$

Single-gimbal CMG — torque is proportional to *gimbal rate*, not
angle, which is what makes CMGs differentially-driven devices.

## When to use which

- **Current/torque loop design** → `DCMotorSpeed`/`DCMotorPosition`
  (electrical dynamics explicit).
- **Torsional resonance** → `FlexibleShaft`, `DiskDriveHead`.
- **Attitude control / momentum exchange** → `ReactionWheel*`,
  `ControlMomentGyroscope`.
- **Energy-storage dispatch** → `FlywheelEnergyStorage`.

## Identification notes

DC-motor plants are excellent OE/Box-Jenkins benchmarks: two
well-separated time constants produce a clean two-pole response. The
reaction-wheel plants have a conserved-momentum zero/pole structure —
verify ID algorithms handle the integrator-like $\theta$ state.

## Caveats

- No cogging torque, magnetic saturation, or temperature dependence
  in the DC motor models (documented in the headers).
- `ReactionWheel2D` skips armature dynamics entirely — inputs are
  torque commands, not voltages.
- `DiskDriveHead` models one flexible mode; multi-mode head dynamics
  are out of scope.
