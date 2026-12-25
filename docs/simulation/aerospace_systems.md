# Aerospace Systems

Aircraft, rotorcraft and marine-vehicle plants under
`include/tether/simulation/systems/aerospace/`. See
[Simulation](../Simulation.md) for the engine math.

## FixedWingAircraft2D — `FixedWingAircraft2D.hpp`

States `[V, γ, α, q, θ, h]` — airspeed, flight-path angle, angle of
attack, pitch rate, pitch angle, altitude. Inputs: elevator `δ_e`
[rad] and thrust `T` [N] (defaults to $0.1\,mg$ when unset).

Point-mass + pitch dynamics with linear aero coefficients:

$$\bar q = \tfrac12\rho V^2,\quad
C_L = C_{L0} + C_{L\alpha}\alpha + C_{L\delta_e}\delta_e,\quad
C_D = C_{D0} + C_{D\alpha}\alpha^2,\quad
C_m = C_{m0} + C_{m\alpha}\alpha + C_{m\delta_e}\delta_e + C_{mq}\tfrac{c\,q}{2V}$$

$$\dot V = \frac{T\cos\alpha - \bar q S C_D}{m} - g\sin\gamma$$
$$\dot\gamma = \frac{L + T\sin\alpha}{mV} - \frac{g\cos\gamma}{V}, \quad
L = \bar q S C_L$$
$$\dot\alpha = q - \dot\gamma, \qquad
\dot q = \frac{\bar q S c\, C_m}{I_y}, \qquad
\dot h = V\sin\gamma$$

Longitudinal-only (no roll/yaw, no sideslip). The $\alpha$-quadratic
drag and $C_{mq}$ pitch damping are what make it interesting for ID.

## PlanarQuadrotor — `PlanarQuadrotor.hpp`

States `[x, ẋ, y, ẏ, θ, θ̇]` — planar quad with two rotor forces
$(f_1, f_2)$, arm length $l$:

$$F = f_1 + f_2, \qquad
m\ddot x = -F\sin\theta - k_d\dot x, \qquad
m\ddot y = F\cos\theta - mg - k_d\dot y$$
$$I_z\ddot\theta = l(f_1 - f_2)$$

Differential thrust gives pitch; net thrust gives translation in the
body frame — the standard underactuated VTOL structure.

## Hovercraft2D — `Hovercraft2D.hpp`

States `[x, ẋ, y, ẏ, θ, θ̇]` — fully actuated 3-DOF hovercraft,
inputs forward thrust $F$ and yaw torque $\tau$:

$$m\ddot x = F\cos\theta - k_d\dot x, \quad
m\ddot y = F\sin\theta - k_d\dot y, \quad
I_z\ddot\theta = \tau - k_r\dot\theta$$

Unlike the quadrotor there is no gravity term and actuation is
aligned to the body — nonminimum-phase-free benchmark.

## RocketLanding2D — `RocketLanding2D.hpp`

States `[x, ẋ, y, ẏ, θ, θ̇, m_f]` — vertical landing with throttle
$u_1 \in [0,1]$ and gimbal $u_2 \in [-0.3, 0.3]$ rad:

$$m = m_{\text{dry}} + m_f, \quad T = T_{\max}\,u_1$$
$$\ddot x = \frac{T\sin(\theta{+}g)}{m} - \frac{k_d\dot x}{m}, \quad
\ddot y = \frac{T\cos(\theta{+}g)}{m} - g - \frac{k_d\dot y}{m}$$
$$\ddot\theta = \frac{-T\,l\,\sin g}{I_z}, \qquad
\dot m_f = -\frac{T}{I_{sp}\,g_0}$$

Mass depletion makes it time-varying; ground constraint clamps all
states to zero when `y ≤ 0 && ẏ < 0` (fuel state still integrates).

## BicycleLean — `BicycleLean.hpp`

States `[φ, φ̇, δ, δ̇]` — simplified bicycle lean model:

$$\ddot\phi = \frac{g}{h}\sin\phi - \frac{v^2}{w_b h}\,\delta, \qquad
\dot\delta = u \;(\text{steer torque, simplified})$$

Capture-point-style lean-vs-steer coupling: the $v^2/(w_b h)$ term is
the gyroscopic stabilizing/destabilizing balance. Deliberately
simplified — see header.

## When to use which

- **Guidance/control benchmark** → `FixedWingAircraft2D`
  (richest dynamics: aero coefficients, throttle).
- **Underactuated aerial control** → `PlanarQuadrotor`.
- **Fully-actuated path planning** → `Hovercraft2D`.
- **Propulsive landing / mass-varying** → `RocketLanding2D`.
- **Balance/bike dynamics** → `BicycleLean` (qualitative).

## Caveats

- `BicycleLean` is a *simplified* lean model — steer dynamics are
  kinematic (`δ̇ = u`), not a real steer actuator model.
- `RocketLanding2D` uses a clamped ground contact (states zeroed on
  impact) — not a compliant landing model; check for discontinuities
  in `y`/`ẏ` at touchdown.
- `FixedWingAircraft2D` has no stall model — $C_L$ grows linearly
  with $\alpha$ indefinitely.
