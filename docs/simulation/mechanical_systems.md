# Mechanical Systems

Translational and rotational rigid-body plants under
`include/tether/simulation/systems/mechanical/`. All are
`DynamicalSystem`s (see [Simulation](../Simulation.md) for the engine
math); states/inputs/outputs below use the symbols from each plant's
`stateNames()`/`inputNames()`/`outputNames()`.

## Canonical benchmarks

### MassSpringDamper — `MassSpringDamper.hpp`

States `[x, ẋ]`, input `F` [N], output `x`. The linear second-order
benchmark:

$$m\ddot{x} = F - c\dot{x} - kx, \qquad \omega_n = \sqrt{k/m},\quad
\zeta = \frac{c}{2\sqrt{km}}$$

Presets cover underdamped / critically damped / high-frequency cases.
No friction, backlash, or actuator saturation — add those via
`ActuatorConfig`/`SensorConfig` if needed.

### CoupledMassSpringDamper — `CoupledMassSpringDamper.hpp`

States `[x₁, ẋ₁, x₂, ẋ₂]`, input `F` on mass 1, output `x₁` (check
`outputNames()`). Two masses, ground springs `k₁,k₂`, dampers
`c₁,c₂`, and an interconnecting spring `k₁₂`/damper `c₁₂`:

$$m_1\ddot x_1 = F - k_1 x_1 - c_1\dot x_1 - k_{12}(x_1-x_2) - c_{12}(\dot x_1-\dot x_2)$$
$$m_2\ddot x_2 = -k_2 x_2 - c_2\dot x_2 + k_{12}(x_1-x_2) + c_{12}(\dot x_1-\dot x_2)$$

Two resonant modes — the standard MIMO-ish mechanical ID benchmark.

### VibrationIsolationPlatform — `VibrationIsolationPlatform.hpp`

States `[x, ẋ, y, ẏ, θ, θ̇]`, inputs `F₁,F₂,F₃`, outputs per
`outputNames()`. A rigid platform on three identical spring-damper
legs (`k₁=k₂=k₃`, `c₁=c₂=c₃` lumped):

$$m\ddot x = \textstyle\sum_i F_i - (k_1{+}k_2{+}k_3)x - (c_1{+}c_2{+}c_3)\dot x$$
$$m\ddot y = -(k_1{+}k_2{+}k_3)y - (c_1{+}c_2{+}c_3)\dot y$$
$$I\ddot\theta = -0.1\,(k_1{+}k_2{+}k_3)\theta - 0.1\,(c_1{+}c_2{+}c_3)\dot\theta$$

## Inverted-pendulum family

All use the standard cart-pendulum Lagrangian structure with a
`M + m − m\cos^2θ` style effective mass. Angles measured from upward
vertical; `F` is the cart force.

### InvertedPendulumCart — `InvertedPendulumCart.hpp`

States `[x, ẋ, θ, θ̇]`:

$$\ddot x = \frac{F - b\dot x + ml\dot\theta^2\sin\theta - mg\sin\theta\cos\theta}{M + m - m\cos^2\theta}$$
$$\ddot\theta = \frac{(M{+}m)g\sin\theta - \cos\theta\,(F - b\dot x + ml\dot\theta^2\sin\theta)}{l\,(M + m - m\cos^2\theta)}$$

### DoubleInvertedPendulumCart — `DoubleInvertedPendulumCart.hpp`

States `[x, ẋ, θ₁, θ̇₁, θ₂, θ̇₂]` — two links, full 3×3 mass matrix
solved by Cramer's rule each step:

$$M(q)\begin{bmatrix}\ddot x\\ \ddot\theta_1\\ \ddot\theta_2\end{bmatrix}
= \begin{bmatrix}F - b\dot x + h_1\\ -h_2\\ -h_3\end{bmatrix}$$

with $M = \begin{psmallmatrix} M{+}m_1{+}m_2 & (\tfrac{m_1}{2}{+}m_2)l_1c_1 & \tfrac{m_2 l_2}{2}c_2 \\ \cdot & (\tfrac{m_1}{3}{+}m_2)l_1^2 & \tfrac{m_2 l_1 l_2}{2}c_{12} \\ \cdot & \cdot & \tfrac{m_2 l_2^2}{3}\end{psmallmatrix}$
(point-mass links at mid-length; $h_i$ collect Coriolis/gravity terms —
see `dynamics()` for the exact expressions).

### TripleInvertedPendulumCart — `TripleInvertedPendulumCart.hpp`

States `[x, ẋ, θ₁..₃, θ̇₁..₃]` — **simplified** model: pendula are
coupled only through the cart acceleration, each link gets an effective
inertia denominator. Do not use for accurate multi-link control —
the header documents this.

### SegwayRobot — `SegwayRobot.hpp`

States `[x, ẋ, θ, θ̇]` — inverted-pendulum-on-wheel with wheel torque
$\tau$ entering as $\tau/R$ at the cart:

$$\ddot x = \frac{\tau/R - b\dot x + m_pl\dot\theta^2\sin\theta - m_pg\sin\theta\cos\theta}{M_w + m_p - m_p\cos^2\theta}$$
$$\ddot\theta = \frac{(M_w{+}m_p)g\sin\theta - \cos\theta(\tau/R - b\dot x + m_pl\dot\theta^2\sin\theta)}{l\,(M_w + m_p - m_p\cos^2\theta)}$$

## Robotic arms (Lagrangian, torque inputs)

These solve the manipulator equation $M(q)\ddot q + C(q,\dot q) +
G(q) = \tau$ with 2×2 (or diagonal-dominant) mass matrices — damping
$b_i\dot\theta_i$, gravity $g_i\sin\theta_i$.

| Plant | States | Input | Notes |
|---|---|---|---|
| `Acrobot` | `[θ₁,θ̇₁,θ₂,θ̇₂]` | elbow torque | Classic Acrobot benchmark; underactuated (shoulder passive) |
| `Pendubot` | `[θ₁,θ̇₁,θ₂,θ̇₂]` | shoulder torque | Same mass matrix as Acrobot, torque at the other joint |
| `FurutaPendulum` | `[θ_arm, θ̇_arm, α, α̇]` | arm torque | Rotary arm + pendulum; momentum coupling $mLl\cos\alpha$ |
| `TripleLinkGymnast` | `[θ₁..₃, θ̇₁..₃]` | joint-1 torque | **Simplified**: diagonal effective inertias + pairwise Coriolis coupling terms, not the full 3×3 mass matrix |

Mass-matrix entries (Acrobot/Pendubot, identical):
$d_{11} = I_1{+}I_2{+}m_2l_1^2{+}2m_2l_1l_{c2}\cos\theta_2$,
$d_{12} = I_2{+}m_2l_1l_{c2}\cos\theta_2$, $d_{22} = I_2$ — solved
analytically via the 2×2 determinant.

## Gantry / crane pendulums

### GantryCrane — `GantryCrane.hpp`

States `[x, ẋ, θ, θ̇]` — cart of mass $M$ carrying a point-mass
pendulum ($m$, length $l$), cart force $F$:

$$\ddot x = \frac{F - b\dot x + m\sin\theta\,(l\dot\theta^2 + g\cos\theta)}{M + m\sin^2\theta}$$
$$\ddot\theta = \frac{-\cos\theta\,(F - b\dot x) - ml\dot\theta^2\sin\theta\cos\theta - (M{+}m)g\sin\theta}{l\,(M + m\sin^2\theta)}$$

### DoublePendulumGantryCrane — `DoublePendulumGantryCrane.hpp`

States `[x, ẋ, θ₁, θ̇₁, θ₂, θ̇₂]` — cart + 2-link pendulum, simplified
Lagrangian (not a full mass-matrix solve).

## Ball-and-plate / ball-and-beam

Rolling-ball models with $J_{\text{ball}} = \tfrac25 mR^2$ and the
combined inertia $\mu = m + J_{\text{ball}}/R^2$.

### BallOnBeam — `BallOnBeam.hpp`

States `[r, ṙ, θ, θ̇]` (ball position along beam, beam angle), input
beam torque $\tau$:

$$\ddot r = \frac{mg\sin\theta + mr\dot\theta^2}{\mu}, \qquad
\ddot\theta = \frac{\tau - mgr\cos\theta - 2mr\dot r\dot\theta}{J_b + mr^2}$$

### BallOnPlate — `BallOnPlate.hpp`

States `[rx, ṙx, ry, ṙy, θx, θ̇x, θy, θ̇y]` — two decoupled axes,
inputs $(\tau_x, \tau_y)$.

### BouncingBall — `BouncingBall.hpp`

States `[y_b, ẏ_b, y_p, ẏ_p]` — ball above a directly-actuated plate.
Compliant contact when `penetration = y_p − y_b > 0`:
$F_c = k_c\,\delta + c_c\,(\dot y_p - \dot y_b)$ (clamped ≥ 0);
$\ddot y_b = -g + F_c/m$, $\ddot y_p = F$ (plate accel = input).

## Vehicle suspensions

Road input is an internal sinusoid: $z_r(t) = A_r\sin(2\pi f_r t)$
(QuarterCar) or fixed $0.02\sin(2\pi t)$ (HalfCar).

### QuarterCarSuspension — `QuarterCarSuspension.hpp`

States `[x_s, ẋ_s, x_u, ẋ_u]` (sprung/unsprung), input `F_a`:

$$m_s\ddot x_s = -k_s(x_s{-}x_u) - c_s(\dot x_s{-}\dot x_u) + F_a$$
$$m_u\ddot x_u = k_s(x_s{-}x_u) + c_s(\dot x_s{-}\dot x_u) - k_u(x_u{-}z_r) - c_u\dot x_u - F_a$$

### HalfCarSuspension — `HalfCarSuspension.hpp`

States `[z_s, ż_s, θ, θ̇, z_{uf}, ż_{uf}, z_{ur}, ż_{ur}]` — 4-DOF
(heave, pitch, two unsprung), inputs front/rear actuator forces.
Suspension forces $F_{sf}, F_{sr}$ act at $\pm l_f, l_r$ from CG:
$\ddot z_s = (F_{sf}{+}F_{sr})/m_s$,
$\ddot\theta = (-l_fF_{sf} + l_rF_{sr})/I_y$.

## Magnetic levitation

### MagneticLevitation — `MagneticLevitation.hpp`

States `[y, ẏ, i]` — EM levitation, voltage input $V$:

$$F_{\text{mag}} = \frac{C i^2}{y^2}, \qquad m\ddot y = mg - F_{\text{mag}}$$
$$L(y)\dot\imath = V - Ri + \dot y\, i\,\frac{dL}{dy}, \quad
L(y) = L_0 y_0 / y$$

The position-dependent inductance term $\dot y\, i\, dL/dy$ is the
back-EMF from gap motion — the classic levitation instability
source.

### DualMagneticLevitation — `DualMagneticLevitation.hpp`

States `[y₁,ẏ₁,i₁, y₂,ẏ₂,i₂]` — two levitated masses with inputs
`(V_1, V_2)` and a linear magnetic coupling force
$F_c = k_c(y_2 - y_1)$ between them.

## Serial-chain rigid body (header-only)

`SerialChainRigidBodyPlant.hpp` — **not** run through
`SimulationEngine`'s integrators. It integrates a
`tether::kinematics::SerialChain`'s joint-space dynamics via recursive
Newton–Euler (`RNEA`: mass matrix $M(q)$, Coriolis $C(q,\dot q)$,
gravity $G(q)$) with configurable rotor inertia, joint friction,
actuation limits and rigid contacts (half-space planes/spheres) using
**semi-implicit (symplectic) Euler** at a configurable physics rate.
Intended for drive-in-the-loop validation downstream.

## Header-only helpers (not `DynamicalSystem`)

- `HomingAxisSimulator.hpp` — homing state machine
  (`Idle → Seeking → Bouncing → ReApproaching → Settled`) with
  configurable speeds/offsets; `HomingCoordinator` runs several axes.
- `LinearMoveSimulator.hpp` — jerk-limited point-to-point move
  generator (`start(start, end, vmax, amax, jmax)`, `update(dt)`).

## When to use which

- **Clean second-order behavior** → `MassSpringDamper`
  ($\omega_n, \zeta$ analytically predictable).
- **Multi-mode coupling** → `CoupledMassSpringDamper`,
  `VibrationIsolationPlatform`.
- **Underactuated / hybrid control benchmarks** → `Acrobot`,
  `Pendubot`, `InvertedPendulumCart` family.
- **Disturbance rejection** → `QuarterCarSuspension`,
  `HalfCarSuspension` (built-in sinusoidal road).
- **Nonlinear actuator physics** → `MagneticLevitation`,
  `DualMagneticLevitation`, `BouncingBall` (compliant contact).

## Identification notes

Mechanical plants suit ARX/OE/ETFE/subspace ID: outputs are dominated
by a few modes and parameters map to physical mass/stiffness/damping.
Very stiff parameter choices need smaller `dt`; friction nonlinearities
(external to these idealized models) turn them into Hammerstein–Wiener
benchmarks.

## Caveats

- `TripleInvertedPendulumCart` and `TripleLinkGymnast` are **simplified**
  models (decoupled/diagonal approximations) — qualitative chaos and
  stabilization studies only, not accurate dynamics.
- `BallOnBeam`/`BallOnPlate` assume pure rolling ($J = \tfrac25 mR^2$)
  with no slip.
- `HalfCarSuspension` hard-codes its road profile ($0.02$ m amplitude
  at 1 Hz); `QuarterCarSuspension` takes `road_amp`/`road_freq` params.
- Contact in `BouncingBall` is a linear spring-damper, not a
  restitution model — coefficient of restitution is implicit in
  `k_contact`/`c_contact`.
