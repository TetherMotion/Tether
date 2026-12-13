# Chaotic Systems

Low-dimensional chaotic and nonlinear oscillator plants under
`include/tether/simulation/systems/chaotic/`. See
[Simulation](../Simulation.md) for the engine math.

These are classic benchmark systems for chaos control, nonlinear ID,
and stress-testing integrators (sensitive dependence on initial
conditions).

## LorenzSystem — `LorenzSystem.cpp`

States `[x, y, z]`, input $u_x$ on $\dot x$:

$$\dot x = \sigma(y - x) + u, \quad \dot y = x(\rho - z) - y, \quad
\dot z = xy - \beta z$$

Canonical strange attractor ($\sigma{=}10, \rho{=}28, \beta{=}8/3$
presets). Two-lobe butterfly — positive Lyapunov exponent.

## RosslerSystem — `RosslerSystem.cpp`

States `[x, y, z]`, input $u_x$:

$$\dot x = -y - z + u, \quad \dot y = x + ay, \quad
\dot z = b + z(x - c)$$

Simpler folded-band attractor than Lorenz — one quadratic
nonlinearity, easier for chaos-control benchmarks.

## ChuaCircuit — `ChuaCircuit.cpp`

States `[x, y, z]`, input $u_x$ — Chua's circuit with piecewise-linear
nonlinearity $g(x) = m_1 x + \tfrac12(m_0 - m_1)(|x{+}B_p| - |x{-}B_p|)$:

$$\dot x = \alpha(y - x - g(x)) + u, \quad \dot y = x - y + z, \quad
\dot z = -\beta y$$

Double-scroll attractor — the standard electronic chaos benchmark.

## DuffingOscillator — `DuffingOscillator.cpp`

States `[x, ẋ]` — hardening-spring Duffing with harmonic forcing:

$$\ddot x = -\delta\dot x - \alpha x - \beta x^3 + \gamma_f\cos(\omega t) + u$$

Jump phenomena, subharmonics, basin boundaries — the canonical
nonlinear resonance / ETFE benchmark.

## KapitzaPendulum — `KapitzaPendulum.cpp`

States `[θ, θ̇]` — pendulum with vertically-vibrating pivot:

$$\ddot\theta = -\frac{g + a_{\text{pivot}}(t)}{l}\sin\theta - \frac{b}{ml^2}\dot\theta, \quad
a_{\text{pivot}}(t) = -A\omega^2\cos(\omega t)$$

Input overrides vibration amplitude $A$. Kapitza stabilization —
fast pivot vibration can stabilize the *inverted* position.

## TripleLinkGymnast — `TripleLinkGymnast.cpp`

States `[θ₁..₃, θ̇₁..₃]` — triple pendulum, torque on joint 1.
**Simplified** model: diagonal effective inertias
$I_i + \sum_{j>i} m_j l_i^2$ with pairwise Coriolis coupling terms —
not the full coupled mass matrix (see
[mechanical systems](mechanical_systems.md)).

## When to use which

- **Chaos onset / Lyapunov** → `LorenzSystem`, `RosslerSystem`.
- **Electronic chaos / piecewise nonlinearity** → `ChuaCircuit`.
- **Nonlinear resonance / ETFE** → `DuffingOscillator`.
- **Vibrational stabilization** → `KapitzaPendulum`.
- **High-DOF chaos** → `TripleLinkGymnast` (qualitative).

## Caveats

- These are *idealized* chaotic systems — no noise, no parameter
  uncertainty; add `SensorConfig`/`ActuatorConfig` for realistic
  perturbations.
- `LorenzSystem`/`RosslerSystem`/`ChuaCircuit` accept an input only
  on the first state — the "control" is a constant bias, not a
  feedback channel.
- `TripleLinkGymnast` is simplified — don't use for quantitative
  multi-link dynamics.
- Sensitive dependence means long trajectories diverge from any
  reference — use for statistical/ensemble studies, not trajectory
  tracking.
