# Fluid Systems

Tank, hydraulic and pneumatic plants under
`include/tether/simulation/systems/fluid/`. See
[Simulation](../Simulation.md) for the engine math.

The tank plants share Torricelli outflow: $Q_{out} = C_d\,a\sqrt{2gh}$
with $C_d$ the discharge coefficient and $a$ the outlet area.

## SingleTankLevel — `SingleTankLevel.hpp`

States `[h]` (level), input inflow $Q_{in}$:

$$A\dot h = Q_{in} - C_d\,a\sqrt{2gh}$$

The canonical nonlinear tank — square-root outflow makes it a
standard Hammerstein benchmark.

## CoupledTwoTank — `CoupledTwoTank.hpp`

States `[h_1, h_2]`, inputs $(Q_1, Q_2)$ — two tanks coupled by an
inter-tank orifice ($C_d a_{12}$), each with own outlet:

$$A_1\dot h_1 = Q_1 - C_d a_1\sqrt{2gh_1} - Q_{12}, \quad
A_2\dot h_2 = Q_2 - C_d a_2\sqrt{2gh_2} + Q_{12}$$
$$Q_{12} = C_d a_{12}\sqrt{2g}\cdot\mathrm{sgn}(h_1{-}h_2)\sqrt{|h_1-h_2|}$$

Bidirectional inter-tank flow — interacting-tanks level control
benchmark.

## FourTankSystem — `FourTankSystem.hpp`

States `[h_1..h_4]`, inputs $(v_1, v_2)$ (pump voltages) — the
classical quadruple-tank benchmark with split fractions $\gamma_1,
\gamma_2$:

$$A_1\dot h_1 = -a_1\sqrt{2gh_1} + a_3\sqrt{2gh_3} + \gamma_1 k_1 v_1$$
$$A_2\dot h_2 = -a_2\sqrt{2gh_2} + a_4\sqrt{2gh_4} + \gamma_2 k_2 v_2$$
$$A_3\dot h_3 = -a_3\sqrt{2gh_3} + (1-\gamma_2)k_2 v_2$$
$$A_4\dot h_4 = -a_4\sqrt{2gh_4} + (1-\gamma_1)k_1 v_1$$

Nonminimum-phase behavior appears for $\gamma_i > 0.5$ — the standard
NMP benchmark for robust control.

## HydraulicActuator — `HydraulicActuator.hpp`

States `[x, ẋ, P]` — position, velocity, chamber pressure; input
valve spool $x_v \in [-1,1]$:

$$Q = C_d\,x_v\sqrt{|\Delta P_{\text{valve}}|}\cdot\mathrm{sgn}(\Delta P_{\text{valve}})$$
$$m\ddot x = A_p P - b\dot x, \qquad
\dot P = \frac{\beta}{V_0}(Q - A_p\dot x)$$

The compressibility term $\beta/V_0$ makes pressure a real state —
high-bandwidth hydraulic servo benchmark.

## PneumaticMuscle — `PneumaticMuscle.hpp`

States `[x, ẋ, P]` — contraction, velocity, gauge pressure; input air
flow $\dot m$ [kg/s]. McKibben-type force model (simplified):

$$\varepsilon = \min(x/L_0, 0.3), \qquad
F = (P - P_{atm})L_0^2\big[3(1-\varepsilon)^2 - 1\big]\cdot 0.01, \quad F \ge 0$$
$$m\ddot x = F - kx - b\dot x, \qquad
\dot P = 10^6\,\dot m \;(\text{simplified})$$

Pull-only actuator with geometrically-varying force — the
contract-against-load nonlinear benchmark.

## PressureVessel — `PressureVessel.hpp`

States `[P]` — vessel pressure; input valve opening $v \in [0,1]$:

$$\dot P = -\frac{\gamma R T}{V}\,\dot m, \qquad
\dot m = C_v\,v\,\mathrm{sgn}(P{-}P_a)\sqrt{|P-P_a|}$$

Adiabatic blowdown with choked/unchoked orifice flow — pressure
control benchmark.

## When to use which

- **Level control / square-root nonlinearity** → `SingleTankLevel`.
- **MIMO level control** → `CoupledTwoTank`, `FourTankSystem`
  (NMP for $\gamma > 0.5$).
- **High-bandwidth servo** → `HydraulicActuator`.
- **Pull-only / geometric nonlinearity** → `PneumaticMuscle`.
- **Gas pressure / relief** → `PressureVessel`.

## Identification notes

Tank levels are classic Wiener/Hammerstein ID targets (linear dynamics
+ static square-root nonlinearity). `FourTankSystem` is the standard
MIMO benchmark with interacting inputs. Hydraulic actuator pressure
state makes it a nice two-time-scale ID case.

## Caveats

- Tank models clamp level at `h ≥ 0` (dry-tank behavior is not
  modeled — outflow → 0 as $h \to 0$ via the square root).
- `PneumaticMuscle` pressure dynamics are *extremely* simplified
  ($\dot P = 10^6 \dot m$) — qualitative only.
- `HydraulicActuator` valve flow uses a single $\Delta P$ with sign —
  no separate meter-in/meter-out paths.
- `PressureVessel` assumes isothermal-or-adiabatic lumped gas with
  constant $\gamma, T$.
