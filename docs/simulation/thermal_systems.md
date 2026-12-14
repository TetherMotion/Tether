# Thermal Systems

Lumped-parameter heat plants under
`include/tether/simulation/systems/thermal/`. See
[Simulation](../Simulation.md) for the engine math.

All thermal plants share the same structure: capacitance $C$ [J/K]
driving temperature states, thermal resistance $R$ [K/W] to ambient or
between zones, heater efficiency $\eta$, and heat inputs $Q$ [W]
(negative = cooling for HVAC).

## SingleZoneOven — `SingleZoneOven.hpp`

States `[T]`, input heater power $Q$:

$$C\,\dot T = \eta Q - \frac{T - T_{amb}}{R}$$

The canonical first-order thermal plant — analytically solvable,
$\tau = RC$.

## MultiZoneOven — `MultiZoneOven.hpp`

States `[T_1, T_2, T_3]`, inputs $(Q_1, Q_2, Q_3)$ — three zones in a
chain with inter-zone resistances $R_{12}, R_{23}$, ambient resistances
$R_{ia}$:

$$C_i\dot T_i = \eta Q_i + \sum_{j\sim i}\frac{T_j - T_i}{R_{ij}} - \frac{T_i - T_{amb}}{R_{ia}}$$

Coupled diffusion — three-pole thermal model for multi-zone control.

## RoomHVAC — `RoomHVAC.hpp`

States `[T_{air}, T_{walls}, T_{furn}]` — air, wall and furniture
thermal masses coupled by resistances $R_{aw}, R_{af}, R_{wo}$ to
outside $T_{out}$; input HVAC power $Q_{hvac}$ (negative = cooling),
effective via COP $\eta_{hvac}$:

$$C_a\dot T_a = \eta Q_{hvac} - \frac{T_a - T_w}{R_{aw}} - \frac{T_a - T_f}{R_{af}}$$
$$C_w\dot T_w = \frac{T_a - T_w}{R_{aw}} - \frac{T_w - T_{out}}{R_{wo}}, \qquad
C_f\dot T_f = \frac{T_a - T_f}{R_{af}}$$

The three-body building model — air responds fast, walls/furniture
slowly store and release heat (the classic "walls keep radiating
after HVAC off" effect).

## HeatExchanger — `HeatExchanger.hpp`

States `[T_{h,in}, T_{h,out}, T_{c,in}, T_{c,out}]` — hot and cold
streams each modeled as two lumped volumes with counter-flow heat
exchange $Q_{12} = UA(T_{h1} - T_{c2})$:

$$C_h\dot T_{h1} = \dot m_h c_p (T_{h,in} - T_{h1}) - Q_{12}, \quad
C_h\dot T_{h2} = \dot m_h c_p (T_{h1} - T_{h2}) - Q_{22}$$
$$C_c\dot T_{c1} = \dot m_c c_p (T_{c,in} - T_{c1}) + Q_{22}, \quad
C_c\dot T_{c2} = \dot m_c c_p (T_{c1} - T_{c2}) + Q_{12}$$

Input `flow_mod` scales both mass flow rates. Effectiveness-NTU type
analysis applies.

## ThermoelectricCooler — `ThermoelectricCooler.hpp`

States `[T_cold, T_hot]`, input current $I$ — Peltier device with
Seebeck $S_e$, internal resistance $R_e$, thermal conductance $K$:

$$Q_c = S_e I T_c - \tfrac12 R_e I^2 - K(T_h - T_c) \;\text{(cooling at cold side)}$$
$$Q_h = S_e I T_h + \tfrac12 R_e I^2 - K(T_h - T_c) \;\text{(heating at hot side)}$$
$$C_c\dot T_c = -Q_c, \qquad
C_h\dot T_h = Q_h - \frac{T_h - T_{amb}}{R_{hs}}$$

Joule heating $\tfrac12 R_e I^2$ appears at *both* junctions — the
fundamental COP limit of TECs.

## When to use which

- **Single-loop thermal tuning** → `SingleZoneOven` (first-order,
  closed-form step response).
- **Coupled zones / cascade control** → `MultiZoneOven`,
  `RoomHVAC`.
- **Heat-exchanger / energy-balance ID** → `HeatExchanger`.
- **Nonlinear efficiency (Joule heating)** → `ThermoelectricCooler`.

## Identification notes

Thermal plants are ideal low-order ID benchmarks: time constants are
seconds-to-minutes (simulable in real time), parameters ($C, R, \eta$)
map directly to physical interpretation. `SingleZoneOven` is the
canonical ARX/OE test case; `MultiZoneOven`/`RoomHVAC` exercise MIMO
and distributed-parameter ID.

## Caveats

- All models are *lumped* — no spatial temperature gradients, no
  phase change, constant properties.
- `HeatExchanger` uses a two-volume-per-side lumped approximation of
  counter-flow — not a distributed ε-NTU model.
- `ThermoelectricCooler` assumes constant $S_e, R_e, K$ — real TECs
  are temperature-dependent.
