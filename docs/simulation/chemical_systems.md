# Chemical Systems

Process-chemistry plants under
`include/tether/simulation/systems/chemical/`. See
[Simulation](../Simulation.md) for the engine math.

## CSTR — `CSTR.hpp`

States `[C_A, T]` — continuous stirred-tank reactor concentration and
temperature; inputs feed flow $F$ and cooling power $Q_{cool}$:

$$k(T) = k_0 e^{-E/RT}, \qquad r_A = k(T)\,C_A$$
$$V\dot C_A = F(C_{A,in} - C_A) - r_A$$
$$\rho C_p V\dot T = \rho C_p F(T_{in} - T) + (-\Delta H)r_A - UA(T - T_c) - Q_{cool}$$

The Arrhenius $e^{-E/RT}$ makes it exponentially sensitive —
exothermic runaway / multiple steady states possible.

## Bioreactor — `Bioreactor.hpp`

States `[X, S, V]` — biomass, substrate, volume; input feed rate $F$:

$$D = F/V, \qquad \mu(S) = \frac{\mu_{max} S}{K_s + S}$$
$$\dot X = (\mu - k_d - D)X, \qquad
\dot S = -\frac{\mu X}{Y_{xs}} + D(S_f - S), \qquad
\dot V = F$$

Monod growth kinetics + chemostat dilution — the standard
bioprocess-control benchmark.

## DistillationColumn — `DistillationColumn.hpp`

States `[x_{top}, x_{rect}, x_{strip}, x_{bot}]` — four-stage
simplified column; inputs reflux $L$ and boilup $V$:

$$y_i = \frac{\alpha x_i}{1 + (\alpha-1)x_i} \quad (\text{VLE})$$
$$M\dot x_1 = V(y_2 - y_1) - L(x_1 - y_1)$$
$$M\dot x_2 = L(x_1 - x_2) + V(y_3 - y_2)$$
$$M\dot x_3 = L(x_2 - x_3) + V(y_4 - y_3) + F_f z_F q$$
$$M\dot x_4 = L(x_3 - x_4) - V(y_4 - y_{bot})$$

Constant molar overflow, relative volatility $\alpha$ — composition
control benchmark with strong input coupling.

## pHNeutralization — `pHNeutralization.hpp`

States `[W_a, W_b, h]` — acid/base invariants and level; input base
flow $F_{base}$:

$$F_{out} = F_{acid} + F_{base}, \qquad V = A_{tank} h$$
$$\dot W_a = (F_{acid}C_{acid} - F_{out}W_a)/V, \qquad
\dot W_b = (F_{base}C_{base} - F_{out}W_b)/V$$
$$\dot h = (F_{acid} + F_{base} - F_{out})/(A_{tank}\cdot1000)$$

The strong-acid/strong-base invariants make pH a *static nonlinear*
function of $W_a, W_b$ — the classic Wiener-system pH benchmark
(high gain near neutral, input delay from mixing).

## When to use which

- **Exothermic / safety-critical** → `CSTR` (runaway, multiplicity).
- **Bioprocess / dilution control** → `Bioreactor`.
- **Composition / high-purity separation** → `DistillationColumn`.
- **pH / titration / strong nonlinearity** → `pHNeutralization`.

## Identification notes

`pHNeutralization` is the canonical Wiener/Hammerstein ID benchmark:
linear mixing dynamics + static logarithmic titration curve. `CSTR`
exercises gain-scheduled / LPV ID near different steady states.
`Bioreactor` has a growth-rate nonlinearity $\mu(S)$ — good for
testing whether ID handles Monod-type saturation.

## Caveats

- `CSTR` is isothermal-in-structure only through the energy balance —
  no spatial gradients, single well-mixed volume.
- `DistillationColumn` is a 4-stage *lumped* model with constant molar
  overflow — no hydraulics, no enthalpy balances.
- `pHNeutralization` models strong acid/base only — weak-acid systems
  need a different invariant formulation.
- `Bioreactor` neglects oxygen transfer and product inhibition.
