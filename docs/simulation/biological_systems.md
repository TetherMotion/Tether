# Biological Systems

Physiological and ecological plants under
`include/tether/simulation/systems/biological/`. See
[Simulation](../Simulation.md) for the engine math.

## BloodGlucose — `BloodGlucose.hpp`

States `[G, X, I]` — plasma glucose [mg/dL], remote insulin action,
plasma insulin [mU/L]; input external insulin infusion rate:

$$\dot G = -p_1(G - G_b) - XG$$
$$\dot X = -p_2 X + p_3(I - I_b)$$
$$\dot I = \gamma_{bg}\max(G - h, 0) - nI + u$$

The Bergman minimal model — insulin action $X$ is itself a state
(insulin doesn't act instantaneously), and insulin secretion has a
threshold $h$ on glucose. Input $u$ is exogenous insulin.

## AnesthesiaControl — `AnesthesiaControl.hpp`

States `[c_1, c_2, c_3, c_e]` — three-compartment pharmacokinetics +
effect site; input infusion rate [mg/min]:

$$\dot c_1 = -(k_{10}+k_{12}+k_{13})c_1 + k_{21}c_2 + k_{31}c_3 + u/V_1$$
$$\dot c_2 = k_{12}c_1 - k_{21}c_2, \qquad
\dot c_3 = k_{13}c_1 - k_{31}c_3$$
$$\dot c_e = k_{e0}(c_1 - c_e)$$

Standard mammillary PK model — $c_e$ is the effect-site concentration
driving the PD response downstream.

## PredatorPrey — `PredatorPrey.hpp`

States `[Prey, Predator]`, input harvest rate:

$$\dot x = \alpha x\big(1 - x/K\big) - \beta xy - u, \qquad
\dot y = \delta xy - \gamma y$$

Lotka–Volterra with logistic prey growth ($K$ carrying capacity) and
constant harvesting — limit-cycle / bifurcation benchmark.

## When to use which

- **Glucose regulation / artificial pancreas** → `BloodGlucose`.
- **Drug dosing / PK-PD** → `AnesthesiaControl`.
- **Ecology / harvesting** → `PredatorPrey`.

## Caveats

- `BloodGlucose` is the *minimal* Bergman model — no exercise, meals,
  or dawn phenomenon; $G_b, I_b$ are fixed equilibria.
- `AnesthesiaControl` is PK only — no PD (drug-effect) model on $c_e$.
- `PredatorPrey` uses `max(·,0)` on populations — states can't go
  negative, which clips the dynamics at extinction.
