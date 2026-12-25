# Delay-Dominated Systems

Plants with transport or computational delay under
`include/tether/simulation/systems/delay/`. See
[Simulation](../Simulation.md) for the engine math.

Pure delay $e^{-sT_d}$ is infinite-dimensional; these plants use
Padé approximations or first-order lag surrogates so they stay inside
the `DynamicalSystem` ODE framework.

## SmithPredictorPlant — `SmithPredictorPlant.hpp`

States `[y]`, input $u$:

$$\dot y = \frac{K_p\,u - y}{T_p + T_d/2}$$

First-order plant $G(s) = \frac{K_p}{T_p s + 1}$ with delay $T_d$,
collapsed to a single effective lag $T_p + T_d/2$ — the minimal
benchmark for testing Smith-predictor / delay-compensated controllers.

## NetworkedControlSystem — `NetworkedControlSystem.hpp`

States `[y, d]` — plant output + Padé delay state; input $u$:

$$\dot d = \frac{2u - 2d}{T_{d,mean}}, \qquad
d_{\text{eff}} = 2u - d$$
$$T_p\dot y = K_p\,d_{\text{eff}} - y$$

First-order Padé approximation of the network delay:
$e^{-sT} \approx \frac{1 - sT/2}{1 + sT/2}$, giving the standard
$(2u - d)/T$ auxiliary state. The benchmark for networked /
remote-control stability (Jury/Padé analysis).

## ConveyorBeltTracking — `ConveyorBeltTracking.hpp`

States `[y, actuator]` — material tracking a moving belt; input
desired process parameter:

$$\dot a = \frac{u - a}{\tau_{act}}, \qquad
\dot y = \frac{K_{proc}\,a - y}{T_d}, \quad T_d = L/v_{belt}$$

Transport delay $T_d = L/v$ modeled as a first-order lag with that
time constant — belt conveyor / web-handling delay benchmark.

## When to use which

- **Delay-compensated control (Smith predictor)** →
  `SmithPredictorPlant`.
- **Networked/remote control stability** → `NetworkedControlSystem`
  (true Padé state).
- **Conveyor/web transport delay** → `ConveyorBeltTracking`.

## Identification notes

Delay systems are the hardest ID benchmarks — the Padé approximation
adds a *non-minimum-phase zero* at $s = +2/T_d$ (right-half-plane
zero), which limits achievable closed-loop bandwidth and is exactly
what delay-compensation schemes try to circumvent. Verify your ID
algorithm doesn't try to cancel the RHP zero.

## Caveats

- All three use *approximations* — `SmithPredictorPlant` is a
  first-order-lag collapse (not a true Padé), `NetworkedControlSystem`
  is first-order Padé only, `ConveyorBeltTracking` is a lag surrogate.
  None capture high-frequency delay ringing.
- `NetworkedControlSystem`'s Padé has a RHP zero — open-loop unstable
  inverse, expect peaking.
- `ConveyorBeltTracking` delay is $L/v$ with constant belt speed —
  variable-speed conveyors aren't modeled.
