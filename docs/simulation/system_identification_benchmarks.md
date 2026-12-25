# System Identification Benchmarks

This note maps the simulation library to the identification stack
(`tether::identification`) so tests and experiments can pick the right
plant quickly. For the governing equations of each plant see the
per-domain pages: [mechanical](mechanical_systems.md),
[rotational](rotational_systems.md), [aerospace](aerospace_systems.md),
[thermal](thermal_systems.md), [fluid](fluid_systems.md),
[electrical](electrical_systems.md), [optical](optical_systems.md),
[chemical](chemical_systems.md), [biological](biological_systems.md),
[chaotic](chaotic_systems.md), [delay](delay_systems.md).

## Fast Choices

| Plant | Best for |
|---|---|
| `MassSpringDamper` | Default for ARX, OE, ETFE, resonance checks — clean second-order, analytically predictable |
| `CoupledMassSpringDamper` / `VibrationIsolationPlatform` | Multi-mode MIMO-ish mechanical ID |
| `FlexibleShaft` | Coupled-mode rotational ID, torsional resonance |
| `DCMotorSpeed` / `DCMotorPosition` | Two-time-scale OE / Box-Jenkins ID |
| `DuffingOscillator` | Nonlinear spectral tests — dominant forced peak survives |
| `CSTR` | Nonlinear process ID around an operating point (Arrhenius gain) |
| `pHNeutralization` | Wiener/Hammerstein ID — linear mixing + static titration curve |
| `SingleTankLevel` / `CoupledTwoTank` | Square-root outflow nonlinearity, level control |
| `FourTankSystem` | MIMO ID, nonminimum-phase ($\gamma > 0.5$) |
| `SingleZoneOven` / `MultiZoneOven` | Low-order thermal ARX, physically interpretable $C, R, \eta$ |
| `BuckConverter` / `BoostConverter` / `BuckBoostConverter` | LPV-SS ID on the duty-cycle bilinear term |
| `PowerGridFrequency` | Slow well-damped multi-pole ARX (identifiability ratios) |
| `PhaseLockLoop` | Nonlinear phase-tracking ID |
| `LorenzSystem` / `RosslerSystem` / `ChuaCircuit` | Chaos benchmarks — statistical/ensemble, not trajectory |
| `SmithPredictorPlant` / `NetworkedControlSystem` | Delay ID — Padé RHP zero is the trap |

## Disturbance Patterns Covered By The Integration Tests

- Additive white measurement noise (`NoiseType::White`).
- Colored measurement noise (`Brown`, `Purple`, `Grey`).
- Periodic/GSM contamination (`PeriodicGSM`, multi-tone sinusoids
  inside the chaotic/optical plants).
- Input-side process disturbance via `setExternalForce`.
- Constant sensor bias (`SensorConfig` offset).
- Actuator saturation / dead zone / backlash / rate limit as
  Hammerstein input nonlinearities (`ActuatorConfig`).
- Sensor delay, quantization, sample-hold (`SensorConfig`).

## Practical Guidance

- Use **mechanical and rotational** plants when you need short
  experiments and crisp spectral assertions — parameters map directly
  to physical mass/stiffness/damping.
- Use **thermal and single-tank fluid** plants when you want slow,
  clean, physically interpretable time constants.
- Use **chemical** plants when disturbance interpretation matters
  more than raw fit percentage — `pHNeutralization` for Wiener,
  `CSTR` for operating-point sensitivity.
- Use **electrical converters** for LPV / gain-scheduled ID.
- Use **chaotic** plants when the question is whether ID preserves
  dominant peaks or regime changes under strong nonlinearity — but
  only statistically, never trajectory-wise.
- Use **delay** plants to verify delay-compensation schemes — the
  Padé RHP zero limits achievable bandwidth.
