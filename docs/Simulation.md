# Simulation Engine (`tether/simulation`)

`include/tether/simulation/` (namespace `Simulation`) is Tether's
general-purpose dynamical-systems simulator: ODE plants, pluggable
integrators, sensor/actuator non-idealities, optional feedback
controllers, and time-series recording — used for control development,
sysID benchmarks and hardware-free motion testing.

`AllSystems.hpp` is the master include for every built-in plant.

## Core model

A `DynamicalSystem` maps `(t, state, input)` → `(state derivative,
output)`, declaring `stateDim`/`inputDim`/`outputDim` plus name tables
(`stateNames()`/`inputNames()`/`outputNames()`). Quantities are SI
unless the derived class documents otherwise.

```cpp
#include "tether/simulation/AllSystems.hpp"

using namespace Simulation;

auto plant = std::make_shared<MassSpringDamper>();  // mechanical plant
```

`Integrators.hpp` provides the ODE stepper (`OdeFunction`,
`IntegratorStep` with `error_estimate`/`accepted`) — the engine picks
it from `SimConfig`.

## `SimulationEngine` — the runner

```cpp
SimulationEngine eng;
eng.setSystem(plant);
eng.setConfig(SimConfig{ /* dt, duration, integrator */ });
eng.setReference(StateVector{0.0});         // for closed-loop
en.setInput(StateVector{ /* constant input */ });  // open-loop
eng.setInitialState(StateVector{ /* t=0 state */ });

// Non-idealities, one config per channel:
eng.setSensorConfigs({ SensorConfig{ /* noise/bias/quantization */ } });
eng.setActuatorConfigs({ ActuatorConfig{ /* saturation/rate limit */ } });
eng.setExternalForce([](double t, const StateVector& x) {
    return StateVector{ /* disturbance */ };
});

SimulationRecord rec = eng.run();            // whole trajectory
// or step-wise:
eng.initialize();
while (!eng.isFinished()) {
    auto step = eng.step();                  // SimStepResult
    // eng.currentState() / eng.currentTime()
}
```

`SimulationRecord` carries `times`, `states` and `outputs` series.
`computeMetrics(record, ...)` produces `PerformanceMetrics`;
`computeBodePlot` supports frequency-domain analysis.

## Sensor & actuator models

`SensorActuatorModels.hpp` provides `NoiseGenerator` (seeded,
gaussian/uniform/etc. via `NoiseParams`) plus the sensor/actuator
config types the engine consumes — measurement noise, bias,
quantization on the sensing side; saturation and rate limits on the
actuation side. These are what turn an ideal plant into a realistic
test bench.

## Built-in plants (`systems/`)

~90 plants across domains, all header-organized
(`systems/<domain>/<Plant>.hpp`, umbrella headers per domain):

| Domain | Examples |
|---|---|
| `mechanical/` | `MassSpringDamper`, `CoupledMassSpringDamper`, `Pendulum` family, `InvertedPendulumCart`, `BallOnBeam`, `GantryCrane`, `HomingAxisSimulator`, `LinearMoveSimulator`, `VibrationIsolationPlatform` |
| `rotational/` | `DCMotorSpeed`, `DCMotorPosition`, `DiskDriveHead`, `FlexibleShaft`, `ControlMomentGyroscope` |
| `aerospace/` | Aircraft/UAV dynamics models |
| `thermal/` | Thermal plants (oven/heated-bed style) |
| `fluid/`, `electrical/`, `optical/`, `chemical/`, `biological/`, `chaotic/`, `delay/` | Domain benchmarks |

`drives/CascadedServoDriveEmulator.hpp` emulates a cascaded servo drive
(position→velocity→current loops) for closed-loop testing, and
`networks/CyclicFrameLink.hpp` models cyclic frame transport timing.

## Relation to the docs/simulation pages

`docs/simulation/*.md` (aerospace_systems, mechanical_systems,
thermal_systems, system_identification_benchmarks, …) are **per-plant
catalogs** aimed at system-identification work — when to use each
plant, which ID method fits, parameter interpretability. This page
covers the engine; those pages cover the plants.

## Caveats

- **Fixed-step ODE simulation** — stiff plants need small `dt`;
  `IntegratorStep::error_estimate`/`accepted` lets you monitor.
- **Noise is seeded but not deterministic across platforms** — set an
  explicit seed for reproducible runs.
- **Controllers are your code** — `setController` takes a
  `SimController`; Tether ships control algorithms under
  `include/tether/control/` ([Controller Guide](control/ControllerGuide.md)).
- **SysID orientation** — the plants were chosen to be identifiable;
  see `docs/simulation/system_identification_benchmarks.md` before
  using them for anything but benchmarks.

## See also

- `docs/simulation/` — per-domain plant catalogs
- [Control](control/ControllerGuide.md) — controllers for `setController`
- [Model Identification](ModelIdentification.md) — `tether::identification`, the consumer of these plants
- `examples/` — simulation-backed examples
