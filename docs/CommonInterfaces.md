# Common Motion Interfaces (`tether/common`)

`include/tether/common/` defines the abstract interfaces that decouple
Tether's motion stack: anything that *is* an axis implements `IAxis`,
anything that *commands* axes implements `IMotionController`, and
anything that *produces* setpoints implements `ISetpointSource`.
Concrete implementations (`Cia402MotionController`, Klipper motion
objects, simulation rigs, …) all sit behind these bases, so
application code written against the interfaces works unchanged
across EtherCAT drives, simulated axes, and test rigs.

Namespace: `tether::common`.

## The three interfaces

### `IAxis` — one controllable axis

```cpp
class IAxis {
public:
    using AxisId = uint32_t;

    virtual bool enable(uint32_t timeoutMs = 5000) = 0;
    virtual bool disable(uint32_t timeoutMs = 5000) = 0;
    virtual bool stop() = 0;
    virtual bool clearFault() = 0;

    virtual bool hasFault() const = 0;
    virtual bool isEnabled() const = 0;
    virtual bool isHomed() const = 0;

    virtual int32_t getActualPosition() const = 0;
    virtual int32_t getActualVelocity() const = 0;
    virtual int16_t getActualTorque() const = 0;

    virtual bool setTargetPosition(int32_t target,
                                   const MotionCommand& mode) = 0;
    virtual bool setTargetVelocity(int32_t target,
                                   const VelocityCommand& mode) = 0;
    virtual bool setTargetTorque(int16_t target,
                                 const TorqueCommand& mode) = 0;
    virtual bool home(const HomingCommand& cmd) = 0;

    virtual bool waitMotionComplete(uint32_t timeoutMs = 60000) = 0;
    virtual bool waitHomingComplete(uint32_t timeoutMs = 30000) = 0;

    virtual void setMotionLimits(const MotionLimits& limits) = 0;
    virtual MotionLimits getMotionLimits() const = 0;
    virtual void update(double dtSeconds) = 0;
};
```

Units are the implementation's own (typically encoder counts for
position, counts/s for velocity); `MotionLimits` carries the
per-axis caps. `update(dt)` is the cyclic tick — implementations feed
it from the realtime loop.

### `IMotionController` — a group of axes

```cpp
class IMotionController {
public:
    virtual bool enableAll(uint32_t timeoutMs = 5000) = 0;
    virtual bool disableAll(uint32_t timeoutMs = 5000) = 0;
    virtual void update(double dtSeconds) = 0;
};
```

Deliberately minimal — multi-axis coordination lives above this
layer (see `motion/MotionChain` docs), this interface only owns the
lifecycle and the cyclic pump for a set of axes.

### `ISetpointSource` — a trajectory generator

```cpp
class ISetpointSource {
public:
    virtual void start() = 0;
    virtual void stop() = 0;
    virtual void stopImmediate() { stop(); }   // graceful vs. hard stop

    virtual double update(double dt) = 0;      // advance, returns position
    virtual double getPosition() const = 0;
    virtual double getVelocity() const { return 0.0; }
    virtual double getAcceleration() const { return 0.0; }
    virtual bool isRunning() const = 0;
};
```

`MotionProfile` (below) is the canonical implementation: feed it a
start/end and limits, call `evaluate(t)` for the state at time `t`.

## Supporting types (`MotionTypes.hpp`, `MotionProfile.hpp`)

- `ProfileType` — `Linear`, `Trapezoidal`, `SCurve`, `Triangular`, …
- `MotionLimits` — velocity/acceleration(/jerk) caps for one axis.
- `MotionState` — `{position, velocity, acceleration, time}` sample.
- `MotionCommand`, `VelocityCommand`, `TorqueCommand`,
  `HomingCommand` — the mode-carrying structs `IAxis` setters take.
- `MotionProfile` — abstract base with `plan(start, end, limits)`,
  `evaluate(t)`, `getDuration()`; concrete profiles:
  `LinearProfile`, `TrapezoidalProfile`, `SCurveProfile`,
  `TriangularProfile`.

## `PendingSlot` — latest-wins command slot

`PendingSlot<T>` is a small single-slot mailbox for command handoff:
producer writes, consumer takes. Useful when a slow path (G-code
parser, UI) must hand setpoints to a fast cyclic consumer without
queueing stale commands — only the newest pending value survives.

```cpp
PendingSlot<VelocityCommand> slot;
slot.store(cmd);          // producer (any thread)
auto cmd = slot.take();   // consumer (cyclic thread)
```

Stats (`Stats` struct) count stores/takes/drops since construction
or `reset()`.

## `StageTimer` — stage latency measurement

```cpp
StageTimer st;              // starts counting at construction
double us = st.lap();       // µs since construction/last lap()
double total = st.elapsed();// µs since construction/reset()
```

`NowFn` is injectable so tests can drive a fake clock. Use it to
measure per-stage latency in the cyclic path — e.g. wrap PDO decode,
control update, and PDO encode.

## `WindowStats` — allocation-free rolling statistics

Fixed-capacity windowed min/max/mean over a sample stream — designed
for the cyclic path (no allocation after construction). Use it for
moving-average telemetry (following error, cycle jitter) without a
heap.

## How the pieces fit

```
G-code / UI  ──►  ISetpointSource (MotionProfile)  ──►  setpoints
                                                          │
IMotionController::update(dt)  ◄── realtime loop ──►  IAxis::setTarget*/update
        │                                              │
        └────────────►  EtherCAT PDOs / sim plant  ◄────┘
```

A `DS402MotionController` implements `IMotionController` over CiA402
drives; each drive axis implements `IAxis`; a `MotionProfile` (or
Klipper motion queue) implements `ISetpointSource`. Because the
interfaces are unit-agnostic (`double` setpoints, `int32` actuals),
the same supervisory code runs against hardware or
`SimRig`/`DS402Rig` ([Servo Magician](ServoMagician.md)).

## Caveats

- **Units are per-implementation.** `IAxis` returns raw counts;
  scaling to engineering units is the caller's job (`AxisScaling.hpp`
  in `motion/` helps).
- **`update(dt)` must be called at a steady rate.** It's the pump for
  trajectory tracking and drive state machines — call it from the
  cyclic loop, not a sporadic thread.
- **`stop()` vs `stopImmediate()`** on `ISetpointSource` differ per
  implementation — check the concrete class before relying on
  emergency-stop semantics.
- **`PendingSlot` is single-producer-friendly.** Multiple concurrent
  producers need external serialization.

## See also

- `include/tether/common/` — the headers themselves
- [Motion Architecture](motion/Architecture.md) — how the planner and
  chain layer above these interfaces
- [CiA Profiles & Drives](CiAProfiles.md) — `Cia402MotionController`
- [Servo Magician](ServoMagician.md) — rig implementations for testing
