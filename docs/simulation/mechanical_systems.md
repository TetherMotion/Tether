# Mechanical Systems

Mechanical systems are the default starting point for system-identification work in Tether because they expose clean force-to-motion dynamics, interpretable parameters, and controllable resonance. The most useful entry points are `MassSpringDamper` for a single dominant mode, `CoupledMassSpringDamper` for multi-mode translational coupling, and the suspension models when you want road-like disturbances and lightly damped poles.

## When To Use Them

- Use `MassSpringDamper` when you need a benchmark with analytically predictable natural frequency and damping ratio.
- Use `CoupledMassSpringDamper` or `VibrationIsolationPlatform` when you need more than one resonant mode in a compact model.
- Use `QuarterCarSuspension` or `HalfCarSuspension` when disturbance rejection matters more than clean modal interpretation.

## Identification Notes

These systems are usually well matched to ARX, OE, ETFE, and subspace identification because the output is dominated by a small number of modes. If you inject actuator saturation or Coulomb-like effects externally, the same plants also become useful Hammerstein-Wiener benchmarks.

## Tradeoffs

- Advantage: Parameters map directly to physical concepts like mass, stiffness, and damping.
- Advantage: Resonant frequencies are easy to predict and validate against estimated spectra.
- Disadvantage: Very stiff parameter choices can require smaller integration steps for repeatable results.
- Disadvantage: Highly idealized models may overstate achievable fit compared with friction-heavy real mechanisms.

## Serial-chain rigid-body plant

`include/tether/simulation/systems/mechanical/SerialChainRigidBodyPlant.hpp`
integrates the coupled joint-space dynamics of a `tether::kinematics::SerialChain`
with optional rotor/shaft reflected inertia, joint friction, gravity, actuation
limits, and rigid contact constraints.  It is intentionally vendor-neutral: it
contains no drive-object or application-specific control policy.

The plant uses semi-implicit Euler integration at a configurable physics rate.
Per-joint generalized actuator torque is limited symmetrically.  Contact
surfaces currently include half-space planes and spheres; the contact impulse
is mapped into joint space through the point Jacobian of the end effector or
intermediate link, so obstacles can act on the arm body rather than only on a
scalar output coordinate.  The intended use is drive-in-the-loop control
validation in downstream application repositories, not inverse dynamics
control inside Tether itself.

