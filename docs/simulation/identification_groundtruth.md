# Identification Ground Truth

Benchmark notes for `tests/identification/test_IdentificationGroundTruth.cpp`
(issue #45). Each scenario identifies a simulated plant whose parameters are
known exactly, then checks the estimate against ground truth. Bounds in the
tests are regression fences — they catch estimator breakage, not noise.

## Plant under test

`Simulation::MassSpringDamper` with m=1, k=10, c=1.0:

- `G(s) = 1 / (s^2 + s + 10)`
- `wn = sqrt(10) = 3.1623 rad/s`, `zeta = 0.1581`, DC gain `1/k = 0.1`

Excitation: PRBS force commands (±1.5 N, 0.2 s holds) through
`SimulationEngine` at dt = 5 ms.

## Findings

### Engine record semantics matter for identification

`SimulationEngine` uses sampled-data semantics (see `docs/Simulation.md`):
`record.outputs[k] = g(t_{k+1}, x_{k+1}, u_k)` where `u_k` is
`record.appliedInputs[k]` — the input applied during interval k→k+1. Relative
to the subspace-ID convention `(y_j = C x_j, x_{j+1} = A x_j + B u_j)` the
input sequence must be shifted **one sample forward**
(`u'_k = appliedInputs[k+1]`) before calling `identify()`. Getting this wrong
biases every estimator.

### StepResponseAnalyzer — good

Recovers gain (0.1), wn (3.16), zeta (0.158) within tight bounds from a
single 2 N step. This is the most reliable identifier for second-order
plants.

### Subspace identifiers (N4SID / MOESP / CVA) — usable, biased damping

All three produce valid order-2 discrete-time models. Measured on this plant:

- Natural frequency: recovered well (within ~15%).
- Damping ratio: **overestimated ~3x** (identified ζ ≈ 0.3–0.5 vs true 0.158).
  Lightly damped systems are hard for subspace methods without careful
  weighting/tuning.
- Free-run simulation diverges in phase over long horizons — do NOT use
  free-run NRMSE as the accuracy metric for oscillatory plants.

The tests therefore check the **frequency response** instead:
`G_id(e^{jωdt})` vs the true `G(jω)` at ω ∈ {0.5, 1, 2, 3} rad/s, requiring
magnitude ratio ∈ (0.5, 2) and phase error < 0.5 rad. This is
realization-invariant and robust to pole-placement differences.

### FrictionIdentifier — exact after sign convention

`FrictionIdentifier::predictFriction` returns friction **in the direction of
motion** (`mag · sign(v)`), while `FrictionParams::compute` returns the
opposing force. Negate one side before comparing. With that, Coulomb +
viscous parameters are recovered essentially exactly.

## Reproducing

```bash
cmake --build build --target tether_simulation_identification_tests -j8
./build/bin/tests/tether_simulation_identification_tests \
    --gtest_filter='IdentificationGroundTruth.*'
```
