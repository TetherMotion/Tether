# Thermocouple Conversion

Tether provides two inverse conversion methods for ITS-90 thermocouples
(types B, E, J, K, N, R, S, T) plus the exact forward reference. This
guide explains when to use which.

## Overview

| method | function | accuracy | cost per call | arithmetic |
|---|---|---|---|---|
| forward | `thermocoupleEmfMv(type, t)` | exact reference (1e-9 mV) | ~10–20 flops | double |
| inverse, NIST | `thermocoupleTempC(type, e)` | ≤ 0.054 °C | ~10 flops | double |
| inverse, fast spline | `thermocoupleTempSplineC<Real>(type, e)` | **≤ 1e-3 °C certified in float32** (≤ 3e-4 in float64) | ~15–35 flops, no iteration | **float32 or float64** |

All functions are header-only in
`include/tether/control/thermal/`, return quiet NaN on out-of-range
input, and cover the full forward temperature range of each type
(cryogenic end included; type B starts above its non-monotone emf dip,
see below).

## Which one should I use?

- **`thermocoupleTempSplineC` (recommended default)** — strictly more
  accurate than the NIST inverse polynomials (1e-3 °C vs 0.05 °C) while
  being cheaper per call and, uniquely, certified in **single
  precision**. Use it everywhere unless you have a reason not to.
- **`thermocoupleTempC` (NIST inverse)** — keep for bit-exact
  compatibility with systems that already use the NIST Monograph 175
  inverse tables, or as a cross-check. Its ~0.05 °C deviation is the
  documented approximation error of the NIST inverse polynomials
  themselves, not an implementation defect.
- **`thermocoupleEmfMv`** — the forward reference, exact. Needed for
  cold-junction compensation in either case.

## Cold-junction compensation

Thermocouple inverse functions expect the emf referenced to 0 °C. With
a measured cold-junction temperature `tCj` (e.g. from an RTD or
internal sensor), compensate exactly — no linearization approximation:

```cpp
double eMeas = adcMillivolts();                       // measured at terminal
double eCj   = thermocoupleEmfMv(type, tCj);          // forward, exact
double e     = eMeas + eCj;                           // referenced to 0 °C
double t     = thermocoupleTempSplineC(type, e);      // inverse
```

## float32 / MCU usage

The spline inverse was designed for single-precision MCUs from the
start:

```cpp
float e = adcMillivoltsF32() + thermocoupleEmfMv(type, (double)tCj);
float t = thermocoupleTempSplineC<float>(type, e);
```

Design properties that make this safe:

- segment-local normalized coordinate `x ∈ [-1,1]` computed with one
  multiply-add (`x = z·k1 + k0`, precomputed constants, **no division
  at runtime**);
- output normalized to `y ∈ [-1,1]` per segment and reconstructed with
  one FMA (`t = tmid + tscale·y`), so every coefficient is O(1) and
  Horner accumulation never leaves the single-precision sweet spot;
- element coverage scanned linearly (2–4 elements per type, a handful
  of comparisons);
- at most one `sqrtf` per call.

Certified worst-case errors of the complete float32 pipeline
(generator-verified on dense sweeps, see the header of
`ThermocoupleSplineTables.hpp`):

| type | elements | coefficients | float64 max err | float32 max err |
|---|---|---|---|---|
| B | 2 | 20 | 4.1e-5 °C | 3.8e-4 °C |
| E | 4 | 37 | 3.0e-4 °C | 6.4e-4 °C |
| J | 3 | 31 | 3.0e-4 °C | 4.3e-4 °C |
| K | 4 | 49 | 3.0e-4 °C | 6.4e-4 °C |
| N | 3 | 33 | 2.9e-4 °C | 9.6e-4 °C |
| R | 3 | 26 | 2.1e-4 °C | 4.5e-4 °C |
| S | 3 | 25 | 2.2e-4 °C | 4.9e-4 °C |
| T | 3 | 39 | 3.0e-4 °C | 5.0e-4 °C |

The two worst corners (N, T at the cryogenic end) are dominated by
**input quantization**, not approximation error: at −270 °C the Seebeck
coefficient is ~3e-4–1e-3 mV/°C, so a single float32 ulp of the emf
input (~5e-7 mV) is already several 1e-4 °C of temperature. No float32
algorithm can do better there — and no measurement at that temperature
with these types is physically meaningful at millikelvin anyway.

## Type B caveat

Type B emf is non-monotone near 0 °C: it dips to −0.0026 mV at 21 °C
and crosses zero again at 42.1 °C. Below ~42 °C the inverse is
physically ambiguous (two temperatures can share one emf), so no
inverse covers it — neither NIST's nor the spline. Out-of-range emf
yields NaN.

## Regenerating the tables

The spline tables are generated, not hand-written:

```bash
python3 tools/control/fit_tc_spline.py
```

The script parses the ITS-90 forward coefficients out of
`Thermocouple.hpp`, computes the fold singularities (real zeros of the
cold-piece derivative polynomials) that define the sqrt-element
coordinates, runs the greedy mixed-family spline fit, verifies the
complete float32 evaluation pipeline against the forward reference on
dense sweeps, and rewrites
`include/tether/control/thermal/ThermocoupleSplineTables.hpp`. Requires
numpy; runs a few minutes. The certification tests live in
`tests/control/ThermocoupleSplineTests.cpp`.
