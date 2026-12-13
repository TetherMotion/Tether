# Recompressor — Remaining Work

> **Status of the original implementation plan: COMPLETE.**
> Recompression kernel (`recompress/`), semantic layer, export
> integration, `gcode_compare`, and the export-compressor fixes are all
> implemented and validated. Design decisions are documented in the doc
> comments of the respective headers.

## Validated end-to-end result (kissen reference file, tolerance 0.1 mm)

`/tmp/kissen_backup.gcode` (copy of
`/ram/kissen_punctperi2_20260814_132232.gcode`, 69,387 segments):

| Stage | Time | Result |
|---|---|---|
| parse + convert + recompress | ~1.3 s | 39,828 pieces (37,799 lines, 2,029 exact rational arcs) |
| velocity plan (Pareto) | ~27 s | see §1 below |
| compress | ~1.4 s | 38,110 blocks (35,147 lines, 2,963 arcs) |
| feeds + aux + emit | ~0.1 s | |
| **total** | **~29 s** | certified deviation ≤ 0.0999 mm |

Before the fixes the export was infeasible (compressor failure after
6–35 min). Exact independent measurement (spatial-grid point-to-curve,
arcs densified) in the densest weave window: **max deviation 0.092 mm** —
the certificate is honest. Extrusion totals and path length match the
source exactly.

### Geometric floor — why ~39k pieces is near-optimal for this file

A piece-count reduction to ~1k is geometrically impossible for this
toolpath at any reasonable tolerance (verified by measurement, not
estimation):

- **12,929 pure-Z pieces** are the `; perimeter puncture` down/up pairs
  (~0.4 mm vertical, 12,926 of them sub-mm) — functional features that
  cannot be merged away geometrically.
- **~21k scanline legs + connectors**: the diagonal crosshatch infill is
  long straight legs joined at sharp corners; every corner is a hard
  break for line/arc primitives.
- The remaining few thousand are weave connectors and exact arcs.

Floor ≈ 36–38k pieces; the pipeline produces 39.8k — within ~5–10% of
the structural optimum. Tolerance is *not* the lever (0.02→0.10 mm only
moves 49k→39.8k because the arcs were already exact). Truly reducing
the count further requires changing the upstream mx_path toolpath
(puncture strategy, scanline connector rounding), not the fitting.

## What is not finished

### 1. Velocity planner cost on dense stamped paths (structural)

`ParetoTimeEnergyOptimalVelocityPlanner::computeProfile` dominates the
export (~27 s of ~29 s). Measured anatomy (730-piece window, before
the derivative-allocation fix):

- 15.2M `derivative()` evaluations, of which **95% come from
  Gauss–Legendre quadrature** inside `arcLengthTo`/`invertLength` —
  the arc-length inversion on curved pieces, driven by velocity-limit
  queries (envelope analysis, WALL-arc duration quadrature in the WSS,
  level-set scans): ~320 inversions per piece.
- Splitting at binding corner velocities creates ~20–30k independent
  sub-path solves on scanline/connector geometry, each with fixed
  setup cost.

Already done: allocation-free `homogeneousDerivatives`/`evaluateHomogeneous`
(stack storage for degree ≤ 10) — ~2× on the mini benchmark;
binary-search WSS arc lookup (below).

Honest remaining levers, in order of leverage:

1. **Closed-form arc length/inversion for exact circular arc pieces.**
   The recompressed degree-2 rational pieces *are* circular arcs;
   detecting that structure exactly (single-span, 3 CPs, circular
   weights/geometry) replaces all quadrature with `s = r·θ(u)` closed
   forms. Exact, not approximate — but needs careful validation.
2. **Parallel `solveSplit`** — the per-piece solves are independent
   (own trimmed path copies). Needs a thread-safety audit of the lazy
   mutable LUT/length caches in `NurbsCurve` first.
3. Reducing evaluation count algorithmically (cache-aware evaluation,
   interpolation-grade inversion) — accuracy-critical, benchmark first.

### 2. Velocity-verdict interpretation in `gcode_compare` (open decision)

The exporter emits planner-derived feeds, not source feeds — the
velocity section of `gcode_compare` differs *by design* on planned
exports (100% "mismatch" vs the constant F14400 source). Hard gates
are `geometry.max`, extrusion totals, and the path-length ratio.
Open decision for the user: should `gcode_compare` treat candidate
velocities *lower* than reference as acceptable (machine-limited), or
should the export optionally preserve commanded feed caps?

### 3. `gcode_compare` matcher limitation in weave regions (documented)

The ordered two-cursor matcher assumes near-monotone correspondence.
Weave/puncture geometry (path reverses back and forth) defeats monotone
matching: it reported max 0.174 mm where exact measurement gives
0.092 mm. The phantom excess is a matcher artifact, not a certificate
violation — verify geometrically dense regions with the exact method
before treating compare-FAILs there as defects. A spatial-hash matcher
(future extension, §4.6) would fix this.

### 4. Future extensions (explicit non-goals)

1. **Helical arc fitting** — Z-ramped arcs decline in `CircularArcFitter`
   (planar check); the converter can represent helices
   (`liftArcToHelix`), only the fitter is missing.
2. **Biarc / C1-continuous fitting** — additional `ISpanFitter`
   implementations; the chain interface is designed for this.
3. **Intra-span parallelism** — currently span-level only.
4. **Persistent thread pool** — the executor creates threads per run.
5. **Reordering / move optimization** — order-preserving by design.
6. **Spatial-hash alignment in `gcode_compare`** — see §3.
7. **Fast-mode arc quality on raw tessellated input** — fast mode skips
   the §8.4.3 branch-and-bound second chance (dominant cost, useless on
   recompressed input whose arcs are already exact). Measured on raw
   kissen head: fast 1,106 blocks (117 arcs) in 0.11 s vs strict
   1,112 blocks (166 arcs) in 9.85 s — acceptable quality at 90× speed.
   `enableArcSecondChanceInFastMode` re-enables the full gate.
