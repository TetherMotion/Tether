# Recompressor — Remaining Work

> **Status of the original implementation plan: COMPLETE.**
> The rebuild of `PathRecompressor` into the multipass/parallel
> recompression library (kernel under `recompress/`, semantic layer in
> `PlanningSegmentConverter`, export-example integration) and the
> `gcode_compare` tool are implemented and validated:
>
> - `tether_motion_geometry_tests` — 139 passed
> - `tether_examples_tests` — 9 passed
> - `tether_export_tests` — 142 passed
> - `tether_motion_planner_curves_tests` — 36 passed
>
> Design decisions that deviated from the original plan (e.g.
> `PipelineConfig::hardBreakPieces` original-index semantics,
> `CircularArcFitter::minSweepRad`, the analytic collinear certificate,
> per-piece `pieceRanges` provenance) are documented in the doc comments
> of the respective headers. The compressor sliver-node fix
> (`kWitnessBoundaryEps` / `kNodeSpacingEps` in
> `src/export/GCodeOptimalCompressor.cpp`) is documented at the call
> sites.
>
> Measured recompression result on the reference file
> `/ram/kissen_punctperi2_20260814_132232.gcode` (69,387 segments):
> 49,068 pieces (48,147 lines, 853 exact rational arcs, 68 splines),
> certified deviation ≤ 0.02 mm, ~1.2 s with 8 threads.
>
> This document now lists only what is **not** finished.

---

## 1. BLOCKER — export compressor fails/scales badly on the reference file

The recompression stage itself is fast and certified, but the downstream
`GCodeOptimalCompressor` cannot process the recompressed kissen path.
Both observed failure modes:

1. `continuous enrichment exceeded continuousMaxInsertedNodes and no
   strict piece/semantic-node solution exists` — after 27 min with
   `--max-nodes 2000000`, 6 min with `--primitives lines`.
2. `no feasible primitive chain in group
   [1466256.845121, 1479850.276039]` — strict mode, after ~35 min.

Runtimes of 6–35 minutes are unacceptable even where the export
eventually succeeds, so this is two problems: **correctness/feasibility**
and **performance**.

### What needs to be done

1. **Build a minimal reproducer.** Extract the piece range covering arc
   positions `[1466256.845121, 1479850.276039]` (plus one semantic group
   of context on each side) from the converted/recompressed kissen path
   and reproduce the infeasible-chain failure in a unit test of
   `tether_export_tests`. A standalone probe binary that dumps the
   converted path may be needed first.
2. **Diagnose the infeasibility root cause.** Candidates, in order of
   likelihood:
   - continuous enrichment inserting nodes whose required velocity
     constraints make the strict piece/vertex-optimal DP infeasible
     (the fallback path then also fails because the sliver-node fix
     removed nodes the fallback depended on);
   - long B-spline/arc pieces interacting badly with the per-group
     dynamic program (state explosion hitting the node cap rather than
     true infeasibility);
   - semantic grouping producing oversized groups (check group sizes
     and the per-group node budget).
3. **Fix and cover with regression tests** in `tether_export_tests`.
   Do not relax the emitter's zero-extrusion-rounding guard
   (`GCodeEmitterTest.RejectsNonzeroEDeltaThatRoundsToZero` encodes that
   policy) — fix node/primitive generation upstream.
4. **Profile compressor performance** on the full file. 49k pieces must
   not take tens of minutes. Measure where time goes (enrichment
   sampling, per-group DP, witness evaluation) and reduce complexity or
   constant factors. Target: full export of the kissen file in minutes,
   not tens of minutes.
5. Compare configurations while diagnosing: `--no-recompress`,
   recompression with `useArcFitting=false` (converter option), larger
   recompression tolerance, `--primitives lines`. This isolates whether
   arcs/splines specifically trigger the failure.

### Acceptance

`gcode_motion_export` completes on
`/ram/kissen_punctperi2_20260814_132232.gcode` with default settings
(recompression on) and produces `kissen_out.gcode` without error.

---

## 2. End-to-end benchmark (final acceptance step — blocked by §1)

Once §1 is fixed, run:

```
build/bin/gcode_motion_export /ram/kissen_punctperi2_20260814_132232.gcode \
    -o /tmp/kissen_out.gcode --report /tmp/kissen_report.txt --recompress
build/bin/gcode_compare /ram/kissen_punctperi2_20260814_132232.gcode \
    /tmp/kissen_out.gcode --report /tmp/kissen_compare.txt --geom-tol 0.02
```

Record in the commit message: wall-clock per pipeline stage (parse,
convert+recompress, velocity plan, compress, emit), input/output piece
counts, memory peak, `gcode_compare` verdict and max deviation — both
with and without `--no-recompress`.

Success criteria:

- compare verdict PASS on geometry (max deviation ≤ 0.02 mm),
- extrusion totals match ~exactly (provenance gate),
- compression emits exact arcs for the circular features,
- velocity section interpreted per the note below.

**Velocity-verdict caveat:** the exporter emits planner-derived feeds,
not source feeds, so the velocity section of `gcode_compare` is expected
to differ by design on planned exports. Use `geometry.max`, the
extrusion totals, and the path-length ratio as the hard gates; relax
`--max-feed-mismatch-frac` for the velocity section. Open decision:
whether `gcode_compare` needs a mode where candidate velocities *lower*
than the reference count as acceptable (machine-limited) rather than
mismatches, or whether the export should optionally preserve commanded
feed caps. Decide with the user before treating velocity FAILs on
planned exports as defects.

---

## 3. Future extensions (explicit non-goals of the finished work)

Not started, documented here so they are not lost. None of these are
required for §1/§2.

1. **Helical arc fitting** — Z-ramped arcs currently decline in
   `CircularArcFitter` (planar check) and fall through to B-splines.
   The converter can already represent helices (`liftArcToHelix`), so
   the missing piece is only the fitter.
2. **Biarc / C1-continuous fitting** — additional `ISpanFitter`
   implementations; the chain interface is designed for this.
3. **Intra-span parallelism** — parallelism inside one span (e.g.
   certifier sampling). Currently only span-level parallelism exists,
   which suffices when spans are numerous.
4. **Persistent thread pool** — the executor creates threads per run.
5. **Reordering / move optimization** — the pipeline is order-preserving
   by design.
6. **Spatial-hash alignment in `gcode_compare`** — the ordered
   two-cursor matcher assumes near-monotone correspondence; it warns on
   reordering but does not match reordered sequences.
