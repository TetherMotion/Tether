# Certified G-code Export (`tether_export`)

`include/tether/export/` (namespace `GCodeExport`) turns a Tether
`MotionPlan` — or a raw `PiecewiseNurbsPath` — into a **certified**,
count-optimized G-code program: every emitted line/arc carries an
analytical proof that it stays within a declared geometric tolerance of
the source path. The compiled `tether_export` library deliberately has
**no dependency on `tether_motion_planner`** — the planner-facing
adapter is header-only.

## Pipeline

```
MotionPlan / PiecewiseNurbsPath
        │
        ▼
GCodeOptimalCompressor::compress()        certified line/arc fitting
        │   (GCodeDeviationCertifier — exact Bernstein algebra,
        │    never dense sampling)
        ▼
ExportProgram  (backend-neutral primitive IR + dwells/aux events)
        │
        ├── FeedMapper::assignFeeds()     per-primitive feeds from profile
        ├── assignAuxiliaryValues()       E-axis etc. via AuxChannelProvider
        ▼
GCodeEmitter::emit()                      dialect text (Klipper / RS274Tether)
        │
        ▼   + ExecutionModel estimate (Klipper SCV / exact-stop)
   .gcode file + JSON report + SVG overlay
```

## Quick start: MotionPlan → G-code

```cpp
#include <tether/export/MotionPlanGCodeExport.hpp>
#include <tether/export/GCodeEmitter.hpp>
#include <tether/export/GCodeExecutionModel.hpp>

GCodeExport::MotionPlanExportOptions opts;
opts.compression.toleranceMm = 0.02;          // certified bound, mm
opts.compression.primitiveSet =
    GCodeExport::PrimitiveSet::LinesAndArcs;   // or LinesOnly
opts.compression.optimalityMode =
    GCodeExport::OptimalityMode::PieceVertexOptimal; // or FastGreedyContinuous
opts.includeNominalExtrusion = true;
opts.auxProvider = &myAuxChannels;            // optional, see below

auto result = GCodeExport::exportMotionPlanGeometry(plan, opts, metadata);
if (result.error.code != GCodeExport::ExportErrorCode::None) {
    // result.error.message — e.g. ProfileMismatch, DiscontinuousPath
}

GCodeExport::EmitterOptions eo;
eo.dialect = GCodeExport::GCodeDialect::Klipper;   // or RS274Tether
auto emitted = GCodeExport::GCodeEmitter(eo).emit(result.program);
std::ofstream("out.gcode") << emitted.text;
```

`exportMotionPlanGeometry` is the only header that includes planner
types — instantiate it only in targets linking both `tether_export` and
`tether_motion_planner`. `metadata` (`ExportInputMetadata`) carries
dwell/aux/command ordering so non-spatial events survive compression
verbatim.

## The pieces

| Header | Role |
|---|---|
| `GCodeCompressionTypes.hpp` | Front-door types: `CompressionOptions`, `CompressionStats`, `ExportError(Code)`, enums (`PrimitiveKind`, `PrimitiveSet`, `OptimalityMode`, `FeedPolicy`, `MotionRole`) |
| `GCodeOptimalCompressor.hpp` | `compress(geometry, metadata)` → `CompressionResult{program, stats, error}` |
| `GCodePrimitiveFitter.hpp` | Deterministic line/arc candidate fitting; the certifier is authoritative — a fit miss is never an infeasibility proof |
| `GCodeDeviationCertifier.hpp` | Exact Bernstein-polynomial + certified root isolation bounding symmetric Hausdorff deviation — **no sampling anywhere** |
| `GCodePathInterval.hpp` | Non-owning arc-length interval view over `PiecewiseNurbsPath` (boundary pieces trimmed lazily; the path must outlive the view) |
| `GCodePrimitive.hpp` | Backend-neutral `ExportProgram` IR: spatial primitives + zero-length events (dwells, aux moves) |
| `GCodeFeedMapper.hpp` | `FeedMapper` assigns per-primitive feeds from an `ArcLengthProfileView` (`FeedPolicy`: `TimeAverage`/`ConservativeMinimum`/`Endcap`); `AuxChannelProvider` supplies cumulative E-values |
| `GCodeEmitter.hpp` | `ExportProgram` → text. `GCodeDialect::Klipper` or `RS274Tether` |
| `GCodeExecutionModel.hpp` | Execution-time estimates: `KlipperSquareCornerVelocityModel`, `ExactStopModel` — reporting/tie-breaking only, never part of the tolerance budget |
| `MotionPlanGCodeExport.hpp` | Planner adapter described above |
| `TrajectoryAnalyzer.hpp` | Trajectory statistics for reports |
| `SVGExporter.hpp` / `CSVExporter.hpp` | Visualization/export helpers (see `examples/g64_demo_export.cpp`) |

## Options that matter

`CompressionOptions` (selected fields):

| Field | Default | Meaning |
|---|---|---|
| `toleranceMm` | `0.02` | End-to-end spatial tolerance; the certifier reserves `textEmissionMarginMm` for fixed-precision quantization |
| `primitiveSet` | `LinesAndArcs` | `LinesOnly` skips arc fitting entirely |
| `optimalityMode` | `PieceVertexOptimal` | Count-optimal strict mode vs. `FastGreedyContinuous` (iterative, `continuousMaxIterations`, `continuousMaxInsertedNodes`) |
| `maxNodes` / `maxCandidateEvaluations` | 100k / 20M | Resource caps — hitting them is an **error**, not silent truncation |
| `maxArcSweepRad`, `allowFullCircle`, `maxArcRadiusMm` | 2π, true, 1e6 | Arc family bounds (planar coordinate-plane arcs in v1) |
| `errorAxes` | all true | Restrict certification to a subset of XYZ |
| `useExecutionTieBreak` + `executionConfig` | off | Optional Stage-B tie-break using a shape-only Klipper SCV estimate |

`CompressionStats` reports `inputPieces`/`inputNodes`,
`outputLines`/`outputArcs`/`outputMotionBlocks`/`outputAuxEvents`,
`maxCertifiedDeviationMm` (the actual worst-case bound achieved),
`compressionRatio`, timings, and
`exactOptimalWithinDeclaredModel` + `optimalityExplanation`.

## Dialects and emission

`GCodeEmitter` serializes the backend-neutral IR — it never does
fitting or tolerance logic. `EmitterOptions` controls coordinate/feed/
extrusion precision (9 decimals ≈ nm resolution, below the certificate
safety margin), modal-word minimization, initial positioning move,
absolute vs. incremental extrusion, and arc sweep limits.

- `GCodeDialect::Klipper` — Klipper-flavored output.
- `GCodeDialect::RS274Tether` — Tether's RS274-like subset that
  round-trips through Tether's own interpreter. **Not** fully
  LinuxCNC-compatible: dwells emit as `G4 S<seconds>` (LinuxCNC defines
  `G4 P` only), and the dialect is geometry-only — programs with
  auxiliary E channels are rejected.

## Caveats

- **Certified ≠ sampled.** The deviation bound is analytical; trust
  `stats.maxCertifiedDeviationMm` over intuition, but remember it bounds
  *geometry only* — timing/feed fidelity is a separate concern handled
  by `FeedMapper` and the execution models.
- **The Klipper SCV execution model is approximate.** It does not
  simulate Klipper's look-ahead queue or minimum-cruise-ratio
  propagation; junction speeds near full cruise may be optimistic
  (reports must state `min_cruise_ratio_modeled: false`).
- **Aux channels need a provider.** Without `auxProvider`, extrusion
  values are nominal/absent; `includeNominalExtrusion=false` makes it a
  geometry-only export.
- **`PathIntervalView` is non-owning** — the source path must outlive
  every certificate and fit using it.
- **Arcs are planar coordinate-plane only** in v1 (XY/XZ/YZ); arbitrary
  3D arcs are outside the certified family.
- **Resource limits are hard errors** in strict mode — raise
  `maxNodes`/`maxCandidateEvaluations` for huge paths rather than
  expecting graceful degradation.

## Examples

- `examples/gcode_motion_export.cpp` — the full pipeline: parse →
  NURBS path → Pareto profile → certified export → emit + JSON report +
  SVG overlay. Flags select tolerance, primitive set, optimality mode,
  dialect, execution model.
- `examples/gcode_path_compare.cpp`, `gcode_generation.cpp` — related
  path/export utilities.
- `examples/g64_demo_export.cpp` — `SVGExporter`/`TrajectoryAnalyzer`
  usage without the planner.
- `GCODE-EXPORT-PLAN.md` (repo root) — the design document this
  implements.

## See also

- [Motion](motion/Architecture.md) — `MotionPlan`, planners, profiles
- [G-code Interpreter Guide](gcode/GCodeInterpreterGuide.md) — the
  consuming side of exported files
- [Geometry Recompression](../AGENTS.md) — `PathRecompressor`, the
  in-planner cousin of this exporter
