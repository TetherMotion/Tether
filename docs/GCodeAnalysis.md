# G-code Analysis Tools

Tether ships **two** G-code analysis hierarchies. They operate at
different pipeline stages and answer different questions — pick by
whether you have raw G-code text or parsed planning segments.

| Directory | Input | Stage | Question it answers |
|---|---|---|---|
| `include/tether/analysis/` (`tether::analysis`) | `std::vector<std::string>` G-code lines | Pre-parse, text level | "Is this file safe/well-formed for the machine?" |
| `include/tether/gcode/analysis/` (`tether::gcode::analysis`) | `std::vector<GCode::PlanningSegment>` | Post-parse, geometry level | "How good is this toolpath?" |

`analysis/GcodeParseUtils.hpp` holds the shared line-level parsing
(strip comments, extract axis words, detect G0/G1/G2/G3) used by the
first group.

## `tether::analysis` — text-level machine checks

Class-based analyzers; each takes the raw G-code lines and returns a
result struct:

```cpp
#include "tether/analysis/ToolpathEfficiencyAnalyzer.hpp"
#include "tether/analysis/MachineLimitChecker.hpp"
#include "tether/analysis/CurvatureAnalyzer.hpp"

std::vector<std::string> lines = loadGcode("part.gcode");

auto eff  = Tether::Analysis::ToolpathEfficiencyAnalyzer{}.analyze(lines);
auto lim  = Tether::Analysis::MachineLimitChecker{}.analyze(lines);
auto curv = Tether::Analysis::CurvatureAnalyzer{}.analyze(lines);
```

| Analyzer | Result highlights |
|---|---|
| `AccelerationProfileAnalyzer` | Acceleration profile, accel-limited time estimate |
| `ArcAnalyzer` | Arc interpolation quality, arc-fitting candidates, arc length |
| `CoordinateSystemAnalyzer` | Work offsets, rotations, scaling, origins (G54–G59, WCS) |
| `CurvatureAnalyzer` | Per-point curvature categories (Straight→VerySharp), cornering speed, heatmap data |
| `MachineLimitChecker` | Axis travel / over-travel violations |
| `ModalStateAnalyzer` | Modal group transitions and state changes |
| `PathContinuityChecker` | Gaps, jumps, retracts, plunges, direction changes (typed `Event`s with severity) |
| `PathTopologyDetector` | Loops, self-intersections, overlaps, symmetry |
| `RetractionAnalyzer` | Retraction settings analysis/optimization hints |
| `ToolpathEfficiencyAnalyzer` | Path length, efficiency, air cutting, rapid travel |

`AnalysisExposer.hpp` registers all ten components as
`tether::io` signals so external clients (e.g. WebGCodeViewer) can read
results over the IO protocol without linking the analyzers.

## `tether::gcode::analysis` — segment-level quality analysis

Free functions over `GCode::PlanningSegment` (the output of
`PlanningSegmentBuilder::fromText`) returning a uniform `Section`
result:

```cpp
#include "tether/gcode/analysis/OverhangAnalyzer.hpp"
#include "tether/gcode/analysis/AnalysisTypes.hpp"

auto segments = GCode::PlanningSegmentBuilder::fromText(gcodeText);
auto section  = tether::gcode::analysis::analyzeOverhangs(segments);
// section.name / displayName / score / metrics / events / totals
```

`Section` (`AnalysisTypes.hpp`) carries `name`, `displayName`, a
`score`, `Metric`s, `Event`s (line number, type, severity, message,
metric value, JSON details), `totalEventCount` and `hasMoreEvents`.
`Options` controls detail: `detailLevel` = `"summary"` / `"standard"` /
`"full"`, `topEventLimit` caps reported events.

| Function | Detects / measures |
|---|---|
| `analyzeCncToolpath` | CNC toolpath, chip load, material-removal rate |
| `analyzeFirstLayer` | First-layer quality — adhesion, skirt/brim, setup |
| `analyzeOverhangs` | Overhangs, bridges, support usage |
| `analyzePatterns` | Recurring patterns — spirals, concentric contours, zigzags |
| `analyzeSelfIntersections` | Self-intersecting / crossing toolpaths |
| `analyzeStockCollision` | Stock, fixture and build-plate collisions/clearance |
| `analyzeThermalCooling` | Per-layer thermal and cooling-time budget |
| `analyzeThermalSimulation` | Basic thermal/warping simulation |
| `analyzeVolumetricFlow` | Volumetric flow rate, extrusion consistency |
| `analyzeZSeam` | Z-seam position and per-layer consistency |
| `GcodeDiffAnalyzer` | Line-by-line G-code diff (`GcodeDiffResult`) |

## Choosing between them

- **Pre-flight / machine safety** → `tether::analysis`
  (`MachineLimitChecker`, `PathContinuityChecker`,
  `CoordinateSystemAnalyzer`). Works on the file as text — no parser
  needed, tolerant of unusual dialects.
- **Print-quality review / slicer feedback** →
  `tether::gcode::analysis`. Needs `PlanningSegment`s, so it inherits
  the parser's semantics (modes, arcs, splines) and gives geometric
  answers the text layer cannot (overhang angle, self-intersection,
  volumetric flow).
- The two are complementary, not redundant: e.g. text-level
  `PathContinuityChecker` finds travel gaps; segment-level
  `SelfIntersectionAnalyzer` finds crossings the parser resolved.

## Caveats

- **Segment analyzers require parsed input.** Feed them
  `PlanningSegmentBuilder::fromText` output (see
  [G-code Interpreter Guide](gcode/GCodeInterpreterGuide.md)); do not pass raw
  lines.
- **Scores are heuristic.** `Section::score` and severity buckets are
  tuned for reporting, not certification — treat thresholds as
  guidance.
- **`detailLevel`/`topEventLimit` bound output size.** `"full"` on a
  large file produces large event lists; use `"standard"` for UI
  display.
- **`AnalysisExposer` is IO-protocol-facing** — it exposes results as
  signals; it does not run analysis itself.

## See also

- [G-code Interpreter Guide](gcode/GCodeInterpreterGuide.md) — parsing into
  `PlanningSegment`s
- [Certified G-code Export](GCodeExport.md) — the certified-geometry
  counterpart of these heuristic checks
- `tests/analysis/test_analysis.cpp`,
  `tests/gcode/test_gcode_analysis_coverage.cpp`
