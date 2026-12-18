/**
 * @file GcodeIrCompiler.hpp
 * @brief Whole-file G-code → timed-motion IR (TMIR) compiler with windowed
 *        velocity planning.
 *
 * Million-move production files cannot be planned whole — the Pareto
 * solver's working set scales with piece count and overflows RAM. This
 * driver therefore cuts the segment stream into windows of bounded size,
 * plans each window independently, and emits one TMIR block per window.
 *
 * ## Window chaining contract
 *
 * - Windows tile the segment stream contiguously at piece boundaries, so
 *   the geometric path is continuous across seams by construction.
 * - Interior window boundaries are planned with matched start/end
 *   velocity (`boundaryVelocityMmS`, default 0). The planner requires
 *   zero acceleration/jerk at nonzero-velocity endpoints, so chaining is
 *   always dynamically consistent: velocity continuous, acceleration and
 *   jerk momentarily zero at the seam. With the default (0) windows are
 *   rest-to-rest — exact, at the cost of a brief stop at each seam.
 * - Because blocks are independent knot streams, a velocity *step* at a
 *   seam (direction change at nonzero speed) needs no special handling:
 *   the last knot of block N and the first knot of block N+1 are exact
 *   one-sided samples by construction.
 * - Extruder positions are cumulative across windows: the driver carries
 *   the consumed-filament offset forward and adds it into each window's
 *   extrusion channel before compilation, so all blocks share one global
 *   filament frame. Linear pressure advance composes consistently as
 *   long as the boundary velocities match (the PA position term PA·v is
 *   identical on both sides of the seam).
 *
 * ## Current limitations
 *
 * - Extrusion uses one uniform average ratio per window (see
 *   GcodeStatistics for the caveat); per-segment ratios and the
 *   colon-separated multi-extruder matrix syntax are not yet modeled.
 * - Non-motion G-code semantics (dwells, temperature waits) are not
 *   represented in the IR — that is the annotated-G-code layer's job.
 */
#pragma once

#include "tether/export/MotionIR.hpp"
#include "tether/export/MotionIRCompiler.hpp"

#include <cstddef>
#include <functional>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace GCodeExport {

/** @brief Configuration of one whole-file compile. */
struct GcodeIrCompileOptions {
    /** @brief Window size in segments. Windows bound planner memory;
     *  100k segments measured ≈ 2.6 GB peak RSS for dense scanline
     *  content. */
    std::size_t windowSegments = 100000;
    /** @brief Velocity matched at interior window boundaries [mm/s].
     *  0 (default) = rest-to-rest windows. Must not exceed the slowest
     *  natural junction speed at any seam or cornering constraints are
     *  violated — nonzero values are the caller's responsibility. */
    double boundaryVelocityMmS = 0.0;

    // ---- planner limits ----
    double maxVelocityMmS = 200.0;
    double maxAccelerationMmS2 = 2000.0;
    double maxJerkMmS3 = 20000.0;   /**< 0 disables jerk limiting. */

    /** @brief Geometric recompression tolerance [mm]; < 0 disables.
     *  Default 0.1 mm — the certified PathRecompressor pass that merges
     *  tessellated line runs into fitted arcs/splines (the same
     *  interpolation the export G-code example uses). */
    double recompressToleranceMm = 0.1;
    /** @brief Recompression worker threads; 0 = hardware concurrency. */
    std::size_t recompressThreads = 0;

    // ---- IR compilation ----
    IrCompilerOptions ir;
    /** @brief Linear pressure-advance constant for the compensated
     *  extruder channel [s]. */
    double pressureAdvance = 0.045;

    /** @brief Progress callback: invoked with a stage name and the
     *  window index before each window's plan stage. */
    std::function<void(const char* stage, std::size_t window,
                       std::size_t windowCount)> progress;
};

/** @brief Per-window compile statistics. */
struct GcodeIrWindowStats {
    std::size_t segments = 0;
    std::size_t pathPieces = 0;
    double durationS = 0.0;
    double planSeconds = 0.0;
    double irCompileSeconds = 0.0;
    std::size_t discontinuityBreaks = 0;
};

/** @brief Result of one whole-file compile. */
struct GcodeIrCompileResult {
    IrDocument document;
    std::vector<GcodeIrWindowStats> windows;
    double totalDurationS = 0.0;
    double totalExtrudedMm = 0.0;
    std::size_t peakRssBytes = 0;
    /** @brief First fatal error; empty on success. Partial output (all
     *  windows before the failure) remains in `document`. */
    std::string error;
};

/**
 * @brief Compile a complete G-code program into a TMIR document.
 *
 * Never throws for input/planning problems; failures are reported in
 * `GcodeIrCompileResult::error` with partial output preserved.
 *
 * @param gcodeText  Complete program text.
 * @param options    Compile configuration.
 */
GcodeIrCompileResult compileGcodeToIr(std::string_view gcodeText,
                                      const GcodeIrCompileOptions& options = {});

/**
 * @brief Emit annotated G-code for a compiled IR document.
 *
 * Motion moves are replaced by `TEXEC ID=<blockId>` references — one per
 * IR block (window), placed immediately before the first source line of
 * the window's segment range. Everything else is re-emitted verbatim
 * from the original text, in source order:
 *
 * - Non-motion lines preserved by the parser (fan/temperature, comments,
 *   Klipper `SET_*`/module commands, suppressed action commands such as
 *   `G28`) pass through untouched — Klipper executes them natively.
 * - **Pure-extruder moves** (`G1 E…` with no XYZ displacement) produce
 *   zero-length path segments whose E delta the uniform-ratio
 *   extrusion model does not represent; their lines are therefore
 *   re-emitted verbatim so Klipper performs the retract natively.
 *   Extruder-frame desync between blocks is a known limitation
 *   (executor-side E resync is future work).
 * - `G4` dwells are *not* re-emitted: they compile into dwell segments
 *   inside IR blocks, so the pause is already part of the plan.
 * - Modal/state words the parser consumes (`G90/G91`, `M82/M83`, `G92`,
 *   units/feed modes) are dropped — the IR is absolute and
 *   self-contained. Mid-print `G92` position resets are unsupported.
 *
 * Window boundaries never fall inside a source line: every motion line
 * yields at most one real segment (discontinuity bridges carry the
 * suppressing command's line and open the documented mid-print
 * action-command caveat above).
 *
 * @param gcodeText  The same program text that was compiled.
 * @param result     The compile result (block ids and per-window
 *                   segment counts define the TEXEC placement).
 * @return Annotated G-code text. Throws std::runtime_error if the
 *         re-parse disagrees with the compiled result.
 */
std::string annotateGcodeWithTexec(std::string_view gcodeText,
                                   const GcodeIrCompileResult& result);

} // namespace GCodeExport
