/**
 * @file GcodeStatistics.hpp
 * @brief Efficient single-pass statistics computation for print G-code files,
 *        including optional timed-motion IR (TMIR) size estimation.
 *
 * The backend runs the production motion pipeline (Klipper-command filter →
 * parse → corner deviations → NURBS path → Pareto time-energy-optimal plan)
 * once and derives all statistics from the intermediate results, so a caller
 * gets file-level, geometry-level, plan-level, and IR-level numbers for the
 * cost of a single pipeline pass.
 *
 * The expensive stages (velocity planning, IR compilation) are optional and
 * can be skipped or budget-capped via `GcodeStatisticsOptions`.
 *
 * Layering note: the velocity planner is template/header-only; this component
 * therefore compiles its use inside `tether_export` without introducing a
 * link dependency on `tether_motion_planner` (which itself depends on
 * `tether_export`). Consumers that use non-template planner symbols must link
 * `tether_motion_planner` themselves.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace GCode {
struct PlanningSegment;
}

namespace GCodeExport {

// ============================================================================
// G-code preprocessing utilities (shared with benchmarks/tools)
// ============================================================================

/**
 * @brief Comment out lines the motion pipeline must not see.
 *
 * Mirrors the production pre-filter: Klipper extended commands
 * (`SET_EXTRUSION_GROUP`, `SAVE_GCODE_STATE`, ...) and value-less axis-word
 * lines (e.g. `M117` message payload words) are prefixed with `; [filtered] `
 * so the strict parser treats them as comments. Everything else passes
 * through byte-identical, line order preserved.
 */
std::string filterKlipperExtendedCommands(std::string_view gcode);

/**
 * @brief Stamp per-segment corner-entry velocity ratios in place.
 *
 * Uses `CornerAnalyzer` on consecutive segment pairs (production behaviour:
 * only when `blendTolerance > 0`, first segment gets 0).
 */
void computeCornerDeviationStamps(std::vector<GCode::PlanningSegment>& segments);

/**
 * @brief Compute mean extrusion ratio (E mm per path mm) over extruding
 *        moves. Must be called before computeExtruderSpeeds(), which
 *        repurposes the same per-segment storage.
 */
double averageExtrusionRatio(const std::vector<GCode::PlanningSegment>& segments);

/**
 * @brief Convert per-segment E deltas into average extruder speed [mm/s]
 *        in place (production conversion step).
 */
void computeExtruderSpeeds(std::vector<GCode::PlanningSegment>& segments);

// ============================================================================
// Statistics types
// ============================================================================

/** @brief Configuration of one statistics run. */
struct GcodeStatisticsOptions {
    // ---- parser ----
    /** @brief Maximum program size in bytes passed to the interpreter.
     *  The interpreter default (10 MB) rejects large production files;
     *  the backend raises this to 1 GiB. */
    std::size_t maxProgramBytes = (std::size_t{1} << 30);

    // ---- planner limits ----
    double maxVelocityMmS = 200.0;
    double maxAccelerationMmS2 = 2000.0;
    double maxJerkMmS3 = 20000.0;   /**< 0 disables jerk limiting. */

    /** @brief Geometric recompression tolerance [mm]; < 0 disables.
     *  Default 0.1 mm matches the production IR-compile default. */
    double recompressToleranceMm = 0.1;
    /** @brief Recompression worker threads; 0 = hardware concurrency. */
    std::size_t recompressThreads = 0;

    /** @brief Run the velocity-planning stage at all. When false, plan-
     *  and IR-level statistics stay empty and the run is fast. */
    bool planMotion = true;

    /** @brief Skip planning when the piece count exceeds this (memory/
     *  runtime guard, mirrors production behaviour). 0 = no cap. */
    std::size_t maxPiecesForPlanning = 0;

    /** @brief When > 0, truncate the segment list to a contiguous window
     *  of at most this many segments before path construction — the
     *  memory-feasibility escape hatch for million-move files, which the
     *  whole-file Pareto planner cannot hold in RAM. Statistics then
     *  describe the window; knot/byte *densities* remain representative
     *  for homogeneous prints and can be extrapolated. */
    std::size_t planningWindowSegments = 0;
    /** @brief Window start offset in segments (0 = print start). */
    std::size_t planningWindowStart = 0;

    // ---- TMIR estimation ----
    /** @brief Compile the timed-motion IR and measure its size. */
    bool estimateMotionIr = true;
    double irToleranceMm = 1e-3;
    double irVelocityToleranceMmS = 0.1;
    /** @brief Linear pressure-advance constant for the compensated-E
     *  comparison channel [s]. */
    double pressureAdvance = 0.045;

    /** @brief Optional progress callback invoked with the stage name
     *  before each expensive stage (parse, path, plan, ir). */
    std::function<void(const char* stage)> progress;
};

/** @brief Timing of one pipeline stage. */
struct GcodeStatisticsStage {
    std::string name;
    double seconds = 0.0;
    std::size_t items = 0;      /**< items produced (segments, pieces, knots), 0 = n/a */
};

/** @brief Per-channel TMIR statistics. */
struct GcodeStatisticsIrChannel {
    std::string name;
    bool extruder = false;
    bool pressureAdvanceCompensated = false;
    std::size_t knots = 0;
    double certifiedPositionDeviationMm = 0.0;
    double certifiedVelocityDeviationMmS = 0.0;
    bool hitMinStep = false;
};

/** @brief TMIR-level statistics. */
struct GcodeStatisticsIr {
    bool compiled = false;
    /** @brief Velocity discontinuities (unblended nonzero-speed corners)
     *  the knot streams were forced to break at. */
    std::size_t discontinuityBreaks = 0;
    std::vector<GcodeStatisticsIrChannel> channels;
    std::uint64_t totalKnots = 0;
    std::size_t encodedBytes = 0;       /**< binary TMIR encoding size */
    double compileSeconds = 0.0;
};

/** @brief Aggregate result of one statistics run. */
struct GcodeStatistics {
    // ---- file level ----
    std::size_t fileBytes = 0;
    std::size_t lineCount = 0;
    /** @brief Number of extruders detected in colon-separated matrix-style
     *  E values (`E0.1:0.1:0.2` → 3); 1 for single-E files, 0 if no E
     *  values occur at all. */
    std::size_t extruderCountDetected = 0;
    /** @brief Moves carrying colon-separated multi-extruder E values. */
    std::size_t multiExtruderMoves = 0;

    // ---- segment level ----
    /** @brief Segments in the full parsed program, before any planning
     *  window truncation (0 when parsing failed). Compare with
     *  `segments` to detect windowing. */
    std::size_t segmentsParsed = 0;
    std::size_t segments = 0;
    std::size_t extrudingMoves = 0;
    std::size_t travelMoves = 0;
    double extrudedFilamentMm = 0;      /**< sum of positive E deltas (E1 channel) */
    double averageExtrusionRatio = 0.0; /**< mm filament per mm path */

    // ---- path/plan level ----
    bool planComputed = false;
    std::string planSkipReason;
    std::size_t pathPieces = 0;
    double pathLengthMm = 0.0;
    double plannedDurationS = 0.0;

    // ---- IR level ----
    GcodeStatisticsIr ir;

    // ---- meta ----
    std::vector<GcodeStatisticsStage> stages;
    std::size_t peakRssBytes = 0;
    std::string error;                  /**< first fatal error, empty on success */
};

/**
 * @brief Compute statistics for one G-code program in a single pipeline pass.
 *
 * Never throws for input problems; fatal failures are reported in
 * `GcodeStatistics::error` with partial statistics filled in up to the
 * failing stage.
 *
 * @param gcodeText  Complete program text (need not be null-terminated).
 * @param options    Stage configuration.
 */
GcodeStatistics computeGcodeStatistics(std::string_view gcodeText,
                                       const GcodeStatisticsOptions& options = {});

} // namespace GCodeExport
