/**
 * @file gcode_compare_core.hpp
 * @brief Geometry/velocity comparison core for two G-code files
 *
 * @details
 * Compares a reference G-code program against a candidate (typically its
 * recompressed/optimized counterpart) **independently of their
 * segmentation**, and answers two questions with certified-style rigor:
 *
 * 1. **Geometry:** how far apart are the two toolpaths — worst case and in
 *    distribution? (Expect ≤ the compression tolerance for motion sections.)
 * 2. **Velocities:** how do commanded feed rates differ at corresponding
 *    positions? (Expect equality where feed semantics were preserved.)
 *
 * ### Why ordered traversal matching
 *
 * Exact Hausdorff distance is O(n·m). Both files describe the same print in
 * the same order (this tool does not support reordering), so an ordered
 * two-cursor matcher is O((n+m)·log) and exact enough: for each sample on the
 * reference path it advances a cursor on the candidate path to the local
 * distance minimum, then refines with a golden-section search. The guard
 * `maxLookaheadMm` bounds how far the cursor may run per step; when it
 * triggers repeatedly the files have diverged in order and the report says so
 * loudly.
 *
 * Arc-lengths differ between the files (compression changes lengths by up to
 * the tolerance) — the matcher handles that naturally because it matches by
 * position, not by fraction.
 *
 * ### Model
 *
 * Both files are parsed into `GCode::PlanningSegment`s and evaluated as a
 * `TraversalModel` of exact line/arc elements. Arc elements are NOT
 * tessellated: position evaluation uses exact arc math, so comparing a
 * tessellated reference against an exact-arc candidate reports only the
 * tessellation sagitta.
 */
#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace gcode_compare {

/**Comparison tunables (see the CLI documentation in gcode_compare.cpp). */
struct CompareOptions {
    double sampleStepMm = 0.05;        ///< arc-length step for traversal matching
    double geomTolMm = 0.02;           ///< PASS threshold for max deviation
    double feedRelTol = 0.001;         ///< PASS threshold for feed deviations
    double maxFeedMismatchFrac = 0.01; ///< allowed fraction of mismatching samples
    bool skipTravel = false;           ///< statistics on extruding moves only
    bool xyOnly = false;               ///< ignore Z in the geometric distance
    double maxLookaheadMm = 5.0;       ///< cursor advance guard per sample
};

/**One matched sample pair. */
struct Sample {
    double sRef = 0.0;   ///< arc length on the reference path
    double sCand = 0.0;  ///< arc length of the matched candidate position
    double xRef = 0.0, yRef = 0.0, zRef = 0.0;
    double xCand = 0.0, yCand = 0.0, zCand = 0.0;
    double distMm = 0.0; ///< |p_ref − p_cand|
    double feedRef = 0.0;
    double feedCand = 0.0;
    double relDiff = 0.0;
    bool extruding = false;
    std::size_t refLine = 0;   ///< source line of the reference element
    std::size_t candLine = 0;  ///< source line of the candidate element
};

/**A feed-rate mismatch entry (for the top-N table). */
struct Mismatch {
    double sRef = 0.0;
    double feedRef = 0.0;
    double feedCand = 0.0;
    double relDiff = 0.0;
    std::size_t refLine = 0;
    std::size_t candLine = 0;
};

/**Geometric comparison statistics. */
struct GeometryStats {
    std::size_t samples = 0;
    double max = 0.0, mean = 0.0, rms = 0.0, p95 = 0.0, p99 = 0.0;
    double maxAtS = 0.0;
    double maxX = 0.0, maxY = 0.0, maxZ = 0.0;
    std::size_t maxRefLine = 0, maxCandLine = 0;
};

/**Velocity comparison statistics. */
struct VelocityStats {
    std::size_t compared = 0;      ///< samples where both sides extrude
    double maxRelDiff = 0.0;
    double maxRelDiffAtS = 0.0;
    double feedRefAtMax = 0.0, feedCandAtMax = 0.0;
    std::size_t maxRefLine = 0, maxCandLine = 0;
    std::size_t mismatches = 0;
    double mismatchFrac = 0.0;
};
/**Full comparison result. */
struct CompareResult {
    GeometryStats geometry;
    VelocityStats velocity;
    double pathLengthRef = 0.0, pathLengthCand = 0.0, lengthRatio = 0.0;
    double extrusionRef = 0.0, extrusionCand = 0.0, extrusionDiff = 0.0;
    std::size_t elemsRef = 0, elemsCand = 0;
    std::size_t linesRef = 0, linesCand = 0;
    std::size_t lookaheadTriggered = 0;  ///< order-divergence indicator
    std::vector<Mismatch> topMismatches;
    std::vector<Sample> samples;         ///< kept for CSV output
    bool geometryOk = false;
    bool feedOk = false;
    bool pass = false;
    std::string referencePath;
    std::string candidatePath;
};

/**
 * @brief Compare two G-code programs given as text.
 *
 * @param refText       Reference program text.
 * @param candText      Candidate program text.
 * @param opts          Tunables.
 * @param errorOut      Optional: set to a message on parse failure.
 * @return Comparison result; `pass` is false and `geometry.samples == 0` when
 *         a file could not be parsed.
 */
CompareResult compare(const std::string& refText, const std::string& candText,
                      const CompareOptions& opts, std::string* errorOut = nullptr);

/**Render the fixed-order human/machine-readable report (plan §9.7). */
std::string formatReport(const CompareResult& result,
                         const CompareOptions& opts);

/**Write the per-sample CSV (`--csv`). Returns false on I/O error. */
bool writeCsv(const CompareResult& result, const std::string& path);

/**Write a minimal XY overlay SVG (`--svg`). Returns false on I/O error. */
bool writeSvg(const CompareResult& result, const std::string& path);

} // namespace gcode_compare
