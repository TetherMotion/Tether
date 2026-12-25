/**
 * @file RunMetrics.hpp
 * @brief Series-level metrics primitives for servo test runs.
 *
 * Servo Magician (ServoMagigianPlan §2.0/§2.7): generic, allocation-light
 * math over recorded series — reusable by LiveTune and by the servo
 * executor's seal-time metrics. These functions take plain vectors; the
 * RunRecord→series adaptation lives in tether::servo::RunMetrics.
 */
#pragma once

#include <array>
#include <utility>
#include <vector>

#include "tether/livetune/OnlineTuner.hpp"  // ErrorStatistics

namespace LiveTune {

/**
 * @brief ErrorStatistics over a scalar series (abs-value semantics match
 *        PathEvaluator's computeErrorStats: min/max/mean/geomean/stddev/
 *        rms/p95/p99 of |v|).
 */
ErrorStatistics computeErrorStatistics(const std::vector<double>& values);

/// Per-sample path-tracking decomposition (3-axis, mm).
struct TrackingDeviation {
    double lagMm = 0.0;      ///< signed error along the ideal-path tangent
    double contourMm = 0.0;  ///< error magnitude perpendicular to the path
};

/**
 * @brief Decompose actual-vs-ideal tracking error into lag (along-track)
 *        and contour (cross-track) components per sample.
 * @param ideal  Ideal positions, machine space, one entry per sample.
 * @param actual Actual positions, same length and indexing.
 * @return Per-sample deviations; empty when sizes differ.
 *
 * The path tangent at sample i is the secant between ideal[i-1] and
 * ideal[i+1] (central difference, forward/backward at the ends).
 */
std::vector<TrackingDeviation> decomposeTrackingError(
    const std::vector<std::array<double, 3>>& ideal,
    const std::vector<std::array<double, 3>>& actual);

/// Least-squares circle fit result (Kasa algebraic fit).
struct CircleFit {
    bool ok = false;
    double cx = 0.0, cy = 0.0;
    double meanRadiusMm = 0.0;
    double radialRmsMm = 0.0;      ///< RMS radial deviation from mean radius
    double radialMaxMm = 0.0;      ///< max |r_i - meanRadius|
    double circularityMm = 0.0;    ///< maxR - minR (total indicator reading)
    size_t pointCount = 0;
};

/**
 * @brief Fit a circle to (x,y) points and report radial statistics.
 * Returns ok=false for fewer than 3 points or a degenerate fit.
 */
CircleFit fitCircleXY(const std::vector<std::pair<double, double>>& points);

} // namespace LiveTune
