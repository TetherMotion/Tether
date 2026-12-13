/**
 * @file PolylineGeometry.hpp
 * @brief Internal polyline distance helpers for the recompression kernel
 *
 * @details
 * Extracted verbatim from the former `PathRecompressor.cpp` anonymous
 * namespace. Shared by `HausdorffCertifier`, `CollinearCollapseFitter` and
 * `CircularArcFitter`. Not public API.
 */
#pragma once

#include "tether/motion_planner/geometry/Vector.hpp"
#include "tether/motion_planner/geometry/recompress/detail/NurbsBasis.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace tether::motion::recompress::detail {

/**Distance from `p` to the closed segment [a, b]. */
inline double pointSegDist(const RVec& p, const RVec& a, const RVec& b) {
    const RVec ab = b - a;
    const double l2 = ab.normSq();
    if (l2 < kTol) return p.distanceTo(a);
    const double t = std::clamp((p - a).dot(ab) / l2, 0.0, 1.0);
    return p.distanceTo(a + ab * t);
}

/**Distance from `p` to the polyline through `vts`. */
inline double polylineDist(const RVec& p, const std::vector<RVec>& vts) {
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < vts.size(); ++i)
        best = std::min(best, pointSegDist(p, vts[i], vts[i + 1]));
    return best;
}

/**Max distance of interior vertices to the chord [vts.front, vts.back]. */
inline double maxChordDeviation(const std::vector<RVec>& vts) {
    double worst = 0.0;
    for (std::size_t i = 1; i + 1 < vts.size(); ++i)
        worst = std::max(worst,
                         pointSegDist(vts[i], vts.front(), vts.back()));
    return worst;
}

/**
 * @brief Normalized chord-length parameters for a vertex chain.
 *
 * Falls back to a uniform parameterization when the chain has zero total
 * length (all vertices coincident).
 */
inline std::vector<double> chordParams(const std::vector<RVec>& vts) {
    std::vector<double> t(vts.size(), 0.0);
    for (std::size_t i = 1; i < vts.size(); ++i)
        t[i] = t[i - 1] + vts[i].distanceTo(vts[i - 1]);
    const double total = t.back();
    if (total > kTol)
        for (auto& v : t) v /= total;
    else
        for (std::size_t i = 0; i < t.size(); ++i)
            t[i] = static_cast<double>(i) / (t.size() - 1);
    return t;
}

} // namespace tether::motion::recompress::detail
