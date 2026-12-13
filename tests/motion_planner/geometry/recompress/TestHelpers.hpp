/// @file TestHelpers.hpp
/// @brief Shared fixtures for the recompression-kernel tests
///
/// Ported from the local helpers of `PathRecompressorTests.cpp` so the new
/// per-class suites can reuse the same path construction and the independent
/// deviation verification.

#pragma once

#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"
#include "tether/motion_planner/geometry/PointCurveDistance.hpp"
#include "tether/motion_planner/geometry/Vector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace tether::motion::testing {

/// Build a path of degree-1 pieces through the given vertices.
inline PiecewiseNurbsPath polylinePath(const std::vector<RVec>& vts) {
    std::vector<NurbsCurve> pieces;
    pieces.reserve(vts.size() - 1);
    for (std::size_t i = 0; i + 1 < vts.size(); ++i)
        pieces.push_back(NurbsCurve::fromLine(vts[i], vts[i + 1]));
    return PiecewiseNurbsPath(std::move(pieces));
}

/// Tessellate a circular arc into polyline vertices (like slicer output).
inline std::vector<RVec> tessellateArc(const RVec& c, double r, double a0,
                                       double a1, int n) {
    std::vector<RVec> vts;
    vts.reserve(n + 1);
    for (int i = 0; i <= n; ++i) {
        const double a = a0 + (a1 - a0) * i / n;
        RVec p = c;
        p[0] += r * std::cos(a);
        p[1] += r * std::sin(a);
        vts.push_back(p);
    }
    return vts;
}

/// Independent verification: max point-on-output → source-polyline distance
/// over a dense u-grid, plus vertex→output-piece distances.
inline double verifyDeviation(const NurbsCurve& out,
                              const PiecewiseNurbsPath& src,
                              std::size_t srcBegin, std::size_t srcEnd) {
    double worst = 0.0;
    const double uMin = out.knotMin(), uMax = out.knotMax();
    for (int k = 0; k <= 200; ++k) {
        const RVec p = out.evaluate(uMin + (uMax - uMin) * k / 200.0);
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t i = srcBegin; i < srcEnd; ++i) {
            const NurbsCurve& s = src.piece(i);
            const RVec a = s.evaluate(s.knotMin());
            const RVec b = s.evaluate(s.knotMax());
            const RVec ab = b - a;
            const double l2 = ab.normSq();
            double t = l2 > 1e-14 ? (p - a).dot(ab) / l2 : 0.0;
            t = std::clamp(t, 0.0, 1.0);
            best = std::min(best, p.distanceTo(a + ab * t));
        }
        worst = std::max(worst, best);
    }
    for (std::size_t i = srcBegin; i <= srcEnd; ++i) {
        RVec v;
        if (i < srcEnd) {
            const NurbsCurve& s = src.piece(i);
            v = s.evaluate(s.knotMin());
        } else {
            const NurbsCurve& s = src.piece(srcEnd - 1);
            v = s.evaluate(s.knotMax());
        }
        worst = std::max(worst, pointCurveDistance(out, v).distance);
    }
    return worst;
}

} // namespace tether::motion::testing
