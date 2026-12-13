/**
 * @file CollinearCollapseFitter.cpp
 * @brief Near-collinear span → single line (see header for the proof)
 */

#include "tether/motion_planner/geometry/recompress/CollinearCollapseFitter.hpp"
#include "tether/motion_planner/geometry/recompress/detail/PolylineGeometry.hpp"

#include <algorithm>
#include <stdexcept>

namespace tether::motion::recompress {

FitOutcome CollinearCollapseFitter::tryFit(
    const SpanInput& span, double tolerance,
    const HausdorffCertifier& /*certifier*/) const {
    FitOutcome out;
    if (span.vertices.size() < 2) {
        out.declineReason = "too-short";
        return out;
    }
    // Closed runs (front == back) have no chord — the arc fitter's job.
    if (span.closedLoop ||
        span.vertices.front().distanceTo(span.vertices.back()) <= 1e-9) {
        out.declineReason = "closed-loop";
        out.splitHint = span.vertices.size() / 2;
        return out;
    }

    const double dev = detail::maxChordDeviation(span.vertices);
    if (dev > tolerance) {
        // Hint at the vertex that sticks out furthest — the best split point.
        double worst = -1.0;
        for (std::size_t i = 1; i + 1 < span.vertices.size(); ++i) {
            const double d = detail::pointSegDist(
                span.vertices[i], span.vertices.front(), span.vertices.back());
            if (d > worst) { worst = d; out.splitHint = i; }
        }
        out.declineReason = "not-collinear";
        return out;
    }

    try {
        out.pieces.push_back(
            NurbsCurve::fromLine(span.vertices.front(), span.vertices.back()));
    } catch (const std::exception& e) {
        out.declineReason = "degenerate-line";
        out.pieces.clear();
        out.splitHint = span.vertices.size() / 2;
        return out;
    }
    out.success = true;
    out.certifiedDeviation = dev;
    return out;
}

} // namespace tether::motion::recompress
