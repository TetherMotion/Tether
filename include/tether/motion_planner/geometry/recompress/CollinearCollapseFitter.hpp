/**
 * @file CollinearCollapseFitter.hpp
 * @brief Collapse a (near-)straight span into a single degree-1 line
 *
 * @details
 * Cheap exact-merge fitter: when every interior vertex of the span lies
 * within `tolerance` of the chord between the span endpoints, the whole
 * span is replaced by one `NurbsCurve::fromLine`. This is the first fitter
 * of the standard chain because it is O(n) and covers the very common
 * "slicer chopped a straight edge into micro-segments" case.
 *
 * ### Why no numerical certification is needed
 *
 * Let `d = maxChordDeviation(vts)` be the largest distance of an interior
 * vertex to the chord segment AB, and assume `d ≤ tolerance`.
 *
 * - *Direction 1 (vertices → chord):* trivially `d`.
 * - *Direction 2 (chord → polyline):* `pointSegDist` is a convex function
 *   along each polyline segment, so every point of the polyline is within
 *   `d` of AB. Conversely, let `π` be the orthogonal projection onto AB
 *   (1-Lipschitz). Walking the polyline from A to B, `π` starts at A and
 *   ends at B, so by the intermediate value theorem every point X of AB is
 *   `π(P)` for some polyline point P; then
 *   `|X − P| = |π(P) − P| = dist(P, AB) ≤ d`. Hence every point of the
 *   chord is within `d` of the polyline.
 *
 * Both directions are therefore bounded by exactly `d`, which is reported
 * as `certifiedDeviation`. Running the numerical certifier would only
 * re-derive the same number at higher cost (and would perturb the
 * long-standing zero-deviation regression expectations for perfectly
 * straight runs).
 */
#pragma once

#include "tether/motion_planner/geometry/recompress/SpanFitter.hpp"

namespace tether::motion::recompress {

class CollinearCollapseFitter final : public ISpanFitter {
public:
    FitOutcome tryFit(const SpanInput& span, double tolerance,
                      const HausdorffCertifier& certifier) const override;
    std::string_view name() const override { return "collinear"; }

    /**A single piece is enough — the chord shortcut needs 2 vertices. */
    std::size_t minVertices() const override { return 2; }
};

} // namespace tether::motion::recompress
