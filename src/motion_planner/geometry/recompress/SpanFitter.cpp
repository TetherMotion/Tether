/**
 * @file SpanFitter.cpp
 * @brief SpanInput construction from a PiecewiseNurbsPath
 */

#include "tether/motion_planner/geometry/recompress/SpanFitter.hpp"
#include "tether/motion_planner/geometry/recompress/detail/NurbsBasis.hpp"
#include "tether/motion_planner/geometry/recompress/detail/PolylineGeometry.hpp"

#include <algorithm>

namespace tether::motion::recompress {

SpanInput makeSpanInput(const PiecewiseNurbsPath& path, std::size_t begin,
                        std::size_t end) {
    SpanInput span;
    span.sourcePieceBegin = begin;
    span.sourcePieceEnd = end;
    span.vertices.reserve(end - begin + 1);
    const NurbsCurve& first = path.piece(begin);
    span.vertices.push_back(first.evaluate(first.knotMin()));
    for (std::size_t i = begin; i < end; ++i) {
        const NurbsCurve& c = path.piece(i);
        span.vertices.push_back(c.evaluate(c.knotMax()));
    }
    span.chordParams = detail::chordParams(span.vertices);
    span.closedLoop =
        span.vertices.size() >= 2 &&
        span.vertices.front().distanceTo(span.vertices.back()) <= 1e-9;
    return span;
}

FitterChain::FitterChain(
    std::vector<std::shared_ptr<const ISpanFitter>> fitters)
    : fitters_(std::move(fitters)) {}

FitOutcome FitterChain::tryFit(const SpanInput& span, double tolerance,
                               const HausdorffCertifier& certifier) const {
    FitOutcome out;
    for (const auto& f : fitters_) {
        if (!f) continue;
        FitOutcome r = f->tryFit(span, tolerance, certifier);
        if (r.success) return r;
        out = std::move(r);
    }
    if (out.declineReason.empty()) out.declineReason = "empty-chain";
    return out;
}

std::size_t FitterChain::minVertices() const {
    std::size_t m = 0;
    for (const auto& f : fitters_)
        if (f) m = std::max(m, f->minVertices());
    return m;
}

} // namespace tether::motion::recompress
