/**
 * @file SpanRefiner.cpp
 * @brief Adaptive grow/split/fallback driver (see header)
 */

#include "tether/motion_planner/geometry/recompress/SpanRefiner.hpp"
#include "tether/motion_planner/geometry/recompress/detail/NurbsBasis.hpp"
#include "tether/motion_planner/geometry/recompress/detail/PolylineGeometry.hpp"

#include <algorithm>
#include <cmath>

namespace tether::motion::recompress {

namespace {

/**Emit the span's original pieces unchanged (certified deviation 0). */
RefinedSpan verbatim(const std::vector<NurbsCurve>& pieces,
                     std::size_t sourceBegin) {
    RefinedSpan out;
    out.pieces = pieces;
    out.pieceRanges.reserve(pieces.size());
    for (std::size_t i = 0; i < pieces.size(); ++i)
        out.pieceRanges.emplace_back(sourceBegin + i, sourceBegin + i + 1);
    out.verbatimPieces = pieces.size();
    out.anyFitted = false;
    out.maxDeviation = 0.0;
    return out;
}

} // namespace

RefinedSpan SpanRefiner::refine(const SpanInput& span,
                                const std::vector<NurbsCurve>& verbatimPieces,
                                const ISpanFitter& fitter, double tolerance,
                                const HausdorffCertifier& certifier,
                                const RefinePolicy& policy) const {
    return refineRec(span, verbatimPieces, fitter, tolerance, certifier,
                     policy, 0);
}

RefinedSpan SpanRefiner::refineRec(const SpanInput& span,
                                   const std::vector<NurbsCurve>& verbatimPieces,
                                   const ISpanFitter& fitter, double tolerance,
                                   const HausdorffCertifier& certifier,
                                   const RefinePolicy& policy,
                                   int depth) const {
    const std::size_t nPieces = verbatimPieces.size();
    if (nPieces == 0) return RefinedSpan{};

    FitOutcome fit = fitter.tryFit(span, tolerance, certifier);
    if (fit.success && !fit.pieces.empty()) {
        RefinedSpan out;
        out.pieces = std::move(fit.pieces);
        if (fit.pieceRanges.size() == out.pieces.size()) {
            out.pieceRanges = std::move(fit.pieceRanges);
        } else {
            out.pieceRanges.assign(out.pieces.size(),
                                   {span.sourcePieceBegin, span.sourcePieceEnd});
        }
        out.fits = 1;
        out.anyFitted = true;
        out.maxDeviation = fit.certifiedDeviation;
        return out;
    }

    // Too small to ever fit (or to split any further) → verbatim.
    if (nPieces < policy.minSpanPieces ||
        span.vertices.size() < fitter.minVertices() ||
        depth >= policy.maxSplitDepth || nPieces < 2) {
        return verbatim(verbatimPieces, span.sourcePieceBegin);
    }

    // Split at the fitter's worst vertex — clamped to a real interior
    // boundary so progress is guaranteed.
    const std::size_t hint =
        std::clamp(fit.splitHint, std::size_t{1}, nPieces - 1);
    const std::size_t mid = span.sourcePieceBegin + hint;

    SpanInput left;
    left.sourcePieceBegin = span.sourcePieceBegin;
    left.sourcePieceEnd = mid;
    left.vertices.assign(span.vertices.begin(),
                         span.vertices.begin() + hint + 1);
    // Recompute from the sub-chain exactly like the original fitRun did, so
    // the fitted numerics are bit-identical to the pre-extraction code.
    left.chordParams = detail::chordParams(left.vertices);
    left.closedLoop = left.vertices.front().distanceTo(left.vertices.back()) <=
                      1e-9;

    SpanInput right;
    right.sourcePieceBegin = mid;
    right.sourcePieceEnd = span.sourcePieceEnd;
    right.vertices.assign(span.vertices.begin() + hint, span.vertices.end());
    right.chordParams = detail::chordParams(right.vertices);
    right.closedLoop =
        right.vertices.front().distanceTo(right.vertices.back()) <= 1e-9;

    std::vector<NurbsCurve> leftPieces(verbatimPieces.begin(),
                                       verbatimPieces.begin() + hint);
    std::vector<NurbsCurve> rightPieces(verbatimPieces.begin() + hint,
                                        verbatimPieces.end());

    RefinedSpan a = refineRec(left, leftPieces, fitter, tolerance, certifier,
                              policy, depth + 1);
    RefinedSpan b = refineRec(right, rightPieces, fitter, tolerance, certifier,
                              policy, depth + 1);

    RefinedSpan out;
    out.splits = a.splits + b.splits + 1;
    out.fits = a.fits + b.fits;
    out.verbatimPieces = a.verbatimPieces + b.verbatimPieces;
    out.anyFitted = a.anyFitted || b.anyFitted;
    out.maxDeviation = std::max(a.maxDeviation, b.maxDeviation);
    out.pieces.reserve(a.pieces.size() + b.pieces.size());
    for (auto& p : a.pieces) out.pieces.push_back(std::move(p));
    for (auto& p : b.pieces) out.pieces.push_back(std::move(p));
    out.pieceRanges.reserve(out.pieces.size());
    for (const auto& r : a.pieceRanges) out.pieceRanges.push_back(r);
    for (const auto& r : b.pieceRanges) out.pieceRanges.push_back(r);
    return out;
}

} // namespace tether::motion::recompress
