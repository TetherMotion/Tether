/**
 * @file SpanRefiner.hpp
 * @brief Adaptive grow/split/fallback driver around one fitter chain
 *
 * @details
 * Generic driver replacing the recursion that used to live inside the
 * original `fitRun`. It tries a fitter chain on a span; on failure it splits
 * the span at the fitter's worst vertex and recurses into both halves, up to
 * a depth cap. At the cap — or when the span is too small to ever fit — the
 * span's original pieces are emitted verbatim, which is *always* within
 * tolerance by construction (deviation 0).
 *
 * Progress guarantee: the split hint is clamped into
 * `[1, nPieces-1]`, so each recursion strictly shrinks the span; the depth
 * cap bounds the total work.
 */
#pragma once

#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/recompress/HausdorffCertifier.hpp"
#include "tether/motion_planner/geometry/recompress/SpanFitter.hpp"

#include <cstddef>
#include <vector>

namespace tether::motion::recompress {

/**Tunables for the refiner. */
struct RefinePolicy {
    int maxSplitDepth = 10;        ///< recursion cap before verbatim fallback
    std::size_t minSpanPieces = 3; ///< shorter spans are copied verbatim
};

/**Result of refining one span. */
struct RefinedSpan {
    std::vector<NurbsCurve> pieces;  ///< replacement or verbatim copies
    /**Per-piece provenance in pass-input piece indices (same size as pieces). */
    std::vector<std::pair<std::size_t, std::size_t>> pieceRanges;
    std::size_t splits = 0;          ///< recursion split count (stats)
    std::size_t fits = 0;            ///< successful fit operations (stats)
    std::size_t verbatimPieces = 0;  ///< pieces copied unchanged (stats)
    bool anyFitted = false;          ///< false if everything is verbatim
    double maxDeviation = 0.0;       ///< over fitted pieces; 0 for verbatim
};

class SpanRefiner {
public:
    /**
     * @brief Drive `fitter` over one span with recursive split-on-failure.
     *
     * @param span           Value-semantic span input.
     * @param verbatimPieces The span's original pieces (copies — the
     *                       fallback path never touches the shared path).
     * @param fitter         Fitter chain (first success wins).
     * @param tolerance      Certified deviation bound (mm).
     * @param certifier      Shared, stateless certifier.
     * @param policy         Split/verbatim policy.
     */
    RefinedSpan refine(const SpanInput& span,
                       const std::vector<NurbsCurve>& verbatimPieces,
                       const ISpanFitter& fitter,
                       double tolerance,
                       const HausdorffCertifier& certifier,
                       const RefinePolicy& policy) const;

private:
    RefinedSpan refineRec(const SpanInput& span,
                          const std::vector<NurbsCurve>& verbatimPieces,
                          const ISpanFitter& fitter,
                          double tolerance,
                          const HausdorffCertifier& certifier,
                          const RefinePolicy& policy,
                          int depth) const;
};

} // namespace tether::motion::recompress
