/**
 * @file RecompressionPipeline.hpp
 * @brief Multipass recompression orchestration with provenance composition
 *
 * @details
 * The pipeline is the only public entry point besides the backward-compatible
 * `recompressPiecewiseNurbs()` facade. One *pass* is:
 *
 * 1. partition the current path with the configured boundary composite
 *    (recomputed every pass — piece types change between passes),
 * 2. for each span: extract value-semantic input on the calling thread, then
 *    (optionally in parallel) run `SpanRefiner` over the pass's fitter chain,
 * 3. concatenate the per-span results in span order.
 *
 * ## Multipass semantics
 *
 * Pass `n` output is pass `n+1` input. This composes cleanly because the
 * fitter hierarchy is monotone in degree: collinear output is degree 1
 * (still fittable), arc output is degree 2 (exact, frozen), B-spline output
 * is degree 3 (frozen). `DegreeBoundary` isolates the non-line pieces, so a
 * later pass can never re-fit them.
 *
 * ## Certification rule (why no tolerance budgeting is needed)
 *
 * Every fitter certifies against the **vertices of its pass input**. Fitted
 * pieces are endpoint-pinned to those vertices (the collinear, arc and LSQ
 * fitters all pin both ends), so later-pass span vertices are still original
 * vertices or already-certified curve endpoints. Since fitted pieces are
 * never re-fitted — `DegreeBoundary` guarantees it, as arc pieces are
 * degree 2 and B-spline pieces degree 3 — the deviation cannot accumulate
 * across passes and `maxCertifiedDeviation` is a true end-to-end bound.
 *
 * The single exception is collinear output: it stays degree 1 and MAY be
 * re-fitted by a later pass. That is safe because collinear output lies
 * *exactly* on the original chord (deviation 0), so no error can accumulate.
 *
 * ## Provenance composition
 *
 * Each pass reports, per output piece, the half-open range of its *input*
 * piece indices it replaces. The pipeline composes these into ranges of the
 * ORIGINAL input path, so callers can sum per-source-segment attributes
 * (extrusion, feed) over the range.
 *
 * ## Non-goals (future work)
 *
 * Helical (Z-ramped) arc fitting, biarc/C1 fitting, move reordering,
 * intra-span parallelism, persistent thread pools.
 */
#pragma once

#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"
#include "tether/motion_planner/geometry/recompress/HausdorffCertifier.hpp"
#include "tether/motion_planner/geometry/recompress/SpanFitter.hpp"
#include "tether/motion_planner/geometry/recompress/SpanPartitioner.hpp"
#include "tether/motion_planner/geometry/recompress/SpanRefiner.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace tether::motion::recompress {

/**Configuration of one pass. */
struct PassConfig {
    std::string name = "pass";
    /**
     * Ordered fitter chain: first success wins. A specialized pass has one
     * fitter; the general fallback pass has [collinear, bspline].
     */
    std::vector<std::shared_ptr<const ISpanFitter>> fitterChain;
    double tolerance = 0.02;  ///< mm — certification target
    RefinePolicy refine;
};

/**Configuration of the whole pipeline. */
struct PipelineConfig {
    /**
     * Boundary predicates OR-combined for every pass. These are evaluated on
     * the *current pass's* path, so `ExplicitIndexBoundary` entries here are
     * interpreted in current-pass piece indices (identical to the original
     * path in a single-pass pipeline).
     */
    std::vector<std::shared_ptr<const ISpanBoundary>> boundaries;

    /**
     * Piece indices of the ORIGINAL input path that must start a new span in
     * **every** pass.
     *
     * This is separate from `boundaries` on purpose: a multipass pipeline
     * re-indexes its path between passes (merging changes piece counts), so a
     * caller-supplied index means nothing in pass 2+. The pipeline maps each
     * index into every pass's piece-index space using the running provenance
     * map, which is what makes dwell/command/semantic anchors survive
     * multipass compression.
     */
    std::vector<std::size_t> hardBreakPieces;

    std::vector<PassConfig> passes;
    std::size_t maxThreads = 0;  ///< 0 = hardware concurrency, 1 = sequential
};

/**Per-pass statistics (diagnostics). */
struct PassStats {
    std::string name;
    std::size_t inputPieces = 0;
    std::size_t outputPieces = 0;
    std::size_t spansTotal = 0;
    std::size_t spansFitted = 0;    ///< spans fully fitted (no split needed)
    std::size_t spansVerbatim = 0;  ///< spans emitted entirely verbatim
    std::size_t splits = 0;         ///< recursive splits across all spans
    std::size_t fits = 0;           ///< successful fit operations (incl. splits)
    std::size_t piecesVerbatim = 0; ///< source pieces copied unchanged
    double maxCertifiedDeviation = 0.0;
    double wallSeconds = 0.0;
};

/**Pipeline result. */
struct PipelineResult {
    explicit PipelineResult(PiecewiseNurbsPath p) : path(std::move(p)) {}

    PiecewiseNurbsPath path;
    /**
     * Per output piece: half-open source-piece range of the ORIGINAL input
     * path, composed across all passes.
     */
    std::vector<std::pair<std::size_t, std::size_t>> sourceMap;
    /**Max certified deviation over all passes (each bound is vs. original). */
    double maxCertifiedDeviation = 0.0;
    std::vector<PassStats> passStats;
};

class RecompressionPipeline {
public:
    /**
     * @brief Run all configured passes over `src`.
     *
     * @throws std::invalid_argument if the path is empty, a pass has
     *         tolerance ≤ 0 or an empty fitter chain, or a B-spline degree is
     *         outside 1..6.
     */
    PipelineResult run(const PiecewiseNurbsPath& src,
                       const PipelineConfig& cfg) const;
};

/**
 * @brief Standard 3-pass slicer pipeline (the common post-processing case).
 *
 * - pass 1 `"collinear"`: CollinearCollapse (cheap exact merging)
 * - pass 2 `"arcs"`:      CircularArcFitter (exact rational circles)
 * - pass 3 `"bsplines"`:  Collinear + LeastSquaresBSpline (general curves)
 *
 * Boundaries: degree + discontinuity (0.1·tolerance) + corner (10°) +
 * the caller's hard-break piece indices.
 *
 * @param src             Source path.
 * @param toleranceMm     Certified deviation bound (mm).
 * @param hardBreakPieces Piece indices that must start a new span.
 * @param maxThreads      0 = hardware concurrency, 1 = sequential.
 */
PipelineResult recompressSlicerPath(
    const PiecewiseNurbsPath& src, double toleranceMm,
    const std::vector<std::size_t>& hardBreakPieces = {},
    std::size_t maxThreads = 0);

} // namespace tether::motion::recompress
