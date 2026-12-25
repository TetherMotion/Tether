/**
 * @file SpanFitter.hpp
 * @brief Fitter strategy interface + value types for span recompression
 *
 * @details
 * A *span* is a maximal run of consecutive, independently fittable path
 * pieces produced by `SpanPartitioner`. A *fitter* is a strategy that tries
 * to replace the span's polyline by fewer (or exact) curve pieces under a
 * certified deviation bound. `SpanRefiner` drives fitters with recursive
 * split-on-failure; `RecompressionPipeline` orchestrates partitioning,
 * execution and multiple passes.
 *
 * Value semantics: `SpanInput` holds only values (vertices, parameters,
 * source indices), never references into the shared `PiecewiseNurbsPath`.
 * That is what makes parallel span execution safe — see
 * `ParallelSpanExecutor`.
 *
 * Contract for every `ISpanFitter` implementation:
 * - `tryFit` must run `HausdorffCertifier::certify` on the candidate(s) and
 *   must never report `success = true` with `certifiedDeviation > tolerance`.
 *   The single exception is `CollinearCollapseFitter`, whose bound is proven
 *   analytically (see its header) — it is still an exact upper bound of both
 *   Hausdorff directions, it just does not need the numerical certifier.
 * - On failure, `splitHint` must be a vertex index in
 *   `[1, vertices.size()-2]` whenever `vertices.size() >= 3`, so the refiner
 *   can make progress.
 * - `tryFit` must not throw for degenerate input; decline instead.
 */
#pragma once

#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"
#include "tether/motion_planner/geometry/Vector.hpp"
#include "tether/motion_planner/geometry/recompress/HausdorffCertifier.hpp"

#include <cstddef>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace tether::motion::recompress {

/**Input for one span: value semantics only — safe to hand to workers. */
struct SpanInput {
    std::vector<RVec> vertices;       ///< polyline vertices, size = pieces+1
    std::vector<double> chordParams;  ///< normalized monotone [0,1], same size
    std::size_t sourcePieceBegin = 0; ///< first source piece (stats/provenance)
    std::size_t sourcePieceEnd = 0;   ///< one past the last source piece
    bool closedLoop = false;          ///< front ≈ back within 1e-9
};

/**Result of one fit attempt. */
struct FitOutcome {
    bool success = false;
    std::vector<NurbsCurve> pieces;   ///< replacement pieces (1..n), G0-chained
    /**
     * Optional per-piece provenance in pass-input piece indices; same size as
     * `pieces` when non-empty. Fitters that replace only part of the span
     * (e.g. greedy arc growing) must fill this. When empty, the refiner
     * attributes all pieces to the full span range.
     */
    std::vector<std::pair<std::size_t, std::size_t>> pieceRanges;
    double certifiedDeviation = 0.0;  ///< valid when success == true
    std::size_t splitHint = 0;        ///< valid when success == false (vertex ix)
    std::string declineReason;        ///< diagnostics only
};

/**Strategy interface: one fitting algorithm. */
class ISpanFitter {
public:
    virtual ~ISpanFitter() = default;

    /**
     * @brief Try to replace the span's polyline within `tolerance`.
     * @param span      Span input (value semantics).
     * @param tolerance Certified two-sided deviation bound (mm).
     * @param certifier Shared, stateless certifier.
     * @return Success with replacement pieces, or failure with a split hint.
     */
    virtual FitOutcome tryFit(const SpanInput& span, double tolerance,
                              const HausdorffCertifier& certifier) const = 0;

    /**Human-readable fitter name (diagnostics/stats). */
    virtual std::string_view name() const = 0;

    /**
     * Minimum number of span *vertices* this fitter can work with at all.
     * `SpanRefiner` uses it to decide whether splitting a failing span can
     * ever help (below the minimum it emits the span verbatim instead).
     * Default 3 — a curve needs at least two chords.
     */
    virtual std::size_t minVertices() const { return 3; }
};

/**
 * @brief Build the value-semantic `SpanInput` for pieces [begin, end).
 *
 * Vertices are piece `begin`'s start point followed by every piece's end
 * point; chord parameters are normalized cumulative chord lengths.
 *
 * Must be called on the thread that owns `path` (it evaluates curves).
 */
SpanInput makeSpanInput(const PiecewiseNurbsPath& path, std::size_t begin,
                        std::size_t end);

/**
 * @brief Ordered fitter chain: first success wins.
 *
 * On total failure the split hint of the **last** fitter is reported (it is
 * the most general one — a specialized fitter's hint is meaningless once a
 * more general fitter also declined).
 *
 * `minVertices()` returns the maximum over the members: after every fitter
 * declined, the most demanding member's minimum says whether splitting can
 * help at all.
 */
class FitterChain final : public ISpanFitter {
public:
    explicit FitterChain(
        std::vector<std::shared_ptr<const ISpanFitter>> fitters);

    FitOutcome tryFit(const SpanInput& span, double tolerance,
                      const HausdorffCertifier& certifier) const override;
    std::string_view name() const override { return "chain"; }
    std::size_t minVertices() const override;

    const std::vector<std::shared_ptr<const ISpanFitter>>& fitters() const
        noexcept { return fitters_; }

private:
    std::vector<std::shared_ptr<const ISpanFitter>> fitters_;
};

} // namespace tether::motion::recompress
