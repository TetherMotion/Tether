/**
 * @file SpanPartitioner.hpp
 * @brief Boundary predicates and the span partitioner
 *
 * @details
 * A *boundary* says "piece `i` must start a new span". Boundaries are the
 * only place where the kernel's notion of "where may we merge across?" is
 * decided, and they are pure predicates over the read-only source path —
 * independently unit-testable and composable.
 *
 * `SpanPartitioner` turns a path plus one boundary predicate into a
 * `Partition`: an ordered, contiguous, non-overlapping cover of
 * `[0, numPieces)`. Non-degree-1 pieces (exact arcs, explicit splines) are
 * always isolated into 1-piece spans flagged `fittable = false`, which the
 * pipeline copies verbatim. Because spans are disjoint by construction,
 * they are also the natural unit of parallel work.
 *
 * Boundary semantics (unchanged from the original implementation):
 * - a non-line piece is emitted verbatim *and* ends the current run,
 * - a positional gap (G0 travel) ends the run,
 * - a direction change sharper than the corner angle ends the run,
 * - caller-supplied indices end the run.
 */
#pragma once

#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace tether::motion::recompress {

/**
 * A boundary predicate: piece `pieceIndex` of `path` must START a new
 * span (i.e. no merged output piece may cover both pieceIndex-1 and
 * pieceIndex). Index 0 is always an implicit boundary.
 */
class ISpanBoundary {
public:
    virtual ~ISpanBoundary() = default;
    virtual bool isBoundary(const PiecewiseNurbsPath& path,
                            std::size_t pieceIndex) const = 0;
    /**Human-readable name for diagnostics/stats. */
    virtual std::string_view name() const = 0;
};

/**Piece indices supplied by the caller (replaces the old hardBreakPieces). */
class ExplicitIndexBoundary final : public ISpanBoundary {
public:
    explicit ExplicitIndexBoundary(std::vector<std::size_t> indices);
    bool isBoundary(const PiecewiseNurbsPath&, std::size_t i) const override;
    std::string_view name() const override { return "explicit"; }

private:
    std::vector<std::size_t> sorted_;  ///< sorted, deduplicated
};

/**Pieces with degree != 1 cannot be merged (they are already exact). */
class DegreeBoundary final : public ISpanBoundary {
public:
    bool isBoundary(const PiecewiseNurbsPath& path, std::size_t i) const override;
    std::string_view name() const override { return "degree"; }
};

/**Positional gap between piece i-1's end and piece i's start (G0 travels). */
class DiscontinuityBoundary final : public ISpanBoundary {
public:
    /**@param toleranceMm gap above which a break is forced (floored at 1e-9). */
    explicit DiscontinuityBoundary(double toleranceMm);
    bool isBoundary(const PiecewiseNurbsPath& path, std::size_t i) const override;
    std::string_view name() const override { return "discontinuity"; }

private:
    double tol_;
};

/**Direction change between consecutive degree-1 pieces exceeds angleDeg. */
class CornerAngleBoundary final : public ISpanBoundary {
public:
    /**@param angleDeg junction angle above which a break is forced. */
    explicit CornerAngleBoundary(double angleDeg);
    bool isBoundary(const PiecewiseNurbsPath& path, std::size_t i) const override;
    std::string_view name() const override { return "corner"; }

private:
    double cosAngle_;
};

/**Logical OR of several boundaries. */
class AnyBoundary final : public ISpanBoundary {
public:
    explicit AnyBoundary(
        std::vector<std::shared_ptr<const ISpanBoundary>> parts);
    bool isBoundary(const PiecewiseNurbsPath& path, std::size_t i) const override;
    std::string_view name() const override { return "any"; }

private:
    std::vector<std::shared_ptr<const ISpanBoundary>> parts_;
};

/**Alias for readability at call sites. */
using CompositeBoundary = AnyBoundary;

/**Escape hatch for user-defined boundary logic. */
class LambdaBoundary final : public ISpanBoundary {
public:
    using Fn = std::function<bool(const PiecewiseNurbsPath&, std::size_t)>;
    LambdaBoundary(Fn fn, std::string name);
    bool isBoundary(const PiecewiseNurbsPath& path, std::size_t i) const override;
    std::string_view name() const override { return name_; }

private:
    Fn fn_;
    std::string name_;
};

/**One span: a half-open range of consecutive pieces. */
struct Span {
    std::size_t begin = 0;  ///< first piece index (inclusive)
    std::size_t end = 0;    ///< one past the last piece index
    bool fittable = true;   ///< false for non-degree-1 pieces (verbatim)
};

/**
 * Partition result. Invariant: spans cover `[0, numPieces)` contiguously,
 * in order, non-empty. `numPieces == 0` is rejected by the caller.
 */
struct Partition {
    std::vector<Span> spans;
};

class SpanPartitioner {
public:
    /**
     * @brief Partition `path` into spans using `boundary`.
     *
     * Algorithm (exactly this):
     * ```
     * cur = 0
     * for i in 1..n-1:
     *   if !fittable(i-1) or !fittable(i) or boundary.isBoundary(path, i):
     *     close span [cur, i); cur = i
     * close span [cur, n)
     * ```
     * A span consisting solely of non-degree-1 pieces is marked
     * `fittable = false`; mixed spans cannot occur because a degree change
     * is itself a boundary.
     *
     * Runs on the calling thread only (it evaluates curves).
     */
    Partition partition(const PiecewiseNurbsPath& path,
                        const ISpanBoundary& boundary) const;
};

/**Convenience: is piece `i` fittable by the geometric fitters (degree 1)? */
bool isFittablePiece(const PiecewiseNurbsPath& path, std::size_t i);

} // namespace tether::motion::recompress
