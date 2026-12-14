/**
 * @file SpanPartitioner.cpp
 * @brief Boundary predicates and span partitioning (see header)
 */

#include "tether/motion_planner/geometry/recompress/SpanPartitioner.hpp"
#include "tether/motion_planner/geometry/recompress/detail/NurbsBasis.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace tether::motion::recompress {

namespace {
constexpr double kDegToRad = M_PI / 180.0;

/**Unit chord direction of a piece (zero vector for degenerate pieces). */
RVec pieceDir(const NurbsCurve& c) {
    const RVec d = c.evaluate(c.knotMax()) - c.evaluate(c.knotMin());
    const double len = d.norm();
    return len > detail::kTol ? d / len : RVec::zero(c.dim());
}
} // namespace

// ── ExplicitIndexBoundary ────────────────────────────────────────────────────

ExplicitIndexBoundary::ExplicitIndexBoundary(std::vector<std::size_t> indices)
    : sorted_(std::move(indices)) {
    std::sort(sorted_.begin(), sorted_.end());
    sorted_.erase(std::unique(sorted_.begin(), sorted_.end()), sorted_.end());
}

bool ExplicitIndexBoundary::isBoundary(const PiecewiseNurbsPath&,
                                       std::size_t i) const {
    return std::binary_search(sorted_.begin(), sorted_.end(), i);
}

// ── DegreeBoundary ───────────────────────────────────────────────────────────

bool DegreeBoundary::isBoundary(const PiecewiseNurbsPath& path,
                                std::size_t i) const {
    return path.piece(i).degree() != 1;
}

// ── DiscontinuityBoundary ────────────────────────────────────────────────────

DiscontinuityBoundary::DiscontinuityBoundary(double toleranceMm)
    : tol_(std::max(toleranceMm, 1e-9)) {}

bool DiscontinuityBoundary::isBoundary(const PiecewiseNurbsPath& path,
                                       std::size_t i) const {
    if (i == 0 || i >= path.numPieces()) return false;
    return path.piece(i - 1).endPoint().distanceTo(
               path.piece(i).startPoint()) > tol_;
}

// ── CornerAngleBoundary ──────────────────────────────────────────────────────

CornerAngleBoundary::CornerAngleBoundary(double angleDeg)
    : cosAngle_(std::cos(angleDeg * kDegToRad)) {}

bool CornerAngleBoundary::isBoundary(const PiecewiseNurbsPath& path,
                                     std::size_t i) const {
    if (i == 0 || i >= path.numPieces()) return false;
    const NurbsCurve& a = path.piece(i - 1);
    const NurbsCurve& b = path.piece(i);
    if (a.degree() != 1 || b.degree() != 1) return false;
    const RVec da = pieceDir(a);
    const RVec db = pieceDir(b);
    if (da.norm() <= detail::kTol || db.norm() <= detail::kTol) return false;
    return db.dot(da) < cosAngle_;
}

// ── AnyBoundary ──────────────────────────────────────────────────────────────

AnyBoundary::AnyBoundary(
    std::vector<std::shared_ptr<const ISpanBoundary>> parts)
    : parts_(std::move(parts)) {}

bool AnyBoundary::isBoundary(const PiecewiseNurbsPath& path,
                             std::size_t i) const {
    for (const auto& p : parts_)
        if (p && p->isBoundary(path, i)) return true;
    return false;
}

// ── LambdaBoundary ───────────────────────────────────────────────────────────

LambdaBoundary::LambdaBoundary(Fn fn, std::string name)
    : fn_(std::move(fn)), name_(std::move(name)) {}

bool LambdaBoundary::isBoundary(const PiecewiseNurbsPath& path,
                                std::size_t i) const {
    return fn_ && fn_(path, i);
}

// ── SpanPartitioner ──────────────────────────────────────────────────────────

bool isFittablePiece(const PiecewiseNurbsPath& path, std::size_t i) {
    return path.piece(i).degree() == 1;
}

Partition SpanPartitioner::partition(const PiecewiseNurbsPath& path,
                                     const ISpanBoundary& boundary) const {
    Partition part;
    const std::size_t n = path.numPieces();
    if (n == 0) return part;

    std::size_t cur = 0;
    for (std::size_t i = 1; i < n; ++i) {
        const bool breakHere = !isFittablePiece(path, i - 1) ||
                               !isFittablePiece(path, i) ||
                               boundary.isBoundary(path, i);
        if (!breakHere) continue;
        part.spans.push_back({cur, i, isFittablePiece(path, cur)});
        cur = i;
    }
    part.spans.push_back({cur, n, isFittablePiece(path, cur)});
    return part;
}

} // namespace tether::motion::recompress
