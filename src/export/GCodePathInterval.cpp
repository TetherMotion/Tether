/**
 * @file GCodePathInterval.cpp
 * @brief Implementation of the non-owning arc-length interval view.
 */

#include "tether/export/GCodePathInterval.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace GCodeExport {

PathIntervalView::PathIntervalView(
    const tether::motion::PiecewiseNurbsPath& path, double s0, double s1)
    : path_(&path), s0_(s0), s1_(s1) {
    if (!std::isfinite(s0) || !std::isfinite(s1)) {
        throw std::invalid_argument("PathIntervalView: non-finite interval");
    }
    const double total = path.totalLength();
    if (!(0.0 <= s0 && s0 < s1 && s1 <= total)) {
        throw std::invalid_argument(
            "PathIntervalView: require 0 <= s0 < s1 <= totalLength (s0=" +
            std::to_string(s0) + ", s1=" + std::to_string(s1) +
            ", total=" + std::to_string(total) + ")");
    }
}

tether::motion::RVec PathIntervalView::evaluatePosition(double globalS) const {
    return path_->evaluatePosition(globalS);
}

std::vector<PathIntervalView::PieceSpan> PathIntervalView::spans() const {
    std::vector<PieceSpan> out;
    const auto loc0 = path_->locate(s0_);

    double globalPieceStart = s0_ - loc0.localS;
    std::size_t i = loc0.piece;
    const std::size_t n = path_->numPieces();

    while (globalPieceStart < s1_ && i < n) {
        const double pieceLen = path_->piece(i).length();
        const double localS0 = std::clamp(s0_ - globalPieceStart, 0.0, pieceLen);
        const double localS1 = std::clamp(s1_ - globalPieceStart, 0.0, pieceLen);
        if (localS1 > localS0) {
            PieceSpan ps;
            ps.pieceIndex = i;
            ps.globalS0 = globalPieceStart + localS0;
            ps.globalS1 = globalPieceStart + localS1;
            ps.localS0 = localS0;
            ps.localS1 = localS1;
            const bool whole = (localS0 == 0.0) && (localS1 == pieceLen);
            ps.isPartial = !whole;
            if (whole) {
                ps.wholePiece = &path_->piece(i);
            } else {
                ps.trimmed = path_->piece(i).trim(localS0, localS1);
            }
            out.push_back(std::move(ps));
        }
        globalPieceStart += pieceLen;
        ++i;
    }

    // Invariants: contiguous, covering, no zero-length span.
    if (out.empty()) {
        throw std::logic_error(
            "PathIntervalView::spans produced no spans for a non-empty "
            "interval");
    }
    double expect = s0_;
    for (const auto& ps : out) {
        if (!(ps.globalS1 > ps.globalS0)) {
            throw std::logic_error("PathIntervalView::spans zero-length span");
        }
        if (std::abs(ps.globalS0 - expect) > 1e-9 * (1.0 + std::abs(expect))) {
            throw std::logic_error(
                "PathIntervalView::spans non-contiguous span coverage");
        }
        expect = ps.globalS1;
    }
    if (std::abs(expect - s1_) > 1e-9 * (1.0 + std::abs(s1_))) {
        throw std::logic_error(
            "PathIntervalView::spans does not cover the requested interval");
    }

    return out;
}

} // namespace GCodeExport
