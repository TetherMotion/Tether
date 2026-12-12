/**
 * @file GCodePathInterval.hpp
 * @brief Lightweight non-owning view over a global arc-length interval.
 *
 * @details
 * A naive implementation would call `PiecewiseNurbsPath::trim(s0,s1)` for
 * every candidate interval, copying curves inside an O(N²) optimizer. This
 * view instead enumerates whole pieces by reference and lazily trims only the
 * at-most-two boundary pieces.
 *
 * Lifetime rule: `PathIntervalView` is non-owning. The referenced
 * `PiecewiseNurbsPath` must outlive the view and every certificate/fit that
 * uses it.
 */
#pragma once

#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"
#include "tether/motion_planner/geometry/Vector.hpp"

#include <cstddef>
#include <optional>
#include <vector>

namespace GCodeExport {

/** @brief Non-owning view over `[s0,s1]` of a `PiecewiseNurbsPath`. */
class PathIntervalView {
public:
    /**
     * @brief Construct a view over `[s0,s1]`.
     * @param path Referenced path (must outlive the view).
     * @param s0   Start global arc length.
     * @param s1   End global arc length (strictly greater than s0).
     * @throws std::invalid_argument for non-finite or degenerate intervals.
     */
    PathIntervalView(const tether::motion::PiecewiseNurbsPath& path,
                     double s0, double s1);

    double s0() const { return s0_; }
    double s1() const { return s1_; }
    double length() const { return s1_ - s0_; }
    const tether::motion::PiecewiseNurbsPath& path() const { return *path_; }

    /** @brief Position at a global arc length (clamped to the path). */
    tether::motion::RVec evaluatePosition(double globalS) const;

    tether::motion::RVec begin() const { return evaluatePosition(s0_); }
    tether::motion::RVec end() const { return evaluatePosition(s1_); }

    /** @brief One piece-span of the interval. */
    struct PieceSpan {
        std::size_t pieceIndex = 0;
        double globalS0 = 0.0;
        double globalS1 = 0.0;
        double localS0 = 0.0;  // local arc length inside this input piece
        double localS1 = 0.0;

        // Exactly one of these is used. `trimmed` is optional because only
        // boundary pieces are copied. Do not store a raw pointer to the
        // optional's contents as a field: moving this object into a vector
        // would leave that pointer dangling. Compute it in active() instead.
        const tether::motion::NurbsCurve* wholePiece = nullptr;
        std::optional<tether::motion::NurbsCurve> trimmed;

        const tether::motion::NurbsCurve* active() const {
            return trimmed ? &*trimmed : wholePiece;
        }

        bool isPartial = false;
    };

    /** @brief Enumerate contiguous spans covering `[s0,s1]`. */
    std::vector<PieceSpan> spans() const;

private:
    const tether::motion::PiecewiseNurbsPath* path_ = nullptr;
    double s0_ = 0.0;
    double s1_ = 0.0;
};

} // namespace GCodeExport
