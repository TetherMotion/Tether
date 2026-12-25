/**
 * @file LeastSquaresBSplineFitter.hpp
 * @brief Least-squares clamped B-spline fit with pinned endpoints
 *
 * @details
 * Extraction of the original `PathRecompressor` fitting machinery — the
 * numerics are copied unchanged:
 *
 * - Knot vector from Piegl & Tiller eq. 9.68–9.69, interior knots
 *   deduplicated to strictly increasing values (a raw formula knot equal to
 *   an existing one would produce multiplicity > degree+1 and 0/0 basis
 *   values).
 * - Normal equations solved by dense Gaussian elimination with partial
 *   pivoting; both endpoints are pinned and folded into the right-hand side,
 *   so consecutive output pieces are G0-connected bitwise at span
 *   boundaries.
 * - Control points grow as `ncp = min(maxControlPoints, ncp*2)` until
 *   certification passes or the cap is reached.
 */
#pragma once

#include "tether/motion_planner/geometry/recompress/SpanFitter.hpp"

#include <cstddef>

namespace tether::motion::recompress {

/**Tunables for LeastSquaresBSplineFitter. */
struct BSplineFitConfig {
    int degree = 3;                      ///< fitted piece degree (1..6)
    std::size_t maxControlPoints = 48;   ///< CP cap before the span is split
    std::size_t initialControlPoints = 0;///< 0 → max(degree+5, 8) (legacy)
};

class LeastSquaresBSplineFitter final : public ISpanFitter {
public:
    explicit LeastSquaresBSplineFitter(BSplineFitConfig cfg = {})
        : cfg_(cfg) {}

    FitOutcome tryFit(const SpanInput& span, double tolerance,
                      const HausdorffCertifier& certifier) const override;
    std::string_view name() const override { return "bspline"; }

    /**A degree-p fit needs at least p+2 vertices to be constrained. */
    std::size_t minVertices() const override {
        return static_cast<std::size_t>(cfg_.degree) + 2;
    }

    const BSplineFitConfig& config() const noexcept { return cfg_; }

private:
    BSplineFitConfig cfg_;
};

} // namespace tether::motion::recompress
