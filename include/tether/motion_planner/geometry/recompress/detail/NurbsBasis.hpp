/**
 * @file NurbsBasis.hpp
 * @brief Internal B-spline basis helpers shared by the recompression kernel
 *
 * @details
 * `findSpan` / `basisFunctions` are Piegl & Tiller algorithms A2.1 / A2.2.
 * They are needed by both `HausdorffCertifier` (local derivative bound) and
 * `LeastSquaresBSplineFitter` (normal equations), so they live here as
 * `inline` functions with internal usage semantics.
 *
 * The scratch arrays in `basisFunctions` are fixed at size 8, which limits
 * the supported degree to 7 (the pipeline validates degree ≤ 6).
 *
 * This is not public API — include it only from the recompress kernel.
 */
#pragma once

#include <cstddef>
#include <vector>

namespace tether::motion::recompress::detail {

/** Absolute numerical floor used across the recompression kernel. */
inline constexpr double kTol = 1e-14;

/**
 * @brief Index of the knot span containing `u` (Piegl & Tiller A2.1).
 * @param knots Knot vector (non-decreasing).
 * @param degree Curve degree p.
 * @param u Parameter value.
 * @param ncp Number of control points (n+1 in the reference).
 * @return Span index in [degree, ncp-1].
 */
inline int findSpan(const std::vector<double>& knots, int degree, double u,
                    int ncp) {
    const int n = ncp - 1;
    if (u >= knots[n + 1]) return n;
    if (u <= knots[degree]) return degree;
    int lo = degree, hi = n + 1, mid = (lo + hi) / 2;
    while (u < knots[mid] || u >= knots[mid + 1]) {
        if (u < knots[mid]) hi = mid; else lo = mid;
        mid = (lo + hi) / 2;
    }
    return mid;
}

/**
 * @brief Non-zero basis functions at `u` (Piegl & Tiller A2.2).
 * @param span Span index from findSpan().
 * @param u Parameter value.
 * @param degree Curve degree p (must be ≤ 7).
 * @param knots Knot vector.
 * @param N Output array of size degree+1 (caller-owned).
 */
inline void basisFunctions(int span, double u, int degree,
                           const std::vector<double>& knots,
                           double* N /* size degree+1 */) {
    double left[8], right[8];
    N[0] = 1.0;
    for (int j = 1; j <= degree; ++j) {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        double saved = 0.0;
        for (int r = 0; r < j; ++r) {
            double temp = N[r] / (right[r + 1] + left[j - r]);
            N[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        N[j] = saved;
    }
}

} // namespace tether::motion::recompress::detail
