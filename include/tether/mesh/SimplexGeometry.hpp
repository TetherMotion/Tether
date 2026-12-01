/**
 * @file SimplexGeometry.hpp
 * @brief Dimension-generic simplex geometry primitives for the mesh
 *        component: circumsphere, barycentric coordinates, volume and
 *        orientation — the exact-arithmetic-free foundations every
 *        algorithm in this component builds on.
 *
 * Everything here is plain double-precision linear algebra on small
 * fixed-size Eigen types. No exact predicates: callers that need
 * robustness guarantees must scale inputs to O(1) magnitudes and use
 * the tolerance-aware predicates (inCircumsphere etc.) rather than
 * raw comparisons.
 */
#pragma once

#include <Eigen/Dense>

#include <array>
#include <cmath>

namespace tether::mesh {

/// Fixed-dimension point type used throughout the mesh component.
template <int Dim>
using VecD = Eigen::Matrix<double, Dim, 1>;

/// Vertices of one Dim-simplex: Dim+1 points.
template <int Dim>
using SimplexVerts = std::array<VecD<Dim>, Dim + 1>;

/**
 * Barycentric coordinates of x w.r.t. the simplex vertices.
 *
 * Solves E·λ₁..d = x − p₀ with E = [p₁−p₀ … p_d−p₀] and λ₀ = 1−Σλᵢ.
 * Returns false if the edge matrix is numerically singular (degenerate
 * simplex — caller must treat the query as not-inside). Coordinates
 * are returned in `lambda` in vertex order.
 */
template <int Dim>
inline bool barycentricCoordinates(const SimplexVerts<Dim>& v,
                                   const VecD<Dim>& x,
                                   std::array<double, Dim + 1>& lambda) {
    Eigen::Matrix<double, Dim, Dim> E;
    for (int i = 0; i < Dim; ++i)
        E.col(i) = v[i + 1] - v[0];
    const VecD<Dim> rhs = x - v[0];
    Eigen::FullPivLU<Eigen::Matrix<double, Dim, Dim>> lu(E);
    if (!lu.isInvertible())
        return false;
    const VecD<Dim> tail = lu.solve(rhs);
    double sum = 0.0;
    for (int i = 0; i < Dim; ++i) {
        lambda[i + 1] = tail[i];
        sum += tail[i];
    }
    lambda[0] = 1.0 - sum;
    return true;
}

/**
 * Circumsphere of a simplex: center `center`, squared radius `r2`.
 *
 * The center solves 2(pᵢ−p₀)·c = |pᵢ|²−|p₀|² for i = 1..Dim — a Dim×Dim
 * linear system. Returns false for a degenerate (singular) simplex.
 */
template <int Dim>
inline bool circumsphere(const SimplexVerts<Dim>& v, VecD<Dim>& center,
                         double& r2) {
    Eigen::Matrix<double, Dim, Dim> A;
    VecD<Dim> b;
    for (int i = 0; i < Dim; ++i) {
        A.row(i) = 2.0 * (v[i + 1] - v[0]).transpose();
        b[i] = v[i + 1].squaredNorm() - v[0].squaredNorm();
    }
    Eigen::FullPivLU<Eigen::Matrix<double, Dim, Dim>> lu(A);
    if (!lu.isInvertible())
        return false;
    center = lu.solve(b);
    r2 = (center - v[0]).squaredNorm();
    return true;
}

/**
 * Signed volume numerator: det of the edge matrix [p₁−p₀ … p_d−p₀].
 * Sign encodes orientation; dividing by Dim! yields the signed volume.
 */
template <int Dim>
inline double orientationDet(const SimplexVerts<Dim>& v) {
    Eigen::Matrix<double, Dim, Dim> E;
    for (int i = 0; i < Dim; ++i)
        E.col(i) = v[i + 1] - v[0];
    if constexpr (Dim == 1)
        return E(0, 0);
    else if constexpr (Dim == 2)
        return E(0, 0) * E(1, 1) - E(0, 1) * E(1, 0);
    else if constexpr (Dim == 3)
        return E(0, 0) * (E(1, 1) * E(2, 2) - E(1, 2) * E(2, 1)) -
               E(0, 1) * (E(1, 0) * E(2, 2) - E(1, 2) * E(2, 0)) +
               E(0, 2) * (E(1, 0) * E(2, 1) - E(1, 1) * E(2, 0));
    else
        return E.determinant();
}

/// Factorial for volume normalization.
constexpr int factorial(int n) {
    return n <= 1 ? 1 : n * factorial(n - 1);
}

/// Unsigned volume of a simplex.
template <int Dim>
inline double simplexVolume(const SimplexVerts<Dim>& v) {
    return std::abs(orientationDet(v)) /
           static_cast<double>(factorial(Dim));
}

/**
 * In-circumsphere predicate with relative tolerance.
 * True when |p − cc|² < r2·(1 + tol). The small positive tolerance
 * treats borderline (cospherical) configurations as "inside" — for
 * Bowyer-Watson that tie-break is harmless: any triangulation of a
 * cospherical cavity is equally Delaunay.
 */
inline bool inCircumsphere(double dist2, double r2, double tol = 1e-12) {
    return dist2 < r2 * (1.0 + tol);
}

} // namespace tether::mesh
