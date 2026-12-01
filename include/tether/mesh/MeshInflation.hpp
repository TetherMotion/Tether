/**
 * @file MeshInflation.hpp
 * @brief Conservative node inflation (ring dilation) turning a mesh
 *        interpolant into an upper bound of the sampled function.
 *
 * ## Why inflation is necessary
 *
 * Piecewise-linear interpolation of exact vertex values is NOT an
 * upper bound of the function inside a cell: any interior bump
 * (curvature, localized peak) protrudes above the interpolant. For
 * upper-bound applications — the uncertainty-quantification use case,
 * where the interpolant must conservatively dominate the true
 * uncertainty measure everywhere — plain interpolation is worthless
 * exactly where it matters.
 *
 * ## The construction
 *
 * 1. **Per-simplex sample maximum**: the function is evaluated on a
 *    barycentric lattice inside every simplex (vertices, edge
 *    midpoints, interior points up to configurable order). The simplex
 *    maximum M_s is the largest sampled value.
 * 2. **Ring dilation**: every vertex value is raised to the maximum
 *    M_s over all simplices incident to it. After dilation, EVERY
 *    corner value of a simplex individually bounds the whole simplex
 *    (as far as the samples captured it).
 * 3. **Convex-combination inheritance**: simplex-linear and natural-
 *    neighbor interpolation are convex combinations — positive weights
 *    summing to one. A convex combination of values that each
 *    individually upper-bound the cell is itself an upper bound.
 *    Conservativeness therefore holds for every interpolation scheme
 *    in this library WITHOUT any scheme-specific reasoning.
 *
 * ## Honest limits — and how the loop is closed
 *
 * No finite sampling can certify the true interior maximum of an
 * arbitrary function. What this construction guarantees exactly:
 * the inflated interpolant dominates every value sampled during
 * inflation, everywhere. Interior extrema narrower than the sampling
 * lattice can still be missed — which is why inflation is designed
 * to compose with the Monte-Carlo validation scan: violations found
 * there feed back as refinement points, empirically closing the
 * conservativeness loop over the whole domain. The optional margins
 * cover residual estimation error by a controlled amount.
 *
 * Inflation is monotone: vertex values only ever increase. The price
 * is exactness at nodes (the inflated interpolant no longer
 * interpolates the raw samples) and overestimation spreading one ring
 * beyond each hot simplex — the documented cost of a hard guarantee.
 */
#pragma once

#include "DelaunayMesh.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

namespace tether::mesh {

template <int Dim>
struct InflationConfig {
    /// Barycentric lattice order per simplex: points (i_0..i_Dim)/k
    /// with sum i_j = k, count C(k+Dim, Dim). Order 1 = vertices only,
    /// 2 adds edge midpoints, 3 adds face-interior points (centroid
    /// in 2D). The lattice seeds the maximization; higher orders
    /// matter only when nelderMead is off.
    int latticeOrder = 2;
    /// Nelder-Mead polish of the simplex maximum (recommended). Pure
    /// lattice sampling systematically misses interior/edge extrema of
    /// oscillatory functions — the validation scan then plays
    /// whack-a-mole, each repair round shifting the sample lattice
    /// rather than closing the conservativeness gap. Maximization
    /// finds the actual extremum for smooth functions.
    bool nelderMead = true;
    /// Iteration budget for the Nelder-Mead polish per simplex.
    int nelderMeadIters = 60;
    /// Multiplicative safety margin on the simplex maximum. Covers
    /// interior extrema the lattice missed, in expectation over
    /// smooth functions.
    double marginRel = 0.0;
    /// Additive safety margin on the simplex maximum.
    double marginAbs = 0.0;
};

namespace detail {

/**
 * Enumerate compositions of k into NV non-negative parts, invoking
 * cb(comp) for each. Lexicographic stars-and-bars odometer: starts at
 * {k,0,...,0}, each step moves one unit from the rightmost nonzero
 * slot j < NV-1 into slot j+1 after consolidating the tail — complete
 * and duplicate-free (verified in unit tests).
 */
template <int NV, typename Cb>
inline void forEachComposition(int k, Cb&& cb) {
    std::array<int, NV> comp{};
    comp[0] = k;
    while (true) {
        cb(comp);
        if (comp[NV - 1] == k)
            break; // terminal state: all units in the last slot
        // Rightmost nonzero slot before the last.
        int j = NV - 2;
        while (comp[j] == 0)
            --j;
        const int tail = comp[NV - 1];
        comp[NV - 1] = 0;
        comp[j] -= 1;
        comp[j + 1] = tail + 1;
    }
}

/**
 * Maximize f over a simplex by Nelder-Mead polishing in Cartesian
 * space, seeded from the best of given seed points. Iterates are
 * constrained to the simplex by barycentric clipping (negative
 * weights clamped to zero and renormalized) — projection slightly
 * breaks strict Nelder-Mead contraction theory, but the maximization
 * here is a polish step on small simplices with smooth functions,
 * where it converges reliably within a few dozen evaluations.
 *
 * Why maximization rather than denser sampling: any fixed lattice
 * samples the simplex maximum only up to lattice spacing, and
 * oscillatory interior/edge extrema systematically slip between
 * lattice points — the validation scan then plays whack-a-mole,
 * each repair round shifting the lattice rather than closing the
 * gap. Maximization finds the actual extremum, ending the mole.
 */
template <int Dim, typename F>
inline double simplexMaxNelderMead(const SimplexVerts<Dim>& sv, F&& f,
                                   const std::vector<VecD<Dim>>& seeds,
                                   int maxIter = 60) {
    using Vec = VecD<Dim>;
    constexpr int NV = Dim + 1;

    auto clampInto = [&](Vec x) {
        // Barycentric clipping: negative weights to zero, renormalize
        // the rest. Iterated twice handles pathological cases.
        for (int pass = 0; pass < 2; ++pass) {
            std::array<double, NV> lam;
            if (!barycentricCoordinates<Dim>(sv, x, lam))
                break;
            bool neg = false;
            double sum = 0.0;
            for (double& l : lam) {
                if (l < 0.0) {
                    l = 0.0;
                    neg = true;
                }
                sum += l;
            }
            if (!neg)
                break;
            if (sum <= 0.0)
                return sv[0];
            x = Vec::Zero();
            for (int i = 0; i < NV; ++i)
                x += (lam[i] / sum) * sv[i];
        }
        return x;
    };
    auto evalC = [&](const Vec& x) { return f(clampInto(x)); };

    // Seed: best seed point.
    Vec best = seeds.empty() ? sv[0] : seeds[0];
    double bestF = evalC(best);
    for (const Vec& s : seeds) {
        const double fs = evalC(s);
        if (fs > bestF) {
            bestF = fs;
            best = s;
        }
    }

    // Nelder-Mead simplex in Cartesian space, scale from the simplex
    // size (small: this is a polish, not a global search).
    double scale = 0.0;
    for (int i = 0; i < NV; ++i)
        scale = std::max(scale, (sv[i] - sv[0]).norm());
    scale *= 0.15;
    if (scale == 0.0)
        return bestF;

    std::array<Vec, NV> pts;
    std::array<double, NV> vals;
    pts[0] = best;
    for (int i = 0; i < Dim; ++i) {
        pts[i + 1] = best;
        pts[i + 1][i] += scale;
    }
    for (int i = 0; i < NV; ++i)
        vals[i] = evalC(pts[i]);

    auto order = [&]() {
        std::array<int, NV> idx;
        for (int i = 0; i < NV; ++i)
            idx[i] = i;
        std::sort(idx.begin(), idx.end(),
                  [&](int a, int b) { return vals[a] > vals[b]; }); // descending: max first
        return idx;
    };

    for (int iter = 0; iter < maxIter; ++iter) {
        auto idx = order();
        // Convergence: spread small both in value and space.
        const double vspread = vals[idx[0]] - vals[idx[NV - 1]];
        const double xspread = (pts[idx[0]] - pts[idx[NV - 1]]).norm();
        if (xspread < 1e-10 * (1.0 + scale) && vspread < 1e-12 * (1.0 + std::abs(vals[idx[0]])))
            break;
        // Centroid of all but worst (worst = idx[NV-1], since descending).
        Vec cen = Vec::Zero();
        for (int i = 0; i < NV - 1; ++i)
            cen += pts[idx[i]];
        cen /= static_cast<double>(Dim);
        const Vec worst = pts[idx[NV - 1]];
        // Reflect (maximization: away from worst).
        Vec xr = clampInto(cen + (cen - worst));
        double fr = evalC(xr);
        if (fr > vals[idx[0]]) {
            // Expand.
            Vec xe = clampInto(cen + 2.0 * (xr - cen));
            double fe = evalC(xe);
            if (fe > fr) {
                pts[idx[NV - 1]] = xe;
                vals[idx[NV - 1]] = fe;
            } else {
                pts[idx[NV - 1]] = xr;
                vals[idx[NV - 1]] = fr;
            }
        } else if (fr > vals[idx[NV - 2]]) {
            pts[idx[NV - 1]] = xr;
            vals[idx[NV - 1]] = fr;
        } else {
            // Contract.
            Vec xc = clampInto(cen + 0.5 * (worst - cen));
            double fc = evalC(xc);
            if (fc > vals[idx[NV - 1]]) {
                pts[idx[NV - 1]] = xc;
                vals[idx[NV - 1]] = fc;
            } else {
                // Shrink toward best.
                for (int i = 1; i < NV; ++i) {
                    pts[idx[i]] = clampInto(pts[idx[0]] + 0.5 * (pts[idx[i]] - pts[idx[0]]));
                    vals[idx[i]] = evalC(pts[idx[i]]);
                }
            }
        }
    }
    auto idx = order();
    return vals[idx[0]];
}

} // namespace detail

/**
 * Inflate vertex values conservatively (ring dilation), in place.
 *
 * @param mesh    the triangulation
 * @param values  per-vertex values — typically exact function samples
 *                from the refinement; overwritten with inflated values
 * @param f       the function being bounded (sampled on the lattice)
 * @param cfg     lattice order and margins
 * @return        largest inflation ratio applied to any nonzero vertex
 *                value (diagnostic; 1.0 = nothing needed inflating)
 */
template <int Dim>
inline double inflateConservative(
    const DelaunayMesh<Dim>& mesh, std::vector<double>& values,
    const std::function<double(const VecD<Dim>&)>& f,
    const InflationConfig<Dim>& cfg = {}) {
    using Vec = VecD<Dim>;
    constexpr int NV = Dim + 1;

    // --- Per-simplex lattice maxima ------------------------------------
    std::vector<double> simplexMax(mesh.simplices().size(),
                                   -std::numeric_limits<double>::infinity());
    const int k = std::max(1, cfg.latticeOrder);
    for (int s : mesh.activeSimplices()) {
        const auto& sm = mesh.simplices()[s];
        double mx = -std::numeric_limits<double>::infinity();
        std::vector<Vec> seeds;
        detail::forEachComposition<NV>(k, [&](const std::array<int, NV>& comp) {
            Vec x = Vec::Zero();
            for (int j = 0; j < NV; ++j)
                x += (static_cast<double>(comp[j]) / static_cast<double>(k)) *
                     mesh.point(sm.verts[j]);
            mx = std::max(mx, f(x));
            seeds.push_back(x);
        });
        if (cfg.nelderMead) {
            SimplexVerts<Dim> sv;
            for (int i = 0; i < NV; ++i)
                sv[i] = mesh.point(sm.verts[i]);
            mx = std::max(mx, detail::simplexMaxNelderMead<Dim>(
                                  sv, f, seeds, cfg.nelderMeadIters));
        }
        mx += std::abs(mx) * cfg.marginRel + cfg.marginAbs;
        simplexMax[s] = mx;
    }

    // --- Ring dilation over incident simplices --------------------------
    const auto& incidence = mesh.vertexSimplices();
    double worstRatio = 1.0;
    for (int v = 0; v < mesh.vertexCount(); ++v) {
        double dil = values[v];
        for (int s : incidence[v])
            dil = std::max(dil, simplexMax[s]);
        if (values[v] != 0.0)
            worstRatio = std::max(worstRatio, dil / values[v]);
        else if (dil > 0.0)
            worstRatio = std::numeric_limits<double>::infinity();
        values[v] = dil;
    }
    return worstRatio;
}

} // namespace tether::mesh
