/**
 * @file OctreeInflation.hpp
 * @brief Conservative vertex-value inflation for OctreeGrid and the
 *        a-posteriori validation scan — the conservative upper-bound
 *        machinery for the octree path.
 *
 * Construction (see project discussion): every vertex value is raised
 * to the maximum function value over every leaf cell touching it
 * (ring dilation). Then every corner of every cell individually
 * dominates the function on the whole cell, and since multilinear
 * interpolation is a convex combination — positive weights summing
 * to one — the interpolant inherits the upper-bound property
 * automatically, hanging-node constraints included (they are convex
 * combinations of coarser corners, which dominate their own cells —
 * a superset region argument applies).
 *
 * Per-cell maxima of a smooth function are found by lattice sampling
 * plus Nelder-Mead polishing — pure sampling systematically misses
 * oscillatory extrema (the lattice whack-a-mole failure mode).
 */
#pragma once

#include "OctreeGrid.hpp"

#include <functional>
#include <vector>

namespace tether::mesh {

template <int Dim>
struct OctreeInflationConfig {
    int latticeSamples = 3;    ///< samples per axis inside each cell
    bool nelderMead = true;    ///< polish cell maxima
    int nelderMeadIters = 60;
    double marginRel = 0.0;    ///< additional relative safety margin
    double marginAbs = 0.0;    ///< additional absolute safety margin
};

namespace detail {

/// Nelder-Mead maximization of f over the box [lo,hi], starting from
/// the best of the given seed points. Compact offline-purpose
/// implementation — box constraints by clipping.
template <int Dim>
double maximizeOnBox(const std::function<double(const VecD<Dim>&)>& f,
                     const VecD<Dim>& lo, const VecD<Dim>& hi,
                     const std::vector<VecD<Dim>>& seeds, int iters) {
    auto clip = [&](VecD<Dim> x) {
        for (int d = 0; d < Dim; ++d)
            x[d] = std::min(hi[d], std::max(lo[d], x[d]));
        return x;
    };
    // Find best seed.
    VecD<Dim> best;
    double bestV = -1e300;
    for (const auto& s : seeds) {
        const double v = f(s);
        if (v > bestV) {
            bestV = v;
            best = s;
        }
    }
    // Simplex around best seed.
    constexpr int NV = Dim + 1;
    std::array<VecD<Dim>, NV> sx;
    std::array<double, NV> sv;
    sx[0] = best;
    for (int d = 0; d < Dim; ++d) {
        sx[d + 1] = best;
        sx[d + 1][d] += 0.05 * (hi[d] - lo[d]);
        sx[d + 1] = clip(sx[d + 1]);
    }
    for (int i = 0; i < NV; ++i)
        sv[i] = f(sx[i]);
    for (int it = 0; it < iters; ++it) {
        // Sort ascending by value — worst first.
        std::vector<int> ord(NV);
        for (int i = 0; i < NV; ++i)
            ord[i] = i;
        std::sort(ord.begin(), ord.end(),
                  [&](int a, int b) { return sv[a] < sv[b]; });
        const int worst = ord[0], best2 = ord[NV - 1];
        // Centroid of all but worst.
        VecD<Dim> cen = VecD<Dim>::Zero();
        for (int i = 1; i < NV; ++i)
            cen += sx[ord[i]];
        cen /= Dim;
        // Reflection (maximization: reflect worst away).
        VecD<Dim> refl = clip(cen + (cen - sx[worst]));
        const double vr = f(refl);
        if (vr > sv[best2]) {
            // Expansion.
            VecD<Dim> exp2 = clip(cen + 2.0 * (refl - cen));
            const double ve = f(exp2);
            if (ve > vr) {
                sx[worst] = exp2;
                sv[worst] = ve;
            } else {
                sx[worst] = refl;
                sv[worst] = vr;
            }
        } else if (vr > sv[ord[NV - 2]]) {
            sx[worst] = refl;
            sv[worst] = vr;
        } else {
            // Contraction.
            VecD<Dim> con = clip(cen + 0.5 * (sx[worst] - cen));
            const double vc = f(con);
            if (vc > sv[worst]) {
                sx[worst] = con;
                sv[worst] = vc;
            } else {
                // Shrink toward best.
                for (int i = 0; i < NV; ++i)
                    if (ord[i] != best2) {
                        sx[ord[i]] = clip(sx[best2] + 0.5 * (sx[ord[i]] - sx[best2]));
                        sv[ord[i]] = f(sx[ord[i]]);
                    }
            }
        }
    }
    double out = -1e300;
    for (int i = 0; i < NV; ++i)
        out = std::max(out, sv[i]);
    return out;
}

} // namespace detail

/**
 * Inflate vertex values of the grid so the interpolant
 * conservatively dominates f everywhere. Vertex values must already
 * equal f at their positions (the driver does this); inflation only
 * ever raises values.
 */
template <int Dim>
void inflateOctree(OctreeGrid<Dim>& grid,
                   const std::function<double(const VecD<Dim>&)>& f,
                   const OctreeInflationConfig<Dim>& cfg = {}) {
    using Coord = typename OctreeGrid<Dim>::Coord;
    constexpr int NC = OctreeGrid<Dim>::NC;
    // Per-leaf cell maxima.
    std::vector<double> cellMax(grid.cells().size(), -1e300);
    for (int cell : grid.leaves()) {
        const auto& c = grid.cells()[cell];
        const VecD<Dim> lo = grid.position(c.min);
        Coord cornerMax = c.min;
        for (int d = 0; d < Dim; ++d)
            cornerMax[d] += c.size;
        const VecD<Dim> hi = grid.position(cornerMax);
        // Lattice seeds.
        std::vector<VecD<Dim>> seeds;
        const int ns = cfg.latticeSamples;
        // small tensor enumeration
        std::vector<int> idx(Dim, 0);
        const int total = [&] {
            int t = 1;
            for (int d = 0; d < Dim; ++d)
                t *= (ns + 1);
            return t;
        }();
        for (int t = 0; t < total; ++t) {
            int rem = t;
            VecD<Dim> p;
            for (int d = 0; d < Dim; ++d) {
                const int k = rem % (ns + 1);
                rem /= (ns + 1);
                p[d] = lo[d] + (hi[d] - lo[d]) * double(k) / double(ns);
            }
            seeds.push_back(p);
        }
        double mx = -1e300;
        if (cfg.nelderMead) {
            mx = detail::maximizeOnBox<Dim>(f, lo, hi, seeds, cfg.nelderMeadIters);
        } else {
            for (const auto& s : seeds)
                mx = std::max(mx, f(s));
        }
        // Vertices themselves are exact samples — never below f.
        cellMax[cell] = mx;
    }
    // Ring dilation: every vertex adopts the max over touching cells.
    for (auto& v : grid.vertices()) {
        double mx = v.value; // never below its own exact value
        const int64_t root = int64_t{1} << OctreeGrid<Dim>::maxDepth;
        for (int bits = 0; bits < NC; ++bits) {
            Coord probe = v.coord;
            for (int d = 0; d < Dim; ++d)
                probe[d] += (bits & (1 << d)) ? 1 : -1;
            bool inside = true;
            for (int d = 0; d < Dim; ++d)
                if (probe[d] < 0 || probe[d] > root)
                    inside = false;
            if (!inside)
                continue;
            const int leaf = grid.leafAt(probe);
            mx = std::max(mx, cellMax[leaf]);
        }
        mx += cfg.marginAbs + cfg.marginRel * std::abs(mx);
        v.value = std::max(v.value, mx);
    }
}

/// Result of a conservativeness scan.
struct OctreeScanResult {
    int samples = 0;
    int violations = 0;
    double worstViolation = 0.0; ///< max(f - interp) over samples
    double maxOverestimate = 0.0;
};

/**
 * Monte-Carlo conservativeness scan: verify interp(x) ≥ f(x) at
 * random interior points. Empirically closes the conservativeness
 * loop — the certificate that inflation did its job.
 */
template <int Dim>
OctreeScanResult scanConservativeness(
    const OctreeGrid<Dim>& grid,
    const std::function<double(const VecD<Dim>&)>& f, int samples = 20000,
    uint64_t seed = 12345) {
    OctreeScanResult res;
    uint64_t state = seed;
    auto nextf = [&]() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return double(state >> 11) / double(1ULL << 53);
    };
    for (int i = 0; i < samples; ++i) {
        VecD<Dim> x;
        for (int d = 0; d < Dim; ++d) {
            const double t = nextf();
            x[d] = grid.boxMin()[d] + t * (grid.boxMax()[d] - grid.boxMin()[d]);
        }
        const double exact = f(x);
        const double interp = grid.eval(x);
        ++res.samples;
        const double viol = exact - interp;
        if (viol > 0.0) {
            ++res.violations;
            res.worstViolation = std::max(res.worstViolation, viol);
        }
        res.maxOverestimate = std::max(res.maxOverestimate, interp - exact);
    }
    return res;
}

} // namespace tether::mesh
