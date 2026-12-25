/**
 * @file test_mesh_inflation.cpp
 * @brief Tests for conservative node inflation (ring dilation):
 *        composition enumeration completeness, inflation monotonicity,
 *        the conservative upper-bound property on smooth functions,
 *        lattice sampling coverage, margin behavior.
 */

#include "mesh/AdaptiveRefinement.hpp"
#include "mesh/MeshInflation.hpp"
#include "mesh/MeshInterpolation.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <random>
#include <set>

using tether::mesh::AdaptiveRefineConfig;
using tether::mesh::DelaunayMesh;
using tether::mesh::InflationConfig;
using tether::mesh::MeshInterpScheme;
using tether::mesh::MeshInterpolator;
using tether::mesh::VecD;
using tether::mesh::detail::forEachComposition;
using tether::mesh::inflateConservative;
using tether::mesh::refineAdaptive;

namespace {

template <int Dim>
double gaussianPeak(const VecD<Dim>& x, const VecD<Dim>& ctr, double sigma) {
    return std::exp(-(x - ctr).squaredNorm() / (2.0 * sigma * sigma));
}

} // namespace

// --- Composition enumeration ------------------------------------------

TEST(CompositionEnum, CountsMatchBinomial) {
    // C(k+NV-1, NV-1) compositions for k into NV parts.
    auto binom = [](int n, int r) {
        long long v = 1;
        for (int i = 0; i < r; ++i)
            v = v * (n - i) / (i + 1);
        return v;
    };
    for (int k = 1; k <= 5; ++k) {
        int count = 0;
        forEachComposition<3>(k, [&](const std::array<int, 3>&) { ++count; });
        EXPECT_EQ(count, binom(k + 2, 2)) << "k=" << k;
    }
    int count4 = 0;
    forEachComposition<4>(3, [&](const std::array<int, 4>&) { ++count4; });
    EXPECT_EQ(count4, 20); // C(3+3,3)
}

TEST(CompositionEnum, AllUniqueAndSumCorrect) {
    std::set<std::array<int, 3>> seen;
    forEachComposition<3>(4, [&](const std::array<int, 3>& comp) {
        EXPECT_EQ(comp[0] + comp[1] + comp[2], 4);
        for (int c : comp)
            EXPECT_GE(c, 0);
        EXPECT_TRUE(seen.insert(comp).second) << "duplicate composition";
    });
    EXPECT_EQ(seen.size(), 15u); // C(4+2,2)
}

// --- Inflation ---------------------------------------------------------

TEST(Inflation2D, MonotonicNeverDecreases) {
    auto f = [](const VecD<2>& x) {
        return std::sin(5.0 * x[0]) * std::cos(5.0 * x[1]);
    };
    AdaptiveRefineConfig<2> rcfg;
    rcfg.tolAbs = 1e-2;
    rcfg.tolRel = 1e-2;
    auto res = refineAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, nullptr, rcfg);
    std::vector<double> before = res.values;
    inflateConservative<2>(res.mesh, res.values, f, {});
    ASSERT_EQ(before.size(), res.values.size());
    for (size_t v = 0; v < before.size(); ++v)
        EXPECT_GE(res.values[v], before[v] - 1e-15) << "vertex " << v;
}

TEST(Inflation2D, InteriorPeakCaptured) {
    // Gaussian peak centered in the domain on a COARSE mesh: the peak
    // interior value (1.0) far exceeds any vertex-adjacent value where
    // the gaussian has decayed. Without inflation the interpolant
    // underestimates massively near the peak; with inflation it must
    // dominate the function everywhere.
    const VecD<2> ctr(0.5, 0.5);
    auto f = [&](const VecD<2>& x) { return gaussianPeak<2>(x, ctr, 0.05); };
    AdaptiveRefineConfig<2> rcfg;
    rcfg.tolAbs = 1e-3;
    rcfg.tolRel = 1e-3;
    rcfg.maxVertices = 800;
    auto res = refineAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, nullptr, rcfg);

    // Sanity: WITHOUT inflation there are samples where the raw
    // interpolant underestimates the function by a wide margin.
    {
        MeshInterpolator<2> raw(res.mesh, res.values);
        std::mt19937 rng(7);
        std::uniform_real_distribution<double> dist(0.0, 1.0);
        double maxUnder = 0.0;
        for (int i = 0; i < 2000; ++i) {
            VecD<2> q(dist(rng), dist(rng));
            int hint = -1;
            maxUnder = std::max(maxUnder,
                                f(q) - raw.eval(q, MeshInterpScheme::SimplexLinear, hint));
        }
        EXPECT_GT(maxUnder, 1e-3)
            << "test is meaningless if the raw interpolant never underestimates";
    }

    inflateConservative<2>(res.mesh, res.values, f, {});

    MeshInterpolator<2> interp(res.mesh, res.values);
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    double maxUnder = -1e30;
    for (int i = 0; i < 4000; ++i) {
        VecD<2> q(dist(rng), dist(rng));
        int hint = -1;
        maxUnder =
            std::max(maxUnder,
                     f(q) - interp.eval(q, MeshInterpScheme::SimplexLinear, hint));
    }
    // After inflation the interpolant dominates the function at all
    // validation samples (up to lattice-sampling resolution — the
    // gaussian sigma 0.05 is wide relative to the refined cell sizes).
    EXPECT_LE(maxUnder, 1e-9) << "maxUnderestimation=" << maxUnder;
}

TEST(Inflation2D, LatticeSamplesAreDominatedExactly) {
    // The hard guarantee of the construction: the inflated interpolant
    // dominates every value at every lattice point used during
    // inflation. Verify by re-evaluating at the simplex centroids
    // (lattice order >= 3 includes centroids in 2D).
    auto f = [](const VecD<2>& x) {
        return std::sin(4.0 * x[0]) + std::cos(4.0 * x[1]) + x[0] * x[1];
    };
    AdaptiveRefineConfig<2> rcfg;
    rcfg.tolAbs = 5e-3;
    rcfg.tolRel = 5e-3;
    auto res = refineAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, nullptr, rcfg);
    // Lattice order 6 samples both edge midpoints (weight 3/6 = 1/2)
    // and the centroid (weight 2/6 = 1/3) EXACTLY — the domination
    // guarantee is sharp only at exact lattice points (order 3 misses
    // edge midpoints, order 2 misses centroids).
    InflationConfig<2> icfg;
    icfg.latticeOrder = 6;
    inflateConservative<2>(res.mesh, res.values, f, icfg);

    MeshInterpolator<2> interp(res.mesh, res.values);
    for (int s : res.mesh.activeSimplices()) {
        const auto& sm = res.mesh.simplices()[s];
        // centroid (lattice order-3 point in 2D)
        VecD<2> c = VecD<2>::Zero();
        for (int i = 0; i < 3; ++i)
            c += res.mesh.point(sm.verts[i]);
        c /= 3.0;
        int hint = s;
        const double got = interp.eval(c, MeshInterpScheme::SimplexLinear, hint);
        EXPECT_GE(got + 1e-12, f(c)) << "centroid of simplex " << s;
        // edge midpoints (lattice order-2 points)
        for (int i = 0; i < 3; ++i)
            for (int j = i + 1; j < 3; ++j) {
                VecD<2> m = 0.5 * (res.mesh.point(sm.verts[i]) +
                                   res.mesh.point(sm.verts[j]));
                hint = s;
                const double gm =
                    interp.eval(m, MeshInterpScheme::SimplexLinear, hint);
                EXPECT_GE(gm + 1e-12, f(m))
                    << "edge midpoint simplex " << s;
            }
    }
}

TEST(Inflation2D, MarginsAreApplied) {
    auto f = [](const VecD<2>& x) { return 1.0 + x[0]; };
    DelaunayMesh<2> mesh(VecD<2>(0, 0), VecD<2>(1, 1));
    std::vector<double> values(mesh.vertexCount());
    for (int v = 0; v < mesh.vertexCount(); ++v)
        values[v] = f(mesh.point(v));
    InflationConfig<2> icfg;
    icfg.marginRel = 0.1;
    icfg.marginAbs = 0.01;
    inflateConservative<2>(mesh, values, f, icfg);
    // max value anywhere: f at (1,1)=2; inflated corners must carry at
    // least 2 + 0.2 + 0.01 where incident to the hot simplex.
    double mx = 0;
    for (double v : values)
        mx = std::max(mx, v);
    EXPECT_GE(mx, 2.0 + 0.2 + 0.01 - 1e-12);
}

TEST(Inflation3D, ConservativeOnSmoothFunction) {
    auto f = [](const VecD<3>& x) {
        return (x[0] * x[0] + x[1] * x[2] + 0.5 * x[2] * x[2]) *
               std::exp(-2.0 * (x[0] + x[1] + x[2]));
    };
    AdaptiveRefineConfig<3> rcfg;
    rcfg.tolAbs = 1e-3;
    rcfg.tolRel = 1e-3;
    rcfg.maxVertices = 3000;
    rcfg.maxEvaluations = 60000;
    auto res = refineAdaptive<3>(VecD<3>(0, 0, 0), VecD<3>(1, 1, 1), f, nullptr,
                                 rcfg);
    ASSERT_TRUE(res.converged) << res.terminationReason;
    inflateConservative<3>(res.mesh, res.values, f, {});
    MeshInterpolator<3> interp(res.mesh, res.values);
    std::mt19937 rng(11);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    double maxUnder = -1e30;
    for (int i = 0; i < 3000; ++i) {
        VecD<3> q(dist(rng), dist(rng), dist(rng));
        int hint = -1;
        maxUnder =
            std::max(maxUnder,
                     f(q) - interp.eval(q, MeshInterpScheme::SimplexLinear, hint));
    }
    EXPECT_LE(maxUnder, 1e-9) << "maxUnderestimation=" << maxUnder;
}
