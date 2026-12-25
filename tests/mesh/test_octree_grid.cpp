// Tests for the octree grid adaptive-refinement path: integer-lattice
// geometry, hanging-node continuity, convexity (no fake extrema),
// RK45-style adaptive convergence, conservative inflation + scan.
#include <gtest/gtest.h>

#include "mesh/OctreeGrid.hpp"
#include "mesh/OctreeInflation.hpp"
#include "mesh/OctreeRefinement.hpp"

#include <cmath>
#include <sstream>

using namespace tether::mesh;

namespace {

double gauss2(const VecD<2>& x, double cx, double cy, double s) {
    const double dx = x[0] - cx, dy = x[1] - cy;
    return std::exp(-(dx * dx + dy * dy) / (2 * s * s));
}

/// The multi-feature test function that defeated the Delaunay path:
/// sharp + broad gaussian peaks plus boundary-reaching oscillation.
double multiPeak2(const VecD<2>& x) {
    return gauss2(x, 0.3, 0.3, 0.04) + 0.7 * gauss2(x, 0.7, 0.65, 0.07) +
           0.1 * std::sin(6.0 * x[0]) * std::cos(5.0 * x[1]);
}

} // namespace

TEST(OctreeGrid, LatticeLevelIntegerArithmetic) {
    using C2 = std::array<int64_t, 2>;
    constexpr int64_t M = 40;
    EXPECT_EQ(OctreeGrid<2>::latticeLevel(C2{int64_t{1} << M, 0}), 0);
    EXPECT_EQ(OctreeGrid<2>::latticeLevel(C2{int64_t{1} << (M - 1), 0}), 1);
    EXPECT_EQ(OctreeGrid<2>::latticeLevel(C2{int64_t{1} << (M - 2), int64_t{3} << (M - 3)}), 3);
    EXPECT_EQ(OctreeGrid<2>::latticeLevel(C2{0, 0}), 0);
}

TEST(OctreeGrid, RefineProducesGradedLeaves) {
    OctreeGrid<2> g(VecD<2>(0, 0), VecD<2>(1, 1));
    g.refine(g.leafAtPhysical(VecD<2>(0.1, 0.1)));
    g.refine(g.leafAtPhysical(VecD<2>(0.1, 0.1)));
    g.refine(g.leafAtPhysical(VecD<2>(0.1, 0.1)));
    // Grading: levels of leaves containing neighboring points differ
    // by at most... verify structural invariant over all leaf pairs
    // sharing an edge — approximate by scanning adjacent positions.
    int maxDiff = 0;
    for (int i = 0; i < 200; ++i) {
        const double x = 0.001 + 0.999 * i / 200.0;
        const int a = g.cells()[g.leafAtPhysical(VecD<2>(x, 0.3))].level;
        const int b = g.cells()[g.leafAtPhysical(VecD<2>(x + 0.001, 0.3))].level;
        maxDiff = std::max(maxDiff, std::abs(a - b));
    }
    EXPECT_LE(maxDiff, 2); // scan granularity — grading guarantees <=1 for true neighbors
}

TEST(OctreeGrid, LinearReproductionExact) {
    OctreeGrid<2> g(VecD<2>(0, 0), VecD<2>(1, 1));
    g.refine(g.leafAtPhysical(VecD<2>(0.1, 0.1)));
    g.refine(g.leafAtPhysical(VecD<2>(0.2, 0.2)));
    for (auto& v : g.vertices()) {
        const auto p = g.position(v.coord);
        v.value = 2.0 * p[0] + 3.0 * p[1] - 1.0;
    }
    double worst = 0;
    for (int i = 0; i < 500; ++i) {
        VecD<2> q(0.0005 + 0.999 * (i % 23) / 23.0, 0.0005 + 0.999 * (i / 23) / 22.0);
        worst = std::max(worst, std::abs(g.eval(q) - (2.0 * q[0] + 3.0 * q[1] - 1.0)));
    }
    EXPECT_LT(worst, 1e-12);
}

TEST(OctreeGrid, HangingNodesContinuousNoOvershoot) {
    OctreeGrid<2> g(VecD<2>(0, 0), VecD<2>(1, 1));
    g.refine(g.leafAtPhysical(VecD<2>(0.1, 0.1)));
    g.refine(g.leafAtPhysical(VecD<2>(0.1, 0.1)));
    ASSERT_GT([&] {
        int n = 0;
        for (const auto& v : g.vertices())
            if (v.hanging)
                ++n;
        return n;
    }(), 0);
    for (auto& v : g.vertices()) {
        const auto p = g.position(v.coord);
        v.value = p[0] * p[0] + p[1];
    }
    // Continuity: tiny steps across constraint faces — jumps bounded
    // by function slope times step.
    double maxJump = 0;
    for (double y = 0.05; y < 0.5; y += 0.013) {
        double prev = g.eval(VecD<2>(0.05, y));
        for (double x = 0.051; x < 0.5; x += 0.0002) {
            const double val = g.eval(VecD<2>(x, y));
            maxJump = std::max(maxJump, std::abs(val - prev));
            prev = val;
        }
    }
    EXPECT_LT(maxJump, 1e-3); // continuous: slope-bound at step scale
    // No overshoot: evals stay inside the global vertex-value range.
    double mn = 1e300, mx = -1e300, vmn = 1e300, vmx = -1e300;
    for (const auto& v : g.vertices()) {
        vmn = std::min(vmn, v.value);
        vmx = std::max(vmx, v.value);
    }
    for (int i = 0; i < 2000; ++i) {
        VecD<2> q(0.0005 + 0.999 * (i % 45) / 44.0, 0.0005 + 0.999 * (i / 45) / 44.0);
        const double e = g.eval(q);
        mn = std::min(mn, e);
        mx = std::max(mx, e);
    }
    EXPECT_GE(mn, vmn - 1e-12);
    EXPECT_LE(mx, vmx + 1e-12);
}

TEST(OctreeRefinement, ConvergesAndConcentratesDensity) {
    OctreeRefineConfig<2> cfg;
    cfg.tolAbs = 1e-3;
    cfg.tolRel = 1e-3;
    cfg.maxVertices = 12000;
    auto res = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), multiPeak2, cfg);
    EXPECT_TRUE(res.converged) << res.terminationReason;
    // Validation scan: true error meets tolerance empirically.
    double worst = 0;
    for (int i = 0; i < 100; ++i)
        for (int j = 0; j < 100; ++j) {
            VecD<2> q((i + 0.5) / 100.0, (j + 0.5) / 100.0);
            worst = std::max(worst, std::abs(multiPeak2(q) - res.grid.eval(q)));
        }
    EXPECT_LT(worst, 2e-3);
    // Adaptivity: deeper near the sharp peak than in the far corner.
    const int depthPeak =
        res.grid.cells()[res.grid.leafAtPhysical(VecD<2>(0.3, 0.3))].level;
    const int depthCorner =
        res.grid.cells()[res.grid.leafAtPhysical(VecD<2>(0.95, 0.95))].level;
    EXPECT_GT(depthPeak, depthCorner + 2);
}

TEST(OctreeInflation, ConservativeScanPasses) {
    OctreeRefineConfig<2> cfg;
    cfg.tolAbs = 5e-3;
    cfg.tolRel = 5e-3;
    cfg.maxVertices = 8000;
    auto res = refineOctreeAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), multiPeak2, cfg);
    // Pre-inflation scan must show violations (the interpolant is not
    // a bound); post-inflation scan must be clean.
    const auto pre = scanConservativeness<2>(res.grid, multiPeak2, 5000);
    inflateOctree<2>(res.grid, multiPeak2);
    const auto post = scanConservativeness<2>(res.grid, multiPeak2, 20000);
    EXPECT_GT(pre.violations, 0);
    EXPECT_EQ(post.violations, 0)
        << "worst violation " << post.worstViolation;
}

TEST(OctreeGrid, ThreeDimensionalSmoke) {
    OctreeRefineConfig<3> cfg;
    cfg.tolAbs = 2e-2;
    cfg.tolRel = 2e-2;
    cfg.maxVertices = 20000;
    cfg.seedDepth = 3;
    auto f = [](const VecD<3>& x) {
        const double dx = x[0] - 0.35, dy = x[1] - 0.4, dz = x[2] - 0.6;
        return std::exp(-(dx * dx + dy * dy + dz * dz) / (2 * 0.06 * 0.06));
    };
    auto res = refineOctreeAdaptive<3>(VecD<3>(0, 0, 0), VecD<3>(1, 1, 1), f, cfg);
    double worst = 0;
    for (int i = 0; i < 3000; ++i) {
        VecD<3> q(0.02 + 0.96 * (i % 13) / 12.0, 0.02 + 0.96 * ((i / 13) % 13) / 12.0,
                  0.02 + 0.96 * ((i / 169) % 13) / 12.0);
        worst = std::max(worst, std::abs(f(q) - res.grid.eval(q)));
    }
    EXPECT_LT(worst, 5e-2) << "verts=" << res.grid.vertexCount();
    EXPECT_GT(res.grid.vertexCount(), 100);
}

// ---------------------------------------------------------------------------
// Regression tests for the constrained-value cache and the incremental
// hanging-classification update.
// ---------------------------------------------------------------------------

// The corner-value cache memoizes hanging-node constraint resolutions
// per structural generation. Mutating vertex values without structural
// refinement (inflation!) must invalidate it, or subsequent evals would
// reuse pre-mutation constraints and silently underestimate. Ground
// truth: a serialize/deserialize round-trip restarts with cold caches,
// so both states must agree bit-exactly.
TEST(OctreeGrid, CachedConstraintsBitExactAfterValueMutation) {
    OctreeGrid<3> g(VecD<3>(0, 0, 0), VecD<3>(1, 1, 1));
    // Targeted refinement producing hanging nodes at several levels.
    for (int step = 0; step < 4; ++step) {
        const double t = 0.13 + 0.17 * step;
        g.refine(g.leafAtPhysical(VecD<3>(t, 0.31, 0.57)));
    }
    ASSERT_GT([&] {
        int n = 0;
        for (const auto& v : g.vertices())
            if (v.hanging)
                ++n;
        return n;
    }(), 0);
    for (auto& v : g.vertices()) {
        const auto p = g.position(v.coord);
        v.value = p[0] * p[0] + p[1] * p[2] + 0.3 * p[2];
    }
    std::vector<VecD<3>> probes;
    for (int i = 0; i < 300; ++i) {
        const double a = 0.021 + 0.0031 * i;
        probes.emplace_back(a, 0.5 * a + 0.1, 1.0 - 0.7 * a);
    }
    // Populate caches before mutation.
    for (const auto& q : probes)
        (void)g.eval(q);
    // Inflation-style mutation: raise values without structural change.
    for (auto& v : g.vertices())
        v.value += 0.25 + 0.1 * v.coord[0] / double(int64_t{1} << OctreeGrid<3>::maxDepth);
    g.invalidateCornerCache();
    std::vector<double> mutated;
    for (const auto& q : probes)
        mutated.push_back(g.eval(q));

    std::stringstream ss;
    g.writeBinary(ss);
    auto fresh = OctreeGrid<3>::readBinary(ss);
    for (size_t i = 0; i < probes.size(); ++i) {
        const double truth = fresh.eval(probes[i]);
        EXPECT_EQ(mutated[i], truth)
            << "probe " << i << " — stale or incorrect constraint cache";
    }
}

// refine() reclassifies hanging vertices locally. The local update must
// reproduce the full refreshHanging() recomputation bit-exactly after
// every split, including deep grading cascades.
TEST(OctreeGrid, IncrementalHangingMatchesFullRecompute) {
    for (uint64_t seed : {7ULL, 99ULL}) {
        OctreeGrid<3> g(VecD<3>(0, 0, 0), VecD<3>(1, 1, 1));
        uint64_t state = seed * 2862933555777941757ULL + 3037000493ULL;
        for (int op = 0; op < 30; ++op) {
            const auto leaves = g.leaves();
            state = state * 6364136223846793005ULL + 1442695040888963407ULL;
            g.refine(leaves[state % leaves.size()]);
            std::vector<char> before;
            for (const auto& v : g.vertices())
                before.push_back(v.hanging ? 1 : 0);
            g.refreshHanging(); // ground truth, idempotent when correct
            for (size_t i = 0; i < g.vertices().size(); ++i)
                EXPECT_EQ((g.vertices()[i].hanging ? 1 : 0), before[i])
                    << "seed " << seed << " op " << op << " vertex " << i;
        }
    }
}
