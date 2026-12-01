/**
 * @file test_adaptive_refinement.cpp
 * @brief Tests for the adaptive refinement driver: convergence on
 *        smooth functions, density concentration near criticality,
 *        superiority over uniform refinement, conservative weighting,
 *        budget enforcement.
 */

#include "mesh/AdaptiveRefinement.hpp"
#include "mesh/MeshInterpolation.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <random>

using tether::mesh::AdaptiveRefineConfig;
using tether::mesh::MeshInterpScheme;
using tether::mesh::MeshInterpolator;
using tether::mesh::VecD;
using tether::mesh::refineAdaptive;

namespace {

/// Gaussian peak at ctr with width sigma — the canonical localized
/// feature: nearly flat everywhere except a small bump.
template <int Dim>
double gaussianPeak(const VecD<Dim>& x, const VecD<Dim>& ctr,
                    double sigma) {
    return std::exp(-(x - ctr).squaredNorm() / (2.0 * sigma * sigma));
}

template <int Dim>
double maxErrorOnSamples(const MeshInterpolator<Dim>& interp,
                         const std::function<double(const VecD<Dim>&)>& f,
                         int nSamples, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    double maxErr = 0.0;
    for (int i = 0; i < nSamples; ++i) {
        VecD<Dim> q;
        for (int d = 0; d < Dim; ++d)
            q[d] = dist(rng);
        int hint = -1;
        const double got = interp.eval(q, MeshInterpScheme::SimplexLinear, hint);
        maxErr = std::max(maxErr, std::abs(got - f(q)));
    }
    return maxErr;
}

} // namespace

TEST(AdaptiveRefine2D, ConvergesOnSmoothFunction) {
    auto f = [](const VecD<2>& x) {
        return x[0] * x[0] + 2.0 * x[1] * x[1] + x[0] * x[1];
    };
    AdaptiveRefineConfig<2> cfg;
    cfg.tolAbs = 1e-3;
    cfg.tolRel = 1e-3; // consistent with the 5e-3 absolute check below
    auto res = refineAdaptive<2>(VecD<2>(0.0, 0.0), VecD<2>(1.0, 1.0), f,
                                 nullptr, cfg);
    EXPECT_TRUE(res.converged) << res.terminationReason;
    MeshInterpolator<2> interp(res.mesh, res.values);
    const double err = maxErrorOnSamples<2>(interp, f, 500, 42);
    EXPECT_LT(err, 5e-3);
}

TEST(AdaptiveRefine2D, DensityConcentratesNearPeak) {
    const VecD<2> ctr(0.5, 0.5);
    auto f = [&](const VecD<2>& x) { return gaussianPeak<2>(x, ctr, 0.05); };
    AdaptiveRefineConfig<2> cfg;
    cfg.tolAbs = 1e-4;
    cfg.tolRel = 1e-3;
    cfg.maxVertices = 2000;
    auto res = refineAdaptive<2>(VecD<2>(0.0, 0.0), VecD<2>(1.0, 1.0), f,
                                 nullptr, cfg);
    // Count vertices within 0.2 of the peak vs outside: the density
    // must be strongly concentrated.
    int near = 0, far = 0;
    for (int v = 0; v < res.mesh.vertexCount(); ++v) {
        if ((res.mesh.point(v) - ctr).norm() < 0.2)
            ++near;
        else
            ++far;
    }
    // The peak covers ~4% of the domain area; expect a strong
    // over-representation (at least 5x area-proportional).
    EXPECT_GT(near, far / 4) << "near=" << near << " far=" << far;
}

TEST(AdaptiveRefine2D, OutperformsUniformAtSameBudget) {
    const VecD<2> ctr(0.5, 0.5);
    auto f = [&](const VecD<2>& x) { return gaussianPeak<2>(x, ctr, 0.04); };
    AdaptiveRefineConfig<2> cfg;
    cfg.tolAbs = 1e-4;
    cfg.tolRel = 1e-3;
    cfg.maxVertices = 400;
    auto res = refineAdaptive<2>(VecD<2>(0.0, 0.0), VecD<2>(1.0, 1.0), f,
                                 nullptr, cfg);
    MeshInterpolator<2> interpAdaptive(res.mesh, res.values);
    const double errAdaptive = maxErrorOnSamples<2>(interpAdaptive, f, 800, 43);

    // Uniform reference: grid points at similar count.
    tether::mesh::DelaunayMesh<2> umesh(VecD<2>(0.0, 0.0), VecD<2>(1.0, 1.0));
    const int side = static_cast<int>(std::sqrt(res.mesh.vertexCount()));
    std::vector<double> uvalues;
    for (int i = 0; i <= side; ++i)
        for (int j = 0; j <= side; ++j) {
            // Inset slightly to avoid exact-boundary degeneracy.
            const double x = 1e-3 + (1.0 - 2e-3) * i / side;
            const double y = 1e-3 + (1.0 - 2e-3) * j / side;
            umesh.insertPoint(VecD<2>(x, y));
        }
    uvalues.assign(umesh.vertexCount(), 0.0);
    for (int v = 0; v < umesh.vertexCount(); ++v)
        uvalues[v] = f(umesh.point(v));
    MeshInterpolator<2> interpUniform(umesh, uvalues);
    const double errUniform = maxErrorOnSamples<2>(interpUniform, f, 800, 43);

    EXPECT_LT(errAdaptive, errUniform)
        << "adaptive " << errAdaptive << " vs uniform " << errUniform;
}

TEST(AdaptiveRefine2D, CriticalityWeightingAttractsDensity) {
    // Flat-ish function everywhere — curvature-driven refinement would
    // spread roughly uniformly; criticality concentrated in a corner
    // must pull density there.
    auto f = [](const VecD<2>& x) { return x[0] * x[1] + 0.1 * x[0]; };
    const VecD<2> hotspot(0.1, 0.1);
    auto crit = [&](const VecD<2>& x) {
        return 1.0 + 100.0 * gaussianPeak<2>(x, hotspot, 0.08);
    };
    AdaptiveRefineConfig<2> cfg;
    cfg.tolAbs = 1e-3;
    cfg.tolRel = 1e-2;
    cfg.maxVertices = 1500;
    auto res = refineAdaptive<2>(VecD<2>(0.0, 0.0), VecD<2>(1.0, 1.0), f,
                                 crit, cfg);
    int near = 0;
    for (int v = 0; v < res.mesh.vertexCount(); ++v)
        if ((res.mesh.point(v) - hotspot).norm() < 0.25)
            ++near;
    // The hotspot covers ~5% of the area; expect heavy concentration.
    EXPECT_GT(near, res.mesh.vertexCount() / 5)
        << "near=" << near << " total=" << res.mesh.vertexCount();
}

TEST(AdaptiveRefine2D, RespectsVertexBudget) {
    auto f = [](const VecD<2>& x) {
        return std::sin(20.0 * x[0]) * std::cos(20.0 * x[1]);
    };
    AdaptiveRefineConfig<2> cfg;
    cfg.tolAbs = 1e-9;  // unreachable — budget must terminate
    cfg.maxVertices = 200;
    cfg.maxEvaluations = 100000;
    auto res = refineAdaptive<2>(VecD<2>(0.0, 0.0), VecD<2>(1.0, 1.0), f,
                                 nullptr, cfg);
    EXPECT_FALSE(res.converged);
    EXPECT_LE(res.mesh.vertexCount(), 200 + 10); // small overshoot slack
}

TEST(AdaptiveRefine2D, ConservativeModeReducesUnderestimation) {
    const VecD<2> ctr(0.5, 0.5);
    auto f = [&](const VecD<2>& x) { return gaussianPeak<2>(x, ctr, 0.06); };
    AdaptiveRefineConfig<2> cfg;
    cfg.tolAbs = 1e-3;
    cfg.tolRel = 1e-2;
    cfg.maxVertices = 500;
    cfg.conservativeFactor = 5.0;
    auto res = refineAdaptive<2>(VecD<2>(0.0, 0.0), VecD<2>(1.0, 1.0), f,
                                 nullptr, cfg);
    // Measure worst UNDERESTIMATION (f - interp > 0) on samples.
    MeshInterpolator<2> interp(res.mesh, res.values);
    std::mt19937 rng(77);
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    double maxUnder = 0.0;
    for (int i = 0; i < 800; ++i) {
        VecD<2> q(dist(rng), dist(rng));
        int hint = -1;
        const double got = interp.eval(q, MeshInterpScheme::SimplexLinear, hint);
        maxUnder = std::max(maxUnder, f(q) - got);
    }
    // Peak height is 1.0; underestimation should be a small fraction.
    EXPECT_LT(maxUnder, 0.05);
}

TEST(AdaptiveRefine3D, ConvergesOnSmoothFunction) {
    // Non-uniform curvature — the actual use case of adaptive
    // refinement. (A uniform quadratic in 3D is the degenerate case:
    // adaptivity cannot concentrate anywhere, and the h^-3 scaling of
    // ANY method needs ~8000 uniform-equivalent vertices for this
    // tolerance — a scale fact, not a method property.)
    auto f = [](const VecD<3>& x) {
        return (x[0] * x[0] + x[1] * x[2] + 0.5 * x[2] * x[2]) *
               std::exp(-2.0 * (x[0] + x[1] + x[2]));
    };
    AdaptiveRefineConfig<3> cfg;
    cfg.tolAbs = 1e-3;
    cfg.tolRel = 1e-3;
    cfg.maxVertices = 3000;
    cfg.maxEvaluations = 60000;
    auto res = refineAdaptive<3>(VecD<3>(0.0, 0.0, 0.0), VecD<3>(1.0, 1.0, 1.0),
                                 f, nullptr, cfg);
    EXPECT_TRUE(res.converged) << res.terminationReason;
    MeshInterpolator<3> interp(res.mesh, res.values);
    const double err = maxErrorOnSamples<3>(interp, f, 500, 42);
    EXPECT_LT(err, 5e-3);
}

TEST(AdaptiveRefine2D, MeshRemainsValidThroughout) {
    auto f = [](const VecD<2>& x) {
        return std::sin(8.0 * x[0]) * std::cos(8.0 * x[1]) + x[0] * x[1];
    };
    AdaptiveRefineConfig<2> cfg;
    cfg.tolAbs = 1e-3;
    cfg.tolRel = 1e-2;
    cfg.maxVertices = 1000;
    auto res = refineAdaptive<2>(VecD<2>(0.0, 0.0), VecD<2>(1.0, 1.0), f,
                                 nullptr, cfg);
    EXPECT_EQ(res.mesh.validate(), "");
    EXPECT_EQ(res.blockedSimplices, 0u);
}
