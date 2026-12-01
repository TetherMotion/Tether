/**
 * @file test_mesh_validation.cpp
 * @brief Tests for the Monte-Carlo conservativeness scan and the
 *        scan–repair generation pipeline: violation detection sanity,
 *        feedback-driven repair, convergence to zero violations.
 */

#include "mesh/MeshInflation.hpp"
#include "mesh/MeshValidation.hpp"

#include <gtest/gtest.h>

#include <cmath>

using tether::mesh::ConservativeGenConfig;
using tether::mesh::MeshInterpScheme;
using tether::mesh::ValidationConfig;
using tether::mesh::VecD;
using tether::mesh::generateConservative;
using tether::mesh::refineAdaptive;
using tether::mesh::AdaptiveRefineConfig;
using tether::mesh::validateConservativeness;

namespace {

template <int Dim>
double gaussianPeak(const VecD<Dim>& x, const VecD<Dim>& ctr, double sigma) {
    return std::exp(-(x - ctr).squaredNorm() / (2.0 * sigma * sigma));
}

} // namespace

TEST(Validation2D, ScanDetectsViolationsInRawInterpolant) {
    // Sanity that the scan actually detects: a raw (non-inflated)
    // interpolant of a peaked function MUST show violations.
    const VecD<2> ctr(0.5, 0.5);
    auto f = [&](const VecD<2>& x) { return gaussianPeak<2>(x, ctr, 0.05); };
    AdaptiveRefineConfig<2> rcfg;
    rcfg.tolAbs = 1e-3;
    rcfg.tolRel = 1e-3;
    auto res = refineAdaptive<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, nullptr, rcfg);
    ValidationConfig<2> vcfg;
    vcfg.samples = 20000;
    auto scan = validateConservativeness<2>(res.mesh, res.values, f,
                                            MeshInterpScheme::SimplexLinear, vcfg);
    EXPECT_GT(scan.violations, 0u);
    EXPECT_GT(scan.worstViolation, 1e-3);
    EXPECT_FALSE(scan.feedback.empty());
}

TEST(Validation2D, PipelineConvergesToZeroViolations) {
    const VecD<2> ctr(0.5, 0.5);
    auto f = [&](const VecD<2>& x) { return gaussianPeak<2>(x, ctr, 0.05); };
    ConservativeGenConfig<2> cfg;
    cfg.refine.tolAbs = 1e-3;
    cfg.refine.tolRel = 1e-3;
    cfg.validation.samples = 30000;
    auto gen = generateConservative<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, nullptr, cfg);
    EXPECT_TRUE(gen.conservative)
        << "violations=" << gen.scan.violations
        << " worst=" << gen.scan.worstViolation << " rounds=" << gen.rounds;
    EXPECT_LE(gen.rounds, 4) << "repair should converge fast for smooth f";
}

TEST(Validation2D, PipelineHandlesMultiplePeaks) {
    // Two peaks of different widths — the harder multi-scale case.
    auto f = [](const VecD<2>& x) {
        return gaussianPeak<2>(x, VecD<2>(0.3, 0.3), 0.04) +
               0.7 * gaussianPeak<2>(x, VecD<2>(0.7, 0.65), 0.07) +
               0.1 * std::sin(6.0 * x[0]) * std::cos(5.0 * x[1]);
    };
    ConservativeGenConfig<2> cfg;
    cfg.refine.tolAbs = 1e-3;
    cfg.refine.tolRel = 1e-3;
    cfg.validation.samples = 40000;
    auto gen = generateConservative<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, nullptr, cfg);
    EXPECT_TRUE(gen.conservative)
        << "violations=" << gen.scan.violations
        << " worst=" << gen.scan.worstViolation << " rounds=" << gen.rounds;
    // Mesh must be valid after all the repair insertions.
    EXPECT_EQ(gen.mesh.validate(), "");
}

TEST(Validation2D, OverestimateIsBoundedCost) {
    // Inflation is a cost: check the overestimation stays within a
    // reasonable factor of the peak for a well-resolved function.
    const VecD<2> ctr(0.5, 0.5);
    auto f = [&](const VecD<2>& x) { return gaussianPeak<2>(x, ctr, 0.08); };
    ConservativeGenConfig<2> cfg;
    cfg.refine.tolAbs = 1e-3;
    cfg.refine.tolRel = 1e-3;
    cfg.validation.samples = 30000;
    auto gen = generateConservative<2>(VecD<2>(0, 0), VecD<2>(1, 1), f, nullptr, cfg);
    ASSERT_TRUE(gen.conservative);
    // Peak height is 1.0; overestimate anywhere should stay well below
    // the peak scale for a function this well-resolved.
    EXPECT_LT(gen.scan.worstOverestimate, 0.5)
        << "inflation cost exploded: " << gen.scan.worstOverestimate;
}

TEST(Validation3D, PipelineConvergesIn3D) {
    auto f = [](const VecD<3>& x) {
        return (x[0] * x[0] + x[1] * x[2] + 0.5 * x[2] * x[2]) *
               std::exp(-2.0 * (x[0] + x[1] + x[2]));
    };
    ConservativeGenConfig<3> cfg;
    cfg.refine.tolAbs = 1e-3;
    cfg.refine.tolRel = 1e-3;
    cfg.refine.maxVertices = 3000;
    cfg.refine.maxEvaluations = 60000;
    cfg.validation.samples = 30000;
    auto gen = generateConservative<3>(VecD<3>(0, 0, 0), VecD<3>(1, 1, 1), f,
                                       nullptr, cfg);
    EXPECT_TRUE(gen.conservative)
        << "violations=" << gen.scan.violations
        << " worst=" << gen.scan.worstViolation << " rounds=" << gen.rounds;
}
