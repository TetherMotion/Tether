#include <gtest/gtest.h>

#include "mesh/ReducedSpace.hpp"
#include "mesh/MeshSerialization.hpp"
#include "mesh/OctreeInflation.hpp"
#include "mesh/OctreeRefinement.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>

using namespace tether::mesh;

namespace {

constexpr double kPi = 3.14159265358979323846;

TEST(ReducedSpace, ExplicitModeIncludesEveryCoordinate) {
    const VecD<3> lo(-3.0, -1.0, -2.0);
    const VecD<3> hi( 3.0,  1.0,  2.0);
    auto space = makeExplicitSpace<3>(lo, hi);

    EXPECT_EQ(space.meshDims().size(), 3u);
    EXPECT_EQ(space.omittedDims().size(), 0u);
    EXPECT_EQ(space.invariantCount(), 0);
    EXPECT_EQ(space.marginalizedCount(), 0);
    EXPECT_FALSE(space.requiresMarginalization());

    const VecD<3> q(0.4, -0.2, 1.2);
    const VecD<3> x = space.projectStrict(q);
    const VecD<3> roundTrip = space.embedInvariantOnly(x);
    for (int d = 0; d < 3; ++d)
        EXPECT_DOUBLE_EQ(roundTrip[d], q[d]);
}

TEST(ReducedSpace, FirstCoordinateInvariantModeDropsQ1) {
    const VecD<3> lo(-kPi, -1.0, -2.0);
    const VecD<3> hi( kPi,  1.0,  2.0);
    auto space = makeFirstCoordinateInvariantSpace<3>(lo, hi, 0.25);

    EXPECT_EQ(space.meshDims()[0], 1);
    EXPECT_EQ(space.meshDims()[1], 2);
    ASSERT_EQ(space.omittedDims().size(), 1u);
    EXPECT_EQ(space.omittedDims()[0], 0);
    EXPECT_EQ(space.omittedRoles()[0], OmittedDimRole::Invariant);
    EXPECT_EQ(space.invariantCount(), 1);
    EXPECT_EQ(space.marginalizedCount(), 0);
    EXPECT_DOUBLE_EQ(space.meshBoxMin()[0], -1.0);
    EXPECT_DOUBLE_EQ(space.meshBoxMax()[1], 2.0);

    const VecD<3> qa(-2.0, 0.4, 0.7);
    const VecD<3> qb( 2.0, 0.4, 0.7);
    const VecD<2> xa = space.projectStrict(qa);
    const VecD<2> xb = space.projectStrict(qb);
    for (int d = 0; d < 2; ++d)
        EXPECT_DOUBLE_EQ(xa[d], xb[d]);

    const VecD<3> embedded = space.embedInvariantOnly(xa);
    EXPECT_DOUBLE_EQ(embedded[0], 0.25);
    EXPECT_DOUBLE_EQ(embedded[1], 0.4);
    EXPECT_DOUBLE_EQ(embedded[2], 0.7);
}

TEST(ReducedSpace, InvarianceScanAcceptsExactSymmetryAndRejectsDependence) {
    const VecD<3> lo(-kPi, -1.0, -1.0);
    const VecD<3> hi( kPi,  1.0,  1.0);
    auto space = makeFirstCoordinateInvariantSpace<3>(lo, hi, 0.0);

    const std::function<double(const VecD<3>&)> invariantF =
        [](const VecD<3>& q) {
            return std::sin(2.0 * q[1]) + q[2] * q[2];
        };
    InvarianceScanConfig<3> scanCfg;
    scanCfg.samples = 64;
    scanCfg.toleranceAbs = 1e-14;
    scanCfg.toleranceRel = 1e-14;
    const auto good = scanInvariantCoordinates(space, invariantF, scanCfg);
    EXPECT_TRUE(good.pass);
    EXPECT_DOUBLE_EQ(good.worstDeviation, 0.0);
    EXPECT_EQ(good.worstDim, -1);

    // Gravity-like dependence: rotating q1 changes the projection of a
    // world-fixed gravity vector onto the arm. The scan must reject the
    // reduced mode for this quantity.
    const std::function<double(const VecD<3>&)> dependentF =
        [](const VecD<3>& q) {
            return std::cos(q[0]) * (1.0 + 0.2 * q[1]) + 0.1 * q[2];
        };
    const auto bad = scanInvariantCoordinates(space, dependentF, scanCfg);
    EXPECT_FALSE(bad.pass);
    EXPECT_EQ(bad.worstDim, 0);
    EXPECT_GT(bad.worstDeviation, 0.1);

    // A completely empty scan must not pass vacuously.
    InvarianceScanConfig<3> emptyCfg;
    emptyCfg.samples = 0;
    emptyCfg.includeEndpointChecks = false;
    EXPECT_THROW((void)scanInvariantCoordinates(space, invariantF, emptyCfg),
                 std::invalid_argument);
}

TEST(ReducedSpace, PeriodicCanonicalizationWrapsAngles) {
    const VecD<2> lo(-kPi, 0.0);
    const VecD<2> hi( kPi, 1.0);
    const std::array<bool, 2> periodic{true, false};
    auto space = makeExplicitSpace<2>(lo, hi, periodic);

    EXPECT_NEAR(space.canonicalizeCoordinate(0, 3.0 * kPi), -kPi, 1e-12);
    EXPECT_NEAR(space.canonicalizeCoordinate(0, kPi), -kPi, 1e-12);
    EXPECT_NEAR(space.canonicalizeCoordinate(0, -kPi), -kPi, 1e-12);
    EXPECT_NEAR(space.canonicalizeCoordinate(0, 0.5 * kPi), 0.5 * kPi, 1e-12);

    const VecD<2> q(3.0 * kPi, 1.4);
    const VecD<2> x = space.projectClamped(q);
    EXPECT_NEAR(x[0], -kPi, 1e-12);
    EXPECT_DOUBLE_EQ(x[1], 1.0); // non-periodic dimension clamps
    EXPECT_THROW((void)space.projectStrict(q), std::out_of_range);
}

TEST(BoxMaximizer, FindsInteriorQuadraticMaximum) {
    Eigen::VectorXd lo(1), hi(1);
    lo << 0.0;
    hi << 1.0;
    const std::function<double(const Eigen::VectorXd&)> f =
        [](const Eigen::VectorXd& z) {
            return 1.0 - (z[0] - 0.37) * (z[0] - 0.37);
        };
    BoxMaximizeConfig cfg;
    cfg.latticeIntervals = 2;
    cfg.nelderMeadIters = 100;
    const auto res = maximizeBox(f, lo, hi, cfg);
    EXPECT_NEAR(res.value, 1.0, 1e-9);
    ASSERT_EQ(res.point.size(), 1);
    EXPECT_NEAR(res.point[0], 0.37, 1e-5);
    EXPECT_GT(res.evaluations, res.latticeEvaluations);
}


TEST(BoxMaximizer, FindsBoundaryMaximum) {
    Eigen::VectorXd lo(1), hi(1);
    lo << 0.0;
    hi << 1.0;
    const std::function<double(const Eigen::VectorXd&)> f =
        [](const Eigen::VectorXd& z) { return z[0] * z[0] + 0.1 * z[0]; };
    const auto res = maximizeBox(f, lo, hi);
    EXPECT_NEAR(res.value, 1.1, 1e-10);
    EXPECT_NEAR(res.point[0], 1.0, 1e-8);
}

TEST(BoxMaximizer, FindsTwoDimensionalInteriorMaximum) {
    Eigen::VectorXd lo(2), hi(2);
    lo << 0.0, 0.0;
    hi << 1.0, 1.0;
    const std::function<double(const Eigen::VectorXd&)> f =
        [](const Eigen::VectorXd& z) {
            const double dx = z[0] - 0.31;
            const double dy = z[1] - 0.73;
            return 2.0 - dx * dx - 0.5 * dy * dy;
        };
    BoxMaximizeConfig cfg;
    cfg.latticeIntervals = 2;
    cfg.nelderMeadIters = 120;
    const auto res = maximizeBox(f, lo, hi, cfg);
    EXPECT_NEAR(res.value, 2.0, 1e-8);
    EXPECT_NEAR(res.point[0], 0.31, 1e-4);
    EXPECT_NEAR(res.point[1], 0.73, 1e-4);
}

TEST(BoxMaximizer, RejectsExcessiveTensorLattice) {
    Eigen::VectorXd lo(5), hi(5);
    lo.setZero();
    hi.setOnes();
    const std::function<double(const Eigen::VectorXd&)> f =
        [](const Eigen::VectorXd& z) { return z.sum(); };
    BoxMaximizeConfig cfg;
    cfg.latticeIntervals = 3;  // 4^5 = 1024
    cfg.maxLatticePoints = 100;
    EXPECT_THROW((void)maximizeBox(f, lo, hi, cfg), std::runtime_error);
}

TEST(ReducedSpace, InvalidSpecificationsAreRejected) {
    const VecD<3> lo(-1.0, -1.0, -1.0);
    const VecD<3> hi( 1.0,  1.0,  1.0);

    using RS32 = ReducedSpace<3, 2>;
    const std::array<int, 2> duplicate{1, 1};
    const std::array<OmittedDimRole, 1> roles{OmittedDimRole::Marginalized};
    EXPECT_THROW((void)RS32(lo, hi, duplicate, roles), std::invalid_argument);

    const std::array<int, 2> outOfRange{1, 3};
    EXPECT_THROW((void)RS32(lo, hi, outOfRange, roles), std::invalid_argument);

    const std::array<int, 2> valid{1, 2};
    const VecD<3> badFrozen(2.0, 0.0, 0.0);
    EXPECT_THROW((void)RS32(lo, hi, valid, roles, badFrozen),
                 std::invalid_argument);

    const RS32 space(lo, hi, valid, roles);
    const VecD<2> x(0.0, 0.0);
    EXPECT_THROW((void)space.embedInvariantOnly(x), std::logic_error);
    Eigen::VectorXd wrongSize(2);
    wrongSize.setZero();
    EXPECT_THROW((void)space.embedWithMarginalized(x, wrongSize),
                 std::invalid_argument);
}

TEST(ReducedSpace, MarginalizedUpperFunctionDominatesFullFunction) {
    VecD<2> lo(-1.0, 0.0);
    VecD<2> hi( 1.0, 1.0);
    const std::array<int, 1> meshDims{0};
    const std::array<OmittedDimRole, 1> roles{OmittedDimRole::Marginalized};
    const ReducedSpace<2, 1> space(lo, hi, meshDims, roles);

    const std::function<double(const VecD<2>&)> f =
        [](const VecD<2>& q) {
            return q[0] + 1.0 - (q[1] - 0.37) * (q[1] - 0.37);
        };
    BoxMaximizeConfig maxCfg;
    maxCfg.latticeIntervals = 2;
    maxCfg.nelderMeadIters = 100;
    MarginalizedUpperFunction<2, 1> reduced(space, f, maxCfg);

    const VecD<1> x(0.2);
    EXPECT_NEAR(reduced(x), 1.2, 1e-8);

    std::mt19937_64 rng(123);
    std::uniform_real_distribution<double> ux(-1.0, 1.0);
    std::uniform_real_distribution<double> uz(0.0, 1.0);
    for (int i = 0; i < 200; ++i) {
        const VecD<1> xx(ux(rng));
        const VecD<2> q(xx[0], uz(rng));
        EXPECT_LE(f(q), reduced(xx) + 1e-8);
    }
}

TEST(ReducedSpace, InvariantAndMarginalizedRolesCompose) {
    VecD<3> lo(-kPi, -1.0, 0.0);
    VecD<3> hi( kPi,  1.0, 1.0);
    const std::array<int, 1> meshDims{1};
    // Omitted dimensions are ordered ascending: coordinate 0 first,
    // coordinate 2 second.
    const std::array<OmittedDimRole, 2> roles{
        OmittedDimRole::Invariant, OmittedDimRole::Marginalized};
    VecD<3> frozen(0.4, 0.0, 0.5);
    const ReducedSpace<3, 1> space(lo, hi, meshDims, roles, frozen);

    EXPECT_EQ(space.invariantCount(), 1);
    EXPECT_EQ(space.marginalizedCount(), 1);
    EXPECT_EQ(space.invariantDims()[0], 0);
    EXPECT_EQ(space.marginalizedDims()[0], 2);

    const std::function<double(const VecD<3>&)> f =
        [](const VecD<3>& q) {
            return q[1] * q[1] + 1.0 -
                   (q[2] - 0.4) * (q[2] - 0.4);
        };
    BoxMaximizeConfig maxCfg;
    maxCfg.nelderMeadIters = 100;
    MarginalizedUpperFunction<3, 1> reduced(space, f, maxCfg);
    const VecD<1> x(0.3);
    EXPECT_NEAR(reduced(x), 1.09, 1e-8);

    Eigen::VectorXd z(1);
    z << 0.4;
    const VecD<3> embedded = space.embedWithMarginalized(x, z);
    EXPECT_DOUBLE_EQ(embedded[0], 0.4);
    EXPECT_DOUBLE_EQ(embedded[1], 0.3);
    EXPECT_DOUBLE_EQ(embedded[2], 0.4);
}

TEST(ReducedSpace, SerializationRoundTripPreservesMapping) {
    VecD<3> lo(-kPi, -1.0, 0.0);
    VecD<3> hi( kPi,  1.0, 1.0);
    const std::array<int, 1> meshDims{1};
    const std::array<OmittedDimRole, 2> roles{
        OmittedDimRole::Invariant, OmittedDimRole::Marginalized};
    VecD<3> frozen(0.4, 0.0, 0.5);
    const std::array<bool, 3> periodic{true, false, false};
    const ReducedSpace<3, 1> space(lo, hi, meshDims, roles, frozen, periodic);

    std::stringstream ss;
    space.writeBinary(ss);
    auto loaded = ReducedSpace<3, 1>::readBinary(ss);
    EXPECT_EQ(loaded.meshDims(), space.meshDims());
    EXPECT_EQ(loaded.omittedDims(), space.omittedDims());
    EXPECT_EQ(loaded.omittedRoles(), space.omittedRoles());
    EXPECT_EQ(loaded.periodic(), space.periodic());
    for (int d = 0; d < 3; ++d) {
        EXPECT_DOUBLE_EQ(loaded.lower()[d], space.lower()[d]);
        EXPECT_DOUBLE_EQ(loaded.upper()[d], space.upper()[d]);
        EXPECT_DOUBLE_EQ(loaded.frozen()[d], space.frozen()[d]);
    }

    const VecD<3> q(0.2, 0.3, 0.4);
    const VecD<1> x1 = space.projectStrict(q);
    const VecD<1> x2 = loaded.projectStrict(q);
    EXPECT_DOUBLE_EQ(x1[0], x2[0]);

    const std::string path = "/tmp/reduced_space_rt.bin";
    writeReducedSpaceFile(space, path);
    auto loadedFile = readReducedSpaceFile<3, 1>(path);
    EXPECT_EQ(loadedFile.omittedRoles(), space.omittedRoles());
    std::remove(path.c_str());

    std::stringstream bad;
    bad.write("GARBAGE!", 8);
    using RS31 = ReducedSpace<3, 1>;
    EXPECT_THROW((void)RS31::readBinary(bad), std::runtime_error);
}


TEST(ReducedSpace, ExplicitFullModeMeshesQ1DependentFunction) {
    const VecD<2> lo(-kPi, 0.0);
    const VecD<2> hi( kPi, 1.0);
    const std::array<bool, 2> periodic{true, false};
    auto space = makeExplicitSpace<2>(lo, hi, periodic);

    // A genuinely q1-dependent scalar — the full/non-invariant mode is
    // mandatory for it. The pipeline must still produce a conservative
    // grid after canonical periodic projection.
    const std::function<double(const VecD<2>&)> fullF =
        [](const VecD<2>& q) {
            return 0.6 + 0.2 * std::sin(2.0 * q[0]) * std::cos(3.0 * q[1]);
        };
    MarginalizedUpperFunction<2, 2> reduced(space, fullF);
    const std::function<double(const VecD<2>&)> reducedF = reduced;

    OctreeRefineConfig<2> refineCfg;
    refineCfg.tolAbs = 1e-2;
    refineCfg.tolRel = 1e-3;
    refineCfg.seedDepth = 2;
    refineCfg.maxVertices = 500;
    auto refined = refineOctreeAdaptive(space.meshBoxMin(), space.meshBoxMax(),
                                        reducedF, refineCfg);

    OctreeInflationConfig<2> inflateCfg;
    inflateCfg.latticeSamples = 2;
    inflateCfg.nelderMead = true;
    inflateCfg.nelderMeadIters = 30;
    inflateCfg.marginAbs = 1e-5;
    inflateOctree(refined.grid, reducedF, inflateCfg);

    std::mt19937_64 rng(654);
    std::uniform_real_distribution<double> u0(-kPi, kPi);
    std::uniform_real_distribution<double> u1(0.0, 1.0);
    double worstViolation = -1e300;
    for (int i = 0; i < 500; ++i) {
        const VecD<2> q(u0(rng), u1(rng));
        const VecD<2> x = space.projectStrict(q);
        worstViolation = std::max(worstViolation,
                                  fullF(q) - refined.grid.eval(x));
    }
    EXPECT_LT(worstViolation, 1e-8);
}

TEST(ReducedSpace, OctreeConservativeCompositionEndToEnd) {
    VecD<3> lo(0.0, 0.0, 0.0);
    VecD<3> hi(1.0, 1.0, 1.0);
    const std::array<int, 2> meshDims{0, 1};
    const std::array<OmittedDimRole, 1> roles{OmittedDimRole::Marginalized};
    const ReducedSpace<3, 2> space(lo, hi, meshDims, roles);

    // Smooth explicit-coordinate dependence plus a concave marginalized
    // dependence. The true marginal supremum over z is analytically the
    // z-independent first two terms, but the pipeline must discover it
    // numerically and then dominate the full function for every z.
    const std::function<double(const VecD<3>&)> fullF =
        [](const VecD<3>& q) {
            return 0.6 + 0.2 * std::sin(3.0 * q[0]) * std::cos(2.0 * q[1])
                   - 0.2 * (q[2] - 0.37) * (q[2] - 0.37);
        };

    BoxMaximizeConfig maxCfg;
    maxCfg.latticeIntervals = 2;
    maxCfg.nelderMeadIters = 50;
    MarginalizedUpperFunction<3, 2> reduced(space, fullF, maxCfg);
    const std::function<double(const VecD<2>&)> reducedF = reduced;

    OctreeRefineConfig<2> refineCfg;
    refineCfg.tolAbs = 1e-2;
    refineCfg.tolRel = 1e-3;
    refineCfg.seedDepth = 2;
    refineCfg.maxVertices = 500;
    auto refined = refineOctreeAdaptive(space.meshBoxMin(), space.meshBoxMax(),
                                        reducedF, refineCfg);

    OctreeInflationConfig<2> inflateCfg;
    inflateCfg.latticeSamples = 2;
    inflateCfg.nelderMead = true;
    inflateCfg.nelderMeadIters = 30;
    inflateCfg.marginAbs = 1e-5;
    inflateOctree(refined.grid, reducedF, inflateCfg);

    std::mt19937_64 rng(987);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    double worstViolation = -1e300;
    for (int i = 0; i < 500; ++i) {
        const VecD<3> q(u(rng), u(rng), u(rng));
        const VecD<2> x = space.projectStrict(q);
        worstViolation = std::max(worstViolation,
                                  fullF(q) - refined.grid.eval(x));
    }
    EXPECT_LT(worstViolation, 1e-8);
}

} // namespace
