/**
 * @file test_ReNURBSEdgeCases.cpp
 * @brief Edge-case and property/fuzz tests for ReNURBS (ReNURBS §7.4).
 */

#include <gtest/gtest.h>
#include "tether/motion_planner/profile_renurbs/ReNURBSProfileBuilder.hpp"
#include "tether/motion_planner/profile_renurbs/ProfileSplineFitter.hpp"
#include "tether/motion_planner/VelocityProfile.hpp"
#include "tether/motion_planner/PathAdapter.hpp"
#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"
#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "ReNURBSTestHelpers.hpp"

#include <algorithm>
#include <cmath>
#include <random>

using namespace tether::motion::profile_renurbs;
using namespace MotionPlanner;
using namespace renurbs_test;
using tether::motion::NurbsCurve;
using tether::motion::RVec;
using tether::motion::PiecewiseNurbsPath;



// ============================================================================
// Edge cases E1–E15
// ============================================================================

TEST(ReNURBSEdgeCasesTest, E1_EmptyProfile) {
    auto path = makeLinearPath2D(100.0);
    SampledVelocityProfile profile;
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    EXPECT_TRUE(renurbs.empty());
}

TEST(ReNURBSEdgeCasesTest, E2_SingleSample) {
    auto path = makeLinearPath2D(100.0);
    SampledVelocityProfile profile;
    VelocityProfilePoint pt;
    pt.arcLength = 50.0;
    pt.velocity = 10.0;
    pt.time = 5.0;
    profile.addPoint(pt);
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    ASSERT_EQ(renurbs.perSegment.size(), 1u);
    EXPECT_TRUE(renurbs.perSegment[0].velocity.curve.has_value());
}

TEST(ReNURBSEdgeCasesTest, E3_ZeroLengthSegment) {
    // A path with a zero-length segment should be skipped.
    // NurbsCurve::fromLine throws for zero-length lines, so we test that
    // the builder handles very short segments gracefully.
    auto path = makeMultiSegmentPath(3, 33.33);
    auto profile = makeBangBangProfile(100.0, 50.0, 500.0, 100);
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    cfg.splitAtDiscontinuities = false; // isolate the zero-length case
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    // Should have 3 segments (or fewer if some are too short)
    EXPECT_LE(renurbs.perSegment.size(), 3u);
    EXPECT_GE(renurbs.perSegment.size(), 1u);
}

TEST(ReNURBSEdgeCasesTest, E4_ShortSegmentDegreeReduction) {
    // A profile with very few samples in a segment
    auto path = makeMultiSegmentPath(5, 20.0);
    auto profile = makeBangBangProfile(100.0, 50.0, 500.0, 10); // only 10 samples
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    cfg.degreeVelocity = 5;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    // Should not crash; degree may be reduced
    EXPECT_GE(renurbs.perSegment.size(), 1u);
}

TEST(ReNURBSEdgeCasesTest, E5_ZeroVelocityRegion) {
    // Profile with a zero-velocity plateau over u∈[0.4,0.6]. t(s) is
    // singular there (dt/ds = 1/v), so the builder must split the region
    // out and fit its time curve piecewise-linearly from the sample
    // time deltas (plan E5).
    auto path = makeLinearPath2D(100.0);
    auto profile = makeProfileWithZeroVelocityMiddle(100.0, 50.0, 100);
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = true;
    cfg.certifyThrowOnFailure = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    // The dwell must not break certification: the piecewise-linear time
    // fit is exact by construction (no residual-budget exhaustion).
    ASSERT_TRUE(renurbs.certificate.has_value());
    EXPECT_TRUE(renurbs.certificate->compliant)
        << "violations=" << renurbs.certificate->violations.size()
        << " budgetExhausted=" << renurbs.certificate->residualBudgetExhausted
        << " interpOK=" << renurbs.certificate->interpolationCompliant
        << " maxErr=" << renurbs.certificate->maxInterpolationError;

    // Two zero-velocity boundaries → three contiguous sub-pieces.
    ASSERT_EQ(renurbs.perSegment.size(), 3u);
    EXPECT_NEAR(renurbs.perSegment.front().sStart, 0.0, 1e-9);
    EXPECT_NEAR(renurbs.perSegment.back().sEnd, 100.0, 1e-9);
    for (std::size_t i = 0; i + 1 < renurbs.perSegment.size(); ++i) {
        EXPECT_NEAR(renurbs.perSegment[i].sEnd,
                    renurbs.perSegment[i + 1].sStart, 1e-9);
    }
    // The middle sub-piece covers the zero-velocity plateau (~s 40–60).
    EXPECT_LT(renurbs.perSegment[1].sStart, 45.0);
    EXPECT_GT(renurbs.perSegment[1].sEnd, 55.0);

    // The plateau piece's time curve is the piecewise-linear fit: it
    // reproduces every sample time (the dwell duration) essentially
    // exactly, and stays C⁰ (degree 1).
    const auto& mid = renurbs.perSegment[1];
    ASSERT_TRUE(mid.time.curve.has_value());
    EXPECT_EQ(mid.time.achievedContinuity, ContinuityClass::C0);
    EXPECT_TRUE(mid.time.withinEpsilon);
    {
        const auto& curve = *mid.time.curve;
        const double segLen = mid.sEnd - mid.sStart;
        for (const auto& pt : profile.points()) {
            if (pt.arcLength <= mid.sStart || pt.arcLength >= mid.sEnd) {
                continue;
            }
            double u = (pt.arcLength - mid.sStart) / segLen;
            double uu = curve.knotMin() +
                u * (curve.knotMax() - curve.knotMin());
            EXPECT_NEAR(curve.evaluate(uu)[0], pt.time,
                        1e-6 * std::max(1.0, std::abs(pt.time)))
                << "linear t(s) interpolation failed at s=" << pt.arcLength;
        }
    }

    // t(s) is monotonic non-decreasing across the whole profile when
    // evaluated piecewise (no spline ringing through the dwell).
    {
        double prevT = -1.0;
        for (const auto& pt : profile.points()) {
            // find the piece containing pt.arcLength
            for (const auto& seg : renurbs.perSegment) {
                if (pt.arcLength < seg.sStart - 1e-9 ||
                    pt.arcLength > seg.sEnd + 1e-9) continue;
                ASSERT_TRUE(seg.time.curve.has_value());
                const auto& curve = *seg.time.curve;
                double u = (pt.arcLength - seg.sStart) /
                           (seg.sEnd - seg.sStart);
                u = std::clamp(u, 0.0, 1.0);
                double uu = curve.knotMin() +
                    u * (curve.knotMax() - curve.knotMin());
                double tval = curve.evaluate(uu)[0];
                EXPECT_GE(tval, prevT - 1e-6 * std::max(1.0, std::abs(tval)))
                    << "t(s) decreased at s=" << pt.arcLength;
                prevT = tval;
                break;
            }
        }
    }

    // Velocity stays non-negative everywhere (lower bound = 0), including
    // across the v=vMax→0 step at the plateau edge.
    for (const auto& seg : renurbs.perSegment) {
        ASSERT_TRUE(seg.velocity.curve.has_value());
        const auto& curve = *seg.velocity.curve;
        double uMin = curve.knotMin();
        double uMax = curve.knotMax();
        for (int k = 0; k <= 200; ++k) {
            double u = static_cast<double>(k) / 200.0;
            double uu = uMin + u * (uMax - uMin);
            double val = curve.evaluate(uu)[0];
            EXPECT_GE(val, -1e-3)
                << "Negative velocity at u=" << u << " seg=" << seg.sStart;
        }
    }
}

TEST(ReNURBSEdgeCasesTest, E6_DiscontinuousAccelBasicToppra) {
    // Bang-bang profile: acceleration jumps +aMax → −aMax at the midpoint.
    // splitAtDiscontinuities (default on) must split the path segment
    // there so each sub-piece is smooth (C⁰ join at the switch).
    // vMax=250 keeps v > 0 past the midpoint so the E5 zero-velocity
    // splitter does not add a plateau sub-piece on top of the E6 one.
    auto path = makeLinearPath2D(100.0);
    auto profile = makeBangBangProfile(100.0, 250.0, 500.0, 100);
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    // Exactly one detected discontinuity → two C⁰ sub-pieces covering
    // the whole path contiguously.
    ASSERT_EQ(renurbs.perSegment.size(), 2u);
    EXPECT_NEAR(renurbs.perSegment.front().sStart, 0.0, 1e-9);
    EXPECT_NEAR(renurbs.perSegment.back().sEnd, 100.0, 1e-9);
    EXPECT_NEAR(renurbs.perSegment[0].sEnd, renurbs.perSegment[1].sStart, 1e-9);
    EXPECT_NEAR(renurbs.perSegment[0].sEnd, 50.0, 2.0);

    for (const auto& seg : renurbs.perSegment) {
        EXPECT_TRUE(seg.acceleration.curve.has_value());
        EXPECT_TRUE(seg.velocity.curve.has_value());
        // Boundary join is C⁰ by construction.
        EXPECT_EQ(seg.boundaryContinuityAcceleration, ContinuityClass::C0);
    }

    // C⁰ join: both sub-pieces evaluate to the same (left-limit) value
    // at the shared boundary — the +aMax side of the bang-bang switch.
    {
        const auto& leftCurve = *renurbs.perSegment[0].acceleration.curve;
        const auto& rightCurve = *renurbs.perSegment[1].acceleration.curve;
        const double leftEnd =
            leftCurve.evaluate(leftCurve.knotMax())[0];
        const double rightStart =
            rightCurve.evaluate(rightCurve.knotMin())[0];
        EXPECT_NEAR(leftEnd, rightStart, cfg.epsilonAcceleration * 100);
        EXPECT_NEAR(leftEnd, 500.0, 1.0);
    }

    // Interpolation still holds on both sides of the split.
    for (const auto& seg : renurbs.perSegment) {
        const auto& curve = *seg.acceleration.curve;
        const double segLen = seg.sEnd - seg.sStart;
        for (const auto& pt : profile.points()) {
            if (pt.arcLength < seg.sStart || pt.arcLength > seg.sEnd) continue;
            double u = (pt.arcLength - seg.sStart) / segLen;
            double uu = curve.knotMin() + u * (curve.knotMax() - curve.knotMin());
            EXPECT_NEAR(curve.evaluate(uu)[0], pt.acceleration,
                        cfg.epsilonAcceleration * 100)
                << "accel interpolation failed at s=" << pt.arcLength;
        }
    }
}

TEST(ReNURBSEdgeCasesTest, E6_SplitDisabledKeepsSingleSegment) {
    // Same bang-bang profile with splitting off: one segment, the spline
    // smooths through the jump (documented C⁰-at-best behavior).
    auto path = makeLinearPath2D(100.0);
    auto profile = makeBangBangProfile(100.0, 50.0, 500.0, 100);
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    cfg.splitAtDiscontinuities = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    ASSERT_EQ(renurbs.perSegment.size(), 1u);
    EXPECT_TRUE(renurbs.perSegment[0].acceleration.curve.has_value());
}

TEST(ReNURBSEdgeCasesTest, E6_SmoothAccelOptionRelaxesInsteadOfSplitting) {
    // smoothAccelBasicToppra (E6 option B): no sub-piece split for the
    // acceleration jump; samples near the switch are relaxed instead.
    // vMax=250 avoids the E5 zero-velocity plateau (see E6 above).
    auto path = makeLinearPath2D(100.0);
    auto profile = makeBangBangProfile(100.0, 250.0, 500.0, 100);
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    cfg.smoothAccelBasicToppra = true;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    ASSERT_EQ(renurbs.perSegment.size(), 1u);
    EXPECT_TRUE(renurbs.perSegment[0].acceleration.curve.has_value());
}

TEST(ReNURBSEdgeCasesTest, E7_DiscontinuousJerk) {
    // Jerk-limited profile: j(s) piecewise constant with jumps
    // (+jMax → −jMax → 0). The jerk quantity must be split at the jumps.
    auto path = makeLinearPath2D(100.0);
    SampledVelocityProfile profile;
    const std::size_t n = 100;
    const double ds = 100.0 / (n - 1);
    const double jMax = 4000.0;
    double t = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double s = i * ds;
        const double u = s / 100.0;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = 50.0;
        pt.accelerationLimit = 500.0;
        pt.velocity = 40.0 * std::sin(M_PI * u);
        pt.acceleration = 0.0;
        pt.jerk = (u < 0.4) ? jMax : (u < 0.7 ? -jMax : 0.0);
        if (i > 0) {
            const double prevV = profile.points().back().velocity;
            const double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }

    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    // Two jerk jumps (at u≈0.4 and u≈0.7) → three C⁰ sub-pieces.
    ASSERT_EQ(renurbs.perSegment.size(), 3u);
    EXPECT_NEAR(renurbs.perSegment.front().sStart, 0.0, 1e-9);
    EXPECT_NEAR(renurbs.perSegment.back().sEnd, 100.0, 1e-9);
    for (std::size_t i = 0; i + 1 < renurbs.perSegment.size(); ++i) {
        EXPECT_NEAR(renurbs.perSegment[i].sEnd,
                    renurbs.perSegment[i + 1].sStart, 1e-9);
        EXPECT_TRUE(renurbs.perSegment[i].jerk.curve.has_value());
    }
    EXPECT_TRUE(renurbs.perSegment.back().jerk.curve.has_value());
}

TEST(ReNURBSEdgeCasesTest, E12_MaxCpExhausted) {
    // Very high-frequency profile with tight CP cap
    auto path = makeLinearPath2D(100.0);
    SampledVelocityProfile profile;
    double ds = 100.0 / 99;
    double t = 0;
    for (std::size_t i = 0; i < 100; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = 100.0;
        pt.accelerationLimit = 500.0;
        pt.velocity = 50.0 + 40.0 * std::sin(50.0 * M_PI * s / 100.0);
        pt.acceleration = 0;
        pt.jerk = 0;
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }

    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    cfg.maxControlPointsPerSegment = 16;
    cfg.epsilonVelocity = 1e-10;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    ASSERT_EQ(renurbs.perSegment.size(), 1u);
    EXPECT_TRUE(renurbs.perSegment[0].velocity.controlPointCapHit);
}

TEST(ReNURBSEdgeCasesTest, E13_NegativeVelocityClamp) {
    // Profile with values that might cause negative overshoot
    auto path = makeLinearPath2D(100.0);
    SampledVelocityProfile profile;
    double ds = 100.0 / 49;
    double t = 0;
    for (std::size_t i = 0; i < 50; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = 100.0;
        pt.accelerationLimit = 500.0;
        // Oscillating velocity that dips near zero
        pt.velocity = std::abs(50.0 * std::sin(4.0 * M_PI * s / 100.0));
        pt.acceleration = 0;
        pt.jerk = 0;
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }

    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    const auto& seg = renurbs.perSegment[0];
    ASSERT_TRUE(seg.velocity.curve.has_value());
    const auto& curve = *seg.velocity.curve;
    double uMin = curve.knotMin();
    double uMax = curve.knotMax();
    for (int k = 0; k <= 500; ++k) {
        double u = static_cast<double>(k) / 500.0;
        double uu = uMin + u * (uMax - uMin);
        double val = curve.evaluate(uu)[0];
        EXPECT_GE(val, -1e-6) << "Negative velocity at u=" << u;
    }
}

TEST(ReNURBSEdgeCasesTest, E14_BlendSegment) {
    // Multi-segment path simulating blend pieces
    auto path = makeMultiSegmentPath(4, 25.0);
    auto profile = makeBangBangProfile(100.0, 50.0, 500.0, 100);
    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);
    EXPECT_GE(renurbs.perSegment.size(), 1u);
    // Each segment should have curves
    for (const auto& seg : renurbs.perSegment) {
        EXPECT_TRUE(seg.velocity.curve.has_value() || seg.sEnd - seg.sStart < 1e-6);
    }
}

// ============================================================================
// Property / fuzz tests
// ============================================================================

TEST(ReNURBSEdgeCasesTest, Fuzz_RandomProfilesConstraintPreserved) {
    std::mt19937 rng(123);
    std::uniform_real_distribution<double> lenDist(50.0, 200.0);
    std::uniform_real_distribution<double> vMaxDist(10.0, 100.0);
    std::uniform_real_distribution<double> aMaxDist(100.0, 1000.0);
    std::uniform_int_distribution<int> nDist(20, 80);

    for (int trial = 0; trial < 50; ++trial) {
        double pathLen = lenDist(rng);
        double vMax = vMaxDist(rng);
        double aMax = aMaxDist(rng);
        int n = nDist(rng);

        auto path = makeLinearPath2D(pathLen);
        SampledVelocityProfile profile;
        double ds = pathLen / (n - 1);
        double t = 0;
        for (int i = 0; i < n; ++i) {
            double s = i * ds;
            VelocityProfilePoint pt;
            pt.arcLength = s;
            pt.velocityLimit = vMax;
            pt.accelerationLimit = aMax;
            // Random smooth-ish velocity
            double u = s / pathLen;
            pt.velocity = vMax * 0.5 * (1.0 + std::sin(2.0 * M_PI * u *
                (1.0 + rng() % 3)));
            pt.velocity = std::min(pt.velocity, vMax);
            pt.velocity = std::max(pt.velocity, 0.0);
            pt.acceleration = 0;
            pt.jerk = 0;
            if (i > 0) {
                double prevV = profile.points().back().velocity;
                double avgV = (prevV + pt.velocity) / 2;
                if (avgV > 1e-12) t += ds / avgV;
            }
            pt.time = t;
            profile.addPoint(pt);
        }

        KinematicLimits<2, double> limits;
        limits.path.maxPathVelocity = vMax;
        limits.path.maxPathAcceleration = aMax;

        ReNURBSConfig cfg;
        cfg.enabled = true;
        cfg.certify = false;
        cfg.safetyMarginVelocity = 0.1;
        auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

        if (renurbs.perSegment.empty()) continue;
        const auto& seg = renurbs.perSegment[0];
        if (!seg.velocity.curve.has_value()) continue;
        const auto& curve = *seg.velocity.curve;
        double uMin = curve.knotMin();
        double uMax = curve.knotMax();

        for (int k = 0; k <= 100; ++k) {
            double u = static_cast<double>(k) / 100.0;
            double uu = uMin + u * (uMax - uMin);
            double val = curve.evaluate(uu)[0];
            EXPECT_LE(val, vMax + 1e-3)
                << "Trial " << trial << " velocity exceeds vMax at u=" << u;
            EXPECT_GE(val, -1e-3)
                << "Trial " << trial << " velocity negative at u=" << u;
        }
    }
}

TEST(ReNURBSEdgeCasesTest, Property_MonotonicTime) {
    auto path = makeLinearPath2D(100.0);
    SampledVelocityProfile profile;
    double ds = 100.0 / 49;
    double t = 0;
    for (std::size_t i = 0; i < 50; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = 50.0;
        pt.accelerationLimit = 500.0;
        pt.velocity = 50.0 * (1.0 - std::cos(M_PI * s / 100.0)) / 2.0;
        pt.acceleration = 0;
        pt.jerk = 0;
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }

    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    const auto& seg = renurbs.perSegment[0];
    ASSERT_TRUE(seg.time.curve.has_value());
    const auto& curve = *seg.time.curve;
    double uMin = curve.knotMin();
    double uMax = curve.knotMax();

    double prevT = -1e-9;
    for (int k = 0; k <= 200; ++k) {
        double u = static_cast<double>(k) / 200.0;
        double uu = uMin + u * (uMax - uMin);
        double tval = curve.evaluate(uu)[0];
        EXPECT_GE(tval, prevT - 1e-9);
        prevT = tval;
    }
}

TEST(ReNURBSEdgeCasesTest, Property_SampleInterpolationHolds) {
    auto path = makeLinearPath2D(100.0);
    SampledVelocityProfile profile;
    double ds = 100.0 / 29;
    double t = 0;
    for (std::size_t i = 0; i < 30; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = 50.0;
        pt.accelerationLimit = 500.0;
        pt.velocity = 30.0 + 20.0 * std::sin(3.0 * M_PI * s / 100.0);
        pt.velocity = std::max(pt.velocity, 0.0);
        pt.acceleration = 0;
        pt.jerk = 0;
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }

    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    cfg.epsilonVelocity = 1e-3;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    const auto& seg = renurbs.perSegment[0];
    ASSERT_TRUE(seg.velocity.curve.has_value());
    const auto& curve = *seg.velocity.curve;
    double segLen = seg.sEnd - seg.sStart;

    for (const auto& pt : profile.points()) {
        double u = (pt.arcLength - seg.sStart) / segLen;
        if (u < 0.0) u = 0.0;
        if (u > 1.0) u = 1.0;
        double uMin = curve.knotMin();
        double uMax = curve.knotMax();
        double uu = uMin + u * (uMax - uMin);
        double val = curve.evaluate(uu)[0];
        EXPECT_NEAR(val, pt.velocity, cfg.epsilonVelocity * 100)
            << "Sample interpolation failed at s=" << pt.arcLength;
    }
}

TEST(ReNURBSEdgeCasesTest, Regression_RealWorldMultiSegmentPath) {
    // Simulate a 200-segment path (stress test)
    std::size_t nSegs = 50; // reduced from 200 for test speed
    double segLen = 2.0;
    auto path = makeMultiSegmentPath(nSegs, segLen);
    double totalLen = nSegs * segLen;

    SampledVelocityProfile profile;
    int n = 200;
    double ds = totalLen / (n - 1);
    double t = 0;
    for (int i = 0; i < n; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = 100.0;
        pt.accelerationLimit = 500.0;
        pt.velocity = 50.0 * (1.0 - std::cos(M_PI * s / totalLen)) / 2.0;
        pt.acceleration = 0;
        pt.jerk = 0;
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }

    KinematicLimits<2, double> limits;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    cfg.maxControlPointsPerSegment = 32;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    // Should build without crash
    EXPECT_GE(renurbs.perSegment.size(), 1u);
    // Each segment should have CP count ≤ 32
    for (const auto& seg : renurbs.perSegment) {
        EXPECT_LE(seg.velocity.numControlPoints, 32u);
    }
}

TEST(ReNURBSEdgeCasesTest, Regression_RealGcodeFixture) {
    // Plan §7.5: exercise the real production path
    // (PlanningSegmentBuilder → piecewise NURBS → PathAdapter → ReNURBS)
    // on an actual sliced G-code file. The fixture is not stored in the
    // repo — set TETHER_RENURBS_GCODE=/path/to/file.gcode to enable.
    auto gcode = loadGcodeFixture();
    if (!gcode) {
        GTEST_SKIP() << "TETHER_RENURBS_GCODE not set or unreadable";
    }

    auto parsed = GCode::PlanningSegmentBuilder::fromText(*gcode);
    ASSERT_TRUE(parsed.error.ok()) << "G-code parse failed";
    ASSERT_FALSE(parsed.segments.empty());

    auto nurbs = tether::motion::piecewiseNurbsFromSegments(parsed.segments);
    ASSERT_GT(nurbs.path.numPieces(), 0u);
    const double totalLen = nurbs.path.totalLength();
    ASSERT_GT(totalLen, 0.0);

    PathAdapter<3, double> path(nurbs.path);

    // Synthetic trapezoidal profile over the real path length.
    SampledVelocityProfile profile;
    const std::size_t n = 400;
    const double ds = totalLen / (n - 1);
    const double vMax = 60.0, aMax = 3000.0;
    double t = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double s = i * ds;
        const double u = s / totalLen;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = vMax;
        pt.accelerationLimit = aMax;
        pt.velocity = vMax * std::sin(M_PI * u);
        pt.acceleration = vMax * M_PI / totalLen * std::cos(M_PI * u);
        pt.jerk = -vMax * M_PI * M_PI / (totalLen * totalLen) * std::sin(M_PI * u);
        if (i > 0) {
            const double prevV = profile.points().back().velocity;
            const double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }

    KinematicLimits<3, double> limits;
    limits.path.maxPathVelocity = vMax;
    limits.path.maxPathAcceleration = aMax;
    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    cfg.maxControlPointsPerSegment = 32;

    auto renurbs = buildReNURBSProfile<3>(profile, path, limits, cfg);
    EXPECT_GE(renurbs.perSegment.size(), 1u);
    for (const auto& seg : renurbs.perSegment) {
        EXPECT_LE(seg.velocity.numControlPoints, 32u);
    }
}
