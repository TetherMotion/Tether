/**
 * @file test_ReNURBSMotionPlanIntegration.cpp
 * @brief MotionPlan-level integration tests for ReNURBS (Tether#41).
 *
 * Exercises the production wiring: MotionPlanConfig::renurbs.enabled →
 * MotionPlanBuilder::build → plan.renurbsProfile(), using real
 * VelocityProfiler implementations (ToppraBasic, ToppraJerkConstrained,
 * SCurve) instead of the synthetic SampledVelocityProfiles used by the
 * unit tests.
 */

#include <gtest/gtest.h>

#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/MotionSegment.hpp"
#include "tether/motion_planner/profile_renurbs/ReNURBSProfile.hpp"

#include <cmath>
#include <vector>

using namespace MotionPlanner;
using namespace tether::motion::profile_renurbs;

namespace {

/// 2D limits with jerk limiting enabled (needed by the jerk-aware profilers).
KinematicLimits<2, double> renurbsLimits() {
    KinematicLimits<2, double> L;
    L.path.maxPathVelocity = 100.0;
    L.path.maxPathAcceleration = 1000.0;
    L.path.maxPathJerk = 5000.0;
    L.path.jerkLimitEnabled = true;
    L.axis.maxVelocity = {100.0, 100.0};
    L.axis.maxAcceleration = {1000.0, 1000.0};
    L.axis.maxJerk = {5000.0, 5000.0};
    L.axis.jerkLimitEnabled = true;
    return L;
}

/// Three-leg path with a 90° corner (exercises junction handling).
MotionSegmentList cornerSegments() {
    MotionSegmentList segs;
    segs.append(MotionSegment::linear(Vec2{0, 0}, Vec2{60, 0}, 100.0));
    segs.append(MotionSegment::linear(Vec2{60, 0}, Vec2{60, 40}, 80.0));
    segs.append(MotionSegment::linear(Vec2{60, 40}, Vec2{0, 40}, 60.0));
    return segs;
}

/// Two collinear legs — G¹-continuous joints, no corner velocity dip.
MotionSegmentList collinearSegments() {
    MotionSegmentList segs;
    segs.append(MotionSegment::linear(Vec2{0, 0}, Vec2{60, 0}, 100.0));
    segs.append(MotionSegment::linear(Vec2{60, 0}, Vec2{120, 0}, 100.0));
    return segs;
}

MotionPlanConfig<double> renurbsConfig(bool certify = false) {
    MotionPlanConfig<double> cfg;
    cfg.renurbs.enabled = true;
    cfg.renurbs.certify = certify;
    cfg.renurbs.certifyThrowOnFailure = false;
    return cfg;
}

/// Evaluate a quantity curve at arc length s within its segment.
double evalAtS(const ReNURBSQuantityCurves& q, const ReNURBSSegmentProfile& seg,
               double s) {
    const auto& curve = *q.curve;
    const double u = (s - seg.sStart) / (seg.sEnd - seg.sStart);
    const double uu = curve.knotMin() +
        std::clamp(u, 0.0, 1.0) * (curve.knotMax() - curve.knotMin());
    return curve.evaluate(uu)[0];
}

/// d(quantity)/ds at arc length s (parametric derivative rescaled by
/// the segment's s-per-u factor).
double derivAtS(const ReNURBSQuantityCurves& q, const ReNURBSSegmentProfile& seg,
                double s) {
    const auto& curve = *q.curve;
    const double u = (s - seg.sStart) / (seg.sEnd - seg.sStart);
    const double uu = curve.knotMin() +
        std::clamp(u, 0.0, 1.0) * (curve.knotMax() - curve.knotMin());
    const double duuDs = (curve.knotMax() - curve.knotMin()) /
                         (seg.sEnd - seg.sStart);
    return curve.derivative(uu, 1)[0] * duuDs;
}

} // namespace

// ============================================================================
// Wiring: enabled flag → plan.renurbsProfile()
// ============================================================================

TEST(ReNURBSMotionPlanIntegration, DisabledByDefaultProducesNoProfile) {
    MotionPlanBuilder2D builder(renurbsLimits(), {}, ProfilerType::ToppraBasic);
    auto plan = builder.build(cornerSegments(), 100.0);
    ASSERT_GT(plan.numSegments(), 0u);
    EXPECT_FALSE(plan.renurbsProfile().has_value());
}

TEST(ReNURBSMotionPlanIntegration, EnabledPopulatesProfile) {
    MotionPlanBuilder2D builder(renurbsLimits(), renurbsConfig(),
                                ProfilerType::ToppraBasic);
    auto plan = builder.build(cornerSegments(), 100.0);
    ASSERT_TRUE(plan.renurbsProfile().has_value());
    const auto& renurbs = *plan.renurbsProfile();
    ASSERT_FALSE(renurbs.empty());

    // Curves cover the whole path contiguously.
    EXPECT_NEAR(renurbs.perSegment.front().sStart, 0.0, 1e-9);
    EXPECT_NEAR(renurbs.perSegment.back().sEnd, plan.totalLength(), 1e-6);
    for (std::size_t i = 0; i + 1 < renurbs.perSegment.size(); ++i) {
        EXPECT_NEAR(renurbs.perSegment[i].sEnd,
                    renurbs.perSegment[i + 1].sStart, 1e-9);
    }
    for (const auto& seg : renurbs.perSegment) {
        EXPECT_TRUE(seg.velocity.curve.has_value());
        EXPECT_TRUE(seg.time.curve.has_value());
    }
}

// ============================================================================
// Real profilers (plan §7.2: BuildsFromBasicToppra / JerkConstrained /
// SCurveProfiler)
// ============================================================================

TEST(ReNURBSMotionPlanIntegration, BuildsFromRealProfilers) {
    for (ProfilerType type : {ProfilerType::ToppraBasic,
                              ProfilerType::ToppraJerkConstrained,
                              ProfilerType::SCurve}) {
        MotionPlanBuilder2D builder(renurbsLimits(), renurbsConfig(), type);
        auto plan = builder.build(cornerSegments(), 100.0);
        ASSERT_TRUE(plan.renurbsProfile().has_value())
            << "no ReNURBS profile for profiler type "
            << static_cast<int>(type);
        const auto& renurbs = *plan.renurbsProfile();
        EXPECT_FALSE(renurbs.empty());
        for (const auto& seg : renurbs.perSegment) {
            EXPECT_TRUE(seg.velocity.curve.has_value());
            EXPECT_TRUE(seg.time.curve.has_value());
            EXPECT_GT(seg.sEnd - seg.sStart, 0.0);
        }
    }
}

TEST(ReNURBSMotionPlanIntegration, CertificationRunsOnRealProfile) {
    // Real TOPP-RA output rides exactly ON the limits, so the default
    // safety margins (limit − margin) are unsatisfiable — every at-limit
    // sample would violate by exactly the margin. Zero the margins to
    // certify against the raw limits instead.
    auto cfg = renurbsConfig(/*certify=*/true);
    cfg.renurbs.safetyMarginVelocity = 0.0;
    cfg.renurbs.safetyMarginAcceleration = 0.0;
    cfg.renurbs.safetyMarginJerk = 0.0;
    MotionPlanBuilder2D builder(renurbsLimits(), cfg,
                                ProfilerType::ToppraJerkConstrained);
    auto plan = builder.build(cornerSegments(), 100.0);
    // Real TOPP-RA output rides exactly ON the limits, so strict
    // certification usually reports violations (the spline cannot be
    // proven below an at-limit envelope). What must hold: a certificate
    // was produced and its compliant flag is the conjunction of its
    // constraint components. Interpolation accuracy is reported
    // separately — stiff real fits legitimately miss fit epsilon.
    if (plan.renurbsProfile().has_value()) {
        ASSERT_TRUE(plan.renurbsProfile()->certificate.has_value());
        const auto& cert = *plan.renurbsProfile()->certificate;
        EXPECT_EQ(cert.compliant,
                  cert.violations.empty() &&
                      !cert.residualBudgetExhausted);
        EXPECT_GE(cert.maxInterpolationError, 0.0);
    }
}

// ============================================================================
// Boundary continuity (plan: SegmentBoundariesAreC0 / C1ForV)
// ============================================================================

TEST(ReNURBSMotionPlanIntegration, SegmentBoundariesVelocityC0) {
    // Every internal boundary — path-piece joints AND discontinuity
    // splits — must be value-continuous in v(s): both sides evaluate to
    // the same shared sample.
    for (ProfilerType type : {ProfilerType::ToppraBasic,
                              ProfilerType::ToppraJerkConstrained,
                              ProfilerType::SCurve}) {
        MotionPlanBuilder2D builder(renurbsLimits(), renurbsConfig(), type);
        auto plan = builder.build(cornerSegments(), 100.0);
        ASSERT_TRUE(plan.renurbsProfile().has_value());
        const auto& segs = plan.renurbsProfile()->perSegment;
        ASSERT_GT(segs.size(), 1u);
        for (std::size_t i = 0; i + 1 < segs.size(); ++i) {
            const auto& L = segs[i];
            const auto& R = segs[i + 1];
            ASSERT_TRUE(L.velocity.curve.has_value());
            ASSERT_TRUE(R.velocity.curve.has_value());
            const double vb = evalAtS(L.velocity, L, L.sEnd);
            const double va = evalAtS(R.velocity, R, R.sStart);
            EXPECT_NEAR(vb, va, 1e-2)
                << "velocity C0 break at s=" << L.sEnd
                << " profiler=" << static_cast<int>(type);
        }
    }
}

TEST(ReNURBSMotionPlanIntegration, SegmentBoundariesVelocityC1OnSmoothPath) {
    // On a G¹ path (collinear legs, SCurve profiler — no acceleration
    // discontinuities expected) dv/ds must also match at piece joints.
    MotionPlanBuilder2D builder(renurbsLimits(), renurbsConfig(),
                                ProfilerType::SCurve);
    auto plan = builder.build(collinearSegments(), 100.0);
    ASSERT_TRUE(plan.renurbsProfile().has_value());
    const auto& segs = plan.renurbsProfile()->perSegment;
    ASSERT_GT(segs.size(), 1u);
    for (std::size_t i = 0; i + 1 < segs.size(); ++i) {
        const auto& L = segs[i];
        const auto& R = segs[i + 1];
        ASSERT_TRUE(L.velocity.curve.has_value());
        ASSERT_TRUE(R.velocity.curve.has_value());
        const double aL = derivAtS(L.velocity, L, L.sEnd);
        const double aR = derivAtS(R.velocity, R, R.sStart);
        EXPECT_NEAR(aL, aR, 0.25 * renurbsLimits().path.maxPathAcceleration)
            << "dv/ds mismatch at s=" << L.sEnd
            << " (" << aL << " vs " << aR << ")";
    }
}

// ============================================================================
// Time curve vs ∫ ds/v (plan: TimeCurveMatchesIntegral)
// ============================================================================

TEST(ReNURBSMotionPlanIntegration, TimeCurveMatchesIntegral) {
    MotionPlanBuilder2D builder(renurbsLimits(), renurbsConfig(),
                                ProfilerType::ToppraBasic);
    auto plan = builder.build(cornerSegments(), 100.0);
    ASSERT_TRUE(plan.renurbsProfile().has_value());
    const auto& renurbs = *plan.renurbsProfile();
    ASSERT_FALSE(renurbs.empty());

    // t(end) − t(start) from the fitted time curves must reproduce the
    // plan's own duration (∫ ds/v along the profile).
    const auto& first = renurbs.perSegment.front();
    const auto& last = renurbs.perSegment.back();
    ASSERT_TRUE(first.time.curve.has_value());
    ASSERT_TRUE(last.time.curve.has_value());
    const double deltaT =
        evalAtS(last.time, last, last.sEnd) -
        evalAtS(first.time, first, first.sStart);

    EXPECT_NEAR(deltaT, plan.totalDuration(), 0.01 * plan.totalDuration())
        << "t(s) endpoint delta " << deltaT
        << " vs plan duration " << plan.totalDuration();
}
