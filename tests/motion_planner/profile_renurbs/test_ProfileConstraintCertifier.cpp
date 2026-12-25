/**
 * @file test_ProfileConstraintCertifier.cpp
 * @brief Unit tests for ProfileConstraintCertifier (ReNURBS §7.3).
 */

#include <gtest/gtest.h>
#include "tether/motion_planner/profile_renurbs/ProfileConstraintCertifier.hpp"
#include "tether/motion_planner/profile_renurbs/ReNURBSProfileBuilder.hpp"
#include "tether/motion_planner/VelocityProfile.hpp"
#include "tether/motion_planner/PathAdapter.hpp"
#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "ReNURBSTestHelpers.hpp"

#include <cmath>

using namespace tether::motion::profile_renurbs;
using namespace MotionPlanner;
using namespace renurbs_test;
using tether::motion::NurbsCurve;
using tether::motion::RVec;
using tether::motion::PiecewiseNurbsPath;

TEST(ProfileConstraintCertifierTest, CertifiesCompliantProfile) {
    auto path = makeLinearPath2D(100.0);
    auto profile = makeSimpleProfile(100.0, 50.0, 50);
    KinematicLimits<2, double> limits;
    limits.path.maxPathVelocity = 50.0;
    limits.path.maxPathAcceleration = 500.0;

    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    auto cert = certifyReNURBSProfile(renurbs, profile, path, limits, 1e-5);
    EXPECT_TRUE(cert.compliant);
    EXPECT_TRUE(cert.violations.empty());
}

TEST(ProfileConstraintCertifierTest, RejectsViolatingProfile) {
    // Build a ReNURBSProfile with a deliberately violating curve.
    ReNURBSProfile renurbs;
    ReNURBSSegmentProfile seg;
    seg.segmentIndex = 0;
    seg.sStart = 0.0;
    seg.sEnd = 100.0;

    // Create a curve with a control point way above the limit (50.0)
    std::vector<RVec> cps = {RVec{0.0}, RVec{100.0}, RVec{50.0}, RVec{0.0}};
    std::vector<double> weights(4, 1.0);
    std::vector<double> knots = {0, 0, 0, 0, 1, 1, 1, 1}; // clamped cubic
    seg.velocity.curve = NurbsCurve(cps, weights, knots, 3);
    seg.velocity.numControlPoints = 4;

    // Constant acceleration and time curves (not relevant to this test)
    std::vector<RVec> constCps = {RVec{0.0}, RVec{0.0}};
    seg.acceleration.curve = NurbsCurve(constCps, {1.0, 1.0}, {0, 0, 1, 1}, 1);
    seg.time.curve = NurbsCurve(constCps, {1.0, 1.0}, {0, 0, 1, 1}, 1);

    renurbs.perSegment.push_back(std::move(seg));

    // Build a profile with v_lim = 50.0
    auto path = makeLinearPath2D(100.0);
    auto profile = makeSimpleProfile(100.0, 50.0, 50);
    KinematicLimits<2, double> limits;
    limits.path.maxPathVelocity = 50.0;

    auto cert = certifyReNURBSProfile(renurbs, profile, path, limits, 1e-5);
    EXPECT_FALSE(cert.compliant);
    EXPECT_FALSE(cert.violations.empty());
}

TEST(ProfileConstraintCertifierTest, ContinuityReportPopulated) {
    auto path = makeLinearPath2D(100.0);
    auto profile = makeSimpleProfile(100.0, 50.0, 50);
    KinematicLimits<2, double> limits;

    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    auto cert = certifyReNURBSProfile(renurbs, profile, path, limits, 1e-5);
    EXPECT_EQ(cert.continuity.size(), renurbs.perSegment.size());
}

TEST(ProfileConstraintCertifierTest, EmptyProfileCertifiesAsCompliant) {
    auto path = makeLinearPath2D(100.0);
    SampledVelocityProfile profile;
    KinematicLimits<2, double> limits;
    ReNURBSProfile renurbs;

    auto cert = certifyReNURBSProfile(renurbs, profile, path, limits, 1e-5);
    EXPECT_TRUE(cert.compliant);
    EXPECT_TRUE(cert.violations.empty());
}

TEST(ProfileConstraintCertifierTest, JerkCertificationWhenJerkLimited) {
    auto path = makeLinearPath2D(100.0);
    auto profile = makeSimpleProfile(100.0, 50.0, 50);
    KinematicLimits<2, double> limits;
    limits.path.maxPathJerk = 5000.0;
    limits.path.jerkLimitEnabled = true;

    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    auto cert = certifyReNURBSProfile(renurbs, profile, path, limits, 1e-5);
    // The jerk curve should be certified against jMax
    // (may or may not be compliant depending on the profile, but the
    //  certifier should run without crashing)
    EXPECT_TRUE(cert.compliant || !cert.violations.empty());
}

TEST(ProfileConstraintCertifierTest, LipschitzBoundTight) {
    // The Lipschitz branch-and-bound must tighten the max-overshoot
    // bracket to within the requested certificate width.
    auto path = makeLinearPath2D(100.0);
    auto profile = makeSimpleProfile(100.0, 50.0, 50);
    KinematicLimits<2, double> limits;
    limits.path.maxPathVelocity = 50.0;
    limits.path.maxPathAcceleration = 500.0;

    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    constexpr double kEps = 1e-5;
    auto cert = certifyReNURBSProfile(renurbs, profile, path, limits, kEps);
    EXPECT_TRUE(cert.compliant);
    EXPECT_LE(cert.lipschitzWidth, kEps)
        << "achieved width " << cert.lipschitzWidth << " > " << kEps;
}

TEST(ProfileConstraintCertifierTest, InterpolationCertificate) {
    // A faithful fit interpolates every sample within its QuantitySpec
    // epsilon; the certificate reports the worst residual.
    auto path = makeLinearPath2D(100.0);
    auto profile = makeSimpleProfile(100.0, 50.0, 50);
    KinematicLimits<2, double> limits;
    limits.path.maxPathVelocity = 50.0;
    limits.path.maxPathAcceleration = 500.0;

    ReNURBSConfig cfg;
    cfg.enabled = true;
    cfg.certify = false;
    auto renurbs = buildReNURBSProfile(profile, path, limits, cfg);

    auto cert = certifyReNURBSProfile(renurbs, profile, path, limits, 1e-5);
    EXPECT_TRUE(cert.interpolationCompliant);
    // Tightest per-quantity epsilon is epsilonVelocity = 1e-4.
    EXPECT_LE(cert.maxInterpolationError, 1.1e-4)
        << "maxInterpolationError=" << cert.maxInterpolationError;

    // A curve that ignores the samples must fail the interpolation
    // certificate even when it stays under the limits.
    ReNURBSProfile bad;
    ReNURBSSegmentProfile seg;
    seg.segmentIndex = 0;
    seg.sStart = 0.0;
    seg.sEnd = 100.0;
    std::vector<RVec> cps = {RVec{0.0}, RVec{50.0}, RVec{50.0}, RVec{0.0}};
    seg.velocity.curve = NurbsCurve(cps, std::vector<double>(4, 1.0),
                                    {0, 0, 0, 0, 1, 1, 1, 1}, 3);
    seg.velocity.numControlPoints = 4;
    std::vector<RVec> constCps = {RVec{0.0}, RVec{0.0}};
    seg.acceleration.curve = NurbsCurve(constCps, {1.0, 1.0}, {0, 0, 1, 1}, 1);
    seg.time.curve = NurbsCurve(constCps, {1.0, 1.0}, {0, 0, 1, 1}, 1);
    bad.perSegment.push_back(std::move(seg));

    auto badCert = certifyReNURBSProfile(bad, profile, path, limits, 1e-5);
    EXPECT_FALSE(badCert.interpolationCompliant);
    // Constraint compliance is a separate certificate: the bad curve
    // stays under the limits, so `compliant` remains true.
    EXPECT_TRUE(badCert.compliant);
}
