/// @file HausdorffCertifierTests.cpp
/// @brief Tests for the both-direction certified Hausdorff bound

#include "tether/motion_planner/geometry/recompress/HausdorffCertifier.hpp"
#include "tether/motion_planner/geometry/recompress/detail/PolylineGeometry.hpp"
#include "TestHelpers.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using namespace tether::motion;
using namespace tether::motion::recompress;

TEST(HausdorffCertifier, ExactLineCertifiesWithinTolerance) {
    // A line certified against its own chord chain. The reported number is a
    // deliberately conservative interval bound (0.5·h·max|C'| on the coarsest
    // accepted interval), never the true — zero — deviation.
    const RVec a{0.0, 0.0, 0.0}, b{10.0, 0.0, 0.0};
    std::vector<RVec> vts;
    for (int i = 0; i <= 10; ++i) vts.push_back(RVec{1.0 * i, 0.0, 0.0});
    const auto params = detail::chordParams(vts);

    const NurbsCurve line = NurbsCurve::fromLine(a, b);
    HausdorffCertifier cert;
    const auto res = cert.certify(line, vts, params, 0.02);
    EXPECT_TRUE(res.ok);
    EXPECT_LE(res.deviation, 0.02);
}

TEST(HausdorffCertifier, OffsetCircleDetectedBeyondTolerance) {
    // Chords sampled on radius r+δ certified against an exact arc of radius r:
    // a δ offset must be rejected when the tolerance is below δ, and accepted
    // (with a bound of at least δ) when it is comfortably above.
    const double r = 1.0, delta = 0.05;
    const auto vts = tether::motion::testing::tessellateArc(
        RVec{0.0, 0.0, 0.0}, r + delta, 0.0, M_PI / 2, 400);
    const auto params = detail::chordParams(vts);

    const NurbsCurve arc = NurbsCurve::fromArc(
        RVec{0.0, 0.0, 0.0}, r, RVec{1.0, 0.0, 0.0}, RVec{0.0, 1.0, 0.0},
        0.0, M_PI / 2);
    HausdorffCertifier cert;

    const auto rejected = cert.certify(arc, vts, params, 0.02);
    EXPECT_FALSE(rejected.ok);
    EXPECT_GE(rejected.deviation, delta - 1e-9);

    const auto accepted = cert.certify(arc, vts, params, 0.2);
    EXPECT_TRUE(accepted.ok);
    EXPECT_GE(accepted.deviation, delta - 1e-9);
    EXPECT_LE(accepted.deviation, 0.2);
}

TEST(HausdorffCertifier, SplitHintNearWorstVertex) {
    // A straight chain with one planted bump at index 7.
    std::vector<RVec> vts;
    for (int i = 0; i <= 20; ++i)
        vts.push_back(RVec{1.0 * i, i == 7 ? 0.5 : 0.0, 0.0});
    const auto params = detail::chordParams(vts);

    const NurbsCurve line =
        NurbsCurve::fromLine(vts.front(), vts.back());
    HausdorffCertifier cert;
    const auto res = cert.certify(line, vts, params, 0.02);
    EXPECT_FALSE(res.ok);
    EXPECT_GE(res.splitHint, 6u);
    EXPECT_LE(res.splitHint, 8u);
}

TEST(HausdorffCertifier, BothDirectionsCovered) {
    // Chords are all *on* the arc of radius r, so direction 1 (vertices →
    // curve) is fine for a small radius fit, but the exact arc bulges away
    // from the chord between vertices — direction 2 must catch it.
    const double r = 5.0;
    const auto vts = tether::motion::testing::tessellateArc(
        RVec{0.0, 0.0, 0.0}, r, 0.0, M_PI / 2, 8);
    const auto params = detail::chordParams(vts);

    const NurbsCurve arc = NurbsCurve::fromArc(
        RVec{0.0, 0.0, 0.0}, r, RVec{1.0, 0.0, 0.0}, RVec{0.0, 1.0, 0.0},
        0.0, M_PI / 2);
    HausdorffCertifier cert;
    // Tolerance below the sagitta of a coarse 8-chord tessellation.
    const double sagitta = (r * M_PI / 2 / 8) * (r * M_PI / 2 / 8) / (8.0 * r);
    const auto res = cert.certify(arc, vts, params, 0.5 * sagitta);
    EXPECT_FALSE(res.ok);
    EXPECT_GT(res.deviation, 0.5 * sagitta);
}
