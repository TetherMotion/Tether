/// @file GCodeCompareTests.cpp
/// @brief Tests for the gcode_compare geometry/velocity comparison core
///
/// The core (everything except argparse/main) lives in
/// `examples/gcode_compare_core.{hpp,cpp}` and is linked directly here — no
/// process spawning.

#include "gcode_compare_core.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <string>

using namespace gcode_compare;

namespace {

CompareOptions fastOptions() {
    CompareOptions o;
    o.sampleStepMm = 0.2;  // keep the fixtures small/fast
    return o;
}

/// A straight extruding move along +X.
std::string straightLine(double length, double feed) {
    return "G1 X" + std::to_string(length) + " F" + std::to_string(feed) +
           " E" + std::to_string(length * 0.05) + "\n";
}

/// A tessellated quarter circle of radius r, n chords.
std::string tessellatedArc(double r, int n, double feed) {
    std::string g;
    g += "G1 X" + std::to_string(r) + " Y0 F" + std::to_string(feed) +
         " E0.1\n";
    for (int i = 1; i <= n; ++i) {
        const double a = M_PI / 2 * i / n;
        const double x = r * std::cos(a);
        const double y = r * std::sin(a);
        g += "G1 X" + std::to_string(x) + " Y" + std::to_string(y) + " E" +
             std::to_string(0.1 + 0.01 * i) + "\n";
    }
    return g;
}

} // namespace

TEST(GCodeCompare, IdenticalFilesPass) {
    const std::string g = straightLine(10.0, 3000.0);
    const auto r = compare(g, g, fastOptions());
    ASSERT_GT(r.geometry.samples, 0u);
    EXPECT_LT(r.geometry.max, 1e-9);
    EXPECT_TRUE(r.geometryOk);
    EXPECT_TRUE(r.feedOk);
    EXPECT_TRUE(r.pass);
    EXPECT_NEAR(r.lengthRatio, 1.0, 1e-9);
}

TEST(GCodeCompare, KnownOffsetDetected) {
    // Candidate shifted +0.01 mm in Y (perpendicular to the path, so the
    // offset actually shows up as a distance).
    const std::string ref =
        "G1 X10 Y0 F3000 E0.5\nG1 X20 Y0 E1.0\n";
    const std::string cand =
        "G1 X10 Y0.01 F3000 E0.5\nG1 X20 Y0.01 E1.0\n";
    auto opts = fastOptions();
    opts.geomTolMm = 0.02;
    const auto r = compare(ref, cand, opts);
    ASSERT_GT(r.geometry.samples, 0u);
    EXPECT_NEAR(r.geometry.max, 0.01, 1e-4);
    EXPECT_TRUE(r.pass) << "0.01 mm is within the 0.02 mm tolerance";

    opts.geomTolMm = 0.005;
    const auto strict = compare(ref, cand, opts);
    EXPECT_FALSE(strict.geometryOk);
    EXPECT_FALSE(strict.pass);
}

TEST(GCodeCompare, FeedChangeDetected) {
    // Same geometry, second move at half the feed.
    const std::string ref =
        "G1 X10 Y0 F3000 E0.5\nG1 X20 Y0 E1.0\n";
    const std::string cand =
        "G1 X10 Y0 F3000 E0.5\nG1 X20 Y0 F1500 E1.0\n";
    auto opts = fastOptions();
    opts.maxFeedMismatchFrac = 0.01;
    const auto r = compare(ref, cand, opts);
    ASSERT_GT(r.geometry.samples, 0u);
    EXPECT_GT(r.velocity.mismatches, 0u);
    EXPECT_NEAR(r.velocity.maxRelDiff, 0.5, 1e-6);
    EXPECT_FALSE(r.feedOk);
    EXPECT_FALSE(r.pass);
    ASSERT_FALSE(r.topMismatches.empty());
    EXPECT_NEAR(r.topMismatches.front().relDiff, 0.5, 1e-6);
    EXPECT_GT(r.topMismatches.front().refLine, 0u);
}

TEST(GCodeCompare, TessellationVsArcMatches) {
    // Tessellated arc (reference) vs the exact G2 arc (candidate): the only
    // deviation is the tessellation sagitta. This is THE end-to-end
    // recompression sanity case.
    const double r = 25.0;
    const int n = 40;
    const std::string ref = tessellatedArc(r, n, 3000.0);

    std::string cand =
        "G1 X" + std::to_string(r) + " Y0 F3000 E0.1\n";
    cand += "G3 X0 Y" + std::to_string(r) + " I" + std::to_string(-r) +
            " J0 E0.5\n";

    auto opts = fastOptions();
    opts.sampleStepMm = 0.1;
    const auto res = compare(ref, cand, opts);
    ASSERT_GT(res.geometry.samples, 0u);

    const double chord = r * (M_PI / 2) / n;
    const double sagitta = chord * chord / (8.0 * r);
    EXPECT_LT(res.geometry.max, sagitta * 1.5 + 1e-3);
    EXPECT_NEAR(res.lengthRatio, 1.0, 0.01);
}

TEST(GCodeCompare, ReorderedFileWarns) {
    // Swapped moves: the ordered matcher must report divergence.
    const std::string ref =
        "G1 X10 Y0 F3000 E0.5\nG1 X10 Y10 E1.0\n";
    const std::string cand =
        "G1 X0 Y10 F3000 E0.5\nG1 X10 Y10 E1.0\n";
    const auto r = compare(ref, cand, fastOptions());
    EXPECT_GT(r.lookaheadTriggered, 0u);
}

TEST(GCodeCompare, VerdictLogicPassFail) {
    const std::string ref =
        "G1 X10 Y0 F3000 E0.5\nG1 X20 Y0 E1.0\n";
    const std::string cand =
        "G1 X10 Y0.01 F3000 E0.5\nG1 X20 Y0.01 E1.0\n";

    auto opts = fastOptions();
    // Threshold semantics are `max <= tol` — equality passes. Derive the
    // exact measured maximum so the boundary is tested without FP noise.
    const auto probe = compare(ref, cand, opts);
    const double d = probe.geometry.max;
    ASSERT_GT(d, 0.0);

    opts.geomTolMm = d;  // exactly at the boundary
    EXPECT_TRUE(compare(ref, cand, opts).geometryOk);

    opts.geomTolMm = d * (1.0 - 1e-6);  // just below
    EXPECT_FALSE(compare(ref, cand, opts).geometryOk);
}

TEST(GCodeCompare, TotalsReported) {
    const std::string ref = "G1 X10 Y0 F3000 E0.5\n";
    const std::string cand = "G1 X10 Y0 F3000 E0.4\n";
    const auto r = compare(ref, cand, fastOptions());
    EXPECT_NEAR(r.pathLengthRef, 10.0, 1e-6);
    EXPECT_NEAR(r.pathLengthCand, 10.0, 1e-6);
    EXPECT_NEAR(r.extrusionRef, 0.5, 1e-9);
    EXPECT_NEAR(r.extrusionCand, 0.4, 1e-9);
    EXPECT_NEAR(r.extrusionDiff, -0.1, 1e-9);
}

TEST(GCodeCompare, ReportHasFixedSections) {
    const std::string g = straightLine(10.0, 3000.0);
    auto r = compare(g, g, fastOptions());
    r.referencePath = "ref.gcode";
    r.candidatePath = "cand.gcode";
    const std::string report = formatReport(r, fastOptions());
    EXPECT_NE(report.find("[geometry]"), std::string::npos);
    EXPECT_NE(report.find("[velocities]"), std::string::npos);
    EXPECT_NE(report.find("[totals]"), std::string::npos);
    EXPECT_NE(report.find("verdict: PASS"), std::string::npos);
}

TEST(GCodeCompare, EmptyInputReportsParseError) {
    std::string error;
    const auto r = compare("", "G1 X1 F100\n", fastOptions(), &error);
    EXPECT_EQ(r.geometry.samples, 0u);
    EXPECT_FALSE(error.empty());
}
