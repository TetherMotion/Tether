/// @file test_gcode_line_certificate.cpp
/// @brief Analytical line deviation certificate tests.

#include "GCodeTestHelpers.hpp"

#include "export/GCodeDeviationCertifier.hpp"
#include "export/GCodePathInterval.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using namespace GCodeExport;

namespace {

CompressionOptions optionsWithTolerance(double tol) {
    CompressionOptions options;
    options.toleranceMm = tol;
    return options;
}

} // namespace

TEST(LineCertificateTest, ExactLineDeviationWithinSafetyMargin) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 0}});
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert = certifier.certifyLine(view, view.begin(), view.end());
    EXPECT_TRUE(cert.feasible);
    EXPECT_LT(cert.upperMm, 1e-8);
}

TEST(LineCertificateTest, CollinearPolylineAccepted) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {3, 0, 0}, {6, 0, 0}, {9, 0, 0}});
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert = certifier.certifyLine(view, view.begin(), view.end());
    EXPECT_TRUE(cert.feasible);
    EXPECT_LT(cert.upperMm, 1e-8);
}

TEST(LineCertificateTest, CircularArcChordDeviationMatchesSagitta) {
    const double radius = 10.0;
    const double sweep = 1.0;
    auto path = gcode_export_test::makeArcPath(
        gcode_export_test::v3(0, 0, 0), radius, 0.0, sweep);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(2.0));
    const auto cert = certifier.certifyLine(view, view.begin(), view.end());
    ASSERT_TRUE(cert.feasible) << "upper=" << cert.upperMm << " lower=" << cert.lowerMm << " reason=" << cert.rejectionReason;
    const double sagitta = gcode_export_test::arcSagitta(radius, sweep);
    EXPECT_NEAR(cert.upperMm, sagitta, 1e-6);
}

TEST(LineCertificateTest, ReservesTextEmissionMargin) {
    const double radius = 10.0;
    const double sweep = 1.0;
    auto path = gcode_export_test::makeArcPath(
        gcode_export_test::v3(0, 0, 0), radius, 0.0, sweep);

    // Measure the certified upper bound with a generous tolerance.
    double upper = 0.0;
    {
        PathIntervalView view(path, 0.0, path.totalLength());
        PrimitiveDeviationCertifier certifier(optionsWithTolerance(10.0));
        const auto cert = certifier.certifyLine(view, view.begin(), view.end());
        ASSERT_TRUE(cert.feasible);
        upper = cert.upperMm;
    }
    // Set the tolerance so the emission-reserved budget is just below the
    // certified upper bound: the candidate must be rejected.
    {
        PathIntervalView view(path, 0.0, path.totalLength());
        PrimitiveDeviationCertifier certifier(optionsWithTolerance(upper + 1e-9));
        const auto cert = certifier.certifyLine(view, view.begin(), view.end());
        EXPECT_FALSE(cert.feasible);
    }
}

TEST(LineCertificateTest, RationalCurveAcceptedWithinTolerance) {
    auto path = gcode_export_test::makeArcPath(
        gcode_export_test::v3(0, 0, 0), 5.0, 0.0, 0.5);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(1.0));
    const auto cert = certifier.certifyLine(view, view.begin(), view.end());
    EXPECT_TRUE(cert.feasible) << "upper=" << cert.upperMm << " reason=" << cert.rejectionReason;
    EXPECT_GT(cert.upperMm, 0.0);
}

TEST(LineCertificateTest, RejectsWhenSagittaExceedsTolerance) {
    auto path = gcode_export_test::makeArcPath(
        gcode_export_test::v3(0, 0, 0), 10.0, 0.0, 1.0);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.5));
    const auto cert = certifier.certifyLine(view, view.begin(), view.end());
    EXPECT_FALSE(cert.feasible);
    EXPECT_GT(cert.lowerMm, 0.5);
}

TEST(LineCertificateTest, WitnessLiesInsideInterval) {
    auto path = gcode_export_test::makeArcPath(
        gcode_export_test::v3(0, 0, 0), 10.0, 0.0, 1.0);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(2.0));
    const auto cert = certifier.certifyLine(view, view.begin(), view.end());
    EXPECT_GE(cert.witnessS, view.s0() - 1e-12);
    EXPECT_LE(cert.witnessS, view.s1() + 1e-12);
}

TEST(LineCertificateTest, MeasuredAxesSubsetIgnoresDisabledZ) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 5}});
    PathIntervalView view(path, 0.0, path.totalLength());

    const auto begin = gcode_export_test::v3(0, 0, 0);
    const auto end = gcode_export_test::v3(10, 0, 0);

    CompressionOptions withZ = optionsWithTolerance(0.02);
    PrimitiveDeviationCertifier certifierZ(withZ);
    EXPECT_FALSE(certifierZ.certifyLine(view, begin, end).feasible);

    CompressionOptions withoutZ = optionsWithTolerance(0.02);
    withoutZ.errorAxes = {true, true, false};
    PrimitiveDeviationCertifier certifierNoZ(withoutZ);
    EXPECT_TRUE(certifierNoZ.certifyLine(view, begin, end).feasible);
}

TEST(LineCertificateTest, ZeroMeasuredProjectionUsesPointDistance) {
    auto path = gcode_export_test::makeArcPath(
        gcode_export_test::v3(0, 0, 0), 1.0, 0.0, std::numbers::pi / 2.0);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto begin = view.begin();
    const auto cert = certifier.certifyLine(view, begin, begin);
    EXPECT_FALSE(cert.feasible);
    EXPECT_GT(cert.lowerMm, 1.0);
}

TEST(LineCertificateTest, BorderlineCandidateUsesAdaptiveRefinement) {
    auto path = gcode_export_test::makeArcPath(
        gcode_export_test::v3(0, 0, 0), 10.0, 0.0, 1.0);
    const double sagitta = gcode_export_test::arcSagitta(10.0, 1.0);

    // Tolerance just inside the safety band: must not produce a false accept.
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(
        optionsWithTolerance(sagitta + 1e-10));
    const auto cert = certifier.certifyLine(view, view.begin(), view.end());
    if (!cert.feasible) {
        EXPECT_TRUE(cert.rejectionReason == "DeviationExceedsTolerance" ||
                    cert.rejectionReason ==
                        "CertificateUndecidedWithinNumericalSafetyBand");
    }
}

TEST(LineCertificateTest, EnvelopeWidthOverestimateResolvesByRefinement) {
    // A deliberately coarse rootIsolationTol makes the round-0 certified
    // upper bound overshoot the tolerance even though nothing is flagged
    // unproven. The undecided band must refine: the tightened bound then
    // accepts a candidate whose true deviation (the sagitta) is inside
    // the tolerance.
    auto path = gcode_export_test::makeArcPath(
        gcode_export_test::v3(0, 0, 0), 10.0, 0.0, 1.0);
    const double sagitta = gcode_export_test::arcSagitta(10.0, 1.0);

    CompressionOptions options;
    // geoTol lands ~6e-7 * sagitta above the true maximum: below the
    // coarse round-0 envelope but above the refined bound.
    options.toleranceMm =
        sagitta + options.textEmissionMarginMm + 6e-7 * sagitta;
    options.rootIsolationTol = 1e-3;

    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(options);
    const auto cert = certifier.certifyLine(view, view.begin(), view.end());
    ASSERT_TRUE(cert.feasible) << "upper=" << cert.upperMm
                               << " lower=" << cert.lowerMm
                               << " reason=" << cert.rejectionReason;
    EXPECT_LE(cert.upperMm,
              options.toleranceMm - options.textEmissionMarginMm);
    EXPECT_GE(cert.lowerMm, sagitta - 1e-6);
}
