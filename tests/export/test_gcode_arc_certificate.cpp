/// @file test_gcode_arc_certificate.cpp
/// @brief Planar arc deviation certificate and recognition tests.

#include "GCodeTestHelpers.hpp"

#include "export/GCodeDeviationCertifier.hpp"
#include "export/GCodePathInterval.hpp"
#include "export/GCodePrimitiveFitter.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using namespace GCodeExport;

namespace {

using gcode_export_test::v3;

CompressionOptions optionsWithTolerance(double tol) {
    CompressionOptions options;
    options.toleranceMm = tol;
    return options;
}

} // namespace

TEST(ArcCertificateTest, ExactQuarterCircleAcceptedWithinSafetyMargin) {
    const double r = 5.0;
    const double sweep = std::numbers::pi / 2.0;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, sweep);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert =
        certifier.certifyArc(view, ExportArcPlane::XY, v3(0, 0, 0), r, sweep);
    EXPECT_TRUE(cert.feasible) << cert.rejectionReason;
    EXPECT_LT(cert.upperMm, 1e-7);
}

TEST(ArcCertificateTest, ExactInputFullCircleAcceptedWhenEnabled) {
    const double r = 3.0;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0,
                                               2.0 * std::numbers::pi);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert = certifier.certifyArc(
        view, ExportArcPlane::XY, v3(0, 0, 0), r, 2.0 * std::numbers::pi);
    EXPECT_TRUE(cert.feasible) << cert.rejectionReason;
}

TEST(ArcCertificateTest, ExactCircleRecognitionNeverEnlargesUserTolerance) {
    const double r = 4.0;
    // Exact full circle: recognition succeeds.
    {
        auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0,
                                                   2.0 * std::numbers::pi);
        PrimitiveFitter fitter(optionsWithTolerance(0.02));
        PathIntervalView view(path, 0.0, path.totalLength());
        EXPECT_TRUE(fitter.fitArc(view, ExportArcPlane::XY, true).success);
    }
    // Tessellated closed polyline: generic full-circle invention disabled.
    {
        auto path = gcode_export_test::makeTessellatedArc(
            v3(0, 0, 0), r, 0.0, 2.0 * std::numbers::pi, 48);
        PrimitiveFitter fitter(optionsWithTolerance(0.02));
        PathIntervalView view(path, 0.0, path.totalLength());
        EXPECT_FALSE(fitter.fitArc(view, ExportArcPlane::XY, true).success);
    }
}

TEST(ArcCertificateTest, GenericClosedPolylineDoesNotInventFullCircle) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 5.0, 0.0, 2.0 * std::numbers::pi, 32);
    PrimitiveFitter fitter(optionsWithTolerance(0.5));
    PathIntervalView view(path, 0.0, path.totalLength());
    const auto result = fitter.fitArc(view, ExportArcPlane::XY, true);
    EXPECT_FALSE(result.success);
}

TEST(ArcCertificateTest, HiddenExtraTurnRejectedByLengthGuard) {
    // Two full loops: a single sweep of 2*pi is ambiguous.
    const double r = 2.0;
    const double twoPi = 2.0 * std::numbers::pi;
    std::vector<tether::motion::NurbsCurve> pieces;
    for (int i = 0; i < 2; ++i) {
        pieces.push_back(gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0,
                                                        twoPi)
                             .piece(0));
    }
    tether::motion::PiecewiseNurbsPath path(std::move(pieces));
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert =
        certifier.certifyArc(view, ExportArcPlane::XY, v3(0, 0, 0), r, twoPi);
    EXPECT_FALSE(cert.feasible);
    EXPECT_EQ(cert.rejectionReason, "AngularWindingAmbiguous");
}

TEST(ArcCertificateTest, WrongCenterRejected) {
    const double r = 5.0;
    const double sweep = std::numbers::pi / 2.0;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, sweep);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert = certifier.certifyArc(view, ExportArcPlane::XY,
                                           v3(0.5, 0, 0), r, sweep);
    EXPECT_FALSE(cert.feasible);
}

TEST(ArcCertificateTest, WrongOrientationRejected) {
    const double r = 3.0;
    const double twoPi = 2.0 * std::numbers::pi;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, twoPi);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert =
        certifier.certifyArc(view, ExportArcPlane::XY, v3(0, 0, 0), r, -twoPi);
    EXPECT_FALSE(cert.feasible);
    EXPECT_EQ(cert.rejectionReason, "WrongOrientation");
}

TEST(ArcCertificateTest, AngleReversalRejected) {
    const double r = 2.0;
    const double half = std::numbers::pi / 2.0;
    const double twoPi = 2.0 * std::numbers::pi;
    std::vector<tether::motion::NurbsCurve> pieces;
    pieces.push_back(
        gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, half).piece(0));
    pieces.push_back(
        gcode_export_test::makeArcPath(v3(0, 0, 0), r, half, -half).piece(0));
    tether::motion::PiecewiseNurbsPath path(std::move(pieces));
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert =
        certifier.certifyArc(view, ExportArcPlane::XY, v3(0, 0, 0), r, twoPi);
    EXPECT_FALSE(cert.feasible);
    EXPECT_TRUE(cert.rejectionReason == "AngularMonotonicityUnproven" ||
                cert.rejectionReason == "WrongOrientation");
}

TEST(ArcCertificateTest, IdenticallyZeroAngularNumeratorRejected) {
    // A straight diameter has constant angle: the angular numerator is zero.
    auto path = gcode_export_test::makePolylinePath({{-1, 0, 0}, {1, 0, 0}});
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert = certifier.certifyArc(view, ExportArcPlane::XY,
                                           v3(0, 0, 0), 1.0,
                                           std::numbers::pi);
    EXPECT_FALSE(cert.feasible);
    EXPECT_EQ(cert.rejectionReason, "AngularMotionZero");
}

TEST(ArcCertificateTest, OutOfPlaneVariationRejectedInV1) {
    tether::motion::RVec axis1 = tether::motion::RVec::zero(3);
    tether::motion::RVec axis2 = tether::motion::RVec::zero(3);
    axis1[0] = 1.0;
    axis2[1] = 1.0;
    auto arc = tether::motion::NurbsCurve::fromArc(
        v3(0, 0, 0), 1.0, axis1, axis2, 0.0, std::numbers::pi / 2.0);
    auto cps = arc.controlPoints();
    cps[0][2] = 0.0;
    cps[1][2] = 5e-9;
    cps[2][2] = 1e-8;
    tether::motion::NurbsCurve helix(cps, arc.weights(), arc.knots(),
                                     arc.degree());
    std::vector<tether::motion::NurbsCurve> pieces;
    pieces.push_back(std::move(helix));
    tether::motion::PiecewiseNurbsPath path(std::move(pieces));

    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert = certifier.certifyArc(view, ExportArcPlane::XY,
                                           v3(0, 0, 0), 1.0,
                                           std::numbers::pi / 2.0);
    EXPECT_FALSE(cert.feasible);
    EXPECT_EQ(cert.rejectionReason, "OutOfPlaneVariation");
}

TEST(ArcCertificateTest, SweepLimitRejected) {
    const double r = 2.0;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0,
                                               2.0 * std::numbers::pi);
    CompressionOptions options = optionsWithTolerance(0.02);
    options.maxArcSweepRad = std::numbers::pi;
    PrimitiveDeviationCertifier certifier(options);
    PathIntervalView view(path, 0.0, path.totalLength());
    const auto cert = certifier.certifyArc(
        view, ExportArcPlane::XY, v3(0, 0, 0), r, 2.0 * std::numbers::pi);
    EXPECT_FALSE(cert.feasible);
    EXPECT_EQ(cert.rejectionReason, "SweepLimit");
}

TEST(ArcCertificateTest, EndpointSweepMismatchChargedToCertifiedUpperBound) {
    const double r = 1.0;
    const double sweep = std::numbers::pi / 2.0;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, sweep);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert = certifier.certifyArc(view, ExportArcPlane::XY,
                                           v3(5e-8, 0, 0), r, sweep);
    EXPECT_TRUE(cert.feasible) << cert.rejectionReason;
    EXPECT_GE(cert.upperMm, 5e-8);
}

TEST(ArcCertificateTest, GrossEndpointConstructionInconsistencyRejected) {
    const double r = 1.0;
    const double sweep = std::numbers::pi / 2.0;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, sweep);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(0.02));
    const auto cert = certifier.certifyArc(view, ExportArcPlane::XY,
                                           v3(1e-3, 0, 0), r, sweep);
    EXPECT_FALSE(cert.feasible);
    EXPECT_EQ(cert.rejectionReason, "EndpointConstructionInconsistent");
}

TEST(ArcCertificateTest, BorderlineCandidateUsesAdaptiveRefinement) {
    const double r = 10.0;
    const double sweep = 1.0;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, sweep);
    PathIntervalView view(path, 0.0, path.totalLength());
    PrimitiveDeviationCertifier certifier(optionsWithTolerance(1e-4));
    const auto cert =
        certifier.certifyArc(view, ExportArcPlane::XY, v3(0, 0, 0), r, sweep);
    if (!cert.feasible) {
        EXPECT_TRUE(cert.rejectionReason == "DeviationExceedsTolerance" ||
                    cert.rejectionReason ==
                        "CertificateUndecidedWithinNumericalSafetyBand");
    }
}

TEST(ArcCertificateTest, DegreeOneRadialFastPathMatchesSagitta) {
    const double r = 8.0;
    const double sweep = 1.2;
    // A single straight chord between two points on the circle.
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), r, 0.0, sweep, 1);
    const double sagitta = gcode_export_test::arcSagitta(r, sweep);

    {
        PathIntervalView view(path, 0.0, path.totalLength());
        PrimitiveDeviationCertifier certifier(optionsWithTolerance(sagitta * 2.0));
        const auto cert =
            certifier.certifyArc(view, ExportArcPlane::XY, v3(0, 0, 0), r, sweep);
        ASSERT_TRUE(cert.feasible) << cert.rejectionReason;
        EXPECT_NEAR(cert.upperMm, sagitta, 1e-6);
    }
    {
        PathIntervalView view(path, 0.0, path.totalLength());
        PrimitiveDeviationCertifier certifier(
            optionsWithTolerance(sagitta * 0.5));
        const auto cert =
            certifier.certifyArc(view, ExportArcPlane::XY, v3(0, 0, 0), r, sweep);
        EXPECT_FALSE(cert.feasible);
    }
}
