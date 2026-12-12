/// @file test_gcode_primitive_fitter.cpp
/// @brief Primitive fitting tests.

#include "GCodeTestHelpers.hpp"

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

TEST(PrimitiveFitterTest, LineFitStraightPolyline) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {2, 0, 0}, {4, 0, 0}, {6, 0, 0}});
    PrimitiveFitter fitter(optionsWithTolerance(0.02));
    PathIntervalView view(path, 0.0, path.totalLength());
    const auto result = fitter.fitLine(view);
    EXPECT_TRUE(result.success);
    EXPECT_EQ(result.primitive.kind, PrimitiveKind::Line);
}

TEST(PrimitiveFitterTest, MidpointCircleRecoversExactArc) {
    const double r = 7.0;
    const double sweep = std::numbers::pi / 2.0;
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, sweep);
    PrimitiveFitter fitter(optionsWithTolerance(0.02));
    PathIntervalView view(path, 0.0, path.totalLength());
    const auto result = fitter.fitArc(view, ExportArcPlane::XY, true);
    ASSERT_TRUE(result.success) << result.failureReason;
    EXPECT_NEAR(result.primitive.radiusMm, r, 1e-6);
    EXPECT_NEAR(result.primitive.center.unchecked(0), 0.0, 1e-6);
    EXPECT_NEAR(result.primitive.center.unchecked(1), 0.0, 1e-6);
}

TEST(PrimitiveFitterTest, TessellatedOpenCircleFitsOneArc) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 20.0, 0.0, std::numbers::pi, 64);
    PrimitiveFitter fitter(optionsWithTolerance(0.05));
    PathIntervalView view(path, 0.0, path.totalLength());
    const auto result = fitter.fitArc(view, ExportArcPlane::XY, true);
    EXPECT_TRUE(result.success) << result.failureReason;
}

TEST(PrimitiveFitterTest, CollinearPointsRejectArc) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
    PrimitiveFitter fitter(optionsWithTolerance(0.02));
    PathIntervalView view(path, 0.0, path.totalLength());
    EXPECT_FALSE(fitter.fitArc(view, ExportArcPlane::XY, true).success);
}

TEST(PrimitiveFitterTest, ExactInputArcsMerge) {
    const double r = 5.0;
    const double q = std::numbers::pi / 2.0;
    std::vector<tether::motion::NurbsCurve> pieces;
    pieces.push_back(
        gcode_export_test::makeArcPath(v3(0, 0, 0), r, 0.0, q).piece(0));
    pieces.push_back(
        gcode_export_test::makeArcPath(v3(0, 0, 0), r, q, q).piece(0));
    tether::motion::PiecewiseNurbsPath path(std::move(pieces));

    PrimitiveFitter fitter(optionsWithTolerance(0.02));
    PathIntervalView view(path, 0.0, path.totalLength());
    const auto result = fitter.fitArc(view, ExportArcPlane::XY, true);
    ASSERT_TRUE(result.success) << result.failureReason;
    EXPECT_NEAR(result.primitive.radiusMm, r, 1e-6);
}
