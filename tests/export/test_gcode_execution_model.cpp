/// @file test_gcode_execution_model.cpp
/// @brief Klipper SCV / exact-stop execution model tests.

#include "GCodeTestHelpers.hpp"

#include "export/GCodeExecutionModel.hpp"
#include "export/GCodePrimitive.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace GCodeExport;

namespace {

using gcode_export_test::v3;

ExportedPrimitive makeLine(const tether::motion::RVec& a,
                           const tether::motion::RVec& b, double feedMmPerMin) {
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.role = MotionRole::Feed;
    p.begin = a;
    p.end = b;
    p.feedMmPerMin = feedMmPerMin;
    p.sourceS0 = 0.0;
    p.sourceS1 = p.lengthMm();
    return p;
}

KlipperScvConfig defaultConfig() {
    KlipperScvConfig cfg;
    cfg.squareCornerVelocityMmPerSec = 5.0;
    cfg.maxAccelMmPerSec2 = 3000.0;
    cfg.maxVelocityMmPerSec = 200.0;
    cfg.arcResolutionMm = 1.0;
    return cfg;
}

} // namespace

TEST(ExecutionModelTest, NinetyDegreeCornerMatchesScvFormula) {
    KlipperSquareCornerVelocityModel model(defaultConfig());
    const auto a = makeLine(v3(0, 0, 0), v3(10, 0, 0), 6000.0);
    const auto b = makeLine(v3(10, 0, 0), v3(10, 10, 0), 6000.0);
    const double v2 = model.junctionVelocitySquared(a, b);
    // For a 90 degree corner the circular-approximation term equals SCV^2.
    EXPECT_NEAR(v2, 25.0, 1e-6);
}

TEST(ExecutionModelTest, CollinearJunctionUnlimited) {
    KlipperSquareCornerVelocityModel model(defaultConfig());
    const auto a = makeLine(v3(0, 0, 0), v3(10, 0, 0), 6000.0);
    const auto b = makeLine(v3(10, 0, 0), v3(20, 0, 0), 6000.0);
    const double v2 = model.junctionVelocitySquared(a, b);
    // No cornering reduction: limited only by the cruise feeds (100 mm/s).
    EXPECT_NEAR(v2, 10000.0, 1e-6);
}

TEST(ExecutionModelTest, ReversalStronglyLimited) {
    KlipperSquareCornerVelocityModel model(defaultConfig());
    const auto a = makeLine(v3(0, 0, 0), v3(10, 0, 0), 6000.0);
    const auto b = makeLine(v3(10, 0, 0), v3(0, 0, 0), 6000.0);
    EXPECT_DOUBLE_EQ(model.junctionVelocitySquared(a, b), 0.0);
}

TEST(ExecutionModelTest, ShortMoveCentripetalConstraintApplies) {
    KlipperScvConfig cfg = defaultConfig();
    cfg.squareCornerVelocityMmPerSec = 1000.0; // make moveJd huge
    KlipperSquareCornerVelocityModel model(cfg);
    const auto a = makeLine(v3(0, 0, 0), v3(10, 0, 0), 6000.0);
    const auto b = makeLine(v3(10, 0, 0), v3(10, 0.01, 0), 6000.0);
    const double v2 = model.junctionVelocitySquared(a, b);
    // 2 * len * accel * 0.25 = 0.5 * 0.01 * 3000 = 15.
    EXPECT_NEAR(v2, 15.0, 1e-6);
}

TEST(ExecutionModelTest, ArcResolutionAffectsKlipperEstimate) {
    ExportProgram program;
    ExportedPrimitive arc;
    arc.kind = PrimitiveKind::ArcCCW;
    arc.role = MotionRole::Feed;
    arc.begin = v3(10, 0, 0);
    arc.end = v3(10, 0, 0);
    arc.plane = ExportArcPlane::XY;
    arc.center = v3(0, 0, 0);
    arc.radiusMm = 10.0;
    arc.sweepRad = 2.0 * 3.14159265358979323846;
    arc.feedMmPerMin = 6000.0;
    arc.sourceS0 = 0.0;
    arc.sourceS1 = arc.lengthMm();
    program.primitives.push_back(arc);

    KlipperScvConfig fine = defaultConfig();
    fine.arcResolutionMm = 0.5;
    KlipperScvConfig coarse = defaultConfig();
    coarse.arcResolutionMm = 100.0;

    KlipperSquareCornerVelocityModel fineModel(fine);
    KlipperSquareCornerVelocityModel coarseModel(coarse);
    const auto fineEstimate = fineModel.estimate(program, 0.0);
    const auto coarseEstimate = coarseModel.estimate(program, 0.0);
    EXPECT_LT(fineEstimate.estimatedTimeSeconds,
              coarseEstimate.estimatedTimeSeconds);
    EXPECT_NE(fineEstimate.modelLabel.find("arc-internal-speeds"),
              std::string::npos);
}

TEST(ExecutionModelTest, ExactStopModelAlwaysStops) {
    ExactStopModel model(defaultConfig());
    const auto a = makeLine(v3(0, 0, 0), v3(10, 0, 0), 6000.0);
    const auto b = makeLine(v3(10, 0, 0), v3(20, 0, 0), 6000.0);
    EXPECT_DOUBLE_EQ(model.junctionVelocitySquared(a, b), 0.0);
}

TEST(ExecutionModelTest, ExactStopEstimateStopsAtEveryJunction) {
    ExportProgram program;
    program.primitives.push_back(
        makeLine(v3(0, 0, 0), v3(10, 0, 0), 6000.0));
    program.primitives.back().sourceS0 = 0.0;
    program.primitives.back().sourceS1 = 10.0;
    program.primitives.push_back(
        makeLine(v3(10, 0, 0), v3(20, 0, 0), 6000.0));
    program.primitives.back().sourceS0 = 10.0;
    program.primitives.back().sourceS1 = 20.0;

    KlipperScvConfig cfg = defaultConfig();
    ExactStopModel model(cfg);
    const auto estimate = model.estimate(program, 0.0);

    // vc = 100 mm/s, a = 3000 mm/s^2, d = 10 mm, v0 = vf = 0.
    const double accelD = (100.0 * 100.0) / (2.0 * 3000.0);
    const double cruiseD = 10.0 - 2.0 * accelD;
    const double perMove = accelD / 50.0 + cruiseD / 100.0 + accelD / 50.0;
    EXPECT_NEAR(estimate.estimatedTimeSeconds, 2.0 * perMove, 1e-9);
    EXPECT_NEAR(estimate.minJunctionVelocityMmPerSec, 0.0, 1e-12);
    EXPECT_NEAR(estimate.maxJunctionVelocityMmPerSec, 0.0, 1e-12);
}
