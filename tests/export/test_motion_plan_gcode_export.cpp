/// @file test_motion_plan_gcode_export.cpp
/// @brief MotionPlan adapter, side-aware profile, feed and dwell tests.

#include "GCodeTestHelpers.hpp"

#include "export/GCodeEmitter.hpp"
#include "export/GCodeFeedMapper.hpp"
#include "export/MotionPlanGCodeExport.hpp"

#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/PathAdapter.hpp"
#include "tether/motion_planner/VelocityProfile.hpp"
#include "tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp"

#include "tether/gcode/PlanningSegmentBuilder.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

using namespace GCodeExport;
using gcode_export_test::v3;

namespace {

using tether::motion::PiecewiseNurbsPath;

MotionPlanner::SampledVelocityProfile makeConstantProfile(double length,
                                                          double velocity) {
    MotionPlanner::SampledVelocityProfile profile;
    MotionPlanner::VelocityProfilePoint p0;
    p0.arcLength = 0.0;
    p0.time = 0.0;
    p0.velocity = velocity;
    profile.addPoint(p0);
    MotionPlanner::VelocityProfilePoint p1;
    p1.arcLength = length;
    p1.time = length / velocity;
    p1.velocity = velocity;
    profile.addPoint(p1);
    return profile;
}

MotionPlanner::MotionPlan<3, double> makePlan(
    PiecewiseNurbsPath path, std::shared_ptr<MotionPlanner::VelocityProfile> profile,
    const std::vector<std::pair<double, double>>& dwells = {}) {
    MotionPlanner::PathAdapter<3, double> adapter(std::move(path));
    if (!dwells.empty()) adapter.setDwellPoints(dwells);
    MotionPlanner::KinematicLimits<3, double> limits;
    return MotionPlanner::MotionPlan<3, double>(
        std::move(adapter), std::move(profile), limits);
}

GCodeExport::MotionPlanExportOptions linesOnlyOptions(double tol = 0.02) {
    GCodeExport::MotionPlanExportOptions options;
    options.compression.toleranceMm = tol;
    options.compression.primitiveSet = GCodeExport::PrimitiveSet::LinesOnly;
    return options;
}

/** Simple auxiliary provider with one linear E channel. */
class LinearEProvider final : public GCodeExport::AuxChannelProvider {
public:
    LinearEProvider(double length, double totalE) : length_(length), totalE_(totalE) {}
    std::size_t channelCount() const override { return 1; }
    const std::string& channelName(std::size_t) const override {
        static const std::string name = "E";
        return name;
    }
    double valueAt(double s, std::size_t) const override {
        return totalE_ * std::clamp(s / length_, 0.0, 1.0);
    }

private:
    double length_;
    double totalE_;
};

class OpaqueProfile final : public GCodeExport::ArcLengthProfileView {
public:
    double velocityAt(double) const override { return 10.0; }
    double timeAt(double s) const override { return s / 10.0; }
    double totalLength() const override { return 10.0; }
};

} // namespace

// ---------------------------------------------------------------------------
// Side-aware profile
// ---------------------------------------------------------------------------

TEST(VelocityProfileSideAwareTest, SampledDuplicatePositionLeftAndRightTimes) {
    MotionPlanner::SampledVelocityProfile profile;
    auto add = [&](double s, double t) {
        MotionPlanner::VelocityProfilePoint p;
        p.arcLength = s;
        p.time = t;
        p.velocity = 10.0;
        profile.addPoint(p);
    };
    add(0.0, 0.0);
    add(1.0, 0.1);
    add(1.0, 0.6);
    add(2.0, 0.7);

    EXPECT_TRUE(profile.hasSideAwareTimeAt(1.0));
    EXPECT_FALSE(profile.hasSideAwareTimeAt(0.5));
    EXPECT_DOUBLE_EQ(profile.timeAtLeft(1.0), 0.1);
    EXPECT_DOUBLE_EQ(profile.timeAtRight(1.0), 0.6);
}

namespace {

std::shared_ptr<const MotionPlanner::PathAdapter<3, double>> makeWssPath() {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {2, 0, 0}});
    auto adapter = std::make_shared<MotionPlanner::PathAdapter<3, double>>(
        std::move(path));
    return adapter;
}

MotionPlanner::analytical::WeightedArc singularArc(double s0, double s1,
                                                   double duration) {
    MotionPlanner::analytical::WeightedArc arc;
    arc.type = MotionPlanner::analytical::WeightedArcType::SINGULAR;
    arc.s0 = s0;
    arc.s1 = s1;
    arc.v0 = 1.0;
    arc.a0 = 0.0;
    arc.j_star = 0.0;
    arc.duration = duration;
    return arc;
}

MotionPlanner::analytical::WeightedArc dwellArc(double s, double duration) {
    MotionPlanner::analytical::WeightedArc arc;
    arc.type = MotionPlanner::analytical::WeightedArcType::DWELL;
    arc.s0 = s;
    arc.s1 = s;
    arc.duration = duration;
    return arc;
}

MotionPlanner::analytical::WeightedSwitchingStructure<3, double> makeWss(
    std::vector<MotionPlanner::analytical::WeightedArc> arcs) {
    MotionPlanner::KinematicLimits<3, double> limits;
    MotionPlanner::analytical::ConstraintEvaluator<3, double> evaluator(limits,
                                                                        100.0);
    return MotionPlanner::analytical::WeightedSwitchingStructure<3, double>(
        makeWssPath(), std::move(arcs),
        MotionPlanner::analytical::CostWeights{}, std::move(evaluator));
}

} // namespace

TEST(VelocityProfileSideAwareTest, WssDwellLeftTimeExcludesDwell) {
    auto wss = makeWss({singularArc(0, 1, 1.0), dwellArc(1, 0.5),
                        singularArc(1, 2, 1.0)});
    EXPECT_TRUE(wss.hasSideAwareTimeAtArcLength());
    EXPECT_NEAR(wss.timeAtArcLengthLeft(1.0), 1.0, 1e-9);
    EXPECT_NEAR(wss.timeAtArcLengthRight(1.0), 1.5, 1e-9);
}

TEST(VelocityProfileSideAwareTest, WssDwellRightTimeIncludesContiguousDwells) {
    auto wss = makeWss({singularArc(0, 1, 1.0), dwellArc(1, 0.2),
                        dwellArc(1, 0.3), singularArc(1, 2, 1.0)});
    EXPECT_NEAR(wss.timeAtArcLengthLeft(1.0), 1.0, 1e-9);
    EXPECT_NEAR(wss.timeAtArcLengthRight(1.0), 1.5, 1e-9);
}

TEST(VelocityProfileSideAwareTest, WssDwellAtStartAndEndDoNotReadOutOfBounds) {
    auto startWss = makeWss({dwellArc(0, 0.5), singularArc(0, 1, 1.0)});
    EXPECT_NEAR(startWss.timeAtArcLengthLeft(0.0), 0.0, 1e-9);
    EXPECT_NEAR(startWss.timeAtArcLengthRight(0.0), 0.5, 1e-9);

    auto endWss = makeWss({singularArc(0, 1, 1.0), dwellArc(1, 0.5)});
    EXPECT_NEAR(endWss.timeAtArcLengthLeft(1.0), 1.0, 1e-9);
    EXPECT_NEAR(endWss.timeAtArcLengthRight(1.0), 1.5, 1e-9);
}

// ---------------------------------------------------------------------------
// MotionPlan adapter
// ---------------------------------------------------------------------------

TEST(MotionPlanExportTest, RejectsEmptyPlan) {
    MotionPlanner::MotionPlan<3, double> plan;
    const auto result = exportMotionPlanGeometry(plan, linesOnlyOptions());
    EXPECT_EQ(result.error.code, ExportErrorCode::EmptyPath);
}

TEST(MotionPlanExportTest, RejectsMissingProfile) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 0}});
    MotionPlanner::PathAdapter<3, double> adapter(std::move(path));
    MotionPlanner::KinematicLimits<3, double> limits;
    MotionPlanner::MotionPlan<3, double> plan(std::move(adapter), nullptr,
                                              limits);
    const auto result = exportMotionPlanGeometry(plan, linesOnlyOptions());
    EXPECT_EQ(result.error.code, ExportErrorCode::ProfileMissing);
}

TEST(MotionPlanExportTest, AssignsPositiveFiniteFeeds) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 0}});
    auto profile = std::make_shared<MotionPlanner::SampledVelocityProfile>(
        makeConstantProfile(10.0, 10.0));
    auto plan = makePlan(std::move(path), profile);
    const auto result = exportMotionPlanGeometry(plan, linesOnlyOptions());
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    ASSERT_FALSE(result.program.primitives.empty());
    for (const auto& p : result.program.primitives) {
        EXPECT_TRUE(std::isfinite(p.feedMmPerMin));
        EXPECT_GT(p.feedMmPerMin, 0.0);
    }
}

TEST(MotionPlanExportTest, DwellsArePreserved) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 0}});
    auto profile = std::make_shared<MotionPlanner::SampledVelocityProfile>();
    auto add = [&](double s, double t) {
        MotionPlanner::VelocityProfilePoint p;
        p.arcLength = s;
        p.time = t;
        p.velocity = 10.0;
        profile->addPoint(p);
    };
    add(0.0, 0.0);
    add(5.0, 0.5);
    add(5.0, 1.0);
    add(10.0, 1.5);

    auto plan = makePlan(std::move(path), profile, {{5.0, 0.5}});
    const auto result = exportMotionPlanGeometry(plan, linesOnlyOptions());
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_EQ(result.program.dwells.size(), 1u);
    EXPECT_EQ(result.program.stats.outputMotionBlocks, 2u);
}

TEST(MotionPlanExportTest, ExportedNominalExtrusionConserved) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 0}});
    auto profile = std::make_shared<MotionPlanner::SampledVelocityProfile>(
        makeConstantProfile(10.0, 10.0));
    auto plan = makePlan(std::move(path), profile);

    LinearEProvider provider(10.0, 2.0);
    auto options = linesOnlyOptions();
    options.auxProvider = &provider;
    const auto result = exportMotionPlanGeometry(plan, options);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);

    double total = 0.0;
    for (const auto& p : result.program.primitives) {
        total += p.auxEnd[0] - p.auxBegin[0];
    }
    for (const auto& ev : result.program.auxEvents) {
        total += ev.auxDelta[0];
    }
    EXPECT_NEAR(total, 2.0, 1e-9);
}

TEST(MotionPlanExportTest, RoundTripWithinTolerance) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {10, 0, 0}, {10, 10, 0}});
    auto profile = std::make_shared<MotionPlanner::SampledVelocityProfile>(
        makeConstantProfile(path.totalLength(), 20.0));
    auto plan = makePlan(std::move(path), profile);

    const auto result = exportMotionPlanGeometry(plan, linesOnlyOptions(0.02));
    ASSERT_EQ(result.error.code, ExportErrorCode::None);

    GCodeEmitter emitter;
    const auto emitted = emitter.emit(result.program);
    ASSERT_EQ(emitted.error.code, ExportErrorCode::None);

    EXPECT_TRUE(gcode_export_test::emittedProgramParsesBackWithinTolerance(
        emitted.text, result.program, GCodeDialect::Klipper, 1e-6));
}

TEST(MotionPlanExportTest, DwellBoundaryFeedExcludesDwellTime) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 0}});
    auto profile = std::make_shared<MotionPlanner::SampledVelocityProfile>();
    auto add = [&](double s, double t) {
        MotionPlanner::VelocityProfilePoint p;
        p.arcLength = s;
        p.time = t;
        p.velocity = 10.0;
        profile->addPoint(p);
    };
    add(0.0, 0.0);
    add(5.0, 0.5);
    add(5.0, 1.0);
    add(10.0, 1.5);

    auto plan = makePlan(std::move(path), profile, {{5.0, 0.5}});
    const auto result = exportMotionPlanGeometry(plan, linesOnlyOptions());
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    ASSERT_EQ(result.program.primitives.size(), 2u);
    // 5 mm in 0.5 s = 10 mm/s = 600 mm/min, not 5 mm / 1.0 s.
    EXPECT_NEAR(result.program.primitives[0].feedMmPerMin, 600.0, 1e-6);
    EXPECT_NEAR(result.program.primitives[1].feedMmPerMin, 600.0, 1e-6);
}

TEST(MotionPlanExportTest, ConservativeMinimumRejectsAnalyticalOpaqueProfile) {
    ExportProgram program;
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.begin = v3(0, 0, 0);
    p.end = v3(10, 0, 0);
    p.sourceS0 = 0.0;
    p.sourceS1 = 10.0;
    program.primitives.push_back(p);

    OpaqueProfile profile;
    FeedMappingOptions options;
    options.policy = FeedPolicy::ConservativeMinimum;
    FeedMapper mapper(options);
    const auto err = mapper.assignFeeds(program, profile);
    EXPECT_EQ(err.code, ExportErrorCode::NotImplemented);
}

namespace {

class EndcapProfile final : public GCodeExport::ArcLengthProfileView {
public:
    double velocityAt(double s) const override {
        return s < 5.0 ? 20.0 : 40.0;
    }
    double timeAt(double s) const override { return s / 30.0; }
    double totalLength() const override { return 10.0; }
};

} // namespace

TEST(FeedMapperTest, EndcapPolicyUsesEndpointVelocityMinimum) {
    ExportProgram program;
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.begin = v3(0, 0, 0);
    p.end = v3(10, 0, 0);
    p.sourceS0 = 0.0;
    p.sourceS1 = 10.0;
    program.primitives.push_back(p);

    EndcapProfile profile;
    FeedMappingOptions options;
    options.policy = FeedPolicy::Endcap;
    FeedMapper mapper(options);
    ASSERT_EQ(mapper.assignFeeds(program, profile).code, ExportErrorCode::None);
    // min(v(0)=20, v(10)=40) mm/s -> 1200 mm/min.
    EXPECT_NEAR(program.primitives[0].feedMmPerMin, 1200.0, 1e-9);
}
