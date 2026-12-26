/**
 * @file MotionExecutorTests.cpp
 * @brief Tests for tether::motion::executor::MotionExecutor and
 *        AxisTrajectoryStreamer.
 */

#include <gtest/gtest.h>

#include "tether/motion_planner/executor/MotionExecutor.hpp"
#include "tether/motion_planner/executor/AxisTrajectoryStreamer.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <vector>

using namespace tether::motion::executor;
using MotionPlanner::Vec;

namespace {

/// Sink that records every emitted window.
struct RecordingSink : IPlanSink<4, double> {
    struct Emitted {
        double startSec = 0.0;
        double durationSec = 0.0;
        Vec<4, double> endPos{};
    };

    std::vector<Emitted> plans;
    std::vector<std::pair<double, double>> dwells; // (gapStart, dur)

    void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                double startTimeSec) override
    {
        Emitted e;
        e.startSec = startTimeSec;
        e.durationSec = plan.totalDuration();
        if (e.durationSec > 0.0)
            e.endPos = plan.positionAt(plan.totalDuration());
        plans.push_back(e);
    }

    void onDwell(double durationSec, double gapStartSec) override
    {
        dwells.emplace_back(gapStartSec, durationSec);
    }
};

MotionExecutorConfig<4> makeConfig()
{
    MotionExecutorConfig<4> cfg;
    // Generous limits so tests are not timing-sensitive.
    cfg.limits.axis = MotionPlanner::AxisLimits<4>(300.0, 3000.0);
    cfg.limits.path = MotionPlanner::PathLimits<double>{300.0, 3000.0};
    cfg.defaultFeedMmPerMin = 1800.0; // 30 mm/s
    cfg.maxMovesPerWindow = 0;        // explicit flush() only
    return cfg;
}

Vec<4> vec4(double x, double y, double z, double e)
{
    Vec<4> v{};
    v[0] = x; v[1] = y; v[2] = z; v[3] = e;
    return v;
}

/// Minimal IAxis stub recording position targets.
class MockAxis : public tether::common::IAxis {
public:
    bool enable(uint32_t) override { return true; }
    bool disable(uint32_t) override { return true; }
    bool stop() override { return true; }
    bool clearFault() override { return true; }
    bool hasFault() const override { return false; }
    bool isEnabled() const override { return true; }
    bool isHomed() const override { return true; }
    int32_t getActualPosition() const override { return 0; }
    int32_t getActualVelocity() const override { return 0; }
    int16_t getActualTorque() const override { return 0; }
    bool setTargetPosition(int32_t target,
                           const tether::common::MotionCommand&) override
    {
        targets.push_back(target);
        return true;
    }
    bool setTargetVelocity(int32_t,
                           const tether::common::VelocityCommand&) override
    { return true; }
    bool setTargetTorque(int16_t,
                         const tether::common::TorqueCommand&) override
    { return true; }
    bool home(const tether::common::HomingCommand&) override { return true; }
    bool waitMotionComplete(uint32_t = 60000) override { return true; }
    bool waitHomingComplete(uint32_t = 30000) override { return true; }
    void setMotionLimits(const tether::common::MotionLimits&) override {}
    tether::common::MotionLimits getMotionLimits() const override
    { return {}; }
    void update(double) override {}

    std::vector<int32_t> targets;
};

} // namespace

TEST(MotionExecutor, FlushEmitsSinglePlanEndingAtTarget)
{
    RecordingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());

    ex.move(vec4(10, 0, 0, 5), 1800.0);
    ex.move(vec4(10, 10, 0, 5));       // modal feed
    ex.move(vec4(10, 10, 5, 10), 900.0);
    ASSERT_TRUE(ex.pendingMoves() == 3);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    EXPECT_GT(sink.plans[0].durationSec, 0.0);
    EXPECT_NEAR(sink.plans[0].endPos[0], 10.0, 1e-4);
    EXPECT_NEAR(sink.plans[0].endPos[1], 10.0, 1e-4);
    EXPECT_NEAR(sink.plans[0].endPos[2], 5.0, 1e-4);
    EXPECT_NEAR(sink.plans[0].endPos[3], 10.0, 1e-4);
    EXPECT_NEAR(ex.timeSec(),
                sink.plans[0].startSec + sink.plans[0].durationSec, 1e-12);
    EXPECT_TRUE(ex.drained());
}

TEST(MotionExecutor, NativeArcFollowsCircularGeometry)
{
    struct RetainingSink : IPlanSink<4, double> {
        std::vector<std::unique_ptr<MotionPlanner::MotionPlan<4, double>>> plans;
        void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                    double) override
        {
            plans.push_back(std::make_unique<
                MotionPlanner::MotionPlan<4, double>>(std::move(plan)));
        }
    };

    RetainingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());
    ex.setPosition(vec4(30., 30., 5., 0.));
    ex.moveArc(vec4(90., 30., 5., 0.), vec4(60., 30., 5., 0.),
               MotionPlanner::ArcPlane::XY, true, 1800.0);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    const double duration = plan.totalDuration();
    ASSERT_GT(duration, 0.);

    double maxRadialError = 0.;
    for (int i = 0; i <= 200; ++i) {
        const auto pos = plan.positionAt(duration * i / 200.);
        const double radialError =
            std::abs(std::hypot(pos[0] - 60., pos[1] - 30.) - 30.);
        maxRadialError = std::max(maxRadialError, radialError);
    }
    // The native arc is an exact rational circular curve. The small
    // allowance covers numerical arc-length inversion only — the coarse
    // host raster at resolution=10mm would deviate by ~0.456mm.
    EXPECT_LT(maxRadialError, 1e-8);

    const auto end = plan.positionAt(duration);
    EXPECT_NEAR(end[0], 90., 1e-6);
    EXPECT_NEAR(end[1], 30., 1e-6);
    EXPECT_NEAR(end[2], 5., 1e-6);
    EXPECT_NEAR(end[3], 0., 1e-6);
}

TEST(MotionExecutor, ExactPathCornerVelocityIsStamped)
{
    struct RetainingSink : IPlanSink<4, double> {
        std::vector<std::unique_ptr<MotionPlanner::MotionPlan<4, double>>> plans;
        void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                    double) override
        {
            plans.push_back(std::make_unique<
                MotionPlanner::MotionPlan<4, double>>(std::move(plan)));
        }
    };

    RetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.limits.path.maxCentripetalAcceleration = 1000.0;
    cfg.plan.cornerVelocityMode =
        MotionPlanner::CornerVelocityMode::JunctionDeviation;
    cfg.plan.junctionDeviation = 0.05;
    MotionExecutor<4> ex(sink, cfg);

    // Two perpendicular 20 mm legs meet in a sharp 90° corner at s=20.
    ex.move(vec4(20, 0, 0, 0), 1800.0);
    ex.move(vec4(20, 20, 0, 0), 1800.0);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    const double duration = plan.totalDuration();
    ASSERT_GT(duration, 0.);

    // Locate the exact corner time by bisection on profile arc length —
    // uniform time sampling is not uniform in space near the velocity dip.
    double lo = 0.0, hi = duration;
    for (int it = 0; it < 80; ++it) {
        const double mid = 0.5 * (lo + hi);
        if (plan.evaluateAt(mid).arcLength < 20.0)
            lo = mid;
        else
            hi = mid;
    }
    const double cornerT = 0.5 * (lo + hi);
    const auto cornerState = plan.evaluateAt(cornerT);
    ASSERT_NEAR(cornerState.arcLength, 20.0, 1e-7);
    const double cornerV = std::abs(cornerState.pathVelocity);

    // Geometric junction deviation at 90°:
    // delta = R(√2−1), so v²/a = delta/(√2−1).
    EXPECT_NEAR(cornerV,
                std::sqrt(1000.0 * 0.05 / (std::sqrt(2.0) - 1.0)),
                0.35);
}

TEST(MotionExecutor, ExactPathSharpCornerStopsByDefault)
{
    struct RetainingSink : IPlanSink<4, double> {
        std::vector<std::unique_ptr<MotionPlanner::MotionPlan<4, double>>> plans;
        void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                    double) override
        {
            plans.push_back(std::make_unique<
                MotionPlanner::MotionPlan<4, double>>(std::move(plan)));
        }
    };

    RetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.limits.path.maxCentripetalAcceleration = 1000.0;
    MotionExecutor<4> ex(sink, cfg);
    ex.move(vec4(20, 0, 0, 0), 1800.0);
    ex.move(vec4(20, 20, 0, 0), 1800.0);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    const double duration = plan.totalDuration();
    double lo = 0.0, hi = duration;
    for (int it = 0; it < 80; ++it) {
        const double mid = 0.5 * (lo + hi);
        if (plan.evaluateAt(mid).arcLength < 20.0)
            lo = mid;
        else
            hi = mid;
    }
    const auto cornerState = plan.evaluateAt(0.5 * (lo + hi));
    ASSERT_NEAR(cornerState.arcLength, 20.0, 1e-7);
    EXPECT_NEAR(cornerState.pathVelocity, 0.0, 1e-6);
}

TEST(MotionExecutor, RollingFlushCarriesVelocityAcrossWindowBoundary)
{
    struct RetainingSink : IPlanSink<4, double> {
        std::vector<std::unique_ptr<MotionPlanner::MotionPlan<4, double>>> plans;
        std::vector<double> startTimes;
        void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                    double startTimeSec) override
        {
            startTimes.push_back(startTimeSec);
            plans.push_back(std::make_unique<
                MotionPlanner::MotionPlan<4, double>>(std::move(plan)));
        }
    };

    RetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.maxMovesPerWindow = 0;
    MotionExecutor<4> ex(sink, cfg);

    // Five collinear 10 mm moves. The rolling tail estimate is shorter
    // than one move at these limits, so the buffered flush emits a prefix
    // while retaining the tail for reoptimization.
    for (int i = 1; i <= 5; ++i)
        ex.move(vec4(i * 10.0, 0, 0, 0), 1800.0);

    const size_t emitted = ex.flushRolling();
    ASSERT_GT(emitted, 0u);
    ASSERT_LT(emitted, 5u);
    ASSERT_EQ(sink.plans.size(), 1u);
    EXPECT_EQ(ex.pendingMoves(), 5u - emitted);

    const auto& prefix = *sink.plans[0];
    const double prefixEndV =
        prefix.evaluateAt(prefix.totalDuration()).pathVelocity;
    EXPECT_GT(prefixEndV, 1.0)
        << "rolling cut should not force a rest-to-rest window boundary";

    ex.flush();
    ASSERT_EQ(sink.plans.size(), 2u);
    const auto& tail = *sink.plans[1];
    const auto prefixEndState = prefix.evaluateAt(prefix.totalDuration());
    const auto tailStartState = tail.evaluateAt(0.0);
    const double tailStartV = tailStartState.pathVelocity;
    EXPECT_NEAR(tailStartV, prefixEndV, 1e-6);
    ASSERT_EQ(sink.startTimes.size(), 2u);
    EXPECT_NEAR(sink.startTimes[1],
                sink.startTimes[0] + prefix.totalDuration(), 1e-9);
    for (size_t axis = 0; axis < 4; ++axis) {
        EXPECT_NEAR(tailStartState.position[axis],
                    prefixEndState.position[axis], 1e-9)
            << "position discontinuity on axis " << axis;
        EXPECT_NEAR(tailStartState.velocity[axis],
                    prefixEndState.velocity[axis], 1e-6)
            << "velocity discontinuity on axis " << axis;
    }
    // Velocity-only handoff is not enough for a CNC trajectory core:
    // cutting while accelerating/braking and replanning from zero
    // boundary acceleration would be a jerk impulse. Rolling cuts must
    // choose dynamically quiet boundaries.
    EXPECT_NEAR(prefix.evaluateAt(prefix.totalDuration()).pathAcceleration,
                0.0, 1e-6);
    EXPECT_NEAR(tail.evaluateAt(0.0).pathAcceleration, 0.0, 1e-6);
    EXPECT_NEAR(tail.evaluateAt(tail.totalDuration()).pathVelocity,
                0.0, 1e-6);
    EXPECT_TRUE(ex.drained());
}

TEST(MotionExecutor, RollingFlushFinalizesSharpCornerAtRest)
{
    struct RetainingSink : IPlanSink<4, double> {
        std::vector<std::unique_ptr<MotionPlanner::MotionPlan<4, double>>> plans;
        void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                    double) override
        {
            plans.push_back(std::make_unique<
                MotionPlanner::MotionPlan<4, double>>(std::move(plan)));
        }
    };

    RetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.maxMovesPerWindow = 0;
    MotionExecutor<4> ex(sink, cfg);

    // Make the first boundary a sharp 90° corner and give the rolling
    // flush enough trailing collinear motion to cut there if chosen.
    ex.move(vec4(10, 0, 0, 0), 1800.0);
    ex.move(vec4(10, 10, 0, 0), 1800.0);
    ex.move(vec4(10, 20, 0, 0), 1800.0);
    ex.move(vec4(10, 30, 0, 0), 1800.0);
    const size_t emitted = ex.flushRolling();
    ASSERT_GT(emitted, 0u);
    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& prefix = *sink.plans[0];
    const double endV =
        prefix.evaluateAt(prefix.totalDuration()).pathVelocity;
    if (emitted == 1u) {
        // A sharp exact-path corner is physically a stop even in rolling
        // mode; continuity must never manufacture an impulse there.
        EXPECT_NEAR(endV, 0.0, 1e-6);
    }
}

TEST(MotionExecutor, WindowTriggerByMoveCount)
{
    RecordingSink sink;
    auto cfg = makeConfig();
    cfg.maxMovesPerWindow = 2;
    MotionExecutor<4> ex(sink, cfg);

    for (int i = 1; i <= 5; ++i)
        ex.move(vec4(i * 10.0, 0, 0, 0), 1800.0);
    ex.flush();

    // Windows: [m1,m2], [m3,m4], [m5] → 3 plans.
    EXPECT_EQ(sink.plans.size(), 3u);
    // Windows are contiguous on the executor timeline.
    for (size_t i = 1; i < sink.plans.size(); ++i) {
        EXPECT_NEAR(sink.plans[i].startSec,
                    sink.plans[i - 1].startSec +
                        sink.plans[i - 1].durationSec, 1e-9);
    }
}

TEST(MotionExecutor, DwellFlushesAndAdvancesTimeline)
{
    RecordingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());

    ex.move(vec4(10, 0, 0, 0), 1800.0);
    ex.flush();
    ASSERT_EQ(sink.plans.size(), 1u);
    const double planEnd = sink.plans[0].startSec + sink.plans[0].durationSec;

    ex.dwell(0.5);
    EXPECT_EQ(sink.dwells.size(), 1u);
    EXPECT_NEAR(sink.dwells[0].first, planEnd, 1e-9);
    EXPECT_NEAR(sink.dwells[0].second, 0.5, 1e-9);
    EXPECT_NEAR(ex.timeSec(), planEnd + 0.5, 1e-9);

    // Motion after the dwell starts at the post-gap time.
    ex.move(vec4(20, 0, 0, 0), 1800.0);
    ex.flush();
    ASSERT_EQ(sink.plans.size(), 2u);
    EXPECT_NEAR(sink.plans[1].startSec, planEnd + 0.5, 1e-9);
}

TEST(MotionExecutor, SetPositionRebasesPendingChain)
{
    RecordingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());

    ex.move(vec4(10, 0, 0, 0), 1800.0);
    ex.flush();
    ex.setPosition(vec4(100, 50, 0, 0));

    // Next move is relative to the rebased position.
    ex.move(vec4(110, 50, 0, 0), 1800.0);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 2u);
    EXPECT_NEAR(sink.plans[1].endPos[0], 110.0, 1e-4);
    EXPECT_NEAR(sink.plans[1].endPos[1], 50.0, 1e-4);
}

TEST(MotionExecutor, ZeroLengthMoveIsIgnored)
{
    RecordingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());

    ex.move(vec4(5, 5, 5, 5), 1800.0);
    ex.move(vec4(5, 5, 5, 5), 1800.0); // identical → dropped
    ex.flush();

    EXPECT_EQ(sink.plans.size(), 1u);
    EXPECT_EQ(ex.pendingMoves(), 0u);
}

TEST(MotionExecutor, SpeedOverrideShortensSubsequentWindows)
{
    RecordingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());

    ex.move(vec4(50, 0, 0, 0), 600.0); // 10 mm/s
    ex.move(vec4(100, 0, 0, 0), 600.0);
    ex.flush();
    const double baseDur = sink.plans[0].durationSec;

    ex.setSpeedOverride(2.0);
    ex.move(vec4(150, 0, 0, 0), 600.0);
    ex.move(vec4(200, 0, 0, 0), 600.0);
    ex.flush();
    const double fastDur = sink.plans[1].durationSec;

    EXPECT_GT(baseDur, 0.0);
    EXPECT_LT(fastDur, baseDur);
}

TEST(MotionExecutor, RuntimeLimitChangeAffectsNextWindow)
{
    RecordingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());

    // Feed far above the kinematic limits so they — not the F-value —
    // determine the duration.
    ex.move(vec4(50, 0, 0, 0), 60000.0);
    ex.flush();
    const double fastDur = sink.plans[0].durationSec;

    // Halve all kinematic limits → slower next window. Jerk/snap must
    // scale too: the Pareto planner applies them even when the enable
    // flags are clear, and they dominate short-move profiles.
    auto lim = ex.limits();
    for (size_t i = 0; i < 4; ++i) {
        lim.axis.maxVelocity[i] *= 0.5;
        lim.axis.maxAcceleration[i] *= 0.5;
        lim.axis.maxJerk[i] *= 0.5;
        lim.axis.maxSnap[i] *= 0.5;
    }
    lim.path.maxPathVelocity *= 0.5;
    lim.path.maxPathAcceleration *= 0.5;
    lim.path.maxPathJerk *= 0.5;
    lim.path.maxPathSnap *= 0.5;
    ex.setKinematicLimits(lim);

    ex.move(vec4(100, 0, 0, 0), 60000.0);
    ex.flush();
    const double slowDur = sink.plans[1].durationSec;

    EXPECT_GT(slowDur, fastDur);
}

TEST(AxisTrajectoryStreamer, StreamsPositionTargetsThroughPlan)
{
    MockAxis xAxis;
    std::array<AxisTrajectoryStreamer<4>::AxisBinding, 4> bindings{};
    bindings[0].axis = &xAxis;
    bindings[0].posUnitsPerMm = 80.0;   // e.g. steps/mm-like units
    bindings[0].velUnitsPerMmS = 80.0;
    bindings[0].accUnitsPerMmS2 = 80.0;
    AxisTrajectoryStreamer<4> streamer(std::move(bindings));

    MotionExecutor<4> ex(streamer, makeConfig());
    ex.move(vec4(10, 0, 0, 0), 1800.0);
    ex.move(vec4(20, 0, 0, 0), 1800.0);
    ex.flush();

    // Stream through executor time until the window completes.
    for (double t = 0.0; t < 30.0; t += 0.001) {
        streamer.tick(t);
        if (!streamer.busy())
            break;
    }

    ASSERT_FALSE(xAxis.targets.empty());
    // Final commanded target ≈ 20 mm * 80 units/mm = 1600.
    EXPECT_NEAR(xAxis.targets.back(), 1600, 2);
    // Targets are monotone non-decreasing for a positive move.
    for (size_t i = 1; i < xAxis.targets.size(); ++i)
        EXPECT_GE(xAxis.targets[i], xAxis.targets[i - 1]);
}

TEST(MotionExecutor, NativeNurbsPreservesInteriorOnlyAxisMotion)
{
    struct RetainingSink : IPlanSink<4, double> {
        std::vector<std::unique_ptr<MotionPlanner::MotionPlan<4, double>>> plans;
        void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                    double) override
        {
            plans.push_back(std::make_unique<
                MotionPlanner::MotionPlan<4, double>>(std::move(plan)));
        }
    };

    RetainingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());
    ex.setPosition(vec4(0., 0., 0., 0.));

    // Quadratic Bézier: X is linear, Z returns to its endpoint value but
    // arches one millimeter upward in the interior. Endpoint comparisons
    // must not compress that interior-only Z motion away.
    const std::vector<Vec<4>> cps{
        vec4(0., 0., 0., 0.),
        vec4(5., 0., 2., 0.),
        vec4(10., 0., 0., 0.),
    };
    const std::vector<double> weights{1., 1., 1.};
    const std::vector<double> knots{0., 0., 0., 1., 1., 1.};
    ex.moveNurbs(cps, weights, knots, 2, 1800.);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    const double duration = plan.totalDuration();
    ASSERT_GT(duration, 0.);

    double maxZ = -1.;
    for (int i = 0; i <= 400; ++i) {
        const double u = static_cast<double>(i) / 400.;
        const auto pos = plan.positionAt(duration * u);
        maxZ = std::max(maxZ, pos[2]);
    }
    EXPECT_GT(maxZ, 0.9);
    const auto end = plan.positionAt(duration);
    EXPECT_NEAR(end[0], 10., 1e-6);
    EXPECT_NEAR(end[2], 0., 1e-6);
    EXPECT_NEAR(end[3], 0., 1e-6);
}

TEST(MotionExecutor, NativeNurbsRejectsDiscontinuousStart)
{
    RecordingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());
    ex.setPosition(vec4(1., 0., 0., 0.));
    const std::vector<Vec<4>> cps{
        vec4(0., 0., 0., 0.), vec4(1., 0., 0., 0.)};
    EXPECT_THROW(ex.moveNurbs(cps, {1., 1.}, {0., 0., 1., 1.}, 1,
                              1800.),
                 std::invalid_argument);
}


TEST(MotionExecutor, NativeNurbsRejectsUnclampedEndpoints)
{
    RecordingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());
    ex.setPosition(vec4(0., 0., 0., 0.));
    const std::vector<Vec<4>> cps{
        vec4(0., 0., 0., 0.), vec4(1., 0., 0., 0.)};
    EXPECT_THROW(ex.moveNurbs(cps, {1., 1.}, {0., 1., 2., 3.}, 1,
                              1800.),
                 std::invalid_argument);
}

TEST(MotionExecutor, NativeNurbsMultiSpanRepeatedKnotsPlan)
{
    struct RetainingSink : IPlanSink<4, double> {
        std::vector<std::unique_ptr<MotionPlanner::MotionPlan<4, double>>> plans;
        void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                    double) override
        {
            plans.push_back(std::make_unique<
                MotionPlanner::MotionPlan<4, double>>(std::move(plan)));
        }
    };
    RetainingSink sink;
    MotionExecutor<4> ex(sink, makeConfig());
    ex.setPosition(vec4(0., 0., 0., 0.));
    // Two quadratic Bézier spans joined at multiplicity two.
    const std::vector<Vec<4>> cps{
        vec4(0., 0., 0., 0.),
        vec4(2.5, 0., 1., 0.),
        vec4(5., 0., 1., 0.),
        vec4(7.5, 0., 1., 0.),
        vec4(10., 0., 0., 0.),
    };
    ex.moveNurbs(cps, {1.,1.,1.,1.,1.},
                 {0.,0.,0.,0.5,0.5,1.,1.,1.}, 2, 1800.);
    ASSERT_NO_THROW(ex.flush());
    ASSERT_EQ(sink.plans.size(), 1u);
}

namespace {

/// Sink retaining full plans (shared by the interior-corner tests).
struct NurbsRetainingSink : IPlanSink<4, double> {
    std::vector<std::unique_ptr<MotionPlanner::MotionPlan<4, double>>> plans;
    void onPlan(MotionPlanner::MotionPlan<4, double> plan,
                double) override
    {
        plans.push_back(std::make_unique<
            MotionPlanner::MotionPlan<4, double>>(std::move(plan)));
    }
};

/// Profile state at the first time the arc length reaches sTarget,
/// located by bisection (uniform time sampling is not spatially uniform
/// near velocity dips).
inline auto stateAtArcLength(
    const MotionPlanner::MotionPlan<4, double>& plan, double sTarget)
{
    const double duration = plan.totalDuration();
    double lo = 0.0, hi = duration;
    for (int it = 0; it < 100; ++it) {
        const double mid = 0.5 * (lo + hi);
        if (plan.evaluateAt(mid).arcLength < sTarget)
            lo = mid;
        else
            hi = mid;
    }
    return plan.evaluateAt(0.5 * (lo + hi));
}

/// Bed-mesh-like two-span quadratic in the XZ subspace: X advances linearly
/// while Z follows piecewise parabolas whose slopes break by `slopeBreak`
/// at the join. The join sits at X = 5mm of a 10mm curve.
struct MeshCornerCurve {
    std::vector<Vec<4>> cps;
    std::vector<double> knots{0., 0., 0., 0.5, 0.5, 1., 1., 1.};
    std::vector<double> weights{1., 1., 1., 1., 1.};
};

/// Quadratic two-span curve in the XY plane with control edges arranged for
/// a prescribed direction change at the join: incoming edge along +X,
/// outgoing edge rotated by `turnRad`. Span lengths are symmetric so the
/// join sits mid-curve; the corner point is (4,0).
inline std::vector<Vec<4>> cornerControlPolygon(double turnRad)
{
    const double c = std::cos(turnRad), s = std::sin(turnRad);
    return {
        vec4(0., 0., 0., 0.),
        vec4(2., 0., 0., 0.),
        vec4(4., 0., 0., 0.),
        vec4(4. + 2. * c, 2. * s, 0., 0.),
        vec4(4. + 4. * c, 4. * s, 0., 0.),
    };
}

} // namespace

TEST(MotionExecutor, InteriorHardCornerStopsInExactStopMode)
{
    // THE #76 regression: a single multi-span NURBS input move with a
    // genuine 90° tangent break at an interior full-multiplicity knot.
    // Before the canonical split, the corner was hidden inside one piece
    // and the scalar profile crossed it at speed — an unrepresentable
    // instantaneous velocity-vector jump. ExactStop must certify v = 0
    // at the corner arc length.
    NurbsRetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.limits.path.maxCentripetalAcceleration = 1000.0;
    MotionExecutor<4> ex(sink, cfg);
    ex.setPosition(vec4(0., 0., 0., 0.));

    ex.moveNurbs(cornerControlPolygon(0.5 * M_PI), {1., 1., 1., 1., 1.},
                 {0., 0., 0., 0.5, 0.5, 1., 1., 1.}, 2, 1800.);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    ASSERT_GT(plan.totalDuration(), 0.);

    // Span 1 is a collinear quadratic Bézier — geometrically a straight
    // 4 mm line — so the corner sits at arc length exactly 4.0.
    const auto st = stateAtArcLength(plan, 4.0);
    EXPECT_NEAR(st.arcLength, 4.0, 1e-7);
    EXPECT_NEAR(st.position[0], 4.0, 1e-6);
    EXPECT_NEAR(st.position[1], 0.0, 1e-6);
    EXPECT_NEAR(std::abs(st.pathVelocity), 0.0, 1e-6);
}

TEST(MotionExecutor, InteriorMicroCornerFastInJunctionDeviationMode)
{
    // Contract for tiny mesh-slope discontinuities: a 30 millirad slope
    // break (a STEEP bed mesh) must pass at essentially unrestricted
    // speed in junction-deviation mode — the velocity-vector change is
    // physically tiny and the geometric blend radius is large. This
    // regression also pins the corrected interior-angle formula: the
    // inverted (complementary-angle) version limited this corner to
    // ~1.5 mm/s.
    NurbsRetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.plan.cornerVelocityMode =
        MotionPlanner::CornerVelocityMode::JunctionDeviation;
    cfg.plan.junctionDeviation = 0.02;
    cfg.limits.path.maxCentripetalAcceleration = 3000.0;
    MotionExecutor<4> ex(sink, cfg);
    ex.setPosition(vec4(0., 0., 0., 0.));

    ex.moveNurbs(cornerControlPolygon(0.03), {1., 1., 1., 1., 1.},
                 {0., 0., 0., 0.5, 0.5, 1., 1., 1.}, 2, 1800.);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    ASSERT_GT(plan.totalDuration(), 0.);

    const auto st = stateAtArcLength(plan, 4.0);
    EXPECT_NEAR(st.arcLength, 4.0, 1e-7);
    // Feed is 30 mm/s; the micro-corner must not dip below 80% of it.
    EXPECT_GT(std::abs(st.pathVelocity), 24.0);
}

TEST(MotionExecutor, InteriorSharpCornerJunctionDeviationMatchesFormula)
{
    // A genuine 90° interior corner in junction-deviation mode: crossing
    // speed must match sqrt(a·jd/(√2−1)) — the square-corner relation.
    NurbsRetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.plan.cornerVelocityMode =
        MotionPlanner::CornerVelocityMode::JunctionDeviation;
    cfg.plan.junctionDeviation = 0.05;
    cfg.limits.path.maxCentripetalAcceleration = 1000.0;
    MotionExecutor<4> ex(sink, cfg);
    ex.setPosition(vec4(0., 0., 0., 0.));

    ex.moveNurbs(cornerControlPolygon(0.5 * M_PI), {1., 1., 1., 1., 1.},
                 {0., 0., 0., 0.5, 0.5, 1., 1., 1.}, 2, 1800.);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    const auto st = stateAtArcLength(plan, 4.0);
    EXPECT_NEAR(st.arcLength, 4.0, 1e-7);
    EXPECT_NEAR(std::abs(st.pathVelocity),
                std::sqrt(1000.0 * 0.05 / (std::sqrt(2.0) - 1.0)), 0.35);
}

TEST(MotionExecutor, NearReversalStopsInJunctionDeviationMode)
{
    // The complementary-angle inversion allowed near-reversals at full
    // speed (1255 mm/s for 179° in the old formula where upstream allows
    // 0.7 mm/s). A 179° turn is geometrically a cusp: no finite tangent
    // blend exists, so the crossing speed must collapse towards zero.
    NurbsRetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.plan.cornerVelocityMode =
        MotionPlanner::CornerVelocityMode::JunctionDeviation;
    cfg.plan.junctionDeviation = 0.05;
    cfg.limits.path.maxCentripetalAcceleration = 1000.0;
    MotionExecutor<4> ex(sink, cfg);
    ex.setPosition(vec4(0., 0., 0., 0.));

    ex.moveNurbs(cornerControlPolygon(M_PI - 0.03), {1., 1., 1., 1., 1.},
                 {0., 0., 0., 0.5, 0.5, 1., 1., 1.}, 2, 1800.);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    const auto st = stateAtArcLength(plan, 4.0);
    EXPECT_NEAR(st.arcLength, 4.0, 1e-7);
    // Upstream-reference speed for 179° at jd=0.05, a=1000: ~0.9 mm/s.
    EXPECT_LT(std::abs(st.pathVelocity), 2.0);
}

TEST(MotionExecutor, SmoothMultiSpanNurbsDoesNotStopAtSpans)
{
    // Guard the other direction: a genuinely C1 multi-span curve must not
    // acquire any junction constraint from the canonical split — the spans
    // stay inside one piece bitwise and the profile never dips.
    NurbsRetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.0;
    cfg.limits.path.maxCentripetalAcceleration = 1000.0;
    MotionExecutor<4> ex(sink, cfg);
    ex.setPosition(vec4(0., 0., 0., 0.));

    // Collinear control polygon edges at the join: exactly G1-continuous.
    ex.moveNurbs({vec4(0., 0., 0., 0.), vec4(2.5, 0., 1., 0.),
                  vec4(5., 0., 1., 0.), vec4(7.5, 0., 1., 0.),
                  vec4(10., 0., 0., 0.)},
                 {1., 1., 1., 1., 1.},
                 {0., 0., 0., 0.5, 0.5, 1., 1., 1.}, 2, 1800.);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    const double duration = plan.totalDuration();
    ASSERT_GT(duration, 0.);
    // Mid-cruise the profile must reach a substantial fraction of the feed.
    double vmax = 0.0;
    for (int i = 0; i <= 400; ++i) {
        vmax = std::max(vmax,
            std::abs(plan.evaluateAt(duration * i / 400.0).pathVelocity));
    }
    EXPECT_GT(vmax, 20.0);
}

TEST(MotionExecutor, InteriorHardCornerBlendsWithinToleranceInBlendMode)
{
    // Blending contract: with certified geometric blending enabled the
    // interior hard corner is rounded within the blend tolerance and the
    // profile no longer stops — the defined escape from exact-stop cost.
    NurbsRetainingSink sink;
    auto cfg = makeConfig();
    cfg.plan.blendTolerance = 0.1;
    cfg.limits.path.maxCentripetalAcceleration = 1000.0;
    MotionExecutor<4> ex(sink, cfg);
    ex.setPosition(vec4(0., 0., 0., 0.));

    ex.moveNurbs(cornerControlPolygon(0.5 * M_PI), {1., 1., 1., 1., 1.},
                 {0., 0., 0., 0.5, 0.5, 1., 1., 1.}, 2, 1800.);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto& plan = *sink.plans[0];
    const double duration = plan.totalDuration();
    ASSERT_GT(duration, 0.);

    // The profile must carry nonzero speed everywhere in the corner
    // region (arc length 4 ± 1 mm): blending exists precisely to avoid
    // the exact stop.
    double minV = std::numeric_limits<double>::max();
    for (int i = 0; i <= 2000; ++i) {
        const auto st = plan.evaluateAt(duration * i / 2000.0);
        if (st.arcLength > 3.0 && st.arcLength < 5.0)
            minV = std::min(minV, std::abs(st.pathVelocity));
    }
    EXPECT_GT(minV, 1.0);

    // The corner point (4,0) itself is intentionally departed from —
    // bounded by the blend tolerance.
    double minDist = std::numeric_limits<double>::max();
    for (int i = 0; i <= 2000; ++i) {
        const auto pos = plan.positionAt(duration * i / 2000.0);
        minDist = std::min(minDist,
            std::hypot(pos[0] - 4.0, pos[1]));
    }
    EXPECT_GT(minDist, 1e-3);
    EXPECT_LT(minDist, 0.1 + 1e-3);
}

// ============================================================================
// Multi-axis dimension generalization (#71 Phase B)
// ============================================================================

namespace {

/// Dimension-generic recording sink.
template <size_t Dim>
struct RecordingSinkN : IPlanSink<Dim, double> {
    struct Emitted {
        double startSec = 0.0;
        double durationSec = 0.0;
        Vec<Dim, double> endPos{};
    };
    std::vector<Emitted> plans;
    void onPlan(MotionPlanner::MotionPlan<Dim, double> plan,
                double startTimeSec) override
    {
        Emitted e;
        e.startSec = startTimeSec;
        e.durationSec = plan.totalDuration();
        if (e.durationSec > 0.0)
            e.endPos = plan.positionAt(plan.totalDuration());
        plans.push_back(e);
    }
};

template <size_t Dim>
MotionExecutorConfig<Dim> makeConfigN()
{
    MotionExecutorConfig<Dim> cfg;
    cfg.limits.axis = MotionPlanner::AxisLimits<Dim>(300.0, 3000.0);
    cfg.limits.path = MotionPlanner::PathLimits<double>{300.0, 3000.0};
    cfg.defaultFeedMmPerMin = 1800.0;
    cfg.maxMovesPerWindow = 0;
    return cfg;
}

template <size_t Dim>
void exerciseHighAxes()
{
    RecordingSinkN<Dim> sink;
    MotionExecutor<Dim> ex(sink, makeConfigN<Dim>());

    // Move purely on the highest axis index: before the capacity fixes
    // (KinematicCoefficients/GeometryGrid hardcoded caps) the constraint
    // evaluator wrote out of bounds and the plan corrupted or crashed.
    Vec<Dim, double> target{};
    target[Dim - 1] = 20.0;
    ex.move(target, 1800.0);

    // Mixed move: low axes + extruder-like axis 3 + high axis together.
    Vec<Dim, double> target2 = target;
    target2[0] = 10.0;
    target2[1] = -5.0;
    target2[3] = 4.0;
    target2[Dim - 1] = 35.0;
    ex.move(target2, 1800.0);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto end = sink.plans[0].endPos;
    for (size_t axis = 0; axis < Dim; ++axis) {
        EXPECT_NEAR(end[axis], target2[axis], 1e-3)
            << "axis " << axis << " of dim-" << Dim << " executor";
    }
    EXPECT_GT(sink.plans[0].durationSec, 0.0);
    EXPECT_TRUE(ex.drained());
}

} // namespace

TEST(MotionExecutorMultiDim, Dim5HighAxesPlanCorrectly)
{
    exerciseHighAxes<5>();
}

TEST(MotionExecutorMultiDim, Dim6HighAxesPlanCorrectly)
{
    exerciseHighAxes<6>();
}

TEST(MotionExecutorMultiDim, Dim9HighAxesPlanCorrectly)
{
    exerciseHighAxes<9>();
}

TEST(MotionExecutorMultiDim, Dim12HighAxesPlanCorrectly)
{
    exerciseHighAxes<12>();
}

TEST(MotionExecutorMultiDim, StationaryIntermediateAxesStayConstant)
{
    // A move on axes 0 and 5 only (axes 1-4 stationary): the compressed
    // geometry must embed into the correct slots — no axis crosstalk.
    RecordingSinkN<6> sink;
    MotionExecutor<6> ex(sink, makeConfigN<6>());

    Vec<6, double> start{};
    for (size_t i = 0; i < 6; ++i) start[i] = 100.0 * i;  // distinct per axis
    ex.setPosition(start);

    Vec<6, double> target = start;
    target[0] += 10.0;
    target[5] += 7.0;
    ex.move(target, 1800.0);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto end = sink.plans[0].endPos;
    EXPECT_NEAR(end[0], start[0] + 10.0, 1e-3);
    EXPECT_NEAR(end[5], start[5] + 7.0, 1e-3);
    for (size_t axis : {1u, 2u, 3u, 4u})
        EXPECT_NEAR(end[axis], start[axis], 1e-6)
            << "stationary axis " << axis << " moved";
}

TEST(MotionExecutorMultiDim, MachineDimCompressesAxisSpace)
{
    // Ceiling-12 executor configured as a 4-axis machine: geometry must
    // embed at runtime dimension 4, not the compile-time ceiling. Positions
    // and dynamics stay correct; axes beyond machineDim are out of contract.
    RecordingSinkN<12> sink;
    auto cfg = makeConfigN<12>();
    cfg.machineDim = 4;
    MotionExecutor<12> ex(sink, cfg);

    Vec<12, double> start{};
    for (size_t i = 0; i < 4; ++i) start[i] = 10.0 * i;
    ex.setPosition(start);

    Vec<12, double> target = start;
    target[0] += 12.0;
    target[1] += 6.0;
    target[3] += 0.5;
    ex.move(target, 1800.0);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto end = sink.plans[0].endPos;
    EXPECT_NEAR(end[0], start[0] + 12.0, 1e-3);
    EXPECT_NEAR(end[1], start[1] + 6.0, 1e-3);
    EXPECT_NEAR(end[3], start[3] + 0.5, 1e-3);
    EXPECT_NEAR(end[2], start[2], 1e-6) << "stationary Z moved";

    // Axes beyond machineDim never carry meaning and stay zero.
    for (size_t axis = 4; axis < 12; ++axis)
        EXPECT_NEAR(end[axis], 0.0, 1e-9)
            << "axis " << axis << " beyond machineDim carries state";
}

TEST(MotionExecutorMultiDim, MachineDimMatchesNativeDimResults)
{
    // A ceiling-12 executor at machineDim=4 must reproduce the native
    // dim4 executor's trajectory timing within tight tolerance — the
    // runtime compression must not alter planned dynamics.
    auto runCase = [&](auto dimTag, size_t machineDim, double& durOut,
                         double& endXOut) {
        constexpr size_t Dim = decltype(dimTag)::value;
        RecordingSinkN<Dim> sink;
        auto cfg = makeConfigN<Dim>();
        cfg.machineDim = machineDim;
        MotionExecutor<Dim> ex(sink, cfg);
        Vec<Dim, double> target{};
        target[0] = 30.0;
        target[1] = 12.0;
        target[3] = 1.2;
        ex.move(target, 9000.0);
        ex.flush();
        EXPECT_EQ(sink.plans.size(), 1u);
        durOut = sink.plans[0].durationSec;
        endXOut = sink.plans[0].endPos[0];
    };
    double durNative = 0, durCompressed = 0, xNative = 0, xCompressed = 0;
    runCase(std::integral_constant<size_t, 4>{}, 4, durNative, xNative);
    runCase(std::integral_constant<size_t, 12>{}, 4, durCompressed, xCompressed);
    EXPECT_NEAR(durCompressed, durNative, 1e-6 * std::max(1.0, durNative));
    EXPECT_NEAR(xCompressed, xNative, 1e-6);
}

TEST(MotionExecutorMultiDim, NativeNurbsMoveAtReducedMachineDim)
{
    // Ceiling-12 executor configured as a 4-axis machine, native NURBS
    // move (the bed-mesh transform path in TetherKlipper): axis pinning
    // must follow machineDim so conversion neither inflates the curve to
    // the ceiling nor mismatches the compressed component count.
    RecordingSinkN<12> sink;
    auto cfg = makeConfigN<12>();
    cfg.machineDim = 4;
    MotionExecutor<12> ex(sink, cfg);

    // Quadratic Bézier arc-ish curve in XY plane, control points at
    // compile-time width 12 (only machine axes 0-3 carry meaning).
    std::vector<Vec<12, double>> cps(3);
    cps[0][0] = 0.0;  cps[0][1] = 0.0;
    cps[1][0] = 5.0;  cps[1][1] = 5.0;
    cps[2][0] = 10.0; cps[2][1] = 0.0;
    std::vector<double> weights{1.0, 0.9, 1.0};
    std::vector<double> knots{0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
    ex.moveNurbs(cps, weights, knots, 2, 1800.0);
    ex.flush();

    ASSERT_EQ(sink.plans.size(), 1u);
    const auto end = sink.plans[0].endPos;
    EXPECT_NEAR(end[0], 10.0, 1e-3);
    EXPECT_NEAR(end[1], 0.0, 1e-6);
    EXPECT_GT(sink.plans[0].durationSec, 0.0);
}
