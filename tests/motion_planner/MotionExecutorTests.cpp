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
