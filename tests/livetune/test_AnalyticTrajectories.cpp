/**
 * @file test_AnalyticTrajectories.cpp
 * @brief Tests for LiveTune::AnalyticTrajectory (Servo Magician M1).
 *
 * Parity tests capture the offline MachineTester desired trajectory through
 * its command callback and verify the analytic evaluator reproduces the same
 * positions/velocities at tau = sampleTime / duration. DiagonalBox has no
 * MachineTester counterpart (TODO there) and is tested standalone.
 */

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

#include "tether/livetune/AnalyticTrajectories.hpp"
#include "tether/livetune/MachineTester.hpp"

using namespace LiveTune;

namespace {

SingleAxisTestConfig singleCfg(SingleAxisTestType type) {
    SingleAxisTestConfig cfg;
    cfg.type = type;
    cfg.axis = 0;
    cfg.amplitude = 50.0;
    cfg.frequency = 1.0;
    cfg.velocity = 1000.0;   // mm/min -> 16.67 mm/s
    cfg.acceleration = 500.0;
    cfg.jerk = 5000.0;
    cfg.duration = 2.0;
    cfg.cycles = 3;
    cfg.centerPosition = 10.0;
    return cfg;
}

MultiAxisTestConfig multiCfg(MultiAxisTestType type) {
    MultiAxisTestConfig cfg;
    cfg.type = type;
    cfg.uAxis = 0;
    cfg.vAxis = 1;
    cfg.wAxis = 2;
    cfg.radiusU = 25.0;
    cfg.radiusV = 40.0;      // distinct from radiusU so ellipse != circle
    cfg.pitchW = 5.0;
    cfg.rotationAngle = 30.0;
    cfg.feedRate = 500.0;
    cfg.duration = 3.0;
    cfg.revolutions = 2;
    cfg.center = {1.0, 2.0, 3.0};
    cfg.cornerRadius = 5.0;
    cfg.lissajousRatioU = 1.0;
    cfg.lissajousRatioV = 2.0;
    cfg.lissajousPhase = 90.0;
    return cfg;
}

/// Capture the desired trajectory MachineTester would command.
std::vector<PositionSample> captureDesiredSingle(const SingleAxisTestConfig& cfg) {
    MachineTester tester;
    std::vector<PositionSample> captured;
    tester.setCommandCallback([&](const std::vector<PositionSample>& t) {
        captured = t;
        return true;
    });
    tester.setFeedbackCallback([&]() { return captured; });
    tester.setStatusCallback([](const std::string&) {});
    tester.runSingleAxisTest(cfg);
    return captured;
}

std::vector<PositionSample> captureDesiredMulti(const MultiAxisTestConfig& cfg) {
    MachineTester tester;
    std::vector<PositionSample> captured;
    tester.setCommandCallback([&](const std::vector<PositionSample>& t) {
        captured = t;
        return true;
    });
    tester.setFeedbackCallback([&]() { return captured; });
    tester.setStatusCallback([](const std::string&) {});
    tester.runMultiAxisTest(cfg);
    return captured;
}

void expectPositionsMatch(const AnalyticTrajectory& traj,
                          const std::vector<PositionSample>& samples,
                          double durationForTau,
                          double tolMm,
                          int axis) {
    ASSERT_FALSE(samples.empty());
    for (const auto& s : samples) {
        const double tau = s.timestamp / durationForTau;
        std::array<double, 9> pos{}, vel{};
        traj.evaluate(tau, pos, vel);
        EXPECT_NEAR(pos[axis], s.position[axis], tolMm)
            << "t=" << s.timestamp;
    }
}

void expectMultiMatch(const AnalyticTrajectory& traj,
                      const std::vector<PositionSample>& samples,
                      double tolMm,
                      double tolWmm = 0.05) {
    ASSERT_FALSE(samples.empty());
    const double duration = traj.durationSec();
    for (const auto& s : samples) {
        const double tau = s.timestamp / duration;
        std::array<double, 9> pos{}, vel{};
        traj.evaluate(tau, pos, vel);
        for (int axis : {0, 1}) {
            EXPECT_NEAR(pos[axis], s.position[axis], tolMm)
                << "t=" << s.timestamp << " axis=" << axis;
        }
        EXPECT_NEAR(pos[2], s.position[2], tolWmm)
            << "t=" << s.timestamp << " axis=2";
    }
}

} // namespace

//-----------------------------------------------------------------------------
// Single-axis parity
//-----------------------------------------------------------------------------

TEST(AnalyticTrajectories, SinusoidParity) {
    auto cfg = singleCfg(SingleAxisTestType::Sinusoid);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    EXPECT_DOUBLE_EQ(traj->durationSec(), 3.0);  // cycles/frequency
    EXPECT_EQ(traj->axisMask(), uint16_t{1});
    auto samples = captureDesiredSingle(cfg);
    expectPositionsMatch(*traj, samples, traj->durationSec(), 1e-6, 0);
}

TEST(AnalyticTrajectories, RampParity) {
    auto cfg = singleCfg(SingleAxisTestType::Ramp);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredSingle(cfg);
    expectPositionsMatch(*traj, samples, traj->durationSec(), 1e-6, 0);
}

TEST(AnalyticTrajectories, SCurveParity) {
    auto cfg = singleCfg(SingleAxisTestType::SCurve);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredSingle(cfg);
    expectPositionsMatch(*traj, samples, traj->durationSec(), 1e-6, 0);
}

TEST(AnalyticTrajectories, StepParity) {
    auto cfg = singleCfg(SingleAxisTestType::Step);
    cfg.duration = 1.5;
    cfg.cycles = 3;
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    EXPECT_DOUBLE_EQ(traj->durationSec(), 1.5);
    auto samples = captureDesiredSingle(cfg);
    expectPositionsMatch(*traj, samples, traj->durationSec(), 1e-9, 0);
}

TEST(AnalyticTrajectories, TriangularParity) {
    auto cfg = singleCfg(SingleAxisTestType::Triangular);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredSingle(cfg);
    expectPositionsMatch(*traj, samples, traj->durationSec(), 1e-6, 0);
}

TEST(AnalyticTrajectories, TrapezoidalParity) {
    auto cfg = singleCfg(SingleAxisTestType::Trapezoidal);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredSingle(cfg);
    expectPositionsMatch(*traj, samples, traj->durationSec(), 1e-6, 0);
}

//-----------------------------------------------------------------------------
// Multi-axis parity
//-----------------------------------------------------------------------------

TEST(AnalyticTrajectories, CircleParity) {
    auto cfg = multiCfg(MultiAxisTestType::Circle);
    cfg.radiusV = cfg.radiusU;  // circle: equal radii
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    EXPECT_EQ(traj->axisMask(), uint16_t{0b111});
    auto samples = captureDesiredMulti(cfg);
    expectMultiMatch(*traj, samples, 1e-6);
}

TEST(AnalyticTrajectories, EllipseParity) {
    auto cfg = multiCfg(MultiAxisTestType::Ellipse);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredMulti(cfg);
    expectMultiMatch(*traj, samples, 1e-6);
}

TEST(AnalyticTrajectories, HelixParity) {
    auto cfg = multiCfg(MultiAxisTestType::Helix);
    cfg.radiusV = cfg.radiusU;
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredMulti(cfg);
    // W axis: offline helix normalizes Z by last sample timestamp (dt-quantized);
    // analytic uses exact duration -> allow sampling-tolerance slack.
    expectMultiMatch(*traj, samples, 1e-6, 0.05);
}

TEST(AnalyticTrajectories, LissajousParity) {
    auto cfg = multiCfg(MultiAxisTestType::Lissajous);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredMulti(cfg);
    expectMultiMatch(*traj, samples, 1e-6);
}

TEST(AnalyticTrajectories, SquareParity) {
    auto cfg = multiCfg(MultiAxisTestType::Square);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredMulti(cfg);
    expectMultiMatch(*traj, samples, 1e-6);
}

TEST(AnalyticTrajectories, RoundedSquareParity) {
    auto cfg = multiCfg(MultiAxisTestType::RoundedSquare);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    auto samples = captureDesiredMulti(cfg);
    expectMultiMatch(*traj, samples, 1e-6);
}

//-----------------------------------------------------------------------------
// Analytic-only / unit behaviour
//-----------------------------------------------------------------------------

TEST(AnalyticTrajectories, DiagonalBoxIsClosedConstantSpeedPath) {
    auto cfg = multiCfg(MultiAxisTestType::DiagonalBox);
    cfg.cornerRadius = 5.0;
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    EXPECT_GT(traj->durationSec(), 0.0);

    // Sample densely; every point must lie on the chamfered-square boundary
    // and speed must equal feedRate (constant arc-length parametrization).
    const double feedVel = cfg.feedRate / 60.0;
    std::array<double, 9> startPos{}, pos{}, vel{};
    traj->evaluate(0.0, startPos, vel);
    for (int i = 1; i <= 2000; ++i) {
        traj->evaluate(static_cast<double>(i) / 2000.0, pos, vel);
        const double speed = std::hypot(vel[0], vel[1]);
        EXPECT_NEAR(speed, feedVel, 1e-6);
        // Path stays inside the square.
        EXPECT_LE(std::abs(pos[0] - cfg.center[0]), cfg.radiusU + 1e-9);
        EXPECT_LE(std::abs(pos[1] - cfg.center[1]), cfg.radiusU + 1e-9);
    }
    // Integer revolutions -> tau=1 returns to the start point.
    traj->evaluate(1.0, pos, vel);
    EXPECT_NEAR(pos[0], startPos[0], 1e-9);
    EXPECT_NEAR(pos[1], startPos[1], 1e-9);
}

TEST(AnalyticTrajectories, TauIsClamped) {
    auto cfg = singleCfg(SingleAxisTestType::Sinusoid);
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    std::array<double, 9> pNeg{}, pZero{}, pOne{}, pOver{};
    std::array<double, 9> v{};
    traj->evaluate(-0.5, pNeg, v);
    traj->evaluate(0.0, pZero, v);
    traj->evaluate(1.0, pOne, v);
    traj->evaluate(2.0, pOver, v);
    for (int a = 0; a < 9; ++a) {
        EXPECT_DOUBLE_EQ(pNeg[a], pZero[a]);
        EXPECT_DOUBLE_EQ(pOver[a], pOne[a]);
    }
}

TEST(AnalyticTrajectories, DegenerateConfigsReturnNull) {
    auto bad = singleCfg(SingleAxisTestType::Sinusoid);
    bad.frequency = 0.0;
    EXPECT_EQ(makeAnalyticTrajectory(bad), nullptr);

    bad = singleCfg(SingleAxisTestType::Sinusoid);
    bad.axis = 9;  // out of range
    EXPECT_EQ(makeAnalyticTrajectory(bad), nullptr);

    auto badMulti = multiCfg(MultiAxisTestType::Circle);
    badMulti.feedRate = 0.0;
    EXPECT_EQ(makeAnalyticTrajectory(badMulti), nullptr);
}

TEST(AnalyticTrajectories, VelocityMatchesFiniteDifference) {
    auto cfg = multiCfg(MultiAxisTestType::Circle);
    cfg.radiusV = cfg.radiusU;
    auto traj = makeAnalyticTrajectory(cfg);
    ASSERT_NE(traj, nullptr);
    const double duration = traj->durationSec();
    const double dt = 1e-5;
    for (double tau : {0.13, 0.5, 0.87}) {
        std::array<double, 9> pPrev{}, pNext{}, pMid{}, vel{};
        traj->evaluate(tau - dt / duration, pPrev, vel);
        traj->evaluate(tau + dt / duration, pNext, vel);
        traj->evaluate(tau, pMid, vel);
        for (int a : {0, 1}) {
            const double numVel = (pNext[a] - pPrev[a]) / (2.0 * dt);
            EXPECT_NEAR(vel[a], numVel, 1e-3) << "axis=" << a << " tau=" << tau;
            EXPECT_NEAR(pMid[a], pPrev[a], 1.0);  // sanity: small dt
        }
    }
}
