/**
 * @file test_cascaded_emulator_rig.cpp — Drive-in-the-loop tests for
 *        CascadedEmulatorRig (issue #52, epic #43).
 *
 * The rig pairs CascadedServoDriveEmulator (16 kHz torque loop, 4 kHz
 * cascade, encoder quantization, pipeline delay) with a
 * SingleAxisRotationalPlant behind the IServoRig interface — the same
 * abstraction DS402Rig uses for live EtherCAT.  Tests cover:
 *  - CSP position step: settle time, following error, targetReached
 *  - Velocity-feedforward tracking of a sinusoidal CSP trajectory
 *  - Torque-limit saturation -> internalLimitActive / torquePercent cap
 *  - Encoder quantization visibility in feedback
 *  - Constant disturbance rejection by the cascade integrator
 *  - ServoMagician TestExecutor smoke run through the rig
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "tether/motion/AxisScaling.hpp"
#include "tether/servo/CascadedEmulatorRig.hpp"
#include "tether/servo/RunStore.hpp"
#include "tether/servo/TestExecutor.hpp"

namespace servo = tether::servo;
namespace motion = tether::motion;
namespace drive = tether::simulation::drive;
namespace rot = tether::simulation::rotation;

namespace {

struct ManualClock {
    double now = 0.0;
    std::function<double()> fn() {
        return [this] { return now; };
    }
};

servo::CascadedEmulatorAxisConfig defaultAxisCfg() {
    servo::CascadedEmulatorAxisConfig cfg;
    cfg.ratedTorqueNm = 10.0;
    cfg.plant.motorInertia = 0.01;
    cfg.plant.linkInertia = 0.05;
    // Generous velocity authority so trajectory tests are not
    // velocity-limit bound; torque saturation is tested separately.
    cfg.drive.cascade.velocityDemandLimit = 80.0;  // rad/s
    return cfg;
}

std::vector<motion::AxisScalingConfig> oneAxisScaling() {
    return {motion::AxisScalingConfig{}};
}

void runTicks(servo::CascadedEmulatorRig& rig, ManualClock& clk, int ticks) {
    for (int i = 0; i < ticks; ++i) {
        clk.now += 0.001;
        rig.readFeedback(0);  // cyclic poll advances the sim
    }
}

} // namespace

TEST(CascadedEmulatorRig, PositionStepSettles) {
    ManualClock clk;
    servo::CascadedEmulatorRig rig(oneAxisScaling(), {defaultAxisCfg()},
                                   clk.fn());

    rig.writeSetpointCSP(0, 10.0, 0.0);
    runTicks(rig, clk, 4000);

    const auto fb = rig.readFeedback(0);
    EXPECT_NEAR(fb.positionMm, 10.0, 0.05)
        << "final position " << fb.positionMm;
    EXPECT_LT(std::abs(fb.velocityMmPerSec), 0.5);
    const auto& tx = rig.drive(0)->txPdo();
    EXPECT_TRUE(tx.targetReached) << "drive did not report target reached";
    EXPECT_LT(std::abs(tx.followingError), 0.01);  // rad
}

TEST(CascadedEmulatorRig, SinusoidalCSPTracksWithFeedforward) {
    ManualClock clk;
    servo::CascadedEmulatorRig rig(oneAxisScaling(), {defaultAxisCfg()},
                                   clk.fn());

    // 0.5 Hz, 3 mm amplitude -> v_max = 9.4 mm/s, a_max = 29.6 mm/s^2.
    // Well inside the configured velocity authority.
    const double ampMm = 3.0, freqHz = 0.5;
    const double omega = 2.0 * M_PI * freqHz;
    double maxErrMm = 0.0;

    rig.writeSetpointCSP(0, 0.0, 0.0);
    for (int i = 0; i < 8000; ++i) {  // 8 s = 4 cycles
        clk.now += 0.001;
        const double t = clk.now;
        const double pos = ampMm * std::sin(omega * t);
        const double vel = ampMm * omega * std::cos(omega * t);
        rig.writeSetpointCSP(0, pos, vel);
        const auto fb = rig.readFeedback(0);
        // Skip the initial transient.
        if (t > 1.0)
            maxErrMm = std::max(maxErrMm, std::abs(fb.positionMm - pos));
    }
    EXPECT_LT(maxErrMm, 0.5)
        << "sinusoidal tracking error " << maxErrMm << " mm";
}

TEST(CascadedEmulatorRig, TorqueLimitSaturatesAndFlags) {
    ManualClock clk;
    servo::CascadedEmulatorRig rig(oneAxisScaling(), {defaultAxisCfg()},
                                   clk.fn());

    ASSERT_FALSE(rig.applyTorqueLimit(0, 15.0).has_value());
    EXPECT_EQ(rig.readTorqueLimit(0).value(), 15.0);

    rig.writeSetpointCSP(0, 60.0, 0.0);  // far beyond what 15% can do quickly
    bool sawInternalLimit = false;
    // torqueActual is N·m; applied ceiling = 10 N·m * 0.15 = 1.5 N·m.
    double maxTorqueNm = 0.0;
    for (int i = 0; i < 1500; ++i) {  // 1.5 s
        clk.now += 0.001;
        rig.readFeedback(0);
        const auto& tx = rig.drive(0)->txPdo();
        maxTorqueNm = std::max(maxTorqueNm, std::abs(tx.torqueActual));
        sawInternalLimit |= tx.internalLimitActive;
    }
    EXPECT_LE(maxTorqueNm, 1.5 + 1e-6) << "torque exceeded applied limit";
    EXPECT_TRUE(sawInternalLimit)
        << "emulator never flagged internalLimitActive under saturation";
    EXPECT_GT(maxTorqueNm, 0.5)  // sanity: we did command hard
        << maxTorqueNm;
}

TEST(CascadedEmulatorRig, EncoderQuantizationVisibleInFeedback) {
    ManualClock clk;
    auto cfg = defaultAxisCfg();
    cfg.drive.encoder.quantizationRad =
        2.0 * M_PI / 8192.0;  // one encoder count
    servo::CascadedEmulatorRig rig(oneAxisScaling(), {cfg}, clk.fn());

    rig.writeSetpointCSP(0, 1.0, 0.0);
    // Collect measured positions; each must be an integer number of
    // encoder counts (quantizationRad apart).
    bool sawMotion = false;
    for (int i = 0; i < 2000; ++i) {
        clk.now += 0.001;
        rig.readFeedback(0);
        const double q = rig.drive(0)->txPdo().positionActual;
        const double counts = q / cfg.drive.encoder.quantizationRad;
        EXPECT_NEAR(counts, std::round(counts), 1e-6)
            << "feedback not encoder-quantized at " << q;
        if (std::abs(q) > 1e-9) sawMotion = true;
    }
    EXPECT_TRUE(sawMotion);
}

TEST(CascadedEmulatorRig, ConstantDisturbanceIsRejected) {
    ManualClock clk;
    servo::CascadedEmulatorRig rig(oneAxisScaling(), {defaultAxisCfg()},
                                   clk.fn());

    rig.writeSetpointCSP(0, 5.0, 0.0);
    runTicks(rig, clk, 3000);
    auto fb = rig.readFeedback(0);
    ASSERT_NEAR(fb.positionMm, 5.0, 0.05);

    // Step disturbance on the link: 20% of rated torque.
    rig.plant(0)->setDisturbanceTorque(2.0);
    runTicks(rig, clk, 3000);
    fb = rig.readFeedback(0);
    // The cascade integrator must remove the steady-state error.
    EXPECT_NEAR(fb.positionMm, 5.0, 0.1)
        << "disturbance left steady-state error " << fb.positionMm;
}

TEST(CascadedEmulatorRig, ScalingAndDirectionRoundTrip) {
    motion::AxisScalingConfig sc;
    sc.mmPerRevolution = 10.0;
    sc.countsPerRevolution = 10000.0;
    sc.gearRatio = 2.0;
    sc.direction = -1;
    servo::CascadedEmulatorRig rig({sc}, {defaultAxisCfg()}, nullptr);

    // direction=-1: +10 mm machine -> negative motor rad.
    rig.writeSetpointCSP(0, 10.0, 0.0);
    // Drive the clock manually through the default steady_clock is not
    // deterministic — use advanceTo directly instead.
    rig.advanceTo(0.001);
    const double radPerMm =
        2.0 * M_PI * rig.scaling(0).countsPerMm() /
        rig.scaling(0).config().countsPerRevolution;
    EXPECT_NEAR(rig.drive(0)->rxPdo().targetPosition,
                -10.0 * radPerMm, 1e-9);
}

// ServoMagician smoke: a real TestExecutor run against the emulator rig.
TEST(CascadedEmulatorRig, ServoMagicianExecutorSmoke) {
    namespace fs = std::filesystem;
    const auto dir = fs::temp_directory_path() /
        ("servo_rig_test_" + std::to_string(
             std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(dir);
    struct Cleanup { fs::path p; ~Cleanup() { fs::remove_all(p); } } cleanup{dir};

    ManualClock clk;
    auto axisCfg = defaultAxisCfg();
    servo::CascadedEmulatorRig rig(oneAxisScaling(), {axisCfg}, clk.fn());
    servo::RunStore store(dir);

    motion::MachineEnvelope env;
    env.scaling = oneAxisScaling();
    env.limits = {motion::AxisLimits{}};
    env.limits[0].minPositionMm = -50.0;
    env.limits[0].maxPositionMm = 50.0;
    env.limits[0].maxVelocityMmPerSec = 100.0;
    env.limits[0].maxAccelerationMmPerSec2 = 2000.0;
    env.limits[0].maxTorquePercent = 100.0;
    env.limits[0].followingErrorAbortMm = 1.0;  // real, not fake-rig generous

    servo::TestExecutor ex(rig, store, env, 0.001);

    LiveTune::TestConfig cfg;
    cfg.kind = LiveTune::TestKind::Sinusoid;
    cfg.axes = {0};
    cfg.params = {{"amplitudeMm", 2.0}, {"frequencyHz", 0.4},
                  {"cycles", 2.0}};
    cfg.sampleRateHz = 500.0;

    ASSERT_FALSE(ex.arm(cfg).has_value());
    ASSERT_FALSE(ex.start().has_value());

    servo::ExecStatus s;
    uint64_t nowUs = 0;
    for (int i = 0; i < 30000 &&
                    s.state != servo::ExecState::Completed &&
                    s.state != servo::ExecState::Aborted &&
                    s.state != servo::ExecState::Faulted; ++i) {
        nowUs += 1000;
        clk.now = nowUs / 1e6;
        ex.tick(0.001, nowUs);
        s = ex.status();
    }
    EXPECT_EQ(s.state, servo::ExecState::Completed)
        << "executor ended in state " << static_cast<int>(s.state);
}
