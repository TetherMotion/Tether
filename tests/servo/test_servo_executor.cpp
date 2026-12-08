/**
 * @file test_servo_executor.cpp — TestExecutor state machine tests.
 */

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tether/motion/AxisScaling.hpp"
#include "tether/servo/SimRig.hpp"
#include "tether/servo/TestExecutor.hpp"
#include "tether/io/SimulatedCiA402Drive.hpp"

namespace servo = tether::servo;
namespace motion = tether::motion;
namespace sim402 = tether::io::machine::sim402;

namespace {

/// Controllable fake rig: feedback either tracks the last CSP setpoint
/// (ideal servo) or stays pinned (stalled axis).
class FakeRig final : public servo::IServoRig {
public:
    size_t axisCount() const override { return 3; }
    std::string axisName(size_t a) const override {
        return "axis" + std::to_string(a);
    }
    const motion::AxisScaling& scaling(size_t a) const override {
        return scalings_[a];
    }
    std::optional<std::string> reconfigureScaling(
        size_t, const motion::AxisScalingConfig&) override {
        return std::nullopt;
    }

    void writeSetpointCSP(size_t axis, double positionMm,
                          double) override {
        if (axis < 3) setpoint_[axis] = positionMm;
    }
    servo::AxisFeedback readFeedback(size_t axis) override {
        servo::AxisFeedback fb;
        if (axis >= 3) return fb;
        fb.positionMm = tracking_ ? setpoint_[axis] : stuckPos_;
        fb.velocityMmPerSec = 0.0;
        fb.torquePercent = torquePct_;
        fb.enabled = enabled_;
        fb.faulted = faulted_;
        fb.statuswordRaw = 0x0027;
        return fb;
    }
    std::optional<std::string> applyTorqueLimit(size_t axis,
                                                double percent) override {
        torqueCalls_.push_back({axis, percent});
        torqueLimit_[axis] = percent;
        return std::nullopt;
    }
    std::optional<double> readTorqueLimit(size_t axis) override {
        if (axis >= 3) return std::nullopt;
        return torqueLimit_[axis];
    }

    bool tracking_ = true;
    double stuckPos_ = 0.0;
    double torquePct_ = 5.0;
    bool enabled_ = true;
    bool faulted_ = false;
    std::array<double, 3> setpoint_{};
    std::array<double, 3> torqueLimit_{100.0, 100.0, 100.0};
    std::vector<std::pair<size_t, double>> torqueCalls_;

private:
    std::array<motion::AxisScaling, 3> scalings_{
        motion::AxisScaling(motion::AxisScalingConfig{}),
        motion::AxisScaling(motion::AxisScalingConfig{}),
        motion::AxisScaling(motion::AxisScalingConfig{})};
};

motion::MachineEnvelope makeEnvelope() {
    motion::MachineEnvelope env;
    env.scaling.assign(3, motion::AxisScalingConfig{});
    env.limits.assign(3, motion::AxisLimits{});
    for (auto& l : env.limits) {
        l.minPositionMm = -1000.0;
        l.maxPositionMm = 1000.0;
        l.maxVelocityMmPerSec = 500.0;
        l.maxAccelerationMmPerSec2 = 5000.0;
        l.maxTorquePercent = 100.0;
        l.followingErrorAbortMm = 50.0;   // generous for the fake rig
        l.stallPauseAfterMs = 100.0;
        l.stallAbortAfterMs = 400.0;
        l.stallTorqueFraction = 0.9;
        l.stallVelocityEpsMmPerSec = 0.5;
    }
    return env;
}

LiveTune::TestConfig sinusoidCfg() {
    LiveTune::TestConfig c;
    c.kind = LiveTune::TestKind::Sinusoid;
    c.axes = {0};
    c.params = {{"amplitudeMm", 5.0}, {"frequencyHz", 2.0}, {"cycles", 2.0}};
    c.sampleRateHz = 500.0;
    return c;
}

struct Fixture {
    std::filesystem::path dir;
    Fixture() {
        dir = std::filesystem::temp_directory_path() /
              ("servo_exec_test_" + std::to_string(
                   std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(dir);
    }
    ~Fixture() { std::filesystem::remove_all(dir); }
};

/// Run ticks until predicate or maxTicks; returns final status.
servo::ExecStatus runTicks(servo::TestExecutor& ex, double dtSec,
                           uint64_t maxTicks,
                           const std::function<bool(const servo::ExecStatus&)>& done) {
    uint64_t nowUs = 0;
    servo::ExecStatus s;
    for (uint64_t i = 0; i < maxTicks; ++i) {
        nowUs += uint64_t(dtSec * 1e6);
        ex.tick(dtSec, nowUs);
        s = ex.status();
        if (done(s)) return s;
    }
    return s;
}

} // namespace

TEST(ServoExecutor, ValidateAcceptsValidConfig) {
    Fixture f;
    FakeRig rig;
    servo::RunStore store(f.dir);
    servo::TestExecutor ex(rig, store, makeEnvelope(), 0.001);
    auto r = ex.validate(sinusoidCfg());
    EXPECT_TRUE(r.ok) << ::testing::PrintToString(r.violations);
    EXPECT_GT(r.durationSec, 0.0);
    EXPECT_GT(r.estSamples, 0u);
}

TEST(ServoExecutor, ValidateRejectsBadAxisAndUnknownKind) {
    Fixture f;
    FakeRig rig;
    servo::RunStore store(f.dir);
    servo::TestExecutor ex(rig, store, makeEnvelope(), 0.001);

    auto bad = sinusoidCfg();
    bad.axes = {7};
    EXPECT_FALSE(ex.validate(bad).ok);

    auto unk = sinusoidCfg();
    unk.kind = static_cast<LiveTune::TestKind>(200);
    EXPECT_FALSE(ex.validate(unk).ok);
}

TEST(ServoExecutor, RunCompletesAndSeals) {
    Fixture f;
    FakeRig rig;
    servo::RunStore store(f.dir);
    servo::TestExecutor ex(rig, store, makeEnvelope(), 0.001);

    ASSERT_FALSE(ex.arm(sinusoidCfg()).has_value());
    ASSERT_EQ(ex.status().state, servo::ExecState::Armed);
    ASSERT_FALSE(ex.start().has_value());
    ASSERT_EQ(ex.status().state, servo::ExecState::Running);

    auto s = runTicks(ex, 0.001, 100'000,
                      [](const servo::ExecStatus& s) {
                          return s.state == servo::ExecState::Completed;
                      });
    EXPECT_EQ(s.state, servo::ExecState::Completed);

    // Run is persisted and sealed (runId clears on seal → use list()).
    auto list = store.list();
    ASSERT_EQ(list.size(), 1u);
    EXPECT_GT(list[0].sampleCount, 10u);
    auto rec = store.get(list[0].runId);
    ASSERT_TRUE(rec.has_value());
    EXPECT_TRUE(rec->sealed);
    EXPECT_EQ(rec->header.endState, servo::ExecEndState::Completed);
    EXPECT_GT(rec->samples.size(), 10u);
    EXPECT_FALSE(rec->samples.empty());
    // Ideal vs actual positions recorded.
    EXPECT_FALSE(std::isnan(rec->samples[0].idealPosMm[0]));
}

TEST(ServoExecutor, AbortRestoresTorqueLimit) {
    Fixture f;
    FakeRig rig;
    servo::RunStore store(f.dir);
    servo::TestExecutor ex(rig, store, makeEnvelope(), 0.001);

    auto cfg = sinusoidCfg();
    cfg.params["torqueLimitPctAxis0"] = 40.0;
    ASSERT_FALSE(ex.arm(cfg).has_value());
    ASSERT_FALSE(ex.start().has_value());
    ex.tick(0.001, 1000);

    // Live override too.
    ex.setTorqueLimitPercent(0, 55.0);
    EXPECT_EQ(rig.torqueLimit_[0], 55.0);

    ex.abort(servo::AbortReason::User, "test abort");
    EXPECT_EQ(ex.status().state, servo::ExecState::Aborted);
    // Original limit (100%) restored.
    EXPECT_EQ(rig.torqueLimit_[0], 100.0);

    auto list = store.list();
    ASSERT_EQ(list.size(), 1u);
    auto rec = store.get(list[0].runId);
    ASSERT_TRUE(rec.has_value());
    EXPECT_EQ(rec->header.endState, servo::ExecEndState::AbortedUser);
}

TEST(ServoExecutor, StallFreezesThenAborts) {
    Fixture f;
    FakeRig rig;
    servo::RunStore store(f.dir);
    servo::TestExecutor ex(rig, store, makeEnvelope(), 0.001);

    auto cfg = sinusoidCfg();
    cfg.params["torqueLimitPctAxis0"] = 30.0;
    ASSERT_FALSE(ex.arm(cfg).has_value());
    ASSERT_FALSE(ex.start().has_value());

    // Axis stalls: torque saturated, position pinned far behind target.
    rig.tracking_ = false;
    rig.stuckPos_ = 0.0;
    rig.torquePct_ = 30.0;  // == applied limit → saturated

    servo::ExecStatus s;
    uint64_t nowUs = 0;
    bool sawFreeze = false;
    for (int i = 0; i < 20000 && s.state != servo::ExecState::Aborted; ++i) {
        nowUs += 1000;
        ex.tick(0.001, nowUs);
        s = ex.status();
        if (s.state == servo::ExecState::StallFrozen) sawFreeze = true;
    }
    EXPECT_TRUE(sawFreeze) << "expected a StallFrozen episode";
    EXPECT_EQ(s.state, servo::ExecState::Aborted);

    auto list = store.list();
    ASSERT_EQ(list.size(), 1u);
    auto rec = store.get(list[0].runId);
    ASSERT_TRUE(rec.has_value());
    EXPECT_EQ(rec->header.endState, servo::ExecEndState::AbortedStall);
    EXPECT_EQ(rig.torqueLimit_[0], 100.0);  // restored
}

TEST(ServoExecutor, PauseResumeFreezesTau) {
    Fixture f;
    FakeRig rig;
    servo::RunStore store(f.dir);
    servo::TestExecutor ex(rig, store, makeEnvelope(), 0.001);

    ASSERT_FALSE(ex.arm(sinusoidCfg()).has_value());
    ASSERT_FALSE(ex.start().has_value());
    uint64_t nowUs = 0;
    for (int i = 0; i < 100; ++i) { nowUs += 1000; ex.tick(0.001, nowUs); }
    double tauBefore = ex.status().tauSec;

    ex.pause();
    EXPECT_EQ(ex.status().state, servo::ExecState::PausedUser);
    for (int i = 0; i < 100; ++i) { nowUs += 1000; ex.tick(0.001, nowUs); }
    EXPECT_DOUBLE_EQ(ex.status().tauSec, tauBefore);

    ex.resume();
    EXPECT_EQ(ex.status().state, servo::ExecState::Running);
    for (int i = 0; i < 100; ++i) { nowUs += 1000; ex.tick(0.001, nowUs); }
    EXPECT_GT(ex.status().tauSec, tauBefore);
    ex.abort(servo::AbortReason::User);
}

TEST(ServoExecutor, SpeedOverrideScalesTau) {
    Fixture f;
    FakeRig rig;
    servo::RunStore store(f.dir);
    servo::TestExecutor ex(rig, store, makeEnvelope(), 0.001);

    ASSERT_FALSE(ex.arm(sinusoidCfg()).has_value());
    ASSERT_FALSE(ex.start().has_value());
    ex.setSpeedOverride(0.5);
    uint64_t nowUs = 0;
    for (int i = 0; i < 1000; ++i) { nowUs += 1000; ex.tick(0.001, nowUs); }
    // 1.0 s wall × 0.5 override = 0.5 s of trajectory time.
    EXPECT_NEAR(ex.status().tauSec, 0.5, 0.01);
    ex.abort(servo::AbortReason::User);
}

TEST(ServoExecutor, FaultedAxisAborts) {
    Fixture f;
    FakeRig rig;
    servo::RunStore store(f.dir);
    servo::TestExecutor ex(rig, store, makeEnvelope(), 0.001);

    ASSERT_FALSE(ex.arm(sinusoidCfg()).has_value());
    ASSERT_FALSE(ex.start().has_value());
    rig.faulted_ = true;
    uint64_t nowUs = 0;
    servo::ExecStatus s;
    for (int i = 0; i < 100; ++i) {
        nowUs += 1000;
        ex.tick(0.001, nowUs);
        s = ex.status();
        if (s.state == servo::ExecState::Faulted) break;
    }
    EXPECT_EQ(s.state, servo::ExecState::Faulted);
}

TEST(SimRig, CspRoundTrip) {
    sim402::SimulatedCiA402Drive drive;
    auto& axis = drive.configure(1);
    axis.servoDynamics = true;
    // Enable the axis so feedback reports enabled.
    axis.controlword = 0x000F;

    servo::SimRig rig(drive, 1, {motion::AxisScalingConfig{}});
    rig.writeSetpointCSP(0, 10.0, 0.0);
    drive.advanceTo(0);
    drive.advanceTo(2'000'000);  // PD loop settles in ~1-2 s

    auto fb = rig.readFeedback(0);
    // Position in mm after scaling (default 5mm/rev, 8192 cpr → 1638.4 c/mm).
    EXPECT_NEAR(fb.positionMm, 10.0, 0.5);
}

TEST(SimRig, NegativeTorqueReadsSigned) {
    // Regression: CiA 402 0x6077 is INTEGER16 — an unsigned read turned
    // braking torque into ~655% and falsely saturated the stall detector.
    sim402::SimulatedCiA402Drive drive;
    auto& axis = drive.configure(1);
    axis.servoDynamics = true;
    axis.controlword = 0x000F;

    servo::SimRig rig(drive, 1, {motion::AxisScalingConfig{}});
    // Axis mid-travel moving forward; command a target behind it so the
    // PD demands sustained braking (negative) torque.
    axis.pos = 50000;
    axis.vel = 20000;
    rig.writeSetpointCSP(0, 0.0, 0.0);
    drive.advanceTo(0);
    drive.advanceTo(20'000);  // 20 ms — still deep in the braking phase

    auto fb = rig.readFeedback(0);
    EXPECT_LT(fb.torquePercent, 0.0);
    EXPECT_GT(fb.torquePercent, -100.0);
}
