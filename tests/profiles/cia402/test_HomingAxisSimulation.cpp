/**
 * @file test_HomingAxisSimulation.cpp
 * @brief CiA402 homing state machine + point-to-point moves against a
 *        simulated servo axis (issue #47, epic #43).
 *
 * Existing HomingStateMachine tests feed static mock switch/position
 * values through the HomingCallbacks seam. This suite instead backs the
 * same callbacks with SimServoAxis — a velocity-servo plant with travel
 * limits, a home-switch region, index marks, encoder quantization, and
 * injectable faults (stall, encoder loss, drive fault, missing switch) —
 * and LinearMoveSimulator S-curve profiles for point-to-point moves.
 */

#include <gtest/gtest.h>

#include "tether/profiles/cia402/HomingModes.hpp"
#include "tether/simulation/systems/mechanical/LinearMoveSimulator.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <vector>

namespace Homing = CiA402::Homing;

namespace {

// ============================================================================
// SimServoAxis: velocity-servo plant behind the HomingCallbacks seam
// ============================================================================

struct SimAxisConfig {
    double minPos = -100.0;   ///< travel limit, negative endstop [counts]
    double maxPos = 100.0;    ///< travel limit, positive endstop [counts]
    double homeSwitchPos = 0.0;  ///< home switch center [counts]
    double homeSwitchWidth = 6.0; ///< active region half-width*2 [counts]
    bool homeSwitchDisabled = false;
    double indexSpacing = 10.0;  ///< index mark spacing [counts]
    double servoTau = 0.004;     ///< velocity-loop time constant [s]
    double encQuantum = 0.0;     ///< encoder quantization [counts]
    bool stalled = false;        ///< motor jam: velocity forced to 0
    bool encoderLost = false;    ///< position readings frozen
    bool driveFault = false;     ///< hasDriveFault() reports true
};

class SimServoAxis {
public:
    explicit SimServoAxis(const SimAxisConfig& cfg = {}) : cfg_(cfg) {}

    // ---- command interface (what the callbacks invoke) ----
    void setVelocity(int32_t v) { cmdVel_ = static_cast<double>(v); }
    void stopMotion() { cmdVel_ = 0.0; }
    void setHomePosition(int32_t p) { homePos_ = p; }

    // ---- physics ----
    void step(double dt) {
        if (dt <= 0.0) return;
        simTime_ += dt;
        // First-order velocity servo: v -> cmdVel with time constant tau.
        const double target = cfg_.stalled ? 0.0 : cmdVel_;
        vel_ += (target - vel_) * (1.0 - std::exp(-dt / cfg_.servoTau));
        const double prev = pos_;
        pos_ += vel_ * dt;
        // Travel clamps: the carriage cannot pass the endstops.
        if (pos_ < cfg_.minPos) { pos_ = cfg_.minPos; vel_ = 0.0; }
        if (pos_ > cfg_.maxPos) { pos_ = cfg_.maxPos; vel_ = 0.0; }
        minPosEver_ = std::min(minPosEver_, pos_);
        // Index mark crossing (marks at multiples of indexSpacing).
        indexPending_ = false;
        if (cfg_.indexSpacing > 0.0) {
            const double m0 = std::floor(prev / cfg_.indexSpacing);
            const double m1 = std::floor(pos_ / cfg_.indexSpacing);
            if (m1 != m0) {
                indexPending_ = true;
                lastIndexTime_ = simTime_;
                // The index position is an ENCODER reading, so it must go
                // through position() (quantization/loss apply).
                indexPos_ = position();
                latchedIndexPos_ = indexPos_;
            }
        }
    }

    // ---- sensor interface (what getX callbacks read) ----
    int32_t position() {
        if (cfg_.encoderLost) return frozenPos_;
        double p = pos_;
        if (cfg_.encQuantum > 0.0)
            p = std::round(p / cfg_.encQuantum) * cfg_.encQuantum;
        frozenPos_ = static_cast<int32_t>(std::lround(p));
        return frozenPos_;
    }
    void setEncoderLost(bool lost) { cfg_.encoderLost = lost; }
    int32_t velocity() const { return static_cast<int32_t>(std::lround(vel_)); }
    bool motionComplete() const { return std::abs(vel_) < 1.0; }
    bool fault() const { return cfg_.driveFault; }
    int32_t homePosition() const { return homePos_; }

    Homing::SwitchStates switches() {
        Homing::SwitchStates s{};
        s.positiveLimit = pos_ >= cfg_.maxPos - 0.5;
        s.negativeLimit = pos_ <= cfg_.minPos + 0.5;
        if (!cfg_.homeSwitchDisabled) {
            s.homeSwitch =
                std::abs(pos_ - cfg_.homeSwitchPos) <= cfg_.homeSwitchWidth * 0.5;
        }
        s.indexPulse = indexPending_;
        // indexDetected models a finite-width index pulse window, not a
        // sticky latch: the state machine clears its debounced copy after
        // LeaveSwitch and must observe a NEW pulse to complete FindIndex.
        // Window (50 ms) is well below the mark spacing transit time at
        // zeroVelocity (10 counts / 50 counts/s = 200 ms).
        s.indexDetected = (simTime_ - lastIndexTime_) < 0.05;
        s.lastIndexPosition = latchedIndexPos_;
        return s;
    }

    // test introspection
    double truePos() const { return pos_; }
    double trueVel() const { return vel_; }
    double minPosEver() const { return minPosEver_; }

private:
    SimAxisConfig cfg_;
    double pos_ = 0.0, vel_ = 0.0, cmdVel_ = 0.0;
    int32_t homePos_ = 0;
    int frozenPos_ = 0;  ///< last encoder reading (also the frozen value)
    double simTime_ = 0.0;
    bool indexPending_ = false;
    double lastIndexTime_ = -1.0e9;
    int indexPos_ = 0, latchedIndexPos_ = 0;
    double minPosEver_ = 0.0;
};

// ============================================================================
// Harness: wire SimServoAxis into HomingCallbacks and run the SM
// ============================================================================

struct HomingRunResult {
    bool completed = false;
    bool errored = false;
    bool homingReported = false;  ///< onHomingComplete fired (pos may be <0)
    Homing::HomingState finalState = Homing::HomingState::Idle;
    Homing::HomingError error = Homing::HomingError::None;
    int32_t homePosReported = 0;
    std::vector<Homing::HomingState> stateHistory;
    double simSeconds = 0.0;
    size_t iterations = 0;
};

HomingRunResult runHoming(SimServoAxis& axis, Homing::HomingMethod method,
                          const Homing::HomingConfig& cfg,
                          double dt = 0.001, size_t maxIter = 4000000,
                          double maxWallSeconds = 10.0) {
    HomingRunResult res;
    Homing::HomingStateMachine hsm;
    hsm.setConfig(cfg);

    Homing::HomingCallbacks cb{};
    cb.setVelocity = [&](int32_t v) { axis.setVelocity(v); };
    cb.stopMotion = [&]() { axis.stopMotion(); };
    cb.setHomePosition = [&](int32_t p) { axis.setHomePosition(p); };
    cb.getPosition = [&]() { return axis.position(); };
    cb.getVelocity = [&]() { return axis.velocity(); };
    cb.getSwitchStates = [&]() { return axis.switches(); };
    cb.isMotionComplete = [&]() { return axis.motionComplete(); };
    cb.hasDriveFault = [&]() { return axis.fault(); };
    cb.onStateChange = [&](Homing::HomingState s) {
        res.stateHistory.push_back(s);
    };
    cb.onError = [&](Homing::HomingError e, const std::string&) {
        res.error = e;
        res.errored = true;
    };
    cb.onHomingComplete = [&](int32_t p) {
        res.homePosReported = p;
        res.homingReported = true;
    };
    hsm.setCallbacks(cb);

    if (!hsm.start(method)) return res;

    // The state machine's debounce and timeout checks run on wall-clock
    // time (steady_clock via getTimeMs), not simulated time — the loop
    // therefore needs a wall-clock budget so timeout scenarios actually
    // reach their configured searchTimeoutMs.
    const auto wallStart = std::chrono::steady_clock::now();
    for (size_t i = 0; i < maxIter; ++i) {
        axis.step(dt);
        hsm.update();
        res.iterations = i + 1;
        res.simSeconds = static_cast<double>(i + 1) * dt;
        if (hsm.getState() == Homing::HomingState::Error) break;
        // Attained is transient (immediately -> Idle); completion is the
        // onHomingComplete callback + a return to Idle after homing ran.
        if (res.homingReported &&
            hsm.getState() == Homing::HomingState::Idle && i > 10)
            break;
        if (res.errored) break;
        if (std::chrono::duration<double>(
                std::chrono::steady_clock::now() - wallStart).count() >
            maxWallSeconds)
            break;
    }
    res.finalState = hsm.getState();
    res.completed = res.homingReported;
    return res;
}

Homing::HomingConfig fastHomingConfig() {
    Homing::HomingConfig cfg{};
    cfg.searchVelocity = 200;   // counts/s — keeps sim time short
    cfg.zeroVelocity = 50;
    cfg.acceleration = 20000;
    cfg.deceleration = 20000;
    cfg.homeOffset = 0;
    cfg.searchTimeoutMs = 2000;
    cfg.indexTimeoutMs = 1000;
    cfg.settleTimeMs = 10;
    // The SM debounce/timeout logic runs on wall-clock time while the sim
    // free-runs orders of magnitude faster — a nonzero debounce would
    // filter out switch transits that are microseconds wide in wall time.
    // Debounce behavior itself is covered by the SM unit tests; here we
    // test plant integration, so switches adopt on first observation.
    cfg.endstopDebounceMs = 0;
    return cfg;
}

} // namespace

// ============================================================================
// Positive scenarios
// ============================================================================

TEST(HomingAxisSimulation, NegativeLimitIndexHomingCompletes) {
    SimAxisConfig ac;
    ac.minPos = -100.0;
    ac.maxPos = 100.0;
    ac.indexSpacing = 10.0;
    SimServoAxis axis(ac);

    auto res = runHoming(axis, Homing::HomingMethod::MethodNegLimitIndex,
                         fastHomingConfig());

    if (!res.completed) {
        std::cerr << "finalState=" << static_cast<int>(res.finalState)
                  << " iters=" << res.iterations
                  << " simT=" << res.simSeconds
                  << " pos=" << axis.truePos() << " vel=" << axis.trueVel()
                  << " switches={" << axis.switches().negativeLimit << ","
                  << axis.switches().positiveLimit << ","
                  << axis.switches().homeSwitch << ","
                  << axis.switches().indexDetected << "}\n";
        for (auto st : res.stateHistory)
            std::cerr << "  state " << static_cast<int>(st) << "\n";
    }
    ASSERT_TRUE(res.completed) << "homing did not complete, error="
                               << static_cast<int>(res.error);
    EXPECT_FALSE(res.errored);
    // Index marks sit at multiples of 10; home = index pos + offset(0).
    EXPECT_EQ(res.homePosReported % 10, 0);
    // The carriage must actually have reached the negative endstop region
    // during the search (it then backs off and homes on the index mark).
    EXPECT_LE(axis.minPosEver(), ac.minPos + 2.0);
    // Sanity: the run exercised the expected state sequence.
    bool sawFindSwitch = false, sawFindIndex = false;
    for (auto s : res.stateHistory) {
        sawFindSwitch |= (s == Homing::HomingState::FindSwitch);
        sawFindIndex |= (s == Homing::HomingState::FindIndex);
    }
    EXPECT_TRUE(sawFindSwitch);
    EXPECT_TRUE(sawFindIndex);
    // 200 counts at <=200 counts/s -> a few seconds of sim time max.
    EXPECT_LT(res.simSeconds, 30.0);
}

TEST(HomingAxisSimulation, PositiveHomeSwitchHomingCompletes) {
    SimAxisConfig ac;
    ac.homeSwitchPos = 60.0;
    ac.homeSwitchWidth = 8.0;
    SimServoAxis axis(ac);

    auto res = runHoming(axis, Homing::HomingMethod::MethodPosHome,
                         fastHomingConfig());

    ASSERT_TRUE(res.completed) << "error=" << static_cast<int>(res.error);
    EXPECT_FALSE(res.errored);
    // Non-index method: home position is the configured offset (0).
    EXPECT_EQ(res.homePosReported, 0);
    // Carriage passed through the switch region during the run.
    EXPECT_GT(axis.truePos(), ac.homeSwitchPos - ac.homeSwitchWidth);
}

TEST(HomingAxisSimulation, EncoderQuantizationStillHomes) {
    SimAxisConfig ac;
    ac.indexSpacing = 10.0;
    ac.encQuantum = 0.25;  // coarse encoder
    SimServoAxis axis(ac);

    auto res = runHoming(axis, Homing::HomingMethod::MethodNegLimitIndex,
                         fastHomingConfig());
    ASSERT_TRUE(res.completed) << "error=" << static_cast<int>(res.error);
    EXPECT_EQ(res.homePosReported % 10, 0);
}

// ============================================================================
// Point-to-point moves via LinearMoveSimulator
// ============================================================================

TEST(HomingAxisSimulation, PointToPointMoveTracksSCurve) {
    SimServoAxis axis(SimAxisConfig{});

    Simulation::LinearMoveSimulator move;
    move.start({0, 0, 0, 0}, {50, 0, 0, 0},
               /*maxVelocity=*/50.0, /*maxAcceleration=*/500.0,
               /*maxJerk=*/5000.0);

    const double dt = 0.001;
    constexpr double kPosGain = 15.0;  // 1/s — gentle P on position error
    double maxVel = 0.0;
    size_t iter = 0;
    for (; iter < 100000 && !move.step(0).complete; ++iter) {
        const auto st = move.step(dt);
        // Position-mode command: profile velocity feedforward + P correction.
        const double posErr = st.position[0] - axis.truePos();
        double cmd = st.velocity + kPosGain * posErr;
        if (cmd > 80.0) cmd = 80.0;
        if (cmd < -80.0) cmd = -80.0;
        axis.setVelocity(static_cast<int32_t>(std::lround(cmd)));
        axis.step(dt);
        maxVel = std::max(maxVel, std::abs(axis.trueVel()));
    }
    // Let the axis settle under a position P-controller (the profile has
    // ended; only feedback remains).
    for (int i = 0; i < 20000; ++i) {
        const double posErr = 50.0 - axis.truePos();
        double cmd = kPosGain * posErr;
        if (cmd > 80.0) cmd = 80.0;
        if (cmd < -80.0) cmd = -80.0;
        axis.setVelocity(static_cast<int32_t>(std::lround(cmd)));
        axis.step(dt);
        if (std::abs(posErr) < 0.05 && std::abs(axis.trueVel()) < 0.5) break;
    }

    EXPECT_LT(std::abs(axis.truePos() - 50.0), 0.5)
        << "final pos " << axis.truePos();
    EXPECT_LT(maxVel, 80.0 + 5.0) << "velocity overshoot " << maxVel;
}

TEST(HomingAxisSimulation, StalledMoveNeverReachesTarget) {
    SimAxisConfig ac;
    ac.stalled = true;
    SimServoAxis axis(ac);

    Simulation::LinearMoveSimulator move;
    move.start({0, 0, 0, 0}, {50, 0, 0, 0}, 50.0, 500.0, 5000.0);
    const double dt = 0.001;
    for (int i = 0; i < 20000; ++i) {
        const auto st = move.step(dt);
        axis.setVelocity(static_cast<int32_t>(std::lround(st.velocity +
                                                         15.0 * (st.position[0] - axis.truePos()))));
        axis.step(dt);
    }
    EXPECT_GT(std::abs(axis.truePos() - 50.0), 1.0)
        << "stalled axis unexpectedly reached target";
}

// ============================================================================
// Negative scenarios
// ============================================================================

TEST(HomingAxisSimulation, MissingHomeSwitchTimesOut) {
    SimAxisConfig ac;
    ac.homeSwitchDisabled = true;   // switch never activates
    SimServoAxis axis(ac);

    auto cfg = fastHomingConfig();
    cfg.searchTimeoutMs = 300;      // wall-clock budget for the test
    auto res = runHoming(axis, Homing::HomingMethod::MethodNegHome,
                         cfg);

    ASSERT_TRUE(res.errored);
    EXPECT_EQ(res.error, Homing::HomingError::Timeout);
    EXPECT_FALSE(res.completed);
}

TEST(HomingAxisSimulation, StalledAxisTimesOutDuringSearch) {
    SimAxisConfig ac;
    ac.stalled = true;
    SimServoAxis axis(ac);

    auto cfg = fastHomingConfig();
    cfg.searchTimeoutMs = 300;
    auto res = runHoming(axis, Homing::HomingMethod::MethodNegLimitIndex, cfg);

    ASSERT_TRUE(res.errored);
    EXPECT_EQ(res.error, Homing::HomingError::Timeout);
}

TEST(HomingAxisSimulation, DriveFaultAbortsHoming) {
    SimAxisConfig ac;
    ac.driveFault = true;
    SimServoAxis axis(ac);

    auto res = runHoming(axis, Homing::HomingMethod::MethodNegLimitIndex,
                         fastHomingConfig());

    ASSERT_TRUE(res.errored);
    EXPECT_EQ(res.error, Homing::HomingError::DriveFault);
    EXPECT_FALSE(res.completed);
}

TEST(HomingAxisSimulation, EncoderLossCorruptsReportedHome) {
    // Encoder readings freeze mid-homing: limit/index SWITCHES are separate
    // sensors so the state machine still completes, but the reported home
    // position is computed from a stale encoder value. The realistic
    // failure signature is a WRONG home offset, not an error — verify the
    // lost-encoder run reports a different home than the clean run.
    auto runWithLossAt = [](size_t lossIter) {
        SimAxisConfig ac;
        ac.indexSpacing = 10.0;
        SimServoAxis axis(ac);
        Homing::HomingStateMachine hsm;
        auto cfg = fastHomingConfig();
        cfg.homeOffset = 3;
        hsm.setConfig(cfg);
        Homing::HomingCallbacks cb{};
        cb.setVelocity = [&](int32_t v) { axis.setVelocity(v); };
        cb.stopMotion = [&]() { axis.stopMotion(); };
        cb.setHomePosition = [&](int32_t) {};
        cb.getPosition = [&]() { return axis.position(); };
        cb.getVelocity = [&]() { return axis.velocity(); };
        cb.getSwitchStates = [&]() { return axis.switches(); };
        cb.isMotionComplete = [&]() { return axis.motionComplete(); };
        cb.hasDriveFault = [&]() { return axis.fault(); };
        int32_t reported = 0;
        bool reportedFlag = false;
        cb.onHomingComplete = [&](int32_t p) {
            reported = p;
            reportedFlag = true;
        };
        hsm.setCallbacks(cb);
        EXPECT_TRUE(hsm.start(Homing::HomingMethod::MethodNegLimitIndex));
        for (size_t i = 0; i < 200000 && !reportedFlag; ++i) {
            if (i == lossIter) axis.setEncoderLost(true);
            axis.step(0.001);
            hsm.update();
        }
        EXPECT_TRUE(reportedFlag) << "homing did not complete";
        return reported;
    };

    const int32_t clean = runWithLossAt(/*never*/ static_cast<size_t>(-1));
    const int32_t lost = runWithLossAt(30);
    EXPECT_NE(lost, clean)
        << "encoder loss should corrupt the reported home position";
}
