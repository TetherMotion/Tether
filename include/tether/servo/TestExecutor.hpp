/**
 * @file TestExecutor.hpp
 * @brief Servo test executor — the real-time state machine that arms,
 *        runs, records and seals servo tests (ServoMagigianPlan §2.5).
 *
 * Threading contract:
 *  - Control surface (validate/arm/start/pause/resume/abort/overrides/
 *    status) is called from the IO thread; all state is mutex-protected.
 *  - tick(dt, nowUs) is the ONLY entry from the cyclic/real-time context.
 *    After start() it performs no heap allocation: samples append into a
 *    preallocated-capable vector owned by RunStore and setpoints go
 *    straight to the rig.
 *
 * Safety invariants (non-negotiable, §6):
 *  - Torque limits applied during a run are ALWAYS restored on every
 *    terminal state (completed/aborted/faulted).
 *  - Trajectory τ only advances through TrajectoryClock; stall freeze
 *    holds τ so position targets never run away from a stalled axis.
 *  - Hard limits are enforced server-side: validation rejects out-of-
 *    envelope trajectories; runtime lag/following-error aborts backstop.
 */
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "tether/livetune/ServoTestCatalog.hpp"
#include "tether/motion/AxisScaling.hpp"
#include "tether/motion/StallDetector.hpp"
#include "tether/motion/TrajectoryClock.hpp"
#include "tether/servo/Rig.hpp"
#include "tether/servo/RunRecord.hpp"
#include "tether/servo/RunStore.hpp"

namespace tether::servo {

/// Result of a dry-run validation (fetched by machine.servo.validate).
struct ValidationReport {
    bool ok = false;
    std::vector<std::string> violations;
    LiveTune::TrajectoryPeaks peaks;
    double durationSec = 0.0;
    size_t estSamples = 0;
    double peakVelMmPerSec = 0.0;
    double peakAccelMmPerSec2 = 0.0;
};

/// Snapshot for machine.servo.status / streaming.
struct ExecStatus {
    ExecState state = ExecState::Idle;
    uint64_t runId = 0;
    double tauSec = 0.0;
    double durationSec = 0.0;
    double speedOverride = 1.0;
    std::array<bool, kMaxServoAxes> stalled{};
    std::array<bool, kMaxServoAxes> frozen{};
    std::array<double, kMaxServoAxes> torqueLimitPercent{};
    std::string endReason;
    size_t sampleCount = 0;
};

class TestExecutor {
public:
    /**
     * @param rig        Axis/drive abstraction (must outlive executor).
     * @param store      Persistent run store (must outlive executor).
     * @param envelope   Machine scaling + hard limits (snapshot per run).
     * @param tickDtSec  Nominal control tick [s] — used for recording-rate
     *                   division and stall detector dt sanity.
     */
    TestExecutor(IServoRig& rig, RunStore& store,
                 tether::motion::MachineEnvelope envelope,
                 double tickDtSec = 0.001);
    ~TestExecutor();

    // ---------------- control surface (IO thread) ----------------

    /** Dry-run: builds the trajectory, checks envelope + peaks + size. */
    ValidationReport validate(const LiveTune::TestConfig& config);

    /**
     * Arm a validated config: creates the run record, snapshots torque
     * limits, applies configured limits, latches everything. Returns an
     * error string on failure (state stays Idle).
     */
    std::optional<std::string> arm(const LiveTune::TestConfig& config);

    /** Armed → Running. Error unless state == Armed. */
    std::optional<std::string> start();

    /// User pause: freezes τ (all axes), stays in control.
    void pause();
    void resume();

    /// Abort from any non-terminal state; always restores torque limits.
    void abort(AbortReason reason, const std::string& detail = {});

    /** Live speed override, clamped to [0.01, 2.0]. */
    void setSpeedOverride(double factor);
    /** Live per-axis torque limit %, clamped by AxisLimits::maxTorquePercent. */
    void setTorqueLimitPercent(uint8_t axis, double percent);

    /**
     * Replace the machine envelope used by future validate()/arm() calls.
     * Does not disturb a run in progress (limits are snapshotted at arm).
     */
    void updateEnvelope(tether::motion::MachineEnvelope envelope);

    /**
     * Recent recorded samples, oldest → newest (bounded ring, ~256 rows).
     * IO-thread safe; returns a copy. Empty when no run is/was active.
     */
    std::vector<RunSample> traceSamples() const;

    /**
     * Optional per-sample observer invoked once per recorded RunSample
     * from tick() — the live-trace producer hook (machine.servo.trace
     * ring stream). The callback runs in the executor's cyclic context:
     * it must be wait-free and non-allocating (a ring produce() qualifies).
     * Pass {} to clear. Safe to call from any thread; takes effect on the
     * next recorded sample.
     */
    void setSampleObserver(std::function<void(const RunSample&)> observer);

    ExecStatus status() const;

    // ---------------- cyclic context ----------------

    /**
     * THE real-time entry point. Safe to call at any state; only acts in
     * Running / StallFrozen / PausedUser / Completing. dtSeconds is the
     * wall interval since the previous tick; nowUs is the injected clock.
     */
    void tick(double dtSeconds, uint64_t nowUs);

    /// Last completed validation report (for machine.servo.validate cache).
    const ValidationReport& lastValidation() const { return lastValidation_; }

private:
    struct Channel {
        std::unique_ptr<LiveTune::AnalyticTrajectory> trajectory;
        tether::motion::TrajectoryClock clock;
        bool coordinated = true;
        /// One detector per kMaxServoAxes slot (constructed in arm()).
        std::vector<tether::motion::StallDetector> stalls;
        std::array<bool, kMaxServoAxes> axisStalled{};
    };

    ValidationReport validateLocked(const LiveTune::TestConfig& config);
    void setTorqueLimitPercentLocked(uint8_t axis, double percent);
    void abortLocked(AbortReason reason, const std::string& detail);
    void enterState(ExecState s);
    void sealActive(ExecEndState end, const std::string& reason);
    void restoreTorqueLimits();
    void recordSample(uint64_t nowUs);
    void journal(const char* kind, const std::string& detail, uint64_t nowUs);
    uint64_t wallUs() const;

    IServoRig& rig_;
    RunStore& store_;
    tether::motion::MachineEnvelope envelope_;
    const double tickDtSec_;

    mutable std::mutex mtx_;

    // Armed configuration
    LiveTune::TestConfig config_;
    std::vector<Channel> channels_;
    std::vector<uint8_t> participants_;   ///< axes commanded by the trajectory
    std::vector<uint8_t> observeAxes_;    ///< recorded, never commanded
    std::array<tether::motion::AxisLimits, kMaxServoAxes> limits_{};
    std::array<double, kMaxServoAxes> originalTorqueLimit_{};
    std::array<double, kMaxServoAxes> appliedTorqueLimit_{};
    bool torqueLimitsApplied_ = false;
    size_t recordEveryTicks_ = 1;
    size_t tickCounter_ = 0;
    uint64_t runId_ = 0;
    uint64_t completeAtUs_ = 0;
    double settleSec_ = 0.2;

    ExecState state_ = ExecState::Idle;
    std::string endReason_;
    ValidationReport lastValidation_;

    /// Bounded live-trace ring fed by recordSample (machine.servo.trace).
    static constexpr size_t kTraceCapacity = 256;
    std::deque<RunSample> trace_;
    std::function<void(const RunSample&)> sampleObserver_;
};

} // namespace tether::servo
