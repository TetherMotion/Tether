/**
 * @file TestExecutor.cpp — see TestExecutor.hpp.
 */

#include "tether/servo/TestExecutor.hpp"

#include "tether/servo/RunMetrics.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace servo = tether::servo;
namespace motion = tether::motion;
namespace livetune = LiveTune;

namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kMaxRecordingBytes = 512.0 * 1024.0 * 1024.0;  // 512 MiB
constexpr double kMinOverride = 0.01;
constexpr double kMaxOverride = 2.0;
constexpr int kTrajectorySlots = 9;  // PositionSample convention

std::array<double, tether::servo::kMaxServoAxes> nanArray() {
    std::array<double, tether::servo::kMaxServoAxes> a;
    a.fill(kNan);
    return a;
}

/// Executor-level params ("torqueLimitPctAxis<N>") are consumed by the
/// executor, not the trajectory generator — strip them so catalog
/// validation doesn't reject them as unknown keys.
LiveTune::TestConfig stripExecutorParams(LiveTune::TestConfig c) {
    for (auto it = c.params.begin(); it != c.params.end();) {
        if (it->first.rfind("torqueLimitPctAxis", 0) == 0)
            it = c.params.erase(it);
        else
            ++it;
    }
    return c;
}

} // namespace

namespace tether::servo {

TestExecutor::TestExecutor(IServoRig& rig, RunStore& store,
                           motion::MachineEnvelope envelope, double tickDtSec)
    : rig_(rig), store_(store), envelope_(std::move(envelope)),
      tickDtSec_(tickDtSec > 0.0 ? tickDtSec : 0.001) {}

TestExecutor::~TestExecutor() {
    std::lock_guard<std::mutex> lk(mtx_);
    if (state_ == ExecState::Running || state_ == ExecState::StallFrozen ||
        state_ == ExecState::PausedUser || state_ == ExecState::Armed ||
        state_ == ExecState::Completing) {
        // Best-effort terminal seal so destruction never leaves a run
        // "incomplete" on disk.
        restoreTorqueLimits();
        if (runId_ != 0) {
            MetricsResult m;
            m.partial = true;
            m.texts["endReason"] = "executor destroyed";
            store_.sealRun(runId_, m, ExecEndState::Interrupted,
                           "executor destroyed");
        }
    }
}

uint64_t TestExecutor::wallUs() const {
    return uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count());
}

void TestExecutor::enterState(ExecState s) { state_ = s; }

//-----------------------------------------------------------------------------
// Validation
//-----------------------------------------------------------------------------

ValidationReport TestExecutor::validate(const livetune::TestConfig& config) {
    std::lock_guard<std::mutex> lk(mtx_);
    return validateLocked(config);
}

ValidationReport TestExecutor::validateLocked(const livetune::TestConfig& config) {
    ValidationReport r;

    const auto* spec = livetune::findTestSpec(config.kind);
    if (!spec) {
        r.violations.push_back("unknown test kind");
        lastValidation_ = r;
        return r;
    }

    std::string error;
    auto traj =
        livetune::makeServoTrajectory(stripExecutorParams(config), error);
    if (!traj) {
        r.violations.push_back("trajectory: " + error);
        lastValidation_ = r;
        return r;
    }

    r.durationSec = traj->durationSec();
    r.peaks = traj->estimatePeaks();
    for (int a = 0; a < kTrajectorySlots; ++a) {
        r.peakVelMmPerSec =
            std::max(r.peakVelMmPerSec, r.peaks.peakVelMmPerSec[a]);
        r.peakAccelMmPerSec2 =
            std::max(r.peakAccelMmPerSec2, r.peaks.peakAccelMmPerSec2[a]);
    }

    const uint16_t mask = traj->axisMask();

    // Axis indices: must be present on the rig and inside the 3-axis
    // recording window.
    auto checkAxis = [&](uint8_t a, const char* what) {
        if (a >= kMaxServoAxes)
            r.violations.push_back(std::string(what) + " " +
                                   std::to_string(a) +
                                   " outside 3-axis servo window");
        else if (a >= rig_.axisCount())
            r.violations.push_back(std::string(what) + " " +
                                   std::to_string(a) + " not present on rig (" +
                                   std::to_string(rig_.axisCount()) + " axes)");
    };
    for (uint8_t a : config.axes) checkAxis(a, "axis");
    for (uint8_t a : config.observeAxes) checkAxis(a, "observe axis");
    if (config.axes.empty())
        r.violations.push_back("no participating axes");

    // Envelope checks per participating axis.
    if (auto envErr = envelope_.validate(rig_.axisCount())) {
        r.violations.push_back("envelope invalid: " + *envErr);
    } else {
        std::array<double, kTrajectorySlots> pos{}, vel{};
        for (uint8_t a : config.axes) {
            if (a >= kMaxServoAxes || a >= envelope_.limits.size()) continue;
            const auto& lim = envelope_.limits[a];
            if (r.peakVelMmPerSec > lim.maxVelocityMmPerSec)
                r.violations.push_back("axis " + std::to_string(a) +
                                       ": peak velocity exceeds limit");
            if (r.peakAccelMmPerSec2 > lim.maxAccelerationMmPerSec2)
                r.violations.push_back("axis " + std::to_string(a) +
                                       ": peak acceleration exceeds limit");
            double lo = kInf, hi = -kInf;
            for (int i = 0; i <= 256; ++i) {
                traj->evaluate(double(i) / 256.0, pos, vel);
                lo = std::min(lo, pos[a]);
                hi = std::max(hi, pos[a]);
            }
            if (lo < lim.minPositionMm || hi > lim.maxPositionMm)
                r.violations.push_back("axis " + std::to_string(a) +
                                       ": trajectory leaves workspace limits");
        }
    }

    // Recording size cap.
    r.estSamples = static_cast<size_t>(r.durationSec * config.sampleRateHz) + 2;
    if (static_cast<double>(r.estSamples) * double(sizeof(RunSample)) >
        kMaxRecordingBytes)
        r.violations.push_back("estimated recording size exceeds cap");

    (void)mask;
    r.ok = r.violations.empty();
    lastValidation_ = r;
    return r;
}

//-----------------------------------------------------------------------------
// Arm / start / control
//-----------------------------------------------------------------------------

std::optional<std::string> TestExecutor::arm(const livetune::TestConfig& config) {
    std::lock_guard<std::mutex> lk(mtx_);
    // Terminal states (Completed/Aborted/Faulted) are armable — the run is
    // sealed and nothing is in flight. Only genuinely active states block.
    switch (state_) {
        case ExecState::Armed:
        case ExecState::Running:
        case ExecState::PausedUser:
        case ExecState::StallFrozen:
        case ExecState::Completing:
            return "executor not idle (state " +
                   std::to_string(int(state_)) + ")";
        default:
            break;
    }

    auto report = validateLocked(config);   // server-side re-validation
    if (!report.ok) {
        std::string msg = "validation failed";
        for (const auto& v : report.violations) msg += ": " + v;
        return msg;
    }

    std::string error;
    auto traj =
        livetune::makeServoTrajectory(stripExecutorParams(config), error);
    if (!traj) return "trajectory build failed: " + error;

    // Snapshot limits + current torque limits.
    for (size_t a = 0; a < kMaxServoAxes; ++a) {
        limits_[a] = (a < envelope_.limits.size())
                         ? envelope_.limits[a]
                         : motion::AxisLimits{};
        originalTorqueLimit_[a] = 100.0;
        appliedTorqueLimit_[a] = limits_[a].maxTorquePercent;
        if (a < rig_.axisCount()) {
            if (auto tl = rig_.readTorqueLimit(a))
                originalTorqueLimit_[a] = *tl;
        }
    }
    torqueLimitsApplied_ = false;

    // Build the channel.
    Channel ch;
    ch.trajectory = std::move(traj);
    ch.coordinated = true;  // single shared τ for every catalog kind
    ch.stalls.clear();
    ch.stalls.reserve(kMaxServoAxes);
    for (size_t a = 0; a < kMaxServoAxes; ++a)
        ch.stalls.emplace_back(limits_[a]);
    ch.axisStalled.fill(false);
    channels_.clear();
    channels_.push_back(std::move(ch));

    // Participants = trajectory mask ∩ rig axes; observers recorded only.
    participants_.clear();
    observeAxes_ = config.observeAxes;
    const uint16_t mask = channels_[0].trajectory->axisMask();
    for (uint8_t a : config.axes)
        if (a < kMaxServoAxes && a < rig_.axisCount() && (mask & (1u << a)))
            participants_.push_back(a);
    if (participants_.empty())
        return "trajectory drives no rig axis";

    config_ = config;

    // Recording cadence: tick rate / desired sample rate.
    const double tickHz = 1.0 / tickDtSec_;
    recordEveryTicks_ = std::max<size_t>(
        1, static_cast<size_t>(std::llround(tickHz / config.sampleRateHz)));
    tickCounter_ = 0;
    completeAtUs_ = 0;
    endReason_.clear();

    // Create the persistent run (files written by RunStore).
    RunHeader hdr;
    hdr.config = config;
    hdr.scaling.reserve(rig_.axisCount());
    hdr.limits.assign(limits_.begin(), limits_.begin() + kMaxServoAxes);
    for (size_t a = 0; a < rig_.axisCount(); ++a)
        hdr.scaling.push_back(rig_.scaling(a).config());
    hdr.speedOverrideFinal = 1.0;
    hdr.torqueLimitPercentPerAxis.fill(100.0);
    runId_ = store_.createRun(hdr);
    // Pre-size the pending buffer at arm time so appendSample() on the
    // real-time thread never allocates (bounded overshoot is tolerated).
    store_.reserveSamples(runId_, std::min<size_t>(report.estSamples, 4'000'000));

    journal("arm", "kind=" + std::to_string(int(config.kind)) +
                     " participants=" + std::to_string(participants_.size()),
           wallUs());

    trace_.clear();
    state_ = ExecState::Armed;
    return std::nullopt;
}

std::optional<std::string> TestExecutor::start() {
    std::lock_guard<std::mutex> lk(mtx_);
    if (state_ != ExecState::Armed)
        return "executor not armed";

    // Apply configured per-axis torque limits (also settable live).
    for (uint8_t a : participants_) {
        const std::string key = "torqueLimitPctAxis" + std::to_string(a);
        const auto it = config_.params.find(key);
        if (it != config_.params.end())
            setTorqueLimitPercentLocked(a, it->second);
    }

    for (auto& ch : channels_) {
        ch.clock.reset();
        for (auto& s : ch.stalls) s.reset();
        ch.axisStalled.fill(false);
    }
    tickCounter_ = 0;
    endReason_.clear();

    state_ = ExecState::Running;
    journal("start", "run " + std::to_string(runId_), wallUs());
    return std::nullopt;
}

void TestExecutor::pause() {
    std::lock_guard<std::mutex> lk(mtx_);
    if (state_ == ExecState::Running || state_ == ExecState::StallFrozen) {
        for (auto& ch : channels_) ch.clock.freeze(true);
        state_ = ExecState::PausedUser;
        journal("pause", "user pause", wallUs());
    }
}

void TestExecutor::resume() {
    std::lock_guard<std::mutex> lk(mtx_);
    if (state_ == ExecState::PausedUser) {
        for (auto& ch : channels_) ch.clock.freeze(false);
        state_ = ExecState::Running;
        journal("resume", "user resume", wallUs());
    }
}

void TestExecutor::setTorqueLimitPercent(uint8_t axis, double percent) {
    std::lock_guard<std::mutex> lk(mtx_);
    setTorqueLimitPercentLocked(axis, percent);
}

void TestExecutor::setTorqueLimitPercentLocked(uint8_t axis, double percent) {
    if (axis >= kMaxServoAxes || axis >= rig_.axisCount()) return;
    const double clamped =
        std::clamp(percent, 0.0, limits_[axis].maxTorquePercent);
    if (auto err = rig_.applyTorqueLimit(axis, clamped)) {
        journal("torqueLimitError", *err, wallUs());
        return;
    }
    appliedTorqueLimit_[axis] = clamped;
    torqueLimitsApplied_ = true;
}

void TestExecutor::setSpeedOverride(double factor) {
    std::lock_guard<std::mutex> lk(mtx_);
    const double f = std::clamp(factor, kMinOverride, kMaxOverride);
    for (auto& ch : channels_) ch.clock.setOverride(f);
    if (runId_ != 0) {
        // Persist the live override into the header at seal time; the
        // store reads it via status — see sealActive.
    }
}

void TestExecutor::abort(AbortReason reason, const std::string& detail) {
    std::lock_guard<std::mutex> lk(mtx_);
    abortLocked(reason, detail);
}

void TestExecutor::abortLocked(AbortReason reason, const std::string& detail) {
    if (state_ == ExecState::Completed || state_ == ExecState::Aborted ||
        state_ == ExecState::Faulted || state_ == ExecState::Idle)
        return;
    ExecEndState end = ExecEndState::AbortedUser;
    switch (reason) {
        case AbortReason::Stall:    end = ExecEndState::AbortedStall; break;
        case AbortReason::Lag:
        case AbortReason::Envelope: end = ExecEndState::AbortedLag; break;
        case AbortReason::Fault:    end = ExecEndState::Faulted; break;
        default: break;
    }
    journal("abort", detail, wallUs());
    sealActive(end, detail.empty() ? "abort" : detail);
}

//-----------------------------------------------------------------------------
// Status
//-----------------------------------------------------------------------------

void TestExecutor::updateEnvelope(tether::motion::MachineEnvelope envelope) {
    std::lock_guard<std::mutex> lk(mtx_);
    envelope_ = std::move(envelope);
}

std::vector<RunSample> TestExecutor::traceSamples() const {
    std::lock_guard<std::mutex> lk(mtx_);
    return {trace_.begin(), trace_.end()};
}

void TestExecutor::setSampleObserver(
    std::function<void(const RunSample&)> observer) {
    std::lock_guard<std::mutex> lk(mtx_);
    sampleObserver_ = std::move(observer);
}

ExecStatus TestExecutor::status() const {
    std::lock_guard<std::mutex> lk(mtx_);
    ExecStatus s;
    s.state = state_;
    s.runId = runId_;
    s.endReason = endReason_;
    s.sampleCount = runId_ ? store_.sampleCount(runId_) : 0;
    if (!channels_.empty()) {
        s.tauSec = channels_[0].clock.tau();
        s.durationSec = channels_[0].trajectory->durationSec();
        s.speedOverride = channels_[0].clock.override();
        for (size_t a = 0; a < kMaxServoAxes; ++a) {
            s.stalled[a] = channels_[0].axisStalled[a];
            s.frozen[a] = channels_[0].clock.frozen();
            s.torqueLimitPercent[a] = appliedTorqueLimit_[a];
        }
    }
    return s;
}

//-----------------------------------------------------------------------------
// Tick — the only real-time entry point
//-----------------------------------------------------------------------------

void TestExecutor::tick(double dtSeconds, uint64_t nowUs) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (state_ != ExecState::Running && state_ != ExecState::StallFrozen &&
        state_ != ExecState::PausedUser && state_ != ExecState::Completing)
        return;
    if (channels_.empty()) return;

    const double dt = std::max(0.0, dtSeconds);
    Channel& ch = channels_[0];
    auto& traj = ch.trajectory;

    // ---- 1. Advance clock (skipped while frozen / paused / completing) ----
    if (state_ == ExecState::Running) ch.clock.advance(dt);

    // ---- 2. Evaluate trajectory at current τ ----
    const double normTau = std::clamp(
        ch.clock.tau() / std::max(1e-9, traj->durationSec()), 0.0, 1.0);
    std::array<double, kTrajectorySlots> pos{}, vel{};
    traj->evaluate(normTau, pos, vel);

    // ---- 3. Feedback for participants + observers ----
    std::array<AxisFeedback, kMaxServoAxes> fb{};
    for (uint8_t a : participants_)
        if (a < rig_.axisCount()) fb[a] = rig_.readFeedback(a);
    for (uint8_t a : observeAxes_)
        if (a < kMaxServoAxes && a < rig_.axisCount())
            fb[a] = rig_.readFeedback(a);

    // ---- 4. Stall detection (Running AND StallFrozen — cumulative stall
    // time must keep accumulating while frozen or the abort threshold
    // could never be reached) ----
    if (state_ == ExecState::Running || state_ == ExecState::StallFrozen) {
        bool anyStalled = false;
        for (uint8_t a : participants_) {
            if (a >= kMaxServoAxes) continue;
            const double lag = pos[a] - fb[a].positionMm;
            const motion::StallInputs in{
                lag, fb[a].velocityMmPerSec, fb[a].torquePercent,
                appliedTorqueLimit_[a]};
            auto st = ch.stalls[a].update(dt, in);
            ch.axisStalled[a] = st.stalled;
            anyStalled |= st.stalled;
        }
        if (anyStalled && !ch.clock.frozen() &&
            state_ == ExecState::Running) {
            ch.clock.freeze(true);
            state_ = ExecState::StallFrozen;
            journal("stallFreeze", "axis stall — τ frozen", nowUs);
        } else if (!anyStalled && ch.clock.frozen() &&
                   state_ == ExecState::StallFrozen) {
            ch.clock.freeze(false);
            state_ = ExecState::Running;
            journal("stallResume", "stall cleared — τ resumed", nowUs);
        }
    }

    // ---- 5. Write setpoints (Running/StallFrozen/Completing hold τ) ----
    if (state_ == ExecState::Running || state_ == ExecState::StallFrozen ||
        state_ == ExecState::Completing || state_ == ExecState::PausedUser) {
        for (uint8_t a : participants_) {
            if (a >= rig_.axisCount() || a >= kTrajectorySlots) continue;
            rig_.writeSetpointCSP(a, pos[a], vel[a]);
        }
    }

    // ---- 6. Record ----
    ++tickCounter_;
    if (tickCounter_ >= recordEveryTicks_) {
        tickCounter_ = 0;
        recordSample(nowUs);
    }

    // ---- 7. Abort conditions (Running / StallFrozen only) ----
    if (state_ == ExecState::Running || state_ == ExecState::StallFrozen) {
        for (uint8_t a : participants_) {
            if (a >= kMaxServoAxes) continue;
            const double lag = std::abs(pos[a] - fb[a].positionMm);
            if (lag > limits_[a].followingErrorAbortMm) {
                abortLocked(AbortReason::Lag,
                      "axis " + std::to_string(a) + " following error " +
                          std::to_string(lag) + " mm");
                return;
            }
            if (!fb[a].enabled || fb[a].faulted) {
                abortLocked(AbortReason::Fault,
                      "axis " + std::to_string(a) + " disabled/faulted");
                return;
            }
            if (ch.stalls[a].state().cumulativeStallSec * 1000.0 >
                limits_[a].stallAbortAfterMs) {
                abortLocked(AbortReason::Stall,
                      "axis " + std::to_string(a) +
                          " cumulative stall exceeded");
                return;
            }
        }
    }

    // ---- 8. Completion: settle at final position, then seal ----
    if (state_ == ExecState::Running &&
        ch.clock.tau() >= traj->durationSec()) {
        state_ = ExecState::Completing;
        completeAtUs_ = nowUs + uint64_t(settleSec_ * 1e6);
        journal("completing", "trajectory finished — settling", nowUs);
    } else if (state_ == ExecState::Completing && nowUs >= completeAtUs_) {
        sealActive(ExecEndState::Completed, "completed");
    }
}

//-----------------------------------------------------------------------------
// Internals
//-----------------------------------------------------------------------------

void TestExecutor::recordSample(uint64_t nowUs) {
    if (runId_ == 0 || channels_.empty()) return;
    Channel& ch = channels_[0];
    auto& traj = ch.trajectory;
    const double normTau = std::clamp(
        ch.clock.tau() / std::max(1e-9, traj->durationSec()), 0.0, 1.0);
    std::array<double, kTrajectorySlots> pos{}, vel{};
    traj->evaluate(normTau, pos, vel);

    RunSample s;
    s.timestampUs = nowUs;
    s.tauSec = ch.clock.tau();
    s.idealPosMm = nanArray();
    s.actualPosMm = nanArray();
    s.actualVelMmPerSec = nanArray();
    s.torquePercent = nanArray();
    s.lagMm = nanArray();
    s.stallMask = 0;
    s.freezeMask = ch.clock.frozen() ? uint8_t(0xFF) : uint8_t(0);

    for (uint8_t a : participants_) {
        if (a >= kMaxServoAxes || a >= kTrajectorySlots) continue;
        s.idealPosMm[a] = pos[a];
    }
    for (uint8_t a : participants_) {
        if (a >= kMaxServoAxes || a >= rig_.axisCount()) continue;
        auto fb = rig_.readFeedback(a);
        s.actualPosMm[a] = fb.positionMm;
        s.actualVelMmPerSec[a] = fb.velocityMmPerSec;
        s.torquePercent[a] = fb.torquePercent;
        s.lagMm[a] = s.idealPosMm[a] - fb.positionMm;
        if (ch.axisStalled[a]) s.stallMask |= uint8_t(1u << a);
        if (ch.clock.frozen()) s.freezeMask |= uint8_t(1u << a);
    }
    for (uint8_t a : observeAxes_) {
        if (a >= kMaxServoAxes || a >= rig_.axisCount()) continue;
        auto fb = rig_.readFeedback(a);
        s.actualPosMm[a] = fb.positionMm;
        s.actualVelMmPerSec[a] = fb.velocityMmPerSec;
        s.torquePercent[a] = fb.torquePercent;
    }
    store_.appendSample(runId_, s);
    trace_.push_back(s);
    if (trace_.size() > kTraceCapacity) trace_.pop_front();
    if (sampleObserver_) sampleObserver_(s);
}

void TestExecutor::journal(const char* kind, const std::string& detail,
                           uint64_t nowUs) {
    if (runId_ == 0) return;
    RunEvent e;
    e.timestampUs = nowUs;
    e.kind = kind;
    e.detail = detail;
    store_.addEvent(runId_, std::move(e));
}

void TestExecutor::sealActive(ExecEndState end, const std::string& reason) {
    if (runId_ == 0) return;
    restoreTorqueLimits();

    // Seal-time metrics: load the record (pending samples included via
    // RunStore::get) and compute the LiveTune-derived metric set.
    MetricsResult m;
    if (auto rec = store_.get(runId_)) {
        m = computeRunMetrics(*rec);
        m.partial = m.partial || (end == ExecEndState::Interrupted);
    } else {
        m.partial = true;
    }
    m.texts["endReason"] = reason;
    if (!channels_.empty()) {
        m.texts["finalTauSec"] = std::to_string(channels_[0].clock.tau());
        if (!channels_.empty() && channels_[0].clock.override() != 1.0)
            m.texts["speedOverrideFinal"] =
                std::to_string(channels_[0].clock.override());
    }
    store_.sealRun(runId_, m, end, reason);
    state_ = (end == ExecEndState::Completed) ? ExecState::Completed
                                            : (end == ExecEndState::Faulted
                                                   ? ExecState::Faulted
                                                   : ExecState::Aborted);
    endReason_ = reason;
    runId_ = 0;  // sealed — no longer active
}

void TestExecutor::restoreTorqueLimits() {
    if (!torqueLimitsApplied_) return;
    for (uint8_t a : participants_) {
        if (a < rig_.axisCount())
            rig_.applyTorqueLimit(a, originalTorqueLimit_[a]);
    }
    torqueLimitsApplied_ = false;
}

} // namespace tether::servo
