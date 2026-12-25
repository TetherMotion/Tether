/**
 * @file CyclicFrameLink.hpp
 * @brief Vendor-neutral deterministic cyclic packet-link model.
 *
 * The link transmits complete command/feedback frames rather than continuously
 * valid values.  Delays are expressed in master-cycle pipeline units because
 * the dominant latency of cyclic packet control scales with the master period:
 * one pipeline cycle is 1 ms at 1 kHz but 250 µs at 4 kHz.  Optional fixed
 * transport delay, tick-quantized jitter, and independent frame loss model
 * less ideal network behavior.  Receiver output-application age/interval
 * telemetry exposes the forward-path timing evidence needed by network-health
 * supervision without inferring it from feedback motion.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <stdexcept>
#include <vector>

namespace tether::simulation::network {

struct CyclicFrameLinkConfig {
    double torqueTickHz{16000.0};
    double masterHz{1000.0};

    /// Pipeline delay in master cycles.  1 means a frame computed/sampled in
    /// cycle k first becomes visible in cycle k+1 (plus any fixed delay).
    double commandDelayMasterCycles{1.0};
    double feedbackDelayMasterCycles{1.0};

    /// Transport delay that does not scale with master rate.  Keep zero for
    /// packet-dominated baseline experiments.
    double fixedCommandDelaySec{0.0};
    double fixedFeedbackDelaySec{0.0};

    /// Uniform absolute jitter amplitude in seconds.  Arrival is quantized to
    /// integer torque-loop ticks because the receiver can act only there.
    double commandJitterSec{0.0};
    double feedbackJitterSec{0.0};

    double commandDropProbability{0.0};
    double feedbackDropProbability{0.0};
    uint64_t seed{0x501A7u};
};

template <typename FeedbackT>
struct CyclicMasterFeedback {
    FeedbackT payload{};
    uint64_t sequence{0};
    uint64_t generationTorqueTick{0};
    double ageSec{0.0};
    bool fresh{false};
    bool valid{false};
};

/// Receiver-side cyclic output-application health.  Fixed transport delay is
/// invisible here: a clean cyclic link has a stationary update age and one
/// application per master period, while jitter makes the interval wander and
/// loss makes the age/interval grow.
struct CyclicReceiverOutputTelemetry {
    bool valid{false};
    bool intervalValid{false};
    double updateAgeSec{0.0};
    double updateIntervalSec{0.0};
};

/**
 * Frame-oriented cyclic link.  Time is integer fast-loop ticks; the master
 * rate must divide the fast-loop rate exactly.
 */
template <typename CommandT, typename FeedbackT>
class CyclicFrameLink {
public:
    using Command = CommandT;
    using Feedback = FeedbackT;
    using MasterFeedback = CyclicMasterFeedback<FeedbackT>;

    explicit CyclicFrameLink(CyclicFrameLinkConfig cfg = {})
        : m_cfg(cfg), m_rng(cfg.seed),
          m_unitRandom(0.0, 1.0), m_signedRandom(-1.0, 1.0) {
        if (m_cfg.torqueTickHz <= 0.0 || m_cfg.masterHz <= 0.0)
            throw std::invalid_argument("CyclicFrameLink: frequencies must be positive");
        const double ratio = m_cfg.torqueTickHz / m_cfg.masterHz;
        if (std::abs(ratio - std::round(ratio)) > 1e-9 || ratio < 1.0)
            throw std::invalid_argument("CyclicFrameLink: fast/master ratio must be an integer");
        m_ticksPerMasterCycle = static_cast<uint64_t>(std::llround(ratio));
        if (m_cfg.commandDelayMasterCycles < 0.0 ||
            m_cfg.feedbackDelayMasterCycles < 0.0 ||
            m_cfg.fixedCommandDelaySec < 0.0 ||
            m_cfg.fixedFeedbackDelaySec < 0.0)
            throw std::invalid_argument("CyclicFrameLink: delays must be nonnegative");
    }

    const CyclicFrameLinkConfig& config() const { return m_cfg; }
    uint64_t ticksPerMasterCycle() const { return m_ticksPerMasterCycle; }
    double masterPeriodSec() const { return 1.0 / m_cfg.masterHz; }
    double torqueTickSec() const { return 1.0 / m_cfg.torqueTickHz; }

    bool isMasterTick(uint64_t torqueTick) const {
        return torqueTick % m_ticksPerMasterCycle == 0;
    }

    /// Prime the master's feedback cache before cyclic operation, equivalent
    /// to having completed axis commissioning before motion starts.
    void primeFeedback(const FeedbackT& payload, uint64_t torqueTick) {
        m_latestFeedback.payload = payload;
        m_latestFeedback.sequence = 0;
        m_latestFeedback.generationTorqueTick = torqueTick;
        m_latestFeedback.ageSec = 0.0;
        m_latestFeedback.fresh = true;
        m_latestFeedback.valid = true;
    }

    /// Prime the receiver output buffer after a direct commissioning write.
    /// Output age is measured from that initial output, while intervals are
    /// measured only between cyclic output applications so fixed startup
    /// transport latency is not misclassified as jitter.
    void primeReceiverOutput(uint64_t torqueTick) {
        m_receiverOutputValid = true;
        m_receiverOutputIntervalValid = false;
        m_receiverOutputIntervalSec = 0.0;
        m_lastReceiverOutputTick = torqueTick;
    }

    /// Sample current receiver telemetry at a master-cycle boundary and put
    /// the resulting input frame on the network.  Must be called on a master
    /// tick; otherwise the strict cyclic timing assumption would be violated.
    void ingestFeedback(const FeedbackT& payload, uint64_t torqueTick) {
        if (!isMasterTick(torqueTick))
            throw std::invalid_argument("CyclicFrameLink::ingestFeedback off master tick");
        ++m_feedbackSequence;
        if (drop(m_cfg.feedbackDropProbability)) {
            ++m_feedbackDropCount;
            return;
        }
        TimedFeedback frame;
        frame.payload = payload;
        frame.sequence = m_feedbackSequence;
        frame.generationTick = torqueTick;
        frame.arrivalTick = torqueTick + feedbackDelayTicks();
        m_feedbackFrames.push_back(frame);
    }

    /// Consume input frames visible to the master.  Returns the freshest due
    /// frame, or nullopt.  Dropped frames cause reuse of the cached feedback.
    std::optional<FeedbackT> pollMasterFeedback(uint64_t torqueTick) {
        std::optional<TimedFeedback> freshest;
        auto it = m_feedbackFrames.begin();
        while (it != m_feedbackFrames.end()) {
            if (it->arrivalTick <= torqueTick) {
                if (!freshest || it->sequence > freshest->sequence)
                    freshest = *it;
                it = m_feedbackFrames.erase(it);
            } else {
                ++it;
            }
        }
        if (!freshest)
            return std::nullopt;

        m_latestFeedback.payload = freshest->payload;
        m_latestFeedback.sequence = freshest->sequence;
        m_latestFeedback.generationTorqueTick = freshest->generationTick;
        m_latestFeedback.valid = true;
        m_latestFeedback.fresh = true;
        return freshest->payload;
    }

    MasterFeedback latestMasterFeedback(uint64_t torqueTick) const {
        MasterFeedback out = m_latestFeedback;
        if (out.valid) {
            const uint64_t elapsed =
                torqueTick >= out.generationTorqueTick
                    ? torqueTick - out.generationTorqueTick : 0;
            out.ageSec = static_cast<double>(elapsed) / m_cfg.torqueTickHz;
        }
        return out;
    }

    void clearFreshFlag() { m_latestFeedback.fresh = false; }

    /// Queue one output frame computed by the master at this master tick.
    void submitCommand(const CommandT& payload, uint64_t torqueTick) {
        if (!isMasterTick(torqueTick))
            throw std::invalid_argument("CyclicFrameLink::submitCommand off master tick");
        ++m_commandSequence;
        if (drop(m_cfg.commandDropProbability)) {
            ++m_commandDropCount;
            return;
        }
        TimedCommand frame;
        frame.payload = payload;
        frame.sequence = m_commandSequence;
        frame.generationTick = torqueTick;
        frame.arrivalTick = torqueTick + commandDelayTicks();
        m_commandFrames.push_back(frame);
    }

    /// Return the newest command frame visible at this fast-loop tick.  If
    /// several late frames arrive together the newest sequence wins; stale
    /// frames are discarded, matching cyclic overwrite semantics rather than
    /// reliable stream queueing.
    std::optional<CommandT> pollReceiverCommand(uint64_t torqueTick) {
        std::optional<TimedCommand> newest;
        auto it = m_commandFrames.begin();
        while (it != m_commandFrames.end()) {
            if (it->arrivalTick <= torqueTick) {
                if (!newest || it->sequence > newest->sequence)
                    newest = *it;
                it = m_commandFrames.erase(it);
            } else {
                ++it;
            }
        }
        if (!newest)
            return std::nullopt;
        if (m_receiverOutputEverCyclic &&
            torqueTick >= m_lastReceiverOutputTick) {
            m_receiverOutputIntervalSec =
                static_cast<double>(torqueTick - m_lastReceiverOutputTick) /
                m_cfg.torqueTickHz;
            m_receiverOutputIntervalValid = true;
        }
        m_receiverOutputValid = true;
        m_receiverOutputEverCyclic = true;
        m_lastReceiverOutputTick = torqueTick;
        return newest->payload;
    }

    CyclicReceiverOutputTelemetry receiverOutputTelemetry(
        uint64_t torqueTick) const {
        CyclicReceiverOutputTelemetry out;
        out.valid = m_receiverOutputValid;
        out.intervalValid = m_receiverOutputIntervalValid;
        out.updateIntervalSec = m_receiverOutputIntervalSec;
        if (out.valid) {
            const uint64_t elapsed =
                torqueTick >= m_lastReceiverOutputTick
                    ? torqueTick - m_lastReceiverOutputTick : 0;
            out.updateAgeSec =
                static_cast<double>(elapsed) / m_cfg.torqueTickHz;
        }
        return out;
    }

    uint64_t commandSequence() const { return m_commandSequence; }
    uint64_t feedbackSequence() const { return m_feedbackSequence; }
    uint64_t commandDropCount() const { return m_commandDropCount; }
    uint64_t feedbackDropCount() const { return m_feedbackDropCount; }
    size_t pendingCommandFrames() const { return m_commandFrames.size(); }
    size_t pendingFeedbackFrames() const { return m_feedbackFrames.size(); }

private:
    struct TimedCommand {
        CommandT payload{};
        uint64_t sequence{0};
        uint64_t generationTick{0};
        uint64_t arrivalTick{0};
    };
    struct TimedFeedback {
        FeedbackT payload{};
        uint64_t sequence{0};
        uint64_t generationTick{0};
        uint64_t arrivalTick{0};
    };

    bool drop(double probability) {
        if (probability <= 0.0) return false;
        if (probability >= 1.0) return true;
        return m_unitRandom(m_rng) < probability;
    }

    int64_t jitterOffsetTicks(double amplitudeSec) {
        if (amplitudeSec <= 0.0) return 0;
        const double amplitudeTicks = amplitudeSec * m_cfg.torqueTickHz;
        return static_cast<int64_t>(
            std::llround(m_signedRandom(m_rng) * amplitudeTicks));
    }

    static uint64_t addSignedOffsetNonnegative(double baseTicks, int64_t offset) {
        const int64_t base = static_cast<int64_t>(std::llround(baseTicks));
        return static_cast<uint64_t>(std::max<int64_t>(0, base + offset));
    }

    uint64_t commandDelayTicks() {
        const double base =
            m_cfg.commandDelayMasterCycles *
                static_cast<double>(m_ticksPerMasterCycle) +
            m_cfg.fixedCommandDelaySec * m_cfg.torqueTickHz;
        return addSignedOffsetNonnegative(
            base, jitterOffsetTicks(m_cfg.commandJitterSec));
    }

    uint64_t feedbackDelayTicks() {
        const double base =
            m_cfg.feedbackDelayMasterCycles *
                static_cast<double>(m_ticksPerMasterCycle) +
            m_cfg.fixedFeedbackDelaySec * m_cfg.torqueTickHz;
        return addSignedOffsetNonnegative(
            base, jitterOffsetTicks(m_cfg.feedbackJitterSec));
    }

    CyclicFrameLinkConfig m_cfg;
    uint64_t m_ticksPerMasterCycle{16};
    std::mt19937_64 m_rng;
    std::uniform_real_distribution<double> m_unitRandom;
    std::uniform_real_distribution<double> m_signedRandom;

    std::vector<TimedCommand> m_commandFrames;
    std::vector<TimedFeedback> m_feedbackFrames;
    MasterFeedback m_latestFeedback;
    bool m_receiverOutputValid{false};
    bool m_receiverOutputEverCyclic{false};
    bool m_receiverOutputIntervalValid{false};
    double m_receiverOutputIntervalSec{0.0};
    uint64_t m_lastReceiverOutputTick{0};
    uint64_t m_commandSequence{0};
    uint64_t m_feedbackSequence{0};
    uint64_t m_commandDropCount{0};
    uint64_t m_feedbackDropCount{0};
};

} // namespace tether::simulation::network
