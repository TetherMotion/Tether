/**
 * @file RunRecord.hpp
 * @brief Servo test run records: header, samples, events, metrics.
 *
 * Servo Magician (ServoMagigianPlan.md §2.8). A RunRecord is the complete
 * audit trail of one test execution: what was commanded (config +
 * envelope snapshot), what happened (fixed-stride samples + events), and
 * how it ended (end state + computed metrics).
 *
 * The on-disk format IS the wire format: RunSample rows are byte-identical
 * to what machine.servo.run.export streams and what run-<id>.bin stores.
 */
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "tether/livetune/ServoTestCatalog.hpp"
#include "tether/motion/AxisScaling.hpp"

namespace tether::servo {

/// Maximum axes a servo run can involve (X/Y/Z machine convention).
inline constexpr size_t kMaxServoAxes = 3;

/// Terminal state of a run — also the recovery state for interrupted runs.
enum class ExecEndState : uint8_t {
    None = 0,
    Completed,
    AbortedUser,
    AbortedStall,
    AbortedLag,
    Faulted,
    Interrupted,   ///< server crashed/killed mid-run; recovered at startup
};

/// Live executor state (mirrored into ExecStatus for the IO surface).
enum class ExecState : uint8_t {
    Idle = 0,
    Armed,
    Running,
    PausedUser,    ///< user pause — τ frozen, still in control
    StallFrozen,   ///< τ frozen by stall detector
    Completing,    ///< τ reached end; controlled stop in progress
    Completed,
    Aborted,
    Faulted,
};

/// Why a run ended abnormally.
enum class AbortReason : uint8_t {
    None = 0,
    User,
    Stall,
    Lag,
    Fault,
    Envelope,
};

/// Run header — persisted verbatim as run-<id>.hdr (tagged encoding).
struct RunHeader {
    uint64_t runId = 0;
    uint64_t startedUs = 0;
    uint64_t endedUs = 0;
    LiveTune::TestConfig config;
    /// Envelope snapshot for audit — scaling + limits per axis.
    std::vector<tether::motion::AxisScalingConfig> scaling;
    std::vector<tether::motion::AxisLimits> limits;
    double speedOverrideFinal = 1.0;
    std::array<double, kMaxServoAxes> torqueLimitPercentPerAxis{};
    ExecEndState endState = ExecEndState::None;
    std::string endReason;
    bool pinned = false;
    bool partial = false;   ///< metrics computed on incomplete data (Interrupted)
};

/// One fixed-stride recording row. Unused axis slots are NaN.
/// This layout is the wire/disk format — keep it trivially copyable.
struct RunSample {
    uint64_t timestampUs = 0;
    double tauSec = 0.0;
    std::array<double, kMaxServoAxes> idealPosMm{};
    std::array<double, kMaxServoAxes> actualPosMm{};
    std::array<double, kMaxServoAxes> actualVelMmPerSec{};
    std::array<double, kMaxServoAxes> torquePercent{};
    std::array<double, kMaxServoAxes> lagMm{};
    uint8_t stallMask = 0;   ///< bit i = axis i stalled at this sample
    uint8_t freezeMask = 0;  ///< bit i = axis i τ frozen at this sample
};

/// Journal/timeline entry (arm, start, pause, stall freeze, abort, seal…).
struct RunEvent {
    uint64_t timestampUs = 0;
    std::string kind;
    std::string detail;
};

/// Flat metric key space, e.g. "axis0.lagRmsMm", "contour.rmsMm".
struct MetricsResult {
    std::map<std::string, double> scalars;
    std::map<std::string, std::string> texts;
    bool partial = false;
};

/// Complete run: header + contiguous samples + events + sealed metrics.
struct RunRecord {
    RunHeader header;
    std::vector<RunSample> samples;
    std::vector<RunEvent> events;
    MetricsResult metrics;
    bool sealed = false;
};

/// Retention policy for the persistent run store.
struct StoragePolicy {
    size_t maxRuns = 200;
    uint64_t maxTotalBytes = 2ull << 30;  // 2 GiB
    uint32_t maxAgeDays = 30;
};

/// Summary row for run listings (newest first).
struct RunListEntry {
    uint64_t runId = 0;
    uint64_t startedUs = 0;
    uint64_t endedUs = 0;
    ExecEndState endState = ExecEndState::None;
    std::string testName;
    uint8_t axisCount = 0;
    size_t sampleCount = 0;
    uint64_t totalBytes = 0;
    bool pinned = false;
    bool partial = false;
};

} // namespace tether::servo
