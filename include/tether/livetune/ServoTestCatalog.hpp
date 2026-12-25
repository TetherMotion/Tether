/**
 * @file ServoTestCatalog.hpp
 * @brief Data-driven catalog of servo test geometries (Servo Magician).
 *
 * The Web UI renders test-selection forms and geometry editors from
 * servoTestCatalog(); the server validates submitted TestConfig values
 * against the same table and builds an AnalyticTrajectory via
 * makeServoTrajectory(). Every param key declared in a TestSpec is consumed
 * by the generator — a unit test asserts the sets match exactly.
 *
 * Kinds covered by MachineTester (Step..DiagonalBox) map onto its config
 * structs and reuse the parity-tested evaluators; Chirp, FrictionSweep and
 * Reversal are Servo-Magician-native shapes implemented here.
 */
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "tether/livetune/AnalyticTrajectories.hpp"

namespace LiveTune {

enum class TestKind : uint8_t {
    // Single-axis (1 axis required)
    Step, Ramp, Sinusoid, Triangular, Trapezoidal, SCurve,
    Chirp,           ///< frequency sweep — frequency-response/identification
    FrictionSweep,   ///< constant-velocity levels, both directions
    Reversal,        ///< backlash / reversal-spike test
    // Multi-axis coordinated (2..3 axes)
    Circle, Ellipse, Helix, Lissajous, Square, RoundedSquare, DiagonalBox,
};

/// Self-describing parameter for UI form generation + server validation.
struct TestParamSpec {
    std::string key;         ///< "amplitudeMm" — must match params map keys
    std::string label;       ///< "Amplitude"
    std::string unit;        ///< "mm" | "Hz" | "mm/min" | "deg" | "s" | "" ...
    double minValue = 0.0;
    double maxValue = 0.0;
    double defaultValue = 0.0;
    bool integerOnly = false;
};

struct TestSpec {
    TestKind kind;
    std::string name;         ///< "circle" — stable wire/UI identifier
    std::string title;        ///< "Circle (planar precision)"
    std::string description;
    uint8_t minAxes = 1;
    uint8_t maxAxes = 1;
    bool coordinated = false; ///< true → single shared tau across axes
    std::vector<TestParamSpec> params;
    std::vector<std::string> recommendedPlots;   ///< "xy-overlay", "xyz-trace",
        /// "ideal-vs-actual", "error-timeseries", "contour-error",
        /// "fft-error", "friction-curve", "step-response", "bode"
    std::vector<std::string> recommendedMetrics; ///< keys into MetricsResult
};

/// Fully-specified test instance as submitted by the UI.
struct TestConfig {
    TestKind kind = TestKind::Sinusoid;
    std::vector<uint8_t> axes;                    ///< 1..3 machine axis indices
    std::vector<uint8_t> observeAxes;             ///< extra axes whose feedback is
                                                  ///< recorded but never commanded
    std::array<double, 3> centerMm{0.0, 0.0, 0.0};///< geometry center (u,v,w frame)
    std::map<std::string, double> params;         ///< validated vs TestParamSpec
    double durationSec = 10.0;                    ///< sweep time for Chirp,
                                                  ///< total time for Lissajous
    double sampleRateHz = 1000.0;                 ///< recording rate divisor
};

/// The full catalog, in UI display order. Stable for the process lifetime.
const std::vector<TestSpec>& servoTestCatalog();

/// Find a spec by kind; nullptr when unknown.
const TestSpec* findTestSpec(TestKind kind);

/**
 * @brief Build the analytic trajectory for a validated TestConfig.
 * @param cfg   Test instance (axes + params + center + duration).
 * @param error Filled with a human-readable reason on failure.
 * @return Trajectory, or nullptr when cfg is invalid/degenerate.
 *
 * Missing params fall back to the spec defaults; unknown param keys,
 * out-of-range axes counts, and out-of-range values are rejected.
 */
std::unique_ptr<AnalyticTrajectory> makeServoTrajectory(
    const TestConfig& cfg, std::string& error);

/**
 * @brief Param keys actually consumed by each kind's generator.
 * Exposed for the catalog-consistency unit test (catches spec/generator
 * drift); do not use for validation — makeServoTrajectory validates
 * against TestSpec.params.
 */
const std::set<std::string>& consumedParamKeys(TestKind kind);

//=============================================================================
// Preset test sequences (Servo Magician §3.5.5)
//=============================================================================

/// One step in a preset sequence — a complete TestConfig minus the fields
/// the UI fills in (axes may be overridden per machine axis count).
struct ServoSequenceStep {
    std::string kind;                    ///< catalog `name`, e.g. "sinusoid"
    std::vector<uint8_t> axes;           ///< commanded axis indices
    std::map<std::string, double> params;
    double durationSec = 10.0;
    double sampleRateHz = 1000.0;
    std::array<double, 3> centerMm{0.0, 0.0, 0.0};
};

/// A named, ordered preset the UI can enqueue one test at a time.
struct ServoSequence {
    std::string name;
    std::string description;
    std::vector<ServoSequenceStep> steps;
};

/**
 * @brief Preset sequences modeled on MachineTester::create*Calibration.
 * Steps reference catalog kinds by name; consumers should skip steps
 * whose axes exceed the configured axis count.
 */
const std::vector<ServoSequence>& servoSequences();

} // namespace LiveTune
