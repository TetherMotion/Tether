/**
 * @file ServoTestCatalog.cpp
 * @brief Data-driven servo test catalog — see ServoTestCatalog.hpp.
 */

#include "tether/livetune/ServoTestCatalog.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <initializer_list>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace LiveTune {
namespace {

using PosArr = std::array<double, 9>;
using VelArr = std::array<double, 9>;
using EvalFn = std::function<void(double tSec, PosArr& pos, VelArr& vel)>;

/// Local equivalent of the FuncTrajectory in AnalyticTrajectories.cpp for
/// Servo-Magician-native shapes (Chirp, FrictionSweep, Reversal).
class CatalogTrajectory final : public AnalyticTrajectory {
public:
    CatalogTrajectory(double durationSec, uint16_t mask, EvalFn fn)
        : duration_(durationSec), mask_(mask), fn_(std::move(fn)) {}
    double durationSec() const override { return duration_; }
    uint16_t axisMask() const override { return mask_; }
    void evaluate(double tau, PosArr& pos, VelArr& vel) const override {
        pos.fill(0.0);
        vel.fill(0.0);
        fn_(std::clamp(tau, 0.0, 1.0) * duration_, pos, vel);
    }
private:
    double duration_;
    uint16_t mask_;
    EvalFn fn_;
};

//-----------------------------------------------------------------------------
// Servo-Magician-native single-axis shapes
//-----------------------------------------------------------------------------

std::unique_ptr<AnalyticTrajectory> makeChirp(int axis, double center,
                                              double amp, double f0, double f1,
                                              double duration) {
    if (duration <= 0.0 || f0 <= 0.0 || f1 <= 0.0 || amp == 0.0) return nullptr;
    const double sweepRate = (f1 - f0) / duration;  // Hz/s
    return std::make_unique<CatalogTrajectory>(duration, uint16_t{1} << axis,
        [axis, center, amp, f0, sweepRate](double t, PosArr& p, VelArr& v) {
            // pos = c + A·sin(2π(f0·t + sweepRate/2·t²)); analytic derivative.
            const double phase = 2.0 * M_PI * (f0 * t + 0.5 * sweepRate * t * t);
            const double instFreq = f0 + sweepRate * t;
            p[axis] = center + amp * std::sin(phase);
            v[axis] = amp * 2.0 * M_PI * instFreq * std::cos(phase);
        });
}

namespace {

/// One constant-velocity segment (or dwell when vel == 0).
struct SweepSegment {
    double durationSec;
    double posStartMm;
    double posEndMm;
};

/// Piecewise constant-velocity trajectory from an explicit segment table.
std::unique_ptr<AnalyticTrajectory> makeSegmentedTrajectory(
    int axis, double center, const std::vector<SweepSegment>& segs) {
    if (segs.empty()) return nullptr;
    double total = 0.0;
    for (const auto& s : segs) total += s.durationSec;
    if (total <= 0.0) return nullptr;

    // Cumulative start times.
    std::vector<double> cum(segs.size() + 1, 0.0);
    for (size_t i = 0; i < segs.size(); ++i)
        cum[i + 1] = cum[i] + segs[i].durationSec;

    return std::make_unique<CatalogTrajectory>(total, uint16_t{1} << axis,
        [axis, center, segs, cum](double t, PosArr& p, VelArr& v) {
            // Binary search: largest i with cum[i] <= t.
            size_t lo = 0, hi = segs.size();
            while (lo + 1 < hi) {
                const size_t mid = (lo + hi) / 2;
                if (cum[mid] <= t) lo = mid; else hi = mid;
            }
            const auto& s = segs[lo];
            const double f = s.durationSec > 0.0
                                 ? std::clamp((t - cum[lo]) / s.durationSec, 0.0, 1.0)
                                 : 0.0;
            p[axis] = center + s.posStartMm + f * (s.posEndMm - s.posStartMm);
            v[axis] = s.durationSec > 0.0
                          ? (s.posEndMm - s.posStartMm) / s.durationSec
                          : 0.0;
        });
}

} // namespace

std::unique_ptr<AnalyticTrajectory> makeFrictionSweep(
    int axis, double center, double velMinMmMin, double velMaxMmMin,
    int levels, double distanceMm, double settleSec) {
    if (levels < 1 || velMaxMmMin <= 0.0 || distanceMm <= 0.0 || settleSec < 0.0)
        return nullptr;
    const double vMin = velMinMmMin / 60.0, vMax = velMaxMmMin / 60.0;
    if (vMin < 0.0) return nullptr;

    std::vector<SweepSegment> segs;
    segs.reserve(static_cast<size_t>(levels) * 4);
    double pos = 0.0;  // relative to center
    for (int i = 0; i < levels; ++i) {
        const double f = levels > 1 ? double(i) / double(levels - 1) : 0.0;
        const double v = vMin + f * (vMax - vMin);
        if (v <= 0.0) continue;
        const double moveDur = distanceMm / v;
        // +distance, settle, -distance (back to start), settle.
        segs.push_back({moveDur, pos, pos + distanceMm});
        pos += distanceMm;
        segs.push_back({settleSec, pos, pos});
        segs.push_back({moveDur, pos, pos - distanceMm});
        pos -= distanceMm;
        segs.push_back({settleSec, pos, pos});
    }
    return makeSegmentedTrajectory(axis, center, segs);
}

std::unique_ptr<AnalyticTrajectory> makeReversal(
    int axis, double center, double ampMm, double velMmMin, int cycles,
    double settleSec) {
    if (ampMm <= 0.0 || velMmMin <= 0.0 || cycles < 1 || settleSec < 0.0)
        return nullptr;
    const double v = velMmMin / 60.0;

    std::vector<SweepSegment> segs;
    segs.reserve(static_cast<size_t>(cycles) * 4 + 2);
    double pos = 0.0;
    bool first = true;
    for (int i = 0; i < cycles; ++i) {
        for (int dir = 0; dir < 2; ++dir) {
            const double target = dir == 0 ? ampMm : -ampMm;
            const double dist = std::abs(target - pos);
            if (dist > 0.0)
                segs.push_back({dist / v, pos, target});
            pos = target;
            segs.push_back({settleSec, pos, pos});
            (void)first;
            first = false;
        }
    }
    return makeSegmentedTrajectory(axis, center, segs);
}

//-----------------------------------------------------------------------------
// Catalog table
//-----------------------------------------------------------------------------

TestParamSpec ps(std::string key, std::string label, std::string unit,
                 double minV, double maxV, double defV, bool intOnly = false) {
    return {std::move(key), std::move(label), std::move(unit),
            minV, maxV, defV, intOnly};
}

const std::vector<TestSpec>& catalogImpl() {
    static const std::vector<TestSpec> kCatalog = {
        // ---- Single-axis ----
        {TestKind::Step, "step", "Step response",
         "Position steps for rise-time/overshoot/settling analysis.",
         1, 1, false,
         {ps("amplitudeMm", "Amplitude", "mm", 0.1, 500.0, 10.0),
          ps("cycles", "Cycles", "", 1, 100, 10.0, true)},
         {"step-response", "error-timeseries"},
         {"riseTimeMs", "overshootPct", "settlingTimeMs", "steadyStateErrorMm"}},
        {TestKind::Ramp, "ramp", "Ramp (velocity tracking)",
         "Constant-velocity ramp for velocity/torque feedforward checks.",
         1, 1, false,
         {ps("amplitudeMm", "Amplitude", "mm", 0.1, 1000.0, 50.0),
          ps("velocityMmMin", "Velocity", "mm/min", 1.0, 100000.0, 1000.0)},
         {"ideal-vs-actual", "error-timeseries"},
         {"velocityErrorMmPerSec", "torqueRmsPct"}},
        {TestKind::Sinusoid, "sinusoid", "Sinusoid (frequency response)",
         "Single-frequency sine for gain/phase margin assessment.",
         1, 1, false,
         {ps("amplitudeMm", "Amplitude", "mm", 0.01, 200.0, 10.0),
          ps("frequencyHz", "Frequency", "Hz", 0.01, 500.0, 1.0),
          ps("cycles", "Cycles", "", 1, 1000, 5.0, true)},
         {"ideal-vs-actual", "error-timeseries", "fft-error", "bode"},
         {"amplitudeErrorMm", "phaseLagDeg", "rmsErrorMm"}},
        {TestKind::Triangular, "triangular", "Triangular wave",
         "Constant-acceleration triangle wave for jerk/accel linearity.",
         1, 1, false,
         {ps("amplitudeMm", "Amplitude", "mm", 0.1, 200.0, 20.0),
          ps("frequencyHz", "Frequency", "Hz", 0.01, 200.0, 0.5)},
         {"ideal-vs-actual", "error-timeseries"},
         {"rmsErrorMm", "peakErrorMm"}},
        {TestKind::Trapezoidal, "trapezoidal", "Trapezoidal profile",
         "Accel-cruise-decel profile for tracking during speed changes.",
         1, 1, false,
         {ps("amplitudeMm", "Amplitude", "mm", 0.1, 1000.0, 50.0),
          ps("velocityMmMin", "Velocity", "mm/min", 1.0, 100000.0, 3000.0),
          ps("accelerationMmSec2", "Acceleration", "mm/s²", 1.0, 100000.0, 1000.0)},
         {"ideal-vs-actual", "error-timeseries"},
         {"rmsErrorMm", "peakErrorMm"}},
        {TestKind::SCurve, "scurve", "S-curve profile",
         "Jerk-limited S-curve for smoothness/jerk-limit verification.",
         1, 1, false,
         {ps("amplitudeMm", "Amplitude", "mm", 0.1, 1000.0, 50.0),
          ps("velocityMmMin", "Velocity", "mm/min", 1.0, 100000.0, 3000.0),
          ps("accelerationMmSec2", "Acceleration", "mm/s²", 1.0, 100000.0, 1000.0),
          ps("jerkMmSec3", "Jerk", "mm/s³", 1.0, 1e7, 10000.0)},
         {"ideal-vs-actual", "error-timeseries"},
         {"rmsErrorMm", "peakErrorMm"}},
        {TestKind::Chirp, "chirp", "Chirp (frequency sweep)",
         "Linear chirp for frequency-response identification (Bode).",
         1, 1, false,
         {ps("amplitudeMm", "Amplitude", "mm", 0.01, 100.0, 5.0),
          ps("startFreqHz", "Start frequency", "Hz", 0.01, 1000.0, 0.5),
          ps("endFreqHz", "End frequency", "Hz", 0.01, 2000.0, 50.0)},
         {"error-timeseries", "fft-error", "bode"},
         {"gainMarginDb", "phaseMarginDeg", "bandwidthHz"}},
        {TestKind::FrictionSweep, "friction-sweep", "Friction sweep",
         "Constant-velocity moves at increasing speeds, both directions — "
         "torque-vs-velocity friction curve.",
         1, 1, false,
         {ps("velocityMinMmMin", "Min velocity", "mm/min", 1.0, 100000.0, 60.0),
          ps("velocityMaxMmMin", "Max velocity", "mm/min", 1.0, 100000.0, 6000.0),
          ps("levels", "Velocity levels", "", 2, 50, 10.0, true),
          ps("distanceMm", "Move distance", "mm", 1.0, 1000.0, 50.0),
          ps("settleSec", "Settle time", "s", 0.0, 10.0, 0.5)},
         {"friction-curve", "error-timeseries"},
         {"coulombFrictionN", "viscousFrictionNsPerMm", "staticFrictionN"}},
        {TestKind::Reversal, "reversal", "Reversal (backlash)",
         "Rapid direction reversals to expose backlash / reversal spike.",
         1, 1, false,
         {ps("amplitudeMm", "Amplitude", "mm", 0.1, 200.0, 10.0),
          ps("velocityMmMin", "Velocity", "mm/min", 1.0, 100000.0, 3000.0),
          ps("cycles", "Cycles", "", 1, 200, 10.0, true),
          ps("settleSec", "Settle time", "s", 0.0, 10.0, 0.2)},
         {"ideal-vs-actual", "error-timeseries"},
         {"backlashMm", "reversalSpikeMm"}},
        // ---- Multi-axis coordinated ----
        {TestKind::Circle, "circle", "Circle (planar precision)",
         "Circular contour for radius/roundness and contour-error analysis.",
         2, 2, true,
         {ps("radiusMm", "Radius", "mm", 0.1, 1000.0, 25.0),
          ps("feedMmMin", "Feed rate", "mm/min", 1.0, 100000.0, 1000.0),
          ps("revolutions", "Revolutions", "", 1, 1000, 5.0, true)},
         {"xy-overlay", "ideal-vs-actual", "contour-error"},
         {"circularityUm", "contourErrorRmsMm", "radiusErrorMm"}},
        {TestKind::Ellipse, "ellipse", "Ellipse",
         "Elliptical contour with optional rotation.",
         2, 2, true,
         {ps("radiusUMm", "Radius U", "mm", 0.1, 1000.0, 30.0),
          ps("radiusVMm", "Radius V", "mm", 0.1, 1000.0, 20.0),
          ps("rotationDeg", "Rotation", "deg", -180.0, 180.0, 0.0),
          ps("feedMmMin", "Feed rate", "mm/min", 1.0, 100000.0, 1000.0),
          ps("revolutions", "Revolutions", "", 1, 1000, 5.0, true)},
         {"xy-overlay", "ideal-vs-actual", "contour-error"},
         {"contourErrorRmsMm", "circularityUm"}},
        {TestKind::Helix, "helix", "Helix (3-axis)",
         "Circle plus linear Z ramp — tests Z-following during XY motion.",
         3, 3, true,
         {ps("radiusMm", "Radius", "mm", 0.1, 1000.0, 25.0),
          ps("pitchMm", "Pitch per rev", "mm", -500.0, 500.0, 2.0),
          ps("feedMmMin", "Feed rate", "mm/min", 1.0, 100000.0, 1000.0),
          ps("revolutions", "Revolutions", "", 1, 1000, 5.0, true)},
         {"xyz-trace", "ideal-vs-actual", "error-timeseries"},
         {"contourErrorRmsMm", "zLagErrorMm"}},
        {TestKind::Lissajous, "lissajous", "Lissajous figure",
         "Two-frequency Lissajous pattern with phase offset.",
         2, 2, true,
         {ps("radiusUMm", "Radius U", "mm", 0.1, 1000.0, 25.0),
          ps("radiusVMm", "Radius V", "mm", 0.1, 1000.0, 15.0),
          ps("freqRatioU", "Freq ratio U", "", 0.1, 20.0, 1.0),
          ps("freqRatioV", "Freq ratio V", "", 0.1, 20.0, 2.0),
          ps("phaseDeg", "Phase", "deg", -360.0, 360.0, 90.0),
          ps("revolutions", "Revolutions", "", 1, 1000, 3.0, true)},
         {"xy-overlay", "ideal-vs-actual"},
         {"contourErrorRmsMm", "rmsErrorMm"}},
        {TestKind::Square, "square", "Square (cornering)",
         "Sharp-cornered square for cornering error / lookahead checks.",
         2, 2, true,
         {ps("halfSizeMm", "Half size", "mm", 0.1, 1000.0, 25.0),
          ps("feedMmMin", "Feed rate", "mm/min", 1.0, 100000.0, 1000.0),
          ps("revolutions", "Revolutions", "", 1, 1000, 5.0, true)},
         {"xy-overlay", "ideal-vs-actual", "contour-error"},
         {"cornerErrorMm", "contourErrorRmsMm"}},
        {TestKind::RoundedSquare, "rounded-square", "Rounded square",
         "Square with arc corners for blend-radius verification.",
         2, 2, true,
         {ps("halfSizeMm", "Half size", "mm", 1.0, 1000.0, 25.0),
          ps("cornerRadiusMm", "Corner radius", "mm", 0.1, 500.0, 5.0),
          ps("feedMmMin", "Feed rate", "mm/min", 1.0, 100000.0, 1000.0),
          ps("revolutions", "Revolutions", "", 1, 1000, 5.0, true)},
         {"xy-overlay", "ideal-vs-actual", "contour-error"},
         {"contourErrorRmsMm", "cornerErrorMm"}},
        {TestKind::DiagonalBox, "diagonal-box", "Diagonal box (chamfered)",
         "Square with straight diagonal corner cuts — constant-speed "
         "cornering test (analytic-only; not in MachineTester).",
         2, 2, true,
         {ps("halfSizeMm", "Half size", "mm", 1.0, 1000.0, 25.0),
          ps("chamferMm", "Chamfer leg", "mm", 0.1, 500.0, 5.0),
          ps("feedMmMin", "Feed rate", "mm/min", 1.0, 100000.0, 1000.0),
          ps("revolutions", "Revolutions", "", 1, 1000, 5.0, true)},
         {"xy-overlay", "ideal-vs-actual", "contour-error"},
         {"cornerErrorMm", "contourErrorRmsMm"}},
    };
    return kCatalog;
}

//-----------------------------------------------------------------------------
// Param-key consumption table — must equal each spec's params keys.
//-----------------------------------------------------------------------------

std::set<std::string> makeKeys(std::initializer_list<const char*> keys) {
    std::set<std::string> s;
    for (auto k : keys) s.emplace(k);
    return s;
}

const std::map<TestKind, std::set<std::string>>& consumedMap() {
    static const std::map<TestKind, std::set<std::string>> m = {
        {TestKind::Step,           makeKeys({"amplitudeMm", "cycles"})},
        {TestKind::Ramp,           makeKeys({"amplitudeMm", "velocityMmMin"})},
        {TestKind::Sinusoid,       makeKeys({"amplitudeMm", "frequencyHz", "cycles"})},
        {TestKind::Triangular,     makeKeys({"amplitudeMm", "frequencyHz"})},
        {TestKind::Trapezoidal,    makeKeys({"amplitudeMm", "velocityMmMin", "accelerationMmSec2"})},
        {TestKind::SCurve,         makeKeys({"amplitudeMm", "velocityMmMin", "accelerationMmSec2", "jerkMmSec3"})},
        {TestKind::Chirp,          makeKeys({"amplitudeMm", "startFreqHz", "endFreqHz"})},
        {TestKind::FrictionSweep,  makeKeys({"velocityMinMmMin", "velocityMaxMmMin", "levels", "distanceMm", "settleSec"})},
        {TestKind::Reversal,       makeKeys({"amplitudeMm", "velocityMmMin", "cycles", "settleSec"})},
        {TestKind::Circle,         makeKeys({"radiusMm", "feedMmMin", "revolutions"})},
        {TestKind::Ellipse,        makeKeys({"radiusUMm", "radiusVMm", "rotationDeg", "feedMmMin", "revolutions"})},
        {TestKind::Helix,          makeKeys({"radiusMm", "pitchMm", "feedMmMin", "revolutions"})},
        {TestKind::Lissajous,      makeKeys({"radiusUMm", "radiusVMm", "freqRatioU", "freqRatioV", "phaseDeg", "revolutions"})},
        {TestKind::Square,         makeKeys({"halfSizeMm", "feedMmMin", "revolutions"})},
        {TestKind::RoundedSquare,  makeKeys({"halfSizeMm", "cornerRadiusMm", "feedMmMin", "revolutions"})},
        {TestKind::DiagonalBox,    makeKeys({"halfSizeMm", "chamferMm", "feedMmMin", "revolutions"})},
    };
    return m;
}

//-----------------------------------------------------------------------------
// TestConfig -> trajectory
//-----------------------------------------------------------------------------

double paramOr(const std::map<std::string, double>& p, const char* key) {
    const auto it = p.find(key);
    return it == p.end() ? 0.0 : it->second;
}

int paramInt(const std::map<std::string, double>& p, const char* key) {
    return static_cast<int>(std::llround(paramOr(p, key)));
}

SingleAxisTestType singleType(TestKind k) {
    switch (k) {
        case TestKind::Step:        return SingleAxisTestType::Step;
        case TestKind::Ramp:        return SingleAxisTestType::Ramp;
        case TestKind::Sinusoid:    return SingleAxisTestType::Sinusoid;
        case TestKind::Triangular:  return SingleAxisTestType::Triangular;
        case TestKind::Trapezoidal: return SingleAxisTestType::Trapezoidal;
        case TestKind::SCurve:      return SingleAxisTestType::SCurve;
        default:                    return SingleAxisTestType::Sinusoid;
    }
}

MultiAxisTestType multiType(TestKind k) {
    switch (k) {
        case TestKind::Circle:        return MultiAxisTestType::Circle;
        case TestKind::Ellipse:       return MultiAxisTestType::Ellipse;
        case TestKind::Helix:         return MultiAxisTestType::Helix;
        case TestKind::Lissajous:     return MultiAxisTestType::Lissajous;
        case TestKind::Square:        return MultiAxisTestType::Square;
        case TestKind::RoundedSquare: return MultiAxisTestType::RoundedSquare;
        case TestKind::DiagonalBox:   return MultiAxisTestType::DiagonalBox;
        default:                      return MultiAxisTestType::Circle;
    }
}

bool isMultiAxis(TestKind k) {
    switch (k) {
        case TestKind::Circle: case TestKind::Ellipse: case TestKind::Helix:
        case TestKind::Lissajous: case TestKind::Square:
        case TestKind::RoundedSquare: case TestKind::DiagonalBox:
            return true;
        default:
            return false;
    }
}

} // namespace

const std::vector<TestSpec>& servoTestCatalog() { return catalogImpl(); }

const TestSpec* findTestSpec(TestKind kind) {
    for (const auto& s : catalogImpl())
        if (s.kind == kind) return &s;
    return nullptr;
}

const std::set<std::string>& consumedParamKeys(TestKind kind) {
    static const auto& m = consumedMap();
    static const std::set<std::string> empty;
    const auto it = m.find(kind);
    return it == m.end() ? empty : it->second;
}

std::unique_ptr<AnalyticTrajectory> makeServoTrajectory(
    const TestConfig& cfg, std::string& error) {
    const TestSpec* spec = findTestSpec(cfg.kind);
    if (!spec) { error = "unknown test kind"; return nullptr; }

    if (cfg.axes.empty() || cfg.axes.size() < spec->minAxes ||
        cfg.axes.size() > spec->maxAxes) {
        error = "axis count " + std::to_string(cfg.axes.size()) +
                " outside [" + std::to_string(spec->minAxes) + "," +
                std::to_string(spec->maxAxes) + "] for " + spec->name;
        return nullptr;
    }
    for (uint8_t a : cfg.axes) {
        if (a >= 9) { error = "axis index out of range"; return nullptr; }
    }

    // Resolve params: defaults for missing, reject unknown keys, range-check.
    std::map<std::string, double> p;
    for (const auto& pspec : spec->params) {
        double v = pspec.defaultValue;
        const auto it = cfg.params.find(pspec.key);
        if (it != cfg.params.end()) v = it->second;
        if (v < pspec.minValue || v > pspec.maxValue) {
            error = "param '" + pspec.key + "'=" + std::to_string(v) +
                    " outside [" + std::to_string(pspec.minValue) + "," +
                    std::to_string(pspec.maxValue) + "]";
            return nullptr;
        }
        p[pspec.key] = v;
    }
    for (const auto& [key, v] : cfg.params) {
        (void)v;
        bool known = false;
        for (const auto& pspec : spec->params)
            if (pspec.key == key) { known = true; break; }
        if (!known) { error = "unknown param '" + key + "'"; return nullptr; }
    }

    const int axis = cfg.axes[0];
    const double center = cfg.centerMm[cfg.axes[0] < 3 ? cfg.axes[0] : 0];

    // Servo-Magician-native single-axis shapes.
    switch (cfg.kind) {
        case TestKind::Chirp:
            if (cfg.durationSec <= 0.0) { error = "durationSec must be > 0"; return nullptr; }
            return makeChirp(axis, cfg.centerMm[axis < 3 ? axis : 0],
                             paramOr(p, "amplitudeMm"), paramOr(p, "startFreqHz"),
                             paramOr(p, "endFreqHz"), cfg.durationSec);
        case TestKind::FrictionSweep:
            return makeFrictionSweep(axis, cfg.centerMm[axis < 3 ? axis : 0],
                                     paramOr(p, "velocityMinMmMin"),
                                     paramOr(p, "velocityMaxMmMin"),
                                     paramInt(p, "levels"),
                                     paramOr(p, "distanceMm"),
                                     paramOr(p, "settleSec"));
        case TestKind::Reversal:
            return makeReversal(axis, cfg.centerMm[axis < 3 ? axis : 0],
                                paramOr(p, "amplitudeMm"),
                                paramOr(p, "velocityMmMin"),
                                paramInt(p, "cycles"),
                                paramOr(p, "settleSec"));
        default:
            break;
    }

    // MachineTester-backed kinds.
    if (!isMultiAxis(cfg.kind)) {
        SingleAxisTestConfig sc;
        sc.type = singleType(cfg.kind);
        sc.axis = axis;
        sc.centerPosition = center;
        sc.amplitude = paramOr(p, "amplitudeMm");
        sc.frequency = paramOr(p, "frequencyHz");
        sc.velocity = paramOr(p, "velocityMmMin");
        sc.acceleration = paramOr(p, "accelerationMmSec2");
        sc.jerk = paramOr(p, "jerkMmSec3");
        sc.duration = cfg.durationSec;
        sc.cycles = paramOr(p, "cycles") > 0 ? paramInt(p, "cycles") : 1;
        auto traj = makeAnalyticTrajectory(sc);
        if (!traj) error = "degenerate single-axis config";
        return traj;
    }

    MultiAxisTestConfig mc;
    mc.type = multiType(cfg.kind);
    mc.uAxis = cfg.axes[0];
    mc.vAxis = cfg.axes[1];
    mc.wAxis = cfg.axes.size() > 2 ? cfg.axes[2] : 2;  // constant channel;
        // consumers intersect axisMask() with configured axes.
    mc.center = {cfg.centerMm[0], cfg.centerMm[1], cfg.centerMm[2]};
    mc.radiusU = paramOr(p, "radiusMm");
    if (mc.radiusU <= 0.0) mc.radiusU = paramOr(p, "radiusUMm");
    if (mc.radiusU <= 0.0) mc.radiusU = paramOr(p, "halfSizeMm");
    mc.radiusV = paramOr(p, "radiusVMm");
    if (mc.radiusV <= 0.0) mc.radiusV = mc.radiusU;
    mc.pitchW = paramOr(p, "pitchMm");
    mc.rotationAngle = paramOr(p, "rotationDeg");
    mc.feedRate = paramOr(p, "feedMmMin");
    mc.duration = cfg.durationSec;
    mc.revolutions = paramOr(p, "revolutions") > 0 ? paramInt(p, "revolutions") : 1;
    mc.cornerRadius = paramOr(p, "cornerRadiusMm");
    if (mc.cornerRadius <= 0.0) mc.cornerRadius = paramOr(p, "chamferMm");
    if (mc.cornerRadius <= 0.0) mc.cornerRadius = paramOr(p, "cornerRadiusMm");
    mc.lissajousRatioU = paramOr(p, "freqRatioU");
    mc.lissajousRatioV = paramOr(p, "freqRatioV");
    mc.lissajousPhase = paramOr(p, "phaseDeg");
    if (mc.lissajousRatioU <= 0.0) mc.lissajousRatioU = 1.0;
    if (mc.lissajousRatioV <= 0.0) mc.lissajousRatioV = 2.0;

    auto traj = makeAnalyticTrajectory(mc);
    if (!traj) error = "degenerate multi-axis config";
    return traj;
}

//-----------------------------------------------------------------------------
// Preset sequences — modeled on MachineTester::create*Calibration but
// expressed as catalog-native steps so the UI needs no per-sequence code.
// Steps whose axes exceed the configured axis count are skipped by the
// consumer (ServoTestService filters by rig axis count before encoding).
//-----------------------------------------------------------------------------

namespace {

ServoSequenceStep step(std::string kind, std::vector<uint8_t> axes,
                       std::map<std::string, double> params = {},
                       double durationSec = 10.0,
                       std::array<double, 3> center = {0.0, 0.0, 0.0}) {
    ServoSequenceStep s;
    s.kind = std::move(kind);
    s.axes = std::move(axes);
    s.params = std::move(params);
    s.durationSec = durationSec;
    s.centerMm = center;
    return s;
}

/// Sinusoid on every configured axis slot (consumer drops missing axes).
std::vector<ServoSequenceStep> perAxisSinusoids(double amplitudeMm,
                                              double frequencyHz,
                                              double cycles) {
    std::vector<ServoSequenceStep> out;
    for (uint8_t a = 0; a < 3; ++a) {
        out.push_back(step("sinusoid", {a},
                           {{"amplitudeMm", amplitudeMm},
                            {"frequencyHz", frequencyHz},
                            {"cycles", cycles}}));
    }
    return out;
}

} // namespace

const std::vector<ServoSequence>& servoSequences() {
    static const std::vector<ServoSequence> kSequences = {
        {"quick-calibration",
         "Quick calibration for basic machine limits: per-axis step + "
         "sinusoid, velocity ramp, XY circle, and a reversal/backlash probe.",
         [] {
             std::vector<ServoSequenceStep> steps;
             steps.push_back(step("step", {0},
                                  {{"amplitudeMm", 10.0}, {"cycles", 3.0}}));
             auto sins = perAxisSinusoids(20.0, 1.0, 5.0);
             steps.insert(steps.end(), sins.begin(), sins.end());
             steps.push_back(step("ramp", {0},
                                  {{"amplitudeMm", 50.0},
                                   {"velocityMmMin", 3000.0}}));
             steps.push_back(step("circle", {0, 1},
                                  {{"radiusMm", 25.0},
                                   {"feedMmMin", 1000.0},
                                   {"revolutions", 3.0}}));
             steps.push_back(step("reversal", {0},
                                  {{"amplitudeMm", 10.0},
                                   {"velocityMmMin", 3000.0},
                                   {"cycles", 5.0},
                                   {"settleSec", 0.2}}));
             return steps;
         }()},
        {"full-calibration",
         "Comprehensive characterization: per-axis sinusoid/ramp/S-curve, "
         "chirp identification, friction sweep, reversal, and the full "
         "coordinated-motion set (circle, ellipse, square, helix).",
         [] {
             std::vector<ServoSequenceStep> steps;
             for (uint8_t a = 0; a < 3; ++a) {
                 steps.push_back(step("sinusoid", {a},
                                      {{"amplitudeMm", 20.0},
                                       {"frequencyHz", 1.0},
                                       {"cycles", 5.0}}));
                 steps.push_back(step("ramp", {a},
                                      {{"amplitudeMm", 50.0},
                                       {"velocityMmMin", 3000.0}}));
                 steps.push_back(step("scurve", {a},
                                      {{"amplitudeMm", 50.0},
                                       {"velocityMmMin", 3000.0},
                                       {"accelerationMmSec2", 1000.0},
                                       {"jerkMmSec3", 10000.0}}));
             }
             steps.push_back(step("chirp", {0},
                                  {{"amplitudeMm", 5.0},
                                   {"startFreqHz", 0.5},
                                   {"endFreqHz", 50.0}},
                                  15.0));
             steps.push_back(step("friction-sweep", {0},
                                  {{"velocityMinMmMin", 60.0},
                                   {"velocityMaxMmMin", 6000.0},
                                   {"levels", 10.0},
                                   {"distanceMm", 50.0},
                                   {"settleSec", 0.5}}));
             steps.push_back(step("reversal", {0},
                                  {{"amplitudeMm", 10.0},
                                   {"velocityMmMin", 3000.0},
                                   {"cycles", 10.0},
                                   {"settleSec", 0.2}}));
             steps.push_back(step("circle", {0, 1},
                                  {{"radiusMm", 25.0},
                                   {"feedMmMin", 1000.0},
                                   {"revolutions", 3.0}}));
             steps.push_back(step("ellipse", {0, 1},
                                  {{"radiusUMm", 30.0},
                                   {"radiusVMm", 20.0},
                                   {"rotationDeg", 0.0},
                                   {"feedMmMin", 1000.0},
                                   {"revolutions", 3.0}}));
             steps.push_back(step("square", {0, 1},
                                  {{"halfSizeMm", 25.0},
                                   {"feedMmMin", 1000.0},
                                   {"revolutions", 2.0}}));
             steps.push_back(step("helix", {0, 1, 2},
                                  {{"radiusMm", 25.0},
                                   {"pitchMm", 2.0},
                                   {"feedMmMin", 1000.0},
                                   {"revolutions", 2.0}}));
             // XZ-plane circle — only meaningful on ≥3-axis machines.
             steps.push_back(step("circle", {0, 2},
                                  {{"radiusMm", 25.0},
                                   {"feedMmMin", 1000.0},
                                   {"revolutions", 3.0}}));
             return steps;
         }()},
        {"workspace-mapping",
         "Workspace mapping: circles at several XY center offsets to "
         "probe position-dependent accuracy across the usable envelope.",
         [] {
             std::vector<ServoSequenceStep> steps;
             const std::array<std::array<double, 3>, 6> centers{{
                 {0.0, 0.0, 0.0}, {20.0, 0.0, 0.0}, {-20.0, 0.0, 0.0},
                 {0.0, 20.0, 0.0}, {0.0, -20.0, 0.0}, {20.0, 20.0, 0.0},
             }};
             for (const auto& c : centers) {
                 steps.push_back(step("circle", {0, 1},
                                      {{"radiusMm", 15.0},
                                       {"feedMmMin", 800.0},
                                       {"revolutions", 2.0}},
                                      10.0, c));
             }
             return steps;
         }()},
    };
    return kSequences;
}

} // namespace LiveTune
