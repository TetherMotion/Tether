/**
 * @file test_ServoTestCatalog.cpp
 * @brief Tests for the Servo Magician test catalog (LiveTune, M1).
 */

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <set>
#include <string>

#include "tether/livetune/ServoTestCatalog.hpp"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace LiveTune;

namespace {

TestConfig defaultConfig(TestKind kind) {
    TestConfig cfg;
    cfg.kind = kind;
    const TestSpec* spec = findTestSpec(kind);
    EXPECT_NE(spec, nullptr);
    if (!spec) return cfg;
    cfg.axes.resize(spec->minAxes);
    for (size_t i = 0; i < cfg.axes.size(); ++i) cfg.axes[i] = uint8_t(i);
    for (const auto& p : spec->params) cfg.params[p.key] = p.defaultValue;
    cfg.durationSec = 10.0;
    return cfg;
}

} // namespace

TEST(ServoTestCatalog, CatalogCoversAllKinds) {
    EXPECT_EQ(servoTestCatalog().size(), 16u);
    for (auto kind : {TestKind::Step, TestKind::Ramp, TestKind::Sinusoid,
                      TestKind::Triangular, TestKind::Trapezoidal,
                      TestKind::SCurve, TestKind::Chirp, TestKind::FrictionSweep,
                      TestKind::Reversal, TestKind::Circle, TestKind::Ellipse,
                      TestKind::Helix, TestKind::Lissajous, TestKind::Square,
                      TestKind::RoundedSquare, TestKind::DiagonalBox}) {
        EXPECT_NE(findTestSpec(kind), nullptr) << "missing spec";
    }
}

TEST(ServoTestCatalog, EverySpecParamIsConsumedByGenerator) {
    // Catches spec/generator drift: a param declared in the UI form but
    // never read (typo'd key) would silently do nothing.
    for (const auto& spec : servoTestCatalog()) {
        std::set<std::string> declared;
        for (const auto& p : spec.params) declared.insert(p.key);
        EXPECT_EQ(declared, consumedParamKeys(spec.kind))
            << "param-key mismatch for " << spec.name;
    }
}

TEST(ServoTestCatalog, EveryKindBuildsWithDefaults) {
    for (const auto& spec : servoTestCatalog()) {
        auto cfg = defaultConfig(spec.kind);
        std::string error;
        auto traj = makeServoTrajectory(cfg, error);
        ASSERT_NE(traj, nullptr) << spec.name << ": " << error;
        EXPECT_GT(traj->durationSec(), 0.0) << spec.name;
        EXPECT_NE(traj->axisMask(), 0u) << spec.name;
    }
}

TEST(ServoTestCatalog, RejectsUnknownParam) {
    auto cfg = defaultConfig(TestKind::Sinusoid);
    cfg.params["amplitudMm"] = 5.0;  // typo
    std::string error;
    EXPECT_EQ(makeServoTrajectory(cfg, error), nullptr);
    EXPECT_NE(error.find("unknown param"), std::string::npos);
}

TEST(ServoTestCatalog, RejectsOutOfRangeParam) {
    auto cfg = defaultConfig(TestKind::Sinusoid);
    cfg.params["frequencyHz"] = 99999.0;
    std::string error;
    EXPECT_EQ(makeServoTrajectory(cfg, error), nullptr);
    EXPECT_NE(error.find("frequencyHz"), std::string::npos);
}

TEST(ServoTestCatalog, RejectsWrongAxisCount) {
    auto cfg = defaultConfig(TestKind::Circle);   // needs exactly 2
    cfg.axes = {0};
    std::string error;
    EXPECT_EQ(makeServoTrajectory(cfg, error), nullptr);
    EXPECT_NE(error.find("axis count"), std::string::npos);

    cfg = defaultConfig(TestKind::Sinusoid);      // needs exactly 1
    cfg.axes = {0, 1};
    error.clear();
    EXPECT_EQ(makeServoTrajectory(cfg, error), nullptr);
}

TEST(ServoTestCatalog, HelixRequiresThreeAxes) {
    auto cfg = defaultConfig(TestKind::Helix);
    cfg.axes = {0, 1};
    std::string error;
    EXPECT_EQ(makeServoTrajectory(cfg, error), nullptr);
}

TEST(ServoTestCatalog, ChirpMatchesAnalyticFormula) {
    auto cfg = defaultConfig(TestKind::Chirp);
    cfg.durationSec = 4.0;
    cfg.params["amplitudeMm"] = 5.0;
    cfg.params["startFreqHz"] = 1.0;
    cfg.params["endFreqHz"] = 9.0;
    cfg.centerMm[0] = 2.0;
    std::string error;
    auto traj = makeServoTrajectory(cfg, error);
    ASSERT_NE(traj, nullptr) << error;
    EXPECT_DOUBLE_EQ(traj->durationSec(), 4.0);

    // pos = c + A·sin(2π(f0 t + (f1-f0)/(2T) t²)); vel analytic derivative.
    const double f0 = 1.0, f1 = 9.0, T = 4.0, A = 5.0, c = 2.0;
    for (double t : {0.0, 0.7, 1.9, 3.3, 4.0}) {
        std::array<double, 9> p{}, v{};
        traj->evaluate(t / T, p, v);
        const double sweep = (f1 - f0) / T;
        const double phase = 2.0 * M_PI * (f0 * t + 0.5 * sweep * t * t);
        const double instF = f0 + sweep * t;
        EXPECT_NEAR(p[0], c + A * std::sin(phase), 1e-9);
        EXPECT_NEAR(v[0], A * 2.0 * M_PI * instF * std::cos(phase), 1e-9);
    }
}

TEST(ServoTestCatalog, FrictionSweepLevelsAndReturn) {
    auto cfg = defaultConfig(TestKind::FrictionSweep);
    cfg.params["velocityMinMmMin"] = 600.0;   // 10 mm/s
    cfg.params["velocityMaxMmMin"] = 3000.0;  // 50 mm/s
    cfg.params["levels"] = 3.0;
    cfg.params["distanceMm"] = 20.0;
    cfg.params["settleSec"] = 0.1;
    std::string error;
    auto traj = makeServoTrajectory(cfg, error);
    ASSERT_NE(traj, nullptr) << error;

    // Walk the trajectory: velocity must hit each level (both signs) and
    // position must return to center after each level's round trip.
    std::array<double, 9> p{}, v{};
    double maxPos = -1e9, minPos = 1e9;
    bool sawPosVel = false, sawNegVel = false;
    for (int i = 0; i <= 4000; ++i) {
        traj->evaluate(double(i) / 4000.0, p, v);
        maxPos = std::max(maxPos, p[0]);
        minPos = std::min(minPos, p[0]);
        if (v[0] > 9.0) sawPosVel = true;
        if (v[0] < -9.0) sawNegVel = true;
    }
    EXPECT_TRUE(sawPosVel);
    EXPECT_TRUE(sawNegVel);
    EXPECT_NEAR(maxPos, 20.0, 1e-6);   // center=0 + distance
    EXPECT_NEAR(minPos, 0.0, 1e-6);    // returns to center each level
}

TEST(ServoTestCatalog, ReversalAlternatesAroundCenter) {
    auto cfg = defaultConfig(TestKind::Reversal);
    cfg.params["amplitudeMm"] = 8.0;
    cfg.params["velocityMmMin"] = 600.0;
    cfg.params["cycles"] = 3.0;
    cfg.params["settleSec"] = 0.05;
    std::string error;
    auto traj = makeServoTrajectory(cfg, error);
    ASSERT_NE(traj, nullptr) << error;

    std::array<double, 9> p{}, v{};
    double maxPos = -1e9, minPos = 1e9;
    for (int i = 0; i <= 4000; ++i) {
        traj->evaluate(double(i) / 4000.0, p, v);
        maxPos = std::max(maxPos, p[0]);
        minPos = std::min(minPos, p[0]);
    }
    EXPECT_NEAR(maxPos, 8.0, 1e-6);
    EXPECT_NEAR(minPos, -8.0, 1e-6);
}

TEST(ServoTestCatalog, EstimatePeaksFindsSinusoidPeak) {
    auto cfg = defaultConfig(TestKind::Sinusoid);
    cfg.params["amplitudeMm"] = 10.0;
    cfg.params["frequencyHz"] = 2.0;
    cfg.params["cycles"] = 4.0;
    std::string error;
    auto traj = makeServoTrajectory(cfg, error);
    ASSERT_NE(traj, nullptr) << error;
    const auto peaks = traj->estimatePeaks();
    const double expectedVel = 10.0 * 2.0 * M_PI * 2.0;  // A·ω
    EXPECT_NEAR(peaks.peakVelMmPerSec[0], expectedVel, expectedVel * 0.02);
    EXPECT_GT(peaks.peakAccelMmPerSec2[0], 0.0);
}
