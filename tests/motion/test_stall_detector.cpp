/**
 * @file test_stall_detector.cpp
 * @brief Unit tests for tether::motion::StallDetector.
 */

#include <gtest/gtest.h>

#include "tether/motion/StallDetector.hpp"

using namespace tether::motion;

namespace {
AxisLimits testLimits() {
    AxisLimits l;
    l.stallTorqueFraction = 0.9;
    l.stallVelocityEpsMmPerSec = 0.5;
    l.stallPauseAfterMs = 100.0;
    l.stallAbortAfterMs = 5000.0;
    return l;
}
StallInputs saturatedStalled(double lagMm = 2.0) {
    StallInputs in;
    in.lagMm = lagMm;
    in.actualVelMmPerSec = 0.0;
    in.torquePercent = 95.0;               // above 0.9 × 100 % limit
    in.appliedTorqueLimitPercent = 100.0;
    return in;
}
} // namespace

TEST(StallDetector, NotStalledWhenTorqueBelowSaturation) {
    StallDetector d(testLimits());
    auto in = saturatedStalled();
    in.torquePercent = 50.0;               // below saturation threshold
    for (int i = 0; i < 100; ++i)
        EXPECT_FALSE(d.update(0.001, in).stalled);
}

TEST(StallDetector, NotStalledWhenMoving) {
    StallDetector d(testLimits());
    auto in = saturatedStalled();
    in.actualVelMmPerSec = 10.0;            // moving despite saturation
    for (int i = 0; i < 200; ++i) {
        auto s = d.update(0.001, in);
        EXPECT_FALSE(s.stalled);
        EXPECT_TRUE(s.saturated);
    }
}

TEST(StallDetector, StallRequiresSustainedLowVelocity) {
    StallDetector d(testLimits());
    auto in = saturatedStalled();
    // Single tick below eps must not trigger.
    auto s1 = d.update(0.001, in);
    EXPECT_FALSE(s1.stalled);
    // 100 ms of continuous stall → stalled.
    for (int i = 0; i < 100; ++i) s1 = d.update(0.001, in);
    EXPECT_TRUE(s1.stalled);
    EXPECT_GT(s1.stalledSinceSec, 0.0);
}

TEST(StallDetector, FlickerDoesNotAccumulate) {
    StallDetector d(testLimits());
    auto in = saturatedStalled();
    // Alternate saturated-stall / moving ticks: lowVelSec resets on moving.
    for (int i = 0; i < 50; ++i) {
        d.update(0.001, in);
        in.actualVelMmPerSec = 5.0;
        d.update(0.001, in);
        in.actualVelMmPerSec = 0.0;
    }
    EXPECT_FALSE(d.update(0.001, in).stalled);
}

TEST(StallDetector, SmallLagDoesNotCount) {
    StallDetector d(testLimits());
    // minSignificantLag = 4 × 0.5 × 0.1 = 0.2 mm; lag 0.05 mm must not stall.
    auto in = saturatedStalled(0.05);
    for (int i = 0; i < 300; ++i) {
        auto s = d.update(0.001, in);
        EXPECT_FALSE(s.stalled);
    }
}

TEST(StallDetector, RecoveryClearsStallAndKeepsCumulative) {
    StallDetector d(testLimits());
    auto in = saturatedStalled();
    StallState s;
    for (int i = 0; i < 200; ++i) s = d.update(0.001, in);
    EXPECT_TRUE(s.stalled);
    const double cumulativeAtStall = s.cumulativeStallSec;
    EXPECT_GT(cumulativeAtStall, 0.09);

    // Axis catches up: velocity above eps while lag shrinks.
    in.actualVelMmPerSec = 5.0;
    in.lagMm = 0.1;
    in.torquePercent = 30.0;               // torque released
    s = d.update(0.001, in);
    EXPECT_FALSE(s.stalled);
    EXPECT_EQ(s.cumulativeStallSec, cumulativeAtStall);
}

TEST(StallDetector, CumulativeStallAccumulatesAcrossEpisodes) {
    StallDetector d(testLimits());
    auto in = saturatedStalled();
    StallState s;
    // 300 ms: ~100 ms detection window + ~200 ms counted while stalled.
    for (int i = 0; i < 300; ++i) s = d.update(0.001, in);
    const double first = s.cumulativeStallSec;
    EXPECT_GT(first, 0.14);
    // recover
    in.torquePercent = 0.0;
    for (int i = 0; i < 10; ++i) s = d.update(0.001, in);
    EXPECT_FALSE(s.stalled);
    // stall again
    in.torquePercent = 95.0;
    for (int i = 0; i < 300; ++i) s = d.update(0.001, in);
    EXPECT_TRUE(s.stalled);
    EXPECT_GT(s.cumulativeStallSec, first + 0.14);
}

TEST(StallDetector, AppliedTorqueLimitScalesSaturation) {
    StallDetector d(testLimits());
    auto in = saturatedStalled();
    in.torquePercent = 50.0;
    in.appliedTorqueLimitPercent = 50.0;    // 50% of 50% = 45% threshold → saturated
    // Need 0.9 × 50 = 45; torque 50 ≥ 45 → saturated.
    bool sawSaturated = false;
    for (int i = 0; i < 50; ++i) sawSaturated |= d.update(0.001, in).saturated;
    EXPECT_TRUE(sawSaturated);
}
