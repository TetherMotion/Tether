/**
 * @file test_axis_scaling.cpp
 * @brief Unit tests for tether::motion::AxisScaling and MachineEnvelope.
 */

#include <gtest/gtest.h>

#include "tether/motion/AxisScaling.hpp"

using namespace tether::motion;

TEST(AxisScaling, RoundTripCountsToMm) {
    AxisScalingConfig cfg;
    cfg.mmPerRevolution = 5.0;
    cfg.countsPerRevolution = 10000.0;
    cfg.gearRatio = 2.0;
    cfg.direction = +1;
    AxisScaling s(cfg);
    EXPECT_DOUBLE_EQ(s.countsPerMm(), 4000.0);

    for (double mm : {-250.0, -10.0, -0.001, 0.0, 0.001, 10.0, 250.0}) {
        const int32_t counts = s.mmToCounts(mm);
        EXPECT_NEAR(s.countsToMm(counts), mm, 1.0 / 4000.0 + 1e-9)
            << "mm=" << mm << " counts=" << counts;
    }
}

TEST(AxisScaling, DirectionFlipsSign) {
    AxisScalingConfig fwd, rev;
    fwd.direction = +1;
    rev.direction = -1;
    const AxisScaling a(fwd), b(rev);
    EXPECT_EQ(a.mmToCounts(10.0), -b.mmToCounts(10.0));
    EXPECT_DOUBLE_EQ(a.countsToMm(100), -b.countsToMm(100));
    EXPECT_DOUBLE_EQ(a.countsToMm(100), 100.0 / a.countsPerMm());
}

TEST(AxisScaling, TorqueConversion) {
    AxisScaling s;
    EXPECT_EQ(s.percentTorqueToRaw(100.0), 1000);
    EXPECT_EQ(s.percentTorqueToRaw(-50.0), -500);
    EXPECT_EQ(s.percentTorqueToRaw(150.0), 1000);   // clamped
    EXPECT_DOUBLE_EQ(s.rawTorqueToPercent(250), 25.0);
}

TEST(AxisScaling, ValidationRejectsBadConfig) {
    AxisScalingConfig cfg;
    EXPECT_FALSE(AxisScaling::validate(cfg).has_value());
    cfg.mmPerRevolution = 0.0;
    EXPECT_TRUE(AxisScaling::validate(cfg).has_value());
    cfg = {};
    cfg.direction = 0;
    EXPECT_TRUE(AxisScaling::validate(cfg).has_value());
    cfg.direction = -1;
    EXPECT_FALSE(AxisScaling::validate(cfg).has_value());
}

TEST(MachineEnvelope, ValidatesAxisCount) {
    MachineEnvelope env;
    env.scaling.assign(2, AxisScalingConfig{});
    env.limits.assign(2, AxisLimits{});
    EXPECT_FALSE(env.validate(2).has_value());
    EXPECT_TRUE(env.validate(1).has_value());   // count mismatch
    EXPECT_TRUE(env.validate(4).has_value());   // unsupported
}

TEST(MachineEnvelope, RejectsNonsenseLimits) {
    MachineEnvelope env;
    env.scaling.assign(1, AxisScalingConfig{});
    env.limits.assign(1, AxisLimits{});
    env.limits[0].minPositionMm = 10.0;
    env.limits[0].maxPositionMm = 10.0;
    EXPECT_TRUE(env.validate(1).has_value());
    env.limits[0] = AxisLimits{};
    env.limits[0].maxTorquePercent = 0.0;
    EXPECT_TRUE(env.validate(1).has_value());
    env.limits[0] = AxisLimits{};
    env.limits[0].stallAbortAfterMs = 50.0;
    env.limits[0].stallPauseAfterMs = 100.0;
    EXPECT_TRUE(env.validate(1).has_value());
}

TEST(MachineEnvelope, PositionInsideLimits) {
    MachineEnvelope env;
    env.scaling.assign(2, AxisScalingConfig{});
    env.limits.assign(2, AxisLimits{});
    env.limits[0].minPositionMm = -100.0;
    env.limits[0].maxPositionMm = 100.0;
    env.limits[1].minPositionMm = -50.0;
    env.limits[1].maxPositionMm = 50.0;
    double inside[2] = {0.0, 10.0};
    double outside[2] = {0.0, 60.0};
    double boundary[2] = {100.0, -50.0};
    EXPECT_TRUE(env.positionInsideLimits(inside, 2));
    EXPECT_TRUE(env.positionInsideLimits(boundary, 2));  // inclusive
    EXPECT_FALSE(env.positionInsideLimits(outside, 2));
}
