/**
 * @file test_trajectory_clock.cpp
 * @brief Unit tests for tether::motion::TrajectoryClock.
 */

#include <gtest/gtest.h>

#include <limits>

#include "tether/motion/TrajectoryClock.hpp"

using namespace tether::motion;

TEST(TrajectoryClock, AdvancesAtOverrideOne) {
    TrajectoryClock c;
    EXPECT_DOUBLE_EQ(c.tau(), 0.0);
    EXPECT_DOUBLE_EQ(c.advance(0.001), 0.001);
    EXPECT_DOUBLE_EQ(c.advance(0.002), 0.003);
}

TEST(TrajectoryClock, SpeedOverrideScalesRate) {
    TrajectoryClock c;
    c.setOverride(0.05);
    EXPECT_DOUBLE_EQ(c.advance(0.1), 0.005);
    c.setOverride(2.0);
    EXPECT_DOUBLE_EQ(c.advance(0.1), 0.205);
}

TEST(TrajectoryClock, RejectsNegativeAndNonFiniteOverride) {
    TrajectoryClock c;
    c.setOverride(0.5);
    c.setOverride(-1.0);
    EXPECT_DOUBLE_EQ(c.override(), 0.5);
    c.setOverride(std::numeric_limits<double>::quiet_NaN());
    EXPECT_DOUBLE_EQ(c.override(), 0.5);
    c.setOverride(0.0);  // zero override is legal (full stop of τ)
    EXPECT_DOUBLE_EQ(c.override(), 0.0);
}

TEST(TrajectoryClock, FreezeHoldsTauAndAccumulatesFrozenTime) {
    TrajectoryClock c;
    c.advance(0.1);                       // tau = 0.1
    c.freeze(true);
    EXPECT_TRUE(c.frozen());
    EXPECT_DOUBLE_EQ(c.advance(0.5), 0.1); // tau held
    EXPECT_DOUBLE_EQ(c.advance(0.5), 0.1);
    EXPECT_DOUBLE_EQ(c.cumulativeFrozenSec(), 1.0);
    c.freeze(false);
    EXPECT_DOUBLE_EQ(c.advance(0.1), 0.2);
    EXPECT_DOUBLE_EQ(c.cumulativeFrozenSec(), 1.0);  // unchanged while running
}

TEST(TrajectoryClock, OverrideChangeDuringFreezeAppliesOnResume) {
    TrajectoryClock c;
    c.advance(0.1);                        // tau = 0.1
    c.freeze(true);
    c.setOverride(0.25);
    c.advance(0.2);                        // frozen — tau stays 0.1
    c.freeze(false);
    EXPECT_DOUBLE_EQ(c.advance(0.4), 0.2);  // 0.1 + 0.4*0.25
}

TEST(TrajectoryClock, ResetRestoresInitialState) {
    TrajectoryClock c;
    c.setOverride(2.0);
    c.freeze(true);
    c.advance(1.0);
    c.reset();
    EXPECT_DOUBLE_EQ(c.tau(), 0.0);
    EXPECT_DOUBLE_EQ(c.override(), 1.0);
    EXPECT_FALSE(c.frozen());
    EXPECT_DOUBLE_EQ(c.cumulativeFrozenSec(), 0.0);
}
