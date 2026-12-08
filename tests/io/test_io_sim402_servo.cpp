/**
 * @file test_io_sim402_servo.cpp
 * @brief Servo-dynamics mode of SimulatedCiA402Drive (Servo Magician M1).
 *
 * Verifies that opt-in CSP servo dynamics (PD loop + torque saturation +
 * Coulomb friction) produce lag, torque readings and stall behaviour, while
 * the default legacy instant-jump CSP is unchanged. Also covers the 0x6072
 * max-torque object.
 */

#include "tether/io/SimulatedCiA402Drive.hpp"

#include <gtest/gtest.h>

namespace tether::io::machine::sim402 {
namespace {

constexpr uint16_t kSlave = 1;

/// Enable Operation + CSP mode directly on the simulated axis.
void enableCsp(SimulatedCiA402Drive& drive, Axis& a) {
    a.controlword = kCwEnableVoltage | kCwQuickStop | kCwSwitchOn | kCwEnableOp;
    a.modeOp = kModeCSP;
    a.state = kOpEnabled;
}

TEST(Sim402Servo, LegacyCspStillTeleports) {
    SimulatedCiA402Drive drive;
    Axis& a = drive.configure(kSlave);
    a.unitsPerRev = 1000;
    enableCsp(drive, a);  // servoDynamics stays false
    a.targetPos = 50000;

    drive.advanceTo(0);  // prime the sim clock (first advance only starts it)
    drive.advanceTo(1'000'000);
    EXPECT_DOUBLE_EQ(a.pos, 50000.0);
    EXPECT_DOUBLE_EQ(a.vel, 0.0);
    EXPECT_TRUE(a.targetReached);
}

TEST(Sim402Servo, CspServoTracksWithLagAndTorque) {
    SimulatedCiA402Drive drive;
    Axis& a = drive.configure(kSlave);
    a.servoDynamics = true;
    a.maxVelocity = 100000;
    enableCsp(drive, a);
    a.targetPos = 50000;
    drive.advanceTo(0);  // prime the sim clock

    // Mid-move snapshot: position must lag the target and torque be nonzero.
    drive.advanceTo(50'000);  // 50 ms
    EXPECT_LT(a.pos, 50000.0);
    EXPECT_GT(a.pos, 0.0);
    EXPECT_NE(a.torque, 0.0);

    // Settles onto the target.
    drive.advanceTo(5'000'000);  // +5 s
    EXPECT_NEAR(a.pos, 50000.0, 1.0);
    EXPECT_NEAR(a.vel, 0.0, 1e-3);
    EXPECT_TRUE(a.targetReached);
    EXPECT_NEAR(a.torque, 0.0, 1.0);
}

TEST(Sim402Servo, StallsAgainstPositionLimitWithSaturatedTorque) {
    SimulatedCiA402Drive drive;
    Axis& a = drive.configure(kSlave);
    a.servoDynamics = true;
    a.posMax = 20000;
    a.pos = 19999.0;  // already at the wall
    enableCsp(drive, a);
    a.targetPos = 200000;  // unreachable: far beyond posMax (saturates torque)
    drive.advanceTo(0);  // prime the sim clock

    drive.advanceTo(1'000'000);

    // Pinned at the limit, velocity ~0, torque saturated at the ceiling.
    EXPECT_DOUBLE_EQ(a.pos, 20000.0);
    EXPECT_NEAR(a.vel, 0.0, 1e-6);
    EXPECT_NEAR(std::abs(a.torque), double(a.maxTorque), 1e-6);
    EXPECT_FALSE(a.targetReached);
}

TEST(Sim402Servo, InsufficientTorqueNeverMoves) {
    SimulatedCiA402Drive drive;
    Axis& a = drive.configure(kSlave);
    a.servoDynamics = true;
    a.maxTorque = 100;          // very low ceiling
    a.servoFriction = 500.0;    // friction above the ceiling
    enableCsp(drive, a);
    a.targetPos = 50000;
    drive.advanceTo(0);  // prime the sim clock

    drive.advanceTo(2'000'000);

    EXPECT_DOUBLE_EQ(a.pos, 0.0);
    EXPECT_DOUBLE_EQ(a.vel, 0.0);
    EXPECT_NEAR(std::abs(a.torque), 100.0, 1e-6);  // saturated at ceiling
    EXPECT_FALSE(a.targetReached);
}

TEST(Sim402Servo, MaxTorqueObjectRoundTrips) {
    SimulatedCiA402Drive drive;
    drive.configure(kSlave);

    std::vector<uint8_t> data(4);
    // write 0x6072 = 750 (little-endian)
    for (int i = 0; i < 4; ++i) data[i] = uint8_t(750 >> (i * 8));
    auto w = drive.write(kSlave, kIdxMaxTorque, 0, data);
    ASSERT_TRUE(w.ok) << w.error;

    auto r = drive.read(kSlave, kIdxMaxTorque, 0, 2);
    ASSERT_TRUE(r.ok) << r.error;
    ASSERT_EQ(r.data.size(), 2u);
    EXPECT_EQ(r.data[0] | (r.data[1] << 8), 750);

    // listed in the object dictionary
    bool found = false;
    for (const auto& o : drive.listObjects(kSlave))
        if (o.index == kIdxMaxTorque) found = true;
    EXPECT_TRUE(found);
}

} // namespace
} // namespace tether::io::machine::sim402
