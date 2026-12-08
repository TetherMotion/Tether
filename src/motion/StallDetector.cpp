/**
 * @file StallDetector.cpp
 * @brief Implementation of StallDetector.
 */

#include "tether/motion/StallDetector.hpp"

#include <cmath>

namespace tether::motion {

StallDetector::StallDetector(const AxisLimits& limits)
    : limits_(limits) {}

void StallDetector::reset() {
    state_ = {};
    lowVelSec_ = 0.0;
    freezeEntryLagMm_ = 0.0;
}

StallState StallDetector::update(double dtSeconds, const StallInputs& inputs) {
    if (dtSeconds < 0.0) dtSeconds = 0.0;

    const double absTorque = std::abs(inputs.torquePercent);
    const double satThreshold =
        limits_.stallTorqueFraction * std::abs(inputs.appliedTorqueLimitPercent);
    state_.saturated = absTorque >= satThreshold && satThreshold > 0.0;

    const double absVel = std::abs(inputs.actualVelMmPerSec);
    const double absLag = std::abs(inputs.lagMm);

    if (state_.saturated && absVel < limits_.stallVelocityEpsMmPerSec) {
        lowVelSec_ += dtSeconds;
    } else {
        lowVelSec_ = 0.0;
    }

    // Minimum lag to count as "not moving": an axis parked at target with
    // residual torque must not register as stalled. 4 × eps × pause window
    // is the distance a healthy axis would cover in one pause window.
    const double minSignificantLagMm =
        4.0 * limits_.stallVelocityEpsMmPerSec * limits_.stallPauseAfterMs / 1000.0;

    const bool stallCondition =
        state_.saturated && lowVelSec_ >= limits_.stallPauseAfterMs / 1000.0 &&
        absLag >= minSignificantLagMm;

    if (stallCondition && !state_.stalled) {
        // Stall begins.
        state_.stalled = true;
        state_.stalledSinceSec = 0.0;
        freezeEntryLagMm_ = absLag;
    } else if (!stallCondition && state_.stalled) {
        // Recovery: axis moved again (velocity above eps while lag shrinks or
        // stays below 2× the freeze-entry lag) or torque dropped below
        // saturation. Either way the stall episode ends.
        state_.stalled = false;
        state_.stalledSinceSec = 0.0;
        lowVelSec_ = 0.0;
    }

    if (state_.stalled) {
        state_.stalledSinceSec += dtSeconds;
        state_.cumulativeStallSec += dtSeconds;
    }

    return state_;
}

} // namespace tether::motion
