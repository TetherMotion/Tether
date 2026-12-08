/**
 * @file StallDetector.hpp
 * @brief Per-axis stall detection for torque-limited motion.
 *
 * Detects the condition "the drive is applying (near-)maximum torque but
 * the axis is not moving" — the situation where a trajectory clock must
 * freeze instead of letting the position target run away from a stalled
 * axis. The detector is policy-free: it reports saturation/stall state;
 * freeze/resume/abort decisions belong to the caller.
 */

#pragma once

#include "tether/motion/AxisScaling.hpp"

namespace tether::motion {

/** Per-tick inputs for stall detection. */
struct StallInputs {
    double lagMm = 0.0;                     ///< target − actual position [mm]
    double actualVelMmPerSec = 0.0;         ///< actual velocity [mm/s]
    double torquePercent = 0.0;             ///< torque actual, signed [% rated]
    double appliedTorqueLimitPercent = 100.0; ///< torque limit currently applied to this axis [%]
};

/** Stall state produced by StallDetector::update. */
struct StallState {
    bool saturated = false;          ///< |torque| >= stallTorqueFraction × applied limit
    bool stalled = false;            ///< saturated AND |v| < eps sustained AND |lag| significant
    double stalledSinceSec = 0.0;    ///< wall time since the current stall began [s]
    double cumulativeStallSec = 0.0; ///< total stalled time across all episodes [s]
};

class StallDetector {
public:
    /**
     * @param limits Axis limits supplying the stall tuning parameters.
     */
    explicit StallDetector(const AxisLimits& limits);

    /**
     * @brief Feed one control tick.
     * @param dtSeconds Interval since the previous update [s].
     * @param inputs    Current lag/velocity/torque/limit values.
     * @return The updated stall state.
     */
    StallState update(double dtSeconds, const StallInputs& inputs);

    /** @brief Clear all state (between runs). */
    void reset();

    const StallState& state() const { return state_; }

private:
    AxisLimits limits_;
    StallState state_;
    double lowVelSec_ = 0.0;        ///< accumulated time below velocity epsilon while saturated
    double freezeEntryLagMm_ = 0.0; ///< |lag| captured when the stall began (recovery reference)
};

} // namespace tether::motion
