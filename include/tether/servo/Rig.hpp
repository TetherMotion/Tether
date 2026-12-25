/**
 * @file Rig.hpp
 * @brief Servo rig abstraction — the only path between the executor and
 *        physical/simulated drives (ServoMagigianPlan.md §2.6).
 *
 * All cyclic-context methods are non-blocking and safe to call from the
 * executor's tick(); torque-limit methods may block and are invoked from
 * the IO thread via the executor control surface.
 */
#pragma once

#include <cstddef>
#include <optional>
#include <string>

#include "tether/motion/AxisScaling.hpp"

namespace tether::servo {

/// Per-axis feedback snapshot (machine units).
struct AxisFeedback {
    double positionMm = 0.0;
    double velocityMmPerSec = 0.0;
    double torquePercent = 0.0;   ///< signed, % of rated torque
    bool enabled = false;         ///< OP-enabled / operation enabled
    bool faulted = false;
    uint16_t statuswordRaw = 0;
};

class IServoRig {
public:
    virtual ~IServoRig() = default;

    virtual size_t axisCount() const = 0;
    virtual std::string axisName(size_t axis) const = 0;
    virtual const tether::motion::AxisScaling& scaling(size_t axis) const = 0;
    virtual std::optional<std::string> reconfigureScaling(
        size_t axis, const tether::motion::AxisScalingConfig& cfg) = 0;

    // ---- cyclic context: non-blocking ----
    /// Write a CSP setpoint (position + velocity feedforward) in mm.
    virtual void writeSetpointCSP(size_t axis, double positionMm,
                                  double velocityFeedMmPerSec) = 0;
    /// Read position/velocity/torque feedback in mm / mm/s / %.
    virtual AxisFeedback readFeedback(size_t axis) = 0;

    // ---- torque limits: may block; called from IO thread ----
    virtual std::optional<std::string> applyTorqueLimit(size_t axis,
                                                        double percent) = 0;
    virtual std::optional<double> readTorqueLimit(size_t axis) = 0;
};

} // namespace tether::servo
