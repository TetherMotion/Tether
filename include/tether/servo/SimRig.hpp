/**
 * @file SimRig.hpp
 * @brief IServoRig adapter over the simulated CiA 402 drive fleet.
 *
 * Maps servo axis i to sim402 slave index i+1. Setpoints go to 0x607A
 * (CSP mode); feedback reads 0x6064/0x606C/0x6077 converted through the
 * per-axis AxisScaling. Torque limits use 0x6072 (MaxTorque, CiA 402
 * 0.1% units → percent = raw/10).
 */
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/io/SimulatedCiA402Drive.hpp"
#include "tether/servo/Rig.hpp"

namespace tether::servo {

class SimRig final : public IServoRig {
public:
    /**
     * @param drive        Simulated drive fleet (must outlive the rig).
     * @param axisCount    Number of servo axes (= sim slaves 1..axisCount).
     * @param scalingCfgs  Per-axis mechanical scaling; default-constructed
     *                     entries mean "1 count == 1 mm" is NOT assumed —
     *                     callers should pass real configs (countsPerMm).
     */
    SimRig(tether::io::machine::sim402::SimulatedCiA402Drive& drive,
           size_t axisCount,
           std::vector<tether::motion::AxisScalingConfig> scalingCfgs = {});

    size_t axisCount() const override { return axes_.size(); }
    std::string axisName(size_t axis) const override;
    const tether::motion::AxisScaling& scaling(size_t axis) const override;
    std::optional<std::string> reconfigureScaling(
        size_t axis, const tether::motion::AxisScalingConfig& cfg) override;

    void writeSetpointCSP(size_t axis, double positionMm,
                          double velocityFeedMmPerSec) override;
    AxisFeedback readFeedback(size_t axis) override;
    std::optional<std::string> applyTorqueLimit(size_t axis,
                                                double percent) override;
    std::optional<double> readTorqueLimit(size_t axis) override;

    /// Direct access to the simulated axis for test configuration
    /// (servoDynamics, friction, gains, clock). nullptr when out of range.
    tether::io::machine::sim402::Axis* simAxis(size_t axis);
    const tether::io::machine::sim402::Axis* simAxis(size_t axis) const;

private:
    struct Entry {
        uint16_t slave;
        tether::motion::AxisScaling scaling;
    };
    tether::io::machine::sim402::SimulatedCiA402Drive& drive_;
    std::vector<Entry> axes_;
};

} // namespace tether::servo
