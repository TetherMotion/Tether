/**
 * @file CascadedEmulatorRig.hpp
 * @brief IServoRig adapter over CascadedServoDriveEmulator + a mechanical
 *        plant — drive-in-the-loop for the Servo Magician testbench.
 *
 * Each axis pairs the 16 kHz / 4 kHz cascaded drive emulator
 * (tether::simulation::drive) with a SingleAxisRotationalPlant
 * (tether::simulation::rotation).  The rig plays the role of the EtherCAT
 * master: CSP setpoints arrive asynchronously via applyRxPdo (command
 * hold on "loss"), encoder feedback is quantized/noised inside the
 * emulator, and the mechanical plant integrates motor torque at the
 * torque-loop rate.
 *
 * Time base: cyclic methods (writeSetpointCSP/readFeedback) advance the
 * simulation to the injected clock.  Tests inject a manual clock for
 * deterministic stepping; the default is steady_clock, which makes the
 * rig usable from the real ServoTestService tick.
 */
#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/motion/AxisScaling.hpp"
#include "tether/servo/Rig.hpp"
#include "tether/simulation/drives/CascadedServoDriveEmulator.hpp"
#include "tether/simulation/systems/rotational/SingleAxisRotationalPlant.hpp"

namespace tether::servo {

/// Per-axis configuration for CascadedEmulatorRig.
struct CascadedEmulatorAxisConfig {
    /// Drive-side cascade/torque-loop/encoder configuration.
    tether::simulation::drive::ServoDriveEmulatorConfig drive;
    /// Mechanical plant behind the motor (inertia, friction, contact).
    tether::simulation::rotation::SingleAxisRotationalPlantConfig plant;
    /// Rated motor torque [N·m]; maps torquePercent ↔ N·m.
    double ratedTorqueNm = 10.0;
};

class CascadedEmulatorRig final : public IServoRig {
public:
    /**
     * @param scalingCfgs  Per-axis mechanical scaling (defines axis count).
     * @param axisCfgs     Per-axis drive+plant configs; default-constructed
     *                     entries give the emulator/plant defaults.
     * @param nowSec       Monotonic time source [s]; cyclic calls advance
     *                     the sim to this time.  Defaults to steady_clock.
     */
    CascadedEmulatorRig(std::vector<tether::motion::AxisScalingConfig> scalingCfgs,
                        std::vector<CascadedEmulatorAxisConfig> axisCfgs = {},
                        std::function<double()> nowSec = {});
    ~CascadedEmulatorRig() override;

    size_t axisCount() const override { return axisCount_; }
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

    /// Advance all axes to `nowSec` (no-op when called repeatedly with the
    /// same or an earlier timestamp).  Public so tests can step the rig
    /// independently of the cyclic calls.
    void advanceTo(double nowSec);

    /// Direct access for test instrumentation (encoder quantization checks,
    /// disturbance injection via the plant, torque telemetry).  nullptr
    /// when out of range.
    tether::simulation::drive::CascadedServoDriveEmulator* drive(size_t axis);
    tether::simulation::rotation::SingleAxisRotationalPlant* plant(size_t axis);
    const tether::simulation::drive::CascadedServoDriveEmulator* drive(size_t axis) const;
    const tether::simulation::rotation::SingleAxisRotationalPlant* plant(size_t axis) const;

private:
    struct Axis;
    std::vector<Axis> axes_;
    size_t axisCount_ = 0;
    std::function<double()> nowSec_;
    double lastNowSec_ = -1.0;
};

} // namespace tether::servo
