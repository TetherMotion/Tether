/**
 * @file CascadedEmulatorRig.cpp
 * @brief IServoRig over CascadedServoDriveEmulator + SingleAxisRotationalPlant.
 */

#include "tether/servo/CascadedEmulatorRig.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace tether::servo {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;

double defaultNowSec() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

} // namespace

struct CascadedEmulatorRig::Axis {
    tether::motion::AxisScaling scaling;
    tether::simulation::drive::CascadedServoDriveEmulator drive;
    tether::simulation::rotation::SingleAxisRotationalPlant plant;
    double ratedTorqueNm = 10.0;
    double torqueLimitFrac = 1.0;  ///< applied via applyTorqueLimit, %

    /// Motor rad per machine mm (encoder side, before direction flip).
    double radPerMm() const {
        const auto& c = scaling.config();
        // countsPerMm = countsPerRev * gearRatio / mmPerRev
        // motor rad/mm   = 2*pi * gearRatio / mmPerRev
        //                = 2*pi * countsPerMm / countsPerRev
        return kTwoPi * scaling.countsPerMm() / c.countsPerRevolution;
    }
};

CascadedEmulatorRig::CascadedEmulatorRig(
    std::vector<tether::motion::AxisScalingConfig> scalingCfgs,
    std::vector<CascadedEmulatorAxisConfig> axisCfgs,
    std::function<double()> nowSec)
    : axisCount_(scalingCfgs.size()),
      nowSec_(nowSec ? std::move(nowSec)
                     : std::function<double()>(defaultNowSec)) {
    axes_.reserve(scalingCfgs.size());
    for (size_t i = 0; i < scalingCfgs.size(); ++i) {
        Axis a;
        a.scaling = tether::motion::AxisScaling(scalingCfgs[i]);
        if (i < axisCfgs.size()) {
            a.drive = tether::simulation::drive::CascadedServoDriveEmulator(
                axisCfgs[i].drive);
            a.plant = tether::simulation::rotation::SingleAxisRotationalPlant(
                axisCfgs[i].plant);
            a.ratedTorqueNm = axisCfgs[i].ratedTorqueNm;
        } else {
            a.drive = tether::simulation::drive::CascadedServoDriveEmulator();
            a.plant = tether::simulation::rotation::SingleAxisRotationalPlant();
        }
        a.drive.reset(0.0);
        a.plant.reset(0.0, 0.0);
        axes_.push_back(std::move(a));
    }
}

CascadedEmulatorRig::~CascadedEmulatorRig() = default;

std::string CascadedEmulatorRig::axisName(size_t axis) const {
    return "axis" + std::to_string(axis);
}

const tether::motion::AxisScaling& CascadedEmulatorRig::scaling(size_t axis) const {
    return axes_.at(axis).scaling;
}

std::optional<std::string> CascadedEmulatorRig::reconfigureScaling(
    size_t axis, const tether::motion::AxisScalingConfig& cfg) {
    if (auto err = tether::motion::AxisScaling::validate(cfg))
        return err;
    axes_.at(axis).scaling = tether::motion::AxisScaling(cfg);
    return std::nullopt;
}

void CascadedEmulatorRig::advanceTo(double nowSec) {
    if (axes_.empty())
        return;
    if (lastNowSec_ < 0.0) {
        lastNowSec_ = nowSec;
        return;
    }
    double dt = nowSec - lastNowSec_;
    if (dt <= 0.0)
        return;
    // Clamp pathological gaps (debugger pause, sparse poll) to keep the
    // torque-loop integration stable; the clamp is logged nowhere because
    // the rig is a testbench, not a safety function.
    dt = std::min(dt, 0.25);
    lastNowSec_ = nowSec;

    const double h = 1.0 / axes_.front().drive.config().torqueLoop.sampleHz;
    unsigned steps = static_cast<unsigned>(std::ceil(dt / h));
    for (unsigned s = 0; s < steps; ++s) {
        for (auto& a : axes_) {
            const double torque =
                a.drive.stepTorqueTick(a.plant.encoderPosition());
            a.plant.step(torque, h);
        }
    }
}

void CascadedEmulatorRig::writeSetpointCSP(size_t axis, double positionMm,
                                        double velocityFeedMmPerSec) {
    advanceTo(nowSec_());
    auto& a = axes_.at(axis);
    const int dir = a.scaling.config().direction >= 0 ? 1 : -1;
    const double radPerMm = a.radPerMm();
    tether::simulation::drive::ServoDriveCommand rx;
    rx.mode = tether::simulation::drive::ServoDriveOperationMode::Position;
    rx.targetPosition = dir * positionMm * radPerMm;
    rx.velocityOffset = dir * velocityFeedMmPerSec * radPerMm;
    rx.maxTorque = a.ratedTorqueNm * a.torqueLimitFrac;
    a.drive.applyRxPdo(rx);
}

AxisFeedback CascadedEmulatorRig::readFeedback(size_t axis) {
    advanceTo(nowSec_());
    auto& a = axes_.at(axis);
    const auto& tx = a.drive.txPdo();
    const int dir = a.scaling.config().direction >= 0 ? 1 : -1;
    const double radPerMm = a.radPerMm();
    AxisFeedback fb;
    fb.positionMm = dir * tx.positionActual / radPerMm;
    fb.velocityMmPerSec = dir * tx.velocityActual / radPerMm;
    fb.torquePercent =
        dir * 100.0 * tx.torqueActual / std::max(1e-9, a.ratedTorqueNm);
    fb.enabled = true;
    // No CiA 402 statusword emulation: fault injection is exercised via
    // the drive telemetry (internalLimitActive / followingError), which
    // tests reach through drive(axis)->txPdo().
    fb.faulted = false;
    fb.statuswordRaw = 0;
    return fb;
}

std::optional<std::string> CascadedEmulatorRig::applyTorqueLimit(
    size_t axis, double percent) {
    if (!(percent >= 0.0) || !std::isfinite(percent))
        return "torque limit must be a finite nonnegative percent";
    axes_.at(axis).torqueLimitFrac = std::min(percent, 100.0) / 100.0;
    return std::nullopt;
}

std::optional<double> CascadedEmulatorRig::readTorqueLimit(size_t axis) {
    return 100.0 * axes_.at(axis).torqueLimitFrac;
}

tether::simulation::drive::CascadedServoDriveEmulator*
CascadedEmulatorRig::drive(size_t axis) {
    return axis < axes_.size() ? &axes_[axis].drive : nullptr;
}

tether::simulation::rotation::SingleAxisRotationalPlant*
CascadedEmulatorRig::plant(size_t axis) {
    return axis < axes_.size() ? &axes_[axis].plant : nullptr;
}

const tether::simulation::drive::CascadedServoDriveEmulator*
CascadedEmulatorRig::drive(size_t axis) const {
    return axis < axes_.size() ? &axes_[axis].drive : nullptr;
}

const tether::simulation::rotation::SingleAxisRotationalPlant*
CascadedEmulatorRig::plant(size_t axis) const {
    return axis < axes_.size() ? &axes_[axis].plant : nullptr;
}

} // namespace tether::servo
