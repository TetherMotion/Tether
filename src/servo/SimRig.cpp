/**
 * @file SimRig.cpp — see SimRig.hpp.
 */

#include "tether/servo/SimRig.hpp"

#include <cmath>

namespace servo = tether::servo;
namespace sim402 = tether::io::machine::sim402;

namespace {

constexpr uint16_t kIdxModeOp = 0x6060;
constexpr uint16_t kIdxPosActual = 0x6064;
constexpr uint16_t kIdxVelActual = 0x606C;
constexpr uint16_t kIdxTorqueActual = 0x6077;
constexpr uint16_t kIdxPosTarget = 0x607A;
constexpr uint16_t kIdxMaxTorque = 0x6072;
constexpr uint16_t kIdxStatusword = 0x6041;
constexpr uint8_t kModeCSP = 8;

void putSdo32(std::vector<uint8_t>& out, int32_t v) {
    const uint32_t u = static_cast<uint32_t>(v);
    for (int i = 0; i < 4; ++i) out.push_back(uint8_t(u >> (i * 8)));
}

void putSdo16(std::vector<uint8_t>& out, int32_t v) {
    const uint16_t u = static_cast<uint16_t>(v & 0xFFFF);
    for (int i = 0; i < 2; ++i) out.push_back(uint8_t(u >> (i * 8)));
}

int32_t getSdo(const tether::io::machine::SdoTransferResult& r) {
    int64_t v = 0;
    for (size_t i = 0; i < r.data.size() && i < 8; ++i)
        v |= int64_t(r.data[i]) << (i * 8);
    // Sign-extend sub-32-bit values: CiA 402 torque actual (0x6077) is
    // INTEGER16 — reading it zero-extended turns negative torque into
    // ~655% and trips the stall detector's saturation check.
    const int bits = int(r.data.size()) * 8;
    if (bits > 0 && bits < 32 && (v & (int64_t(1) << (bits - 1))))
        v |= ~((int64_t(1) << bits) - 1);
    return int32_t(v);
}

} // namespace

namespace tether::servo {

SimRig::SimRig(sim402::SimulatedCiA402Drive& drive, size_t axisCount,
               std::vector<tether::motion::AxisScalingConfig> scalingCfgs)
    : drive_(drive) {
    axes_.reserve(axisCount);
    for (size_t i = 0; i < axisCount; ++i) {
        tether::motion::AxisScalingConfig cfg;
        if (i < scalingCfgs.size()) cfg = scalingCfgs[i];
        axes_.push_back({uint16_t(i + 1), tether::motion::AxisScaling(cfg)});
    }
}

std::string SimRig::axisName(size_t axis) const {
    return "axis" + std::to_string(axis);
}

const tether::motion::AxisScaling& SimRig::scaling(size_t axis) const {
    return axes_.at(axis).scaling;
}

std::optional<std::string> SimRig::reconfigureScaling(
    size_t axis, const tether::motion::AxisScalingConfig& cfg) {
    if (axis >= axes_.size()) return "axis out of range";
    auto err = tether::motion::AxisScaling::validate(cfg);
    if (err) return err;
    axes_[axis].scaling = tether::motion::AxisScaling(cfg);
    return std::nullopt;
}

sim402::Axis* SimRig::simAxis(size_t axis) {
    if (axis >= axes_.size()) return nullptr;
    return drive_.axis(axes_[axis].slave);
}

const sim402::Axis* SimRig::simAxis(size_t axis) const {
    if (axis >= axes_.size()) return nullptr;
    return drive_.axis(axes_[axis].slave);
}

void SimRig::writeSetpointCSP(size_t axis, double positionMm,
                              double velocityFeedMmPerSec) {
    if (axis >= axes_.size()) return;
    const Entry& e = axes_[axis];
    // Ensure CSP mode is selected (idempotent write).
    {
        std::vector<uint8_t> d(1, kModeCSP);
        drive_.write(e.slave, kIdxModeOp, 0, d);
    }
    std::vector<uint8_t> d;
    putSdo32(d, e.scaling.mmToCounts(positionMm));
    drive_.write(e.slave, kIdxPosTarget, 0, d);
    (void)velocityFeedMmPerSec;  // feedforward accepted for future CSV path
}

AxisFeedback SimRig::readFeedback(size_t axis) {
    AxisFeedback fb;
    if (axis >= axes_.size()) return fb;
    const Entry& e = axes_[axis];

    auto posR = drive_.read(e.slave, kIdxPosActual, 0, 4);
    auto velR = drive_.read(e.slave, kIdxVelActual, 0, 4);
    auto tqR = drive_.read(e.slave, kIdxTorqueActual, 0, 2);
    auto swR = drive_.read(e.slave, kIdxStatusword, 0, 2);

    if (posR.ok)
        fb.positionMm = e.scaling.countsToMm(getSdo(posR));
    if (velR.ok)
        fb.velocityMmPerSec = e.scaling.countsPerSecToMmPerSec(getSdo(velR));
    if (tqR.ok) {
        // Torque actual is in 0.1% units → percent = raw/10.
        fb.torquePercent = getSdo(tqR) / 10.0;
    }
    if (swR.ok) {
        fb.statuswordRaw = uint16_t(getSdo(swR) & 0xFFFF);
        // CiA 402: Operation enabled statusword pattern is 0x27 in the
        // state bits (masked with flag bits that may also be set).
        fb.enabled = (fb.statuswordRaw & 0x006F) == 0x0027;
    }
    // Faulted: error code object nonzero or drive state Fault — approximated
    // by statusword bit pattern 0x08/0x0F family when fault bits set.
    fb.faulted = (fb.statuswordRaw & 0x004F) == 0x0008;
    return fb;
}

std::optional<std::string> SimRig::applyTorqueLimit(size_t axis,
                                                    double percent) {
    if (axis >= axes_.size()) return "axis out of range";
    const Entry& e = axes_[axis];
    // CiA 402 0x6072 MaxTorque is in 0.1% units → percent*10, clamp ±1000 raw.
    int32_t raw = int32_t(std::lround(percent * 10.0));
    raw = std::max(-1000, std::min(1000, raw));
    std::vector<uint8_t> d;
    putSdo16(d, raw);
    auto r = drive_.write(e.slave, kIdxMaxTorque, 0, d);
    if (!r.ok) return r.error.empty() ? "SDO write failed" : r.error;
    return std::nullopt;
}

std::optional<double> SimRig::readTorqueLimit(size_t axis) {
    if (axis >= axes_.size()) return std::nullopt;
    const Entry& e = axes_[axis];
    auto r = drive_.read(e.slave, kIdxMaxTorque, 0, 2);
    if (!r.ok) return std::nullopt;
    return getSdo(r) / 10.0;
}

} // namespace tether::servo
