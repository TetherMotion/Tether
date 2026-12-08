/**
 * @file DS402Rig.cpp — see DS402Rig.hpp.
 */

#include "tether/servo/DS402Rig.hpp"

#include "tether/ethercat/CoEManager.hpp"
#include "tether/profiles/cia402/CiA402Drive.hpp"
#include "tether/profiles/cia402/CiA402StateUtils.hpp"
#include "tether/profiles/cia402/DS402Master.hpp"

#include <cmath>

namespace servo = tether::servo;

namespace {

constexpr uint16_t kIdxPosActual = 0x6064;
constexpr uint16_t kIdxVelActual = 0x606C;
constexpr uint16_t kIdxMaxTorque = 0x6072;
constexpr uint16_t kIdxTorqueActual = 0x6077;
constexpr uint16_t kIdxPosTarget = 0x607A;
constexpr int8_t kModeCSP = 8;  // CiA402::OperatingMode::CyclicSyncPosition

/// Sign-extend a little-endian SDO payload of `size` bytes (≤4) to int32.
int32_t sdoCounts(const uint8_t* data, size_t size) {
    int64_t v = 0;
    for (size_t i = 0; i < size && i < 4; ++i)
        v |= int64_t(data[i]) << (i * 8);
    const int bits = int(size) * 8;
    if (bits > 0 && bits < 32 && (v & (int64_t(1) << (bits - 1))))
        v |= ~((int64_t(1) << bits) - 1);
    return int32_t(v);
}

} // namespace

namespace tether::servo {

DS402Rig::DS402Rig(EtherCAT::DS402Master& master,
                   std::vector<DS402AxisConfig> axes)
    : master_(master) {
    axes_.reserve(axes.size());
    for (auto& cfg : axes) {
        Entry e;
        e.cfg = std::move(cfg);
        e.scaling = tether::motion::AxisScaling(e.cfg.scaling);
        axes_.push_back(std::move(e));
    }
}

std::string DS402Rig::axisName(size_t axis) const {
    if (axis < axes_.size() && !axes_[axis].cfg.name.empty())
        return axes_[axis].cfg.name;
    return "axis" + std::to_string(axis);
}

const tether::motion::AxisScaling& DS402Rig::scaling(size_t axis) const {
    return axes_.at(axis).scaling;
}

std::optional<std::string> DS402Rig::reconfigureScaling(
    size_t axis, const tether::motion::AxisScalingConfig& cfg) {
    if (axis >= axes_.size()) return "axis out of range";
    auto err = tether::motion::AxisScaling::validate(cfg);
    if (err) return err;
    axes_[axis].scaling = tether::motion::AxisScaling(cfg);
    axes_[axis].cfg.scaling = cfg;
    return std::nullopt;
}

EtherCAT::CiA402Drive* DS402Rig::driveFor(size_t axis) {
    if (axis >= axes_.size()) return nullptr;
    return master_.driveBySlaveIndex(axes_[axis].cfg.slaveIndex);
}

EtherCAT::CiA402Drive* DS402Rig::drive(size_t axis) { return driveFor(axis); }

std::optional<std::string> DS402Rig::ensureCspMode(size_t axis) {
    if (axis >= axes_.size()) return "axis out of range";
    auto* d = driveFor(axis);
    if (!d)
        return "drive not configured for slave " +
               std::to_string(axes_[axis].cfg.slaveIndex);
    if (axes_[axis].cspModeSent) return std::nullopt;
    // setOperatingMode uses the PDO offset when configured, else SDO —
    // either way it is a one-shot per axis, not per tick. Callers that
    // suspect an external mode change should reset via reconfigure or
    // restart the rig; getOperatingMode() itself costs an SDO read.
    if (!d->setModeCSP()) return "failed to set CSP operating mode";
    axes_[axis].cspModeSent = true;
    return std::nullopt;
}

void DS402Rig::writeSetpointCSP(size_t axis, double positionMm,
                                double velocityFeedMmPerSec) {
    if (axis >= axes_.size()) return;
    auto* d = driveFor(axis);
    if (!d) return;
    if (auto err = ensureCspMode(axis)) return;  // mode failure → no setpoint

    const int32_t posCounts = axes_[axis].scaling.mmToCounts(positionMm);
    const int32_t velCounts =
        axes_[axis].scaling.mmPerSecToCountsPerSec(velocityFeedMmPerSec);

    if (axes_[axis].cfg.writePdoSetpoint &&
        axes_[axis].cfg.writePdoSetpoint(*d, posCounts, velCounts)) {
        return;  // PDO fast path accepted the setpoint
    }

    // SDO fallback — blocking mailbox transaction per call. Only viable at
    // low tick rates; see header docs.
    auto& sdo = master_.ethercatMaster().sdoManager(axes_[axis].cfg.slaveIndex);
    const EtherCAT::CoE::CoETransactionOptions opts{.timeout_ms = sdoTimeoutMs_};
    (void)sdo.writeI32(kIdxPosTarget, 0, posCounts, opts);
}

AxisFeedback DS402Rig::readFeedback(size_t axis) {
    AxisFeedback fb;
    if (axis >= axes_.size()) return fb;
    Entry& e = axes_[axis];
    auto* d = driveFor(axis);
    if (!d) return fb;

    // Statusword: PDO fast path inside getStatusword() when registered+OP,
    // SDO otherwise.
    fb.statuswordRaw = d->getStatusword();
    const auto state = EtherCAT::decodeDriveState(fb.statuswordRaw);
    fb.enabled = state == EtherCAT::DriveState::OperationEnabled;
    fb.faulted = state == EtherCAT::DriveState::Fault ||
                 state == EtherCAT::DriveState::FaultReactionActive;

    // Position/velocity/torque: PDO callback fast path, else SDO.
    DS402PdoFeedback pdo;
    if (e.cfg.readPdoFeedback) e.cfg.readPdoFeedback(*d, pdo);
    if (pdo.valid) {
        fb.positionMm = e.scaling.countsToMm(pdo.positionCounts);
        fb.velocityMmPerSec =
            e.scaling.countsPerSecToMmPerSec(pdo.velocityCountsPerSec);
        fb.torquePercent = e.scaling.rawTorqueToPercent(int16_t(pdo.torqueRaw));
        return fb;
    }

    // SDO fallback — up to 3 blocking mailbox transactions per call.
    auto& sdo = master_.ethercatMaster().sdoManager(e.cfg.slaveIndex);
    const EtherCAT::CoE::CoETransactionOptions opts{.timeout_ms = sdoTimeoutMs_};
    auto readCounts = [&](uint16_t index) -> std::optional<int32_t> {
        uint8_t buf[4] = {};
        size_t actual = 0;
        if (!sdo.readSync(index, 0, buf, sizeof(buf), sdoTimeoutMs_, &actual) ||
            actual == 0 || actual > 4)
            return std::nullopt;
        return sdoCounts(buf, actual);
    };
    if (auto pos = readCounts(kIdxPosActual))
        fb.positionMm = e.scaling.countsToMm(*pos);
    if (auto vel = readCounts(kIdxVelActual))
        fb.velocityMmPerSec = e.scaling.countsPerSecToMmPerSec(*vel);
    if (auto tq = readCounts(kIdxTorqueActual))
        fb.torquePercent = e.scaling.rawTorqueToPercent(int16_t(*tq));
    return fb;
}

std::optional<std::string> DS402Rig::applyTorqueLimit(size_t axis,
                                                      double percent) {
    if (axis >= axes_.size()) return "axis out of range";
    auto* d = driveFor(axis);
    if (!d) return "drive not configured";
    // 0x6072 MaxTorque — INTEGER16, 0.1% units. Takes effect at the drive's
    // next application (mailbox latency ~ms, not mid-cycle).
    auto& sdo = master_.ethercatMaster().sdoManager(axes_[axis].cfg.slaveIndex);
    const auto raw = axes_[axis].scaling.percentTorqueToRaw(percent);
    const EtherCAT::CoE::CoETransactionOptions opts{.timeout_ms = sdoTimeoutMs_};
    auto res = sdo.writeU16(kIdxMaxTorque, 0, uint16_t(raw), opts);
    if (!res.has_value())
        return std::string("SDO write failed: ") +
               EtherCAT::CoE::coeErrorStr(res.error());
    return std::nullopt;
}

std::optional<double> DS402Rig::readTorqueLimit(size_t axis) {
    if (axis >= axes_.size()) return std::nullopt;
    auto* d = driveFor(axis);
    if (!d) return std::nullopt;
    auto& sdo = master_.ethercatMaster().sdoManager(axes_[axis].cfg.slaveIndex);
    const EtherCAT::CoE::CoETransactionOptions opts{.timeout_ms = sdoTimeoutMs_};
    auto res = sdo.readU16(kIdxMaxTorque, 0, opts);
    if (!res.has_value()) return std::nullopt;
    return axes_[axis].scaling.rawTorqueToPercent(int16_t(*res));
}

} // namespace tether::servo
