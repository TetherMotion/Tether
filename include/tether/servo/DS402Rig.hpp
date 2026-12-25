/**
 * @file DS402Rig.hpp
 * @brief IServoRig adapter over a live EtherCAT CiA 402 fleet (DS402Master).
 *
 * Servo axis i maps to the configured EtherCAT slave index. Setpoints go
 * to 0x607A (CSP); feedback reads 0x6064/0x606C/0x6077; torque limits use
 * 0x6072 MaxTorque (0.1% units → percent = raw/10), matching SimRig.
 *
 * Fast vs slow paths — READ THIS BEFORE DEPLOYING ON REAL HARDWARE:
 *
 *  - PDO callbacks (DS402AxisConfig::readPdoFeedback /
 *    writePdoSetpoint) are the real-time path: they touch only the
 *    drive's TxPDO/RxPDO scratch buffers exchanged by the cyclic loop.
 *    Non-blocking, safe from the executor tick at any rate.
 *
 *  - Without them the rig falls back to CoE SDO mailbox transactions.
 *    Each readFeedback() then costs up to 3 sequential SDO exchanges per
 *    axis (~1–10 ms each depending on mailbox tuning), and each
 *    writeSetpointCSP() one download. That is orders of magnitude slower
 *    than a 1 kHz cyclic tick — the SDO fallback is only viable for
 *    low-rate polling (executor tick ≳ 20–50 ms) or bench probing.
 *    Statusword reads already prefer the PDO buffer internally
 *    (CiA402Drive::getStatusword). Torque-limit writes are always SDO —
 *    they are rare, IO-thread calls, and mailbox latency (~ms) is honest
 *    and documented; the limit takes effect on the drive at its next
 *    application, not mid-cycle.
 *
 * The application owns drive bring-up: DS402Master must already be
 * running its cyclic loop with the drives configured, in OP, and (for
 * the PDO paths) with PDO buffers registered and the byte offsets needed
 * by the callbacks documented by the drive vendor.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tether/motion/AxisScaling.hpp"
#include "tether/servo/Rig.hpp"

namespace EtherCAT {
class CiA402Drive;
class DS402Master;
} // namespace EtherCAT

namespace tether::servo {

/// Raw cyclic feedback in drive-native units, extracted from TxPDO.
struct DS402PdoFeedback {
    int32_t positionCounts = 0;          ///< 0x6064 units
    int32_t velocityCountsPerSec = 0;    ///< 0x606C units
    int32_t torqueRaw = 0;               ///< 0x6077 units (0.1%)
    bool valid = false;                  ///< false → caller falls back
};

/// Per-axis description for DS402Rig.
struct DS402AxisConfig {
    std::string name;                    ///< Display name (may be empty)
    uint16_t slaveIndex = 0;             ///< EtherCAT slave position
    tether::motion::AxisScalingConfig scaling;

    /**
     * Optional PDO fast path: copy actual position/velocity/torque out of
     * the drive's TxPDO buffer. MUST be non-blocking — called from the
     * executor's cyclic tick. Leave unset for the SDO fallback.
     */
    std::function<void(const EtherCAT::CiA402Drive&, DS402PdoFeedback&)>
        readPdoFeedback;

    /**
     * Optional PDO fast path: write the CSP target position (and
     * velocity feedforward, 0 when unsupported) into the drive's RxPDO
     * buffer in drive counts. MUST be non-blocking. Leave unset for the
     * SDO fallback (0x607A download per call — slow).
     */
    std::function<bool(EtherCAT::CiA402Drive&, int32_t positionCounts,
                       int32_t velocityFeedCountsPerSec)>
        writePdoSetpoint;
};

class DS402Rig final : public IServoRig {
public:
    /**
     * @param master  Live DS402Master — must outlive the rig and already
     *                be running its cyclic loop with the configured axes
     *                in OP state.
     * @param axes    Servo axis → slave mapping (order = servo axis index).
     */
    DS402Rig(EtherCAT::DS402Master& master, std::vector<DS402AxisConfig> axes);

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

    /// SDO transaction timeout [ms] for all mailbox operations.
    void setSdoTimeoutMs(uint32_t ms) { sdoTimeoutMs_ = ms; }

    /**
     * (Re)assert CSP operating mode on one axis. Called lazily on the
     * first writeSetpointCSP; call again after a drive reset or external
     * mode change.
     */
    std::optional<std::string> ensureCspMode(size_t axis);

    /// Direct access to the underlying CiA402Drive (may be null).
    EtherCAT::CiA402Drive* drive(size_t axis);

private:
    struct Entry {
        DS402AxisConfig cfg;
        tether::motion::AxisScaling scaling;
        bool cspModeSent = false;
    };

    EtherCAT::CiA402Drive* driveFor(size_t axis);
    EtherCAT::DS402Master& master_;
    std::vector<Entry> axes_;
    uint32_t sdoTimeoutMs_ = 1000;
};

} // namespace tether::servo
