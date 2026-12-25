/**
 * @file AxisScaling.hpp
 * @brief Axis unit scaling, gear ratios, and motion safety limits.
 *
 * Converts between machine units (mm, mm/s) and drive units (encoder
 * counts, 0.1% torque) using user-entered mechanical configuration, and
 * carries the software-enforced motion limits used by the servo testbench.
 * Any motion controller can reuse these primitives — they are not specific
 * to the Servo Magician test executor.
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace tether::motion {

/**
 * @brief User-entered mechanical configuration for one axis.
 *
 * All conversion constants are in machine units; drive units are reached
 * by multiplying by countsPerMm() (or its reciprocal for velocities).
 */
struct AxisScalingConfig {
    double mmPerRevolution = 5.0;        ///< Leadscrew pitch / pinion circumference per motor rev [mm]
    double countsPerRevolution = 8192.0; ///< Encoder counts per motor rev (after electronic gearing)
    double gearRatio = 1.0;              ///< Motor revs per output rev (gearbox), >= 0.001
    int direction = +1;                  ///< +1 or -1 — flips the sign of motion

    /**
     * @brief Drive counts per machine mm.
     * @return counts/mm derived from the mechanical configuration.
     */
    double countsPerMm() const {
        return (countsPerRevolution * gearRatio) / mmPerRevolution;
    }
};

/**
 * @brief Per-axis unit converter between machine units and drive counts.
 *
 * Conversion is exact for positions up to 2^53 mm (far beyond any real
 * machine). Torque uses the CiA 402 convention of 0.1 % of rated torque.
 */
class AxisScaling {
public:
    explicit AxisScaling(AxisScalingConfig cfg = {});

    const AxisScalingConfig& config() const { return cfg_; }
    double countsPerMm() const { return countsPerMm_; }

    /// machine units → drive units
    int32_t mmToCounts(double mm) const;
    int32_t mmPerSecToCountsPerSec(double mmPerSec) const;
    /// drive units → machine units
    double countsToMm(int32_t counts) const;
    double countsPerSecToMmPerSec(int32_t countsPerSec) const;
    /// torque: percent of rated ↔ CiA 402 raw (0.1 % units), clamped to ±1000 raw
    int16_t percentTorqueToRaw(double percent) const;
    double rawTorqueToPercent(int16_t raw) const;

    /**
     * @brief Validate a scaling configuration.
     * @param cfg Configuration to check.
     * @return Error string on failure, std::nullopt when valid.
     */
    static std::optional<std::string> validate(const AxisScalingConfig& cfg);

private:
    AxisScalingConfig cfg_;
    double countsPerMm_;
};

/**
 * @brief Software-enforced per-axis motion limits (hard limits).
 *
 * These are validated server-side before a motion is armed and re-checked
 * at runtime; they are not a substitute for hardware limits or safety
 * functions.
 */
struct AxisLimits {
    double minPositionMm = -1e9;           ///< Hard workspace floor [mm]
    double maxPositionMm = +1e9;           ///< Hard workspace ceiling [mm]
    double maxVelocityMmPerSec = 500.0;    ///< Velocity ceiling [mm/s]
    double maxAccelerationMmPerSec2 = 5000.0; ///< Acceleration ceiling [mm/s²]
    double maxTorquePercent = 100.0;       ///< Absolute torque ceiling [% rated]
    double followingErrorAbortMm = 5.0;    ///< Abort when |lag| exceeds this [mm]
    double stallTorqueFraction = 0.90;     ///< |torque| >= fraction × applied limit counts as saturated
    double stallVelocityEpsMmPerSec = 0.5; ///< |v| below this counts as "not moving" [mm/s]
    double stallPauseAfterMs = 100.0;      ///< Sustained stall time before clock freeze [ms]
    double stallAbortAfterMs = 5000.0;     ///< Cumulative stall time before abort [ms]
};

/**
 * @brief Machine-wide motion envelope: per-axis scaling + limits.
 *
 * The servo testbench validates every trajectory against this envelope
 * before arming and enforces it again at runtime.
 */
struct MachineEnvelope {
    std::vector<AxisScalingConfig> scaling; ///< Per-axis gear/units config
    std::vector<AxisLimits> limits;         ///< Per-axis limits (1..3 entries)

    /**
     * @brief Validate the envelope for a given axis count.
     * @param axisCount Number of axes the machine reports.
     * @return Error string on failure, std::nullopt when valid.
     */
    std::optional<std::string> validate(size_t axisCount) const;

    /**
     * @brief Check a position against the workspace limits of one axis.
     * @return true when positionMm is inside [min, max] for every axis.
     */
    bool positionInsideLimits(const double* positionMm, size_t count) const;
};

} // namespace tether::motion
