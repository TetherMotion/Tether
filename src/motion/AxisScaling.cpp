/**
 * @file AxisScaling.cpp
 * @brief Implementation of AxisScaling / MachineEnvelope.
 */

#include "tether/motion/AxisScaling.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

namespace tether::motion {

AxisScaling::AxisScaling(AxisScalingConfig cfg)
    : cfg_(cfg), countsPerMm_(cfg.countsPerMm()) {}

int32_t AxisScaling::mmToCounts(double mm) const {
    const double counts = mm * countsPerMm_ * cfg_.direction;
    // Round half away from zero, clamped to int32 range.
    const double rounded = counts >= 0.0 ? std::floor(counts + 0.5)
                                         : std::ceil(counts - 0.5);
    return static_cast<int32_t>(std::clamp(rounded,
        static_cast<double>(std::numeric_limits<int32_t>::min()),
        static_cast<double>(std::numeric_limits<int32_t>::max())));
}

int32_t AxisScaling::mmPerSecToCountsPerSec(double mmPerSec) const {
    return mmToCounts(mmPerSec); // same linear map; fractional rounding is fine
}

double AxisScaling::countsToMm(int32_t counts) const {
    return (static_cast<double>(counts) / countsPerMm_) * cfg_.direction;
}

double AxisScaling::countsPerSecToMmPerSec(int32_t countsPerSec) const {
    return countsToMm(countsPerSec);
}

int16_t AxisScaling::percentTorqueToRaw(double percent) const {
    // CiA 402 torque actual/limit units are 0.1 % of rated torque.
    const double clamped = std::clamp(percent, -100.0, 100.0);
    return static_cast<int16_t>(std::lround(clamped * 10.0));
}

double AxisScaling::rawTorqueToPercent(int16_t raw) const {
    return static_cast<double>(raw) / 10.0;
}

std::optional<std::string> AxisScaling::validate(const AxisScalingConfig& cfg) {
    if (!(cfg.mmPerRevolution > 0.0))
        return std::format("mmPerRevolution must be > 0 (got {})", cfg.mmPerRevolution);
    if (!(cfg.countsPerRevolution > 0.0))
        return std::format("countsPerRevolution must be > 0 (got {})", cfg.countsPerRevolution);
    if (!(cfg.gearRatio >= 0.001))
        return std::format("gearRatio must be >= 0.001 (got {})", cfg.gearRatio);
    if (cfg.direction != +1 && cfg.direction != -1)
        return std::format("direction must be +1 or -1 (got {})", cfg.direction);
    return std::nullopt;
}

std::optional<std::string> MachineEnvelope::validate(size_t axisCount) const {
    if (axisCount < 1 || axisCount > 3)
        return std::format("axis count {} out of supported range 1..3", axisCount);
    if (scaling.size() != axisCount)
        return std::format("scaling has {} entries, expected {}", scaling.size(), axisCount);
    if (limits.size() != axisCount)
        return std::format("limits has {} entries, expected {}", limits.size(), axisCount);
    for (size_t i = 0; i < axisCount; ++i) {
        if (auto err = AxisScaling::validate(scaling[i]))
            return std::format("axis {} scaling: {}", i, *err);
        const AxisLimits& l = limits[i];
        const std::string p = std::format("axis {} limits", i);
        if (!(l.minPositionMm < l.maxPositionMm))
            return std::format("{}: minPositionMm ({}) must be < maxPositionMm ({})",
                               p, l.minPositionMm, l.maxPositionMm);
        if (!(l.maxVelocityMmPerSec > 0.0))
            return std::format("{}: maxVelocityMmPerSec must be > 0", p);
        if (!(l.maxAccelerationMmPerSec2 > 0.0))
            return std::format("{}: maxAccelerationMmPerSec2 must be > 0", p);
        if (!(l.maxTorquePercent > 0.0 && l.maxTorquePercent <= 100.0))
            return std::format("{}: maxTorquePercent must be in (0, 100]", p);
        if (!(l.followingErrorAbortMm > 0.0))
            return std::format("{}: followingErrorAbortMm must be > 0", p);
        if (!(l.stallTorqueFraction > 0.0 && l.stallTorqueFraction <= 1.0))
            return std::format("{}: stallTorqueFraction must be in (0, 1]", p);
        if (!(l.stallVelocityEpsMmPerSec >= 0.0))
            return std::format("{}: stallVelocityEpsMmPerSec must be >= 0", p);
        if (!(l.stallPauseAfterMs > 0.0))
            return std::format("{}: stallPauseAfterMs must be > 0", p);
        if (!(l.stallAbortAfterMs >= l.stallPauseAfterMs))
            return std::format("{}: stallAbortAfterMs must be >= stallPauseAfterMs", p);
    }
    return std::nullopt;
}

bool MachineEnvelope::positionInsideLimits(const double* positionMm, size_t count) const {
    if (count > limits.size()) return false;
    for (size_t i = 0; i < count; ++i) {
        if (!(positionMm[i] >= limits[i].minPositionMm &&
              positionMm[i] <= limits[i].maxPositionMm))
            return false;
    }
    return true;
}

} // namespace tether::motion
