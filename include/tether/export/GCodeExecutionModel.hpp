/**
 * @file GCodeExecutionModel.hpp
 * @brief Backend-neutral execution cornering models.
 *
 * @details
 * These models estimate the effect of the execution engine's cornering
 * behavior. They are used for reporting and optional tie-breaking only —
 * they never contribute to the geometric tolerance budget.
 */
#pragma once

#include "GCodeCompressionTypes.hpp"
#include "GCodePrimitive.hpp"

#include <string>
#include <vector>

namespace GCodeExport {

/** @brief Execution-time estimate for a whole export program. */
struct ExecutionEstimate {
    double estimatedTimeSeconds = 0.0;
    double sourceProfileTimeSeconds = 0.0;
    double timeMismatchSeconds = 0.0;
    double minJunctionVelocityMmPerSec = 0.0;
    double maxJunctionVelocityMmPerSec = 0.0;
    std::size_t kinematicViolationCount = 0;
    /**
     * @brief Human-readable model description. Always describes the
     * pairwise trapezoidal approximation; it intentionally does NOT model
     * Klipper's minimum-cruise-ratio/look-ahead propagation
     * (`KlipperScvConfig::minCruiseRatio` is accepted but unused), so
     * estimates near full cruise speed are optimistic.
     */
    std::string modelLabel;
    std::vector<double> junctionVelocitiesMmPerSec;
};

/** @brief Unit tangent at the start of a primitive (available spatial axes). */
tether::motion::RVec unitTangentAtStart(const ExportedPrimitive& primitive);

/** @brief Unit tangent at the end of a primitive (available spatial axes). */
tether::motion::RVec unitTangentAtEnd(const ExportedPrimitive& primitive);

/**
 * @brief Klipper square-corner-velocity limit at cruise speed.
 *
 * Both feed speeds are replaced by `cruiseMmPerSec`; the geometric cornering
 * terms, the reversal safeguard, and the centripetal half-move terms are the
 * same as `KlipperSquareCornerVelocityModel::junctionVelocitySquared`.
 */
double klipperJunctionVelocitySquaredAtCruise(
    const ExportedPrimitive& previous, const ExportedPrimitive& next,
    double cruiseMmPerSec, const KlipperScvConfig& config);

/** @brief Abstract execution cornering model. */
class ExecutionCorneringModel {
public:
    virtual ~ExecutionCorneringModel() = default;

    virtual double junctionVelocitySquared(
        const ExportedPrimitive& previous,
        const ExportedPrimitive& next) const = 0;

    virtual ExecutionEstimate estimate(
        const ExportProgram& program,
        double sourceProfileTimeSeconds) const = 0;
};

/** @brief Exact-stop execution model (every junction stops). */
class ExactStopModel final : public ExecutionCorneringModel {
public:
    explicit ExactStopModel(KlipperScvConfig config);

    double junctionVelocitySquared(const ExportedPrimitive& previous,
                                   const ExportedPrimitive& next) const override;

    ExecutionEstimate estimate(const ExportProgram& program,
                               double sourceProfileTimeSeconds) const override;

private:
    KlipperScvConfig config_;
};

/** @brief Klipper square-corner-velocity execution model. */
class KlipperSquareCornerVelocityModel final : public ExecutionCorneringModel {
public:
    explicit KlipperSquareCornerVelocityModel(KlipperScvConfig config);

    double junctionVelocitySquared(const ExportedPrimitive& previous,
                                   const ExportedPrimitive& next) const override;

    ExecutionEstimate estimate(const ExportProgram& program,
                               double sourceProfileTimeSeconds) const override;

private:
    KlipperScvConfig config_;
};

} // namespace GCodeExport
