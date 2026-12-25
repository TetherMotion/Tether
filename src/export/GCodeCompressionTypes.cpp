/**
 * @file GCodeCompressionTypes.cpp
 * @brief Validation of G-code compression options.
 */

#include "tether/export/GCodeCompressionTypes.hpp"

#include <cmath>
#include <numbers>

namespace GCodeExport {

namespace {

bool finitePositive(double v) {
    return std::isfinite(v) && v > 0.0;
}

bool finiteNonNegative(double v) {
    return std::isfinite(v) && v >= 0.0;
}

ExportError invalid(std::string message) {
    return ExportError{ExportErrorCode::InvalidOptions, std::move(message)};
}

} // namespace

ExportError validateCompressionOptions(const CompressionOptions& options) {
    if (!std::isfinite(options.toleranceMm) || options.toleranceMm <= 0.0) {
        return ExportError{ExportErrorCode::InvalidTolerance,
                           "toleranceMm must be finite and positive"};
    }

    // The fixed 5e-9 floor is mandatory until per-precision quantization
    // allowance algebra exists.
    if (!std::isfinite(options.textEmissionMarginMm) ||
        options.textEmissionMarginMm < 5e-9) {
        return invalid("textEmissionMarginMm must be finite and >= 5e-9");
    }
    if (!finiteNonNegative(options.certificateSafetyMarginMm)) {
        return invalid("certificateSafetyMarginMm must be finite and >= 0");
    }
    if (options.textEmissionMarginMm + options.certificateSafetyMarginMm >=
        options.toleranceMm) {
        return ExportError{
            ExportErrorCode::InvalidTolerance,
            "textEmissionMarginMm + certificateSafetyMarginMm must be strictly "
            "smaller than toleranceMm"};
    }

    bool anyAxis = false;
    for (bool axis : options.errorAxes) {
        anyAxis = anyAxis || axis;
    }
    if (!anyAxis) {
        return invalid("at least one errorAxes entry must be enabled");
    }

    const double twoPi = 2.0 * std::numbers::pi;
    if (!std::isfinite(options.maxArcSweepRad) || options.maxArcSweepRad <= 0.0 ||
        options.maxArcSweepRad > twoPi) {
        return invalid("maxArcSweepRad must be in (0, 2*pi]");
    }
    if (!finitePositive(options.maxArcRadiusMm)) {
        return invalid("maxArcRadiusMm must be finite and positive");
    }
    if (!finiteNonNegative(options.perpendicularConstantTolMm)) {
        return invalid("perpendicularConstantTolMm must be finite and >= 0");
    }
    if (!std::isfinite(options.exactCircularInputTolMm) ||
        !(options.exactCircularInputTolMm > options.certificateSafetyMarginMm)) {
        return invalid(
            "exactCircularInputTolMm must be finite and greater than "
            "certificateSafetyMarginMm");
    }
    if (!finitePositive(options.rootIsolationTol)) {
        return invalid("rootIsolationTol must be finite and positive");
    }

    if (options.optimalityMode == OptimalityMode::FastGreedyContinuous) {
        if (options.continuousMaxIterations <= 0) {
            return invalid(
                "continuousMaxIterations must be positive in fast mode");
        }
        if (options.continuousMaxInsertedNodes == 0) {
            return invalid(
                "continuousMaxInsertedNodes must be positive in fast mode");
        }
        if (!finitePositive(options.continuousEndpointToleranceMm)) {
            return invalid(
                "continuousEndpointToleranceMm must be finite and positive");
        }
    }

    if (!finiteNonNegative(options.executionConfig.squareCornerVelocityMmPerSec)) {
        return invalid("squareCornerVelocityMmPerSec must be finite and >= 0");
    }
    if (!finitePositive(options.executionConfig.maxAccelMmPerSec2)) {
        return invalid("maxAccelMmPerSec2 must be finite and positive");
    }
    if (!finitePositive(options.executionConfig.maxVelocityMmPerSec)) {
        return invalid("maxVelocityMmPerSec must be finite and positive");
    }
    if (!finitePositive(options.executionConfig.arcResolutionMm)) {
        return invalid("arcResolutionMm must be finite and positive");
    }
    if (!std::isfinite(options.executionConfig.minCruiseRatio) ||
        options.executionConfig.minCruiseRatio < 0.0 ||
        options.executionConfig.minCruiseRatio > 1.0) {
        return invalid("minCruiseRatio must be finite and in [0,1]");
    }

    if (options.maxNodes == 0) {
        return invalid("maxNodes must be nonzero");
    }
    if (options.maxCandidateEvaluations == 0) {
        return invalid("maxCandidateEvaluations must be nonzero");
    }

    return ExportError{};
}

} // namespace GCodeExport
