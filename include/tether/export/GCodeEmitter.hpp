/**
 * @file GCodeEmitter.hpp
 * @brief Backend-neutral export-program → G-code text serializers.
 */
#pragma once

#include "GCodeCompressionTypes.hpp"
#include "GCodePrimitive.hpp"

#include <string>

namespace GCodeExport {

/**
 * @brief Target G-code dialect.
 *
 * `RS274Tether` is Tether's RS274-flavored subset — it round-trips through
 * Tether's own interpreter, but is NOT fully LinuxCNC-compatible:
 * dwells are emitted as `G4 S<seconds>`, while RS274-NGC/LinuxCNC defines
 * dwell only as `G4 P<seconds>` and has no `S` parameter for `G4`.
 * (Tether's interpreter additionally reads `G4 P` as *milliseconds* — the
 * Klipper/Marlin convention — so the two sides cannot share one letter.)
 * The dialect is also geometry-only: programs carrying auxiliary E
 * channels are rejected up front. If LinuxCNC-compatible output is ever
 * required, add a separate dialect value rather than overloading this one.
 */
enum class GCodeDialect {
    Klipper,
    RS274Tether,  // Tether interpreter-compatible RS274-like subset
};

/** @brief Emitter configuration. */
struct EmitterOptions {
    GCodeDialect dialect = GCodeDialect::Klipper;
    bool absoluteExtrusion = false;
    bool emitComments = false;
    bool minimizeModalWords = true;
    bool emitInitialPositioning = true;
    // Used only for the synthetic setup move; compressed primitive feeds are
    // assigned independently by FeedMapper.
    double initialPositioningFeedMmPerMin = 6000.0;
    // Number of digits after the decimal point. 9 gives nanometer-resolution
    // fixed-point text, so default coordinate quantization is below the
    // certificate numerical safety margin.
    int coordinatePrecision = 9;
    int feedPrecision = 4;
    int extrusionPrecision = 6;
    int dwellMillisecondsPrecision = 3;
    int dwellSecondsPrecision = 6;
    double maxArcSweepRad = 6.28318530717958647692;
    bool allowFullCircle = true;
};

/** @brief Emitter result. */
struct EmitResult {
    std::string text;
    ExportError error;
};

/**
 * @brief Canonical→dialect arc orientation sign conversion.
 * @param dialect Target dialect.
 * @param plane Canonical arc plane.
 * @return `+1` or `-1` multiplier applied to the canonical signed sweep.
 */
int arcOrientationConversion(GCodeDialect dialect, ExportArcPlane plane);

/** @brief Serializes an `ExportProgram` to G-code text. */
class GCodeEmitter {
public:
    explicit GCodeEmitter(EmitterOptions options = {});

    /**
     * @brief Emit a program.
     * @param program Backend-neutral program.
     * @return Emit result; `text` is complete only on success.
     */
    EmitResult emit(const ExportProgram& program) const;

private:
    EmitterOptions options_;
};

} // namespace GCodeExport
