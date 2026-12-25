/**
 * @file GCodePrimitive.hpp
 * @brief Backend-neutral exported primitive IR and input metadata.
 *
 * @details
 * The exported program is a list of backend-neutral spatial primitives plus
 * ordered zero-length events (dwells and auxiliary moves). Dialect writers
 * serialize this IR and never perform fitting or tolerance logic.
 */
#pragma once

#include "GCodeCompressionTypes.hpp"
#include "tether/gcode/ParsedCommandLine.hpp"
#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"
#include "tether/motion_planner/geometry/Vector.hpp"

#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace GCodeExport {

/** @brief Analytical deviation certificate for one candidate primitive. */
struct DeviationCertificate {
    bool feasible = false;
    double lowerMm = 0.0;
    double upperMm = std::numeric_limits<double>::infinity();
    double witnessS = 0.0;
    tether::motion::RVec witnessPoint;
    std::string rejectionReason;
};

/** @brief One backend-neutral output motion primitive. */
struct ExportedPrimitive {
    PrimitiveKind kind = PrimitiveKind::Line;
    MotionRole role = MotionRole::Feed;

    // Global source-path arc-length interval covered by this primitive.
    double sourceS0 = 0.0;
    double sourceS1 = 0.0;

    tether::motion::RVec begin;
    tether::motion::RVec end;

    // Arc data. Meaningful only for ArcCW/ArcCCW. sweepRad is signed in
    // the canonical (u,v) plane coordinates from §5.1.1: positive for
    // ArcCCW, negative for ArcCW. The certified canonical arc geometry is
    // the circle defined by center/radius/plane, starting at the angular
    // direction of begin and following sweepRad. The end vector is still
    // required because G-code arcs need an endpoint word; the certifier
    // measures and accounts for numerical inconsistency between that
    // endpoint word and the canonical circular endpoint instead of
    // pretending floating-point construction is exact.
    ExportArcPlane plane = ExportArcPlane::XY;
    tether::motion::RVec center;
    double radiusMm = 0.0;
    double sweepRad = 0.0;

    // Certification/result metadata.
    DeviationCertificate certificate;
    double geometricCost = 0.0;
    double executionCost = 0.0;

    // Filled later by FeedMapper; 0 means unassigned.
    double feedMmPerMin = 0.0;

    // Auxiliary endpoint values, e.g. E. Interpreted by the emitter.
    std::vector<double> auxBegin;
    std::vector<double> auxEnd;

    // Aux-channel deviation certificate (filled by the aux segmentation
    // pass when compensation is baked into the channel). Zero/unset for
    // purely linear (unbaked) channels.
    bool auxDeviationCertified = false;
    double auxDeviationMm = 0.0;   ///< worst piecewise-linear deviation

    // Length of the exported primitive itself in millimeters.
    double lengthMm() const;
};

/** @brief One dwell (G4) event at a source arc-length position. */
struct ExportedDwell {
    double sourceS = 0.0;
    double durationSeconds = 0.0;
    tether::motion::RVec position;
    std::size_t inputOrder = 0; // stable ordering among zero-length events
};

// A zero-spatial-length auxiliary move, initially an E-only retraction or
// unretraction. It is not compressible geometry, but it is a hard semantic
// boundary and must be emitted in order.
struct ExportedAuxEvent {
    double sourceS = 0.0;
    tether::motion::RVec position;
    std::vector<double> auxDelta;
    double feedMmPerMin = 0.0;
    std::size_t inputOrder = 0;
};

/**
 * @brief One verbatim non-motion source line re-emitted at a source
 *        arc-length position (fan/temperature commands, Klipper `SET_*`
 *        module commands, comments such as `;LAYER_CHANGE`, and action
 *        commands like `G28` whose modelled segments were suppressed).
 *
 * `text` is the trimmed source line INCLUDING any trailing comment; it
 * must not contain a newline. Like dwells/aux events, a command is a
 * hard semantic boundary: compression cannot merge primitives across
 * its position, and the emitter writes it verbatim between motion
 * blocks, invalidating its tracked modal XYZ/F state afterwards.
 */
struct ExportedCommand {
    double sourceS = 0.0;       ///< source arc-length position
    std::string text;           ///< verbatim line text (no newline)
    std::size_t inputOrder = 0; ///< stable ordering among zero-length events
    /**
     * Optional structured parse of `text` carried through from the
     * builder/converter (populated by a dialect parser such as the
     * Klipper bridge in tether_klipper). `text` remains authoritative
     * for verbatim re-emission.
     */
    std::optional<GCode::ParsedCommandLine> parsed;
};

/** @brief Optional metadata describing input semantics beyond raw geometry. */
struct ExportInputMetadata {
    // Optional role per input PiecewiseNurbsPath piece. Empty means all Feed.
    std::vector<MotionRole> pieceRoles;

    // Additional global arc-length positions that compression must not cross.
    std::vector<double> hardBreakS;

    // Dwells and zero-length auxiliary moves in global source arc-length coordinates.
    std::vector<ExportedDwell> dwells;
    std::vector<ExportedAuxEvent> auxEvents;

    // Verbatim non-motion commands in global source arc-length coordinates.
    std::vector<ExportedCommand> commands;
};

/** @brief Backend-neutral exported program. */
struct ExportProgram {
    std::vector<ExportedPrimitive> primitives;
    std::vector<ExportedDwell> dwells;
    std::vector<ExportedAuxEvent> auxEvents;
    std::vector<ExportedCommand> commands;
    // Parallel channel metadata copied from AuxChannelProvider. Empty means
    // geometry-only output. v1 emitter supports exactly {"E"}.
    std::vector<std::string> auxChannelNames;
    CompressionStats stats;
};

/**
 * @brief Validate input metadata against a path.
 * @param path Source path the metadata describes.
 * @param metadata Metadata to validate.
 * @return `None` when valid, otherwise a precise validation error.
 */
ExportError validateExportInputMetadata(
    const tether::motion::PiecewiseNurbsPath& path,
    const ExportInputMetadata& metadata);

} // namespace GCodeExport
