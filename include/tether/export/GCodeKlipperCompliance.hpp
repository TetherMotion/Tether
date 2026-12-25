/**
 * @file GCodeKlipperCompliance.hpp
 * @brief Per-primitive extrusion-ratio accel/velocity modulation for
 *        stock-Klipper compliance (#55).
 *
 * @details
 * Stock Klipper slaves the extruder to the Cartesian trapezoid on print
 * moves: per move, `a_E = r_e·a_move` and `v_E = r_e·v_move` exactly,
 * with `r_e = ΔE/move_distance`. The extruder's own velocity/accel
 * limits apply only to extrude-only-classified moves, so positive
 * print moves are otherwise unconstrained on the E axis.
 *
 * This pass enforces extruder limits on stock Klipper purely at the
 * G-code level: per primitive it computes `r_e`, caps the primitive
 * feed where `|r_e|·v` would exceed the extruder velocity limit, and
 * injects `SET_VELOCITY_LIMIT ACCEL=<cap>` commands at band transitions
 * so the move accel satisfies `|r_e|·a_move ≤ aE_limit`. The algebra is
 * exact (no approximation) because the coupling is linear.
 *
 * Classification replicates upstream `extruder.check_move`:
 * - extrude-only (no X/Y displacement, incl. Z-only+E): already limited
 *   by the target's `max_extrude_only_*` — never modulated.
 * - negative ratio (wipe retraction): print-move class, modulated with
 *   amplification factor 1 (pressure advance never applies to negative
 *   ratios upstream).
 * - positive-ratio print moves: the main case.
 *
 * The pass runs post-compression on the final primitives — exactly the
 * motion stock Klipper will parse.
 */
#pragma once

#include "GCodePrimitive.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace GCodeExport {

/** @brief Modulation pass configuration. */
struct KlipperComplianceOptions {
    /// Target machine `max_accel` — the restoration baseline emitted
    /// when capped regions end. Must match the target printer.cfg.
    double machineMaxAccelMmPerSec2 = 3000.0;
    /// Extruder acceleration limit to enforce (filament mm/s²).
    double extruderAccelLimitMmPerSec2 = 1000.0;
    /// Extruder velocity limit to enforce (filament mm/s) — melt-flow.
    /// Feed caps implement it; 0 disables velocity capping.
    double extruderVelocityLimitMmPerSec = 0.0;
    /// Pressure-advance amplification factor α. 1.0 is correct when the
    /// target runs with pressure advance disabled (the baked-compensation
    /// export architecture); use ≈1+2·PA/τ when exporting for a
    /// PA-active target.
    double paAmplification = 1.0;
    /// Geometric band width for cap quantization. Caps are rounded down
    /// to the next band edge (conservative), bounding the number of
    /// emitted modulation commands logarithmically.
    double bandRatio = 1.5;
    /// Floor for computed accel caps; primitives requiring lower caps
    /// produce warnings instead of motionless pathologies.
    double minAccelCapMmPerSec2 = 100.0;
    /// Emit a machine-accel baseline command before the first primitive
    /// whenever the program contains any modulation, so execution does
    /// not depend on the target's startup state.
    bool emitBaselineAtStart = true;
    /// Annotate emitted modulation commands with comments.
    bool emitComments = true;
};

/** @brief Per-primitive classification under upstream semantics. */
enum class KlipperMoveClass {
    Travel,       ///< no extrusion — uncapped
    Print,        ///< positive-ratio print move
    WipeRetract,  ///< negative-ratio print move (XY present, E negative)
    ExtrudeOnly,  ///< no X/Y displacement — target-limited, never modulated
};

/** @brief Classify one primitive; exposed for testing. */
KlipperMoveClass classifyKlipperMove(const ExportedPrimitive& primitive);

/** @brief Extrusion ratio r_e of one primitive (0 when length or aux
 *         is absent). Exposed for testing. */
double extrusionRatio(const ExportedPrimitive& primitive);

/** @brief Modulation pass result. */
struct KlipperComplianceResult {
    ExportError error;
    std::vector<std::string> warnings;
    std::size_t cappedPrimitiveCount = 0;
    std::size_t velocityCappedPrimitiveCount = 0;
    std::size_t emittedCommandCount = 0;
};

/**
 * @brief Apply the compliance modulation pass to a program in-place.
 *
 * Modifies primitive feeds (velocity caps) and appends modulation
 * commands to `program.commands` (accel band transitions). No-op when
 * the program carries no auxiliary channels.
 *
 * @param program Program to modify (post-compression, post-feed
 *        assignment, post-aux assignment).
 * @param options Modulation configuration.
 * @return Result with warnings and statistics.
 */
KlipperComplianceResult applyKlipperComplianceModulation(
    ExportProgram& program, const KlipperComplianceOptions& options);

} // namespace GCodeExport
