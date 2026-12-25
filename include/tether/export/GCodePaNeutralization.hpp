/**
 * @file GCodePaNeutralization.hpp
 * @brief Pressure-advance neutralization of passthrough command
 *        streams (#58).
 *
 * @details
 * When extrusion compensation is baked into the exported E coordinates,
 * any target-side pressure advance double-applies it. Slicer output and
 * start-print macros routinely carry `SET_PRESSURE_ADVANCE` / `M900`
 * commands, and the passthrough command channel re-emits non-motion
 * lines verbatim — including those. This pass scans the position-
 * ordered command stream (not just the header — mid-stream per-feature
 * PA changes are legal slicer output) and applies a configurable
 * neutralization policy.
 */
#pragma once

#include "GCodePrimitive.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace GCodeExport {

/** @brief How pressure-advance-affecting passthrough commands are
 *         treated. */
enum class PressureAdvancePassthrough {
    /// Drop the commands; emit one audit comment documenting the
    /// removal and the `pressure_advance = 0` printer.cfg requirement.
    Strip,
    /// Replace every occurrence with `SET_PRESSURE_ADVANCE ADVANCE=0`
    /// in place (defends continuously against printer.cfg defaults and
    /// earlier macro state) and prepend one at the stream head.
    RewriteToZero,
    /// Verbatim passthrough — correct only for unbaked exports.
    PassThrough,
    /// Hard error — for certification-strict pipelines.
    Reject,
};

/** @brief Neutralization configuration. */
struct PaNeutralizationOptions {
    PressureAdvancePassthrough policy = PressureAdvancePassthrough::Strip;
    /// Emit the audit header comment for Strip/RewriteToZero.
    bool emitAuditComment = true;
};

/** @brief Neutralization result. */
struct PaNeutralizationResult {
    ExportError error;
    std::size_t neutralizedCount = 0;
    /// Original text of every neutralized command (audit trail).
    std::vector<std::string> neutralizedCommands;
};

/**
 * @brief True when a passthrough command affects target-side pressure
 *        advance (`SET_PRESSURE_ADVANCE`, Marlin `M900`). Uses the
 *        structured parse when available, otherwise a robust text
 *        parse of the command word.
 */
bool isPressureAdvanceCommand(const ExportedCommand& cmd);

/**
 * @brief Apply the neutralization policy to a program's command stream
 *        in-place.
 * @param program Program whose commands are scanned (position-ordered,
 *        full stream — not just the header).
 * @param options Policy configuration.
 * @return Result with audit trail; error set for Reject violations.
 */
PaNeutralizationResult neutralizePressureAdvanceCommands(
    ExportProgram& program, const PaNeutralizationOptions& options);

} // namespace GCodeExport
