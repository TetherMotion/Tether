/**
 * @file SemanticBoundaries.hpp
 * @brief G-code-semantic span boundaries (feed, rapid, extrusion, commands)
 *
 * @details
 * The recompression kernel (`tether_motion_geometry`) is deliberately free of
 * G-code knowledge: it merges pieces according to purely geometric boundary
 * predicates. This header is the semantic adapter on top of it — it lives in
 * `tether_motion_planner` (which already links both worlds) and translates
 * G-code semantics into piece indices that must start a new span.
 *
 * ## Why semantic breaks matter
 *
 * A geometric merge is only sound if every attribute that a merged piece will
 * carry is uniform over the merged range:
 *
 * - **Feed rate.** A merged piece gets one feed value. Merging across a feed
 *   change would either speed up a slow region or slow down a fast one, so
 *   feed changes are hard breaks by default. With them, the merged feed is
 *   *exactly* the source feed, not merely a conservative minimum.
 * - **Rapid vs. normal motion.** G0 travels must not be blended into
 *   extruding moves.
 * - **Extrusion rate.** A merged piece gets one extrusion rate
 *   (`Σ ΔE / length`). A rate change or a retraction sign flip must break.
 * - **Dwells and commands.** A dwell or a hard-anchored command must stay at
 *   a piece boundary so its arc-length anchor remains exact.
 * - **Custom predicates.** Callers can force breaks on any criterion.
 *
 * ## Command anchoring
 *
 * Not every command needs a hard break. Comments (`;LAYER_CHANGE`, `;TYPE:…`)
 * are metadata only — forcing a break for each of them fragments spans badly
 * on real slicer output. Those use `FloatToBoundary`: the command keeps its
 * source order and is re-anchored to the nearest output piece boundary.
 */
#pragma once

#include "tether/gcode/ParsedCommandLine.hpp"
#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/gcode/motion/InterpolationStrategy.hpp"

#include <cstddef>
#include <functional>
#include <limits>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace tether::motion {

/**`pieceForSegment` sentinel: the segment produced no piece (skipped). */
inline constexpr std::size_t kNoPiece = std::numeric_limits<std::size_t>::max();

/**How a command position affects span merging. */
enum class CommandAnchorPolicy {
    HardBreak,        ///< never merge across this command position
    FloatToBoundary,  ///< command may float within its span to the nearest
                      ///< output piece boundary; ordering preserved exactly
};

/**Coarse classification of a command line. */
enum class CommandCategory {
    MotionRelevant,  ///< heaters, homing, pressure advance, …
    Auxiliary,       ///< fan, LEDs, …
    Comment,         ///< comment / blank line
};

/**Per-category and per-prefix command anchoring policy. */
struct CommandBreakPolicy {
    /// M104/M109/M140/M190/M84/M82/M83, G28/G30/G38, SET_PRESSURE_ADVANCE, …
    CommandAnchorPolicy motionRelevant = CommandAnchorPolicy::HardBreak;
    /// M106/M107 fan.
    CommandAnchorPolicy auxiliary = CommandAnchorPolicy::HardBreak;
    /// `;LAYER_CHANGE` and friends — metadata only, no fragmenting.
    CommandAnchorPolicy comments = CommandAnchorPolicy::FloatToBoundary;
    /// Prefix overrides, longest match wins.
    /// Example: {"SET_PRESSURE_ADVANCE", CommandAnchorPolicy::HardBreak}
    std::vector<std::pair<std::string, CommandAnchorPolicy>> byCodePrefix;
};

/**Configuration of the semantic boundary analysis. */
struct SemanticBoundaryConfig {
    bool breakOnFeedRateChange = true;   ///< the key correctness requirement
    double feedRateRelTolerance = 1e-9;  ///< relative difference triggering break
    bool breakOnRapidTransition = true;  ///< isRapid flips
    bool breakOnExtrusionRateChange = true;
    double extrusionRateRelTolerance = 0.01;  ///< rate = ΔE/mm; only when both
                                              ///< segments extrude
    bool breakOnDwell = true;
    CommandBreakPolicy commands;
    /// Custom user predicates on (segmentIndex, segment). ANY true → break.
    std::vector<std::function<bool(std::size_t,
                                   const GCode::PlanningSegment&)>> custom;
};

/**First whitespace-delimited word of a G-code line (uppercased, no comment). */
std::string firstWordOf(std::string_view text);

/**
 * @brief Classify a raw command line by its first word.
 *
 * Comment detection: empty after trimming, or the first non-space character
 * is `;`. Table (longest prefix wins for extended commands):
 * - `M104,M109,M140,M190,M84,M82,M83,G28,G30,G38,SET_PRESSURE_ADVANCE,
 *    SET_HEATER_TEMPERATURE,TURN_OFF_HEATERS` → MotionRelevant
 * - `M106,M107` → Auxiliary
 * - any other non-comment line → MotionRelevant (conservative default)
 */
CommandCategory classifyCommandText(std::string_view text);

/**
 * @brief Classify a structured command line.
 *
 * Uses `parsed.code` when present and falls back to the raw `text`
 * (attaching the klippy parser via `tether/klipper/klippy/
 * GCodeExportBridge.hpp` gives more accurate classification but is not
 * required).
 */
CommandCategory classifyCommand(const GCode::ParsedCommandLine& parsed);

/**Resolve the anchoring policy for one command line (raw text). */
CommandAnchorPolicy anchorPolicyFor(std::string_view text,
                                    const CommandBreakPolicy& policy);

/**Resolve the anchoring policy for an already-uppercased command word. */
CommandAnchorPolicy anchorPolicyForCode(std::string_view code,
                                        const CommandBreakPolicy& policy);

/**
 * @brief Scan segments/commands and return piece indices that must start a
 *        new span.
 *
 * @param segments         Converter input segments.
 * @param commands         Non-motion commands (may be empty).
 * @param pieceForSegment  segment index → piece index, `kNoPiece` for skipped
 *                         (zero-length / dwell) segments.
 * @param cfg              Semantic boundary configuration.
 * @return Sorted, deduplicated piece indices.
 *
 * Rules per segment index k ≥ 1 (a break means: the piece whose source
 * segment is k starts a new span):
 * - feed-rate change: `|f_k − f_{k−1}| / max(f_k, f_{k−1}) > relTol`
 * - rapid transition: `isRapid_k != isRapid_{k−1}`
 * - extrusion rate: `r = ΔE / len`; both nonzero and differing relatively —
 *   sign flips (retract/unretract) always break
 * - dwell: segment k−1 or k is a Dwell
 * - commands: any command anchored between k−1 and k whose resolved policy
 *   is `HardBreak`
 * - custom: any predicate true for k
 */
std::vector<std::size_t> computeSemanticBreaks(
    const std::vector<GCode::PlanningSegment>& segments,
    const std::vector<GCode::PlanningCommand>& commands,
    const std::vector<std::size_t>& pieceForSegment,
    const SemanticBoundaryConfig& cfg);

} // namespace tether::motion
