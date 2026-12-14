/**
 * @file SemanticBoundaries.cpp
 * @brief G-code-semantic span boundaries (see header)
 */

#include "tether/motion_planner/geometry/SemanticBoundaries.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>
#include <vector>

namespace tether::motion {

namespace {

constexpr double kEps = 1e-12;

using GCode::SegmentMotionType;

std::string toUpper(std::string_view s) {
    std::string out(s);
    for (auto& c : out)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return out;
}

/**3D length of a segment (falls back to segmentLength when set). */
double segmentLengthOf(const GCode::PlanningSegment& seg) {
    if (seg.segmentLength > kEps) return seg.segmentLength;
    const auto& a = seg.start;
    const auto& b = seg.end;
    const double dx = b[0] - a[0];
    const double dy = b[1] - a[1];
    const double dz = b[2] - a[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

/**Extrusion rate ΔE/mm; 0 when the segment does not move. */
double extrusionRateOf(const GCode::PlanningSegment& seg) {
    const double len = segmentLengthOf(seg);
    if (len <= kEps) return 0.0;
    return seg.extrusionDelta / len;
}

bool isCommentText(std::string_view text) {
    for (char c : text) {
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        return c == ';';
    }
    return true;  // empty
}

bool startsWith(const std::string& code, std::string_view prefix) {
    return code.size() >= prefix.size() &&
           code.compare(0, prefix.size(), prefix) == 0;
}

CommandCategory categoryForCode(const std::string& code) {
    static const char* kMotionRelevant[] = {
        "M104", "M109", "M140", "M190", "M84", "M82", "M83",
        "G28", "G30", "G38",
        "SET_PRESSURE_ADVANCE", "SET_HEATER_TEMPERATURE", "TURN_OFF_HEATERS",
    };
    static const char* kAuxiliary[] = {"M106", "M107"};

    for (const char* p : kAuxiliary)
        if (startsWith(code, p)) return CommandCategory::Auxiliary;
    for (const char* p : kMotionRelevant)
        if (startsWith(code, p)) return CommandCategory::MotionRelevant;
    return CommandCategory::MotionRelevant;  // conservative default
}

CommandCategory categoryOf(const std::string& code) {
    if (code.empty()) return CommandCategory::Comment;
    return categoryForCode(code);
}

/**Resolve the policy for an already-uppercased command word. */
CommandAnchorPolicy resolvePolicy(std::string_view codeView,
                                  const CommandBreakPolicy& policy) {
    const std::string code(codeView);
    if (code.empty()) return policy.comments;  // comment or blank line

    // Longest matching prefix wins.
    const CommandAnchorPolicy* best = nullptr;
    std::size_t bestLen = 0;
    for (const auto& [prefix, pol] : policy.byCodePrefix) {
        if (prefix.size() <= bestLen) continue;
        if (!startsWith(code, prefix)) continue;
        best = &pol;
        bestLen = prefix.size();
    }
    if (best) return *best;

    switch (categoryOf(code)) {
        case CommandCategory::Auxiliary: return policy.auxiliary;
        case CommandCategory::Comment: return policy.comments;
        case CommandCategory::MotionRelevant:
        default: return policy.motionRelevant;
    }
}

} // namespace

std::string firstWordOf(std::string_view text) {
    std::size_t i = 0;
    while (i < text.size() &&
           (text[i] == ' ' || text[i] == '\t' || text[i] == '\r'))
        ++i;
    if (i >= text.size() || text[i] == ';') return {};
    std::size_t j = i;
    while (j < text.size() && text[j] != ' ' && text[j] != '\t' &&
           text[j] != '\r' && text[j] != '\n' && text[j] != ';')
        ++j;
    return toUpper(text.substr(i, j - i));
}

CommandCategory classifyCommandText(std::string_view text) {
    if (isCommentText(text)) return CommandCategory::Comment;
    return categoryOf(firstWordOf(text));
}

CommandCategory classifyCommand(const GCode::ParsedCommandLine& parsed) {
    if (!parsed.code.empty()) return categoryOf(toUpper(parsed.code));
    return classifyCommandText(parsed.text);
}

CommandAnchorPolicy anchorPolicyFor(std::string_view text,
                                    const CommandBreakPolicy& policy) {
    return resolvePolicy(firstWordOf(text), policy);
}

CommandAnchorPolicy anchorPolicyForCode(std::string_view code,
                                        const CommandBreakPolicy& policy) {
    return resolvePolicy(toUpper(code), policy);
}

std::vector<std::size_t> computeSemanticBreaks(
    const std::vector<GCode::PlanningSegment>& segments,
    const std::vector<GCode::PlanningCommand>& commands,
    const std::vector<std::size_t>& pieceForSegment,
    const SemanticBoundaryConfig& cfg) {
    std::vector<std::size_t> breaks;
    if (segments.empty()) return breaks;

    auto pieceOf = [&](std::size_t segIndex) -> std::size_t {
        if (segIndex >= pieceForSegment.size()) return kNoPiece;
        return pieceForSegment[segIndex];
    };
    auto addBreak = [&](std::size_t segIndex) {
        const std::size_t p = pieceOf(segIndex);
        if (p != kNoPiece) breaks.push_back(p);
    };

    for (std::size_t k = 1; k < segments.size(); ++k) {
        const auto& prev = segments[k - 1];
        const auto& cur = segments[k];

        // Feed-rate change (the key correctness requirement).
        if (cfg.breakOnFeedRateChange && prev.feedRate > 0.0 &&
            cur.feedRate > 0.0) {
            const double hi = std::max(prev.feedRate, cur.feedRate);
            if (std::abs(cur.feedRate - prev.feedRate) / hi >
                cfg.feedRateRelTolerance) {
                addBreak(k);
            }
        }

        // Rapid ↔ normal transition.
        if (cfg.breakOnRapidTransition && prev.isRapid != cur.isRapid)
            addBreak(k);

        // Extrusion rate change / retraction sign flip.
        if (cfg.breakOnExtrusionRateChange) {
            const double r0 = extrusionRateOf(prev);
            const double r1 = extrusionRateOf(cur);
            if ((r0 > 0.0) != (r1 > 0.0)) {
                // retract ↔ extrude (or either ↔ neutral) — always a break
                if (r0 != 0.0 || r1 != 0.0) addBreak(k);
            } else if (r0 != 0.0 && r1 != 0.0) {
                const double hi = std::max(std::abs(r0), std::abs(r1));
                if (std::abs(r1 - r0) / hi > cfg.extrusionRateRelTolerance)
                    addBreak(k);
            }
        }

        // Dwell on either side.
        if (cfg.breakOnDwell &&
            (prev.motionType == SegmentMotionType::Dwell ||
             cur.motionType == SegmentMotionType::Dwell)) {
            addBreak(k);
        }

        // Custom predicates.
        for (const auto& pred : cfg.custom)
            if (pred && pred(k, cur)) { addBreak(k); break; }
    }

    // Commands anchored between segments (k-1) and k.
    for (const auto& cmd : commands) {
        // Prefer the structured code when the dialect parser ran; otherwise
        // classify from the raw verbatim line.
        const std::string code =
            (cmd.parsed && !cmd.parsed->code.empty())
                ? toUpper(cmd.parsed->code)
                : firstWordOf(cmd.text);
        if (resolvePolicy(code, cfg.commands) ==
            CommandAnchorPolicy::HardBreak)
            addBreak(cmd.afterSegmentIndex);
    }

    std::sort(breaks.begin(), breaks.end());
    breaks.erase(std::unique(breaks.begin(), breaks.end()), breaks.end());
    return breaks;
}

} // namespace tether::motion
