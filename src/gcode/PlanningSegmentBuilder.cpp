/**
 * @file PlanningSegmentBuilder.cpp
 * @brief Convert G-code text into PlanningSegments using the Interpreter
 */

#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/gcode/GCodeInterpreter.hpp"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <set>
#include <sstream>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace GCode {

namespace {

/**
 * G-code values consumed by the parser whose modal semantics are already
 * baked into the emitted machine coordinates or normalized by downstream
 * consumers. They are NEVER passthrough candidates: re-emitting them
 * verbatim would re-interpret the exporter's absolute millimetre words
 * under the wrong units/distance/feed/E-mode/coordinate frame.
 *
 * Covers: motion family no-ops (G0-G9 incl. spline variants), polar
 * modes, units (G20/G21), arc plane (G17-G19), canned-cycle/modal
 * machinery (G65-G67, G73, G80-G89, G98/G99), WCS/offset/rotation/scale
 * selects and sets (G10, G50-G59 incl. extended WCS, G92 family, G68/G69),
 * non-modal machine-coordinate prefix (G53), and modal motion/feed state
 * (G90/G91, G90.1/G91.1, G93-G95).
 */
bool isConsumedGCode(double g) {
    static const std::set<double> kConsume = {
        0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 5.1, 5.2, 5.3, 6.0, 7.0, 8.0, 9.0,
        10.0, 12.0, 13.0,
        17.0, 18.0, 19.0, 20.0, 21.0,
        50.0, 51.0, 52.0, 53.0,
        54.0, 55.0, 56.0, 57.0, 58.0, 59.0,
        54.1, 54.2, 54.3, 55.1, 55.2, 55.3,
        56.1, 56.2, 56.3, 57.1, 57.2, 57.3,
        58.1, 58.2, 58.3, 59.1, 59.2, 59.3,
        65.0, 66.0, 67.0, 68.0, 69.0,
        73.0, 80.0, 81.0, 82.0, 83.0, 84.0, 85.0, 86.0, 87.0, 88.0, 89.0,
        90.0, 91.0, 90.1, 91.1,
        92.0, 92.1, 92.2, 92.3,
        93.0, 94.0, 95.0, 98.0, 99.0,
    };
    return kConsume.count(g) != 0;
}

/** M-codes consumed by the parser: E-axis mode only (output picks one). */
bool isConsumedMCode(double m) { return m == 82.0 || m == 83.0; }

/**
 * Action G-codes whose interpreter-produced segments model a machine
 * action (homing via stored reference, probing) rather than intended
 * path motion. Their segments are suppressed and the verbatim command
 * is preserved for re-emission so the real machine performs the action.
 */
bool isSuppressedActionGCode(double g) {
    return g == 28.0 || g == 30.0 ||
           g == 38.2 || g == 38.3 || g == 38.4 || g == 38.5;
}

/**
 * Parse one whitespace-separated token as a G/M/O command word.
 * @return 'G', 'M', 'O' on success, 0 otherwise. @p value receives the
 *         numeric code (e.g. 38.2 for "G38.2").
 */
char parseCommandToken(std::string_view tok, double& value) {
    if (tok.size() < 2) return 0;
    const char c0 = static_cast<char>(std::toupper(
        static_cast<unsigned char>(tok[0])));
    const char c1 = tok[1];
    const bool numeric = std::isdigit(static_cast<unsigned char>(c1)) ||
                         c1 == '.';
    if (!numeric) return 0;
    if (c0 != 'G' && c0 != 'M' && c0 != 'O') return 0;
    // The numeric part must consume the whole token — guards against
    // malformed words like "G1X10" being misparsed as a bare G1.
    const char* begin = tok.data() + 1;
    char* end = nullptr;
    const double v = std::strtod(begin, &end);
    if (end == begin ||
        static_cast<std::size_t>(end - begin) != tok.size() - 1) {
        return 0;
    }
    value = v;
    return c0;
}

/** True when the FIRST command token of @p stripped is a suppressed
 *  action G-code (G28/G30/G38.x). */
bool firstTokenIsSuppressedAction(std::string_view stripped) {
    std::size_t i = stripped.find_first_not_of(" \t\r");
    if (i == std::string_view::npos) return false;
    std::size_t j = i;
    while (j < stripped.size() && stripped[j] != ' ' &&
           stripped[j] != '\t' && stripped[j] != '\r') ++j;
    double value = 0.0;
    const char kind = parseCommandToken(stripped.substr(i, j - i), value);
    return kind == 'G' && isSuppressedActionGCode(value);
}

/**
 * True when @p stripped contains ANY consumed G/M code token or an
 * O-code (subprogram) token. Scans every token so mixed lines such as
 * "M106 S255 G91" cannot smuggle a modal word into passthrough output.
 */
bool lineHasConsumedCode(std::string_view stripped) {
    std::size_t i = 0;
    while (i < stripped.size()) {
        while (i < stripped.size() &&
               (stripped[i] == ' ' || stripped[i] == '\t' ||
                stripped[i] == '\r')) ++i;
        std::size_t j = i;
        while (j < stripped.size() && stripped[j] != ' ' &&
               stripped[j] != '\t' && stripped[j] != '\r') ++j;
        if (j > i) {
            double value = 0.0;
            const char kind =
                parseCommandToken(stripped.substr(i, j - i), value);
            if (kind == 'G' && isConsumedGCode(value)) return true;
            if (kind == 'M' && isConsumedMCode(value)) return true;
            if (kind == 'O') return true;
        }
        i = j;
    }
    return false;
}

std::string trimLine(std::string_view s) {
    std::size_t a = s.find_first_not_of(" \t\r");
    if (a == std::string_view::npos) return {};
    std::size_t b = s.find_last_not_of(" \t\r");
    return std::string(s.substr(a, b - a + 1));
}

/** Word-initial letters that can carry motion/modal meaning on a line
 *  WITHOUT an explicit G-code: axis words (XYZ + rotary ABC), arc/feed
 *  parameters (IJK, F, R) and UVW tool offsets. A letter only counts
 *  when immediately followed by a numeric start — this rejects Klipper
 *  `NAME=value` parameters like `ADVANCE=0.04` ('A'+'D') and bare
 *  command words like `SET_PRESSURE_ADVANCE` ('S'+'E'). */
bool isInterpreterWordLetter(char c) {
    switch (c) {
        case 'X': case 'Y': case 'Z':
        case 'E': case 'I': case 'J': case 'K':
        case 'F': case 'R':
        case 'A': case 'B': case 'C':
        case 'U': case 'V': case 'W':
            return true;
        default:
            return false;
    }
}

/**
 * True when @p stripped (comment-stripped line content) can influence
 * the RS274 interpreter: it carries a G- or O-code token, or a bare
 * parameter word the interpreter could read as modal motion/feed state.
 * M-code-only lines return false — no M-code produces motion segments
 * (E-mode is tracked by the builder's own E pass, not the interpreter),
 * so they are always safe to blank for the tolerant retry.
 */
bool lineNeedsInterpreter(std::string_view stripped) {
    std::size_t i = 0;
    while (i < stripped.size()) {
        while (i < stripped.size() &&
               (stripped[i] == ' ' || stripped[i] == '\t' ||
                stripped[i] == '\r')) ++i;
        std::size_t j = i;
        while (j < stripped.size() && stripped[j] != ' ' &&
               stripped[j] != '\t' && stripped[j] != '\r') ++j;
        if (j > i) {
            const std::string_view tok = stripped.substr(i, j - i);
            double value = 0.0;
            const char kind = parseCommandToken(tok, value);
            if (kind == 'G' || kind == 'O') return true;
            if (tok.size() > 1 &&
                isInterpreterWordLetter(static_cast<char>(std::toupper(
                    static_cast<unsigned char>(tok[0]))))) {
                const char c1 = tok[1];
                if (std::isdigit(static_cast<unsigned char>(c1)) ||
                    c1 == '+' || c1 == '-' || c1 == '.') {
                    return true;
                }
            }
        }
        i = j;
    }
    return false;
}

/** Strip `;`/`%` comments and parenthesized text, same rule the
 *  block-metadata scan uses. */
std::string stripCommentsForScan(const std::string& line) {
    std::string stripped;
    bool inParen = false;
    for (char c : line) {
        if (c == '(') { inParen = true; continue; }
        if (c == ')') { inParen = false; continue; }
        if (c == ';' || c == '%') break;
        if (!inParen) stripped += c;
    }
    return stripped;
}

/**
 * True when @p stripped contains a "bare word": an alphabetic token
 * that is a word letter WITHOUT a numeric value (e.g. the `X`/`Y` in
 * Klipper-style `G28 X Y` partial homing). Strict RS274 parsers reject
 * such lines with "missing value after word letter". Command tokens
 * (G/M/O + number) and valued words (letter + digit/sign/dot) are
 * exempt; `NAME=value` Klipper parameters also count as bare words,
 * which is harmless because those lines are blanked regardless.
 */
bool hasBareParamWord(std::string_view stripped) {
    std::size_t i = 0;
    while (i < stripped.size()) {
        while (i < stripped.size() &&
               (stripped[i] == ' ' || stripped[i] == '\t' ||
                stripped[i] == '\r')) ++i;
        std::size_t j = i;
        while (j < stripped.size() && stripped[j] != ' ' &&
               stripped[j] != '\t' && stripped[j] != '\r') ++j;
        if (j > i) {
            const std::string_view tok = stripped.substr(i, j - i);
            double value = 0.0;
            if (parseCommandToken(tok, value) == 0 &&
                std::isalpha(static_cast<unsigned char>(tok[0]))) {
                const bool valued =
                    tok.size() > 1 &&
                    (std::isdigit(static_cast<unsigned char>(tok[1])) ||
                     tok[1] == '+' || tok[1] == '-' || tok[1] == '.');
                if (!valued) return true;
            }
        }
        i = j;
    }
    return false;
}

/** Action-family G-codes (homing G28.x/G30.x, probing G38.x) whose
 *  parameter words may legally appear WITHOUT values in Klipper
 *  dialect (`G28 X Y` homes only X and Y). */
bool isActionFamilyGCode(double g) {
    return (g >= 28.0 && g < 29.0) || (g >= 30.0 && g < 31.0) ||
           (g >= 38.2 && g < 38.6);
}

/** True when the FIRST command token of @p stripped is an action-family
 *  G-code carrying bare (valueless) parameter words — unparseable for
 *  the strict RS274 interpreter but meaningful to Klipper firmware. */
bool firstTokenIsBareActionLine(std::string_view stripped) {
    std::size_t i = stripped.find_first_not_of(" \t\r");
    if (i == std::string_view::npos) return false;
    std::size_t j = i;
    while (j < stripped.size() && stripped[j] != ' ' &&
           stripped[j] != '\t' && stripped[j] != '\r') ++j;
    double value = 0.0;
    const char kind = parseCommandToken(stripped.substr(i, j - i), value);
    return kind == 'G' && isActionFamilyGCode(value) &&
           hasBareParamWord(stripped);
}

/**
 * Produce a copy of @p gcodeText with every line blanked that cannot
 * carry RS274 interpreter semantics (Klipper `SET_*`/module commands,
 * `NAME=value` assignments, M-code-only lines, tool selects, ...).
 * Blanked lines become empty lines so 1-based line numbering — and
 * therefore command anchoring — is preserved exactly. Returns the
 * input unchanged when nothing needed blanking.
 */
std::string sanitizeGcodeForInterpreter(const std::string& gcodeText) {
    std::istringstream in(gcodeText);
    std::ostringstream out;
    std::string line;
    bool changed = false;
    while (std::getline(in, line)) {
        const std::string stripped = stripCommentsForScan(line);
        bool hasContent = false;
        for (char c : stripped) {
            if (!std::isspace(static_cast<unsigned char>(c))) {
                hasContent = true;
                break;
            }
        }
        if (hasContent &&
            (firstTokenIsBareActionLine(stripped) ||
             !lineNeedsInterpreter(stripped))) {
            out << "\n";
            changed = true;
        } else {
            out << line << "\n";
        }
    }
    return changed ? out.str() : gcodeText;
}

} // namespace

// ── Type mapping ─────────────────────────────────────────────────────────────

SegmentMotionType PlanningSegmentBuilder::mapMotionType(MotionSegment::Type type) {
    switch (type) {
        case MotionSegment::Type::RAPID:       return SegmentMotionType::Rapid;
        case MotionSegment::Type::LINEAR:      return SegmentMotionType::Linear;
        case MotionSegment::Type::ARC_CW:      return SegmentMotionType::ArcCW;
        case MotionSegment::Type::ARC_CCW:     return SegmentMotionType::ArcCCW;
        case MotionSegment::Type::SPLINE:      return SegmentMotionType::CubicSpline;
        case MotionSegment::Type::NURBS:       return SegmentMotionType::NURBS;
        case MotionSegment::Type::DWELL:       return SegmentMotionType::Dwell;
        case MotionSegment::Type::PROBE:       return SegmentMotionType::Linear;
        default:                               return SegmentMotionType::Linear;
    }
}

InterpolationPlane PlanningSegmentBuilder::mapPlane(Plane plane) {
    switch (plane) {
        case Plane::ZX: return InterpolationPlane::XZ;
        case Plane::YZ: return InterpolationPlane::YZ;
        case Plane::XY:
        default:        return InterpolationPlane::XY;
    }
}

// ── Main entry point ─────────────────────────────────────────────────────────

PlanningSegmentResult PlanningSegmentBuilder::fromText(
    const std::string& gcodeText)
{
    return fromText(gcodeText, InterpreterConfig{});
}

PlanningSegmentResult PlanningSegmentBuilder::fromText(
    const std::string& gcodeText,
    const InterpreterConfig& config)
{
    PlanningSegmentResult result;

    // Run the RS274 interpreter over the source text, collecting
    // MotionSegments via callback. Factored into a lambda so the
    // tolerant retry below can re-run on sanitized input.
    double blendTolerance = 0.0;
    const auto runInterpreter =
        [&](const std::string& text, std::vector<MotionSegment>& segsOut,
            Position& posOut, double& blendOut) -> Error {
        Interpreter interpreter(config);
        interpreter.setEmitArcSegments(true);
        interpreter.setMotionCallback(
            [&segsOut](const MotionSegment& seg) {
                segsOut.push_back(seg);
                return Error{};
            });
        Error loadErr = interpreter.loadString(text);
        if (!loadErr.ok()) return loadErr;
        // Capture initial position BEFORE running.
        posOut = interpreter.getCurrentPosition();
        const Error runError = interpreter.run();
        // Modal blend tolerance (G64 P) — read after the run, matching
        // the previous behaviour of sampling the final machine state.
        blendOut = interpreter.getMachineState().blendTolerance;
        return runError;
    };

    std::vector<MotionSegment> motionSegments;
    Position currentPos;
    Error runErr =
        runInterpreter(gcodeText, motionSegments, currentPos,
                       blendTolerance);

    if (!runErr.ok()) {
        // Tolerant retry: the RS274 interpreter aborts on the first line
        // it cannot parse (Klipper SET_* commands, NAME=value assignments,
        // extended syntax). Those lines are non-motion by definition and
        // are preserved verbatim as passthrough commands anyway, so
        // blanking them loses nothing. Blanking preserves line numbers,
        // keeping command anchoring exact. A second failure is reported
        // honestly — e.g. an undefined G65 macro whose expansion the
        // interpreter genuinely cannot model.
        const std::string sanitized = sanitizeGcodeForInterpreter(gcodeText);
        if (sanitized != gcodeText) {
            std::vector<MotionSegment> retrySegs;
            Position retryPos;
            double retryBlend = 0.0;
            const Error retryErr =
                runInterpreter(sanitized, retrySegs, retryPos, retryBlend);
            if (retryErr.ok()) {
                motionSegments = std::move(retrySegs);
                currentPos = retryPos;
                blendTolerance = retryBlend;
                runErr = Error{};
            }
        }
        if (!runErr.ok()) {
            result.error = runErr;
            return result;
        }
    }

    // Also build block metadata by re-parsing the text line by line.
    // The Interpreter doesn't expose per-block metadata directly, so we
    // track line numbers and g-code text from the source.
    //
    // Every source line is additionally recorded in `scannedLines` so the
    // non-motion passthrough classification below sees comment-only lines
    // and blank lines exactly once, in order.
    struct ScannedLine {
        int32_t lineNumber = 0;
        bool hasContent = false;
        std::string text;     // trimmed raw line (verbatim passthrough text)
        std::string stripped; // comment-stripped (classification input)
    };
    std::vector<ScannedLine> scannedLines;
    scannedLines.reserve(1024);

    std::unordered_set<int32_t> motionLineNumbers;
    motionLineNumbers.reserve(motionSegments.size() * 2 + 16);
    for (const auto& mseg : motionSegments) {
        if (mseg.lineNumber > 0) motionLineNumbers.insert(mseg.lineNumber);
    }

    std::unordered_map<int, int32_t> lineToBlock;
    {
        std::istringstream stream(gcodeText);
        std::string line;
        int32_t blockIndex = 0;
        int lineNumber = 0;
        while (std::getline(stream, line)) {
            ++lineNumber;

            // Strip comment
            std::string stripped;
            bool inParen = false;
            for (char c : line) {
                if (c == '(') { inParen = true; continue; }
                if (c == ')') { inParen = false; continue; }
                if (c == ';' || c == '%') break;
                if (!inParen) stripped += c;
            }

            // Skip blank/comment-only lines
            bool hasContent = false;
            for (char c : stripped) {
                if (!std::isspace(static_cast<unsigned char>(c))) {
                    hasContent = true;
                    break;
                }
            }

            ScannedLine sl;
            sl.lineNumber = lineNumber;
            sl.hasContent = hasContent;
            sl.text = trimLine(line);
            sl.stripped = stripped;
            scannedLines.push_back(std::move(sl));

            if (!hasContent) continue;

            // Determine motion type from the first G-code word
            uint8_t motionType = 255; // non-motion default
            for (size_t i = 0; i < stripped.size(); ++i) {
                char c = std::toupper(static_cast<unsigned char>(stripped[i]));
                if (c == 'G') {
                    // Parse the number after G
                    size_t j = i + 1;
                    while (j < stripped.size() && (std::isdigit(static_cast<unsigned char>(stripped[j])) ||
                           stripped[j] == '.')) ++j;
                    if (j > i + 1) {
                        double gval = std::atof(stripped.c_str() + i + 1);
                        int gvalInt = static_cast<int>(gval);
                        if (gvalInt == 0) motionType = 0;
                        else if (gvalInt == 1) motionType = 1;
                        else if (gvalInt == 2) motionType = 2;
                        else if (gvalInt == 3) motionType = 3;
                    }
                    break; // Only check first G-code
                }
            }

            BlockMetadata blk;
            blk.blockIndex = blockIndex++;
            blk.lineNumber = lineNumber;
            blk.motionType = motionType;
            lineToBlock[lineNumber] = blk.blockIndex;
            // Trim leading whitespace from the stripped text
            size_t start = stripped.find_first_not_of(" \t");
            if (start != std::string::npos)
                blk.gcodeText = stripped.substr(start);
            result.blocks.push_back(std::move(blk));
        }
    }

    // ── Non-motion passthrough classification ────────────────────────────
    // Every source line that did not produce a motion segment and is not
    // a consumed modal/state word becomes a PlanningCommand, preserved
    // verbatim for re-emission. Action commands (G28/G30/G38.x) additionally
    // suppress their interpreter-modelled segments: the real machine
    // performs the action when the command is re-emitted downstream.
    std::unordered_set<int32_t> suppressedLineNumbers;
    std::vector<PlanningCommand> commands;
    for (const auto& sl : scannedLines) {
        if (!sl.hasContent) {
            // Comment-only lines (and stray '%' delimiters) carry no
            // machine semantics but are preserved verbatim — slicers rely
            // on markers like ';LAYER_CHANGE' downstream.
            if (!sl.text.empty()) {
                commands.push_back({sl.lineNumber, sl.text, 0});
            }
            continue;
        }
        if (motionLineNumbers.count(sl.lineNumber)) {
            if (firstTokenIsSuppressedAction(sl.stripped)) {
                suppressedLineNumbers.insert(sl.lineNumber);
                commands.push_back({sl.lineNumber, sl.text, 0});
            }
            continue;
        }
        if (lineHasConsumedCode(sl.stripped)) continue;
        commands.push_back({sl.lineNumber, sl.text, 0});
    }

    // Convert MotionSegments → PlanningSegments
    // MotionSegments don't carry start position; track from initial position.
    // currentPos was captured before run() above.

    // E-axis tracking: parse the G-code text to extract E values per line.
    // The Interpreter doesn't track E in MotionSegment, so we re-parse
    // to find E words and match them to segments by line number.
    // Modal state for E tracking:
    bool absoluteExtrude = true;  // M82 (absolute E), vs M83 (relative E)
    double currentE = 0.0;        // current extruder position (mm)
    double unitScaleE = 1.0;      // E axis doesn't use unit scale (always mm)

    // Build a map: lineNumber → E value (absolute or relative as per modal)
    std::unordered_map<int, double> lineToEdelta;
    {
        std::istringstream stream(gcodeText);
        std::string line;
        int lineNumber = 0;
        bool localAbsoluteExtrude = true;
        double localCurrentE = 0.0;
        bool localUnitsMm = true;
        while (std::getline(stream, line)) {
            ++lineNumber;

            // Strip comment
            std::string stripped;
            bool inParen = false;
            for (char c : line) {
                if (c == '(') { inParen = true; continue; }
                if (c == ')') { inParen = false; continue; }
                if (c == ';' || c == '%') break;
                if (!inParen) stripped += c;
            }

            // Check for M82/M83 (extruder mode)
            if (stripped.find("M82") != std::string::npos ||
                stripped.find("m82") != std::string::npos) {
                localAbsoluteExtrude = true;
            }
            if (stripped.find("M83") != std::string::npos ||
                stripped.find("m83") != std::string::npos) {
                localAbsoluteExtrude = false;
            }

            // Check for G20/G21 (units)
            if (stripped.find("G20") != std::string::npos ||
                stripped.find("g20") != std::string::npos) {
                localUnitsMm = false;
            }
            if (stripped.find("G21") != std::string::npos ||
                stripped.find("g21") != std::string::npos) {
                localUnitsMm = true;
            }

            // Check for G92 E (reset E)
            if (stripped.find("G92") != std::string::npos ||
                stripped.find("g92") != std::string::npos) {
                // Find E word
                for (size_t i = 0; i < stripped.size(); ++i) {
                    char c = std::toupper(static_cast<unsigned char>(stripped[i]));
                    if (c == 'E') {
                        size_t j = i + 1;
                        while (j < stripped.size() && (std::isdigit(static_cast<unsigned char>(stripped[j])) ||
                               stripped[j] == '.' || stripped[j] == '-' || stripped[j] == '+')) ++j;
                        if (j > i + 1) {
                            localCurrentE = std::atof(stripped.c_str() + i + 1);
                        }
                        break;
                    }
                }
            }

            // Find E word for motion lines (G0/G1/G2/G3)
            bool isMotion = false;
            for (size_t i = 0; i < stripped.size(); ++i) {
                char c = std::toupper(static_cast<unsigned char>(stripped[i]));
                if (c == 'G') {
                    size_t j = i + 1;
                    while (j < stripped.size() && (std::isdigit(static_cast<unsigned char>(stripped[j])) ||
                           stripped[j] == '.')) ++j;
                    if (j > i + 1) {
                        int gval = static_cast<int>(std::atof(stripped.c_str() + i + 1));
                        if (gval >= 0 && gval <= 3) isMotion = true;
                    }
                    break;
                }
            }

            if (isMotion) {
                for (size_t i = 0; i < stripped.size(); ++i) {
                    char c = std::toupper(static_cast<unsigned char>(stripped[i]));
                    if (c == 'E') {
                        size_t j = i + 1;
                        while (j < stripped.size() && (std::isdigit(static_cast<unsigned char>(stripped[j])) ||
                               stripped[j] == '.' || stripped[j] == '-' || stripped[j] == '+')) ++j;
                        if (j > i + 1) {
                            double eVal = std::atof(stripped.c_str() + i + 1);
                            double eDelta = 0.0;
                            if (localAbsoluteExtrude) {
                                eDelta = eVal - localCurrentE;
                            } else {
                                eDelta = eVal;
                            }
                            localCurrentE += eDelta;
                            lineToEdelta[lineNumber] = eDelta;
                        }
                        break;
                    }
                }
            }
        }
    }

    // (keptSegmentIndex, suppressingLineNumber) pairs: a kept segment whose
    // start does not continue the previous kept segment's end because
    // action-command segments (G28/G30/G38.x) were suppressed in between.
    std::vector<std::pair<std::size_t, int32_t>> gapBridges;
    int32_t pendingGapLine = -1;

    for (const auto& mseg : motionSegments) {
        // Suppressed action commands: keep the position chain consistent
        // for the next kept segment, but emit no PlanningSegment. The
        // verbatim command is re-emitted downstream where the real
        // machine performs the action.
        if (suppressedLineNumbers.count(mseg.lineNumber)) {
            currentPos = mseg.endPosition;
            pendingGapLine = mseg.lineNumber;
            continue;
        }

        PlanningSegment pseg;
        pseg.start = currentPos;
        pseg.end = mseg.endPosition;
        pseg.motionType = mapMotionType(mseg.type);
        pseg.feedRate = mseg.feedRate;
        pseg.isRapid = (mseg.type == MotionSegment::Type::RAPID);
        pseg.sourceLineNumber = mseg.lineNumber;
        /* Source block index via the segment's 1-based source line;
           -1 when the line produced no metadata block. */
        {
            const auto it = lineToBlock.find(mseg.lineNumber);
            pseg.blockIndex = (it != lineToBlock.end()) ? it->second : -1;
        }

        // Arc geometry
        if (mseg.type == MotionSegment::Type::ARC_CW ||
            mseg.type == MotionSegment::Type::ARC_CCW) {
            // ArcParams has absolute center; PlanningSegment.center is also absolute
            pseg.center = mseg.arc.center;
            pseg.arcRadius = mseg.arc.radius;
            pseg.arcSweep = mseg.arc.sweepAngle;
            pseg.plane = mapPlane(mseg.arc.plane);

            // Segment length = |sweep| * radius
            if (pseg.arcRadius > 1e-9) {
                pseg.segmentLength = std::abs(pseg.arcSweep) * pseg.arcRadius;
            }
        } else if (mseg.type == MotionSegment::Type::SPLINE) {
            // G5/G5.1 spline: copy the Bézier control points. A G5.1
            // quadratic emits splinePoints[2] == [3] (both equal the
            // target); represent it with the 3 distinct points so the
            // downstream converter can build a degree-2 Bézier.
            pseg.controlPoints.assign(mseg.splinePoints.begin(),
                                      mseg.splinePoints.end());
            const auto& sp = mseg.splinePoints;
            const auto coincide = [](const auto& a, const auto& b) {
                return std::abs(a[0] - b[0]) < 1e-9 &&
                       std::abs(a[1] - b[1]) < 1e-9 &&
                       std::abs(a[2] - b[2]) < 1e-9;
            };
            if (coincide(sp[2], sp[3])) {
                pseg.motionType = SegmentMotionType::QuadraticSpline;
                pseg.controlPoints.erase(pseg.controlPoints.begin() + 2);
            }
            pseg.segmentLength = currentPos.linearDistance(mseg.endPosition);
        } else {
            // Linear / rapid
            pseg.segmentLength = currentPos.linearDistance(mseg.endPosition);
        }

        // Blend tolerance from interpreter modal state.
        pseg.blendTolerance = blendTolerance;

        // E-axis delta: look up by source line number.
        // The MotionSegment.lineNumber is 1-based (sourceLineNumber).
        // Store E delta in exitVelocity (repurposed for visualization).
        auto eIt = lineToEdelta.find(mseg.lineNumber);
        if (eIt != lineToEdelta.end()) {
            pseg.exitVelocity = eIt->second;  // E delta (mm)
            pseg.extrusionDelta = eIt->second;
        } else {
            pseg.exitVelocity = 0.0;
            pseg.extrusionDelta = 0.0;
        }

        // Compute segment time from feed rate.
        // For dwell segments, use the dwell duration from the G4 command
        // (stored in mseg.duration) instead of computing from feed rate.
        if (mseg.type == MotionSegment::Type::DWELL) {
            pseg.segmentTime = mseg.duration;
        } else {
            pseg.computeTimeFromFeedRate();
        }

        result.segments.push_back(std::move(pseg));
        if (pendingGapLine >= 0) {
            gapBridges.emplace_back(result.segments.size() - 1,
                                    pendingGapLine);
            pendingGapLine = -1;
        }
        currentPos = mseg.endPosition;
    }

    // ── Discontinuity bridges ────────────────────────────────────────────
    // Where suppressed action-command segments opened a position gap,
    // insert a synthetic rapid PlanningSegment so the exported path stays
    // a continuous polyline. The bridge is tagged with the suppressing
    // command's source line so downstream ordering stays correct; it
    // carries no feed limit (feedRate 0 → planner maximum).
    if (!gapBridges.empty()) {
        std::vector<PlanningSegment> bridged;
        bridged.reserve(result.segments.size() + gapBridges.size());
        std::size_t gapIdx = 0;
        for (std::size_t i = 0; i < result.segments.size(); ++i) {
            if (gapIdx < gapBridges.size() &&
                gapBridges[gapIdx].first == i && !bridged.empty()) {
                const PlanningSegment& prev = bridged.back();
                const PlanningSegment& cur = result.segments[i];
                const double dist =
                    prev.end.linearDistance(cur.start);
                if (dist > 1e-9) {
                    PlanningSegment bridge;
                    bridge.start = prev.end;
                    bridge.end = cur.start;
                    bridge.motionType = SegmentMotionType::Linear;
                    bridge.feedRate = 0.0;
                    bridge.isRapid = true;
                    bridge.blockIndex = -1;
                    bridge.sourceLineNumber = gapBridges[gapIdx].second;
                    bridge.segmentLength = dist;
                    bridge.computeTimeFromFeedRate();
                    bridged.push_back(std::move(bridge));
                }
                ++gapIdx;
            }
            bridged.push_back(std::move(result.segments[i]));
        }
        result.segments = std::move(bridged);
    }

    // ── Command anchoring ────────────────────────────────────────────────
    // afterSegmentIndex = number of PlanningSegments preceding the
    // command's source line. Commands are already in lineNumber order;
    // segments carry sourceLineNumber (bridge segments reuse the
    // suppressing command's line so a command never lands *after* its own
    // bridge). Non-monotonic source lines (e.g. macro expansion) degrade
    // to a best-effort approximation.
    {
        std::vector<int32_t> segLines;
        segLines.reserve(result.segments.size());
        for (const auto& s : result.segments) {
            segLines.push_back(s.sourceLineNumber);
        }
        std::size_t segIdx = 0;
        for (auto& cmd : commands) {
            while (segIdx < segLines.size() &&
                   segLines[segIdx] >= 0 && segLines[segIdx] < cmd.lineNumber) {
                ++segIdx;
            }
            cmd.afterSegmentIndex = segIdx;
        }
    }
    result.commands = std::move(commands);

    return result;
}

} // namespace GCode
