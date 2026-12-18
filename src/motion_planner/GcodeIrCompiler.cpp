/**
 * @file GcodeIrCompiler.cpp
 * @brief Windowed whole-file G-code → TMIR compiler implementation.
 *
 * Compiled into `tether_motion_planner` for layering reasons (the driver
 * sits above both the velocity planner and `tether_export`; motion_planner
 * already depends on export, the reverse would be circular).
 */

#include "tether/export/GcodeIrCompiler.hpp"

#include "tether/export/GcodeStatistics.hpp"
#include "tether/export/MotionIRCompiler.hpp"
#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/gcode/GCodeInterpreter.hpp"
#include "tether/motion_planner/PathAdapter.hpp"
#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"
#include "tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp"
#include "tether/motion_planner/analytical/extrusion/AnalyticalExtrusionTypes.hpp"
#include "tether/klipper/motion/MotionIRExport.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <sys/resource.h>
#include <unordered_map>
#include <unordered_set>

namespace GCodeExport {

namespace {

using Clock = std::chrono::steady_clock;

double elapsedS(Clock::time_point since) {
    return std::chrono::duration<double>(Clock::now() - since).count();
}

std::size_t peakRssBytes() {
    struct rusage u;
    getrusage(RUSAGE_SELF, &u);
    return static_cast<std::size_t>(u.ru_maxrss) * 1024;
}

} // namespace

GcodeIrCompileResult compileGcodeToIr(std::string_view gcodeText,
                                      const GcodeIrCompileOptions& options) {
    using MotionPlanner::KinematicLimits;
    using MotionPlanner::PathAdapter;
    using MotionPlanner::analytical::CostWeights;
    using MotionPlanner::analytical::ParetoTimeEnergyOptimalVelocityPlanner;
    using MotionPlanner::analytical::extrusion::ExtrusionTrajectory;

    GcodeIrCompileResult result;
    if (options.windowSegments == 0) {
        result.error = "windowSegments must be positive";
        return result;
    }

    // ── filter + parse ───────────────────────────────────────────────────
    std::string filtered = filterKlipperExtendedCommands(gcodeText);
    GCode::InterpreterConfig cfg;
    cfg.maxProgramSize = std::size_t{1} << 30;
    auto parseResult = GCode::PlanningSegmentBuilder::fromText(filtered, cfg);
    if (!parseResult.error.ok()) {
        GCode::InterpreterConfig retryCfg;
        retryCfg.stopOnError = false;
        retryCfg.maxProgramSize = std::size_t{1} << 30;
        auto retry = GCode::PlanningSegmentBuilder::fromText(filtered, retryCfg);
        if (!retry.segments.empty())
            parseResult = std::move(retry);
    }
    filtered.clear();
    filtered.shrink_to_fit();
    if (parseResult.segments.empty()) {
        result.error = "no motion segments";
        return result;
    }

    computeCornerDeviationStamps(parseResult.segments);
    const double globalRatio = averageExtrusionRatio(parseResult.segments);
    computeExtruderSpeeds(parseResult.segments);

    auto& segments = parseResult.segments;
    const std::size_t windowCount =
        (segments.size() + options.windowSegments - 1) / options.windowSegments;

    // ── channel table: X Y Z E0_raw E0_pa ────────────────────────────────
    result.document.channels = {
        {"X", IrChannelKind::Cartesian},
        {"Y", IrChannelKind::Cartesian},
        {"Z", IrChannelKind::Cartesian},
        {"E0_raw", IrChannelKind::Extruder},
        {"E0_pa", IrChannelKind::Extruder},
    };
    result.document.extrusionCompensated = true;
    result.document.certification.assign(5, IrChannelCertification{});

    double eOffset = 0.0;
    double timeBase = 0.0;  // accumulated print time (reporting only)

    for (std::size_t w = 0; w < windowCount; ++w) {
        if (options.progress)
            options.progress("window", w, windowCount);
        GcodeIrWindowStats wstats;

        const std::size_t begin = w * options.windowSegments;
        const std::size_t end = std::min(begin + options.windowSegments, segments.size());
        std::vector<GCode::PlanningSegment> window(
            segments.begin() + begin, segments.begin() + end);
        wstats.segments = window.size();

        // ── per-window path ──────────────────────────────────────────────
        std::optional<tether::motion::PlanningSegmentNurbsResult> nurbsResult;
        try {
            if (options.recompressToleranceMm >= 0.0) {
                tether::motion::SegmentRecompressOptions rcOpts;
                rcOpts.enabled = true;
                rcOpts.tolerance = options.recompressToleranceMm;
                rcOpts.maxThreads = options.recompressThreads;
                nurbsResult = tether::motion::piecewiseNurbsFromSegments(window, rcOpts);
            } else {
                nurbsResult = tether::motion::piecewiseNurbsFromSegments(window);
            }
        } catch (const std::exception& e) {
            result.error = std::string("NURBS construction failed in window ")
                         + std::to_string(w) + ": " + e.what();
            return result;
        }
        wstats.pathPieces = nurbsResult->path.numPieces();

        // Junction arc lengths before the path moves into the adapter.
        std::vector<double> junctionArcLengths;
        {
            double acc = 0.0;
            const std::size_t nPieces = nurbsResult->path.numPieces();
            junctionArcLengths.reserve(nPieces > 0 ? nPieces - 1 : 0);
            for (std::size_t i = 0; i + 1 < nPieces; ++i) {
                acc += nurbsResult->path.piece(i).length();
                junctionArcLengths.push_back(acc);
            }
        }

        PathAdapter<3, double> pathAdapter(std::move(nurbsResult->path));
        nurbsResult.reset();

        // ── per-window plan ──────────────────────────────────────────────
        KinematicLimits<3, double> limits;
        limits.path.maxPathVelocity = options.maxVelocityMmS;
        limits.path.maxPathAcceleration = options.maxAccelerationMmS2;
        limits.path.maxPathJerk = options.maxJerkMmS3;
        limits.path.jerkLimitEnabled = (options.maxJerkMmS3 > 0.0);
        for (int i = 0; i < 3; ++i) {
            limits.axis.maxVelocity[i] = options.maxVelocityMmS;
            limits.axis.maxAcceleration[i] = options.maxAccelerationMmS2;
            limits.axis.maxJerk[i] = options.maxJerkMmS3;
        }
        limits.axis.jerkLimitEnabled = limits.path.jerkLimitEnabled;

        double feedRate = options.maxVelocityMmS;
        for (const auto& seg : window) {
            if (seg.feedRate > 0.0) {
                feedRate = std::min(feedRate, seg.feedRate / 60.0);
                break;
            }
        }

        const bool first = (w == 0);
        const bool last = (w + 1 == windowCount);
        const double startV = first ? 0.0 : options.boundaryVelocityMmS;
        const double endV = last ? 0.0 : options.boundaryVelocityMmS;

        CostWeights weights;
        weights.w_t = 1.0;
        weights.w_a = 0.0;
        ParetoTimeEnergyOptimalVelocityPlanner<3, double> profiler(limits, weights);
        const auto planStart = Clock::now();
        profiler.computeProfile(pathAdapter, feedRate, startV, endV, 20000);
        wstats.planSeconds = elapsedS(planStart);

        auto wss = profiler.weightedSource();
        if (!wss) {
            result.error = std::string("planner produced no WSS in window ")
                         + std::to_string(w);
            return result;
        }
        const double totalT = static_cast<double>(wss->totalTime());
        if (!(totalT > 0.0)) {
            result.error = std::string("zero-duration plan in window ")
                         + std::to_string(w);
            return result;
        }
        wstats.durationS = totalT;

        // ── per-axis discontinuity detection ─────────────────────────────
        std::vector<double> axisBreaks[3];
        {
            constexpr double kProbe = 1e-6;
            constexpr double kStepThreshold = 0.1;
            for (const double L : junctionArcLengths) {
                const double tj = static_cast<double>(wss->timeAtArcLength(L));
                if (!(tj > kProbe && tj < totalT - kProbe))
                    continue;
                const auto vl = wss->velocity(tj - kProbe);
                const auto vr = wss->velocity(tj + kProbe);
                bool any = false;
                for (int axis = 0; axis < 3; ++axis) {
                    const double step = std::fabs(
                        static_cast<double>(vl[axis]) - static_cast<double>(vr[axis]));
                    if (step > kStepThreshold) {
                        axisBreaks[axis].push_back(tj);
                        any = true;
                    }
                }
                if (any) ++wstats.discontinuityBreaks;
            }
        }

        // ── channel sources ──────────────────────────────────────────────
        IrBlockInput input;
        input.id = static_cast<std::uint32_t>(w);
        input.duration = totalT;
        input.channels.resize(5);
        for (std::size_t axis = 0; axis < 3; ++axis) {
            IrChannelSource src;
            src.position = [&wss, axis](double t) {
                return static_cast<double>(wss->position(t)[axis]); };
            src.velocity = [&wss, axis](double t) {
                return static_cast<double>(wss->velocity(t)[axis]); };
            src.breakTimes = axisBreaks[axis];
            input.channels[axis] = src;
        }

        // Extrusion with cumulative offset across windows.
        const double ratio = globalRatio;  // uniform approximation; see header docs

        ExtrusionTrajectory<3, double> etraj(*wss, ratio);
        tether::klipper::motion::IrExtrusionEvaluator<3, double> eeval(etraj);
        const double pa = options.pressureAdvance;
        {
            IrChannelSource raw;
            raw.position = [&eeval, eOffset](double t) {
                return eeval.position(t) + eOffset; };
            raw.velocity = [&eeval](double t) { return eeval.velocity(t); };
            input.channels[3] = raw;

            IrChannelSource comp;
            comp.position = [&eeval, eOffset, pa](double t) {
                return eeval.position(t) + eOffset + pa * eeval.velocity(t); };
            comp.velocity = [&eeval, pa](double t) {
                return eeval.velocity(t) + pa * eeval.acceleration(t); };
            input.channels[4] = comp;
        }

        // ── compile + merge ──────────────────────────────────────────────
        const auto irStart = Clock::now();
        IrDocument windowDoc;
        try {
            windowDoc = irCompileDocument(result.document.channels, {input}, options.ir);
        } catch (const std::exception& e) {
            result.error = std::string("IR compilation failed in window ")
                         + std::to_string(w) + ": " + e.what();
            return result;
        }
        wstats.irCompileSeconds = elapsedS(irStart);

        for (auto& block : windowDoc.blocks)
            result.document.blocks.push_back(std::move(block));
        for (std::size_t c = 0; c < windowDoc.certification.size() && c < 5; ++c) {
            auto& agg = result.document.certification[c];
            const auto& cert = windowDoc.certification[c];
            agg.maxPositionDeviation = std::max(agg.maxPositionDeviation,
                                                cert.maxPositionDeviation);
            agg.maxVelocityDeviation = std::max(agg.maxVelocityDeviation,
                                                cert.maxVelocityDeviation);
            agg.knotCount += cert.knotCount;
            agg.hitMinStep = agg.hitMinStep || cert.hitMinStep;
        }

        eOffset += eeval.totalExtruded();
        timeBase += totalT;
        result.windows.push_back(wstats);
        result.peakRssBytes = std::max(result.peakRssBytes, peakRssBytes());
    }

    result.totalDurationS = timeBase;
    result.totalExtrudedMm = eOffset;
    return result;
}

// ============================================================================
// Annotated G-code emission
// ============================================================================

std::string annotateGcodeWithTexec(std::string_view gcodeText,
                                   const GcodeIrCompileResult& result) {
    if (result.error.size() != 0)
        throw std::runtime_error("annotateGcodeWithTexec: compile failed: "
                                 + result.error);
    if (result.document.blocks.empty())
        throw std::runtime_error("annotateGcodeWithTexec: empty document");

    // Re-parse with the identical pipeline as the compile driver so that
    // segment/command line numbering matches exactly.
    std::string filtered = filterKlipperExtendedCommands(gcodeText);
    GCode::InterpreterConfig cfg;
    cfg.maxProgramSize = std::size_t{1} << 30;
    auto parseResult = GCode::PlanningSegmentBuilder::fromText(filtered, cfg);
    if (!parseResult.error.ok()) {
        GCode::InterpreterConfig retryCfg;
        retryCfg.stopOnError = false;
        retryCfg.maxProgramSize = std::size_t{1} << 30;
        auto retry = GCode::PlanningSegmentBuilder::fromText(filtered, retryCfg);
        if (!retry.segments.empty())
            parseResult = std::move(retry);
    }
    filtered.clear();
    filtered.shrink_to_fit();
    const auto& segments = parseResult.segments;

    // Per-window segment ranges from the compile statistics.
    std::vector<std::size_t> windowStartSeg;
    {
        std::size_t acc = 0;
        for (const auto& w : result.windows) {
            windowStartSeg.push_back(acc);
            acc += w.segments;
        }
        if (acc != segments.size())
            throw std::runtime_error(
                "annotateGcodeWithTexec: segment count mismatch "
                + std::to_string(acc) + " vs " + std::to_string(segments.size()));
    }
    if (windowStartSeg.size() != result.document.blocks.size())
        throw std::runtime_error(
            "annotateGcodeWithTexec: window/block count mismatch");

    // Segment index → source line; and the set of pure-extruder lines
    // (zero path length with nonzero E delta) which must stay verbatim.
    std::vector<std::int32_t> segLine(segments.size(), -1);
    std::int32_t maxLine = 0;
    for (std::size_t i = 0; i < segments.size(); ++i) {
        const auto& seg = segments[i];
        segLine[i] = seg.sourceLineNumber;
        maxLine = std::max(maxLine, seg.sourceLineNumber);
    }
    for (const auto& cmd : parseResult.commands)
        maxLine = std::max(maxLine, cmd.lineNumber);
    for (const auto& blk : parseResult.blocks)
        maxLine = std::max(maxLine, blk.lineNumber);

    std::unordered_set<std::int32_t> commandLines;
    for (const auto& cmd : parseResult.commands)
        commandLines.insert(cmd.lineNumber);

    // The interpreter silently drops pure-extruder moves (G0/G1 with E
    // words but no XYZ displacement): they produce neither a segment
    // nor a preserved command. They must be re-emitted verbatim so
    // Klipper performs retracts natively. Modal words the parser
    // consumes (M82/M83, G90/G91) must likewise survive: verbatim E
    // moves are interpreted by Klipper under its own modal state, and
    // dropping M83 would silently switch it back to absolute extrusion.
    // Lines are classified from the ORIGINAL text (the filter is
    // line-preserving, so numbering matches).
    std::unordered_set<std::int32_t> verbatimLines = commandLines;
    {
        std::size_t pos = 0;
        std::int32_t lineNo = 0;
        while (pos < gcodeText.size()) {
            std::size_t le = gcodeText.find('\n', pos);
            std::string_view raw = (le == std::string_view::npos)
                ? std::string_view(gcodeText.data() + pos,
                                   gcodeText.size() - pos)
                : std::string_view(gcodeText.data() + pos, le - pos);
            ++lineNo;
            pos = (le == std::string_view::npos) ? gcodeText.size() : le + 1;
            if (!raw.empty() && raw.back() == '\r')
                raw.remove_suffix(1);
            const std::size_t semi = raw.find(';');
            if (semi != std::string_view::npos)
                raw = raw.substr(0, semi);
            // Scan G-code words: letter followed by an optional signed
            // number. Track the first word's code and the presence of
            // E / XYZ axis words.
            bool hasE = false, hasXYZ = false;
            int firstCode = -1;
            bool firstWord = true;
            std::size_t p = 0;
            while (p < raw.size()) {
                const char c = raw[p];
                if (c == ' ' || c == '\t') { ++p; continue; }
                const char up = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
                if (!((up >= 'A' && up <= 'Z'))) { ++p; continue; }
                ++p;
                // numeric value (sign, digits, one dot)
                bool neg = false;
                if (p < raw.size() && (raw[p] == '-' || raw[p] == '+')) {
                    neg = (raw[p] == '-');
                    ++p;
                }
                double val = 0.0;
                bool anyDigit = false;
                while (p < raw.size()) {
                    const char d = raw[p];
                    if (d >= '0' && d <= '9') {
                        val = val * 10.0 + (d - '0');
                        anyDigit = true;
                        ++p;
                    } else if (d == '.') {
                        ++p;
                        double scale = 0.1;
                        while (p < raw.size() && raw[p] >= '0' && raw[p] <= '9') {
                            val += (raw[p] - '0') * scale;
                            scale *= 0.1;
                            ++p;
                        }
                        break;
                    } else {
                        break;
                    }
                }
                if (neg) val = -val;
                (void)anyDigit;
                if (firstWord) {
                    firstWord = false;
                    // Encode G-codes as 1000+n, M-codes as n — disjoint.
                    if (up == 'G') firstCode = 1000 + static_cast<int>(val);
                    else if (up == 'M') firstCode = static_cast<int>(val);
                }
                if (up == 'E') hasE = true;
                if (up == 'X' || up == 'Y' || up == 'Z') hasXYZ = true;
            }
            const bool isMotion = (firstCode == 1000 || firstCode == 1001);
            const bool pureE = isMotion && hasE && !hasXYZ;
            const bool modal = firstCode == 82 || firstCode == 83
                            || firstCode == 1090 || firstCode == 1091;
            if (pureE || modal)
                verbatimLines.insert(lineNo);
        }
    }

    // Window-start line lookup: window w starts at segment
    // windowStartSeg[w]; its source line gets the TEXEC marker.
    std::unordered_map<std::int32_t, std::size_t> texecAtLine;
    for (std::size_t w = 0; w < windowStartSeg.size(); ++w) {
        const std::size_t si = windowStartSeg[w];
        if (si >= segLine.size() || segLine[si] < 0)
            throw std::runtime_error(
                "annotateGcodeWithTexec: window start has no source line");
        texecAtLine[segLine[si]] = w;
    }

    // Split the ORIGINAL text into lines (1-based indexing).
    std::vector<std::string_view> lines;
    lines.reserve(1024);
    {
        std::size_t pos = 0;
        while (pos < gcodeText.size()) {
            std::size_t le = gcodeText.find('\n', pos);
            if (le == std::string_view::npos) {
                lines.push_back(gcodeText.substr(pos));
                break;
            }
            lines.push_back(gcodeText.substr(pos, le - pos));
            pos = le + 1;
        }
    }

    std::string out;
    out.reserve(gcodeText.size() / 4);
    std::size_t emittedTexec = 0;
    const std::int32_t lineCount =
        std::max<std::int32_t>(maxLine, static_cast<std::int32_t>(lines.size()));
    for (std::int32_t ln = 1; ln <= lineCount; ++ln) {
        auto texIt = texecAtLine.find(ln);
        if (texIt != texecAtLine.end()) {
            const std::size_t w = texIt->second;
            const std::uint32_t blockId = result.document.blocks[w].id;
            // Extended-command syntax: bare "TEXEC <n>" would parse as
            // command "TEXEC <n>" upstream-style; key=value params keep
            // the command name clean and feed getExtendedParams.
            out += "TEXEC ID=";
            out += std::to_string(blockId);
            out += '\n';
            ++emittedTexec;
        }
        if (ln > static_cast<std::int32_t>(lines.size()))
            break;
        std::string_view raw = lines[ln - 1];
        // Strip a trailing carriage return for clean re-emission.
        if (!raw.empty() && raw.back() == '\r')
            raw.remove_suffix(1);
        if (verbatimLines.count(ln)) {
            out.append(raw);
            out += '\n';
        }
        // All other lines are either IR-covered motion, parser-consumed
        // modal/state words, or dwells compiled into blocks — dropped.
    }

    if (emittedTexec != result.document.blocks.size())
        throw std::runtime_error("annotateGcodeWithTexec: emitted "
            + std::to_string(emittedTexec) + " TEXEC markers for "
            + std::to_string(result.document.blocks.size()) + " blocks");
    return out;
}

} // namespace GCodeExport
