/**
 * @file GcodeStatistics.cpp
 * @brief Implementation of the single-pass G-code statistics backend.
 *
 * The velocity-planner inclusion makes this translation unit expensive to
 * compile (the Pareto planner is header-only); it is isolated here so no
 * other consumer of `tether_export` pays that cost.
 */

#include "tether/export/GcodeStatistics.hpp"

#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/gcode/GCodeInterpreter.hpp"
#include "tether/gcode/motion/G64CornerMode.hpp"
#include "tether/motion_planner/PathAdapter.hpp"
#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"
#include "tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp"
#include "tether/motion_planner/analytical/extrusion/AnalyticalExtrusionTypes.hpp"
#include "tether/klipper/motion/MotionIRExport.hpp"
#include "tether/export/MotionIRCompiler.hpp"
#include "tether/export/MotionIRCodec.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstring>
#include <optional>
#include <sys/resource.h>

namespace GCodeExport {

namespace {

using Clock = std::chrono::steady_clock;

double elapsedS(Clock::time_point since) {
    return std::chrono::duration<double>(Clock::now() - since).count();
}

std::size_t peakRssBytes() {
    struct rusage u;
    getrusage(RUSAGE_SELF, &u);
    return static_cast<std::size_t>(u.ru_maxrss) * 1024; // KiB → bytes on Linux
}

// ── Klipper command pre-filter (mirrors production GCodeProcessor) ──────────

bool isKlipperExtended(std::string_view line) {
    std::size_t i = 0;
    while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) i++;
    if (i >= line.size()) return false;
    if (line[i] == ';' || line[i] == '(') return false;
    char c0 = line[i];
    if (i + 1 < line.size()) {
        char c1 = line[i + 1];
        if (std::isdigit(static_cast<unsigned char>(c1)) ||
            c1 == ' ' || c1 == '\t' || c1 == '\r' || c1 == '\n') return false;
    }
    if (c0 < 'A' || c0 > 'Z') return false;
    std::size_t cmdEnd = i;
    while (cmdEnd < line.size() &&
           ((line[cmdEnd] >= 'A' && line[cmdEnd] <= 'Z') || line[cmdEnd] == '_'))
        cmdEnd++;
    if (cmdEnd - i < 2) return false;
    if (cmdEnd < line.size()) {
        char after = line[cmdEnd];
        if (after != ' ' && after != '\t' && after != '\r' &&
            after != '\n' && after != '=') return false;
    }
    return true;
}

bool hasAxisWordsWithoutValues(std::string_view line) {
    std::size_t c = line.find_first_of(";(");
    if (c != std::string_view::npos) line = line.substr(0, c);
    std::size_t i = 0;
    while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) i++;
    if (i >= line.size() || (line[i] != 'M' && line[i] != 'G')) return false;
    char codeLetter = line[i++];
    while (i < line.size() && std::isdigit(static_cast<unsigned char>(line[i]))) i++;
    int codeNum = 0;
    try { codeNum = std::stoi(std::string(line.substr(1, i - 1))); } catch (...) {}
    if (codeLetter == 'M' && codeNum == 117) {
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) i++;
        return i < line.size();
    }
    auto isWord = [](char ch) {
        return ch=='X'||ch=='Y'||ch=='Z'||ch=='A'||ch=='B'||ch=='C'||ch=='U'||
               ch=='V'||ch=='W'||ch=='E'||ch=='F'||ch=='S'||ch=='P'||ch=='R'||
               ch=='T'||ch=='I'||ch=='J'||ch=='K'||ch=='D'||ch=='H'||ch=='L'||
               ch=='O'||ch=='N'||ch=='Q';
    };
    bool found = false;
    while (i < line.size()) {
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) i++;
        if (i >= line.size()) break;
        char ch = line[i];
        if (isWord(ch)) {
            i++;
            if (i < line.size() && (std::isdigit(static_cast<unsigned char>(line[i])) ||
                line[i] == '.' || line[i] == '-' || line[i] == '+')) {
                while (i < line.size() && !std::isspace(static_cast<unsigned char>(line[i])) &&
                       !isWord(line[i])) i++;
            } else {
                found = true;
            }
        } else {
            i++;
        }
    }
    return found;
}

/**
 * @brief Single scan over the program text counting lines, detecting
 * colon-separated multi-extruder E values and counting the extruders they
 * imply. Runs on the raw text before filtering so detection is independent
 * of parser behaviour.
 */
void scanMatrixExtrusion(std::string_view text, std::size_t& lineCount,
                         std::size_t& extruderCount, std::size_t& multiEMoves) {
    lineCount = 0;
    extruderCount = 0;
    multiEMoves = 0;
    std::size_t pos = 0;
    while (pos <= text.size()) {
        const std::size_t nl = text.find('\n', pos);
        const std::size_t end = (nl == std::string_view::npos) ? text.size() : nl;
        const std::string_view line = text.substr(pos, end - pos);
        ++lineCount;

        // Look for an E word on motion lines only.
        if (!line.empty() && (line[0] == 'G' || line[0] == 'g')) {
            const std::size_t epos = line.find_first_of("Ee");
            if (epos != std::string_view::npos && epos + 1 < line.size() &&
                (std::isdigit(static_cast<unsigned char>(line[epos + 1])) ||
                 line[epos + 1] == '-' || line[epos + 1] == '.' ||
                 line[epos + 1] == '+')) {
                // Find the end of the numeric run including separators.
                std::size_t j = epos + 1;
                std::size_t colons = 0;
                while (j < line.size()) {
                    const char c = line[j];
                    if (std::isdigit(static_cast<unsigned char>(c)) ||
                        c == '.' || c == '-' || c == '+' || c == 'e' || c == 'E') {
                        ++j;
                    } else if (c == ':') {
                        ++colons;
                        ++j;
                    } else {
                        break;
                    }
                }
                if (colons > 0) {
                    ++multiEMoves;
                    extruderCount = std::max(extruderCount, colons + 1);
                } else if (extruderCount == 0) {
                    extruderCount = 1; // conservative: single-E file
                }
            }
        }
        if (nl == std::string_view::npos) break;
        pos = nl + 1;
    }
    // Correct the single-E guess: a file with both plain and colon moves is
    // multi-extruder; a file with only plain moves stays at 1.
    if (multiEMoves > 0 && extruderCount < 2)
        extruderCount = 2;
}

} // namespace

// ============================================================================
// Public preprocessing utilities
// ============================================================================

std::string filterKlipperExtendedCommands(std::string_view gcode) {
    std::string out;
    out.reserve(gcode.size());
    std::size_t pos = 0;
    while (pos < gcode.size()) {
        std::size_t le = gcode.find('\n', pos);
        std::string_view line = (le == std::string_view::npos)
            ? std::string_view(gcode.data() + pos)
            : std::string_view(gcode.data() + pos, le - pos);
        if (isKlipperExtended(line) || hasAxisWordsWithoutValues(line)) {
            out += "; [filtered] ";
            out += line;
        } else {
            out += line;
        }
        if (le != std::string_view::npos) { out += '\n'; pos = le + 1; }
        else break;
    }
    return out;
}

void computeCornerDeviationStamps(std::vector<GCode::PlanningSegment>& segments) {
    for (std::size_t i = 0; i < segments.size(); ++i) {
        auto& seg = segments[i];
        if (seg.blendTolerance <= 0.0 || i == 0) {
            seg.entryVelocity = 0.0;
            continue;
        }
        const auto& prev = segments[i - 1];
        auto analysis = GCode::CornerAnalyzer::analyze(prev, seg);
        seg.entryVelocity = analysis.deviationPercentage;
    }
}

double averageExtrusionRatio(const std::vector<GCode::PlanningSegment>& segments) {
    double totalE = 0.0;
    double totalLen = 0.0;
    for (const auto& seg : segments) {
        if (seg.isRapid || seg.segmentLength < 1e-9) continue;
        const double eDelta = seg.exitVelocity; // E-delta before repurposing
        if (std::abs(eDelta) < 1e-12) continue;
        totalE += eDelta;
        totalLen += seg.segmentLength;
    }
    return (totalLen > 1e-9) ? (totalE / totalLen) : 0.0;
}

void computeExtruderSpeeds(std::vector<GCode::PlanningSegment>& segments) {
    for (auto& seg : segments) {
        const double eDelta = seg.exitVelocity;
        if (seg.isRapid || std::abs(eDelta) < 1e-12 || seg.segmentTime < 1e-9) {
            seg.exitVelocity = 0.0;
            continue;
        }
        seg.exitVelocity = std::abs(eDelta) / seg.segmentTime;
    }
}

// ============================================================================
// Main statistics driver
// ============================================================================

GcodeStatistics computeGcodeStatistics(std::string_view gcodeText,
                                       const GcodeStatisticsOptions& options) {
    using MotionPlanner::KinematicLimits;
    using MotionPlanner::PathAdapter;
    using MotionPlanner::analytical::CostWeights;
    using MotionPlanner::analytical::ParetoTimeEnergyOptimalVelocityPlanner;
    using MotionPlanner::analytical::extrusion::ExtrusionTrajectory;

    GcodeStatistics stats;
    stats.fileBytes = gcodeText.size();

    auto noteStage = [&](const char* name, Clock::time_point start, std::size_t items = 0) {
        stats.stages.push_back({name, elapsedS(start), items});
    };
    auto progress = [&](const char* stage) {
        if (options.progress) options.progress(stage);
    };

    // ── raw-text scan (lines, matrix extrusion) ──────────────────────────
    {
        const auto t = Clock::now();
        scanMatrixExtrusion(gcodeText, stats.lineCount,
                            stats.extruderCountDetected, stats.multiExtruderMoves);
        noteStage("scan", t);
    }

    // ── Klipper pre-filter ───────────────────────────────────────────────
    progress("filter");
    std::string filtered;
    {
        const auto t = Clock::now();
        filtered = filterKlipperExtendedCommands(gcodeText);
        noteStage("filter", t);
    }

    // ── parse ────────────────────────────────────────────────────────────
    progress("parse");
    GCode::PlanningSegmentResult parseResult;
    {
        const auto t = Clock::now();
        GCode::InterpreterConfig cfg;
        cfg.maxProgramSize = options.maxProgramBytes;
        parseResult = GCode::PlanningSegmentBuilder::fromText(filtered, cfg);
        if (!parseResult.error.ok()) {
            GCode::InterpreterConfig retryCfg;
            retryCfg.stopOnError = false;
            retryCfg.maxProgramSize = options.maxProgramBytes;
            auto retry = GCode::PlanningSegmentBuilder::fromText(filtered, retryCfg);
            if (!retry.segments.empty())
                parseResult = std::move(retry);
        }
        noteStage("parse", t, parseResult.segments.size());
    }
    filtered.clear();
    filtered.shrink_to_fit();

    if (parseResult.segments.empty()) {
        stats.error = std::string("no motion segments (") +
            std::string(parseResult.error.message.data(),
                        std::strlen(parseResult.error.message.data())) + ")";
        stats.peakRssBytes = peakRssBytes();
        return stats;
    }

    // ── segment-level statistics (before E-delta repurposing) ────────────
    {
        const auto t = Clock::now();
        auto& segments = parseResult.segments;
        stats.segmentsParsed = segments.size();
        stats.segments = segments.size();
        for (const auto& seg : segments) {
            const double eDelta = seg.exitVelocity;
            if (std::abs(eDelta) > 1e-12) {
                ++stats.extrudingMoves;
                if (eDelta > 0.0) stats.extrudedFilamentMm += eDelta;
            } else if (seg.isRapid || std::abs(eDelta) < 1e-12) {
                ++stats.travelMoves;
            }
        }
        computeCornerDeviationStamps(segments);
        stats.averageExtrusionRatio = averageExtrusionRatio(segments);
        computeExtruderSpeeds(segments);
        noteStage("segments", t, segments.size());
    }

    // ── optional planning window truncation ─────────────────────────────
    if (options.planningWindowSegments > 0 &&
        parseResult.segments.size() > options.planningWindowSegments) {
        const std::size_t begin = std::min(options.planningWindowStart,
            parseResult.segments.size() - options.planningWindowSegments);
        const std::size_t end = begin + options.planningWindowSegments;
        std::vector<GCode::PlanningSegment> window(
            std::make_move_iterator(parseResult.segments.begin() + begin),
            std::make_move_iterator(parseResult.segments.begin() + end));
        parseResult.segments = std::move(window);
        stats.segments = parseResult.segments.size();
        // Recompute stamps inside the window: the first window segment
        // must not inherit corner context from outside.
        computeCornerDeviationStamps(parseResult.segments);
        stats.averageExtrusionRatio = averageExtrusionRatio(parseResult.segments);
        computeExtruderSpeeds(parseResult.segments);
    }

    // ── NURBS path ───────────────────────────────────────────────────────
    progress("path");
    std::optional<tether::motion::PlanningSegmentNurbsResult> nurbsResult;
    try {
        const auto t = Clock::now();
        if (options.recompressToleranceMm >= 0.0) {
            tether::motion::SegmentRecompressOptions rcOpts;
            rcOpts.enabled = true;
            rcOpts.tolerance = options.recompressToleranceMm;
            rcOpts.maxThreads = options.recompressThreads;
            nurbsResult = tether::motion::piecewiseNurbsFromSegments(
                parseResult.segments, rcOpts);
        } else {
            nurbsResult = tether::motion::piecewiseNurbsFromSegments(parseResult.segments);
        }
        noteStage("path", t, nurbsResult->path.numPieces());
    } catch (const std::exception& e) {
        stats.error = std::string("NURBS construction failed: ") + e.what();
        stats.peakRssBytes = peakRssBytes();
        return stats;
    }
    stats.pathPieces = nurbsResult->path.numPieces();
    stats.pathLengthMm = nurbsResult->path.totalLength();

    // ── velocity plan ────────────────────────────────────────────────────
    if (!options.planMotion) {
        stats.planSkipReason = "disabled";
        stats.peakRssBytes = peakRssBytes();
        return stats;
    }
    if (options.maxPiecesForPlanning > 0 &&
        stats.pathPieces > options.maxPiecesForPlanning) {
        stats.planSkipReason = "piece count above cap";
        stats.peakRssBytes = peakRssBytes();
        return stats;
    }

    progress("plan");
    // Cumulative arc lengths of the interior piece junctions — captured
    // before the path moves into the adapter. After planning, junction
    // times come from the WSS exact inversion.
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
    for (const auto& seg : parseResult.segments) {
        if (seg.feedRate > 0.0) {
            feedRate = std::min(feedRate, seg.feedRate / 60.0);
            break;
        }
    }

    CostWeights weights;
    weights.w_t = 1.0;
    weights.w_a = 0.0;
    ParetoTimeEnergyOptimalVelocityPlanner<3, double> profiler(limits, weights);
    try {
        const auto t = Clock::now();
        profiler.computeProfile(pathAdapter, feedRate, 0.0, 0.0, 20000);
        noteStage("plan", t, stats.pathPieces);
    } catch (const std::exception& e) {
        stats.error = std::string("computeProfile failed: ") + e.what();
        stats.peakRssBytes = peakRssBytes();
        return stats;
    }
    auto wss = profiler.weightedSource();
    if (!wss) {
        stats.error = "planner produced no weighted switching structure";
        stats.peakRssBytes = peakRssBytes();
        return stats;
    }
    stats.planComputed = true;
    stats.plannedDurationS = static_cast<double>(wss->totalTime());
    stats.peakRssBytes = peakRssBytes();

    // ── TMIR size estimation ─────────────────────────────────────────────
    if (!options.estimateMotionIr)
        return stats;

    progress("ir");
    try {
        std::vector<IrChannelInfo> channels;
        channels.push_back({"X", IrChannelKind::Cartesian});
        channels.push_back({"Y", IrChannelKind::Cartesian});
        channels.push_back({"Z", IrChannelKind::Cartesian});
        channels.push_back({"E0_raw", IrChannelKind::Extruder});
        channels.push_back({"E0_pa", IrChannelKind::Extruder});

        IrCompilerOptions irOpts;
        irOpts.toleranceMm = options.irToleranceMm;
        irOpts.velocityToleranceMmS = options.irVelocityToleranceMmS;

        const double totalT = stats.plannedDurationS;
        IrBlockInput input;
        input.id = 0;
        input.duration = totalT;
        input.channels.resize(5);

        // Detect genuine velocity discontinuities at piece junctions.
        // Klipper-style junction velocity steps the task-space velocity
        // wherever the direction changes at nonzero junction speed;
        // collinear continuations and exact stops are continuous and
        // need no break. Probing ±1 µs around the exact junction time:
        // bounded acceleration contributes at most a few 1e-3 mm/s of
        // symmetric difference, far below the 0.1 mm/s threshold —
        // and steps below the threshold are interpolation noise anyway.
        // Per-axis discontinuity detection: a break is only needed where
        // the channel's own velocity steps. The extruder channels inherit
        // the union of all spatial breaks (E is rigidly speed-coupled to
        // the path, so any spatial corner steps the extruder velocity).
        std::vector<double> axisBreaks[3];
        {
            constexpr double kProbe = 1e-6;       // s
            constexpr double kStepThreshold = 0.1; // mm/s per axis
            std::size_t anyAxis = 0;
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
                if (any) ++anyAxis;
            }
            stats.ir.discontinuityBreaks = anyAxis;
        }
        for (std::size_t axis = 0; axis < 3; ++axis) {
            IrChannelSource src;
            src.position = [&wss, axis](double t) {
                return static_cast<double>(wss->position(t)[axis]); };
            src.velocity = [&wss, axis](double t) {
                return static_cast<double>(wss->velocity(t)[axis]); };
            src.breakTimes = axisBreaks[axis];
            input.channels[axis] = src;
        }

        ExtrusionTrajectory<3, double> etraj(*wss, stats.averageExtrusionRatio);
        tether::klipper::motion::IrExtrusionEvaluator<3, double> eeval(etraj);
        input.channels[3] = tether::klipper::motion::irRawExtruderSource(eeval);
        input.channels[4] = tether::klipper::motion::irLinearCompensatedExtruderSource(
            eeval, options.pressureAdvance);

        const auto t = Clock::now();
        IrDocument doc = irCompileDocument(channels, {input}, irOpts);
        stats.ir.compileSeconds = elapsedS(t);
        noteStage("ir", t);

        auto blob = irEncodeBinary(doc);
        stats.ir.compiled = true;
        stats.ir.encodedBytes = blob.size();

        static const char* names[5] = {"X", "Y", "Z", "E0_raw", "E0_pa"};
        for (std::size_t c = 0; c < doc.blocks[0].streams.size() && c < 5; ++c) {
            const auto& stream = doc.blocks[0].streams[c];
            const auto& cert = doc.certification[c];
            GcodeStatisticsIrChannel ch;
            ch.name = names[c];
            ch.extruder = (c >= 3);
            ch.pressureAdvanceCompensated = (c == 4);
            ch.knots = stream.knots.size();
            ch.certifiedPositionDeviationMm = cert.maxPositionDeviation;
            ch.certifiedVelocityDeviationMmS = cert.maxVelocityDeviation;
            ch.hitMinStep = cert.hitMinStep;
            stats.ir.totalKnots += ch.knots;
            stats.ir.channels.push_back(ch);
        }
    } catch (const std::exception& e) {
        stats.error = std::string("IR compilation failed: ") + e.what();
    }

    stats.peakRssBytes = peakRssBytes();
    return stats;
}

} // namespace GCodeExport
