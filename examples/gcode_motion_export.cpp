/**
 * @file gcode_motion_export.cpp
 * @brief Example: export a certified, count-optimized G-code program from a
 *        full Tether `MotionPlan`.
 *
 * Pipeline: parse G-code → convert to a NURBS path → build a Pareto velocity
 * profile → export a backend-neutral program (lines or lines+arcs) within a
 * certified geometric tolerance → emit G-code + JSON report + SVG overlay.
 */

#include <argparse/argparse.hpp>

#include "common/ParseArgs.hpp"

#include <tether/gcode/PlanningSegmentBuilder.hpp>
#include <tether/gcode/GCodeInterpreter.hpp>
#include <tether/motion_planner/geometry/PiecewiseNurbsPath.hpp>
#include <tether/motion_planner/geometry/PlanningSegmentConverter.hpp>
#include <tether/motion_planner/PathAdapter.hpp>
#include <tether/motion_planner/MotionPlan.hpp>
#include <tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp>
#include <tether/motion_planner/analytical/TrajectorySampler.hpp>
#include <tether/export/GCodeEmitter.hpp>
#include <tether/export/GCodeExecutionModel.hpp>
#include <tether/export/MotionPlanGCodeExport.hpp>
#include <tether/export/SVGExporter.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {

using GCode::PlanningSegment;
using tether::motion::NurbsCurve;
using tether::motion::RVec;

bool isKlipperCommand(std::string_view line) {
    size_t i = 0;
    while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) i++;
    if (i >= line.size()) return false;
    if (line[i] == ';' || line[i] == '(') return false;
    char c0 = line[i];
    if (i + 1 < line.size()) {
        char c1 = line[i + 1];
        if (std::isdigit(static_cast<unsigned char>(c1)) || c1 == ' ' ||
            c1 == '\t' || c1 == '\r' || c1 == '\n') {
            return false;
        }
    }
    if (c0 < 'A' || c0 > 'Z') return false;
    size_t cmdEnd = i;
    while (cmdEnd < line.size() &&
           ((line[cmdEnd] >= 'A' && line[cmdEnd] <= 'Z') ||
            line[cmdEnd] == '_')) {
        cmdEnd++;
    }
    if (cmdEnd - i < 2) return false;
    if (cmdEnd < line.size()) {
        char after = line[cmdEnd];
        if (after != ' ' && after != '\t' && after != '\r' && after != '\n' &&
            after != '=') {
            return false;
        }
    }
    return true;
}

bool hasAxisWordsWithoutValues(std::string_view line) {
    size_t commentPos = line.find_first_of(";(");
    if (commentPos != std::string_view::npos) line = line.substr(0, commentPos);
    size_t i = 0;
    while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) i++;
    if (i >= line.size()) return false;
    if (line[i] != 'M' && line[i] != 'G') return false;
    i++;
    while (i < line.size() && std::isdigit(static_cast<unsigned char>(line[i]))) i++;
    bool foundWordWithoutValue = false;
    while (i < line.size()) {
        char c = line[i];
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z')) {
            if (c == 'E' || c == 'X' || c == 'Y' || c == 'Z' || c == 'F' ||
                c == 'S' || c == 'P' || c == 'R' || c == 'T') {
                i++;
                if (i < line.size() &&
                    (std::isdigit(static_cast<unsigned char>(line[i])) ||
                     line[i] == '.' || line[i] == '-' || line[i] == '+')) {
                    while (i < line.size() &&
                           (std::isdigit(static_cast<unsigned char>(line[i])) ||
                            line[i] == '.' || line[i] == '-' || line[i] == '+' ||
                            line[i] == 'e' || line[i] == 'E')) {
                        i++;
                    }
                } else {
                    foundWordWithoutValue = true;
                }
            } else {
                i++;
            }
        } else {
            i++;
        }
    }
    return foundWordWithoutValue;
}

std::string filterKlipperCommands(const std::string& gcodeText) {
    std::string result;
    result.reserve(gcodeText.size());
    size_t pos = 0;
    while (pos < gcodeText.size()) {
        size_t lineEnd = gcodeText.find('\n', pos);
        std::string_view line =
            (lineEnd == std::string::npos)
                ? std::string_view(gcodeText.data() + pos)
                : std::string_view(gcodeText.data() + pos, lineEnd - pos);
        if (isKlipperCommand(line) || hasAxisWordsWithoutValues(line)) {
            result += "; [filtered] ";
            result += line;
        } else {
            result += line;
        }
        if (lineEnd != std::string::npos) {
            result += '\n';
            pos = lineEnd + 1;
        } else {
            break;
        }
    }
    return result;
}

/**
 * Canonicalize Klipper XZ arcs for Tether's parser: Klipper uses (X,Z) for
 * G18 while Tether's canonical cyclic order is (Z,X), which reverses angular
 * orientation. Swap G2/G3 while G18 is active.
 */
std::string canonicalizeKlipperXZArcs(const std::string& text) {
    std::istringstream in(text);
    std::ostringstream out;
    std::string line;
    std::string plane = "G17";
    while (std::getline(in, line)) {
        std::string code = line;
        const auto semi = code.find(';');
        if (semi != std::string::npos) code = code.substr(0, semi);
        std::istringstream ls(code);
        std::string word;
        while (ls >> word) {
            if (word == "G17" || word == "G18" || word == "G19") {
                plane = word;
            }
        }
        if (plane == "G18") {
            std::string replaced = line;
            // Swap standalone G2/G3 words.
            std::string resultLine;
            resultLine.reserve(replaced.size());
            size_t i = 0;
            while (i < replaced.size()) {
                if (replaced[i] == 'G' && i + 1 < replaced.size() &&
                    (replaced[i + 1] == '2' || replaced[i + 1] == '3') &&
                    (i == 0 || !std::isalnum(
                                   static_cast<unsigned char>(replaced[i - 1])))) {
                    const bool isEnd =
                        i + 2 >= replaced.size() ||
                        !std::isalnum(static_cast<unsigned char>(replaced[i + 2]));
                    if (isEnd) {
                        resultLine += (replaced[i + 1] == '2') ? "G3" : "G2";
                        i += 2;
                        continue;
                    }
                }
                resultLine += replaced[i++];
            }
            out << resultLine << "\n";
        } else {
            out << line << "\n";
        }
    }
    return out.str();
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    for (char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default: out += c; break;
        }
    }
    return out;
}

} // namespace

int main(int argc, char** argv) {
    argparse::ArgumentParser program("gcode_motion_export");
    program.add_description(
        "Export a certified, count-optimized G-code program from a Tether "
        "motion plan.");

    program.add_argument("gcode_file").help("Input G-code file path");
    program.add_argument("-o", "--output")
        .default_value(std::string("compressed.gcode"))
        .help("Output G-code file (default: compressed.gcode)");
    program.add_argument("--tolerance").default_value(0.02).scan<'g', double>();
    program.add_argument("--primitives")
        .default_value(std::string("lines-arcs"));
    program.add_argument("--optimality").default_value(std::string("strict"));
    program.add_argument("--dialect").default_value(std::string("klipper"));
    program.add_argument("--input-dialect")
        .default_value(std::string("klipper"));
    program.add_argument("--engine").default_value(std::string("klipper-scv"));
    program.add_argument("--square-corner-velocity")
        .default_value(5.0)
        .scan<'g', double>();
    program.add_argument("--max-velocity").default_value(200.0).scan<'g', double>();
    program.add_argument("--max-accel").default_value(3000.0).scan<'g', double>();
    program.add_argument("--max-jerk").default_value(1000.0).scan<'g', double>();
    program.add_argument("--arc-resolution").default_value(1.0).scan<'g', double>();
    program.add_argument("--max-nodes")
        .default_value(100000)
        .scan<'d', int>();
    program.add_argument("--report").default_value(std::string());
    program.add_argument("--svg").default_value(std::string());
    program.add_argument("--absolute-e").flag();
    program.add_argument("--geometry-only").flag();

    if (!Tether::Examples::parseArgs(program, argc, argv)) return 1;

    const std::string gcodeFile = program.get<std::string>("gcode_file");
    const std::string outputFile = program.get<std::string>("--output");
    const double tolerance = program.get<double>("--tolerance");
    const std::string primitivesStr = program.get<std::string>("--primitives");
    const std::string optimalityStr = program.get<std::string>("--optimality");
    const std::string dialectStr = program.get<std::string>("--dialect");
    const std::string inputDialect = program.get<std::string>("--input-dialect");
    const std::string engineStr = program.get<std::string>("--engine");
    const double scv = program.get<double>("--square-corner-velocity");
    const double maxVelocity = program.get<double>("--max-velocity");
    const double maxAccel = program.get<double>("--max-accel");
    const double maxJerk = program.get<double>("--max-jerk");
    const double arcResolution = program.get<double>("--arc-resolution");
    const int maxNodes = program.get<int>("--max-nodes");
    const std::string reportFile = program.get<std::string>("--report");
    const std::string svgFile = program.get<std::string>("--svg");
    const bool absoluteE = program.get<bool>("--absolute-e");
    const bool geometryOnly = program.get<bool>("--geometry-only");

    // 1. Read file.
    std::ifstream file(gcodeFile);
    if (!file) {
        std::cerr << "ERROR: cannot open " << gcodeFile << "\n";
        return 1;
    }
    std::stringstream ss;
    ss << file.rdbuf();
    std::string gcodeText = ss.str();

    // 2. Filter unsupported Klipper extended commands.
    std::string filtered = filterKlipperCommands(gcodeText);

    // 3. Canonicalize XZ arcs if the input is Klipper.
    if (inputDialect == "klipper") {
        filtered = canonicalizeKlipperXZArcs(filtered);
    }

    // 4. Parse.
    auto parseResult = GCode::PlanningSegmentBuilder::fromText(filtered);
    if (!parseResult.error.ok()) {
        GCode::InterpreterConfig retryConfig;
        retryConfig.stopOnError = false;
        auto retry = GCode::PlanningSegmentBuilder::fromText(filtered, retryConfig);
        if (!retry.segments.empty()) parseResult = std::move(retry);
    }
    auto& segments = parseResult.segments;
    if (segments.empty()) {
        std::cerr << "ERROR: no motion segments parsed\n";
        return 1;
    }

    // 5-6. Convert to NURBS path (no blending / recompression).
    auto nurbsResult =
        tether::motion::piecewiseNurbsFromSegments(segments,
                                                   tether::motion::SegmentRecompressOptions{});

    // 7. Validate provenance.
    if (nurbsResult.sourceSegmentIndices.size() !=
        nurbsResult.path.numPieces()) {
        std::cerr << "ERROR: converter provenance unavailable\n";
        return 1;
    }

    const std::size_t numPieces = nurbsResult.path.numPieces();

    // 8. Piece roles.
    std::vector<GCodeExport::MotionRole> pieceRoles(numPieces);
    for (std::size_t j = 0; j < numPieces; ++j) {
        const auto src = nurbsResult.sourceSegmentIndices[j];
        pieceRoles[j] = segments[src].isRapid ? GCodeExport::MotionRole::Rapid
                                              : GCodeExport::MotionRole::Feed;
    }

    // 9. Extrusion interpolation spans.
    std::vector<GCodeExport::PiecewiseLinearAuxProvider::PieceSpanE> eSpans;
    eSpans.reserve(numPieces);
    {
        double sCum = 0.0;
        double eCum = 0.0;
        for (std::size_t j = 0; j < numPieces; ++j) {
            const double pieceLen = nurbsResult.path.piece(j).length();
            const auto src = nurbsResult.sourceSegmentIndices[j];
            const double e0 = eCum;
            const double e1 = e0 + segments[src].extrusionDelta;
            eSpans.push_back({sCum, sCum + pieceLen, e0, e1});
            sCum += pieceLen;
            eCum = e1;
        }
    }

    // 10. Auxiliary events.
    std::vector<GCodeExport::ExportedAuxEvent> auxEvents;
    for (const auto& zl : nurbsResult.zeroLengthAuxMotions) {
        GCodeExport::ExportedAuxEvent ev;
        ev.sourceS = zl.arcLength;
        ev.position = nurbsResult.path.evaluatePosition(zl.arcLength);
        ev.auxDelta = {zl.extrusionDelta};
        ev.feedMmPerMin = zl.feedRateMmPerMin > 0.0 ? zl.feedRateMmPerMin
                                                    : 60.0 * maxVelocity;
        ev.inputOrder = zl.sourceSegmentIndex;
        auxEvents.push_back(std::move(ev));
    }

    // Dwells from converter.
    std::vector<GCodeExport::ExportedDwell> dwells;
    for (std::size_t d = 0; d < nurbsResult.dwellPoints.size(); ++d) {
        GCodeExport::ExportedDwell dwell;
        dwell.sourceS = nurbsResult.dwellPoints[d].arcLength;
        dwell.durationSeconds = nurbsResult.dwellPoints[d].duration;
        dwell.position = nurbsResult.path.evaluatePosition(dwell.sourceS);
        dwell.inputOrder =
            d < nurbsResult.dwellSourceSegmentIndices.size()
                ? nurbsResult.dwellSourceSegmentIndices[d]
                : d;
        dwells.push_back(std::move(dwell));
    }

    // 11. PathAdapter.
    MotionPlanner::PathAdapter<3, double> pathAdapter(std::move(nurbsResult.path));

    // 12. Segment velocity limits.
    if (!nurbsResult.feedRates.empty()) {
        pathAdapter.setSegmentVelocityLimits(nurbsResult.feedRates);
    }

    // 13. Dwell points.
    if (!nurbsResult.dwellPoints.empty()) {
        std::vector<std::pair<double, double>> dp;
        dp.reserve(nurbsResult.dwellPoints.size());
        for (const auto& d : nurbsResult.dwellPoints) {
            dp.emplace_back(d.arcLength, d.duration);
        }
        pathAdapter.setDwellPoints(dp);
    }

    // 14. Corner velocities.
    const double junctionDeviation =
        scv * scv * (std::sqrt(2.0) - 1.0) / maxAccel;
    pathAdapter.computeCornerVelocities(junctionDeviation, maxAccel);

    // 15. Kinematic limits.
    MotionPlanner::KinematicLimits<3, double> limits;
    limits.path.maxPathVelocity = maxVelocity;
    limits.path.maxPathAcceleration = maxAccel;
    limits.path.maxPathJerk = maxJerk;
    limits.path.jerkLimitEnabled = (maxJerk > 0.0);
    for (int i = 0; i < 3; ++i) {
        limits.axis.maxVelocity[i] = maxVelocity;
        limits.axis.maxAcceleration[i] = maxAccel;
        limits.axis.maxJerk[i] = maxJerk;
    }
    limits.axis.jerkLimitEnabled = limits.path.jerkLimitEnabled;

    // 16. Profile.
    MotionPlanner::analytical::ParetoTimeEnergyOptimalVelocityPlanner<3, double>
        profiler(limits);
    const std::size_t plannerSamples = std::min<std::size_t>(
        20000, std::max<std::size_t>(200, pathAdapter.numSegments() * 20));
    auto velocityProfile = profiler.computeProfile(
        pathAdapter, maxVelocity, 0.0, 0.0, plannerSamples);
    if (!velocityProfile || !profiler.failureReason().empty()) {
        std::cerr << "ERROR: velocity planner failed: "
                  << profiler.failureReason() << "\n";
        return 1;
    }

    // 17. Build the plan.
    auto profilePtr = std::shared_ptr<MotionPlanner::VelocityProfile>(
        std::move(velocityProfile));
    MotionPlanner::MotionPlan<3, double> plan(std::move(pathAdapter),
                                              std::move(profilePtr), limits);

    // 18. Repair the analytical source path pointer.
    {
        auto source = plan.analyticalSource();
        if (source) {
            auto sampler =
                std::dynamic_pointer_cast<
                    MotionPlanner::analytical::TrajectorySampler<3, double>>(
                    source);
            if (sampler) sampler->setPath(plan.path());
        }
    }

    // 19. Metadata.
    GCodeExport::ExportInputMetadata metadata;
    metadata.pieceRoles = pieceRoles;
    metadata.dwells = dwells;
    metadata.auxEvents = auxEvents;

    // 20. Aux provider (only when extrusion is semantically present).
    bool anyExtrusion = false;
    for (const auto& sp : eSpans) {
        if (sp.e1 - sp.e0 != 0.0) anyExtrusion = true;
    }
    for (const auto& ev : auxEvents) {
        if (ev.auxDelta[0] != 0.0) anyExtrusion = true;
    }
    std::unique_ptr<GCodeExport::PiecewiseLinearAuxProvider> auxProvider;
    if (anyExtrusion && !geometryOnly) {
        auxProvider =
            std::make_unique<GCodeExport::PiecewiseLinearAuxProvider>(eSpans);
    }

    // 21. Export options.
    GCodeExport::MotionPlanExportOptions exportOptions;
    exportOptions.compression.toleranceMm = tolerance;
    exportOptions.compression.maxNodes = static_cast<std::size_t>(maxNodes);
    exportOptions.compression.primitiveSet =
        primitivesStr == "lines" ? GCodeExport::PrimitiveSet::LinesOnly
                                 : GCodeExport::PrimitiveSet::LinesAndArcs;
    exportOptions.compression.optimalityMode =
        optimalityStr == "fast"
            ? GCodeExport::OptimalityMode::FastGreedyContinuous
            : GCodeExport::OptimalityMode::PieceVertexOptimal;
    exportOptions.compression.executionConfig.squareCornerVelocityMmPerSec = scv;
    exportOptions.compression.executionConfig.maxVelocityMmPerSec = maxVelocity;
    exportOptions.compression.executionConfig.maxAccelMmPerSec2 = maxAccel;
    exportOptions.compression.executionConfig.arcResolutionMm = arcResolution;
    exportOptions.includeNominalExtrusion = !geometryOnly;
    exportOptions.auxProvider = auxProvider.get();

    // 22. Export.
    auto exportResult = GCodeExport::exportMotionPlanGeometry(
        plan, exportOptions, metadata);
    if (exportResult.error.code != GCodeExport::ExportErrorCode::None) {
        std::cerr << "ERROR: export failed: " << exportResult.error.message
                  << "\n";
        return 1;
    }

    // 23. Execution estimate.
    GCodeExport::KlipperScvConfig execConfig;
    execConfig.squareCornerVelocityMmPerSec = scv;
    execConfig.maxVelocityMmPerSec = maxVelocity;
    execConfig.maxAccelMmPerSec2 = maxAccel;
    execConfig.arcResolutionMm = arcResolution;

    GCodeExport::ExecutionEstimate estimate;
    std::string engineLabel = engineStr;
    if (engineStr == "klipper-scv") {
        GCodeExport::KlipperSquareCornerVelocityModel model(execConfig);
        estimate = model.estimate(exportResult.program,
                                  plan.profile()->totalTime());
    } else if (engineStr == "exact-stop") {
        GCodeExport::ExactStopModel model(execConfig);
        estimate = model.estimate(exportResult.program,
                                  plan.profile()->totalTime());
    } else {
        estimate.modelLabel = "none";
        estimate.sourceProfileTimeSeconds = plan.profile()->totalTime();
    }

    // 24-25. Emit and write.
    GCodeExport::EmitterOptions emitterOptions;
    emitterOptions.dialect = dialectStr == "rs274"
                                 ? GCodeExport::GCodeDialect::RS274Tether
                                 : GCodeExport::GCodeDialect::Klipper;
    emitterOptions.absoluteExtrusion = absoluteE;
    emitterOptions.initialPositioningFeedMmPerMin = 60.0 * maxVelocity;
    emitterOptions.maxArcSweepRad =
        exportOptions.compression.maxArcSweepRad;

    GCodeExport::GCodeEmitter emitter(emitterOptions);
    auto emitResult = emitter.emit(exportResult.program);
    if (emitResult.error.code != GCodeExport::ExportErrorCode::None) {
        std::cerr << "ERROR: emit failed: " << emitResult.error.message << "\n";
        return 1;
    }

    std::ofstream out(outputFile);
    if (!out) {
        std::cerr << "ERROR: cannot write " << outputFile << "\n";
        return 1;
    }
    out << emitResult.text;
    out.close();

    const auto& stats = exportResult.program.stats;
    std::cout << "Input pieces: " << stats.inputPieces << "\n";
    std::cout << "Output motion blocks: " << stats.outputMotionBlocks
              << " (" << stats.outputLines << " lines, " << stats.outputArcs
              << " arcs)\n";
    std::cout << "Compression ratio: " << stats.compressionRatio << "\n";
    std::cout << "Max certified deviation: " << stats.maxCertifiedDeviationMm
              << " mm (tolerance " << tolerance << " mm)\n";
    std::cout << "Wrote " << outputFile << "\n";

    // 26. Report.
    if (!reportFile.empty()) {
        std::ofstream rep(reportFile);
        if (rep) {
            const int setupMoves =
                (emitterOptions.emitInitialPositioning &&
                 !exportResult.program.primitives.empty())
                    ? 1
                    : 0;
            rep << std::setprecision(12);
            rep << "{\n";
            rep << "  \"input\": {\n";
            rep << "    \"pieces\": " << stats.inputPieces << ",\n";
            rep << "    \"path_length_mm\": "
                << plan.path().inner().totalLength() << ",\n";
            rep << "    \"profile_time_s\": " << plan.profile()->totalTime()
                << "\n";
            rep << "  },\n";
            rep << "  \"output\": {\n";
            rep << "    \"motion_blocks\": " << stats.outputMotionBlocks
                << ",\n";
            rep << "    \"lines\": " << stats.outputLines << ",\n";
            rep << "    \"arcs\": " << stats.outputArcs << ",\n";
            rep << "    \"aux_events\": " << stats.outputAuxEvents << ",\n";
            rep << "    \"setup_positioning_moves\": " << setupMoves << ",\n";
            rep << "    \"compression_ratio\": " << stats.compressionRatio
                << "\n";
            rep << "  },\n";
            rep << "  \"certificate\": {\n";
            rep << "    \"tolerance_mm\": " << tolerance << ",\n";
            rep << "    \"max_certified_deviation_mm\": "
                << stats.maxCertifiedDeviationMm << ",\n";
            rep << "    \"text_emission_margin_mm\": "
                << exportOptions.compression.textEmissionMarginMm << ",\n";
            rep << "    \"exact_optimal_within_declared_model\": "
                << (stats.exactOptimalWithinDeclaredModel ? "true" : "false")
                << ",\n";
            rep << "    \"optimality_explanation\": \""
                << jsonEscape(stats.optimalityExplanation) << "\"\n";
            rep << "  },\n";
            rep << "  \"optimization\": {\n";
            rep << "    \"input_nodes\": " << stats.inputNodes << ",\n";
            rep << "    \"continuous_inserted_nodes\": "
                << stats.continuousInsertedNodes << ",\n";
            rep << "    \"semantic_groups\": " << stats.semanticGroups << ",\n";
            rep << "    \"candidate_evaluations\": "
                << stats.candidateEvaluations << ",\n";
            rep << "    \"line_candidate_evaluations\": "
                << stats.lineCandidateEvaluations << ",\n";
            rep << "    \"arc_candidate_evaluations\": "
                << stats.arcCandidateEvaluations << ",\n";
            rep << "    \"certificate_cache_hits\": "
                << stats.certificateCacheHits << ",\n";
            rep << "    \"optimization_time_seconds\": "
                << stats.optimizationTimeSeconds << ",\n";
            rep << "    \"feed_clamp_count\": " << stats.feedClampCount << "\n";
            rep << "  },\n";
            rep << "  \"execution\": {\n";
            rep << "    \"engine\": \"" << jsonEscape(engineLabel) << "\",\n";
            rep << "    \"estimated_time_s\": "
                << estimate.estimatedTimeSeconds << ",\n";
            rep << "    \"source_profile_time_s\": "
                << estimate.sourceProfileTimeSeconds << ",\n";
            rep << "    \"time_mismatch_s\": " << estimate.timeMismatchSeconds
                << ",\n";
            rep << "    \"model_label\": \"" << jsonEscape(estimate.modelLabel)
                << "\",\n";
            // The pairwise estimate intentionally does not model Klipper's
            // minimum-cruise-ratio/look-ahead propagation.
            rep << "    \"min_cruise_ratio_modeled\": false,\n";
            rep << "    \"kinematic_violation_count\": "
                << estimate.kinematicViolationCount << "\n";
            rep << "  }\n";
            rep << "}\n";
            std::cout << "Wrote report " << reportFile << "\n";
        }
    }

    // SVG comparison.
    if (!svgFile.empty()) {
        std::vector<GCodeExport::RenderableBezierPath> paths;

        GCodeExport::RenderableBezierPath gray;
        gray.path = plan.path().inner().pieces();
        gray.color = "#999999";
        gray.width = 2.0;
        paths.push_back(std::move(gray));

        std::vector<NurbsCurve> outPieces;
        for (const auto& p : exportResult.program.primitives) {
            if (p.kind == GCodeExport::PrimitiveKind::Line) {
                outPieces.push_back(NurbsCurve::fromLine(p.begin, p.end));
            } else {
                std::size_t u = 0, v = 1;
                switch (p.plane) {
                    case GCodeExport::ExportArcPlane::XY: u = 0; v = 1; break;
                    case GCodeExport::ExportArcPlane::XZ: u = 2; v = 0; break;
                    case GCodeExport::ExportArcPlane::YZ: u = 1; v = 2; break;
                }
                RVec axis1 = RVec::zero(3);
                RVec axis2 = RVec::zero(3);
                axis1[u] = 1.0;
                axis2[v] = 1.0;
                const double startAngle =
                    std::atan2(p.begin.unchecked(v) - p.center.unchecked(v),
                               p.begin.unchecked(u) - p.center.unchecked(u));
                outPieces.push_back(NurbsCurve::fromArc(
                    p.center, p.radiusMm, axis1, axis2, startAngle, p.sweepRad));
            }
        }
        GCodeExport::RenderableBezierPath red;
        red.path = std::move(outPieces);
        red.color = "#cc0000";
        red.width = 1.0;
        paths.push_back(std::move(red));

        GCodeExport::SVGConfig cfg;
        cfg.width = 1200;
        cfg.height = 1200;
        cfg.flipY = true;
        cfg.showGrid = true;
        cfg.gridSpacing = 10.0;
        cfg.gridColor = "#eeeeee";

        GCodeExport::SVGExporter exporter(cfg);
        if (exporter.exportBezierPaths(paths, svgFile)) {
            std::cout << "Wrote SVG " << svgFile << "\n";
        } else {
            std::cerr << "WARNING: failed to export SVG\n";
        }
    }

    return 0;
}
