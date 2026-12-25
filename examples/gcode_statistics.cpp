/**
 * @file gcode_statistics.cpp
 * @brief Example: single-pass statistics for a print G-code file.
 *
 * Runs the production motion pipeline once (parse → corner deviations →
 * NURBS path → Pareto time-energy-optimal plan → optional TMIR size
 * estimation) and prints file-, segment-, path-, plan-, and IR-level
 * statistics plus per-stage timings.
 */

#include <argparse/argparse.hpp>

#include "common/ParseArgs.hpp"

#include <tether/export/GcodeStatistics.hpp>

#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

namespace {

std::string readFile(const std::string& path, bool& ok) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        std::cerr << "ERROR: cannot open " << path << "\n";
        ok = false;
        return {};
    }
    std::ostringstream ss;
    ss << file.rdbuf();
    ok = true;
    return ss.str();
}

void printIrChannel(const GCodeExport::GcodeStatisticsIrChannel& ch) {
    std::cout << "    " << ch.name
              << (ch.extruder ? " (extruder" : "")
              << (ch.pressureAdvanceCompensated ? ", PA-compensated" : "")
              << (ch.extruder || ch.pressureAdvanceCompensated ? ")" : "")
              << ": knots=" << ch.knots
              << " posDev=" << std::setprecision(6) << ch.certifiedPositionDeviationMm
              << " mm velDev=" << ch.certifiedVelocityDeviationMmS
              << " mm/s" << (ch.hitMinStep ? " [hit min step]" : "") << "\n";
}

} // namespace

int main(int argc, char** argv) {
    argparse::ArgumentParser program("gcode_statistics");
    program.add_description(
        "Compute single-pass statistics for a G-code file: segments, "
        "extrusion, path, planned duration, and estimated TMIR size.");

    program.add_argument("gcode_file").help("Input G-code file path");
    program.add_argument("--no-plan")
        .help("Skip velocity planning (fast; plan/IR stats stay empty)")
        .flag();
    program.add_argument("--no-ir")
        .help("Skip TMIR size estimation")
        .flag();
    program.add_argument("--max-velocity")
        .default_value(200.0)
        .scan<'g', double>();
    program.add_argument("--max-accel")
        .default_value(2000.0)
        .scan<'g', double>();
    program.add_argument("--max-jerk")
        .default_value(20000.0)
        .scan<'g', double>();
    program.add_argument("--recompress-tolerance")
        .default_value(0.1)
        .scan<'g', double>()
        .help("Geometric recompression tolerance mm; < 0 disables "
              "(default: 0.1)");
    program.add_argument("--no-recompress").flag();
    program.add_argument("--planning-window")
        .default_value(std::size_t{0})
        .scan<'d', std::size_t>()
        .help("Truncate to at most N segments before planning "
              "(0 = whole file)");
    program.add_argument("--planning-window-start")
        .default_value(std::size_t{0})
        .scan<'d', std::size_t>();
    program.add_argument("--pressure-advance")
        .default_value(0.045)
        .scan<'g', double>();
    program.add_argument("--verbose").flag();

    if (!Tether::Examples::parseArgs(program, argc, argv)) return 1;

    const std::string gcodeFile = program.get<std::string>("gcode_file");
    const bool verbose = program.get<bool>("--verbose");

    bool ok = false;
    const std::string gcodeText = readFile(gcodeFile, ok);
    if (!ok) return 1;

    GCodeExport::GcodeStatisticsOptions options;
    options.planMotion = !program.get<bool>("--no-plan");
    options.estimateMotionIr = !program.get<bool>("--no-ir");
    options.maxVelocityMmS = program.get<double>("--max-velocity");
    options.maxAccelerationMmS2 = program.get<double>("--max-accel");
    options.maxJerkMmS3 = program.get<double>("--max-jerk");
    options.recompressToleranceMm = program.get<bool>("--no-recompress")
                                        ? -1.0
                                        : program.get<double>(
                                              "--recompress-tolerance");
    options.planningWindowSegments =
        program.get<std::size_t>("--planning-window");
    options.planningWindowStart =
        program.get<std::size_t>("--planning-window-start");
    options.pressureAdvance = program.get<double>("--pressure-advance");
    if (verbose) {
        options.progress = [](const char* stage) {
            std::cerr << "[stage] " << stage << "\n";
        };
    }

    const auto stats = GCodeExport::computeGcodeStatistics(gcodeText, options);

    if (!stats.error.empty()) {
        std::cerr << "ERROR: statistics failed: " << stats.error << "\n";
        return 1;
    }

    const double mib = 1024.0 * 1024.0;
    std::cout << std::fixed << std::setprecision(3);

    std::cout << "File\n"
              << "  bytes:              " << stats.fileBytes << "\n"
              << "  lines:              " << stats.lineCount << "\n"
              << "  extruders detected: " << stats.extruderCountDetected
              << "\n"
              << "  multi-extruder moves: " << stats.multiExtruderMoves
              << "\n";

    std::cout << "Segments\n"
              << "  parsed:             " << stats.segmentsParsed << "\n"
              << "  used:               " << stats.segments << "\n"
              << "  extruding:          " << stats.extrudingMoves << "\n"
              << "  travel:             " << stats.travelMoves << "\n"
              << "  filament extruded:  " << stats.extrudedFilamentMm
              << " mm\n"
              << "  avg extrusion ratio:" << stats.averageExtrusionRatio
              << " mm/mm\n";

    if (stats.planComputed) {
        std::cout << "Path/plan\n"
                  << "  pieces:             " << stats.pathPieces << "\n"
                  << "  path length:        " << stats.pathLengthMm << " mm\n"
                  << "  planned duration:   " << stats.plannedDurationS
                  << " s\n";
    } else {
        std::cout << "Path/plan\n"
                  << "  skipped:            " << stats.planSkipReason
                  << "\n";
    }

    if (stats.ir.compiled) {
        std::cout << "Timed-motion IR (TMIR)\n"
                  << "  discontinuity breaks:" << stats.ir.discontinuityBreaks
                  << "\n"
                  << "  total knots:        " << stats.ir.totalKnots << "\n"
                  << "  encoded bytes:      " << stats.ir.encodedBytes
                  << "\n"
                  << "  compile time:       " << stats.ir.compileSeconds
                  << " s\n"
                  << "  channels:\n";
        for (const auto& ch : stats.ir.channels) printIrChannel(ch);
    } else {
        std::cout << "Timed-motion IR (TMIR)\n  not compiled\n";
    }

    std::cout << "Stages\n";
    for (const auto& stage : stats.stages) {
        std::cout << "  " << stage.name << ": " << stage.seconds << " s";
        if (stage.items > 0) std::cout << " (" << stage.items << " items)";
        std::cout << "\n";
    }

    std::cout << "Peak RSS:             " << stats.peakRssBytes / mib
              << " MiB\n";
    return 0;
}
