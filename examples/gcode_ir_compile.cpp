/**
 * @file gcode_ir_compile.cpp
 * @brief Example: compile a whole print file into timed-motion IR (TMIR)
 *        using windowed velocity planning.
 *
 * Pipeline: parse G-code → windowed Pareto velocity planning → TMIR knot
 * streams. Emits the binary TMIR document, an annotated G-code file with
 * `TEXEC ID=<block>` references in place of motion lines, and a summary
 * report on stdout.
 */

#include <argparse/argparse.hpp>

#include "common/ParseArgs.hpp"

#include <tether/export/GcodeIrCompiler.hpp>
#include <tether/export/MotionIRCodec.hpp>

#include <chrono>
#include <cstdint>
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

bool writeFile(const std::string& path, const std::string& text) {
    std::ofstream file(path, std::ios::binary);
    if (!file) {
        std::cerr << "ERROR: cannot write " << path << "\n";
        return false;
    }
    file << text;
    return static_cast<bool>(file);
}

} // namespace

int main(int argc, char** argv) {
    argparse::ArgumentParser program("gcode_ir_compile");
    program.add_description(
        "Compile a G-code file into timed-motion IR (TMIR) using windowed "
        "velocity planning, and emit the binary document plus an annotated "
        "G-code file with TEXEC references.");

    program.add_argument("gcode_file").help("Input G-code file path");
    program.add_argument("-o", "--output")
        .default_value(std::string("annotated.gcode"))
        .help("Annotated G-code output (default: annotated.gcode)");
    program.add_argument("--tmir")
        .default_value(std::string("motion.tmir"))
        .help("Binary TMIR document output (default: motion.tmir)");
    program.add_argument("--window-segments")
        .default_value(std::size_t{100000})
        .scan<'d', std::size_t>()
        .help("Window size in segments (default: 100000)");
    program.add_argument("--boundary-velocity")
        .default_value(0.0)
        .scan<'g', double>()
        .help("Velocity matched at interior window boundaries mm/s "
              "(default: 0 = rest-to-rest)");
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
    program.add_argument("--pressure-advance")
        .default_value(0.045)
        .scan<'g', double>()
        .help("Linear pressure-advance constant [s] (default: 0.045)");
    program.add_argument("--verbose").flag();

    if (!Tether::Examples::parseArgs(program, argc, argv)) return 1;

    const std::string gcodeFile = program.get<std::string>("gcode_file");
    const std::string outputFile = program.get<std::string>("--output");
    const std::string tmirFile = program.get<std::string>("--tmir");
    const bool verbose = program.get<bool>("--verbose");

    bool ok = false;
    const std::string gcodeText = readFile(gcodeFile, ok);
    if (!ok) return 1;

    GCodeExport::GcodeIrCompileOptions options;
    options.windowSegments = program.get<std::size_t>("--window-segments");
    options.boundaryVelocityMmS =
        program.get<double>("--boundary-velocity");
    options.maxVelocityMmS = program.get<double>("--max-velocity");
    options.maxAccelerationMmS2 = program.get<double>("--max-accel");
    options.maxJerkMmS3 = program.get<double>("--max-jerk");
    options.recompressToleranceMm = program.get<bool>("--no-recompress")
                                        ? -1.0
                                        : program.get<double>(
                                              "--recompress-tolerance");
    options.pressureAdvance = program.get<double>("--pressure-advance");
    if (verbose) {
        options.progress = [](const char* stage, std::size_t window,
                              std::size_t windowCount) {
            std::cerr << "[" << stage << "] window " << (window + 1) << "/"
                      << windowCount << "\n";
        };
    }

    const auto wallStart = std::chrono::steady_clock::now();
    auto result = GCodeExport::compileGcodeToIr(gcodeText, options);
    const auto wallEnd = std::chrono::steady_clock::now();
    const double wallSeconds =
        std::chrono::duration<double>(wallEnd - wallStart).count();

    if (!result.error.empty()) {
        std::cerr << "ERROR: IR compile failed: " << result.error << "\n";
        return 1;
    }

    // Emit the binary TMIR document.
    const auto blob = GCodeExport::irEncodeBinary(result.document);
    {
        std::ofstream file(tmirFile, std::ios::binary);
        if (!file) {
            std::cerr << "ERROR: cannot write " << tmirFile << "\n";
            return 1;
        }
        file.write(reinterpret_cast<const char*>(blob.data()),
                   static_cast<std::streamsize>(blob.size()));
        if (!file) {
            std::cerr << "ERROR: failed writing " << tmirFile << "\n";
            return 1;
        }
    }

    // Emit annotated G-code with TEXEC references.
    const std::string annotated =
        GCodeExport::annotateGcodeWithTexec(gcodeText, result);
    if (!writeFile(outputFile, annotated)) return 1;

    std::size_t totalKnots = 0;
    for (const auto& block : result.document.blocks)
        for (const auto& stream : block.streams)
            totalKnots += stream.knots.size();

    std::cout << "IR compile summary\n"
              << "  input bytes:        " << gcodeText.size() << "\n"
              << "  windows/blocks:     " << result.document.blocks.size()
              << "\n"
              << "  channels:           " << result.document.channels.size()
              << "\n"
              << "  total knots:        " << totalKnots << "\n"
              << "  planned duration:   " << std::fixed << std::setprecision(3)
              << result.totalDurationS << " s\n"
              << "  extruded filament:  " << result.totalExtrudedMm << " mm\n"
              << "  wall time:          " << wallSeconds << " s\n"
              << "  peak RSS:           " << result.peakRssBytes / 1024
              << " KiB\n"
              << "  TMIR bytes:         " << blob.size() << "\n"
              << "  outputs:            " << tmirFile << ", " << outputFile
              << "\n";

    if (!result.document.certification.empty()) {
        double maxPosDev = 0.0, maxVelDev = 0.0;
        for (const auto& cert : result.document.certification) {
            maxPosDev = std::max(maxPosDev, cert.maxPositionDeviation);
            maxVelDev = std::max(maxVelDev, cert.maxVelocityDeviation);
        }
        std::cout << "  certification:      max pos dev "
                  << std::setprecision(6) << maxPosDev << " mm, max vel dev "
                  << maxVelDev << " mm/s\n";
    }
    return 0;
}
