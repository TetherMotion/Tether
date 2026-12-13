/**
 * @file gcode_compare.cpp
 * @brief Compare two G-code files for geometric and velocity fidelity
 *
 * @details
 * Thin CLI over `gcode_compare_core` (all logic lives there so tests can link
 * it directly without spawning processes). Use it to verify a recompressed /
 * optimized program against its source:
 *
 * ```
 * gcode_compare reference.gcode candidate.gcode \
 *     --report report.txt --csv deviations.csv --geom-tol 0.02
 * ```
 *
 * Exit codes: `0` = PASS, `1` = FAIL or usage error, `2` = parse error.
 * The verdict line is printed first so the tool is usable as a CI gate.
 */

#include "gcode_compare_core.hpp"

#include <argparse/argparse.hpp>

#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

namespace {

std::string readFile(const std::string& path, bool& ok) {
    std::ifstream in(path);
    if (!in) {
        ok = false;
        return {};
    }
    std::stringstream ss;
    ss << in.rdbuf();
    ok = true;
    return ss.str();
}

} // namespace

int main(int argc, char** argv) {
    argparse::ArgumentParser program("gcode_compare");
    program.add_description(
        "Compare two G-code files for geometric and velocity fidelity.");
    program.add_argument("reference").help("Reference G-code file");
    program.add_argument("candidate").help("Candidate G-code file");
    program.add_argument("--report").default_value(std::string())
        .help("Write the report to this file (default: stdout)");
    program.add_argument("--csv").default_value(std::string())
        .help("Write per-sample rows to this CSV file");
    program.add_argument("--svg").default_value(std::string())
        .help("Write an XY overlay SVG (deviation heat map)");
    program.add_argument("--sample-step").default_value(0.05).scan<'g', double>()
        .help("Arc-length step for traversal matching (mm)");
    program.add_argument("--geom-tol").default_value(0.02).scan<'g', double>()
        .help("PASS threshold for the max geometric deviation (mm)");
    program.add_argument("--feed-rel-tol").default_value(0.001)
        .scan<'g', double>()
        .help("PASS threshold for relative feed deviations");
    program.add_argument("--max-feed-mismatch-frac").default_value(0.01)
        .scan<'g', double>()
        .help("Allowed fraction of samples with a feed mismatch");
    program.add_argument("--skip-travel").flag()
        .help("Compare extruding moves only");
    program.add_argument("--xy-only").flag()
        .help("Ignore Z in the geometric distance");

    try {
        program.parse_args(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "ERROR: " << e.what() << "\n";
        std::cerr << program;
        return 1;
    }

    gcode_compare::CompareOptions opts;
    opts.sampleStepMm = program.get<double>("--sample-step");
    opts.geomTolMm = program.get<double>("--geom-tol");
    opts.feedRelTol = program.get<double>("--feed-rel-tol");
    opts.maxFeedMismatchFrac = program.get<double>("--max-feed-mismatch-frac");
    opts.skipTravel = program.get<bool>("--skip-travel");
    opts.xyOnly = program.get<bool>("--xy-only");

    const std::string refPath = program.get<std::string>("reference");
    const std::string candPath = program.get<std::string>("candidate");

    bool okRef = false, okCand = false;
    const std::string refText = readFile(refPath, okRef);
    const std::string candText = readFile(candPath, okCand);
    if (!okRef) {
        std::cerr << "ERROR: cannot open " << refPath << "\n";
        return 2;
    }
    if (!okCand) {
        std::cerr << "ERROR: cannot open " << candPath << "\n";
        return 2;
    }

    std::string error;
    auto result = gcode_compare::compare(refText, candText, opts, &error);
    if (result.geometry.samples == 0) {
        std::cerr << "ERROR: " << (error.empty() ? "no samples" : error)
                  << "\n";
        return 2;
    }
    result.referencePath = refPath;
    result.candidatePath = candPath;

    // Loud order-divergence warning (see the matcher's contract).
    if (result.geometry.samples > 0 &&
        static_cast<double>(result.lookaheadTriggered) /
                static_cast<double>(result.geometry.samples) >
            0.001) {
        std::cerr << "WARNING: ordered traversal diverged on "
                  << result.lookaheadTriggered << " of "
                  << result.geometry.samples
                  << " samples — the files may not describe the same move "
                     "order; geometric numbers are unreliable.\n";
    }

    // Verdict first — usable as a CI gate.
    std::cout << (result.pass ? "PASS" : "FAIL") << "\n";

    const std::string report = gcode_compare::formatReport(result, opts);
    const std::string reportFile = program.get<std::string>("--report");
    if (reportFile.empty()) {
        std::cout << report;
    } else {
        std::ofstream out(reportFile);
        if (!out) {
            std::cerr << "ERROR: cannot write " << reportFile << "\n";
            return 1;
        }
        out << report;
    }

    const std::string csvFile = program.get<std::string>("--csv");
    if (!csvFile.empty() && !gcode_compare::writeCsv(result, csvFile)) {
        std::cerr << "ERROR: cannot write " << csvFile << "\n";
        return 1;
    }
    const std::string svgFile = program.get<std::string>("--svg");
    if (!svgFile.empty() && !gcode_compare::writeSvg(result, svgFile)) {
        std::cerr << "ERROR: cannot write " << svgFile << "\n";
        return 1;
    }

    return result.pass ? 0 : 1;
}
