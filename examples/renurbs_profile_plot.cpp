/**
 * @file renurbs_profile_plot.cpp
 * @brief Example: parse a G-code file, build a MotionPlan with the
 *        ReNURBS profile enabled, and export the analytical
 *        v(s)/a(s)/j(s)/t(s) NURBS curves as an SVG plot.
 *
 * This example demonstrates the end-to-end ReNURBS pipeline:
 *   1. Parse G-code → PlanningSegments
 *   2. Convert segments → MotionSegmentList
 *   3. MotionPlanBuilder::build with config.renurbs.enabled = true
 *      → plan.renurbsProfile() (per-segment NURBS fits of the
 *        velocity/acceleration/jerk/time profiles)
 *   4. SvgExporter::exportReNURBSProfile → 4-panel SVG with exact
 *      cubic-Bézier paths (no polyline re-sampling)
 *
 * Usage:
 *   renurbs_profile_plot <gcode_file> [-o <output_prefix>] \
 *       [--max-velocity V] [--max-acceleration A] [--max-jerk J] \
 *       [--no-certify] [--blend-tolerance T]
 *
 * Outputs:
 *   <prefix>_renurbs.svg  - velocity/acceleration/jerk/time vs arc length
 *
 * Defaults: v=100 mm/s, a=1000 mm/s², j=10000 mm/s³ (KinematicLimits
 * defaults), certification on, blend tolerance 0 (exact path).
 */

#include <argparse/argparse.hpp>

#include "common/ParseArgs.hpp"

#include <tether/gcode/GCodeInterpreter.hpp>
#include <tether/gcode/PlanningSegmentBuilder.hpp>
#include <tether/livetune/SvgExporter.hpp>
#include <tether/motion_planner/MotionPlan.hpp>

#include <array>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>

namespace {

bool isKlipperCommand(std::string_view line) {
    size_t commentPos = line.find_first_of(";(");
    if (commentPos != std::string_view::npos)
        line = line.substr(0, commentPos);
    size_t i = 0;
    while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) i++;
    if (i >= line.size()) return false;
    char c0 = line[i];
    if (c0 != 'M' && c0 != 'G') return false;
    if (i + 1 < line.size()) {
        char c1 = line[i + 1];
        if (std::isdigit(static_cast<unsigned char>(c1)) ||
            c1 == ' ' || c1 == '\t' || c1 == '\r' || c1 == '\n') return false;
    }
    if (c0 < 'A' || c0 > 'Z') return false;
    size_t cmdEnd = i;
    while (cmdEnd < line.size() && ((line[cmdEnd] >= 'A' && line[cmdEnd] <= 'Z') || line[cmdEnd] == '_')) cmdEnd++;
    if (cmdEnd - i < 2) return false;
    if (cmdEnd < line.size()) {
        char after = line[cmdEnd];
        if (after != ' ' && after != '\t' && after != '\r' && after != '\n' && after != '=') return false;
    }
    return true;
}

bool hasAxisWordsWithoutValues(std::string_view line) {
    size_t commentPos = line.find_first_of(";(");
    if (commentPos != std::string_view::npos)
        line = line.substr(0, commentPos);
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
            if (c == 'E' || c == 'X' || c == 'Y' || c == 'Z' || c == 'F' || c == 'S' || c == 'P' || c == 'R' || c == 'T') {
                i++;
                if (i < line.size() && (std::isdigit(static_cast<unsigned char>(line[i])) || line[i] == '.' || line[i] == '-' || line[i] == '+')) {
                    while (i < line.size() && (std::isdigit(static_cast<unsigned char>(line[i])) || line[i] == '.' || line[i] == '-' || line[i] == '+' || line[i] == 'e' || line[i] == 'E')) i++;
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
        std::string_view line = (lineEnd == std::string::npos)
            ? std::string_view(gcodeText.data() + pos)
            : std::string_view(gcodeText.data() + pos, lineEnd - pos);
        if (isKlipperCommand(line) || hasAxisWordsWithoutValues(line)) {
            result += "; [filtered] ";
            result += line;
        } else {
            result += line;
        }
        if (lineEnd != std::string::npos) { result += '\n'; pos = lineEnd + 1; }
        else break;
    }
    return result;
}

} // anonymous namespace

int main(int argc, char* argv[]) {
    argparse::ArgumentParser program("renurbs_profile_plot", "1.0",
                                      argparse::default_arguments::help);
    program.add_description(
        "Parse a G-code file, build a MotionPlan with the ReNURBS profile "
        "enabled, and export the analytical v(s)/a(s)/j(s)/t(s) NURBS "
        "curves as an SVG plot.\n\n"
        "Output: <prefix>_renurbs.svg");

    program.add_argument("gcode_file").help("Input G-code file path");

    program.add_argument("-o", "--output")
        .default_value(std::string("renurbs_plot"))
        .help("Output file prefix (default: renurbs_plot)");

    program.add_argument("--max-velocity")
        .default_value(100.0).scan<'g', double>()
        .help("Max path velocity in mm/s (default: 100)");

    program.add_argument("--max-acceleration")
        .default_value(1000.0).scan<'g', double>()
        .help("Max path acceleration in mm/s^2 (default: 1000)");

    program.add_argument("--max-jerk")
        .default_value(10000.0).scan<'g', double>()
        .help("Max path jerk in mm/s^3 (default: 10000)");

    program.add_argument("--blend-tolerance")
        .default_value(0.0).scan<'g', double>()
        .help("Corner blend tolerance in mm; 0 = exact path, no blending "
              "(default: 0)");

    program.add_argument("--no-certify")
        .default_value(false)
        .help("Disable ReNURBS constraint certification");

    if (!Tether::Examples::parseArgs(program, argc, argv)) return 1;

    const std::string gcodeFile = program.get<std::string>("gcode_file");
    const std::string outputPrefix = program.get<std::string>("--output");
    const double maxVelocity = program.get<double>("--max-velocity");
    const double maxAcceleration = program.get<double>("--max-acceleration");
    const double maxJerk = program.get<double>("--max-jerk");
    const double blendTolerance = program.get<double>("--blend-tolerance");
    const bool certify = !program.get<bool>("--no-certify");

    // ── Read G-code ──
    std::ifstream file(gcodeFile);
    if (!file) {
        std::cerr << "ERROR: Cannot open " << gcodeFile << "\n";
        return 1;
    }
    std::stringstream ss;
    ss << file.rdbuf();
    const std::string gcodeText = ss.str();
    std::cout << "G-code file: " << gcodeFile << " (" << gcodeText.size()
              << " bytes)\n";

    // ── Parse → planning segments ──
    const std::string filtered = filterKlipperCommands(gcodeText);
    auto parseResult = GCode::PlanningSegmentBuilder::fromText(filtered);
    if (!parseResult.error.ok()) {
        std::cerr << "Parse failed, retrying with stopOnError=false\n";
        GCode::InterpreterConfig retryConfig;
        retryConfig.stopOnError = false;
        auto retryResult = GCode::PlanningSegmentBuilder::fromText(
            filtered, retryConfig);
        if (!retryResult.segments.empty()) {
            parseResult = std::move(retryResult);
        }
    }
    if (parseResult.segments.empty()) {
        std::cerr << "ERROR: No motion segments found.\n";
        return 1;
    }
    std::cout << "Parsed " << parseResult.segments.size() << " segments\n";

    // ── PlanningSegments → MotionSegmentList ──
    namespace mp = MotionPlanner;
    mp::MotionSegmentList list;
    for (const auto& s : parseResult.segments) {
        const mp::Vec3 st{s.start.x(), s.start.y(), s.start.z()};
        const mp::Vec3 en{s.end.x(), s.end.y(), s.end.z()};
        const double feed = s.feedRate / 60.0;  // units/min → units/s
        const bool moved =
            std::abs(en[0] - st[0]) > 1e-9 ||
            std::abs(en[1] - st[1]) > 1e-9 ||
            std::abs(en[2] - st[2]) > 1e-9;
        if (!moved && s.motionType != GCode::SegmentMotionType::Dwell)
            continue;
        switch (s.motionType) {
            case GCode::SegmentMotionType::Rapid:
                list.append(mp::MotionSegment::rapid<3>(st, en));
                break;
            case GCode::SegmentMotionType::Linear:
                list.append(mp::MotionSegment::linear<3>(st, en, feed));
                break;
            case GCode::SegmentMotionType::ArcCW:
            case GCode::SegmentMotionType::ArcCCW: {
                const mp::Vec3 c{s.center.x(), s.center.y(), s.center.z()};
                const auto pl = static_cast<mp::ArcPlane>(
                    static_cast<uint8_t>(s.plane));
                list.append(s.motionType == GCode::SegmentMotionType::ArcCW
                    ? mp::MotionSegment::arcCW<3>(st, en, c, feed, pl)
                    : mp::MotionSegment::arcCCW<3>(st, en, c, feed, pl));
                break;
            }
            case GCode::SegmentMotionType::Dwell: {
                std::array<double, mp::MAX_MOTION_AXES> pos{};
                pos[0] = s.end.x(); pos[1] = s.end.y(); pos[2] = s.end.z();
                list.append(mp::MotionSegment::dwell(s.segmentTime, pos));
                break;
            }
            default:
                std::cerr << "ERROR: Unsupported segment motion type.\n";
                return 1;
        }
    }
    if (list.empty()) {
        std::cerr << "ERROR: No plannable motion segments.\n";
        return 1;
    }

    // ── Build MotionPlan with ReNURBS enabled ──
    mp::KinematicLimits<3, double> limits;
    limits.path.maxPathVelocity = maxVelocity;
    limits.path.maxPathAcceleration = maxAcceleration;
    limits.path.maxPathJerk = maxJerk;
    limits.path.jerkLimitEnabled = (maxJerk > 0.0);
    for (int i = 0; i < 3; ++i) {
        limits.axis.maxVelocity[i] = maxVelocity;
        limits.axis.maxAcceleration[i] = maxAcceleration;
        limits.axis.maxJerk[i] = maxJerk;
    }
    limits.axis.jerkLimitEnabled = limits.path.jerkLimitEnabled;

    mp::MotionPlanConfig<double> config;
    config.blendTolerance = blendTolerance;
    config.renurbs.enabled = true;
    config.renurbs.certify = certify;

    mp::MotionPlanBuilder<3, double> builder(limits, config);
    std::cout << "Building motion plan (this can take a while)...\n";
    mp::MotionPlan<3, double> plan = builder.build(list, maxVelocity);

    if (plan.totalDuration() <= 0.0) {
        std::cerr << "ERROR: Motion plan build failed.\n";
        return 1;
    }
    std::cout << "Plan duration: " << plan.totalDuration() << " s\n";

    if (!plan.renurbsProfile()) {
        std::cerr << "ERROR: ReNURBS profile was not produced "
                  << "(certification failed or build error).\n";
        return 1;
    }
    const auto& renurbs = *plan.renurbsProfile();
    std::cout << "ReNURBS profile: " << renurbs.perSegment.size()
              << " segments\n";

    // ── Export SVG ──
    const std::string outFile = outputPrefix + "_renurbs.svg";
    LiveTune::SvgExporter exporter;
    if (!exporter.exportReNURBSProfile(outFile, renurbs)) {
        std::cerr << "ERROR: Failed to write " << outFile << "\n";
        return 1;
    }
    std::cout << "Exported ReNURBS profile to: " << outFile << "\n";
    return 0;
}
