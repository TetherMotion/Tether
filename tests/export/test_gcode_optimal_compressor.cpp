/// @file test_gcode_optimal_compressor.cpp
/// @brief Strict/continuous compressor tests.

#include "GCodeTestHelpers.hpp"

#include "export/GCodeOptimalCompressor.hpp"
#include "export/GCodePathInterval.hpp"
#include "export/GCodePrimitiveFitter.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <random>
#include <vector>

using namespace GCodeExport;
using tether::motion::PiecewiseNurbsPath;

namespace {

using gcode_export_test::v3;

CompressionOptions optionsWithTolerance(double tol) {
    CompressionOptions options;
    options.toleranceMm = tol;
    return options;
}

std::size_t bruteForceLineCount(const PiecewiseNurbsPath& path,
                                const CompressionOptions& options) {
    std::vector<double> nodes{0.0};
    double cum = 0.0;
    for (std::size_t i = 0; i < path.numPieces(); ++i) {
        cum += path.piece(i).length();
        nodes.push_back(cum);
    }
    const std::size_t n = nodes.size();
    PrimitiveFitter fitter(options);
    std::vector<std::vector<bool>> feasible(n, std::vector<bool>(n, false));
    for (std::size_t i = 0; i + 1 < n; ++i) {
        for (std::size_t k = i + 1; k < n; ++k) {
            PathIntervalView view(path, nodes[i], nodes[k]);
            feasible[i][k] = fitter.fitLine(view).success;
        }
    }
    const std::size_t inf = std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> dp(n, inf);
    dp[0] = 0;
    for (std::size_t k = 1; k < n; ++k) {
        for (std::size_t i = 0; i < k; ++i) {
            if (dp[i] == inf || !feasible[i][k]) continue;
            dp[k] = std::min(dp[k], dp[i] + 1);
        }
    }
    return dp[n - 1];
}

} // namespace

TEST(OptimalCompressorTest, InvalidCompressionOptionsReturnError) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {1, 0, 0}});
    CompressionOptions options;
    options.toleranceMm = -1.0;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path);
    EXPECT_EQ(result.error.code, ExportErrorCode::InvalidTolerance);
}

TEST(OptimalCompressorTest, InvalidInputMetadataReturnsError) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}});
    ExportInputMetadata metadata;
    metadata.pieceRoles = {MotionRole::Feed};
    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path, metadata);
    EXPECT_EQ(result.error.code, ExportErrorCode::MetadataMismatch);
}

TEST(OptimalCompressorTest, CollinearPiecesBecomeOneLine) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_EQ(result.program.primitives.size(), 1u);
    EXPECT_EQ(result.program.stats.outputLines, 1u);
}

TEST(OptimalCompressorTest, CommandsReachProgramAndForceBreaks) {
    // Collinear pieces compress to a single line — but a command anchored
    // mid-path must (a) survive into program.commands at its snapped
    // position and (b) prevent any primitive from spanning its position.
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {4, 0, 0}});

    ExportInputMetadata metadata;
    ExportedCommand cmd;
    cmd.sourceS = 2.0; // midpoint of the 4 mm path
    cmd.text = "M106 S200";
    cmd.inputOrder = 11;
    metadata.commands.push_back(cmd);

    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path, metadata);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);

    // The command survives verbatim at (approximately) its source
    // position — node snapping may move it by < piece length.
    ASSERT_EQ(result.program.commands.size(), 1u);
    EXPECT_EQ(result.program.commands[0].text, "M106 S200");
    EXPECT_NEAR(result.program.commands[0].sourceS, 2.0, 1e-9);
    EXPECT_EQ(result.program.stats.outputCommands, 1u);

    // No primitive may span the command position: every primitive's
    // source interval lies strictly on one side of sourceS ≈ 2.
    const double s = result.program.commands[0].sourceS;
    for (const auto& p : result.program.primitives) {
        const bool before = p.sourceS1 <= s + 1e-9;
        const bool after = p.sourceS0 >= s - 1e-9;
        EXPECT_TRUE(before || after)
            << "primitive spans command position: [" << p.sourceS0 << ","
            << p.sourceS1 << "] vs " << s;
    }
    // And the break actually split the output (otherwise the test would
    // be vacuous — collinear input compresses to one line without it).
    EXPECT_GE(result.program.primitives.size(), 2u);
}

TEST(OptimalCompressorTest, CommandsCarryParsedMetadataToProgram) {
    // Structured command metadata attached to ExportedCommand must
    // survive compression into program.commands unchanged.
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {5, 0, 0}, {10, 0, 0}});

    ExportInputMetadata metadata;
    ExportedCommand cmd;
    cmd.sourceS = 5.0;
    cmd.text = "SET_PRESSURE_ADVANCE ADVANCE=0.04 SMOOTH_TIME=0.04";
    cmd.inputOrder = 7;
    cmd.parsed.emplace();
    cmd.parsed->code = "SET_PRESSURE_ADVANCE";
    cmd.parsed->namedParams["ADVANCE"] = "0.04";
    cmd.parsed->namedParams["SMOOTH_TIME"] = "0.04";
    metadata.commands.push_back(cmd);

    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path, metadata);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    ASSERT_EQ(result.program.commands.size(), 1u);
    const auto& out = result.program.commands[0];
    ASSERT_TRUE(out.parsed.has_value());
    EXPECT_EQ(out.parsed->code, "SET_PRESSURE_ADVANCE");
    EXPECT_TRUE(out.parsed->isExtendedCommand());
    EXPECT_EQ(out.parsed->getNamed("ADVANCE"), "0.04");
    EXPECT_EQ(out.parsed->getNamed("SMOOTH_TIME"), "0.04");
    // Verbatim text stays authoritative for re-emission.
    EXPECT_EQ(out.text, cmd.text);
}

TEST(OptimalCompressorTest, CommandsSortBySourceSThenInputOrder) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {5, 0, 0}, {10, 0, 0}});

    ExportInputMetadata metadata;
    // Deliberately out of order in the input vector.
    ExportedCommand c2;
    c2.sourceS = 10.0;
    c2.text = "M84";
    c2.inputOrder = 30;
    ExportedCommand c1;
    c1.sourceS = 5.0;
    c1.text = "M106 S100";
    c1.inputOrder = 20;
    ExportedCommand c1b;
    c1b.sourceS = 5.0;
    c1b.text = "; same-position comment";
    c1b.inputOrder = 21;
    metadata.commands = {c2, c1, c1b};

    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path, metadata);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    ASSERT_EQ(result.program.commands.size(), 3u);
    EXPECT_EQ(result.program.commands[0].text, "M106 S100");
    EXPECT_EQ(result.program.commands[1].text, "; same-position comment");
    EXPECT_EQ(result.program.commands[2].text, "M84");
}

TEST(OptimalCompressorTest, RectangularPathPreservesCornersAtTinyTolerance) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {10, 0, 0}, {10, 10, 0}, {0, 10, 0}, {0, 0, 0}});
    CompressionOptions options = optionsWithTolerance(1e-6);
    options.primitiveSet = PrimitiveSet::LinesOnly;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_EQ(result.program.stats.outputMotionBlocks, 4u);
}

TEST(OptimalCompressorTest, LineOnlyCountMatchesBruteForce) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0},   {1, 0.2, 0}, {2, 0.0, 0}, {3, 0.3, 0},
         {4, 0.1, 0}, {5, 0.4, 0}, {6, 0.2, 0}});
    CompressionOptions options = optionsWithTolerance(0.05);
    options.primitiveSet = PrimitiveSet::LinesOnly;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_EQ(result.program.stats.outputMotionBlocks,
              bruteForceLineCount(path, options));
}

TEST(OptimalCompressorTest, CircleUsesFewerArcCommandsThanLines) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, 2.0 * std::numbers::pi, 64);

    CompressionOptions lines = optionsWithTolerance(0.2);
    lines.primitiveSet = PrimitiveSet::LinesOnly;
    GCodeOptimalCompressor lineCompressor(lines);
    const auto lineResult = lineCompressor.compress(path);
    ASSERT_EQ(lineResult.error.code, ExportErrorCode::None);

    CompressionOptions arcs = optionsWithTolerance(0.2);
    arcs.primitiveSet = PrimitiveSet::LinesAndArcs;
    GCodeOptimalCompressor arcCompressor(arcs);
    const auto arcResult = arcCompressor.compress(path);
    ASSERT_EQ(arcResult.error.code, ExportErrorCode::None);

    EXPECT_LT(arcResult.program.stats.outputMotionBlocks,
              lineResult.program.stats.outputMotionBlocks);
    EXPECT_GT(arcResult.program.stats.outputArcs, 0u);
}

TEST(OptimalCompressorTest, HardBreakNeverCrossed) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 0}});
    ExportInputMetadata metadata;
    metadata.hardBreakS = {5.0};
    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path, metadata);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_EQ(result.program.stats.outputMotionBlocks, 2u);
    for (const auto& p : result.program.primitives) {
        // No primitive may straddle the hard break at s = 5.
        EXPECT_FALSE(p.sourceS0 < 5.0 - 1e-9 && p.sourceS1 > 5.0 + 1e-9);
    }
}

TEST(OptimalCompressorTest, DiscontinuityAboveNoiseToleranceReturnsError) {
    std::vector<tether::motion::NurbsCurve> pieces;
    pieces.push_back(tether::motion::NurbsCurve::fromLine(v3(0, 0, 0),
                                                          v3(1, 0, 0)));
    pieces.push_back(tether::motion::NurbsCurve::fromLine(v3(1, 0.1, 0),
                                                          v3(2, 0.1, 0)));
    PiecewiseNurbsPath path(std::move(pieces));
    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path);
    EXPECT_EQ(result.error.code, ExportErrorCode::DiscontinuousPath);
}

TEST(OptimalCompressorTest, DwellNeverCrossed) {
    auto path = gcode_export_test::makePolylinePath({{0, 0, 0}, {10, 0, 0}});
    ExportInputMetadata metadata;
    ExportedDwell dwell;
    dwell.sourceS = 5.0;
    dwell.durationSeconds = 0.2;
    dwell.position = path.evaluatePosition(5.0);
    dwell.inputOrder = 0;
    metadata.dwells.push_back(dwell);
    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path, metadata);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_EQ(result.program.stats.outputMotionBlocks, 2u);
    ASSERT_EQ(result.program.dwells.size(), 1u);
}

TEST(OptimalCompressorTest, RapidFeedRoleNeverMerged) {
    auto path = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {3, 0, 0}, {6, 0, 0}, {9, 0, 0}});
    ExportInputMetadata metadata;
    metadata.pieceRoles = {MotionRole::Feed, MotionRole::Rapid,
                           MotionRole::Feed};
    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path, metadata);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    ASSERT_EQ(result.program.primitives.size(), 3u);
    EXPECT_EQ(result.program.primitives[0].role, MotionRole::Feed);
    EXPECT_EQ(result.program.primitives[1].role, MotionRole::Rapid);
    EXPECT_EQ(result.program.primitives[2].role, MotionRole::Feed);
}

TEST(OptimalCompressorTest, RapidGroupsNeverEmitArcs) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, std::numbers::pi, 32);
    ExportInputMetadata metadata;
    metadata.pieceRoles.assign(path.numPieces(), MotionRole::Rapid);
    CompressionOptions options = optionsWithTolerance(0.2);
    options.primitiveSet = PrimitiveSet::LinesAndArcs;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path, metadata);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_EQ(result.program.stats.outputArcs, 0u);
}

TEST(OptimalCompressorTest, LineOnlyCountNonIncreasingWithTolerance) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, std::numbers::pi, 64);
    CompressionOptions options = optionsWithTolerance(0.001);
    options.primitiveSet = PrimitiveSet::LinesOnly;

    GCodeOptimalCompressor tight(options);
    const auto a = tight.compress(path);
    options.toleranceMm = 0.01;
    GCodeOptimalCompressor medium(options);
    const auto b = medium.compress(path);
    options.toleranceMm = 0.1;
    GCodeOptimalCompressor loose(options);
    const auto c = loose.compress(path);

    ASSERT_EQ(a.error.code, ExportErrorCode::None);
    ASSERT_EQ(b.error.code, ExportErrorCode::None);
    ASSERT_EQ(c.error.code, ExportErrorCode::None);
    EXPECT_GE(a.program.stats.outputMotionBlocks,
              b.program.stats.outputMotionBlocks);
    EXPECT_GE(b.program.stats.outputMotionBlocks,
              c.program.stats.outputMotionBlocks);
}

TEST(OptimalCompressorTest, ReportDoesNotOverclaimArcOptimality) {
    // Higher-degree (non-polyline) input: the fixed-end arc existence
    // proof covers piecewise-linear input only, so exact optimality must
    // stay false.
    auto path = gcode_export_test::makeArcPath(
        v3(0, 0, 0), 10.0, 0.0, std::numbers::pi);
    CompressionOptions options = optionsWithTolerance(0.2);
    options.primitiveSet = PrimitiveSet::LinesAndArcs;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_FALSE(result.program.stats.exactOptimalWithinDeclaredModel);
    EXPECT_FALSE(result.program.stats.optimalityExplanation.empty());
}

TEST(OptimalCompressorTest, FastModeNeverWorseThanStrictFixture) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, std::numbers::pi, 24);

    CompressionOptions options = optionsWithTolerance(0.2);
    options.primitiveSet = PrimitiveSet::LinesAndArcs;
    GCodeOptimalCompressor strict(options);
    const auto strictResult = strict.compress(path);
    ASSERT_EQ(strictResult.error.code, ExportErrorCode::None);

    options.optimalityMode = OptimalityMode::FastGreedyContinuous;
    GCodeOptimalCompressor fast(options);
    const auto fastResult = fast.compress(path);
    ASSERT_EQ(fastResult.error.code, ExportErrorCode::None);
    EXPECT_LE(fastResult.program.stats.outputMotionBlocks,
              strictResult.program.stats.outputMotionBlocks);
}

TEST(OptimalCompressorTest, FastModeReportDoesNotClaimGlobalContinuousOptimum) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, std::numbers::pi, 24);
    CompressionOptions options = optionsWithTolerance(0.2);
    options.optimalityMode = OptimalityMode::FastGreedyContinuous;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_FALSE(result.program.stats.exactOptimalWithinDeclaredModel);
    EXPECT_NE(result.program.stats.optimalityExplanation.find(
                  "not count-optimal"),
              std::string::npos);
}

namespace {

std::size_t bruteForceMixedCount(const PiecewiseNurbsPath& path,
                                 const CompressionOptions& options) {
    std::vector<double> nodes{0.0};
    double cum = 0.0;
    for (std::size_t i = 0; i < path.numPieces(); ++i) {
        cum += path.piece(i).length();
        nodes.push_back(cum);
    }
    const std::size_t n = nodes.size();
    PrimitiveFitter fitter(options);
    std::vector<std::vector<bool>> feasible(n, std::vector<bool>(n, false));
    for (std::size_t i = 0; i + 1 < n; ++i) {
        for (std::size_t k = i + 1; k < n; ++k) {
            PathIntervalView view(path, nodes[i], nodes[k]);
            bool ok = fitter.fitLine(view).success;
            if (!ok && options.primitiveSet == PrimitiveSet::LinesAndArcs) {
                for (ExportArcPlane plane : {ExportArcPlane::XY,
                                             ExportArcPlane::XZ,
                                             ExportArcPlane::YZ}) {
                    if (ok) break;
                    ok = fitter.fitArc(view, plane, true).success ||
                         fitter.fitArc(view, plane, false).success;
                }
            }
            feasible[i][k] = ok;
        }
    }
    const std::size_t inf = std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> dp(n, inf);
    dp[0] = 0;
    for (std::size_t k = 1; k < n; ++k) {
        for (std::size_t i = 0; i < k; ++i) {
            if (dp[i] == inf || !feasible[i][k]) continue;
            dp[k] = std::min(dp[k], dp[i] + 1);
        }
    }
    return dp[n - 1];
}

} // namespace

TEST(OptimalCompressorTest, ArcLineCountMatchesBruteForce) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, 1.2, 6);
    CompressionOptions options = optionsWithTolerance(0.5);
    options.primitiveSet = PrimitiveSet::LinesAndArcs;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_EQ(result.program.stats.outputMotionBlocks,
              bruteForceMixedCount(path, options));
}

TEST(OptimalCompressorTest, PolylineArcOptimalityIsExactAfterGate) {
    // Piecewise-linear input: the §8.4.3 certified existence gate makes
    // the strict DP exact over the declared family, and the count must
    // match the brute-force optimum over the same candidate set.
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, 1.2, 6);
    CompressionOptions options = optionsWithTolerance(0.5);
    options.primitiveSet = PrimitiveSet::LinesAndArcs;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_TRUE(result.program.stats.exactOptimalWithinDeclaredModel);
    EXPECT_NE(result.program.stats.optimalityExplanation.find(
                  "bounded radius/sweep/plane/measured-axis family"),
              std::string::npos);
    EXPECT_EQ(result.program.stats.outputMotionBlocks,
              bruteForceMixedCount(path, options));
}

TEST(OptimalCompressorTest, ExecutionTieBreakKeepsCommandCount) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, std::numbers::pi, 12);

    CompressionOptions options = optionsWithTolerance(0.2);
    GCodeOptimalCompressor reference(options);
    const auto ref = reference.compress(path);
    ASSERT_EQ(ref.error.code, ExportErrorCode::None);

    options.useExecutionTieBreak = true;
    GCodeOptimalCompressor tieBreak(options);
    const auto tb = tieBreak.compress(path);
    ASSERT_EQ(tb.error.code, ExportErrorCode::None);
    EXPECT_EQ(tb.program.stats.outputMotionBlocks,
              ref.program.stats.outputMotionBlocks);
}

namespace {

double distanceToPrimitive(const ExportedPrimitive& p,
                           const tether::motion::RVec& q) {
    if (p.kind == PrimitiveKind::Line) {
        const double ax = p.begin.unchecked(0);
        const double ay = p.begin.unchecked(1);
        const double az = p.begin.unchecked(2);
        const double bx = p.end.unchecked(0);
        const double by = p.end.unchecked(1);
        const double bz = p.end.unchecked(2);
        const double dx = bx - ax, dy = by - ay, dz = bz - az;
        const double len2 = dx * dx + dy * dy + dz * dz;
        double t = 0.0;
        if (len2 > 0.0) {
            t = ((q.unchecked(0) - ax) * dx + (q.unchecked(1) - ay) * dy +
                 (q.unchecked(2) - az) * dz) /
                len2;
            t = std::clamp(t, 0.0, 1.0);
        }
        const double cx = ax + t * dx, cy = ay + t * dy, cz = az + t * dz;
        return std::sqrt((q.unchecked(0) - cx) * (q.unchecked(0) - cx) +
                         (q.unchecked(1) - cy) * (q.unchecked(1) - cy) +
                         (q.unchecked(2) - cz) * (q.unchecked(2) - cz));
    }
    std::size_t u = 0, v = 1;
    switch (p.plane) {
        case ExportArcPlane::XY: u = 0; v = 1; break;
        case ExportArcPlane::XZ: u = 2; v = 0; break;
        case ExportArcPlane::YZ: u = 1; v = 2; break;
    }
    const double rho = std::hypot(q.unchecked(u) - p.center.unchecked(u),
                                  q.unchecked(v) - p.center.unchecked(v));
    const double theta0 =
        std::atan2(p.begin.unchecked(v) - p.center.unchecked(v),
                   p.begin.unchecked(u) - p.center.unchecked(u));
    const double theta = std::atan2(q.unchecked(v) - p.center.unchecked(v),
                                    q.unchecked(u) - p.center.unchecked(u));
    double d = theta - theta0;
    const double twoPi = 2.0 * std::numbers::pi;
    if (p.sweepRad > 0.0) {
        while (d < 0.0) d += twoPi;
        if (d <= p.sweepRad + 1e-12) return std::abs(rho - p.radiusMm);
    } else {
        while (d > 0.0) d -= twoPi;
        if (d >= p.sweepRad - 1e-12) return std::abs(rho - p.radiusMm);
    }
    return std::min(p.begin.distanceTo(q), p.end.distanceTo(q));
}

} // namespace

TEST(OptimalCompressorTest, SampledDeviationWithinTolerance) {
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 15.0, 0.0, std::numbers::pi, 40);
    CompressionOptions options = optionsWithTolerance(0.1);
    options.primitiveSet = PrimitiveSet::LinesAndArcs;
    GCodeOptimalCompressor compressor(options);
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);

    const double total = path.totalLength();
    for (int i = 0; i <= 400; ++i) {
        const double s = total * static_cast<double>(i) / 400.0;
        const auto q = path.evaluatePosition(s);
        double best = std::numeric_limits<double>::infinity();
        for (const auto& p : result.program.primitives) {
            best = std::min(best, distanceToPrimitive(p, q));
        }
        EXPECT_LE(best, options.toleranceMm + 1e-9) << "s=" << s;
    }
    // The certified bound must respect the emission-reserved budget.
    EXPECT_LE(result.program.stats.maxCertifiedDeviationMm,
              options.toleranceMm - options.textEmissionMarginMm + 1e-15);
}

TEST(OptimalCompressorTest, FarthestReachFromReportsCertifiedEndpoint) {
    // A straight polyline is reachable end-to-end by a single line.
    auto line = gcode_export_test::makePolylinePath(
        {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}});
    CompressionOptions options = optionsWithTolerance(0.01);
    options.primitiveSet = PrimitiveSet::LinesOnly;
    PrimitiveFitter fitter(options);
    const FarthestReach lineReach = farthestReachFrom(
        line, 0.0, line.totalLength(), MotionRole::Feed, options, fitter);
    EXPECT_TRUE(lineReach.found);
    EXPECT_NEAR(lineReach.endS, line.totalLength(), 1e-9);

    // A circular arc is only reachable up to the certified line-fit limit;
    // the returned endpoint must itself admit a certified primitive.
    auto arc = gcode_export_test::makeArcPath(v3(0, 0, 0), 10.0, 0.0, 1.0);
    const FarthestReach arcReach = farthestReachFrom(
        arc, 0.0, arc.totalLength(), MotionRole::Feed, options, fitter);
    EXPECT_TRUE(arcReach.found);
    EXPECT_GT(arcReach.endS, 0.0);
    EXPECT_LT(arcReach.endS, arc.totalLength());
    PathIntervalView view(arc, 0.0, arcReach.endS);
    EXPECT_TRUE(fitter.fitLine(view).success);
}

TEST(OptimalCompressorTest, FastModeSolvesEverySemanticGroup) {
    // Three continuous circular-arc pieces on one circle, split into
    // separate semantic groups by hard breaks. The greedy fast mode must
    // solve each group independently: valid output in lines-only mode,
    // and no primitive straddling a hard break.
    const tether::motion::RVec center = v3(0, 0, 0);
    const double radius = 10.0;
    const tether::motion::RVec axis1 = v3(1, 0, 0);
    const tether::motion::RVec axis2 = v3(0, 1, 0);
    std::vector<tether::motion::NurbsCurve> pieces;
    pieces.push_back(tether::motion::NurbsCurve::fromArc(
        center, radius, axis1, axis2, 0.0, 0.7));
    pieces.push_back(tether::motion::NurbsCurve::fromArc(
        center, radius, axis1, axis2, 0.7, 0.5));
    pieces.push_back(tether::motion::NurbsCurve::fromArc(
        center, radius, axis1, axis2, 1.2, 0.9));
    PiecewiseNurbsPath path(std::move(pieces));

    ExportInputMetadata metadata;
    metadata.hardBreakS = {path.piece(0).length(),
                           path.piece(0).length() + path.piece(1).length()};

    CompressionOptions options = optionsWithTolerance(0.05);
    options.primitiveSet = PrimitiveSet::LinesOnly;

    options.optimalityMode = OptimalityMode::PieceVertexOptimal;
    GCodeOptimalCompressor strict(options);
    const auto strictResult = strict.compress(path, metadata);
    ASSERT_EQ(strictResult.error.code, ExportErrorCode::None);
    EXPECT_GT(strictResult.program.stats.coverabilityInsertedNodes, 0u);

    options.optimalityMode = OptimalityMode::FastGreedyContinuous;
    GCodeOptimalCompressor fast(options);
    const auto fastResult = fast.compress(path, metadata);
    ASSERT_EQ(fastResult.error.code, ExportErrorCode::None);
    EXPECT_GT(fastResult.program.stats.outputMotionBlocks, 0u);
    // Greedy farthest-reach must not produce more blocks than the strict
    // optimum scaled by a generous slack factor — it matches exactly on
    // symmetric fixtures, so 2x is a regression-proof quality gate.
    EXPECT_LE(fastResult.program.stats.outputMotionBlocks,
              2u * strictResult.program.stats.outputMotionBlocks);
    for (const auto& p : fastResult.program.primitives) {
        // No primitive may straddle a hard break.
        for (double hb : metadata.hardBreakS) {
            EXPECT_FALSE(p.sourceS0 < hb - 1e-9 &&
                         p.sourceS1 > hb + 1e-9);
        }
        // Every emitted primitive remains exactly certified.
        EXPECT_TRUE(p.certificate.feasible);
    }
}

TEST(OptimalCompressorTest, FastModeExecutionTieBreakMultiGroup) {
    // The state-expanded execution tie-break must also run on the
    // enriched node set in fast mode: multi-group input, hard breaks,
    // and useExecutionTieBreak together must still produce a valid
    // result that respects every hard break.
    const tether::motion::RVec center = v3(0, 0, 0);
    const double radius = 10.0;
    const tether::motion::RVec axis1 = v3(1, 0, 0);
    const tether::motion::RVec axis2 = v3(0, 1, 0);
    std::vector<tether::motion::NurbsCurve> pieces;
    pieces.push_back(tether::motion::NurbsCurve::fromArc(
        center, radius, axis1, axis2, 0.0, 0.7));
    pieces.push_back(tether::motion::NurbsCurve::fromArc(
        center, radius, axis1, axis2, 0.7, 0.5));
    pieces.push_back(tether::motion::NurbsCurve::fromArc(
        center, radius, axis1, axis2, 1.2, 0.9));
    PiecewiseNurbsPath path(std::move(pieces));

    ExportInputMetadata metadata;
    metadata.hardBreakS = {path.piece(0).length(),
                           path.piece(0).length() + path.piece(1).length()};

    CompressionOptions options = optionsWithTolerance(0.05);
    options.primitiveSet = PrimitiveSet::LinesOnly;
    options.optimalityMode = OptimalityMode::FastGreedyContinuous;

    GCodeOptimalCompressor plain(options);
    const auto plainResult = plain.compress(path, metadata);
    ASSERT_EQ(plainResult.error.code, ExportErrorCode::None);

    options.useExecutionTieBreak = true;
    GCodeOptimalCompressor tieBreak(options);
    const auto tbResult = tieBreak.compress(path, metadata);
    ASSERT_EQ(tbResult.error.code, ExportErrorCode::None);
    // Block-count parity with plain fast mode is NOT guaranteed: the
    // first solve picks different primitives under the execution-cost
    // tie-break, which yields different certificate witness positions,
    // which diverge the witness-driven node enrichment — so the final
    // enriched node sets (and block counts) legitimately differ. What
    // must hold is a valid result that respects the hard breaks.
    EXPECT_GT(tbResult.program.stats.outputMotionBlocks, 0u);
    for (const auto& p : tbResult.program.primitives) {
        for (double hb : metadata.hardBreakS) {
            EXPECT_FALSE(p.sourceS0 < hb - 1e-9 &&
                         p.sourceS1 > hb + 1e-9);
        }
    }
}

TEST(OptimalCompressorTest, FastModeMatchesStrictOnSymmetricArc) {
    // Greedy farthest-reach on a uniformly tessellated circle reaches the
    // same block count as the strict optimum — the reach is symmetric, so
    // greedy never loses. This pins the fast mode's compression quality.
    auto path = gcode_export_test::makeTessellatedArc(
        v3(0, 0, 0), 10.0, 0.0, 2.0 * std::numbers::pi, 64);

    CompressionOptions strictOpts = optionsWithTolerance(0.05);
    strictOpts.primitiveSet = PrimitiveSet::LinesOnly;
    GCodeOptimalCompressor strict(strictOpts);
    const auto strictResult = strict.compress(path);
    ASSERT_EQ(strictResult.error.code, ExportErrorCode::None);

    CompressionOptions options = strictOpts;
    options.optimalityMode = OptimalityMode::FastGreedyContinuous;
    GCodeOptimalCompressor fast(options);
    const auto fastResult = fast.compress(path);
    ASSERT_EQ(fastResult.error.code, ExportErrorCode::None);
    EXPECT_EQ(fastResult.program.stats.outputMotionBlocks,
              strictResult.program.stats.outputMotionBlocks);
    EXPECT_FALSE(fastResult.program.stats.exactOptimalWithinDeclaredModel);
}

TEST(OptimalCompressorTest, FastModeSolvesSingleCurvedPieceLinesOnly) {
    // Coverability subdivision gives even a single curved piece a
    // lines-only solution. The greedy fast mode must complete it with the
    // same block count as strict — the subdivided nodes are dense enough
    // that farthest-reach never loses on a symmetric arc.
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), 10.0, 0.0, 1.0);
    CompressionOptions options = optionsWithTolerance(0.05);
    options.primitiveSet = PrimitiveSet::LinesOnly;

    options.optimalityMode = OptimalityMode::PieceVertexOptimal;
    GCodeOptimalCompressor strict(options);
    const auto strictResult = strict.compress(path);
    ASSERT_EQ(strictResult.error.code, ExportErrorCode::None);

    options.optimalityMode = OptimalityMode::FastGreedyContinuous;
    GCodeOptimalCompressor fast(options);
    const auto result = fast.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_GT(result.program.stats.coverabilityInsertedNodes, 0u);
    EXPECT_EQ(result.program.stats.outputMotionBlocks,
              strictResult.program.stats.outputMotionBlocks);
    for (const auto& p : result.program.primitives)
        EXPECT_TRUE(p.certificate.feasible);
}

TEST(OptimalCompressorTest, RandomPrunedSolverMatchesBruteForce) {
    std::mt19937 rng(12345u);
    std::uniform_real_distribution<double> step(0.5, 2.0);
    std::uniform_real_distribution<double> bend(-0.6, 0.6);

    for (int trial = 0; trial < 20; ++trial) {
        const int segments = 5 + (trial % 4); // 5..8 pieces -> <= 9 nodes
        std::vector<std::array<double, 3>> pts;
        double x = 0.0;
        double y = 0.0;
        pts.push_back({x, y, 0.0});
        for (int i = 0; i < segments; ++i) {
            x += step(rng);
            y += bend(rng);
            pts.push_back({x, y, 0.0});
        }
        auto path = gcode_export_test::makePolylinePath(pts);

        for (PrimitiveSet set : {PrimitiveSet::LinesOnly,
                                 PrimitiveSet::LinesAndArcs}) {
            CompressionOptions options = optionsWithTolerance(0.08);
            options.primitiveSet = set;
            GCodeOptimalCompressor compressor(options);
            const auto result = compressor.compress(path);
            ASSERT_EQ(result.error.code, ExportErrorCode::None);
            EXPECT_EQ(result.program.stats.outputMotionBlocks,
                      bruteForceMixedCount(path, options))
                << "trial=" << trial << " set=" << static_cast<int>(set);
        }
    }
}

TEST(OptimalCompressorTest, ReachPruningDoesNotChangeResult) {
    // The FW/BW reach bounds are conservative: disabling them must produce
    // the identical primitive chain (same kinds, source intervals, and
    // counts), only slower.
    std::mt19937 rng(777u);
    std::uniform_real_distribution<double> step(0.5, 2.0);
    std::uniform_real_distribution<double> bend(-0.6, 0.6);

    auto primitiveSignature =
        [](const std::vector<ExportedPrimitive>& prims) {
            std::string sig;
            for (const auto& p : prims) {
                sig += std::to_string(static_cast<int>(p.kind)) + ":" +
                       std::to_string(p.sourceS0) + ":" +
                       std::to_string(p.sourceS1) + ";";
            }
            return sig;
        };

    for (int trial = 0; trial < 12; ++trial) {
        const int segments = 5 + (trial % 3);
        std::vector<std::array<double, 3>> pts;
        double x = 0.0;
        double y = 0.0;
        pts.push_back({x, y, 0.0});
        for (int i = 0; i < segments; ++i) {
            x += step(rng);
            y += bend(rng);
            pts.push_back({x, y, 0.0});
        }
        auto path = gcode_export_test::makePolylinePath(pts);

        for (PrimitiveSet set : {PrimitiveSet::LinesOnly,
                                 PrimitiveSet::LinesAndArcs}) {
            CompressionOptions on = optionsWithTolerance(0.08);
            on.primitiveSet = set;
            CompressionOptions off = on;
            off.disableReachPruning = true;

            GCodeOptimalCompressor withPruning(on);
            const auto a = withPruning.compress(path);
            ASSERT_EQ(a.error.code, ExportErrorCode::None);

            GCodeOptimalCompressor noPruning(off);
            const auto b = noPruning.compress(path);
            ASSERT_EQ(b.error.code, ExportErrorCode::None);

            EXPECT_EQ(a.program.stats.outputMotionBlocks,
                      b.program.stats.outputMotionBlocks)
                << "trial=" << trial << " set=" << static_cast<int>(set);
            EXPECT_EQ(a.program.stats.outputLines,
                      b.program.stats.outputLines);
            EXPECT_EQ(a.program.stats.outputArcs, b.program.stats.outputArcs);
            EXPECT_EQ(a.program.stats.maxCertifiedDeviationMm,
                      b.program.stats.maxCertifiedDeviationMm);
            EXPECT_EQ(primitiveSignature(a.program.primitives),
                      primitiveSignature(b.program.primitives))
                << "trial=" << trial << " set=" << static_cast<int>(set);
        }
    }
}

TEST(OptimalCompressorTest, BridgeabilitySplitDoesNotChangeResult) {
    // The junction-bridgeability prepass splits groups at junctions where
    // even the minimal adjacent piece pair cannot be covered within
    // tolerance. That split is sound: any primitive covering a superset
    // would restrict to a valid cover of the pair, so no optimal chain
    // ever bridges such a junction. Disabling the split must therefore
    // produce the identical primitive chain, only slower.
    std::mt19937 rng(4242u);
    std::uniform_real_distribution<double> step(0.5, 2.0);
    std::uniform_real_distribution<double> bend(-0.6, 0.6);

    auto primitiveSignature =
        [](const std::vector<ExportedPrimitive>& prims) {
            std::string sig;
            for (const auto& p : prims) {
                sig += std::to_string(static_cast<int>(p.kind)) + ":" +
                       std::to_string(p.sourceS0) + ":" +
                       std::to_string(p.sourceS1) + ";";
            }
            return sig;
        };

    for (int trial = 0; trial < 12; ++trial) {
        const int segments = 5 + (trial % 3);
        std::vector<std::array<double, 3>> pts;
        double x = 0.0;
        double y = 0.0;
        pts.push_back({x, y, 0.0});
        for (int i = 0; i < segments; ++i) {
            x += step(rng);
            y += bend(rng);
            pts.push_back({x, y, 0.0});
        }
        auto path = gcode_export_test::makePolylinePath(pts);

        for (PrimitiveSet set : {PrimitiveSet::LinesOnly,
                                 PrimitiveSet::LinesAndArcs}) {
            CompressionOptions on = optionsWithTolerance(0.08);
            on.primitiveSet = set;
            on.optimalityMode = OptimalityMode::PieceVertexOptimal;
            CompressionOptions off = on;
            off.disableBridgeabilitySplit = true;

            GCodeOptimalCompressor withSplit(on);
            const auto a = withSplit.compress(path);
            ASSERT_EQ(a.error.code, ExportErrorCode::None);

            GCodeOptimalCompressor noSplit(off);
            const auto b = noSplit.compress(path);
            ASSERT_EQ(b.error.code, ExportErrorCode::None);

            EXPECT_EQ(a.program.stats.outputMotionBlocks,
                      b.program.stats.outputMotionBlocks)
                << "trial=" << trial << " set=" << static_cast<int>(set);
            EXPECT_EQ(a.program.stats.outputLines,
                      b.program.stats.outputLines);
            EXPECT_EQ(a.program.stats.outputArcs, b.program.stats.outputArcs);
            EXPECT_EQ(a.program.stats.maxCertifiedDeviationMm,
                      b.program.stats.maxCertifiedDeviationMm);
            EXPECT_EQ(primitiveSignature(a.program.primitives),
                      primitiveSignature(b.program.primitives))
                << "trial=" << trial << " set=" << static_cast<int>(set);
        }
    }
}

namespace {

/// Degree-3 Bézier with inflecting curvature (snake shape): neither a line
/// nor a single circular arc can cover it within tight tolerance. Control
/// points chosen so endpoints sit exactly on the chord direction of any
/// neighbours the test attaches.
tether::motion::NurbsCurve makeSnakeCubic(double length, double amplitude) {
    std::vector<tether::motion::RVec> cps = {
        v3(0.0, 0.0, 0.0),
        v3(length / 3.0, amplitude, 0.0),
        v3(2.0 * length / 3.0, -amplitude, 0.0),
        v3(length, 0.0, 0.0),
    };
    std::vector<double> weights = {1.0, 1.0, 1.0, 1.0};
    std::vector<double> knots = {0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0};
    return tether::motion::NurbsCurve(cps, weights, knots, 3);
}

} // namespace

TEST(OptimalCompressorTest, UncoverableSplinePieceIsSubdividedNotInfeasible) {
    // Regression test for the kissen failure: "no feasible primitive chain
    // in group [...]". A recompressed B-spline piece can be neither line-
    // nor arc-shaped within tolerance. Because nodes existed only at piece
    // boundaries, the strict solver had no way to represent such a piece at
    // all and the whole group failed. The coverability subdivision must
    // insert interior nodes instead.
    std::vector<tether::motion::NurbsCurve> pieces;
    pieces.push_back(makeSnakeCubic(12.0, 4.0));
    PiecewiseNurbsPath path(std::move(pieces));

    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None)
        << result.error.message;
    EXPECT_GE(result.program.stats.coverabilitySplitPieces, 1u);
    EXPECT_GE(result.program.stats.coverabilityInsertedNodes, 1u);
    ASSERT_GE(result.program.primitives.size(), 2u)
        << "a single primitive cannot cover the snake; expect a chain";
    EXPECT_LE(result.program.stats.maxCertifiedDeviationMm, 0.02);

    // The emitted chain must be continuous end-to-end.
    for (std::size_t i = 0; i + 1 < result.program.primitives.size(); ++i) {
        for (std::size_t d = 0; d < 3; ++d) {
            EXPECT_NEAR(result.program.primitives[i].end.unchecked(d),
                        result.program.primitives[i + 1].begin.unchecked(d),
                        1e-9);
        }
    }
}

TEST(OptimalCompressorTest, MixedLineSplineLinePathCompresses) {
    // Straight runs flank a curved spline region: the lines must still
    // compress to single primitives each, the spline region must be covered
    // by a chain of small primitives, and the whole path must stay
    // continuous.
    const double snakeStart = 5.0;
    std::vector<tether::motion::NurbsCurve> pieces;
    pieces.push_back(tether::motion::NurbsCurve::fromLine(v3(0, 0, 0),
                                                          v3(snakeStart, 0, 0)));
    pieces.push_back(makeSnakeCubic(10.0, 3.0));
    pieces.push_back(tether::motion::NurbsCurve::fromLine(
        v3(snakeStart + 10.0, 0, 0), v3(snakeStart + 15.0, 0, 0)));
    // Fix connectivity: the snake must start where the first line ends.
    // (makeSnakeCubic starts at the origin, so translate its control
    // points.)
    {
        auto cps = pieces[1].controlPoints();
        for (auto& cp : cps) cp[0] += snakeStart;
        pieces[1] = tether::motion::NurbsCurve(cps, pieces[1].weights(),
                                               pieces[1].knots(),
                                               pieces[1].degree());
    }
    PiecewiseNurbsPath path(std::move(pieces));

    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None)
        << result.error.message;
    EXPECT_LE(result.program.stats.maxCertifiedDeviationMm, 0.02);
    // Continuity across the whole chain.
    for (std::size_t i = 0; i + 1 < result.program.primitives.size(); ++i) {
        for (std::size_t d = 0; d < 3; ++d) {
            EXPECT_NEAR(result.program.primitives[i].end.unchecked(d),
                        result.program.primitives[i + 1].begin.unchecked(d),
                        1e-9);
        }
    }
    // Coverage: chained primitives must span the whole path length.
    EXPECT_NEAR(result.program.primitives.front().sourceS0, 0.0, 1e-9);
    EXPECT_NEAR(result.program.primitives.back().sourceS1,
                path.totalLength(), 1e-9);
}

TEST(OptimalCompressorTest, ExactArcPieceNeedsNoSubdivision) {
    // Sanity: exact circular input is coverable as-is, so the subdivision
    // pre-pass must not insert nodes or otherwise disturb it.
    auto path = gcode_export_test::makeArcPath(v3(0, 0, 0), 10.0, 0.0, 1.5);
    GCodeOptimalCompressor compressor(optionsWithTolerance(0.02));
    const auto result = compressor.compress(path);
    ASSERT_EQ(result.error.code, ExportErrorCode::None)
        << result.error.message;
    EXPECT_EQ(result.program.stats.coverabilitySplitPieces, 0u);
    EXPECT_EQ(result.program.stats.coverabilityInsertedNodes, 0u);
    EXPECT_EQ(result.program.primitives.size(), 1u);
    EXPECT_NE(result.program.primitives[0].kind, PrimitiveKind::Line);
}
