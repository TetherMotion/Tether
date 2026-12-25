/// @file test_PlanningSegmentBuilder.cpp
/// @brief Tests for PlanningSegmentBuilder, computeTimeFromFeedRate,
///        and CornerAnalysis::deviationPercentage.

#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/gcode/GCodeInterpreter.hpp"
#include "tether/gcode/motion/InterpolationStrategy.hpp"
#include "tether/gcode/motion/G64CornerMode.hpp"

#include <gtest/gtest.h>
#include <cmath>

using namespace GCode;

// ── Test G-code snippets ─────────────────────────────────────────────────────

static const char* SQUARE_GCODE =
    "G21\n"           // mm units
    "G90\n"           // absolute positioning
    "G0 X0 Y0 Z5\n"   // rapid to start
    "G1 X100 Y0 Z5 F3000\n"
    "G1 X100 Y100 Z5 F3000\n"
    "G1 X0 Y100 Z5 F3000\n"
    "G1 X0 Y0 Z5 F3000\n"
    "M30\n";

static const char* ARC_GCODE =
    "G21\n"
    "G90\n"
    "G17\n"           // XY plane
    "G0 X0 Y0 Z5\n"
    "G2 X50 Y0 I25 J0 F1500\n"  // CW arc, radius 25
    "M30\n";

static const char* INCREMENTAL_GCODE =
    "G21\n"
    "G91\n"           // incremental
    "G0 X0 Y0 Z5\n"
    "G1 X50 Y0 F3000\n"   // move +50 X
    "G1 X50 Y0 F3000\n"   // move +50 X (total 100)
    "M30\n";

static const char* INCH_GCODE =
    "G20\n"           // inches
    "G90\n"
    "G0 X0 Y0 Z1\n"   // 1 inch = 25.4mm
    "G1 X1 Y0 F100\n"  // 1 inch move
    "M30\n";

// ── PlanningSegmentBuilder tests ─────────────────────────────────────────────

TEST(PlanningSegmentBuilder, ParsesSquareToolpath) {
    auto result = PlanningSegmentBuilder::fromText(SQUARE_GCODE);
    EXPECT_TRUE(result.error.ok()) << "Parse error";
    EXPECT_FALSE(result.segments.empty());
    EXPECT_GT(result.segments.size(), 0u);
}

TEST(PlanningSegmentBuilder, SquareToolpathBounds) {
    auto result = PlanningSegmentBuilder::fromText(SQUARE_GCODE);
    ASSERT_TRUE(result.error.ok());
    ASSERT_FALSE(result.segments.empty());

    double minX = 1e9, maxX = -1e9;
    double minY = 1e9, maxY = -1e9;
    for (const auto& s : result.segments) {
        minX = std::min(minX, s.start[0]);
        maxX = std::max(maxX, s.start[0]);
        minY = std::min(minY, s.start[1]);
        maxY = std::max(maxY, s.start[1]);
    }
    // Also check end positions
    for (const auto& s : result.segments) {
        minX = std::min(minX, s.end[0]);
        maxX = std::max(maxX, s.end[0]);
        minY = std::min(minY, s.end[1]);
        maxY = std::max(maxY, s.end[1]);
    }

    EXPECT_NEAR(minX, 0.0, 0.1);
    EXPECT_NEAR(maxX, 100.0, 0.1);
    EXPECT_NEAR(minY, 0.0, 0.1);
    EXPECT_NEAR(maxY, 100.0, 0.1);
}

TEST(PlanningSegmentBuilder, ArcIsPreserved) {
    auto result = PlanningSegmentBuilder::fromText(ARC_GCODE);
    ASSERT_TRUE(result.error.ok());
    ASSERT_FALSE(result.segments.empty());

    // The arc should be a single ArcCW segment (not tessellated)
    int arcCount = 0;
    for (const auto& s : result.segments) {
        if (s.isArc()) ++arcCount;
    }
    EXPECT_GE(arcCount, 1) << "Arc should be preserved as a single segment";

    // Check arc geometry
    for (const auto& s : result.segments) {
        if (s.isArc()) {
            EXPECT_NEAR(s.arcRadius, 25.0, 0.1);
            // Path length = |sweep| * radius ≈ π * 25 ≈ 78.5
            EXPECT_GT(s.segmentLength, 70.0);
            EXPECT_LT(s.segmentLength, 90.0);
        }
    }
}

TEST(PlanningSegmentBuilder, IncrementalPositioning) {
    auto result = PlanningSegmentBuilder::fromText(INCREMENTAL_GCODE);
    ASSERT_TRUE(result.error.ok());
    ASSERT_FALSE(result.segments.empty());

    // Final X should be 100 (two +50 moves)
    double finalX = result.segments.back().end[0];
    EXPECT_NEAR(finalX, 100.0, 0.5);
}

TEST(PlanningSegmentBuilder, InchUnitsConversion) {
    auto result = PlanningSegmentBuilder::fromText(INCH_GCODE);
    ASSERT_TRUE(result.error.ok());
    ASSERT_FALSE(result.segments.empty());

    // Final X should be 1 inch = 25.4mm
    double finalX = result.segments.back().end[0];
    EXPECT_NEAR(finalX, 25.4, 0.5);
}

TEST(PlanningSegmentBuilder, EmptyGcodeReturnsError) {
    auto result = PlanningSegmentBuilder::fromText("; just a comment\n\n  \n");
    // Should either return error or return empty segments
    if (result.error.ok()) {
        EXPECT_TRUE(result.segments.empty());
    }
}

TEST(PlanningSegmentBuilder, BlockMetadataPopulated) {
    auto result = PlanningSegmentBuilder::fromText(SQUARE_GCODE);
    ASSERT_TRUE(result.error.ok());
    EXPECT_FALSE(result.blocks.empty());

    // Should have blocks with line numbers
    bool hasLineNumber = false;
    for (const auto& blk : result.blocks) {
        if (blk.lineNumber > 0) hasLineNumber = true;
    }
    EXPECT_TRUE(hasLineNumber);
}

// ── computeTimeFromFeedRate tests ────────────────────────────────────────────

TEST(PlanningSegmentComputeTime, LinearMove) {
    PlanningSegment seg;
    seg.motionType = SegmentMotionType::Linear;
    seg.feedRate = 3000.0;  // mm/min = 50 mm/s
    seg.segmentLength = 100.0;  // mm
    seg.computeTimeFromFeedRate();
    // time = 100 / 50 = 2.0 seconds
    EXPECT_NEAR(seg.segmentTime, 2.0, 0.001);
}

TEST(PlanningSegmentComputeTime, RapidMove) {
    PlanningSegment seg;
    seg.motionType = SegmentMotionType::Rapid;
    seg.isRapid = true;
    seg.feedRate = 100.0;  // mm/min = 1.67 mm/s (below 200 minimum)
    seg.segmentLength = 100.0;
    seg.computeTimeFromFeedRate();
    // Should use minimum 200 mm/s for rapid
    // time = 100 / 200 = 0.5 seconds
    EXPECT_NEAR(seg.segmentTime, 0.5, 0.001);
}

TEST(PlanningSegmentComputeTime, ZeroLengthSegment) {
    PlanningSegment seg;
    seg.motionType = SegmentMotionType::Linear;
    seg.feedRate = 3000.0;
    seg.segmentLength = 0.0;
    seg.computeTimeFromFeedRate();
    // Should get minimum 1ms
    EXPECT_NEAR(seg.segmentTime, 0.001, 1e-9);
}

TEST(PlanningSegmentComputeTime, CustomParameters) {
    PlanningSegment seg;
    seg.motionType = SegmentMotionType::Rapid;
    seg.isRapid = true;
    seg.feedRate = 100.0;
    seg.segmentLength = 100.0;
    seg.computeTimeFromFeedRate(500.0, 0.01);  // min rapid 500 mm/s, min time 10ms
    // time = 100 / 500 = 0.2 seconds
    EXPECT_NEAR(seg.segmentTime, 0.2, 0.001);
}

// ── CornerAnalysis::deviationPercentage tests ────────────────────────────────

TEST(CornerAnalysisDeviationPercentage, StraightSegments) {
    // Two collinear segments (0° turn) → 100%
    PlanningSegment seg1, seg2;
    seg1.start = Position{};  // (0,0,0)
    seg1.end = Position{};
    seg1.end[0] = 10.0;  // (10,0,0)

    seg2.start = seg1.end;
    seg2.end = Position{};
    seg2.end[0] = 20.0;  // (20,0,0)

    auto analysis = CornerAnalyzer::analyze(seg1, seg2);
    EXPECT_NEAR(analysis.deviationPercentage, 100.0, 0.5);
}

TEST(CornerAnalysisDeviationPercentage, RightAngle) {
    // 90° turn → cos(45°) × 100 ≈ 70.7%
    PlanningSegment seg1, seg2;
    seg1.start = Position{};
    seg1.end = Position{};
    seg1.end[0] = 10.0;  // (10,0,0)

    seg2.start = seg1.end;
    seg2.end = Position{};
    seg2.end[0] = 10.0;  // keep X=10
    seg2.end[1] = 10.0;  // (10,10,0)

    auto analysis = CornerAnalyzer::analyze(seg1, seg2);
    EXPECT_NEAR(analysis.deviationPercentage, 70.71, 1.0);
}

TEST(CornerAnalysisDeviationPercentage, FullReversal) {
    // 180° reversal → cos(90°) × 100 = 0%
    PlanningSegment seg1, seg2;
    seg1.start = Position{};
    seg1.end = Position{};
    seg1.end[0] = 10.0;  // (10,0,0)

    seg2.start = seg1.end;
    seg2.end = Position{};
    // Move back to origin
    seg2.end[0] = 0.0;  // (0,0,0)

    auto analysis = CornerAnalyzer::analyze(seg1, seg2);
    EXPECT_NEAR(analysis.deviationPercentage, 0.0, 0.5);
}

// ── Passthrough command tests ────────────────────────────────────────────────

namespace {

const PlanningCommand* findCommand(const PlanningSegmentResult& result,
                                   const std::string& text) {
    for (const auto& c : result.commands) {
        if (c.text == text) return &c;
    }
    return nullptr;
}

bool hasCommandText(const PlanningSegmentResult& result,
                    const std::string& text) {
    return findCommand(result, text) != nullptr;
}

} // namespace

TEST(PlanningSegmentBuilder, PassthroughPreservesNonMotionCommands) {
    static const char* gcode =
        "G21\n"            // 1 consumed
        "G90\n"            // 2 consumed
        "M82\n"            // 3 consumed
        "G0 X0 Y0 Z0.2 F3000\n"  // 4 → segment 0
        "M106 S128\n"           // 5 → command
        "G1 X10 Y0 E1 F600\n"   // 6 → segment 1
        "; layer marker\n"     // 7 → comment command
        "G1 X10 Y10 E2 F600\n" // 8 → segment 2
        "M107\n"                // 9 → command
        "M30\n";                // 10 → command

    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok());
    ASSERT_EQ(result.segments.size(), 3u);

    // Exactly the non-motion, non-consumed lines survive, verbatim.
    ASSERT_EQ(result.commands.size(), 4u);
    EXPECT_EQ(result.commands[0].text, "M106 S128");
    EXPECT_EQ(result.commands[1].text, "; layer marker");
    EXPECT_EQ(result.commands[2].text, "M107");
    EXPECT_EQ(result.commands[3].text, "M30");

    // Consumed modal/state words must NOT appear.
    for (const char* consumed :
         {"G21", "G90", "M82", "G0 X0 Y0 Z0.2 F3000", "G1 X10 Y0 E1 F600"}) {
        EXPECT_FALSE(hasCommandText(result, consumed))
            << "consumed/motion line leaked into commands: " << consumed;
    }
}

TEST(PlanningSegmentBuilder, PassthroughAnchorsCommandsBetweenSegments) {
    static const char* gcode =
        "G21\n"                 // 1
        "G90\n"                 // 2
        "G1 X10 Y0 F600\n"      // 3 → segment 0
        "M106 S200\n"           // 4 → command, after segment 0
        "G1 X20 Y0 F600\n"      // 5 → segment 1
        "M107\n"                // 6 → command, after segment 1
        "G1 X30 Y0 F600\n";     // 7 → segment 2

    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok());
    ASSERT_EQ(result.segments.size(), 3u);
    ASSERT_EQ(result.commands.size(), 2u);

    EXPECT_EQ(result.commands[0].text, "M106 S200");
    EXPECT_EQ(result.commands[0].lineNumber, 4);
    EXPECT_EQ(result.commands[0].afterSegmentIndex, 1u);

    EXPECT_EQ(result.commands[1].text, "M107");
    EXPECT_EQ(result.commands[1].lineNumber, 6);
    EXPECT_EQ(result.commands[1].afterSegmentIndex, 2u);
}

TEST(PlanningSegmentBuilder, PassthroughPreservesTrailingComments) {
    static const char* gcode =
        "G21\n"
        "G90\n"
        "G1 X10 Y0 F600\n"
        "M106 S255 ; fan full speed\n"
        "G1 X20 Y0 F600\n";

    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok());
    const auto* cmd = findCommand(result, "M106 S255 ; fan full speed");
    ASSERT_NE(cmd, nullptr) << "verbatim text incl. comment not preserved";
}

TEST(PlanningSegmentBuilder, ConsumedModalCommandsAreNotPassthrough) {
    // Modal/state words whose semantics the parser already baked into
    // machine coordinates must be consumed, never re-emitted: re-emitting
    // e.g. G91 would flip the output back to relative coordinates.
    static const char* gcode =
        "G20\n"        // units in
        "G21\n"        // units mm
        "G90\n"        // absolute
        "G91\n"        // incremental
        "M82\n"        // absolute E
        "M83\n"        // relative E
        "G54\n"        // WCS select
        "G55.1\n"      // extended WCS
        "G92 X0 Y0\n"  // position set
        "G92.1\n"      // offset clear
        "G10 L2 P1 X0 Y0\n"  // WCS set
        "G17\n"        // plane XY
        "G18\n"        // plane XZ
        "G19\n"        // plane YZ
        "G53\n"        // machine coords (bare prefix)
        "G90.1\n"      // arc IJK absolute
        "G91.1\n"      // arc IJK incremental
        "G93\n"        // feed mode
        "G94\n"        // feed mode
        "G95\n"        // feed mode
        "G28.1\n"      // store reference (action, no motion produced)
        "G30.1\n"      // second reference (action, no motion produced)
        "G0 X5 Y5\n"   // motion
        "M106 S100\n"; // the only plain passthrough candidate

    // Some modal words are not fully modeled by the interpreter — the
    // tolerant retry blanks nothing here (all lines carry G-codes) but
    // must still parse.
    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok()) << result.error.message.data();

    // G28.1/G30.1 are ACTION commands (they store homing references the
    // real machine needs), not modal state: they must pass through
    // verbatim. Everything else on the list is consumed.
    ASSERT_EQ(result.commands.size(), 3u);
    EXPECT_EQ(result.commands[0].text, "G28.1");
    EXPECT_EQ(result.commands[1].text, "G30.1");
    EXPECT_EQ(result.commands[2].text, "M106 S100");
}

TEST(PlanningSegmentBuilder, MixedLineWithModalCodeIsConsumed) {
    // A line mixing a passthrough-worthy command with a consumed modal
    // word must be consumed wholesale: emitting it verbatim would leak
    // the modal word (G91) into the output.
    static const char* gcode =
        "G21\n"
        "G90\n"
        "G1 X10 Y0 F600\n"
        "M106 S255 G91\n"
        "G1 X20 Y0 F600\n";

    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok());
    // The mixed line is consumed wholesale: no command may carry a
    // consumed modal word into the output.
    EXPECT_TRUE(result.commands.empty());
}

TEST(PlanningSegmentBuilder, KlipperStyleCommandsPassThrough) {
    static const char* gcode =
        "G21\n"
        "G90\n"
        "G1 X10 Y0 F600\n"
        "SET_PRESSURE_ADVANCE ADVANCE=0.04 SMOOTH_TIME=0.04\n"
        "G1 X20 Y0 F600\n"
        "TUNING_TOWER=reports/tower.csv\n"
        "G1 X30 Y0 F600\n";

    // Klipper module commands are unknown to the RS274 interpreter —
    // the tolerant retry blanks them for the interpreter run while the
    // passthrough classification still sees the original lines.
    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok()) << result.error.message.data();
    ASSERT_EQ(result.commands.size(), 2u);
    EXPECT_EQ(result.commands[0].text,
              "SET_PRESSURE_ADVANCE ADVANCE=0.04 SMOOTH_TIME=0.04");
    EXPECT_EQ(result.commands[1].text, "TUNING_TOWER=reports/tower.csv");
}

TEST(PlanningSegmentBuilder, G28SuppressesModelledSegments) {
    static const char* gcode =
        "G21\n"                 // 1
        "G90\n"                 // 2
        "G0 X10 Y10 Z0.2 F3000\n"  // 3 → segment 0
        "G28\n"                 // 4 → suppressed segments + command
        "G1 X20 Y20 E1 F600\n"; // 5 → segment 1

    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok());

    const auto* cmd = findCommand(result, "G28");
    ASSERT_NE(cmd, nullptr) << "G28 must be preserved as passthrough";
    EXPECT_EQ(cmd->lineNumber, 4);

    // No KEPT motion segment may claim the G28 line — only synthetic
    // discontinuity bridges (rapid, no feed limit, no block) may carry
    // its sourceLineNumber.
    for (const auto& s : result.segments) {
        if (s.sourceLineNumber == 4) {
            EXPECT_TRUE(s.isRapid) << "non-bridge segment kept G28 line";
            EXPECT_EQ(s.blockIndex, -1);
            EXPECT_EQ(s.feedRate, 0.0);
        }
    }

    // The path must remain continuous: every kept segment starts where
    // the previous one ended (bridge covers the homing discontinuity).
    ASSERT_GE(result.segments.size(), 2u);
    for (std::size_t i = 1; i < result.segments.size(); ++i) {
        for (int d = 0; d < 3; ++d) {
            EXPECT_NEAR(result.segments[i].start[d],
                        result.segments[i - 1].end[d], 1e-9)
                << "discontinuity at segment " << i;
        }
    }
}

TEST(PlanningSegmentBuilder, BareWordPartialHomePassesThrough) {
    // Klipper accepts `G28 X Y` (home only X and Y) with valueless axis
    // words — the strict RS274 parser rejects it. The tolerant retry
    // blanks the line for the interpreter while the passthrough
    // classification preserves it verbatim.
    static const char* gcode =
        "G21\n"                    // 1
        "G90\n"                    // 2
        "G1 X10 Y10 E1 F600\n"     // 3 → segment
        "G28 X Y ; partial home\n" // 4 → unparseable → command
        "G1 X20 Y20 E1 F600\n";    // 5 → segment

    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok()) << result.error.message.data();

    const auto* cmd = findCommand(result, "G28 X Y ; partial home");
    ASSERT_NE(cmd, nullptr) << "partial-home line must pass through";
    EXPECT_EQ(cmd->lineNumber, 4);

    // Motion on both sides of the unmodelled action must still parse.
    ASSERT_EQ(result.segments.size(), 2u);
}

TEST(PlanningSegmentBuilder, BlankLinesAreNotCommands) {
    static const char* gcode =
        "G21\n"
        "\n"
        "   \n"
        "G90\n"
        "G1 X10 Y0 F600\n"
        "\n"
        "G1 X20 Y0 F600\n";

    auto result = PlanningSegmentBuilder::fromText(gcode);
    ASSERT_TRUE(result.error.ok());
    EXPECT_TRUE(result.commands.empty());
}
