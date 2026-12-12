/// @file PlanningSegmentConverterTests.cpp
/// @brief Tests for tether::motion::piecewiseNurbsFromSegments()

#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"
#include "tether/gcode/motion/InterpolationStrategy.hpp"

#include <gtest/gtest.h>
#include <cmath>

using namespace tether::motion;
using GCode::PlanningSegment;
using GCode::SegmentMotionType;
using GCode::InterpolationPlane;
using GCode::Position;

namespace {

/// Build a simple square toolpath: 4 linear segments
std::vector<PlanningSegment> makeSquare() {
    std::vector<PlanningSegment> segs;
    // (0,0,0) → (100,0,0) → (100,100,0) → (0,100,0) → (0,0,0)
    Position pts[] = {
        Position{},       // (0,0,0)
        Position{},       // (100,0,0)
        Position{},       // (100,100,0)
        Position{},       // (0,100,0)
        Position{},       // (0,0,0)
    };
    pts[1][0] = 100.0;
    pts[2][0] = 100.0; pts[2][1] = 100.0;
    pts[3][1] = 100.0;

    for (int i = 0; i < 4; ++i) {
        PlanningSegment seg;
        seg.start = pts[i];
        seg.end = pts[i + 1];
        seg.motionType = SegmentMotionType::Linear;
        seg.feedRate = 3000.0;
        seg.segmentLength = seg.start.linearDistance(seg.end);
        segs.push_back(seg);
    }
    return segs;
}

/// Build a single arc segment: semicircle from (0,0) to (50,0), center (25,0), r=25
PlanningSegment makeArc() {
    PlanningSegment seg;
    seg.start = Position{};  // (0,0,0)
    seg.end = Position{};
    seg.end[0] = 50.0;  // (50,0,0)
    seg.center = Position{};
    seg.center[0] = 25.0;  // center at (25,0,0)
    seg.motionType = SegmentMotionType::ArcCW;
    seg.plane = InterpolationPlane::XY;
    seg.arcRadius = 25.0;
    seg.arcSweep = -M_PI;  // CW semicircle (negative sweep)
    seg.segmentLength = M_PI * 25.0;  // ≈ 78.5
    return seg;
}

} // anonymous namespace

// ── Linear path tests ────────────────────────────────────────────────────────

TEST(PlanningSegmentConverter, SquarePath) {
    auto segs = makeSquare();
    auto result = piecewiseNurbsFromSegments(segs);

    EXPECT_EQ(result.path.numPieces(), 4u);
    // Total length = 4 × 100 = 400mm
    EXPECT_NEAR(result.path.totalLength(), 400.0, 0.5);
}

TEST(PlanningSegmentConverter, DeviationsAndSpeedsPopulated) {
    auto segs = makeSquare();
    // Set some deviation and extruder speed values
    segs[0].entryVelocity = 80.0;  // deviation %
    segs[0].exitVelocity = 3.0;    // extruder speed mm/s

    auto result = piecewiseNurbsFromSegments(segs);

    EXPECT_EQ(result.deviations.size(), 4u);
    EXPECT_EQ(result.extruderSpeeds.size(), 4u);
    EXPECT_FLOAT_EQ(result.deviations[0], 80.0f);
    EXPECT_FLOAT_EQ(result.extruderSpeeds[0], 3.0f);
}

TEST(PlanningSegmentConverter, SkipsZeroLengthSegments) {
    auto segs = makeSquare();
    // Insert a zero-length segment in the middle
    PlanningSegment zero;
    zero.start = segs[1].end;
    zero.end = segs[1].end;  // same start and end
    zero.motionType = SegmentMotionType::Linear;
    segs.insert(segs.begin() + 2, zero);

    auto result = piecewiseNurbsFromSegments(segs);

    // Should have 4 pieces (zero-length skipped)
    EXPECT_EQ(result.path.numPieces(), 4u);
}

// ── Arc path tests ───────────────────────────────────────────────────────────

TEST(PlanningSegmentConverter, ArcPath) {
    auto seg = makeArc();
    auto result = piecewiseNurbsFromSegments({seg});

    EXPECT_EQ(result.path.numPieces(), 1u);
    // Arc length = π × 25 ≈ 78.54
    EXPECT_NEAR(result.path.totalLength(), 78.54, 1.0);
}

TEST(PlanningSegmentConverter, ArcSamplesFollowCircularPath) {
    auto seg = makeArc();
    auto result = piecewiseNurbsFromSegments({seg});

    ASSERT_EQ(result.path.numPieces(), 1u);

    // Sample the path at several points and check they lie on the circle
    double totalLen = result.path.totalLength();
    for (int i = 0; i <= 10; ++i) {
        double s = totalLen * i / 10.0;
        RVec p = result.path.evaluatePosition(s);
        double dx = p[0] - 25.0;  // center at (25,0)
        double dy = p[1] - 0.0;
        double r = std::sqrt(dx*dx + dy*dy);
        EXPECT_NEAR(r, 25.0, 0.5);  // within 0.5mm tolerance
    }
}

// ── Mixed path tests ─────────────────────────────────────────────────────────

TEST(PlanningSegmentConverter, MixedLineAndArc) {
    auto segs = makeSquare();
    // Replace the 3rd segment with an arc
    segs[2] = makeArc();
    segs[2].start = segs[1].end;  // connect from previous end

    auto result = piecewiseNurbsFromSegments(segs);

    // Should have 4 pieces (3 lines + 1 arc)
    EXPECT_EQ(result.path.numPieces(), 4u);
    EXPECT_GT(result.path.totalLength(), 0.0);
}

// ── Edge case tests ──────────────────────────────────────────────────────────

TEST(PlanningSegmentConverter, EmptyInputThrows) {
    EXPECT_THROW(
        piecewiseNurbsFromSegments({}),
        std::invalid_argument
    );
}

TEST(PlanningSegmentConverter, AllZeroLengthThrows) {
    std::vector<PlanningSegment> segs;
    PlanningSegment zero;
    zero.start = Position{};
    zero.end = Position{};
    segs.push_back(zero);

    EXPECT_THROW(
        piecewiseNurbsFromSegments(segs),
        std::invalid_argument
    );
}

// ---------------------------------------------------------------------------
// Provenance and zero-length auxiliary-event metadata
// ---------------------------------------------------------------------------

namespace {

PlanningSegment makeLineSegment(const Position& a, const Position& b) {
    PlanningSegment seg;
    seg.start = a;
    seg.end = b;
    seg.motionType = SegmentMotionType::Linear;
    seg.feedRate = 3000.0;
    seg.segmentLength = seg.start.linearDistance(seg.end);
    return seg;
}

PlanningSegment makeZeroLengthExtrusion(const Position& at, double eDelta) {
    PlanningSegment seg;
    seg.start = at;
    seg.end = at;
    seg.motionType = SegmentMotionType::Linear;
    seg.feedRate = 1200.0;
    seg.segmentLength = 0.0;
    seg.extrusionDelta = eDelta;
    return seg;
}

} // namespace

TEST(PlanningSegmentConverterTest, SourceSegmentIndicesIgnoreSkippedZeroLengthSegments) {
    Position a{}, b{}, c{};
    b[0] = 10.0;
    c[0] = 20.0;
    std::vector<PlanningSegment> segs;
    segs.push_back(makeLineSegment(a, b));
    segs.push_back(makeZeroLengthExtrusion(b, 0.5));
    segs.push_back(makeLineSegment(b, c));

    auto result = piecewiseNurbsFromSegments(segs);
    ASSERT_EQ(result.path.numPieces(), 2u);
    ASSERT_EQ(result.sourceSegmentIndices.size(), 2u);
    EXPECT_EQ(result.sourceSegmentIndices[0], 0u);
    EXPECT_EQ(result.sourceSegmentIndices[1], 2u);
}

TEST(PlanningSegmentConverterTest, ZeroLengthExtrusionBecomesAuxEvent) {
    Position a{}, b{}, c{};
    b[0] = 10.0;
    c[0] = 20.0;
    std::vector<PlanningSegment> segs;
    segs.push_back(makeLineSegment(a, b));
    segs.push_back(makeZeroLengthExtrusion(b, 0.5));
    segs.push_back(makeLineSegment(b, c));

    auto result = piecewiseNurbsFromSegments(segs);
    ASSERT_EQ(result.zeroLengthAuxMotions.size(), 1u);
    EXPECT_NEAR(result.zeroLengthAuxMotions[0].arcLength, 10.0, 1e-9);
    EXPECT_NEAR(result.zeroLengthAuxMotions[0].extrusionDelta, 0.5, 1e-12);
    EXPECT_EQ(result.zeroLengthAuxMotions[0].sourceSegmentIndex, 1u);
}

TEST(PlanningSegmentConverterTest, AuxEventOrderingStableAtSameArcLength) {
    Position a{}, b{}, c{};
    b[0] = 10.0;
    c[0] = 20.0;
    std::vector<PlanningSegment> segs;
    segs.push_back(makeLineSegment(a, b));
    segs.push_back(makeZeroLengthExtrusion(b, 0.1));
    segs.push_back(makeZeroLengthExtrusion(b, 0.2));
    segs.push_back(makeLineSegment(b, c));

    auto result = piecewiseNurbsFromSegments(segs);
    ASSERT_EQ(result.zeroLengthAuxMotions.size(), 2u);
    EXPECT_EQ(result.zeroLengthAuxMotions[0].sourceSegmentIndex, 1u);
    EXPECT_EQ(result.zeroLengthAuxMotions[1].sourceSegmentIndex, 2u);
    EXPECT_NEAR(result.zeroLengthAuxMotions[0].extrusionDelta, 0.1, 1e-12);
    EXPECT_NEAR(result.zeroLengthAuxMotions[1].extrusionDelta, 0.2, 1e-12);
}

// ---------------------------------------------------------------------------
// Passthrough command anchoring
// ---------------------------------------------------------------------------

TEST(PlanningSegmentConverterTest, PassthroughCommandsGetArcLengthAnchors) {
    Position a{}, b{}, c{};
    b[0] = 10.0;
    c[0] = 20.0;
    std::vector<PlanningSegment> segs;
    segs.push_back(makeLineSegment(a, b));   // arc length [0,10]
    segs.push_back(makeLineSegment(b, c));   // arc length [10,20]

    std::vector<GCode::PlanningCommand> cmds;
    cmds.push_back({7, "; header comment", 0});
    cmds.push_back({11, "M106 S200", 1});
    cmds.push_back({15, "; trailing comment", 2});

    auto result = piecewiseNurbsFromSegments(
        segs, SegmentRecompressOptions{}, &cmds);
    ASSERT_EQ(result.commands.size(), 3u);

    EXPECT_EQ(result.commands[0].text, "; header comment");
    EXPECT_EQ(result.commands[0].sourceOrder, 7);
    EXPECT_NEAR(result.commands[0].arcLength, 0.0, 1e-9);

    EXPECT_EQ(result.commands[1].text, "M106 S200");
    EXPECT_NEAR(result.commands[1].arcLength, 10.0, 1e-9);

    EXPECT_EQ(result.commands[2].text, "; trailing comment");
    EXPECT_NEAR(result.commands[2].arcLength, 20.0, 1e-9);
}

TEST(PlanningSegmentConverterTest, PassthroughCommandsOrderAtSameAnchor) {
    Position a{}, b{};
    b[0] = 10.0;
    std::vector<PlanningSegment> segs;
    segs.push_back(makeLineSegment(a, b));

    // Two commands anchored at the same segment boundary keep their
    // source-line order.
    std::vector<GCode::PlanningCommand> cmds;
    cmds.push_back({20, "M107", 1});
    cmds.push_back({9, "; earlier comment", 1});

    auto result = piecewiseNurbsFromSegments(
        segs, SegmentRecompressOptions{}, &cmds);
    ASSERT_EQ(result.commands.size(), 2u);
    EXPECT_EQ(result.commands[0].text, "; earlier comment");
    EXPECT_EQ(result.commands[1].text, "M107");
}

TEST(PlanningSegmentConverterTest, PassthroughCommandForcesRecompressionBreak) {
    // Four collinear 1 mm pieces would recompress into a single fitted
    // piece. A command anchored between pieces 1 and 2 must survive as a
    // hard break AND its arc length must be remapped onto the recompressed
    // path's coordinate.
    Position pts[5];
    for (int i = 0; i < 5; ++i) pts[i][0] = static_cast<double>(i);
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 4; ++i)
        segs.push_back(makeLineSegment(pts[i], pts[i + 1]));

    std::vector<GCode::PlanningCommand> cmds;
    cmds.push_back({50, "M106 S128", 2});

    SegmentRecompressOptions opts;
    opts.enabled = true;
    opts.tolerance = 0.02;
    auto result = piecewiseNurbsFromSegments(segs, opts, &cmds);

    ASSERT_EQ(result.commands.size(), 1u);
    // The command sits at source boundary 2 mm along the path; the
    // remapped arc length must still be 2 mm (the break guarantees an
    // output piece boundary there).
    EXPECT_NEAR(result.commands[0].arcLength, 2.0, 1e-9);
    // Recompression must not have merged across the command: at least
    // two output pieces remain (one per side of the break).
    EXPECT_GE(result.path.numPieces(), 2u);
}

TEST(PlanningSegmentConverterTest, PassthroughCommandCarriesParsedMetadata) {
    // A structured parse attached to a PlanningCommand (e.g. by the
    // Klipper bridge) must survive conversion onto the PassthroughCommand.
    Position a{}, b{};
    b[0] = 10.0;
    std::vector<PlanningSegment> segs;
    segs.push_back(makeLineSegment(a, b));

    GCode::PlanningCommand cmd;
    cmd.lineNumber = 5;
    cmd.text = "SET_PRESSURE_ADVANCE ADVANCE=0.04";
    cmd.afterSegmentIndex = 1;
    cmd.parsed.emplace();
    cmd.parsed->code = "SET_PRESSURE_ADVANCE";
    cmd.parsed->namedParams["ADVANCE"] = "0.04";
    std::vector<GCode::PlanningCommand> cmds{cmd};

    auto result = piecewiseNurbsFromSegments(
        segs, SegmentRecompressOptions{}, &cmds);
    ASSERT_EQ(result.commands.size(), 1u);
    ASSERT_TRUE(result.commands[0].parsed.has_value());
    EXPECT_EQ(result.commands[0].parsed->code, "SET_PRESSURE_ADVANCE");
    EXPECT_EQ(result.commands[0].parsed->getNamed("ADVANCE"), "0.04");
}

TEST(PlanningSegmentConverterTest, NoCommandsKeepsLegacyBehaviour) {
    Position a{}, b{};
    b[0] = 10.0;
    std::vector<PlanningSegment> segs;
    segs.push_back(makeLineSegment(a, b));

    auto result = piecewiseNurbsFromSegments(
        segs, SegmentRecompressOptions{}, nullptr);
    EXPECT_TRUE(result.commands.empty());
}
