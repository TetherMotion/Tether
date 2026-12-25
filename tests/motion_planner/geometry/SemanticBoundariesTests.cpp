/// @file SemanticBoundariesTests.cpp
/// @brief Tests for the G-code-semantic boundary adapter and merge policies

#include "tether/motion_planner/geometry/SemanticBoundaries.hpp"
#include "tether/motion_planner/geometry/AttributeMergePolicy.hpp"
#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using namespace tether::motion;
using GCode::PlanningSegment;
using GCode::SegmentMotionType;
using GCode::Position;

namespace {

PlanningSegment makeLine(double x0, double x1, double feed) {
    PlanningSegment s;
    s.start[0] = x0;
    s.end[0] = x1;
    s.motionType = SegmentMotionType::Linear;
    s.feedRate = feed;
    s.segmentLength = std::abs(x1 - x0);
    return s;
}

/// Identity piece mapping for a segment vector with no skipped segments.
std::vector<std::size_t> identityPieces(std::size_t n) {
    std::vector<std::size_t> m(n);
    for (std::size_t i = 0; i < n; ++i) m[i] = i;
    return m;
}

} // namespace

// ── Classification / policy ──────────────────────────────────────────────────

TEST(SemanticBoundaries, ClassifiesMotionRelevantAndAuxiliary) {
    EXPECT_EQ(classifyCommandText("M104 S200"), CommandCategory::MotionRelevant);
    EXPECT_EQ(classifyCommandText("m109 S210"), CommandCategory::MotionRelevant);
    EXPECT_EQ(classifyCommandText("G28 X Y"), CommandCategory::MotionRelevant);
    EXPECT_EQ(classifyCommandText("SET_PRESSURE_ADVANCE ADVANCE=0.04"),
              CommandCategory::MotionRelevant);
    EXPECT_EQ(classifyCommandText("TURN_OFF_HEATERS"),
              CommandCategory::MotionRelevant);
    EXPECT_EQ(classifyCommandText("M106 S255"), CommandCategory::Auxiliary);
    EXPECT_EQ(classifyCommandText("M107"), CommandCategory::Auxiliary);
    EXPECT_EQ(classifyCommandText(";LAYER_CHANGE"), CommandCategory::Comment);
    EXPECT_EQ(classifyCommandText("   ;TYPE:WALL-OUTER"),
              CommandCategory::Comment);
    EXPECT_EQ(classifyCommandText(""), CommandCategory::Comment);
    EXPECT_EQ(classifyCommandText("   "), CommandCategory::Comment);
    // Conservative default.
    EXPECT_EQ(classifyCommandText("M900 K0.05"),
              CommandCategory::MotionRelevant);
}

TEST(SemanticBoundaries, FirstWordParsing) {
    EXPECT_EQ(firstWordOf("  m106 S1 ; fan"), "M106");
    EXPECT_EQ(firstWordOf(";comment"), "");
    EXPECT_EQ(firstWordOf(""), "");
}

TEST(SemanticBoundaries, ParsedClassificationMatchesRawText) {
    for (const char* line : {"M104 S200", "M106 S128", ";LAYER_CHANGE",
                             "SET_PRESSURE_ADVANCE ADVANCE=0.04"}) {
        GCode::ParsedCommandLine parsed;
        parsed.code = firstWordOf(line);
        EXPECT_EQ(classifyCommand(parsed), classifyCommandText(line)) << line;
    }
}

TEST(SemanticBoundaries, PolicyResolution) {
    CommandBreakPolicy policy;
    EXPECT_EQ(anchorPolicyFor("M104 S200", policy),
              CommandAnchorPolicy::HardBreak);
    EXPECT_EQ(anchorPolicyFor("M106 S1", policy),
              CommandAnchorPolicy::HardBreak);
    EXPECT_EQ(anchorPolicyFor(";LAYER_CHANGE", policy),
              CommandAnchorPolicy::FloatToBoundary);

    // Longest prefix wins.
    policy.byCodePrefix = {{"M10", CommandAnchorPolicy::FloatToBoundary},
                           {"M106", CommandAnchorPolicy::HardBreak}};
    EXPECT_EQ(anchorPolicyFor("M106 S1", policy),
              CommandAnchorPolicy::HardBreak);
    EXPECT_EQ(anchorPolicyFor("M104 S1", policy),
              CommandAnchorPolicy::FloatToBoundary);
}

// ── Break computation ────────────────────────────────────────────────────────

TEST(SemanticBoundaries, FeedRateChangeIsHardBreak) {
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 10; ++i) segs.push_back(makeLine(i, i + 1, 3000.0));
    for (int i = 10; i < 20; ++i) segs.push_back(makeLine(i, i + 1, 1200.0));

    SemanticBoundaryConfig cfg;
    const auto breaks = computeSemanticBreaks(segs, {}, identityPieces(20), cfg);
    ASSERT_EQ(breaks.size(), 1u);
    EXPECT_EQ(breaks[0], 10u);
}

TEST(SemanticBoundaries, FeedRateWithinToleranceMerges) {
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 10; ++i)
        segs.push_back(makeLine(i, i + 1, 3000.0 * (1.0 + 1e-12 * (i % 2))));
    SemanticBoundaryConfig cfg;
    const auto breaks = computeSemanticBreaks(segs, {}, identityPieces(10), cfg);
    EXPECT_TRUE(breaks.empty());
}

TEST(SemanticBoundaries, RapidTransitionBreaks) {
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 5; ++i) segs.push_back(makeLine(i, i + 1, 3000.0));
    PlanningSegment rapid = makeLine(5, 15, 3000.0);
    rapid.isRapid = true;
    segs.push_back(rapid);                     // index 5
    for (int i = 15; i < 20; ++i) segs.push_back(makeLine(i, i + 1, 3000.0));
    // indices 6..10

    SemanticBoundaryConfig cfg;
    const auto breaks =
        computeSemanticBreaks(segs, {}, identityPieces(segs.size()), cfg);
    ASSERT_EQ(breaks.size(), 2u);
    EXPECT_EQ(breaks[0], 5u);   // normal → rapid
    EXPECT_EQ(breaks[1], 6u);   // rapid → normal
}

TEST(SemanticBoundaries, ExtrusionRateChangeBreaks) {
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 10; ++i) {
        auto s = makeLine(i, i + 1, 3000.0);
        s.extrusionDelta = 0.05;  // rate 0.05/mm
        segs.push_back(s);
    }
    for (int i = 10; i < 20; ++i) {
        auto s = makeLine(i, i + 1, 3000.0);
        s.extrusionDelta = 0.08;  // rate 0.08/mm
        segs.push_back(s);
    }
    SemanticBoundaryConfig cfg;
    const auto breaks = computeSemanticBreaks(segs, {}, identityPieces(20), cfg);
    ASSERT_EQ(breaks.size(), 1u);
    EXPECT_EQ(breaks[0], 10u);
}

TEST(SemanticBoundaries, RetractionSignFlipBreaks) {
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 10; ++i) {
        auto s = makeLine(i, i + 1, 3000.0);
        s.extrusionDelta = 0.05;
        segs.push_back(s);
    }
    auto retract = makeLine(10, 11, 3000.0);
    retract.extrusionDelta = -0.05;  // retraction
    segs.push_back(retract);
    for (int i = 11; i < 20; ++i) {
        auto s = makeLine(i, i + 1, 3000.0);
        s.extrusionDelta = 0.05;
        segs.push_back(s);
    }
    SemanticBoundaryConfig cfg;
    const auto breaks = computeSemanticBreaks(segs, {}, identityPieces(20), cfg);
    ASSERT_EQ(breaks.size(), 2u);
    EXPECT_EQ(breaks[0], 10u);
    EXPECT_EQ(breaks[1], 11u);
}

TEST(SemanticBoundaries, DwellBreaks) {
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 5; ++i) segs.push_back(makeLine(i, i + 1, 3000.0));
    PlanningSegment dwell;
    dwell.motionType = SegmentMotionType::Dwell;
    dwell.segmentTime = 0.2;
    segs.push_back(dwell);
    for (int i = 5; i < 10; ++i) segs.push_back(makeLine(i, i + 1, 3000.0));

    std::vector<std::size_t> pieces(11, kNoPiece);
    for (std::size_t i = 0; i < 5; ++i) pieces[i] = i;
    for (std::size_t i = 6; i < 11; ++i) pieces[i] = i - 1;

    SemanticBoundaryConfig cfg;
    const auto breaks = computeSemanticBreaks(segs, {}, pieces, cfg);
    ASSERT_EQ(breaks.size(), 1u);
    EXPECT_EQ(breaks[0], 5u);  // the piece after the dwell
}

TEST(SemanticBoundaries, M106HardBreakAndCommentFloats) {
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 10; ++i) segs.push_back(makeLine(i, i + 1, 3000.0));

    std::vector<GCode::PlanningCommand> cmds;
    GCode::PlanningCommand fan;
    fan.lineNumber = 3;
    fan.text = "M106 S128";
    fan.afterSegmentIndex = 4;
    cmds.push_back(fan);

    GCode::PlanningCommand comment;
    comment.lineNumber = 4;
    comment.text = ";LAYER_CHANGE";
    comment.afterSegmentIndex = 7;
    cmds.push_back(comment);

    SemanticBoundaryConfig cfg;
    const auto breaks = computeSemanticBreaks(segs, cmds, identityPieces(10), cfg);
    ASSERT_EQ(breaks.size(), 1u);
    EXPECT_EQ(breaks[0], 4u);  // only the fan command hard-breaks
}

TEST(SemanticBoundaries, CustomPredicateBreaks) {
    std::vector<PlanningSegment> segs;
    for (int i = 0; i < 20; ++i) segs.push_back(makeLine(i, i + 1, 3000.0));

    SemanticBoundaryConfig cfg;
    cfg.custom.push_back([](std::size_t segIndex, const PlanningSegment&) {
        return segIndex % 7 == 0;
    });
    const auto breaks = computeSemanticBreaks(segs, {}, identityPieces(20), cfg);
    EXPECT_EQ(breaks, (std::vector<std::size_t>{7, 14}));
}

// ── Attribute merge policy ───────────────────────────────────────────────────

TEST(AttributeMergePolicy, MinPositiveTakesTightest) {
    std::vector<double> feeds{50.0, 20.0, 40.0};
    AttributeMergePolicy pol;
    EXPECT_DOUBLE_EQ(mergeFeedRates(feeds, 0, 3, pol), 20.0);
}

TEST(AttributeMergePolicy, ExactUniformReturnsValueWhenUniform) {
    std::vector<double> feeds{20.0, 20.0, 20.0};
    AttributeMergePolicy pol;
    pol.feedMode = FeedMergeMode::ExactUniform;
    std::size_t fallbacks = 0;
    EXPECT_DOUBLE_EQ(mergeFeedRates(feeds, 0, 3, pol, &fallbacks), 20.0);
    EXPECT_EQ(fallbacks, 0u);
}

TEST(AttributeMergePolicy, ExactUniformFallsBackOnViolation) {
    std::vector<double> feeds{50.0, 20.0};
    AttributeMergePolicy pol;
    pol.feedMode = FeedMergeMode::ExactUniform;
    std::size_t fallbacks = 0;
    EXPECT_DOUBLE_EQ(mergeFeedRates(feeds, 0, 2, pol, &fallbacks), 20.0);
    EXPECT_EQ(fallbacks, 1u);
}

TEST(AttributeMergePolicy, UnboundedRangeYieldsZero) {
    std::vector<double> feeds{0.0, 0.0};
    AttributeMergePolicy pol;
    EXPECT_DOUBLE_EQ(mergeFeedRates(feeds, 0, 2, pol), 0.0);
}

// ── Converter integration ────────────────────────────────────────────────────

TEST(SemanticBoundaries, ConverterKeepsFeedBoundaries) {
    // 60 tessellated quarter-circle chords at 3000 mm/min, then 60 at 1200.
    std::vector<PlanningSegment> segs;
    const double r = 25.0;
    auto mkArc = [&](double a0, double a1, int n, double feed,
                     std::vector<PlanningSegment>& out) {
        for (int i = 0; i < n; ++i) {
            const double t0 = a0 + (a1 - a0) * i / n;
            const double t1 = a0 + (a1 - a0) * (i + 1) / n;
            PlanningSegment s;
            s.start[0] = r * std::cos(t0);
            s.start[1] = r * std::sin(t0);
            s.end[0] = r * std::cos(t1);
            s.end[1] = r * std::sin(t1);
            s.motionType = SegmentMotionType::Linear;
            s.feedRate = feed;
            out.push_back(s);
        }
    };
    mkArc(0.0, M_PI / 2, 60, 3000.0, segs);
    mkArc(M_PI / 2, M_PI, 60, 1200.0, segs);

    SegmentRecompressOptions opts;
    opts.enabled = true;
    opts.tolerance = 0.02;
    opts.maxThreads = 1;
    auto rc = piecewiseNurbsFromSegments(segs, opts);

    ASSERT_EQ(rc.sourcePieceRanges.size(), rc.path.numPieces());
    ASSERT_EQ(rc.feedRates.size(), rc.path.numPieces());

    // No output piece may span the feed change at source piece 60.
    for (std::size_t j = 0; j < rc.path.numPieces(); ++j) {
        const auto [b, e] = rc.sourcePieceRanges[j];
        EXPECT_FALSE(b < 60 && e > 60)
            << "output piece " << j << " spans the feed change";
    }
    // Feed values are exactly the two source feeds (in mm/s).
    for (double f : rc.feedRates)
        EXPECT_TRUE(std::abs(f - 50.0) < 1e-9 || std::abs(f - 20.0) < 1e-9)
            << "unexpected merged feed " << f;
    EXPECT_LE(rc.recompression->maxCertifiedDeviation, opts.tolerance);
    // Provenance maps every output piece back to a source segment.
    EXPECT_EQ(rc.sourceSegmentIndices.size(), rc.path.numPieces());
}

TEST(SemanticBoundaries, ConverterArcFittingProducesExactArcs) {
    std::vector<PlanningSegment> segs;
    const double r = 20.0;
    for (int i = 0; i < 120; ++i) {
        const double t0 = M_PI / 2 * i / 120.0;
        const double t1 = M_PI / 2 * (i + 1) / 120.0;
        PlanningSegment s;
        s.start[0] = r * std::cos(t0);
        s.start[1] = r * std::sin(t0);
        s.end[0] = r * std::cos(t1);
        s.end[1] = r * std::sin(t1);
        s.motionType = SegmentMotionType::Linear;
        s.feedRate = 3000.0;
        segs.push_back(s);
    }

    SegmentRecompressOptions opts;
    opts.enabled = true;
    opts.tolerance = 0.02;
    opts.useArcFitting = true;
    auto rc = piecewiseNurbsFromSegments(segs, opts);

    ASSERT_GE(rc.path.numPieces(), 1u);
    EXPECT_LT(rc.path.numPieces(), 6u);
    bool exactArc = false;
    for (std::size_t j = 0; j < rc.path.numPieces(); ++j)
        if (rc.path.piece(j).degree() == 2) exactArc = true;
    EXPECT_TRUE(exactArc) << "no exact rational arc produced";
}
