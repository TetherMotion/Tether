/// @file SpanPartitionerTests.cpp
/// @brief Tests for boundary predicates and the span partitioner

#include "tether/motion_planner/geometry/recompress/SpanPartitioner.hpp"
#include "TestHelpers.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <random>
#include <vector>

using namespace tether::motion;
using namespace tether::motion::recompress;
using tether::motion::testing::polylinePath;
using tether::motion::testing::tessellateArc;

namespace {

/// Line run of `n` pieces along +X from x0.
std::vector<RVec> lineVerts(double x0, double x1, int n) {
    std::vector<RVec> v;
    for (int i = 0; i <= n; ++i)
        v.push_back(RVec{x0 + (x1 - x0) * i / n, 0.0, 0.0});
    return v;
}

/// Empty boundary (never fires) — isolates the implicit partition rules.
class NeverBoundary final : public ISpanBoundary {
public:
    bool isBoundary(const PiecewiseNurbsPath&, std::size_t) const override {
        return false;
    }
    std::string_view name() const override { return "never"; }
};

} // namespace

TEST(SpanPartitioner, DegreeBreakSplitsAtArc) {
    // line run (10) + exact arc + line run (10)
    std::vector<NurbsCurve> pieces;
    auto vts = lineVerts(0.0, 5.0, 10);
    for (std::size_t i = 0; i + 1 < vts.size(); ++i)
        pieces.push_back(NurbsCurve::fromLine(vts[i], vts[i + 1]));
    auto arc = NurbsCurve::fromArc(RVec{5.0, 5.0, 0.0}, 5.0,
                                   RVec{0.0, -1.0, 0.0}, RVec{1.0, 0.0, 0.0},
                                   0.0, M_PI / 2);
    const RVec arcEnd = arc.endPoint();
    pieces.push_back(arc);
    for (int i = 0; i < 10; ++i)
        pieces.push_back(NurbsCurve::fromLine(
            RVec{arcEnd[0] + i * 0.5, arcEnd[1], 0.0},
            RVec{arcEnd[0] + (i + 1) * 0.5, arcEnd[1], 0.0}));
    PiecewiseNurbsPath path(std::move(pieces));

    SpanPartitioner p;
    auto part = p.partition(path, NeverBoundary{});
    ASSERT_EQ(part.spans.size(), 3u);
    EXPECT_TRUE(part.spans[0].fittable);
    EXPECT_FALSE(part.spans[1].fittable);
    EXPECT_TRUE(part.spans[2].fittable);
    EXPECT_EQ(part.spans[0].begin, 0u);
    EXPECT_EQ(part.spans[0].end, 10u);
    EXPECT_EQ(part.spans[1].begin, 10u);
    EXPECT_EQ(part.spans[1].end, 11u);
    EXPECT_EQ(part.spans[2].begin, 11u);
    EXPECT_EQ(part.spans[2].end, 21u);
}

TEST(SpanPartitioner, CornerBreakAt90Degrees) {
    // Two pieces meeting at 90°.
    auto path = polylinePath({RVec{0, 0, 0}, RVec{10, 0, 0}, RVec{10, 10, 0}});
    SpanPartitioner p;
    auto part = p.partition(path, CornerAngleBoundary(10.0));
    ASSERT_EQ(part.spans.size(), 2u);
    EXPECT_EQ(part.spans[1].begin, 1u);
}

TEST(SpanPartitioner, NoCornerBreakBelowThreshold) {
    // Same 90° corner, threshold 100° → no break.
    auto path = polylinePath({RVec{0, 0, 0}, RVec{10, 0, 0}, RVec{10, 10, 0}});
    SpanPartitioner p;
    auto part = p.partition(path, CornerAngleBoundary(100.0));
    ASSERT_EQ(part.spans.size(), 1u);
    EXPECT_EQ(part.spans[0].end, 2u);
}

TEST(SpanPartitioner, DiscontinuityBreaksOnGap) {
    std::vector<NurbsCurve> pieces;
    pieces.push_back(NurbsCurve::fromLine(RVec{0, 0, 0}, RVec{10, 0, 0}));
    pieces.push_back(NurbsCurve::fromLine(RVec{10.5, 0, 0}, RVec{20, 0, 0}));
    PiecewiseNurbsPath path(std::move(pieces));

    SpanPartitioner p;
    auto part = p.partition(path, DiscontinuityBoundary(0.05));
    ASSERT_EQ(part.spans.size(), 2u);
}

TEST(SpanPartitioner, NoBreakOnContinuous) {
    std::vector<NurbsCurve> pieces;
    pieces.push_back(NurbsCurve::fromLine(RVec{0, 0, 0}, RVec{10, 0, 0}));
    pieces.push_back(NurbsCurve::fromLine(RVec{10, 0, 0}, RVec{20, 0, 0}));
    PiecewiseNurbsPath path(std::move(pieces));

    SpanPartitioner p;
    auto part = p.partition(path, DiscontinuityBoundary(0.05));
    ASSERT_EQ(part.spans.size(), 1u);
}

TEST(SpanPartitioner, ExplicitIndicesSplitExactly) {
    auto path = polylinePath(lineVerts(0.0, 40.0, 40));
    SpanPartitioner p;
    auto part = p.partition(path, ExplicitIndexBoundary({20, 20, 30}));
    ASSERT_EQ(part.spans.size(), 3u);
    EXPECT_EQ(part.spans[0].begin, 0u);
    EXPECT_EQ(part.spans[0].end, 20u);
    EXPECT_EQ(part.spans[1].begin, 20u);
    EXPECT_EQ(part.spans[1].end, 30u);
    EXPECT_EQ(part.spans[2].begin, 30u);
    EXPECT_EQ(part.spans[2].end, 40u);
}

TEST(SpanPartitioner, CompositeOrLogic) {
    // Three pieces: a 90° corner at piece 1 *and* at piece 2, plus an explicit
    // index at 3 (past the end — ignored). Every span must be single-piece.
    auto path = polylinePath({RVec{0, 0, 0}, RVec{10, 0, 0},
                              RVec{10, 10, 0}, RVec{20, 10, 0}});
    AnyBoundary both({std::make_shared<ExplicitIndexBoundary>(
                          std::vector<std::size_t>{3}),
                      std::make_shared<CornerAngleBoundary>(10.0)});
    SpanPartitioner p;
    auto part = p.partition(path, both);
    ASSERT_EQ(part.spans.size(), 3u);
    EXPECT_EQ(part.spans[0].end, 1u);
    EXPECT_EQ(part.spans[1].begin, 1u);
    EXPECT_EQ(part.spans[1].end, 2u);
    EXPECT_EQ(part.spans[2].begin, 2u);
    EXPECT_EQ(part.spans[2].end, 3u);
}

TEST(SpanPartitioner, CompositeFiresWhenAnyPartFires) {
    // Only the explicit index fires here; the corner boundary does not.
    auto path = polylinePath({RVec{0, 0, 0}, RVec{10, 0, 0},
                              RVec{20, 0, 0}, RVec{30, 0, 0}});
    AnyBoundary both({std::make_shared<ExplicitIndexBoundary>(
                          std::vector<std::size_t>{2}),
                      std::make_shared<CornerAngleBoundary>(10.0)});
    SpanPartitioner p;
    auto part = p.partition(path, both);
    ASSERT_EQ(part.spans.size(), 2u);
    EXPECT_EQ(part.spans[1].begin, 2u);
}

TEST(SpanPartitioner, CoverageInvariant) {
    std::mt19937 rng(1234);
    std::uniform_int_distribution<int> lenDist(1, 40);
    std::uniform_real_distribution<double> angDist(-M_PI, M_PI);

    for (int trial = 0; trial < 100; ++trial) {
        std::vector<RVec> vts;
        RVec p{0.0, 0.0, 0.0};
        vts.push_back(p);
        const int n = lenDist(rng);
        for (int i = 0; i < n; ++i) {
            const double a = angDist(rng);
            p = RVec{p[0] + std::cos(a), p[1] + std::sin(a), 0.0};
            vts.push_back(p);
        }
        auto path = polylinePath(vts);
        SpanPartitioner part;
        auto pr = part.partition(
            path, AnyBoundary({std::make_shared<DegreeBoundary>(),
                               std::make_shared<CornerAngleBoundary>(10.0)}));
        ASSERT_FALSE(pr.spans.empty());
        EXPECT_EQ(pr.spans.front().begin, 0u);
        EXPECT_EQ(pr.spans.back().end, path.numPieces());
        for (std::size_t i = 0; i < pr.spans.size(); ++i) {
            EXPECT_LT(pr.spans[i].begin, pr.spans[i].end);
            if (i > 0) EXPECT_EQ(pr.spans[i].begin, pr.spans[i - 1].end);
        }
    }
}

TEST(SpanPartitioner, LambdaBoundaryFires) {
    auto path = polylinePath(lineVerts(0.0, 10.0, 10));
    LambdaBoundary lambda(
        [](const PiecewiseNurbsPath&, std::size_t i) { return i == 4; },
        "every-fourth");
    SpanPartitioner p;
    auto part = p.partition(path, lambda);
    ASSERT_EQ(part.spans.size(), 2u);
    EXPECT_EQ(part.spans[1].begin, 4u);
}
