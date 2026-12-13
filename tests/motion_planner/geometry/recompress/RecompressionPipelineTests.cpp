/// @file RecompressionPipelineTests.cpp
/// @brief Multipass composition, provenance and certification tests

#include "tether/motion_planner/geometry/recompress/RecompressionPipeline.hpp"
#include "tether/motion_planner/geometry/recompress/CircularArcFitter.hpp"
#include "tether/motion_planner/geometry/recompress/SpanPartitioner.hpp"
#include "tether/motion_planner/geometry/recompress/CollinearCollapseFitter.hpp"
#include "tether/motion_planner/geometry/recompress/LeastSquaresBSplineFitter.hpp"
#include "TestHelpers.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using namespace tether::motion;
using namespace tether::motion::recompress;
using tether::motion::testing::polylinePath;
using tether::motion::testing::tessellateArc;

namespace {

/// Single-pass pipeline with an explicit-index boundary at `breaks`.
PipelineConfig singlePassConfig(std::vector<std::size_t> breaks,
                                double tolerance = 0.02) {
    PipelineConfig cfg;
    cfg.maxThreads = 1;
    cfg.boundaries = {
        std::make_shared<DegreeBoundary>(),
        std::make_shared<DiscontinuityBoundary>(tolerance * 0.1),
        std::make_shared<CornerAngleBoundary>(10.0),
        std::make_shared<ExplicitIndexBoundary>(std::move(breaks)),
    };
    PassConfig p;
    p.name = "collinear";
    p.tolerance = tolerance;
    p.fitterChain = {std::make_shared<CollinearCollapseFitter>()};
    p.refine = {2, 2};
    cfg.passes = {p};
    return cfg;
}

} // namespace

TEST(RecompressionPipeline, MultipassArcThenSpline) {
    // Quarter circle (tessellated) followed by a sine wave, separated by a
    // >10° corner so the two live in different spans.
    const double r = 25.0;
    auto arcVts = tessellateArc(RVec{0.0, 0.0, 0.0}, r, 0.0, M_PI / 2, 120);
    const RVec join = arcVts.back();
    std::vector<RVec> vts = arcVts;
    // Sine continues in +X from the join, so the junction turns ~90°.
    for (int i = 1; i <= 200; ++i)
        vts.push_back(RVec{join[0] + 0.3 * i,
                           join[1] + 4.0 * std::sin(0.05 * i), 0.0});

    const PiecewiseNurbsPath src = polylinePath(vts);
    const std::size_t arcPieces = arcVts.size() - 1;

    // B-splines are an opt-in feature (no Klipper support downstream), so
    // this test configures the passes explicitly: arcs first, then a
    // B-spline pass, then collinear cleanup.
    PipelineConfig cfg;
    cfg.maxThreads = 1;
    cfg.boundaries = {
        std::make_shared<DegreeBoundary>(),
        std::make_shared<DiscontinuityBoundary>(0.002),
    };
    PassConfig arcs;
    arcs.name = "arcs";
    arcs.tolerance = 0.02;
    arcs.fitterChain = {std::make_shared<CircularArcFitter>()};
    arcs.refine = {4, 3};
    PassConfig splines;
    splines.name = "splines";
    splines.tolerance = 0.02;
    splines.fitterChain = {std::make_shared<LeastSquaresBSplineFitter>()};
    splines.refine = {10, 4};
    PassConfig collinear;
    collinear.name = "collinear";
    collinear.tolerance = 0.02;
    collinear.fitterChain = {std::make_shared<CollinearCollapseFitter>()};
    collinear.refine = {2, 4};
    cfg.passes = {arcs, splines, collinear};
    RecompressionPipeline pipeline;
    const auto res = pipeline.run(src, cfg);
    ASSERT_GE(res.passStats.size(), 3u);
    EXPECT_LT(res.path.numPieces(), src.numPieces() / 2);
    EXPECT_LE(res.maxCertifiedDeviation, 0.02);

    // The circular part must become exact rational arcs (degree 2).
    bool foundArc = false;
    for (std::size_t i = 0; i < res.path.numPieces(); ++i) {
        if (res.sourceMap[i].first < arcPieces) {
            if (res.path.piece(i).degree() == 2) foundArc = true;
        }
    }
    EXPECT_TRUE(foundArc) << "no degree-2 piece produced for the circle";

    // The sine part must be reduced by fitted (degree-3) pieces.
    bool foundSpline = false;
    for (std::size_t i = 0; i < res.path.numPieces(); ++i)
        if (res.sourceMap[i].second > arcPieces &&
            res.path.piece(i).degree() == 3)
            foundSpline = true;
    EXPECT_TRUE(foundSpline) << "no degree-3 piece produced for the sine";
}

TEST(RecompressionPipeline, ProvenanceCompositionCorrect) {
    // 40 pieces along +X then +Y (90° corner at piece 20). The shared
    // boundary composite breaks at pass-input index 1 and at every corner.
    //   pass 1 → [(0,1), (1,20), (20,40)]
    //   pass 2 → identity ranges [(0,1), (1,2), (2,3)]
    // Composed through pass 1 these must reproduce the pass-1 ranges.
    std::vector<RVec> vts;
    for (int i = 0; i <= 20; ++i) vts.push_back(RVec{1.0 * i, 0.0, 0.0});
    for (int i = 1; i <= 20; ++i) vts.push_back(RVec{20.0, 1.0 * i, 0.0});
    const PiecewiseNurbsPath src = polylinePath(vts);
    ASSERT_EQ(src.numPieces(), 40u);

    PipelineConfig cfg;
    cfg.maxThreads = 1;
    cfg.boundaries = {std::make_shared<CornerAngleBoundary>(10.0),
                      std::make_shared<ExplicitIndexBoundary>(
                          std::vector<std::size_t>{1})};
    PassConfig p1;
    p1.name = "p1";
    p1.tolerance = 0.02;
    p1.fitterChain = {std::make_shared<CollinearCollapseFitter>()};
    p1.refine = {2, 1};
    PassConfig p2 = p1;
    p2.name = "p2";
    cfg.passes = {p1, p2};

    RecompressionPipeline pipeline;
    const auto res = pipeline.run(src, cfg);

    ASSERT_EQ(res.passStats.size(), 2u);
    EXPECT_EQ(res.passStats[0].outputPieces, 3u);
    ASSERT_EQ(res.path.numPieces(), 3u);
    ASSERT_EQ(res.sourceMap.size(), 3u);
    EXPECT_EQ(res.sourceMap[0].first, 0u);
    EXPECT_EQ(res.sourceMap[0].second, 1u);
    EXPECT_EQ(res.sourceMap[1].first, 1u);
    EXPECT_EQ(res.sourceMap[1].second, 20u);
    EXPECT_EQ(res.sourceMap[2].first, 20u);
    EXPECT_EQ(res.sourceMap[2].second, 40u);
    EXPECT_EQ(res.sourceMap.back().second, src.numPieces());
}

TEST(RecompressionPipeline, FittedPiecesFrozenInLaterPasses) {
    const auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, 20.0, 0.0,
                                   M_PI / 2, 160);
    const PiecewiseNurbsPath src = polylinePath(vts);

    const auto first = recompressSlicerPath(src, 0.02, {}, 1);
    // Locate the degree-2 piece.
    std::size_t arcIdx = first.path.numPieces();
    for (std::size_t i = 0; i < first.path.numPieces(); ++i)
        if (first.path.piece(i).degree() == 2) { arcIdx = i; break; }
    ASSERT_LT(arcIdx, first.path.numPieces());
    const NurbsCurve before = first.path.piece(arcIdx);

    const auto second = recompressSlicerPath(first.path, 0.02, {}, 1);
    bool found = false;
    for (std::size_t i = 0; i < second.path.numPieces(); ++i) {
        const NurbsCurve& c = second.path.piece(i);
        if (c.degree() != 2) continue;
        ASSERT_EQ(c.numControlPoints(), before.numControlPoints());
        ASSERT_EQ(c.knots(), before.knots());
        ASSERT_EQ(c.weights(), before.weights());
        for (std::size_t k = 0; k < c.numControlPoints(); ++k)
            ASSERT_TRUE(c.controlPoints()[k] == before.controlPoints()[k]);
        found = true;
    }
    EXPECT_TRUE(found) << "arc piece was not preserved bitwise";
}

TEST(RecompressionPipeline, MaxCertifiedDeviationNeverExceedsTolerance) {
    std::vector<RVec> vts;
    for (int i = 0; i <= 300; ++i)
        vts.push_back(RVec{0.3 * i, 5.0 * std::sin(0.05 * i), 0.0});
    const PiecewiseNurbsPath src = polylinePath(vts);

    const auto res = recompressSlicerPath(src, 0.05, {}, 1);
    EXPECT_LE(res.maxCertifiedDeviation, 0.05);
    for (const auto& st : res.passStats)
        EXPECT_LE(st.maxCertifiedDeviation, 0.05) << st.name;

    // Independent end-to-end check against the original polyline.
    for (std::size_t j = 0; j < res.path.numPieces(); ++j) {
        const auto [b, e] = res.sourceMap[j];
        EXPECT_LE(tether::motion::testing::verifyDeviation(
                      res.path.piece(j), src, b, e),
                  0.05 + 1e-6)
            << "output piece " << j;
    }
}

TEST(RecompressionPipeline, RecompressSlicerPathSmoke) {
    const auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, 30.0, -M_PI / 4,
                                   M_PI / 4, 80);
    const PiecewiseNurbsPath src = polylinePath(vts);
    const auto res = recompressSlicerPath(src, 0.02);
    EXPECT_LT(res.path.numPieces(), 8u);
    EXPECT_TRUE(res.path.isG0Connected(1e-9));
    ASSERT_EQ(res.sourceMap.size(), res.path.numPieces());
    EXPECT_EQ(res.sourceMap.front().first, 0u);
    EXPECT_EQ(res.sourceMap.back().second, src.numPieces());
}

TEST(RecompressionPipeline, OutputPathIsG0Connected) {
    // Regression: the closed-loop arc path used to leave the emitted arcs
    // offset from their neighbours by the Kasa fit residual, breaking G0
    // chaining — which the exporter rejects outright. Every fitted piece must
    // start exactly where its predecessor ended.
    std::vector<RVec> vts;
    // closed ring (r=8, 60 chords)
    for (int i = 0; i <= 60; ++i) {
        const double a = 2.0 * M_PI * i / 60.0;
        vts.push_back(RVec{8.0 * std::cos(a), 8.0 * std::sin(a), 0.0});
    }
    // travel + straight run + tessellated quarter circle, all continuous
    vts.push_back(RVec{30.0, 0.0, 0.0});
    for (int i = 1; i <= 40; ++i)
        vts.push_back(RVec{30.0 + i * 0.5, 0.0, 0.0});
    const RVec arcC{50.0, 10.0, 0.0};
    for (int i = 1; i <= 60; ++i) {
        const double a = -M_PI / 2 + (M_PI / 2) * i / 60.0;
        vts.push_back(RVec{arcC[0] + 10.0 * std::cos(a),
                           arcC[1] + 10.0 * std::sin(a), 0.0});
    }
    const PiecewiseNurbsPath src = polylinePath(vts);

    const auto res = recompressSlicerPath(src, 0.02, {}, 4);
    ASSERT_GT(res.path.numPieces(), 0u);
    for (std::size_t i = 0; i + 1 < res.path.numPieces(); ++i) {
        const double gap = res.path.piece(i).endPoint().distanceTo(
            res.path.piece(i + 1).startPoint());
        EXPECT_LE(gap, 1e-9) << "gap between pieces " << i << " and " << i + 1;
    }
    // The ring must actually have become an arc.
    bool sawArc = false;
    for (std::size_t i = 0; i < res.path.numPieces(); ++i)
        if (res.path.piece(i).degree() == 2) sawArc = true;
    EXPECT_TRUE(sawArc);
}

TEST(RecompressionPipeline, ValidationRejectsBadConfig) {
    const PiecewiseNurbsPath src = polylinePath({RVec{0, 0, 0}, RVec{1, 0, 0}});
    RecompressionPipeline pipeline;

    PipelineConfig noPasses;
    EXPECT_THROW(pipeline.run(src, noPasses), std::invalid_argument);

    PipelineConfig emptyChain = singlePassConfig({});
    emptyChain.passes[0].fitterChain.clear();
    EXPECT_THROW(pipeline.run(src, emptyChain), std::invalid_argument);

    PipelineConfig badTol = singlePassConfig({});
    badTol.passes[0].tolerance = 0.0;
    EXPECT_THROW(pipeline.run(src, badTol), std::invalid_argument);

    PipelineConfig badDegree = singlePassConfig({});
    badDegree.passes[0].fitterChain = {
        std::make_shared<LeastSquaresBSplineFitter>(BSplineFitConfig{9, 48, 0})};
    EXPECT_THROW(pipeline.run(src, badDegree), std::invalid_argument);
}
