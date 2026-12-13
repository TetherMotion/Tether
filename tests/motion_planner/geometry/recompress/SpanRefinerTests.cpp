/// @file SpanRefinerTests.cpp
/// @brief Tests for the adaptive grow/split/verbatim driver

#include "tether/motion_planner/geometry/recompress/SpanRefiner.hpp"
#include "tether/motion_planner/geometry/recompress/LeastSquaresBSplineFitter.hpp"
#include "TestHelpers.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using namespace tether::motion;
using namespace tether::motion::recompress;
using tether::motion::testing::polylinePath;

namespace {

const HausdorffCertifier kCert;

/// A fitter that always declines with a fixed split hint.
class AlwaysFailFitter final : public ISpanFitter {
public:
    explicit AlwaysFailFitter(std::size_t hint = 1) : hint_(hint) {}
    FitOutcome tryFit(const SpanInput&, double,
                      const HausdorffCertifier&) const override {
        FitOutcome o;
        o.declineReason = "always";
        o.splitHint = hint_;
        return o;
    }
    std::string_view name() const override { return "always-fail"; }
    std::size_t minVertices() const override { return 2; }

private:
    std::size_t hint_;
};

} // namespace

TEST(SpanRefiner, DepthCapFallsBackVerbatim) {
    // Jagged path with a tolerance no cubic can satisfy.
    std::vector<RVec> vts;
    for (int i = 0; i <= 64; ++i)
        vts.push_back(RVec{0.5 * i, (i % 2 ? 0.3 : -0.3), 0.0});
    const auto path = polylinePath(vts);
    const auto span = makeSpanInput(path, 0, path.numPieces());
    const std::vector<NurbsCurve> pieces(path.pieces());

    LeastSquaresBSplineFitter fitter;
    SpanRefiner refiner;
    RefinePolicy policy;
    policy.maxSplitDepth = 2;
    policy.minSpanPieces = 3;

    const auto out =
        refiner.refine(span, pieces, fitter, 0.02, kCert, policy);
    EXPECT_FALSE(out.anyFitted);
    EXPECT_EQ(out.pieces.size(), pieces.size());
    EXPECT_EQ(out.verbatimPieces, pieces.size());
    EXPECT_NEAR(out.maxDeviation, 0.0, 1e-12);
    EXPECT_GT(out.splits, 0u);
    // Provenance covers the whole span, one piece per source piece.
    ASSERT_EQ(out.pieceRanges.size(), pieces.size());
    EXPECT_EQ(out.pieceRanges.front().first, 0u);
    EXPECT_EQ(out.pieceRanges.back().second, path.numPieces());
}

TEST(SpanRefiner, SplitGuaranteesProgress) {
    // A fitter whose hint is out of range must be clamped so recursion ends.
    auto path = polylinePath({RVec{0, 0, 0}, RVec{1, 0, 0}, RVec{2, 0.1, 0},
                              RVec{3, 0.3, 0}, RVec{4, 0.1, 0}});
    const auto span = makeSpanInput(path, 0, path.numPieces());
    const std::vector<NurbsCurve> pieces(path.pieces());

    AlwaysFailFitter fitter(/*hint=*/0);  // nonsense hint → clamped to 1
    SpanRefiner refiner;
    RefinePolicy policy;
    policy.maxSplitDepth = 6;
    policy.minSpanPieces = 2;

    const auto out =
        refiner.refine(span, pieces, fitter, 0.02, kCert, policy);
    EXPECT_FALSE(out.anyFitted);
    EXPECT_EQ(out.pieces.size(), pieces.size());
    EXPECT_EQ(out.pieceRanges.front().first, 0u);
    EXPECT_EQ(out.pieceRanges.back().second, path.numPieces());
}

TEST(SpanRefiner, VerbatimDeviationZero) {
    auto path = polylinePath({RVec{0, 0, 0}, RVec{1, 0, 0}, RVec{2, 0, 0}});
    const auto span = makeSpanInput(path, 0, path.numPieces());
    const std::vector<NurbsCurve> pieces(path.pieces());

    AlwaysFailFitter fitter(1);
    SpanRefiner refiner;
    RefinePolicy policy;
    policy.minSpanPieces = 100;  // too short → immediate verbatim, no splits
    const auto out =
        refiner.refine(span, pieces, fitter, 0.02, kCert, policy);
    EXPECT_EQ(out.splits, 0u);
    EXPECT_EQ(out.verbatimPieces, pieces.size());
    EXPECT_DOUBLE_EQ(out.maxDeviation, 0.0);
}
