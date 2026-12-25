/// @file LeastSquaresBSplineFitterTests.cpp
/// @brief Regression + failure-mode tests for the LSQ B-spline fitter

#include "tether/motion_planner/geometry/recompress/LeastSquaresBSplineFitter.hpp"
#include "TestHelpers.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using namespace tether::motion;
using namespace tether::motion::recompress;
using tether::motion::testing::polylinePath;
using tether::motion::testing::verifyDeviation;

namespace {

const HausdorffCertifier kCert;

SpanInput spanFor(const std::vector<RVec>& vts) {
    const auto path = polylinePath(vts);
    return makeSpanInput(path, 0, path.numPieces());
}

} // namespace

TEST(LeastSquaresBSplineFitter, WigglyPathCertifiedWithinBound) {
    std::vector<RVec> vts;
    for (int i = 0; i <= 300; ++i)
        vts.push_back(RVec{0.3 * i, 5.0 * std::sin(0.05 * i), 0.0});
    const auto span = spanFor(vts);

    LeastSquaresBSplineFitter fitter;
    const auto out = fitter.tryFit(span, 0.05, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    EXPECT_LE(out.certifiedDeviation, 0.05);
    for (const auto& p : out.pieces) {
        EXPECT_EQ(p.degree(), 3);
        EXPECT_LE(verifyDeviation(p, polylinePath(vts), 0, span.sourcePieceEnd),
                  0.05 + 1e-9);
    }
}

TEST(LeastSquaresBSplineFitter, JaggedPathFailsHonestly) {
    std::vector<RVec> vts;
    for (int i = 0; i <= 120; ++i)
        vts.push_back(RVec{0.5 * i, (i % 2 ? 0.08 : -0.08), 0.0});
    const auto span = spanFor(vts);

    LeastSquaresBSplineFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    EXPECT_FALSE(out.success);
    EXPECT_GE(out.splitHint, 1u);
    EXPECT_LE(out.splitHint, span.vertices.size() - 2);
}

TEST(LeastSquaresBSplineFitter, UnderconstrainedDeclines) {
    // 3 vertices < degree+2 = 5.
    const std::vector<RVec> vts{RVec{0, 0, 0}, RVec{1, 0.2, 0}, RVec{2, 0, 0}};
    const auto span = spanFor(vts);
    LeastSquaresBSplineFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    EXPECT_FALSE(out.success);
    EXPECT_EQ(out.declineReason, "underconstrained");
}

TEST(LeastSquaresBSplineFitter, CoincidentVerticesDoNotThrow) {
    // All vertices coincident: the normal equations are degenerate. The
    // fitter must degrade gracefully (never throw), whatever it returns.
    std::vector<RVec> vts(12, RVec{5.0, 5.0, 0.0});
    SpanInput span;
    span.vertices = vts;
    span.chordParams.resize(vts.size());
    for (std::size_t i = 0; i < vts.size(); ++i)
        span.chordParams[i] = static_cast<double>(i) / (vts.size() - 1);
    span.sourcePieceBegin = 0;
    span.sourcePieceEnd = vts.size() - 1;

    LeastSquaresBSplineFitter fitter;
    EXPECT_NO_THROW({ (void)fitter.tryFit(span, 0.02, kCert); });
}
