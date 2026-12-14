/// @file CircularArcFitterTests.cpp
/// @brief Tests for exact rational arc fitting from tessellated polylines

#include "tether/motion_planner/geometry/recompress/CircularArcFitter.hpp"
#include "TestHelpers.hpp"

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

using namespace tether::motion;
using namespace tether::motion::recompress;
using tether::motion::testing::polylinePath;
using tether::motion::testing::tessellateArc;
using tether::motion::testing::verifyDeviation;

namespace {

const HausdorffCertifier kCert;

/// SpanInput for a pure vertex chain (degree-1 pieces through the vertices).
SpanInput spanFor(const std::vector<RVec>& vts) {
    const auto path = polylinePath(vts);
    return makeSpanInput(path, 0, path.numPieces());
}

/// Tangent-continuous chain: arc(center, r1, a0→a1) then arc(r2, tangent).
std::vector<RVec> roundedChain() {
    // Arc 1: center (0,0), r=10, 0°→90° CCW: (10,0) → (0,10).
    auto a = tessellateArc(RVec{0.0, 0.0, 0.0}, 10.0, 0.0, M_PI / 2, 40);
    // Arc 2: tangent at (0,10), direction (-1,0) → center (0,5), r=5,
    // 90°→180° CCW: (0,10) → (-5,5).
    auto b = tessellateArc(RVec{0.0, 5.0, 0.0}, 5.0, M_PI / 2, M_PI, 40);
    b.erase(b.begin());  // drop the duplicated junction vertex
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

} // namespace

TEST(CircularArcFitter, ExactCircleSingleArc) {
    const double r = 25.0;
    const auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, r, 0.0, M_PI / 2, 200);
    const auto span = spanFor(vts);

    CircularArcFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    ASSERT_EQ(out.pieces.size(), 1u);
    EXPECT_EQ(out.pieces[0].degree(), 2);

    // Certified deviation is the chord sagitta of the tessellation.
    const double chord = r * (M_PI / 2) / 200.0;
    const double sagitta = chord * chord / (8.0 * r);
    EXPECT_NEAR(out.certifiedDeviation, sagitta, 0.25 * sagitta);
    EXPECT_LE(out.certifiedDeviation, 0.02);

    // Endpoints preserved.
    EXPECT_LT(out.pieces[0].startPoint().distanceTo(vts.front()), 1e-9);
    EXPECT_LT(out.pieces[0].endPoint().distanceTo(vts.back()), 1e-9);
}

TEST(CircularArcFitter, HalfAndFullSweeps) {
    const double r = 20.0;
    for (double sweep : {M_PI, 1.5 * M_PI}) {
        const auto vts = tessellateArc(RVec{3.0, -2.0, 0.0}, r, 0.4,
                                       0.4 + sweep, 160);
        const auto span = spanFor(vts);
        CircularArcFitter fitter;
        const auto out = fitter.tryFit(span, 0.02, kCert);
        ASSERT_TRUE(out.success) << "sweep " << sweep << ": "
                                 << out.declineReason;
        ASSERT_EQ(out.pieces.size(), 1u);
        EXPECT_EQ(out.pieces[0].degree(), 2);
        EXPECT_LT(out.pieces[0].startPoint().distanceTo(vts.front()), 1e-9);
        EXPECT_LT(out.pieces[0].endPoint().distanceTo(vts.back()), 1e-9);
    }
}

TEST(CircularArcFitter, ClosedLoopFullCircle) {
    const double r = 15.0;
    auto vts = tessellateArc(RVec{5.0, 5.0, 0.0}, r, 0.0, 2.0 * M_PI, 240);
    // Close the loop exactly (tessellateArc already returns to the start).
    const auto span = spanFor(vts);
    ASSERT_TRUE(span.closedLoop);

    CircularArcFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    ASSERT_EQ(out.pieces.size(), 2u);
    for (const auto& p : out.pieces) {
        EXPECT_EQ(p.degree(), 2);
        EXPECT_NEAR(p.length(), M_PI * r, 1e-6);
    }
    EXPECT_LT(out.pieces[0].startPoint().distanceTo(vts.front()), 1e-9);
    EXPECT_LT(out.pieces[1].endPoint().distanceTo(vts.front()), 1e-9);
    // G0-chained at the split point.
    EXPECT_LT(out.pieces[0].endPoint().distanceTo(out.pieces[1].startPoint()),
              1e-9);
    ASSERT_EQ(out.pieceRanges.size(), 2u);
    EXPECT_EQ(out.pieceRanges.front().first, 0u);
    EXPECT_EQ(out.pieceRanges.back().second, span.sourcePieceEnd);
}

TEST(CircularArcFitter, OrientationPreserved) {
    const double r = 18.0;
    // CW sweep (negative) — the fitted piece must follow the input order.
    const auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, r, 0.0, -M_PI / 2, 120);
    const auto span = spanFor(vts);
    CircularArcFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    ASSERT_EQ(out.pieces.size(), 1u);

    // The midpoint of the input chain must be near the midpoint of the piece.
    const std::size_t mid = vts.size() / 2;
    const double u = 0.5 * (out.pieces[0].knotMin() + out.pieces[0].knotMax());
    EXPECT_LT(out.pieces[0].evaluate(u).distanceTo(vts[mid]), 0.05);
}

TEST(CircularArcFitter, EllipseDeclines) {
    // Ellipse with a/b = 1.5: curvature varies far beyond the tolerance.
    std::vector<RVec> vts;
    for (int i = 0; i <= 200; ++i) {
        const double a = M_PI / 2 * i / 200.0;
        vts.push_back(RVec{30.0 * std::cos(a), 20.0 * std::sin(a), 0.0});
    }
    const auto span = spanFor(vts);
    CircularArcFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    if (out.success) {
        // Whatever it produced must still be certified against the source.
        for (std::size_t k = 0; k < out.pieces.size(); ++k) {
            const auto& r = out.pieceRanges[k];
            EXPECT_LE(verifyDeviation(out.pieces[k], polylinePath(vts),
                                      r.first, r.second),
                      0.02 + 1e-9);
        }
    }
    // A single arc over the whole ellipse is impossible.
    EXPECT_FALSE(out.success && out.pieces.size() == 1);
}

TEST(CircularArcFitter, RoundedRectangleMultiArc) {
    const auto vts = roundedChain();
    const auto span = spanFor(vts);
    CircularArcFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    EXPECT_GE(out.pieces.size(), 2u);
    ASSERT_EQ(out.pieceRanges.size(), out.pieces.size());
    // G0-chained.
    for (std::size_t i = 0; i + 1 < out.pieces.size(); ++i)
        EXPECT_LT(out.pieces[i].endPoint().distanceTo(
                      out.pieces[i + 1].startPoint()),
                  1e-9);
    // Provenance is contiguous and covers the whole span.
    EXPECT_EQ(out.pieceRanges.front().first, span.sourcePieceBegin);
    EXPECT_EQ(out.pieceRanges.back().second, span.sourcePieceEnd);
    for (std::size_t i = 0; i + 1 < out.pieceRanges.size(); ++i)
        EXPECT_EQ(out.pieceRanges[i].second, out.pieceRanges[i + 1].first);
}

TEST(CircularArcFitter, NonPlanarWindowsBecomeExactLines) {
    // Helically tessellated arc: windows containing z-variation cannot be
    // planar arcs. The self-segmenting driver must not decline the span —
    // it emits exact degree-1 lines for the non-planar pieces instead
    // (deviation zero: the pieces are the source geometry).
    auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, 20.0, 0.0, M_PI / 2, 100);
    for (std::size_t i = 0; i < vts.size(); ++i)
        vts[i][2] = 0.1 * i / (vts.size() - 1);
    const auto span = spanFor(vts);
    CircularArcFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    EXPECT_EQ(out.pieces.size(), 100u);  // one exact line per source piece
    for (const auto& p : out.pieces) EXPECT_EQ(p.degree(), 1u);
    EXPECT_LE(out.certifiedDeviation, 0.02);
}

TEST(CircularArcFitter, TangentViolationFallsBackToLines) {
    // A perfectly tessellated arc, but the tangent gate is tightened below the
    // half-chord angle of the tessellation. Arc windows then fail and the
    // driver covers the span with exact degree-1 lines; with the default gate
    // the same span collapses into arc pieces.
    const auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, 25.0, 0.0,
                                   M_PI / 2, 200);
    const auto span = spanFor(vts);

    CircularArcFitConfig cfg;
    cfg.tangentDeviationDeg = 0.1;  // half-chord angle here is ~0.225°
    CircularArcFitter strict(cfg);
    const auto out = strict.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    std::size_t arcs = 0;
    for (const auto& p : out.pieces)
        if (p.degree() == 2) ++arcs;
    EXPECT_EQ(arcs, 0u) << "strict tangent gate must suppress arcs";
    EXPECT_EQ(out.pieces.size(), 200u);

    CircularArcFitter relaxed;
    const auto relaxedOut = relaxed.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(relaxedOut.success);
    std::size_t relaxedArcs = 0;
    for (const auto& p : relaxedOut.pieces)
        if (p.degree() == 2) ++relaxedArcs;
    EXPECT_GT(relaxedArcs, 0u);
}

TEST(CircularArcFitter, LineLikeHugeRadiusBecomesLines) {
    // Shallow arc of radius 1000; the configured cap says "that is a line".
    // Windows then cannot be arcs and the driver emits exact lines.
    const auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, 1000.0, 0.0,
                                   M_PI / 2, 400);
    const auto span = spanFor(vts);

    CircularArcFitConfig cfg;
    cfg.maxRadiusMm = 100.0;
    CircularArcFitter fitter(cfg);
    const auto out = fitter.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    for (const auto& p : out.pieces) EXPECT_EQ(p.degree(), 1u);
}

TEST(CircularArcFitter, NoiseWithinTolStillFits) {
    const double r = 25.0;
    auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, r, 0.0, M_PI / 2, 150);
    for (std::size_t i = 1; i + 1 < vts.size(); ++i) {
        const double s = (i % 2 == 0) ? 0.005 : -0.005;
        const double rad = std::hypot(vts[i][0], vts[i][1]);
        vts[i][0] += s * vts[i][0] / rad;
        vts[i][1] += s * vts[i][1] / rad;
    }
    const auto span = spanFor(vts);
    CircularArcFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    ASSERT_TRUE(out.success) << out.declineReason;
    EXPECT_LE(out.certifiedDeviation, 0.02);
}

TEST(CircularArcFitter, NoiseBeyondTolHonestlyFails) {
    const double r = 25.0;
    auto vts = tessellateArc(RVec{0.0, 0.0, 0.0}, r, 0.0, M_PI / 2, 150);
    for (std::size_t i = 1; i + 1 < vts.size(); ++i) {
        const double s = (i % 2 == 0) ? 0.05 : -0.05;
        const double rad = std::hypot(vts[i][0], vts[i][1]);
        vts[i][0] += s * vts[i][0] / rad;
        vts[i][1] += s * vts[i][1] / rad;
    }
    const auto span = spanFor(vts);
    CircularArcFitter fitter;
    const auto out = fitter.tryFit(span, 0.02, kCert);
    // Whatever the outcome, no uncertified geometry may be emitted.
    if (out.success) {
        EXPECT_LE(out.certifiedDeviation, 0.02);
        for (std::size_t k = 0; k < out.pieces.size(); ++k) {
            const auto& rg = out.pieceRanges[k];
            EXPECT_LE(verifyDeviation(out.pieces[k], polylinePath(vts),
                                      rg.first, rg.second),
                      0.02 + 1e-9);
        }
    }
}
