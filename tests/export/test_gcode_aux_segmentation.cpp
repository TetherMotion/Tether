/// @file test_gcode_aux_segmentation.cpp
/// @brief Aux-channel segmentation tests (#56): deviation measure
///        exactness, subdivision convergence, minimum-length
///        regularization, ordering, and arc splitting.

#include <gtest/gtest.h>

#include <cmath>

#include "GCodeTestHelpers.hpp"
#include "export/GCodeAuxSegmentation.hpp"

using namespace GCodeExport;
using gcode_export_test::v3;

namespace {

ExportedPrimitive linePrimX(double x0, double x1, double s0, double s1,
                            double e0, double e1) {
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.role = MotionRole::Feed;
    p.begin = v3(x0, 0);
    p.end = v3(x1, 0, 0);
    p.sourceS0 = s0;
    p.sourceS1 = s1;
    p.feedMmPerMin = 6000;
    p.auxBegin = {e0};
    p.auxEnd = {e1};
    return p;
}

AuxSegmentationOptions defaultOptions() {
    AuxSegmentationOptions o;
    o.auxToleranceMm = 0.005;
    o.minSegmentLengthMm = 0.25;
    return o;
}

} // namespace

// ---- deviation measure ------------------------------------------------

TEST(AuxSegmentation, LinearDemandZeroDeviation) {
    // Linear demand interpolates exactly — no deviation, no witness.
    auto trueE = [](double s) { return 0.025 * s; };
    auto p = linePrimX(0, 40, 0, 40, 0, 1.0);
    auto m = measureAuxDeviation(p, trueE, 64);
    EXPECT_NEAR(m.deviationMm, 0.0, 1e-12);
}

TEST(AuxSegmentation, QuadraticDeviationExact) {
    // E(s) = k·s² over [0,40]: linear-interp deviation max at midpoint
    // = k·L²/4.
    const double k = 0.001;
    auto trueE = [k](double s) { return k * s * s; };
    auto p = linePrimX(0, 40, 0, 40, 0, k * 40 * 40);
    auto m = measureAuxDeviation(p, trueE, 640);
    EXPECT_NEAR(m.deviationMm, k * 40 * 40 / 4.0, 1e-3);
    EXPECT_NEAR(m.witnessS, 20.0, 0.2);
}

TEST(AuxSegmentation, StepLikeDemandLocalized) {
    // PA-step-like: compensation concentrated near s=5.
    auto trueE = [](double s) {
        double comp = s < 5.0 ? 0.4 * s / 5.0 : 0.4;
        return 0.02 * s + comp;
    };
    auto p = linePrimX(0, 40, 0, 40, 0, trueE(40));
    auto m = measureAuxDeviation(p, trueE, 640);
    EXPECT_GT(m.deviationMm, 0.05);
    // Witness near the kink region, not at the far end.
    EXPECT_LT(m.witnessS, 15.0);
}

// ---- subdivision convergence ------------------------------------------

TEST(AuxSegmentation, QuadraticConvergesWithinTolerance) {
    const double k = 0.001;
    auto trueE = [k](double s) { return k * s * s; };
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0, trueE(40)));
    auto res = segmentAuxChannel(prog, trueE, defaultOptions());
    EXPECT_TRUE(res.error.message.empty());
    EXPECT_GT(prog.primitives.size(), 1u);
    EXPECT_LE(res.worstFinalDeviationMm, defaultOptions().auxToleranceMm);
    // Quadratic deviation halves quadratically: expect modest count.
    EXPECT_LT(prog.primitives.size(), 64u);
    // Every output primitive carries the certificate.
    for (const auto& p : prog.primitives) {
        EXPECT_TRUE(p.auxDeviationCertified);
        EXPECT_LE(p.auxDeviationMm, defaultOptions().auxToleranceMm);
    }
}

TEST(AuxSegmentation, OrderingPreserved) {
    const double k = 0.001;
    auto trueE = [k](double s) { return k * s * s; };
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0, trueE(40)));
    prog.primitives.push_back(linePrimX(40, 80, 40, 80, trueE(40), trueE(80)));
    segmentAuxChannel(prog, trueE, defaultOptions());
    for (std::size_t i = 1; i < prog.primitives.size(); ++i) {
        EXPECT_GE(prog.primitives[i].sourceS0,
                  prog.primitives[i - 1].sourceS0);
        // Contiguity: intervals chain.
        EXPECT_NEAR(prog.primitives[i].sourceS0,
                    prog.primitives[i - 1].sourceS1, 1e-9);
    }
}

TEST(AuxSegmentation, SplitEndpointsOnDemandCurve) {
    // Subdivision boundaries must be exact on the demand curve — the
    // recursion's convergence invariant.
    const double k = 0.001;
    auto trueE = [k](double s) { return k * s * s; };
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0, trueE(40)));
    segmentAuxChannel(prog, trueE, defaultOptions());
    for (const auto& p : prog.primitives) {
        EXPECT_NEAR(p.auxBegin[0], trueE(p.sourceS0), 1e-9);
        EXPECT_NEAR(p.auxEnd[0], trueE(p.sourceS1), 1e-9);
    }
}

TEST(AuxSegmentation, MinSegmentLengthRespected) {
    // Demand too wild to fit within tolerance at the minimum length:
    // subdivision stops at the floor and warns instead of exploding.
    auto trueE = [](double s) {
        // high-frequency-ish wiggle
        return 0.02 * s + 0.3 * std::sin(s * 2.0);
    };
    AuxSegmentationOptions o;
    o.auxToleranceMm = 0.001;
    o.minSegmentLengthMm = 2.0;
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0, trueE(40)));
    auto res = segmentAuxChannel(prog, trueE, o);
    EXPECT_TRUE(res.error.message.empty());
    for (const auto& p : prog.primitives) {
        EXPECT_GE(p.lengthMm(), o.minSegmentLengthMm * 0.95);
    }
    EXPECT_FALSE(res.warnings.empty());
}

TEST(AuxSegmentation, LinearDemandNoSplit) {
    auto trueE = [](double s) { return 0.025 * s + 0.1; };
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0, trueE(0) + 0.9));
    // endpoints must be consistent with the demand for the recursion
    // invariant — fix them:
    prog.primitives[0].auxBegin = {trueE(0)};
    prog.primitives[0].auxEnd = {trueE(40)};
    auto res = segmentAuxChannel(prog, trueE, defaultOptions());
    EXPECT_EQ(prog.primitives.size(), 1u);
    EXPECT_EQ(res.addedPrimitiveCount, 0u);
}

// ---- geometry splitting -----------------------------------------------

TEST(AuxSegmentation, LineSplitPositions) {
    auto p = linePrimX(10, 50, 0, 40, 0, 1.0);
    auto halves = splitPrimitiveAt(p, 20.0, 0.5);
    EXPECT_DOUBLE_EQ(halves.first.end.unchecked(0), 30.0);
    EXPECT_DOUBLE_EQ(halves.second.begin.unchecked(0), 30.0);
    EXPECT_DOUBLE_EQ(halves.first.sourceS1, 20.0);
    EXPECT_DOUBLE_EQ(halves.second.sourceS0, 20.0);
    EXPECT_DOUBLE_EQ(halves.first.auxEnd[0], 0.5);
    EXPECT_DOUBLE_EQ(halves.second.auxBegin[0], 0.5);
    // lengthMm consistent
    EXPECT_NEAR(halves.first.lengthMm() + halves.second.lengthMm(),
                p.lengthMm(), 1e-9);
}

TEST(AuxSegmentation, ArcSplitOnCircle) {
    // Quarter circle in XY, center (10,0) radius 10, from (20,0)
    // sweeping +pi/2 to (10,10).
    ExportedPrimitive arc;
    arc.kind = PrimitiveKind::ArcCCW;
    arc.begin = v3(20, 0);
    arc.end = v3(10, 10, 0);
    arc.center = v3(10, 0);
    arc.radiusMm = 10.0;
    arc.sweepRad = M_PI_2;
    arc.plane = ExportArcPlane::XY;
    arc.sourceS0 = 0.0;
    arc.sourceS1 = 10.0 * M_PI_2;
    arc.auxBegin = {0.0};
    arc.auxEnd = {1.0};

    auto halves = splitPrimitiveAt(arc, arc.sourceS1 / 2.0, 0.5);
    // Mid-angle pi/4: point (10+10cos45, 10sin45).
    const double expect = 10.0 + 10.0 * std::cos(M_PI_4);
    const double expectY = 10.0 * std::sin(M_PI_4);
    EXPECT_NEAR(halves.first.end.unchecked(0), expect, 1e-9);
    EXPECT_NEAR(halves.first.end.unchecked(1), expectY, 1e-9);
    EXPECT_NEAR(halves.first.sweepRad, M_PI_4, 1e-12);
    EXPECT_NEAR(halves.second.sweepRad, M_PI_4, 1e-12);
    // Both halves on the circle.
    for (const auto* h : {&halves.first, &halves.second}) {
        const double r = std::hypot(h->end.unchecked(0) - 10.0,
                                    h->end.unchecked(1));
        EXPECT_NEAR(r, 10.0, 1e-9) ;
    }
}

TEST(AuxSegmentation, NoOpWithoutAuxChannels) {
    ExportProgram prog; // no channels
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0, 1.0));
    auto res = segmentAuxChannel(
        prog, [](double s) { return s * s; }, defaultOptions());
    EXPECT_EQ(prog.primitives.size(), 1u);
    EXPECT_EQ(res.addedPrimitiveCount, 0u);
}

TEST(AuxSegmentation, WorstCaseBelowToleranceOnRealisticShape) {
    // Realistic baked shape: extrusion with accel/decel compensation
    // bumps at both ends of a long move.
    auto trueE = [](double s) {
        const double nominal = 0.025 * s;
        // compensation ramps in over first 8mm, out over last 8mm
        double comp = 0.0;
        if (s < 8.0)
            comp = 0.5 * (s / 8.0);
        else
            comp = 0.5;
        const double tail = 60.0 - s;
        if (tail < 8.0)
            comp -= 0.5 * (1.0 - tail / 8.0);
        return nominal + comp;
    };
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 60, 0, 60, trueE(0), trueE(60)));
    AuxSegmentationOptions o;
    o.auxToleranceMm = 0.005;
    auto res = segmentAuxChannel(prog, trueE, o);
    EXPECT_LE(res.worstFinalDeviationMm, o.auxToleranceMm);
    // Subdivision concentrates at the ends: longest primitives in the
    // cruise middle.
    double maxLen = 0.0;
    for (const auto& p : prog.primitives)
        maxLen = std::max(maxLen, p.lengthMm());
    EXPECT_GT(maxLen, 5.0); // cruise zone keeps long primitives
}
