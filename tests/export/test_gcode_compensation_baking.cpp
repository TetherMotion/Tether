/// @file test_gcode_compensation_baking.cpp
/// @brief Compensation baking tests (#57): linear-PA exactness against
///        stub prediction, fixed-point behavior, identity no-op,
///        travel-bleed flags, retraction boundaries.

#include <gtest/gtest.h>

#include <cmath>

#include "GCodeTestHelpers.hpp"
#include "export/GCodeCompensationBaking.hpp"

using namespace GCodeExport;
using gcode_export_test::v3;

namespace {

ExportedPrimitive linePrimX(double x0, double x1, double s0, double s1,
                            double e0, double e1, double feed = 6000) {
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.role = MotionRole::Feed;
    p.begin = v3(x0, 0);
    p.end = v3(x1, 0, 0);
    p.sourceS0 = s0;
    p.sourceS1 = s1;
    p.feedMmPerMin = feed;
    p.auxBegin = {e0};
    p.auxEnd = {e1};
    return p;
}

/// Stub prediction: constant velocity, no accel phases. Each move
/// executes at min(feedrate, velocity cap implied by accel — ignored)
/// — the simplest deterministic execution for exact verification.
class ConstantVelocityPrediction final : public IExecutionPrediction {
public:
    std::vector<PredictedMoveOut> plan(
        const std::vector<PredictionMoveIn>& moves) override
    {
        std::vector<PredictedMoveOut> out;
        for (const auto& m : moves) {
            PredictedMoveOut r;
            r.startV = r.cruiseV = r.endV = m.feedrateMmPerS;
            const double t = m.feedrateMmPerS > 0.0
                                 ? m.lengthMm / m.feedrateMmPerS
                                 : 0.0;
            r.accelT = 0.0;
            r.cruiseT = t;
            r.decelT = 0.0;
            r.accel = 0.0;
            out.push_back(r);
        }
        ++planCalls;
        lastMoveCount = moves.size();
        return out;
    }
    int planCalls = 0;
    std::size_t lastMoveCount = 0;
};

/// Junction-continuous trapezoid stub — models real Klipper semantics
/// for collinear same-feedrate streams: moves junction at full
/// feedrate; only the stream endpoints are standstill. (A stub that
/// stops at every move boundary is unphysical for Klipper and would
/// fragment the baked stream — pinned by investigation.)
class TrapezoidPrediction final : public IExecutionPrediction {
public:
    std::vector<PredictedMoveOut> plan(
        const std::vector<PredictionMoveIn>& moves) override
    {
        std::vector<PredictedMoveOut> out;
        for (std::size_t i = 0; i < moves.size(); ++i) {
            const auto& m = moves[i];
            PredictedMoveOut r;
            const double v = m.feedrateMmPerS;
            const double a = std::min(m.accelCapMmPerSec2, 3000.0);
            const double vStart = (i == 0) ? 0.0 : v;
            const double vEnd = (i + 1 == moves.size()) ? 0.0 : v;
            r.startV = vStart;
            r.endV = vEnd;
            r.accel = a;
            // accel/decel phase times from velocity differences
            const double tAcc = (v - vStart) / a;
            const double tDec = (v - vEnd) / a;
            const double xAcc = 0.5 * (vStart + v) * tAcc;
            const double xDec = 0.5 * (v + vEnd) * tDec;
            if (xAcc + xDec <= m.lengthMm) {
                r.cruiseV = v;
                r.accelT = tAcc;
                r.decelT = tDec;
                r.cruiseT = (m.lengthMm - xAcc - xDec) / v;
            } else {
                // scaled-down triangle approximation
                const double scale = m.lengthMm / (xAcc + xDec);
                r.cruiseV = v * std::sqrt(scale);
                const double tA = (r.cruiseV - vStart) / a;
                const double tD = (r.cruiseV - vEnd) / a;
                r.accelT = tA;
                r.decelT = tD;
                r.cruiseT = 0.0;
            }
            out.push_back(r);
        }
        return out;
    }
};

class ZeroLaw final : public ICompensationLaw {
public:
    double compensationAt(double, double, double) const override
    {
        return 0.0;
    }
};

CompensationBakingOptions defaultOptions()
{
    CompensationBakingOptions o;
    o.machineMaxAccelMmPerSec2 = 3000.0;
    o.extruderAccelLimitMmPerSec2 = 1000.0;
    o.maxIterations = 3;
    // Exact analytic expectations in this suite require unsmoothed
    // compensation; smoothing behavior is covered by a dedicated test.
    o.smoothTimeSeconds = 0.0;
    return o;
}

} // namespace

// ---- trapezoid inversion ----------------------------------------------

TEST(CompensationBaking, TrapezoidInversionExact) {
    PredictedMoveOut m;
    m.startV = 0.0;
    m.cruiseV = 100.0;
    m.endV = 0.0;
    m.accel = 3000.0;
    m.accelT = 100.0 / 3000.0;
    m.cruiseT = 1.0;
    m.decelT = m.accelT;
    // accel distance: 0.5·100·0.0333 = 1.667mm
    const double xa = 0.5 * 100.0 * m.accelT;
    // halfway through accel: v should be 50mm/s
    EXPECT_NEAR(trapezoidVelocityAtDistance(m, 200.0, xa * 0.25), 50.0,
                1e-6);
    // cruise
    EXPECT_NEAR(trapezoidVelocityAtDistance(m, 200.0, xa + 10.0), 100.0,
                1e-9);
    // endpoints
    EXPECT_NEAR(trapezoidVelocityAtDistance(m, 200.0, 0.0), 0.0, 1e-9);
    EXPECT_NEAR(trapezoidVelocityAtDistance(m, 200.0, 200.0), 0.0, 1e-9);
}

// ---- identity no-op ---------------------------------------------------

TEST(CompensationBaking, ZeroLawIsIdentity) {
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0.0, 1.0));
    prog.primitives.push_back(linePrimX(40, 80, 40, 80, 1.0, 2.0));
    ConstantVelocityPrediction pred;
    ZeroLaw zero;
    auto res = bakeCompensation(prog, pred, zero, defaultOptions());
    EXPECT_TRUE(res.error.message.empty());
    // Endpoints unchanged — compensation-free regression.
    EXPECT_DOUBLE_EQ(prog.primitives[0].auxEnd[0], 1.0);
    EXPECT_DOUBLE_EQ(prog.primitives.back().auxEnd[0], 2.0);
    // No splits needed (demand is linear).
    EXPECT_EQ(prog.primitives.size(), 2u);
}

// ---- linear PA exactness ----------------------------------------------

TEST(CompensationBaking, LinearPaConstantVelocityShift) {
    // Constant velocity 100mm/s, r = 0.025, kPa = 0.05 → comp = 0.125mm
    // filament everywhere in the move interior. Since v is constant,
    // baked E stays linear — no segmentation, endpoints shift exactly.
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0.0, 1.0));
    ConstantVelocityPrediction pred;
    LinearPressureAdvanceLaw law(0.05);
    auto res = bakeCompensation(prog, pred, law, defaultOptions());
    EXPECT_TRUE(res.error.message.empty());
    const double comp = 0.05 * 0.025 * 100.0; // 0.125
    EXPECT_NEAR(prog.primitives[0].auxEnd[0], 1.0 + comp, 1e-9);
    EXPECT_NEAR(prog.primitives[0].auxBegin[0], 0.0 + comp, 1e-9);
    EXPECT_EQ(prog.primitives.size(), 1u); // linear baked — no split
}

TEST(CompensationBaking, LinearPaTrapezoidNonlinearBake) {
    // With accel phases, velocity varies along the move → compensation
    // varies → nonlinear baked demand → segmentation engages.
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 60, 0, 60, 0.0, 1.5));
    TrapezoidPrediction pred;
    LinearPressureAdvanceLaw law(0.05);
    CompensationBakingOptions o = defaultOptions();
    o.extruderAccelLimitMmPerSec2 = 1e9; // no caps — isolate the bake
    auto res = bakeCompensation(prog, pred, law, o);
    EXPECT_TRUE(res.error.message.empty());
    // Endpoints: v=0 at both ends (trapezoid 0→v→0) → comp zero at
    // endpoints — aux endpoints UNCHANGED.
    EXPECT_NEAR(prog.primitives.front().auxBegin[0], 0.0, 1e-9);
    EXPECT_NEAR(prog.primitives.back().auxEnd[0], 1.5, 1e-9);
    // But segmentation happened — interior compensation is nonzero.
    EXPECT_GT(prog.primitives.size(), 1u);
    // Interior peak compensation: at cruise 100mm/s, r=0.025 → 0.125.
    EXPECT_GT(res.peakCompensationMm, 0.0);
}

// ---- fixed point -------------------------------------------------------

TEST(CompensationBaking, FixedPointConvergesOrFallsBack) {
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    // high-ratio stream that actually caps
    prog.primitives.push_back(linePrimX(0, 2, 0, 2, 0.0, 1.0));
    prog.primitives.push_back(linePrimX(2, 42, 2, 42, 1.0, 2.0));
    TrapezoidPrediction pred;
    LinearPressureAdvanceLaw law(0.05);
    auto res = bakeCompensation(prog, pred, law, defaultOptions());
    EXPECT_TRUE(res.error.message.empty());
    EXPECT_GE(res.iterations, 1u);
    EXPECT_LE(res.iterations, 3u);
    EXPECT_FALSE(res.finalAccelCapsMmPerSec2.empty());
    // caps must not exceed machine accel
    for (double c : res.finalAccelCapsMmPerSec2)
        EXPECT_LE(c, 3000.0 + 1e-9);
}

// ---- travel bleed ------------------------------------------------------

namespace {
class ConstantCompLaw final : public ICompensationLaw {
public:
    double compensationAt(double, double, double) const override
    {
        return 0.3; // nonzero everywhere — even on travel
    }
};
} // namespace

TEST(CompensationBaking, TravelBleedFlagBehavior) {
    // travel primitive followed by print primitive
    const auto build = [] {
        ExportProgram prog;
        prog.auxChannelNames = {"E"};
        ExportedPrimitive travel = linePrimX(0, 20, 0, 20, 0.0, 0.0);
        travel.role = MotionRole::Rapid;
        prog.primitives.push_back(travel);
        prog.primitives.push_back(linePrimX(20, 60, 20, 60, 0.0, 1.0));
        return prog;
    };
    // NOTE: the constant law is deliberately unphysical (step at the
    // region boundary — real laws are continuous in v, and v is
    // continuous in execution). The step legitimately triggers
    // segmentation near the boundary, so assertions look up primitives
    // by coverage, not fixed indices.
    const auto endOfPrint = [](const ExportProgram& prog) {
        for (const auto& p : prog.primitives)
            if (p.sourceS1 == 60.0)
                return p.auxEnd[0];
        return -1.0;
    };
    const auto endOfTravel = [](const ExportProgram& prog) {
        for (const auto& p : prog.primitives)
            if (p.sourceS1 == 20.0 && p.sourceS0 == 0.0)
                return p.auxEnd[0];
        return -1.0;
    };
    // bleed disabled: travel comp forced to zero
    {
        ExportProgram prog = build();
        ConstantVelocityPrediction pred;
        ConstantCompLaw law;
        CompensationBakingOptions o = defaultOptions();
        o.allowTravelBleed = false;
        bakeCompensation(prog, pred, law, o);
        EXPECT_DOUBLE_EQ(endOfTravel(prog), 0.0);
        // print move end carries nominal + comp
        EXPECT_NEAR(endOfPrint(prog), 1.0 + 0.3, 1e-9);
    }
    // bleed enabled: travel carries compensation
    {
        ExportProgram prog = build();
        ConstantVelocityPrediction pred;
        ConstantCompLaw law;
        CompensationBakingOptions o = defaultOptions();
        o.allowTravelBleed = true;
        bakeCompensation(prog, pred, law, o);
        EXPECT_NEAR(endOfTravel(prog), 0.3, 1e-9);
    }
}

// ---- multi-move continuity ---------------------------------------------

TEST(CompensationBaking, BoundaryConsistencyAcrossMoves) {
    // Adjacent print moves at constant velocity: the baked E at the
    // shared boundary must be consistent — continuous compensation.
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0.0, 1.0));
    prog.primitives.push_back(linePrimX(40, 80, 40, 80, 1.0, 2.0));
    ConstantVelocityPrediction pred;
    LinearPressureAdvanceLaw law(0.05);
    bakeCompensation(prog, pred, law, defaultOptions());
    const double leftEnd = prog.primitives[0].auxEnd[0];
    const double rightBegin = prog.primitives[1].auxBegin[0];
    EXPECT_NEAR(leftEnd, rightBegin, 1e-9);
}

TEST(CompensationBaking, PredictionInvokedWithCaps) {
    // The accel caps are inputs — verify the fixed-point machinery
    // actually feeds cap values into the prediction.
    struct ProbePrediction final : public IExecutionPrediction {
        std::vector<PredictedMoveOut> plan(
            const std::vector<PredictionMoveIn>& moves) override
        {
            capsSeen.push_back(moves.empty() ? 0.0
                                             : moves[0].accelCapMmPerSec2);
            std::vector<PredictedMoveOut> out;
            for (const auto& m : moves) {
                PredictedMoveOut r;
                r.startV = r.cruiseV = r.endV = m.feedrateMmPerS;
                r.cruiseT = m.lengthMm / std::max(1.0, m.feedrateMmPerS);
                out.push_back(r);
            }
            return out;
        }
        std::vector<double> capsSeen;
    };
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    prog.primitives.push_back(linePrimX(0, 40, 0, 40, 0.0, 1.0));
    ProbePrediction pred;
    LinearPressureAdvanceLaw law(0.05);
    bakeCompensation(prog, pred, law, defaultOptions());
    ASSERT_FALSE(pred.capsSeen.empty());
    // First iteration always starts uncapped (machine accel).
    EXPECT_DOUBLE_EQ(pred.capsSeen.front(), 3000.0);
}

// ---- time-domain smoothing ----------------------------------------------

TEST(CompensationBaking, SmoothingEliminatesSteps) {
    // Print → wipe(-E) → print: the compensation gate transitions at
    // region boundaries. The certifiable invariant is CHAINING
    // consistency: adjacent pieces must connect continuously. Without
    // smoothing the gate step appears as a boundary discontinuity
    // (compensation applied/removed instantaneously — upstream solves
    // the identical problem by triangular smooth-time convolution);
    // with smoothing the demand is continuous and pieces chain.
    const auto build = [] {
        ExportProgram prog;
        prog.auxChannelNames = {"E"};
        const auto prim = [](double x0, double x1, double s0, double e0,
                             double e1) {
            ExportedPrimitive p;
            p.kind = PrimitiveKind::Line;
            p.role = MotionRole::Feed;
            p.begin = v3(x0, 0);
            p.end = v3(x1, 0, 0);
            p.sourceS0 = s0;
            p.sourceS1 = s0 + (x1 - x0);
            p.feedMmPerMin = 4200;
            p.auxBegin = {e0};
            p.auxEnd = {e1};
            return p;
        };
        prog.primitives.push_back(prim(0, 8, 0, 0.0, 0.36));
        prog.primitives.push_back(prim(8, 11, 8, 0.36, -0.84));
        prog.primitives.push_back(prim(11, 19, 11, -0.84, -0.48));
        return prog;
    };
    const auto worstChainGap = [](const ExportProgram& prog) {
        double worst = 0.0;
        for (std::size_t i = 1; i < prog.primitives.size(); ++i) {
            const auto& a = prog.primitives[i - 1];
            const auto& b = prog.primitives[i];
            if (a.auxEnd.empty() || b.auxBegin.empty())
                continue;
            if (std::abs(a.sourceS1 - b.sourceS0) > 1e-9)
                continue;
            worst = std::max(worst, std::abs(a.auxEnd[0] - b.auxBegin[0]));
        }
        return worst;
    };
    double gapUnsmoothed = 0.0, gapSmoothed = 0.0;
    {
        ExportProgram prog = build();
        ConstantVelocityPrediction pred;
        LinearPressureAdvanceLaw law(0.05);
        CompensationBakingOptions o = defaultOptions();
        o.extruderAccelLimitMmPerSec2 = 1e9;
        bakeCompensation(prog, pred, law, o);
        gapUnsmoothed = worstChainGap(prog);
    }
    {
        ExportProgram prog = build();
        ConstantVelocityPrediction pred;
        LinearPressureAdvanceLaw law(0.05);
        CompensationBakingOptions o = defaultOptions();
        o.extruderAccelLimitMmPerSec2 = 1e9;
        o.smoothTimeSeconds = 0.04; // upstream default
        bakeCompensation(prog, pred, law, o);
        gapSmoothed = worstChainGap(prog);
    }
    // Unsmoothed: the full comp magnitude appears as a step.
    EXPECT_GT(gapUnsmoothed, 0.1);
    // Smoothed: chaining continuous within certifiable tolerance.
    EXPECT_LT(gapSmoothed, 0.02);
}

TEST(CompensationBaking, RetractionJumpNotAbsorbed) {
    // Frame-aware evaluation: a deretration discontinuity between a
    // travel piece and the following print piece is carried by the aux
    // event — never absorbed into adjacent segments. Regression for the
    // ratio-6 spike mechanism found in the wipe corpus.
    ExportProgram prog;
    prog.auxChannelNames = {"E"};
    const auto prim = [](double x0, double x1, double s0, double e0,
                         double e1, double feed, bool travel) {
        ExportedPrimitive p;
        p.kind = PrimitiveKind::Line;
        p.role = travel ? MotionRole::Rapid : MotionRole::Feed;
        p.begin = v3(x0, 0);
        p.end = v3(x1, 0, 0);
        p.sourceS0 = s0;
        p.sourceS1 = s0 + (x1 - x0);
        p.feedMmPerMin = feed;
        p.auxBegin = {e0};
        p.auxEnd = {e1};
        return p;
    };
    // print 8mm, then long travel, then print — deretract +1.5 sits at
    // the second print start as an aux event (outside the primitives).
    prog.primitives.push_back(prim(0, 8, 0, 0.0, 0.36, 4200, false));
    prog.primitives.push_back(prim(8, 32, 8, 0.36, 0.36, 12000, true));
    prog.primitives.push_back(prim(32, 40, 32, 0.36 + 1.5,
                                   0.36 + 1.5 + 0.36, 4200, false));
    ConstantVelocityPrediction pred;
    LinearPressureAdvanceLaw law(0.05);
    CompensationBakingOptions o = defaultOptions();
    o.extruderAccelLimitMmPerSec2 = 1e9;
    o.smoothTimeSeconds = 0.04;
    auto res = bakeCompensation(prog, pred, law, o);
    EXPECT_TRUE(res.error.message.empty());
    // no segment may absorb the jump: worst ratio bounded by comp slope
    for (const auto& p : prog.primitives) {
        if (p.lengthMm() < 1e-9)
            continue;
        const double r =
            std::abs(p.auxEnd[0] - p.auxBegin[0]) / p.lengthMm();
        EXPECT_LT(r, 0.5) << "ratio spike at s=" << p.sourceS0;
    }
}
