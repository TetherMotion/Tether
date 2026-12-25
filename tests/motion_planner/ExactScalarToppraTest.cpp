/**
 * @file ExactScalarToppraTest.cpp
 * @brief Correctness pins for the exact 2nd-order scalar TOPP backbone
 *        (the BasicTOPPRA rebuild).
 *
 * @details
 * These tests pin *correct* exact behavior of a 2nd-order time-optimal
 * velocity planner — not the approximate behavior of the legacy
 * grid-integration implementation. They are written failing-first: most
 * of them FAIL against the legacy BasicTOPPRA (uniform-grid forward/
 * backward composition that ignores corner stamps, dwells and per-segment
 * feed limits, with grid-dependent output) and must PASS after the exact
 * backbone rebuild.
 *
 * What "correct" means here (2nd-order, no jerk limit):
 *
 *  - bang-bang acceleration: a ∈ {−amax, 0, +amax} almost everywhere,
 *    zero only when riding a velocity ceiling;
 *  - every constraint input is consumed exactly: the velocity ceiling
 *    (feed caps, per-segment limits, centripetal limits), corner-velocity
 *    stamps, dwell points, boundary velocities;
 *  - the profile is constraint-*active* where unconstrained motion would
 *    violate: at a lone corner stamp the optimal passes at exactly the
 *    stamp speed, not below;
 *  - output does not depend on the numSamples discretization knob —
 *    switching points live where the constraints put them, not on a
 *    uniform grid;
 *  - time integration is exact: t = (v1−v0)/a per constant-accel leg,
 *    not trapezoidal interpolation.
 *
 * Tolerance policy: straight-line cases are geometrically exact (degree-1
 * NURBS pieces, exact arc length), so closed-form references are pinned
 * tightly (1e-9 relative). Anything looser is documented per-test.
 */

#include <gtest/gtest.h>
#include <tether/motion_planner/MotionPlanner.hpp>
#include <tether/motion_planner/MotionSegment.hpp>
#include <tether/motion_planner/BasicTOPPRA.hpp>

#include <cmath>
#include <random>
#include <vector>

using namespace MotionPlanner;

namespace {

// ---------------------------------------------------------------------------
// Path builders
// ---------------------------------------------------------------------------

/// Single straight piece [0, length] along X, exact-path mode.
PathAdapter<2, double> makeLine(double length) {
    MotionSegmentList segments;
    segments.append(MotionSegment::linear(
        Vec<2, double>{0.0, 0.0}, Vec<2, double>{length, 0.0}, 100.0));
    PathBuilderAdapter<2, double> builder;
    tether::motion::BlendSpec spec;
    spec.mode = tether::motion::PathMode::ExactPath;
    spec.tolerance = 0.0;
    auto result = builder.build(segments, spec);
    if (!result.success) return PathAdapter<2, double>{};
    return std::move(result.path);
}

/// Collinear multi-piece straight path along X — pieces end exactly at the
/// given breakpoints. Interior junctions are tangent-continuous, so any
/// velocity effect must come from constraint *inputs* (segment feeds,
/// stamps), never from geometry heuristics.
PathAdapter<2, double> makePiecewiseLine(
    const std::vector<double>& breakpoints) {
    MotionSegmentList segments;
    double x0 = 0.0;
    for (double x1 : breakpoints) {
        segments.append(MotionSegment::linear(
            Vec<2, double>{x0, 0.0}, Vec<2, double>{x1, 0.0}, 100.0));
        x0 = x1;
    }
    PathBuilderAdapter<2, double> builder;
    tether::motion::BlendSpec spec;
    spec.mode = tether::motion::PathMode::ExactPath;
    spec.tolerance = 0.0;
    auto result = builder.build(segments, spec);
    if (!result.success) return PathAdapter<2, double>{};
    return std::move(result.path);
}

/// L-shaped exact path: leg along +X then leg along +Y, sharp 90-degree
/// corner at (leg, 0).
PathAdapter<2, double> makeExactL(double leg) {
    MotionSegmentList segments;
    segments.append(MotionSegment::linear(
        Vec<2, double>{0.0, 0.0}, Vec<2, double>{leg, 0.0}, 100.0));
    segments.append(MotionSegment::linear(
        Vec<2, double>{leg, 0.0}, Vec<2, double>{leg, leg}, 100.0));
    PathBuilderAdapter<2, double> builder;
    tether::motion::BlendSpec spec;
    spec.mode = tether::motion::PathMode::ExactPath;
    spec.tolerance = 0.0;
    auto result = builder.build(segments, spec);
    if (!result.success) return PathAdapter<2, double>{};
    return std::move(result.path);
}

/// Semicircular arc, radius r, center (r, 0), upper half-plane.
PathAdapter<2, double> makeSemicircle(double radius) {
    MotionSegmentList segments;
    segments.append(MotionSegment::arcCCW(
        Vec<2, double>{0.0, 0.0}, Vec<2, double>{2.0 * radius, 0.0},
        Vec<2, double>{radius, 0.0}, 100.0));
    PathBuilderAdapter<2, double> builder;
    tether::motion::BlendSpec spec;
    spec.mode = tether::motion::PathMode::ExactPath;
    spec.tolerance = 0.0;
    auto result = builder.build(segments, spec);
    if (!result.success) return PathAdapter<2, double>{};
    return std::move(result.path);
}

/// High ceilings everywhere except where a test sets them deliberately:
/// the path acceleration bound is the only active dynamic limit.
KinematicLimits<2, double> baseLimits(double amax = 100.0) {
    KinematicLimits<2, double> limits;
    limits.path.maxPathVelocity = 10000.0;
    limits.path.maxPathAcceleration = amax;
    limits.path.maxPathJerk = 0.0;
    limits.path.jerkLimitEnabled = false;
    limits.path.maxCentripetalAcceleration = 1e9;
    for (int i = 0; i < 2; ++i) {
        limits.axis.maxVelocity[i] = 10000.0;
        limits.axis.maxAcceleration[i] = 10000.0;
        limits.axis.maxJerk[i] = 10000.0;
    }
    limits.axis.jerkLimitEnabled = false;
    return limits;
}

/// Sample a profile property densely over arc length.
template <typename F>
void forEachSample(const VelocityProfile& profile, int count, F&& fn) {
    const double L = profile.totalLength();
    for (int i = 0; i <= count; ++i) {
        const double s = L * static_cast<double>(i) / count;
        fn(s);
    }
}

constexpr double kRelTol = 1e-9;

} // namespace

// ===========================================================================
// Group A — closed-form straight-line optima
// ===========================================================================
//
// Straight line, geometrically exact. With feed cap F, accel bound A,
// length L, rest endpoints:
//   accel distance to F:      d_a = F²/(2A)
//   if 2·d_a <= L:  bang-coast-bang, T = L/F + F/A
//   else:           triangular,       T = 2·sqrt(L/A) ... peak v = sqrt(A·L)

TEST(ExactScalarToppra, A1_LongLineBangCoastBang_ExactTotalTime) {
    // L = 100, F = 50, A = 100: d_a = 12.5 mm per leg, cruise 75 mm.
    // T = 2·(50/100) + 75/50 = 1.0 + 1.5 = 2.5 s exactly.
    auto path = makeLine(100.0);
    ASSERT_GT(path.numSegments(), 0u);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    EXPECT_NEAR(profile->totalTime(), 2.5, 2.5 * kRelTol)
        << "bang-coast-bang total time must be exact, got "
        << profile->totalTime();
}

TEST(ExactScalarToppra, A1b_LongLineCruisesExactlyAtFeedCap) {
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    // Mid-path is deep inside the cruise region (accel legs end at
    // 12.5 mm / 87.5 mm): velocity must equal the cap exactly.
    for (double s : {30.0, 50.0, 70.0}) {
        EXPECT_NEAR(profile->velocityAt(s), 50.0, 50.0 * 1e-6)
            << "cruise velocity at s=" << s;
    }
    // And nowhere may the cap be exceeded.
    forEachSample(*profile, 2000, [&](double s) {
        EXPECT_LE(profile->velocityAt(s), 50.0 * (1.0 + 1e-9))
            << "feed cap violated at s=" << s;
    });
}

TEST(ExactScalarToppra, A2_ShortLineTriangularExact) {
    // L = 10, A = 100, no effective ceiling: triangular profile.
    // peak v = sqrt(A·L) = sqrt(1000); T = 2·v/A = 2·sqrt(1000)/100.
    const double vPeak = std::sqrt(1000.0);
    const double T = 2.0 * vPeak / 100.0;
    auto path = makeLine(10.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 1000.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    EXPECT_NEAR(profile->totalTime(), T, T * 1e-6)
        << "triangular total time";
    EXPECT_NEAR(profile->velocityAt(5.0), vPeak, vPeak * 1e-6)
        << "triangular peak velocity at mid-path";
}

TEST(ExactScalarToppra, A3_NonzeroBoundaryVelocitiesExact) {
    // v0 = 10, vf = 20, L = 50, A = 100, no ceiling.
    // Bang-bang with interior peak v_p:  (v_p²−100)/200 + (v_p²−400)/200 = 50
    //   → v_p² = 5250, T = (2·v_p − 30)/100.
    const double vP = std::sqrt(5250.0);
    const double T = (2.0 * vP - 30.0) / 100.0;
    auto path = makeLine(50.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 1000.0, 10.0, 20.0, 400);
    ASSERT_TRUE(profile);
    EXPECT_NEAR(profile->totalTime(), T, T * 1e-6)
        << "total time with nonzero boundary velocities";
    EXPECT_NEAR(profile->velocityAt(0.0), 10.0, 1e-6)
        << "exact start velocity";
    EXPECT_NEAR(profile->velocityAt(50.0), 20.0, 1e-6)
        << "exact end velocity";
}

TEST(ExactScalarToppra, A4_FeedCapBelowTriangularPeak) {
    // L = 100, F = 30, A = 100: d_a = 900/200 = 4.5 mm per leg,
    // cruise 91 mm. T = 2·0.3 + 91/30 = 0.6 + 3.03333… s.
    const double T = 0.6 + 91.0 / 30.0;
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 30.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    EXPECT_NEAR(profile->totalTime(), T, T * 1e-6);
}

// ===========================================================================
// Group B — constraint inputs are consumed
// ===========================================================================
//
// The legacy implementation derives junction behavior from tangent
// discontinuities and ignores the adapter's corner stamps, dwell points
// and per-segment feed limits entirely. Correct behavior: the constraint
// inputs ARE the constraints.

TEST(ExactScalarToppra, B1_CornerStampRespectedAndTight) {
    // 90-degree corner at s = 50 on an exact L path with legs 50+50.
    // The corner stamp is whatever the adapter computes — the planner
    // must (a) never exceed it and (b) pass through it *exactly*,
    // because both legs are long straight runs with no other constraint:
    // braking below the stamp is wasted time, and the optimum is
    // constraint-active.
    auto path = makeExactL(50.0);
    ASSERT_GT(path.numSegments(), 0u);
    path.computeCornerVelocities(0.1, 500.0);
    const auto& corners = path.cornerVelocities();
    ASSERT_GE(corners.size(), 2u);
    const double vStamp = corners[1];
    ASSERT_TRUE(std::isfinite(vStamp)) << "test requires a finite stamp";

    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 100.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    const double vAtCorner = profile->velocityAt(50.0);
    EXPECT_LE(vAtCorner, vStamp * (1.0 + 1e-9))
        << "corner stamp violated: v=" << vAtCorner
        << " stamp=" << vStamp;
    EXPECT_NEAR(vAtCorner, vStamp, vStamp * 1e-3)
        << "optimal profile is constraint-active at a lone stamp; "
           "over-braking is suboptimal: v=" << vAtCorner
        << " stamp=" << vStamp;
}

TEST(ExactScalarToppra, B2_DwellPointStopsAndPauses) {
    // Dwell 1.5 s at s = 50 on a 100 mm line, feed cap 50, A = 100.
    // Correct motion: bang-coast-bang to rest at 50 mm (1.5 s), dwell
    // 1.5 s, bang-coast-bang out (1.5 s) → total 4.5 s, v(50) = 0.
    auto path = makeLine(100.0);
    path.setDwellPoints({{50.0, 1.5}});
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    EXPECT_NEAR(profile->velocityAt(50.0), 0.0, 1e-9)
        << "velocity at a dwell point must be exactly zero";
    EXPECT_NEAR(profile->totalTime(), 4.5, 4.5 * 1e-6)
        << "total time must include the dwell pause and the stop/restart "
           "cost, got " << profile->totalTime();
    // Side-aware time: the pause appears between left and right time.
    if (profile->hasSideAwareTimeAt(50.0)) {
        EXPECT_NEAR(profile->timeAtRight(50.0) - profile->timeAtLeft(50.0),
                    1.5, 1.5 * 1e-6)
            << "dwell pause must appear in the time map";
    }
}

TEST(ExactScalarToppra, B3_PerSegmentFeedLimitRespectedAndTight) {
    // Two collinear pieces [0,50] + [50,100]; second piece capped at
    // 20 mm/s via per-segment limits. Correct: velocity inside the second
    // piece never exceeds 20, and deep inside it cruises AT 20 (nothing
    // else constrains it there).
    auto path = makePiecewiseLine({50.0, 100.0});
    ASSERT_EQ(path.numSegments(), 2u);
    path.setSegmentVelocityLimits({
        std::numeric_limits<double>::infinity(), 20.0});
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 100.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    forEachSample(*profile, 2000, [&](double s) {
        if (s > 50.0 + 1e-9) {
            EXPECT_LE(profile->velocityAt(s), 20.0 * (1.0 + 1e-6))
                << "segment feed violated at s=" << s;
        }
    });
    EXPECT_NEAR(profile->velocityAt(75.0), 20.0, 20.0 * 1e-3)
        << "optimal cruises at the segment cap, not below";
}

TEST(ExactScalarToppra, B4_BrakingEnvelopeBeforeFeedStep) {
    // Same setup as B3. Correct braking into the 20 mm/s cap is the exact
    // parabola v²(s) <= 400 + 2·A·(50 − s) for s < 50: at every point
    // upstream it must still be possible to brake to the cap. The
    // time-optimal profile is exactly ON this envelope while braking.
    auto path = makePiecewiseLine({50.0, 100.0});
    path.setSegmentVelocityLimits({
        std::numeric_limits<double>::infinity(), 20.0});
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 1000.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    for (double s : {40.0, 45.0, 48.0, 49.0}) {
        const double vmax2 = 400.0 + 2.0 * 100.0 * (50.0 - s);
        const double v = profile->velocityAt(s);
        EXPECT_LE(v * v, vmax2 * (1.0 + 1e-6))
            << "braking envelope violated upstream of feed step at s=" << s;
    }
}

TEST(ExactScalarToppra, B5_SharpCornerExactStopSemantics) {
    // ExactPath mode with a 90-degree corner and tiny junction deviation:
    // the corner stamp is near zero — near-exact-stop semantics. This
    // preserves the T6 contract through the new mechanism.
    auto path = makeExactL(50.0);
    path.computeCornerVelocities(1e-4, 500.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 100.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    EXPECT_LT(profile->velocityAt(50.0), 1.0)
        << "tiny junction deviation must force a near-stop at the corner";
}

// ===========================================================================
// Group C — exactness invariance
// ===========================================================================

TEST(ExactScalarToppra, C1_OutputIndependentOfNumSamples) {
    // The discretization knob must not move the answer: switching points
    // live where the constraints put them. totalTime and velocityAt at
    // fixed positions must agree across sample counts.
    double refTime = -1.0;
    std::vector<double> refV;
    const std::vector<double> probeS = {3.7, 12.5, 31.4, 50.0, 87.5, 95.1};
    for (size_t n : {100u, 400u, 2000u}) {
        auto path = makeLine(100.0);
        BasicTOPPRA<2, double> profiler(baseLimits());
        auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, n);
        ASSERT_TRUE(profile);
        if (refTime < 0.0) {
            refTime = profile->totalTime();
            for (double s : probeS) refV.push_back(profile->velocityAt(s));
        } else {
            EXPECT_NEAR(profile->totalTime(), refTime, refTime * 1e-9)
                << "totalTime depends on numSamples=" << n;
            for (size_t i = 0; i < probeS.size(); ++i) {
                EXPECT_NEAR(profile->velocityAt(probeS[i]), refV[i],
                            std::max(1e-9, std::abs(refV[i]) * 1e-9))
                    << "velocityAt(" << probeS[i]
                    << ") depends on numSamples=" << n;
            }
        }
    }
}

TEST(ExactScalarToppra, C2_AccelerationNeverExceedsBound) {
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    forEachSample(*profile, 2000, [&](double s) {
        const double a = profile->accelerationAt(s);
        EXPECT_LE(std::abs(a), 100.0 * (1.0 + 1e-6))
            << "accel bound violated at s=" << s << " a=" << a;
    });
}

TEST(ExactScalarToppra, C3_TimeArcLengthRoundtrip) {
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    for (double s : {5.0, 12.5, 40.0, 60.0, 88.0, 99.5}) {
        const double t = profile->timeAt(s);
        const double rt = profile->arcLengthAt(t);
        EXPECT_NEAR(rt, s, 1e-6)
            << "arcLengthAt(timeAt(s)) roundtrip broke at s=" << s;
    }
}

TEST(ExactScalarToppra, C4_TimeIsStrictlyMonotone) {
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    double tPrev = -1e-12;
    forEachSample(*profile, 2000, [&](double s) {
        const double t = profile->timeAt(s);
        EXPECT_GE(t, tPrev) << "time decreased at s=" << s;
        tPrev = t;
    });
}

TEST(ExactScalarToppra, C5_BoundaryVelocitiesExact) {
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 15.0, 25.0, 400);
    ASSERT_TRUE(profile);
    EXPECT_NEAR(profile->velocityAt(0.0), 15.0, 1e-6);
    EXPECT_NEAR(profile->velocityAt(100.0), 25.0, 1e-6);
}

// ===========================================================================
// Group D — optimality structure
// ===========================================================================

TEST(ExactScalarToppra, D1_TriangularProfileIsBangBang) {
    // Triangular case: every interior point accelerates at exactly ±amax.
    // Zero/jittered acceleration anywhere means the profile is not the
    // time-optimal one.
    auto path = makeLine(10.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 1000.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    int violations = 0;
    forEachSample(*profile, 1000, [&](double s) {
        if (s < 1e-9 || s > 10.0 - 1e-9) return;
        const double a = profile->accelerationAt(s);
        if (std::abs(std::abs(a) - 100.0) > 100.0 * 1e-3) ++violations;
    });
    // At most a measure-zero neighborhood of the single switch point may
    // deviate — with 1000 samples that is at most a handful of samples.
    EXPECT_LE(violations, 2)
        << "acceleration is not bang-bang on the triangular case";
}

TEST(ExactScalarToppra, D2_CruisePhaseHasZeroAccel) {
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    for (double s : {30.0, 50.0, 70.0}) {
        EXPECT_NEAR(profile->accelerationAt(s), 0.0, 100.0 * 1e-3)
            << "cruise must be zero-accel at s=" << s;
    }
}

TEST(ExactScalarToppra, D3_SemicircleRidesCentripetalLimitExactly) {
    // Semicircle radius 10 mm: κ = 0.1 1/mm everywhere. With centripetal
    // limit a_c the velocity ceiling on the arc is exactly sqrt(a_c/κ) —
    // constant along the whole arc. Set a_c = 250 → v_lim = 50 mm/s.
    // With long enough accel room (the arc is π·10 ≈ 31.4 mm) and
    // rest endpoints, mid-arc must ride exactly at 50.
    const double r = 10.0;
    const double aCent = 250.0;
    auto path = makeSemicircle(r);
    ASSERT_GT(path.numSegments(), 0u);
    auto limits = baseLimits();
    limits.path.maxCentripetalAcceleration = aCent;
    // Reaching 50 mm/s from rest at 100 mm/s² needs 12.5 mm — too long
    // for half the arc; use a higher accel so the ceiling is reached:
    limits.path.maxPathAcceleration = 500.0;
    BasicTOPPRA<2, double> profiler(limits);
    auto profile = profiler.computeProfile(path, 1000.0, 0.0, 0.0, 800);
    ASSERT_TRUE(profile);
    const double half = profile->totalLength() / 2.0;
    const double vMid = profile->velocityAt(half);
    const double vLim = std::sqrt(aCent * r);
    EXPECT_LE(vMid, vLim * (1.0 + 1e-6))
        << "centripetal ceiling violated mid-arc";
    EXPECT_NEAR(vMid, vLim, vLim * 2e-2)
        << "constant-curvature arc must be ridden at the exact centripetal "
           "ceiling: v=" << vMid << " lim=" << vLim;
}

// ===========================================================================
// Group E — randomized property tests (seeded, reproducible)
// ===========================================================================

TEST(ExactScalarToppra, E1_RandomPiecewisePaths_InvariantsHold) {
    std::mt19937_64 rng(20260814);
    for (int trial = 0; trial < 30; ++trial) {
        std::uniform_real_distribution<double> legDist(2.0, 30.0);
        std::uniform_real_distribution<double> feedDist(10.0, 120.0);
        std::uniform_int_distribution<int> piecesDist(2, 6);
        const int nPieces = piecesDist(rng);
        std::vector<double> bps;
        double x = 0.0;
        for (int i = 0; i < nPieces; ++i) {
            x += legDist(rng);
            bps.push_back(x);
        }
        const double feed = feedDist(rng);
        auto path = makePiecewiseLine(bps);
        ASSERT_GT(path.numSegments(), 0u);
        BasicTOPPRA<2, double> profiler(baseLimits());
        auto profile =
            profiler.computeProfile(path, feed, 0.0, 0.0, 300);
        ASSERT_TRUE(profile) << "no profile on trial " << trial;
        bool violated = false;
        forEachSample(*profile, 1500, [&](double s) {
            if (profile->velocityAt(s) > feed * (1.0 + 1e-6))
                violated = true;
        });
        EXPECT_FALSE(violated)
            << "feed cap violated on trial " << trial;
        EXPECT_NEAR(profile->velocityAt(0.0), 0.0, 1e-6)
            << "start velocity wrong on trial " << trial;
        EXPECT_NEAR(profile->velocityAt(x), 0.0, 1e-6)
            << "end velocity wrong on trial " << trial;
        EXPECT_GT(profile->totalTime(), 0.0);
    }
}

TEST(ExactScalarToppra, E2_DenseStampCluster_NeverViolates) {
    // Regression shape for the production failure mode: many small
    // junctions close together, each with a low corner velocity (kissen-
    // style dense constraint clusters). Correct behavior: every stamp
    // respected, monotone time, no failure.
    // 40 pieces of 0.8 mm with alternating slight angles — corner stamps
    // from real junction geometry.
    MotionSegmentList segments;
    segments.append(MotionSegment::linear(
        Vec<2, double>{0.0, 0.0}, Vec<2, double>{0.8, 0.0}, 100.0));
    double xEnd = 0.8, yEnd = 0.0;
    double dir = 1.0;
    for (int i = 0; i < 39; ++i) {
        const double xNext = xEnd + 0.8 * std::cos(0.0);
        // small zigzag: alternate shallow angles to create real junctions
        const double ang = dir * 0.35;
        const double nx = xEnd + 0.8 * std::cos(ang);
        const double ny = yEnd + 0.8 * std::sin(ang);
        segments.append(MotionSegment::linear(
            Vec<2, double>{xEnd, yEnd}, Vec<2, double>{nx, ny}, 100.0));
        xEnd = nx; yEnd = ny; dir = -dir;
        (void)xNext;
    }
    PathBuilderAdapter<2, double> builder;
    tether::motion::BlendSpec spec;
    spec.mode = tether::motion::PathMode::ExactPath;
    spec.tolerance = 0.0;
    auto built = builder.build(segments, spec);
    ASSERT_TRUE(built.success);
    auto path = std::move(built.path);
    path.computeCornerVelocities(0.05, 100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 100.0, 0.0, 0.0, 2000);
    ASSERT_TRUE(profile) << "dense stamp cluster: no profile produced";
    // Every interior junction stamp must be respected: locate junctions
    // by arc length through the corner list.
    const auto& corners = path.cornerVelocities();
    double s = 0.0;
    const size_t nSeg = path.numSegments();
    for (size_t i = 0; i + 1 < nSeg && i + 1 < corners.size(); ++i) {
        s += path.segments()[i].arcLength;
        if (std::isfinite(corners[i + 1])) {
            const double v = profile->velocityAt(s);
            EXPECT_LE(v, corners[i + 1] * (1.0 + 1e-6))
                << "stamp at junction " << i << " violated: v=" << v
                << " stamp=" << corners[i + 1];
        }
    }
}

// ===========================================================================
// Group F — degenerate inputs stay honest
// ===========================================================================

TEST(ExactScalarToppra, F1_DegenerateInputsNoNaN) {
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    // Zero feed: no motion — empty or all-rest profile, never NaN.
    auto p0 = profiler.computeProfile(path, 0.0, 0.0, 0.0, 100);
    ASSERT_TRUE(p0);
    if (p0->totalLength() > 0.0) {
        forEachSample(*p0, 100, [&](double s) {
            EXPECT_FALSE(std::isnan(p0->velocityAt(s)));
            EXPECT_FALSE(std::isnan(p0->timeAt(s)));
        });
    }
}

TEST(ExactScalarToppra, F2_StartVelocityAboveCeilingHandled) {
    // Infeasible boundary condition: correct behavior is either honest
    // failure or a documented clamp — never a profile that pretends the
    // ceiling does not apply at s=0.
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 200.0, 0.0, 400);
    ASSERT_TRUE(profile);
    if (profile->totalTime() > 0.0) {
        // If a profile is produced at all, it may not violate the ceiling.
        forEachSample(*profile, 1000, [&](double s) {
            EXPECT_LE(profile->velocityAt(s), 50.0 * (1.0 + 1e-6))
                << "ceiling violated after infeasible start velocity";
        });
    }
}

// ============================================================================
// G: certified interior coupling enforcement (CouplingEnclosure)
// ============================================================================

TEST(ExactScalarToppra, G1_SemicircleInteriorCouplingRespected) {
    // Semicircle radius 20, axis acceleration limit 500 (binding), high
    // path acceleration. The axis coupling |T_d·u + κ_d·x| ≤ 500 must
    // hold at EVERY interior point, not just grid nodes — this is what
    // the certified interval enforcement buys. (Pre-certification the
    // interior violation on this exact scenario was ~178 mm/s².)
    auto path = makeSemicircle(20.0);
    ASSERT_GT(path.numSegments(), 0u);
    auto limits = baseLimits(1000.0);
    limits.axis.maxAcceleration[0] = 500.0;
    limits.axis.maxAcceleration[1] = 500.0;
    BasicTOPPRA<2, double> profiler(limits);
    auto profile = profiler.computeProfile(path, 100.0, 0.0, 0.0, 200);
    ASSERT_TRUE(profile);
    const double L = profile->totalLength();
    auto& inner = path.inner();
    double worst = 0.0;
    for (int k = 0; k <= 4000; ++k) {
        const double s = L * k / 4000.0;
        const auto d = inner.evaluate(s, 2);
        const double v = profile->velocityAt(s);
        const double a = profile->accelerationAt(s);
        for (int ax = 0; ax < 2; ++ax) {
            const double g =
                d.tangent[ax] * a + d.curvature[ax] * v * v;
            worst = std::max(worst, std::abs(g));
        }
    }
    EXPECT_LE(worst, 500.0 * (1.0 + 1e-5))
        << "interior coupling violation " << worst - 500.0;
}

TEST(ExactScalarToppra, G2_SemicircleCouplingIsTightNotOverconservative) {
    // Certification must not price the interior so conservatively that
    // the profile crawls: somewhere along the arc the coupling must be
    // nearly active (within 15% of the axis limit). Otherwise the
    // enclosure is too loose to be useful.
    auto path = makeSemicircle(20.0);
    ASSERT_GT(path.numSegments(), 0u);
    auto limits = baseLimits(1000.0);
    limits.axis.maxAcceleration[0] = 500.0;
    limits.axis.maxAcceleration[1] = 500.0;
    BasicTOPPRA<2, double> profiler(limits);
    auto profile = profiler.computeProfile(path, 100.0, 0.0, 0.0, 200);
    ASSERT_TRUE(profile);
    const double L = profile->totalLength();
    auto& inner = path.inner();
    double worst = 0.0;
    for (int k = 0; k <= 4000; ++k) {
        const double s = L * k / 4000.0;
        const auto d = inner.evaluate(s, 2);
        const double v = profile->velocityAt(s);
        const double a = profile->accelerationAt(s);
        for (int ax = 0; ax < 2; ++ax) {
            const double g =
                d.tangent[ax] * a + d.curvature[ax] * v * v;
            worst = std::max(worst, std::abs(g));
        }
    }
    EXPECT_GT(worst, 500.0 * 0.85)
        << "coupling never near-active — enclosure over-conservative, got "
        << worst;
}

TEST(ExactScalarToppra, G3_LineKeepsExactClosedFormWithEnclosures) {
    // Lines have κ ≡ 0 exactly and constant T: enclosure constraints must
    // degenerate to the pointwise form, preserving the exact closed-form
    // bang-coast-bang time.
    auto path = makeLine(100.0);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 400);
    ASSERT_TRUE(profile);
    EXPECT_NEAR(profile->totalTime(), 2.5, 2.5 * kRelTol)
        << "line time must stay exact with enclosure constraints";
}

// ============================================================================
// H: regressions and differential invariants
// ============================================================================

TEST(ExactScalarToppra, H1_DenseSubMmPiecesWithCorners) {
    // Kissen regression shape: many sub-mm pieces with real micro-corners
    // (small alternating angles), so the adapter computes genuine low
    // corner stamps at dense spacing. Hard invariants: every stamp
    // respected, time monotone, no NaN — the failure mode of the legacy
    // snap-space emitter on dense geometry.
    MotionSegmentList segments;
    double x = 0.0, y = 0.0;
    Vec<2, double> prev{x, y};
    const int nPieces = 40;
    for (int k = 0; k < nPieces; ++k) {
        x += 0.7;
        y = (k % 2 == 0) ? 0.05 : 0.0;  // micro-zigzag -> real corners
        Vec<2, double> nxt{x, y};
        segments.append(MotionSegment::linear(prev, nxt, 100.0));
        prev = nxt;
    }
    PathBuilderAdapter<2, double> builder;
    tether::motion::BlendSpec spec;
    spec.mode = tether::motion::PathMode::ExactPath;
    spec.tolerance = 0.0;
    auto result = builder.build(segments, spec);
    ASSERT_TRUE(result.success);
    auto& path = result.path;
    ASSERT_EQ(path.numSegments(), static_cast<size_t>(nPieces));
    path.computeCornerVelocities(0.1, 500.0);
    const auto& corners = path.cornerVelocities();
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(path, 60.0, 0.0, 0.0, 500);
    ASSERT_TRUE(profile);
    ASSERT_GT(profile->totalTime(), 0.0);
    // Every finite stamp respected at its junction position.
    double acc = 0.0;
    int nChecked = 0;
    for (int k = 0; k + 1 < nPieces; ++k) {
        acc += static_cast<double>(path.segments()[k].arcLength);
        if (k + 1 < static_cast<int>(corners.size()) &&
            std::isfinite(corners[k + 1])) {
            const double v = profile->velocityAt(acc);
            EXPECT_LE(v, corners[k + 1] * (1.0 + 1e-4) + 1e-6)
                << "stamp violated at junction " << k + 1
                << ": v=" << v << " stamp=" << corners[k + 1];
            ++nChecked;
        }
    }
    EXPECT_GT(nChecked, 10) << "test requires real finite stamps";
    forEachSample(*profile, 2000, [&](double s) {
        EXPECT_LE(profile->velocityAt(s), 60.0 * (1.0 + 1e-6));
        EXPECT_FALSE(std::isnan(profile->timeAt(s)));
    });
}

TEST(ExactScalarToppra, H2_CurvatureSignChangeInvariantsHold) {
    // S-shaped path: two arcs of opposite sign. No closed form, but the
    // hard invariants must hold densely: envelope, boundary velocities,
    // monotone time, finite values.
    MotionSegmentList segments;
    segments.append(MotionSegment::arcCCW(
        Vec<2, double>{0.0, 0.0}, Vec<2, double>{10.0, 10.0},
        Vec<2, double>{5.0, 0.0}, 100.0));
    segments.append(MotionSegment::arcCW(
        Vec<2, double>{10.0, 10.0}, Vec<2, double>{20.0, 0.0},
        Vec<2, double>{15.0, 10.0}, 100.0));
    PathBuilderAdapter<2, double> builder;
    tether::motion::BlendSpec spec;
    spec.mode = tether::motion::PathMode::ExactPath;
    spec.tolerance = 0.0;
    auto result = builder.build(segments, spec);
    ASSERT_TRUE(result.success);
    BasicTOPPRA<2, double> profiler(baseLimits());
    auto profile = profiler.computeProfile(result.path, 80.0, 0.0, 0.0, 300);
    ASSERT_TRUE(profile);
    double prevT = -1e-12;
    bool finite = true;
    forEachSample(*profile, 2000, [&](double s) {
        const double v = profile->velocityAt(s);
        const double t = profile->timeAt(s);
        if (std::isnan(v) || std::isnan(t)) finite = false;
        EXPECT_LE(v, 80.0 * (1.0 + 1e-6)) << "feed cap violated at s=" << s;
        EXPECT_GE(t, prevT - 1e-9) << "time not monotone at s=" << s;
        prevT = t;
    });
    EXPECT_TRUE(finite);
    EXPECT_NEAR(profile->velocityAt(0.0), 0.0, 1e-6);
    EXPECT_NEAR(profile->velocityAt(profile->totalLength()), 0.0, 1e-6);
}

TEST(ExactScalarToppra, H3_DifferentialAgainstDenseGridReference) {
    // Differential invariant: the exact solution (with switch-point
    // insertion) must never be SLOWER than any feasible discrete
    // reference on the same constraints — here a dense uniform-grid
    // scalar_topp solve serves as the reference feasible solution.
    // Random piecewise lines with random stamps.
    std::mt19937 rng(42);
    std::uniform_real_distribution<double> lenDist(2.0, 15.0);
    std::uniform_real_distribution<double> stampDist(8.0, 35.0);
    for (int trial = 0; trial < 8; ++trial) {
        std::vector<double> bp;
        double acc = 0.0;
        const int nPieces = 3 + (trial % 3);
        for (int k = 0; k < nPieces; ++k) {
            acc += lenDist(rng);
            bp.push_back(acc);
        }
        auto path = makePiecewiseLine(bp);
        std::vector<double> feeds(nPieces,
                                  std::numeric_limits<double>::infinity());
        for (int k = 0; k < nPieces; ++k) feeds[k] = stampDist(rng);
        path.setSegmentVelocityLimits(feeds);

        BasicTOPPRA<2, double> profiler(baseLimits());
        auto profile = profiler.computeProfile(path, 50.0, 0.0, 0.0, 300);
        ASSERT_TRUE(profile) << "trial " << trial;

        // Independent reference: dense-grid scalar_topp solve. The grid
        // is aligned EXACTLY with the feed-step breakpoints (plus dense
        // refinement) — a uniform grid would round the step positions
        // and let the reference cheat into the constrained piece.
        const double L = bp.back();
        std::vector<double> refPos;
        for (int i = 0; i <= 2000; ++i) refPos.push_back(L * i / 2000.0);
        refPos.insert(refPos.end(), bp.begin(), bp.end());
        refPos.push_back(0.0);
        refPos.push_back(L);
        std::sort(refPos.begin(), refPos.end());
        refPos.erase(std::unique(refPos.begin(), refPos.end(),
                                 [](double a, double b) {
                                     return b - a < 1e-12;
                                 }),
                     refPos.end());
        std::vector<scalar_topp::Node> nodes;
        for (double s : refPos) {
            scalar_topp::Node nd;
            nd.s = s;
            double cap = 50.0;
            // per-segment feeds: piece k spans (bp[k-1], bp[k]] — at an
            // exact breakpoint the FASTER adjacent piece governs (the
            // step constrains the interior, not the point).
            double sprev = 0.0;
            for (int k = 0; k < nPieces; ++k) {
                const double send = bp[k];
                if (s < send - 1e-12 ||
                    (s <= send + 1e-12 && k == nPieces - 1)) {
                    cap = std::min(cap, feeds[k]);
                    break;
                }
                if (s <= send + 1e-12) {
                    // exactly at interior breakpoint: min of neighbors
                    cap = std::min({cap, feeds[k], feeds[k + 1]});
                    break;
                }
                sprev = send;
            }
            (void)sprev;
            nd.xMax = cap * cap;
            nd.constraints.push_back({1.0, 0.0, -100.0});
            nd.constraints.push_back({-1.0, 0.0, -100.0});
            nodes.push_back(nd);
        }
        auto ref = scalar_topp::solve(nodes, 0.0, 0.0);
        ASSERT_TRUE(ref.feasible) << "trial " << trial;
        double refT = 0.0;
        for (const auto& sg : ref.segments) {
            const double v0 = std::sqrt(std::max(0.0, sg.x0));
            const double v1 = std::sqrt(std::max(0.0, sg.x1));
            const double ds = sg.s1 - sg.s0;
            if (v0 + v1 > 1e-12) refT += 2.0 * ds / (v0 + v1);
        }
        EXPECT_LE(profile->totalTime(), refT * (1.0 + 1e-6))
            << "trial " << trial << ": exact solution slower than a "
               "feasible discrete reference — optimality broken";
    }
}
