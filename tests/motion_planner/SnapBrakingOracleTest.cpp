/**
 * @file SnapBrakingOracleTest.cpp
 * @brief Exactness contract tests for the snap-space braking oracle
 *        (Stage-2 emission rewrite foundation).
 *
 * The oracle is the feasibility primitive of the rewrite: every claim
 * the emission layer makes about downstream velocity constraints
 * reduces to the exact maximum-braking extremal. The tests pin:
 *  - terminal exactness (v = 0 exactly at stopDistance)
 *  - independent numerical re-integration of the phase sequence
 *  - constraint feasibility of the extremal itself (|a| ≤ amax,
 *    |j| ≤ jmax at every point — the legacy computation violates this)
 *  - hot-entry shedding physics (positive jerk entry lengthens the
 *    stop, never shortens it)
 *  - truncations (v hits zero inside early phases)
 */

#include <gtest/gtest.h>
#include <tether/motion_planner/analytical/SnapBrakingOracle.hpp>

#include <cmath>
#include <random>
#include <vector>

using namespace MotionPlanner::analytical;

namespace {

constexpr double kAm = 400.0;
constexpr double kJm = 4000.0;
constexpr double kSm = 40000.0;

SnapBrakingOracle oracle() { return SnapBrakingOracle(kAm, kJm, kSm); }

// Independent numerical integration of the phase sequence at fixed
// small dt — deliberately NOT the closed form. Returns the state at
// the end plus the max constraint violations encountered.
struct NumIntResult {
    double v = 0.0, a = 0.0, j = 0.0, s = 0.0, t = 0.0;
    double maxAbsA = 0.0, maxAbsJ = 0.0;
    double minV = 0.0;
};
NumIntResult reintegrate(const BrakeExtremal& ex, double v0, double a0,
                         double j0, double dt = 1e-6) {
    NumIntResult r;
    r.v = v0; r.a = a0; r.j = j0;
    r.maxAbsA = std::abs(a0);
    r.maxAbsJ = std::abs(j0);
    for (const auto& ph : ex.phases) {
        const double sigma = ph.singular ? 0.0 : ph.sigma;
        double remain = ph.duration;
        while (remain > 1e-15) {
            const double h = std::min(dt, remain);
            // Semi-implicit Euler at fine dt — error O(dt²)-ish over
            // the short phases; good enough for 1e-3-relative checks,
            // and completely independent of the closed-form algebra.
            r.s += r.v * h;
            r.v += r.a * h;
            r.a += r.j * h;
            r.j += sigma * h;
            r.t += h;
            remain -= h;
            r.maxAbsA = std::max(r.maxAbsA, std::abs(r.a));
            r.maxAbsJ = std::max(r.maxAbsJ, std::abs(r.j));
            r.minV = std::min(r.minV, r.v);
        }
    }
    return r;
}

// Closed-form state at time t into the extremal (exact propagation
// through the phase structure).
void stateAtTime(const BrakeExtremal& ex, double v0, double a0, double j0,
                 double t, double& v, double& a, double& j, double& s) {
    v = v0; a = a0; j = j0; s = 0.0;
    double remain = t;
    for (const auto& ph : ex.phases) {
        const double tau = std::min(remain, ph.duration);
        if (tau <= 0.0) break;
        if (ph.singular) {
            s += SnapBrakingOracle::dsSing(v, a, j, tau);
            SnapBrakingOracle::propSing(v, a, j, tau);
        } else {
            s += SnapBrakingOracle::dsSnap(v, a, j, ph.sigma, tau);
            SnapBrakingOracle::propSnap(v, a, j, ph.sigma, tau);
        }
        remain -= tau;
        if (remain <= 0.0) break;
    }
}

} // namespace

TEST(SnapBrakingOracle, ColdStopReplicatesClassicPhases) {
    // Cold entry (a = j = 0): must produce the textbook structure —
    // snap down, (optional hold), snap up, plateau — and v = 0 exactly.
    auto ex = oracle().maxBrake(80.0, 0.0, 0.0);
    ASSERT_TRUE(ex.valid);
    ASSERT_FALSE(ex.phases.empty());
    // Terminal velocity exactly zero by construction of the plateau.
    double v = 80.0, a = 0.0, j = 0.0, s = 0.0;
    for (const auto& ph : ex.phases) {
        if (ph.singular) {
            s += SnapBrakingOracle::dsSing(v, a, j, ph.duration);
            SnapBrakingOracle::propSing(v, a, j, ph.duration);
        } else {
            s += SnapBrakingOracle::dsSnap(v, a, j, ph.sigma, ph.duration);
            SnapBrakingOracle::propSnap(v, a, j, ph.sigma, ph.duration);
        }
    }
    EXPECT_NEAR(v, 0.0, 1e-9) << "extremal must end at exact rest";
    EXPECT_NEAR(s, ex.stopDistance, 1e-9 * (1.0 + s))
        << "phase distances must sum to the reported stop distance";
}

TEST(SnapBrakingOracle, IndependentReintegrationMatchesClosedForm) {
    // The phase sequence re-integrated numerically must reproduce the
    // closed-form terminal state — this catches algebra slips in the
    // propagation constants that self-consistent closed forms cannot.
    const double cases[][3] = {
        {80.0, 0.0, 0.0},
        {50.0, 100.0, 500.0},     // hot accelerating entry
        {30.0, -50.0, -800.0},    // already braking
        {5.0, 200.0, 2000.0},     // low speed, heavy positive hotness
    };
    for (const auto& c : cases) {
        auto ex = oracle().maxBrake(c[0], c[1], c[2]);
        ASSERT_TRUE(ex.valid);
        auto num = reintegrate(ex, c[0], c[1], c[2]);
        EXPECT_NEAR(num.v, 0.0, 1e-2)
            << "reintegrated terminal velocity not zero for "
            << c[0] << "," << c[1] << "," << c[2];
        EXPECT_NEAR(num.s, ex.stopDistance, 1e-2 * (1.0 + ex.stopDistance))
            << "reintegrated distance mismatch for "
            << c[0] << "," << c[1] << "," << c[2];
    }
}

TEST(SnapBrakingOracle, ExtremalNeverViolatesStateConstraints) {
    // The braking extremal is itself a trajectory — it must respect
    // |a| ≤ amax and |j| ≤ jmax at every interior point. The legacy
    // sStopFromState violates this structurally (holds j = −jmax while
    // driving a into −amax, an infeasible continuation).
    std::mt19937_64 rng(12345);
    std::uniform_real_distribution<double> vd(1.0, 100.0);
    std::uniform_real_distribution<double> ad(-kAm, kAm);
    std::uniform_real_distribution<double> jd(-kJm, kJm);
    int sampled = 0;
    for (int trial = 0; trial < 200;) {
        const double v0 = vd(rng), a0 = ad(rng), j0 = jd(rng);
        // Only viable states admit any feasible continuation — states
        // outside the viability kernel are physically unreachable
        // without an earlier violation and are the emission layer's
        // infeasibility signal, not the oracle's job to fix.
        if (!SnapBrakingOracle::viableState(a0, j0, kAm, kJm, kSm))
            continue;
        ++trial;
        ++sampled;
        auto ex = oracle().maxBrake(v0, a0, j0);
        ASSERT_TRUE(ex.valid);
        EXPECT_TRUE(ex.viableEntry);
        // Dense sampling of the closed-form trajectory.
        for (int k = 0; k <= 200; ++k) {
            const double t = ex.stopTime * k / 200.0;
            double v, a, j, s;
            stateAtTime(ex, v0, a0, j0, t, v, a, j, s);
            EXPECT_LE(std::abs(a), kAm * (1.0 + 1e-9) + 1e-6)
                << "accel violation at t=" << t << " trial " << trial
                << " state " << v0 << "," << a0 << "," << j0;
            EXPECT_LE(std::abs(j), kJm * (1.0 + 1e-9) + 1e-6)
                << "jerk violation at t=" << t << " trial " << trial;
            EXPECT_GE(v, -1e-9)
                << "velocity went negative before the stop";
        }
    }
}

TEST(SnapBrakingOracle, PositiveHotnessLengthensNeverShortens) {
    // Shedding physics: entering with positive jerk or acceleration
    // must lengthen (never shorten) the stop relative to cold — the
    // velocity keeps rising while the hotness bleeds off.
    const double cold = oracle().stopDistance(60.0, 0.0, 0.0);
    const double hotA = oracle().stopDistance(60.0, 150.0, 0.0);
    const double hotJ = oracle().stopDistance(60.0, 0.0, 1500.0);
    const double hotAJ = oracle().stopDistance(60.0, 150.0, 1500.0);
    EXPECT_GT(hotA, cold);
    EXPECT_GT(hotJ, cold);
    EXPECT_GT(hotAJ, hotA);
    EXPECT_GT(hotAJ, hotJ);
    // Negative hotness (already braking) shortens — direction sanity.
    const double braking = oracle().stopDistance(60.0, -150.0, 0.0);
    EXPECT_LT(braking, cold);
}

TEST(SnapBrakingOracle, TruncationInsideFirstSnapPhase) {
    // Low velocity with hot entry: v can hit zero while still in the
    // first snap phase. The reported distance must be the truncated
    // one — the legacy implementation returned the full-phase distance.
    const double v0 = 8.0, a0 = -300.0, j0 = -3000.0;
    auto ex = oracle().maxBrake(v0, a0, j0);
    ASSERT_TRUE(ex.valid);
    // Verify by re-integration: distance to v=0 must match.
    auto num = reintegrate(ex, v0, a0, j0, 1e-7);
    EXPECT_NEAR(num.s, ex.stopDistance, 1e-2 * (1.0 + ex.stopDistance));
    // And the extremal must contain exactly one truncated phase here
    // (or at least end before any plateau phase structure completes).
    double v = v0, a = a0, j = j0, s = 0.0;
    for (const auto& ph : ex.phases) {
        if (ph.singular) {
            s += SnapBrakingOracle::dsSing(v, a, j, ph.duration);
            SnapBrakingOracle::propSing(v, a, j, ph.duration);
        } else {
            s += SnapBrakingOracle::dsSnap(v, a, j, ph.sigma, ph.duration);
            SnapBrakingOracle::propSnap(v, a, j, ph.sigma, ph.duration);
        }
    }
    EXPECT_NEAR(v, 0.0, 1e-6);
}

TEST(SnapBrakingOracle, KlinssenRegressionPieceTenShape) {
    // Regression shape of the original kissen failure: dense braking
    // from moderate speed with hot positive entry. The oracle must
    // report a LONGER stop than the cold model would — the difference
    // is exactly the feasibility gap that broke the legacy sweep.
    const double coldStop = oracle().stopDistance(26.0, 0.0, 0.0);
    const double hotStop = oracle().stopDistance(26.0, 180.0, 1200.0);
    EXPECT_GT(hotStop, coldStop * 1.05)
        << "hot entry must price the shedding distance — "
           "cold underestimation is the structural bug";
}

TEST(SnapBrakingOracle, ZeroVelocityEdgeCases) {
    auto ex = oracle().maxBrake(0.0, 100.0, 1000.0);
    EXPECT_TRUE(ex.valid);
    EXPECT_DOUBLE_EQ(ex.stopDistance, 0.0);
    EXPECT_TRUE(ex.phases.empty());
}

TEST(SnapBrakingOracle, NonviableStatesAreFlagged) {
    // (a, j) states beyond the switching curves are nonviable — the
    // oracle must flag them so the emission layer treats the state as
    // infeasible instead of emitting a violating trajectory.
    // Case: a near −amax with deeply negative jerk — the unavoidable
    // trough crosses −amax no matter the control.
    EXPECT_FALSE(SnapBrakingOracle::viableState(-390.0, -2777.0,
                                                kAm, kJm, kSm));
    // Case: positive a rising into the bound with positive jerk.
    EXPECT_FALSE(SnapBrakingOracle::viableState(315.0, 2852.0,
                                                kAm, kJm, kSm));
    // Boundary itself is viable.
    EXPECT_TRUE(SnapBrakingOracle::viableState(0.0, 0.0, kAm, kJm, kSm));
    EXPECT_TRUE(SnapBrakingOracle::viableState(
        kAm - kJm * kJm / (2.0 * kSm), kJm, kAm, kJm, kSm));
    auto ex = oracle().maxBrake(20.0, -390.0, -2777.0);
    EXPECT_TRUE(ex.valid);
    EXPECT_FALSE(ex.viableEntry)
        << "nonviable entry must surface in the extremal result";
}

TEST(SnapBrakingOracle, JerkConstraintRespectedOnDeepExcursions) {
    // Entries forcing deep jerk excursions: the extremal must cap at
    // −jmax with a hold phase rather than overshooting the jerk bound.
    const double v0 = 90.0, a0 = 240.0, j0 = 3500.0;  // 240+153 < 400 viable
    auto ex = oracle().maxBrake(v0, a0, j0);
    ASSERT_TRUE(ex.valid);
    for (int k = 0; k <= 400; ++k) {
        const double t = ex.stopTime * k / 400.0;
        double v, a, j, s;
        stateAtTime(ex, v0, a0, j0, t, v, a, j, s);
        EXPECT_LE(std::abs(j), kJm * (1.0 + 1e-9) + 1e-6)
            << "jerk bound violated at t=" << t;
        EXPECT_LE(std::abs(a), kAm * (1.0 + 1e-9) + 1e-6)
            << "accel bound violated at t=" << t;
    }
}


TEST(SnapBrakingOracle, BrakeStateAtDistanceMatchesFineReintegration) {
    // Distance-indexed queries are the exact feasibility primitive for a
    // downstream cap. Reintegrate the extremal at small dt and compare the
    // velocity when the trajectory has covered half its stopping distance.
    const double v0 = 42.0, a0 = 80.0, j0 = 900.0;
    auto o = oracle();
    auto ex = o.maxBrake(v0, a0, j0);
    const double xq = 0.5 * ex.stopDistance;
    auto exact = o.brakeStateAtDistance(v0, a0, j0, xq);

    // Independent fixed-step integration until the covered distance xq.
    double v = v0, a = a0, j = j0, s = 0.0;
    const double dt = 2e-6;
    for (const auto& ph : ex.phases) {
        double remain = ph.duration;
        const double sigma = ph.singular ? 0.0 : ph.sigma;
        while (remain > 1e-15 && s < xq) {
            const double h = std::min(dt, remain);
            s += v * h;
            v += a * h;
            a += j * h;
            j += sigma * h;
            remain -= h;
        }
        if (s >= xq) break;
    }
    ASSERT_FALSE(exact.stopped);
    EXPECT_NEAR(exact.distance, xq, 1e-8 * (1.0 + xq));
    EXPECT_NEAR(exact.v, v, 2e-3 * (1.0 + v));
    EXPECT_NEAR(exact.a, a, 2e-2 * (1.0 + std::abs(a)));
}

TEST(SnapBrakingOracle, ReverseColdBoundarySmallDistancesMatchOracle) {
    // Time-reversal consistency in the spin-up regime: the hot state x mm
    // upstream of the cold terminal boundary, followed forward under the
    // maximum-braking extremal, passes through (vTerminal,0,0) after
    // exactly x mm. This is the exact hot boundary the legacy cold sweep
    // could not represent.
    auto o = oracle();
    constexpr double vT = 10.0;
    for (double x : {0.05, 0.1, 0.2, 0.5, 1.0}) {
        auto rb = o.reverseColdBoundaryState(vT, x);
        ASSERT_TRUE(rb.viable) << "reverse boundary state nonviable at x=" << x;
        auto q = o.brakeStateAtDistance(rb.v, rb.a, rb.j, x);
        EXPECT_NEAR(q.v, vT, 1e-8 * (1.0 + vT)) << "x=" << x;
        EXPECT_NEAR(q.a, 0.0, 1e-6) << "x=" << x;
        EXPECT_NEAR(q.j, 0.0, 1e-5) << "x=" << x;
    }
}

TEST(SnapBrakingOracle, ReverseColdBoundaryRemainsViableAndBounded) {
    auto o = oracle();
    for (double x : {0.01, 0.1, 0.5, 1.0, 2.0, 5.0, 20.0, 100.0}) {
        auto rb = o.reverseColdBoundaryState(8.0, x);
        EXPECT_TRUE(rb.viable) << "x=" << x;
        EXPECT_LE(std::abs(rb.a), kAm * (1.0 + 1e-10) + 1e-8) << "x=" << x;
        EXPECT_LE(std::abs(rb.j), kJm * (1.0 + 1e-10) + 1e-8) << "x=" << x;
        EXPECT_GE(rb.v, 8.0) << "reverse extremal velocity must grow upstream";
    }
}

TEST(SnapBrakingOracle, ReverseColdBoundaryDeepPlateauHasExactAccelSlope) {
    // Deep upstream the reverse extremal is on the +amax plateau: velocity
    // squared grows exactly with 2·amax·x (the higher-order transient only
    // contributes a constant offset). This pins the long-distance asymptotic
    // without sampling.
    auto o = oracle();
    auto r1 = o.reverseColdBoundaryState(8.0, 20.0);
    auto r2 = o.reverseColdBoundaryState(8.0, 35.0);
    ASSERT_NEAR(r1.a, -kAm, 1e-7);
    ASSERT_NEAR(r1.j, 0.0, 1e-7);
    ASSERT_NEAR(r2.a, -kAm, 1e-7);
    ASSERT_NEAR(r2.j, 0.0, 1e-7);
    const double lhs = r2.v * r2.v - r1.v * r1.v;
    const double rhs = 2.0 * kAm * 15.0;
    EXPECT_NEAR(lhs, rhs, 1e-6 * (1.0 + rhs));
}

TEST(SnapBrakingOracle, BrakeStateAtDistanceStopsBeforeHorizon) {
    auto o = oracle();
    auto ex = o.maxBrake(12.0, 20.0, 300.0);
    auto q = o.brakeStateAtDistance(12.0, 20.0, 300.0,
                                    ex.stopDistance + 10.0);
    EXPECT_TRUE(q.stopped);
    EXPECT_DOUBLE_EQ(q.v, 0.0);
    EXPECT_NEAR(q.distance, ex.stopDistance, 1e-12 * (1.0 + ex.stopDistance));
}

TEST(SnapBrakingOracle, SharedExtremalDistanceQueriesMatchOneShot) {
    // The ceiling-contact check samples many distances along one unchanged
    // extremal through the shared-extremal overload. That fast path must be
    // a pure reuse optimization: every result identical to recomputing the
    // one-shot query independently.
    auto o = oracle();
    const double cases[][3] = {
        {42.0, 80.0, 900.0},
        {12.0, 20.0, 300.0},
        {80.0, 0.0, 0.0},
    };
    for (const auto& c : cases) {
        auto ex = o.maxBrake(c[0], c[1], c[2]);
        ASSERT_TRUE(ex.valid);
        for (const double f : {0.05, 0.3, 0.5, 0.87, 1.2}) {
            const double x = f * ex.stopDistance;
            const auto shared = o.brakeStateAtDistance(
                c[0], c[1], c[2], x, ex);
            const auto independent = o.brakeStateAtDistance(
                c[0], c[1], c[2], x);
            EXPECT_DOUBLE_EQ(shared.v, independent.v);
            EXPECT_DOUBLE_EQ(shared.a, independent.a);
            EXPECT_DOUBLE_EQ(shared.j, independent.j);
            EXPECT_DOUBLE_EQ(shared.distance, independent.distance);
            EXPECT_EQ(shared.stopped, independent.stopped);
            EXPECT_EQ(shared.viableEntry, independent.viableEntry);
        }
    }
}

TEST(SnapBrakingOracle, ReverseExtremalTracerMatchesOneShot) {
    // The incremental tracer must reproduce the one-shot
    // reverseColdBoundaryState exactly at arbitrary upstream distances:
    // same phase sequence, same closed forms, evaluated parametrically.
    auto o = oracle();
    SnapBrakingOracle::ReverseExtremalTracer tr(8.0, kAm, kJm, kSm);
    for (const double xTarget : {0.5, 2.0, 5.0, 12.0, 30.0, 80.0}) {
        auto rb = o.reverseColdBoundaryState(8.0, xTarget);
        // Find the reverse time covering xTarget by bisection on x(t).
        double lo = 0.0, hi = 1.0;
        double u, A, J, x;
        tr.eval(hi, u, A, J, x);
        while (x < xTarget) {
            hi *= 2.0;
            tr.eval(hi, u, A, J, x);
            ASSERT_LT(hi, 1e6);
        }
        for (int k = 0; k < 100; ++k) {
            const double mid = 0.5 * (lo + hi);
            tr.eval(mid, u, A, J, x);
            if (x < xTarget) lo = mid; else hi = mid;
        }
        const double tmid = 0.5 * (lo + hi);
        tr.eval(tmid, u, A, J, x);
        EXPECT_NEAR(u, rb.v, 1e-7 * (1.0 + rb.v)) << "x=" << xTarget;
        EXPECT_NEAR(-A, rb.a, 1e-7 * (1.0 + std::abs(rb.a)))
            << "x=" << xTarget;
        EXPECT_NEAR(J, rb.j, 1e-7 * (1.0 + std::abs(rb.j)))
            << "x=" << xTarget;
    }
}
