/**
 * @file CoupledFeedforwardConstraintTests.cpp
 * @brief Tests for feedforward-coupled (pressure-advance) constraints in
 *        velocity planning and the physical-demand certifier.
 *
 * The coupling model: an axis with coefficient c executes the physical
 * position p + c·v rather than the nominal p, so its physical demand is
 * v + c·a (velocity), a + c·j (acceleration), j + c·s (jerk). The
 * planner must constrain the PHYSICAL demand — not the nominal — to the
 * configured per-axis limits.
 */

#include <gtest/gtest.h>
#include <tether/motion_planner/MotionPlan.hpp>
#include <tether/motion_planner/PhysicalDemandCertifier.hpp>
#include <tether/motion_planner/FeedforwardLaw.hpp>
#include <cmath>

using namespace MotionPlanner;

namespace {

constexpr double kPA = 0.08;  // aggressive but realistic pressure advance [s]

KinematicLimits<4, double> baseLimits() {
    KinematicLimits<4, double> lim;
    for (int i = 0; i < 4; ++i) {
        lim.axis.maxVelocity[i] = 200.0;
        lim.axis.maxAcceleration[i] = 3000.0;
        lim.axis.maxJerk[i] = 15000.0;
    }
    lim.axis.jerkLimitEnabled = true;
    lim.path.maxPathVelocity = 200.0;
    lim.path.maxPathAcceleration = 3000.0;
    lim.path.maxPathJerk = 15000.0;
    lim.path.jerkLimitEnabled = true;
    return lim;
}

/** Fast straight extruding move: 100 mm in X, extrusion ratio ~0.1. */
MotionSegmentList extrudingLine() {
    MotionSegmentList segments;
    segments.append(MotionSegment::linear(
        {0, 0, 0, 0.0}, {100, 0.001, 0.001, 10.0}, 12000.0));
    return segments;
}

/** Limits as the machine physically executes them: PA always active. */
KinematicLimits<4, double> physicalReality(
    KinematicLimits<4, double> lim, double vmaxE, double amaxE) {
    lim.axis.maxVelocity[3] = vmaxE;
    lim.axis.maxAcceleration[3] = amaxE;
    lim.axis.velocityFeedforward[3] = kPA;
    lim.axis.feedforwardRequiresOtherAxes[3] = true;
    return lim;
}

} // namespace

/// Zero coupling must reproduce the classical uncoupled behavior exactly.
TEST(CoupledFeedforwardTest, ZeroCouplingIsClassical) {
    auto lim = baseLimits();
    MotionPlanBuilder<4, double> builder(lim);
    auto planRef = builder.build(extrudingLine(), 12000.0);

    // Explicitly zeroed coefficients (the default) — same object, but
    // exercises the hasFeedforwardCoupling() = false path.
    KinematicLimits<4, double> lim2 = baseLimits();
    lim2.axis.velocityFeedforward.fill(0.0);
    MotionPlanBuilder<4, double> builder2(lim2);
    auto planZero = builder2.build(extrudingLine(), 12000.0);

    EXPECT_DOUBLE_EQ(planRef.totalDuration(), planZero.totalDuration());
    EXPECT_FALSE(lim2.axis.hasFeedforwardCoupling());
}

/// With a tight extruder accel limit, the uncoupled plan physically
/// violates the limit while the coupled plan satisfies it — the central
/// soundness property of the feature.
TEST(CoupledFeedforwardTest, CoupledPlanStaysWithinPhysicalLimits) {
    const double amaxE = 90.0;
    const double vmaxE = 45.0;

    double violUncoupled = 0.0, violCoupled = 0.0;
    double utilCoupled = 0.0;
    for (bool coupled : {false, true}) {
        auto lim = baseLimits();
        lim.axis.maxVelocity[3] = vmaxE;
        lim.axis.maxAcceleration[3] = amaxE;
        if (coupled) {
            lim.axis.velocityFeedforward[3] = kPA;
            lim.axis.feedforwardRequiresOtherAxes[3] = true;
        }
        MotionPlanBuilder<4, double> builder(lim);
        auto plan = builder.build(extrudingLine(), 12000.0);
        ASSERT_GT(plan.totalDuration(), 0.1);

        // Certify against physical reality — PA is active on the machine
        // regardless of how the plan was computed.
        auto cert = certifyPhysicalDemand(
            plan, physicalReality(baseLimits(), vmaxE, amaxE), 2e-5);
        const auto& r = cert.axes[3];
        if (coupled) {
            violCoupled = r.peakPhysicalAcceleration;
            utilCoupled = r.accelerationUtilization;
        } else {
            violUncoupled = r.peakPhysicalAcceleration;
        }
    }

    // The uncoupled plan exceeds the physical accel limit — demonstrating
    // the unguarded amplification really bites with realistic numbers.
    EXPECT_GT(violUncoupled, amaxE);
    // The coupled plan respects it.
    EXPECT_LT(violCoupled, amaxE);
    // And the certificate agrees with the raw numbers.
    EXPECT_LT(utilCoupled, 1.0);
}

/// The certifier measures PA amplification on an uncoupled plan:
/// physical demand must exceed nominal demand.
TEST(CoupledFeedforwardTest, CertifierMeasuresAmplification) {
    auto lim = baseLimits();
    MotionPlanBuilder<4, double> builder(lim);
    auto plan = builder.build(extrudingLine(), 12000.0);

    auto cert = certifyPhysicalDemand(
        plan, physicalReality(baseLimits(), 200.0, 3000.0), 2e-5);
    const auto& r = cert.axes[3];

    EXPECT_TRUE(r.gateActive);
    EXPECT_GT(r.peakPhysicalVelocity, r.peakNominalVelocity * 1.02);
    EXPECT_GT(r.peakPhysicalAcceleration, r.peakNominalAcceleration * 1.05);
}

/// The other-axes gate: an extrusion-only move (retraction) must not be
/// coupling-constrained — coupling only applies when other axes move.
TEST(CoupledFeedforwardTest, GateExemptsExtrusionOnlyMotion) {
    auto lim = baseLimits();
    lim.axis.velocityFeedforward[3] = kPA;
    lim.axis.feedforwardRequiresOtherAxes[3] = true;
    // Very tight extruder limits: without the gate, coupling would make
    // the move nearly infeasible.
    lim.axis.maxVelocity[3] = 40.0;
    lim.axis.maxAcceleration[3] = 500.0;
    MotionPlanBuilder<4, double> builder(lim);

    MotionSegmentList segments;
    segments.append(MotionSegment::linear(
        {0, 0, 0, 0.0}, {0.0001, 0.0001, 0.0001, 5.0}, 3000.0));
    auto plan = builder.build(segments, 3000.0);
    ASSERT_GT(plan.totalDuration(), 0.01);

    // The retraction must run at reasonable speed — if the gate failed,
    // the coupling reserve would collapse the accel budget and stretch
    // the move multifold. Measure peak axis velocity: must reach a
    // substantial fraction of the 40 mm/s limit.
    double peakV = 0.0;
    for (double t = 0; t < plan.totalDuration(); t += 2e-5) {
        peakV = std::max(peakV,
                         std::fabs((double)plan.evaluateAt(t).velocity[3]));
    }
    EXPECT_GT(peakV, 10.0);
}

/// Uncoupled axes are unaffected by coupling on other axes.
TEST(CoupledFeedforwardTest, UncoupledAxesUnaffected) {
    auto lim = baseLimits();
    lim.axis.velocityFeedforward[3] = kPA;
    lim.axis.feedforwardRequiresOtherAxes[3] = true;
    lim.axis.maxAcceleration[3] = 90.0;
    MotionPlanBuilder<4, double> builder(lim);
    auto plan = builder.build(extrudingLine(), 12000.0);

    // X axis demand peaks must remain at full machine performance scale —
    // only the extruder axis tightens. Measure peak X velocity: should
    // still be well above half the machine velocity limit.
    double peakX = 0.0;
    for (double t = 0; t < plan.totalDuration(); t += 2e-5) {
        peakX = std::max(peakX,
                         std::fabs((double)plan.evaluateAt(t).velocity[0]));
    }
    EXPECT_GT(peakX, 60.0);
}

/// Coupling on a non-extruder axis (arbitrary-axis generality): the same
/// amplification machinery applies to any axis index.
TEST(CoupledFeedforwardTest, ArbitraryAxisCoupling) {
    auto lim = baseLimits();
    lim.axis.maxVelocity[2] = 20.0;
    MotionSegmentList segments;
    segments.append(MotionSegment::linear(
        {0, 0, 0, 0.0}, {50, 0.001, 5.0, 0.0}, 12000.0));

    MotionPlanBuilder<4, double> builderPlain(lim);
    auto planPlain = builderPlain.build(segments, 12000.0);
    auto certPlain = certifyPhysicalDemand(planPlain, lim, 2e-5);

    auto limCoupled = lim;
    limCoupled.axis.velocityFeedforward[2] = 0.1;  // hypothetical Z coupling
    auto certCoupled = certifyPhysicalDemand(planPlain, limCoupled, 2e-5);

    // Same plan, but the certifier with coupling configured must show
    // amplified physical demand on the Z axis.
    EXPECT_GT(certCoupled.axes[2].peakPhysicalVelocity,
              certPlain.axes[2].peakPhysicalVelocity + 1.0);
}

/// Dim=5 instantiation: multiple coupled axes coexist (two extruders).
TEST(CoupledFeedforwardTest, Dim5MultiExtruderCompiles) {
    KinematicLimits<5, double> lim;
    for (int i = 0; i < 5; ++i) {
        lim.axis.maxVelocity[i] = 200.0;
        lim.axis.maxAcceleration[i] = 3000.0;
        lim.axis.maxJerk[i] = 15000.0;
    }
    lim.axis.velocityFeedforward[3] = 0.08;
    lim.axis.velocityFeedforward[4] = 0.05;
    lim.axis.feedforwardRequiresOtherAxes[3] = true;
    lim.axis.feedforwardRequiresOtherAxes[4] = true;
    EXPECT_TRUE(lim.axis.hasFeedforwardCoupling());
    EXPECT_DOUBLE_EQ(lim.axis.velocityFeedforward[3], 0.08);
    EXPECT_DOUBLE_EQ(lim.axis.velocityFeedforward[4], 0.05);
}

/// Certificate structure sanity: utilization ratios and verdicts.
TEST(CoupledFeedforwardTest, CertificateStructure) {
    auto lim = baseLimits();
    MotionPlanBuilder<4, double> builder(lim);
    auto plan = builder.build(extrudingLine(), 12000.0);
    auto cert = certifyPhysicalDemand(
        plan, physicalReality(baseLimits(), 200.0, 3000.0), 1e-4);

    EXPECT_TRUE(cert.allWithinLimits);
    EXPECT_GT(cert.sampleCount, 100u);
    EXPECT_DOUBLE_EQ(cert.axes[3].coupling, kPA);
    // Cartesian axes report zero coupling.
    EXPECT_DOUBLE_EQ(cert.axes[0].coupling, 0.0);
    for (const auto& ax : cert.axes) {
        EXPECT_GE(ax.velocityUtilization, 0.0);
        EXPECT_LE(ax.velocityUtilization, 1.0);
    }
}

/// Curved-geometry coupling: on a curved path, a coupled axis that
/// itself curves (here X on a quarter-circle arc) exercises the full
/// physical-accel algebra — the effective accel coefficient becomes
/// T + 3c·κ·v rather than the bare tangent, and the constant term
/// κv² + c·jounce·v³ mixes geometry orders.
///
/// Two subtle physics facts surface here:
///  - on any path where extrusion is proportional to arc length, the E
///    axis itself has κ_E = jounce_E = 0 — curved-path coupling terms
///    only bite when the coupled axis participates in the curvature
///    (auxiliary axes, or the Cartesian axes themselves);
///  - through curvature, the coupling derivative can partially CANCEL
///    the nominal centripetal demand (jounce and curvature components
///    carry opposite signs along this arc), so a coupled plan can be
///    legitimately faster than the uncoupled one — the constraint is on
///    the physical demand, and the physical demand is genuinely lower.
///    Hence this test does NOT compare peak demands across the two
///    plans; it pins the soundness invariant: the coupled plan's
///    certified physical demand stays within the axis limit, and the
///    plan does not collapse toward infeasibility.
TEST(CoupledFeedforwardTest, CurvedPathCouplingStaysWithinLimits) {
    MotionSegmentList segments;
    // Quarter circle radius 20mm in XY, X curving throughout.
    segments.append(MotionSegment::arcCCW(
        Vec<4>{20.0, 0.0, 0.0, 0.0}, Vec<4>{0.0, 20.0, 0.001, 0.0},
        Vec<4>{0.0, 0.0, 0.0, 0.0}, 12000.0));

    const double amaxX = 1500.0;
    auto lim = baseLimits();
    lim.axis.maxAcceleration[0] = amaxX;
    lim.axis.maxAcceleration[1] = amaxX;
    lim.axis.velocityFeedforward[0] = kPA;
    MotionPlanBuilder<4, double> builder(lim);
    auto plan = builder.build(segments, 12000.0);

    // No infeasibility collapse: the arc must complete in a handful of
    // seconds, not crawl at degenerate bounds.
    ASSERT_GT(plan.totalDuration(), 0.2);
    EXPECT_LT(plan.totalDuration(), 15.0);

    // Soundness: the certified physical demand respects the axis limit.
    auto cert = certifyPhysicalDemand(plan, lim, 5e-4);
    EXPECT_LT(cert.axes[0].peakPhysicalAcceleration, amaxX);
    EXPECT_LT(cert.axes[0].accelerationUtilization, 1.0);
    EXPECT_TRUE(cert.allWithinLimits);
}

// ---------------------------------------------------------------------------
// Nonlinear feedforward laws (power-law, splined Cross-WLF inversion)
// ---------------------------------------------------------------------------

namespace {

/** Tight extruder limits that make the amplification bite. */
constexpr double kTightAmaxE = 90.0;
constexpr double kTightVmaxE = 45.0;

/** The probe-verified power-law configuration: K_base = 0.02,
 *  filament area 2.405 mm² (1.75 mm diameter), clamp 0.5 mm. */
std::shared_ptr<PowerLawFeedforward> probePowerLaw(double n) {
    return std::make_shared<PowerLawFeedforward>(0.02, n, 2.405, 0.5);
}

template <typename LawFactory>
void expectCoupledCompliesUncoupledViolates(LawFactory makeLaw,
                                            const char* /*label*/,
                                            double amaxE = kTightAmaxE,
                                            double vmaxE = kTightVmaxE) {
    double violUncoupled = 0.0, peakCoupled = 0.0, utilCoupled = 0.0;
    for (bool coupled : {false, true}) {
        auto lim = baseLimits();
        lim.axis.maxVelocity[3] = vmaxE;
        lim.axis.maxAcceleration[3] = amaxE;
        if (coupled) {
            lim.axis.feedforwardLaws[3] = makeLaw();
            lim.axis.feedforwardRequiresOtherAxes[3] = true;
        }
        MotionPlanBuilder<4, double> builder(lim);
        auto plan = builder.build(extrudingLine(), 12000.0);
        ASSERT_GT(plan.totalDuration(), 0.1);

        // Certify against physical reality: the nonlinear compensation
        // is active on the machine regardless of how the plan was made.
        auto limReality = baseLimits();
        limReality.axis.maxVelocity[3] = vmaxE;
        limReality.axis.maxAcceleration[3] = amaxE;
        limReality.axis.feedforwardLaws[3] = makeLaw();
        limReality.axis.feedforwardRequiresOtherAxes[3] = true;
        auto cert = certifyPhysicalDemand(plan, limReality, 2e-5);
        const auto& r = cert.axes[3];
        if (coupled) {
            peakCoupled = r.peakPhysicalAcceleration;
            utilCoupled = r.accelerationUtilization;
            EXPECT_FALSE(r.accelerationExceeded);
        } else {
            violUncoupled = r.peakPhysicalAcceleration;
        }
    }
    EXPECT_GT(violUncoupled, amaxE);
    EXPECT_LT(peakCoupled, amaxE);
    EXPECT_LT(utilCoupled, 1.0);
}

} // namespace

/// Power-law, super-linear regime (n = 1.4): the uncoupled plan violates
/// the extruder accel limit by more than 2x; the coupled plan certifies
/// within limits. (Probe-verified numbers: 195.6 vs 53.2 of 90 mm/s².)
TEST(CoupledFeedforwardTest, PowerLawSuperlinearCouplingStaysWithinLimits) {
    expectCoupledCompliesUncoupledViolates(
        [] { return probePowerLaw(1.4); }, "n=1.4");
}

/// Power-law, shear-thinning regime (n = 0.5): the raw derivative is
/// singular at zero flow — the law's low-end linearization (the physical
/// zero-shear Newtonian continuation) must keep the planner stable, and
/// the coupled plan must certify within limits.
TEST(CoupledFeedforwardTest, PowerLawShearThinningCouplingStaysWithinLimits) {
    // Shear-thinning amplification is weaker in the operating range, so
    // the tightest limit that still leaves the coupled plan feasible is
    // used for discrimination (probe-verified: uncoupled violates
    // decisively, coupled certifies around half the budget).
    expectCoupledCompliesUncoupledViolates(
        [] { return probePowerLaw(0.5); }, "n=0.5", 45.0, 45.0);
}

/// Power-law law semantics: the low-end linearization keeps the gain
/// finite everywhere — including for shear-thinning indices where the
/// raw power derivative diverges at zero flow.
TEST(CoupledFeedforwardTest, PowerLawGainIsFiniteAtZero) {
    for (double n : {0.5, 1.0, 1.4}) {
        auto law = probePowerLaw(n);
        for (double v : {0.0, 1e-9, 1e-6, 1e-3}) {
            const auto e = law->evaluate(v);
            EXPECT_TRUE(std::isfinite(e.f1)) << "n=" << n << " v=" << v;
            EXPECT_TRUE(std::isfinite(e.f2)) << "n=" << n << " v=" << v;
            EXPECT_GE(e.f1, 0.0);
        }
    }
}

/// Power-law law semantics: beyond the compensation clamp the offset is
/// constant, so ALL derivatives must vanish exactly — the application
/// applies a flat offset there and the law must reproduce that, or the
/// quadratic demand term h·a² would phantom-amplify.
TEST(CoupledFeedforwardTest, PowerLawClampKillsDerivatives) {
    auto law = probePowerLaw(1.4);
    // Clamp is 0.5 mm; the unclamped offset reaches it at a finite
    // velocity. Probe a range far beyond.
    double vClamp = 0.0;
    for (double v = 0.01; v < 100.0; v += 0.01) {
        if (law->evaluate(v).f0 >= 0.5 - 1e-12) { vClamp = v; break; }
    }
    ASSERT_GT(vClamp, 0.0) << "clamp never engaged — test setup broken";
    for (double v = vClamp + 0.5; v < vClamp + 30.0; v += 0.5) {
        const auto e = law->evaluate(v);
        EXPECT_DOUBLE_EQ(e.f1, 0.0) << "v=" << v;
        EXPECT_DOUBLE_EQ(e.f2, 0.0) << "v=" << v;
        EXPECT_DOUBLE_EQ(e.f0, 0.5) << "v=" << v;
    }
}

/// Splined-law coupling (the Cross-WLF mechanism): a spline fitted to a
/// smooth monotonically-increasing concave response with a clamp-truncated
/// grid — the same construction buildFeedforwardLaw uses. The uncoupled
/// plan violates; the coupled plan certifies within limits. This pins
/// the worst-case-|h| adversarial treatment: the spline's curvature
/// concentrates near the knee, and instantaneous-evaluation coverage
/// provably missed it (regression: violation persisted at 1.82x before
/// the worst-case quadratic coefficient was introduced).
TEST(CoupledFeedforwardTest, SplineLawCouplingStaysWithinLimits) {
    auto makeLaw = []() -> std::shared_ptr<SplineFeedforwardLaw> {
        // Concave saturating response mimicking the Cross-WLF pressure
        // inversion at realistic gain: offset ~ 0.5·(1 - exp(-v/3)) mm,
        // truncated at the exact clamp entry (v ≈ 3·ln2·... here the
        // clamp 0.5 is the asymptote, so truncate where it reaches
        // 0.5·(1-eps) is not meaningful — instead use a finite clamp
        // like production: scale so the clamp engages at v ≈ 5).
        std::vector<double> xs, ys;
        for (int i = 0; i <= 40; ++i) {
            const double v = i * 0.25;  // 0..10 mm/s filament speed
            xs.push_back(v);
            ys.push_back(std::min(0.5, 0.62 * (1.0 - std::exp(-v / 3.0))));
        }
        // Truncate at exact clamp entry like the production factory.
        for (size_t i = 1; i < ys.size(); ++i) {
            if (ys[i] >= 0.5 - 1e-15) {
                const double w = (0.5 - ys[i - 1]) / (ys[i] - ys[i - 1]);
                const double vEntry = xs[i - 1] + w * (xs[i] - xs[i - 1]);
                xs.resize(i);
                ys.resize(i);
                xs.push_back(vEntry);
                ys.push_back(0.5);
                break;
            }
        }
        return std::make_shared<SplineFeedforwardLaw>(std::move(xs),
                                                      std::move(ys));
    };
    // The spline response must actually produce a violation when
    // uncoupled — validate the gain scale is in the discriminating
    // regime before running the full comparison.
    auto probe = makeLaw();
    ASSERT_GT(probe->evaluate(2.0).f1, 0.05)
        << "spline gain too low to discriminate — fix the test scale";
    expectCoupledCompliesUncoupledViolates(makeLaw, "spline");
}

/// Spline derivative exactness: the law's analytic derivatives must
/// match finite differences of the spline evaluation — the planner's
/// quadratic constraint algebra consumes f′ and f″ directly, so an
/// implementation error there silently mistranslates the demand chain.
TEST(CoupledFeedforwardTest, SplineDerivativesMatchFiniteDifference) {
    std::vector<double> xs, ys;
    for (int i = 0; i <= 30; ++i) {
        xs.push_back(i * 0.2);
        ys.push_back(0.4 * (1.0 - std::exp(-xs.back() / 2.5)));
    }
    SplineFeedforwardLaw law(xs, ys);
    const double h = 1e-5;
    for (double v = 0.35; v < 5.5; v += 0.13) {
        const auto e = law.evaluate(v);
        const double f1fd =
            (law.evaluate(v + h).f0 - law.evaluate(v - h).f0) / (2 * h);
        const double f2fd =
            (law.evaluate(v + h).f1 - law.evaluate(v - h).f1) / (2 * h);
        EXPECT_NEAR(e.f1, f1fd, 1e-4) << "f1 v=" << v;
        EXPECT_NEAR(e.f2, f2fd, 1e-2) << "f2 v=" << v;
    }
}

/// Worst-case coverage: evalAtMaxGain must never understate the gain the
/// pulse transits through — including the low-end linearization region
/// for shear-thinning laws where the maximum gain sits at v → 0. This
/// pins the regression where instantaneous evaluation at cruise velocity
/// saw zero gain (the clamp makes derivatives exactly zero there) and
/// the entire amplification escaped coverage.
TEST(CoupledFeedforwardTest, WorstCaseGainCoversTransitRange) {
    auto law = probePowerLaw(0.5);
    // Over the transit range 0..5 mm/s, the worst-case gain must be at
    // least the instantaneous gain at every interior point.
    const auto wc = law->evalAtMaxGain(5.0);
    for (double v = 0.01; v < 5.0; v += 0.05) {
        EXPECT_GE(wc.f1 + 1e-12, law->evaluate(v).f1)
            << "worst-case gain understated at v=" << v;
    }
}
