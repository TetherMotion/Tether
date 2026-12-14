/**
 * @file PhysicalDemandCertifier.hpp
 * @brief Exact post-planning certification of physical per-axis kinematic demand.
 *
 * @details
 * When an axis carries a velocity-feedforward coupling (pressure advance
 * being the canonical example — see `AxisLimits::velocityFeedforward`
 * for the linear coefficient and `AxisLimits::feedforwardLaws` for
 * nonlinear laws), the hardware does not execute the nominal planned
 * kinematics but the offset chain `p_phys = p + f(v)`:
 *
 *   v_phys = v + f′(v)·a
 *   a_phys = a + f′(v)·j + f″(v)·a²
 *   j_phys = j + f′(v)·s + 3f″(v)·a·j + f‴(v)·a³
 *
 * For the linear law f = c·v the chain degenerates to the classic
 * v + c·a / a + c·j / j + c·s form. The certifier evaluates the law's
 * exact derivative jet at the instantaneous axis velocity — for a
 * finished time-parameterized trajectory there is no worst-casing:
 * every sample is the true demand.
 *
 * The velocity planner accounts for the coupling in its constraint
 * evaluation conservatively (worst-case sign alignment of the
 * not-yet-known control terms). This certifier performs the complementary
 * *exact* check: it evaluates the finished time-parameterized profile and
 * measures the true physical demand instantaneously — no sign-alignment
 * assumptions, no reserves — and compares it against the configured
 * per-axis limits.
 *
 * Typical uses:
 *
 * - validate that a planned move keeps the physical extruder demand
 *   within the stepper's velocity/acceleration capability;
 * - report utilization margins (how much headroom the coupling consumes);
 * - regression-test the planner's conservative coupled-constraint
 *   treatment (certification must pass whenever the planner accepts the
 *   bounds — if it does not, the planner's reserves are unsound).
 *
 * ## Semantics notes
 *
 * - Velocity and acceleration demands are exact: they use the profile's
 *   own instantaneous `v`, `a`, `j` outputs.
 * - Physical jerk (`j + c·snap`) requires snap, which profiles do not
 *   expose; it is estimated by central differencing the jerk samples and
 *   is therefore approximate (indicative, not part of the pass/fail
 *   verdict unless a jerk limit is configured and clearly exceeded).
 * - The `feedforwardRequiresOtherAxes` gate is reproduced: coupling is
 *   only applied at times where at least one other axis moves
 *   significantly — matching the planner-side gate and the classic
 *   pressure-advance semantics (no PA on extrusion-only motion).
 * - The check is a sampled verification at `sampleInterval` resolution,
 *   not a certified continuous proof; peaks narrower than the sample
 *   interval can be missed. The interval default (0.1 ms) is far below
 *   the snap/jerk phase durations of practical machines.
 */

#pragma once

#include "VelocityProfile.hpp"
#include "MotionPlan.hpp"

#include <array>
#include <cmath>
#include <vector>

namespace MotionPlanner {

/**Per-axis physical demand report. */
template<typename T = double>
struct AxisPhysicalDemand {
    /**Configured coupling coefficient [s] (0 = uncoupled). */
    T coupling = T(0);
    /**Whether the coupling gate was open at any sample. */
    bool gateActive = false;

    T peakNominalVelocity = T(0);
    T peakPhysicalVelocity = T(0);
    T peakNominalAcceleration = T(0);
    T peakPhysicalAcceleration = T(0);
    T peakNominalJerk = T(0);
    /**Approximate (finite-difference snap). Informational only. */
    T peakPhysicalJerk = T(0);

    T velocityLimit = T(0);
    T accelerationLimit = T(0);
    T jerkLimit = T(0);

    bool velocityExceeded = false;
    bool accelerationExceeded = false;
    /**Approximate-jerk excess — informational, not part of the verdict. */
    bool jerkExceeded = false;

    T timeOfPeakPhysicalVelocity = T(0);
    T timeOfPeakPhysicalAcceleration = T(0);

    /**Physical demand as a fraction of the configured limit (1 = at limit). */
    T velocityUtilization = T(0);
    T accelerationUtilization = T(0);
};

/**Whole-plan physical demand certificate. */
template<size_t Dim, typename T = double>
struct PhysicalDemandCertificate {
    std::array<AxisPhysicalDemand<T>, Dim> axes{};
    /**True when no axis exceeded its physical velocity/acceleration limits. */
    bool allWithinLimits = true;
    T sampleInterval = T(0);
    std::size_t sampleCount = 0;
};

/**
 * @brief Certify the physical per-axis demand of a finished motion plan.
 *
 * @tparam Dim Axis count.
 * @tparam T Scalar type.
 * @param plan Finished time-parameterized plan.
 * @param limits Kinematic limits the plan was (or is to be checked
 *               against) — uses `velocityFeedforward` for the coupling
 *               coefficients and the per-axis velocity/acceleration/jerk
 *               limits as references.
 * @param sampleInterval Time resolution of the verification sweep [s].
 * @return Certificate with per-axis peaks, margins, and verdicts.
 */
template<size_t Dim, typename T = double>
PhysicalDemandCertificate<Dim, T> certifyPhysicalDemand(
    const MotionPlan<Dim, T>& plan,
    const KinematicLimits<Dim, T>& limits,
    T sampleInterval = T(1e-4)) {

    PhysicalDemandCertificate<Dim, T> cert;
    cert.sampleInterval = sampleInterval;
    for (std::size_t i = 0; i < Dim; ++i) {
        cert.axes[i].coupling = limits.axis.velocityFeedforward[i];
        if (limits.axis.feedforwardLaws[i] &&
            cert.axes[i].coupling == T(0)) {
            // Nonlinear law: report the gain at 1 unit/s as a nominal
            // reference value (velocity-dependent in general).
            cert.axes[i].coupling = static_cast<T>(
                limits.axis.feedforwardLaws[i]->evaluate(1.0).f1);
        }
        cert.axes[i].velocityLimit = limits.axis.maxVelocity[i];
        cert.axes[i].accelerationLimit = limits.axis.maxAcceleration[i];
        cert.axes[i].jerkLimit = limits.axis.maxJerk[i];
    }

    const T duration = plan.totalDuration();
    if (!(duration > T(0)) || !(sampleInterval > T(0))) return cert;

    const T gateThreshold = T(1e-3);  // units/s — "other axis is moving"

    // Previous-sample jerk per axis for the snap finite difference.
    std::array<T, Dim> prevJerk{}, prevJerk2{};
    bool havePrev = false, havePrev2 = false;

    for (T t = T(0); t <= duration; t += sampleInterval) {
        const T tq = std::min(t, duration);
        const auto state = plan.evaluateAt(tq);
        ++cert.sampleCount;

        for (std::size_t i = 0; i < Dim; ++i) {
            auto& rep = cert.axes[i];
            const T c = rep.coupling;
            const T v = state.velocity[i];
            const T a = state.acceleration[i];
            const T j = state.jerk[i];

            rep.peakNominalVelocity =
                std::max(rep.peakNominalVelocity, std::abs(v));
            rep.peakNominalAcceleration =
                std::max(rep.peakNominalAcceleration, std::abs(a));
            rep.peakNominalJerk =
                std::max(rep.peakNominalJerk, std::abs(j));

            // Gate: coupling applies only when another axis is moving.
            bool gateOpen = true;
            const bool anyCoupling =
                (limits.axis.feedforwardLaws[i] != nullptr) || (c != T(0));
            if (anyCoupling && limits.axis.feedforwardRequiresOtherAxes[i]) {
                gateOpen = false;
                for (std::size_t k = 0; k < Dim; ++k) {
                    if (k != i &&
                        std::abs(state.velocity[k]) > gateThreshold) {
                        gateOpen = true;
                        break;
                    }
                }
            }
            // Resolve the effective derivative jet: explicit nonlinear
            // law first, scalar linear coefficient otherwise. Zero jet
            // when the gate is closed.
            T g = T(0), h = T(0), q3 = T(0);
            const bool coupled =
                (limits.axis.feedforwardLaws[i] != nullptr) || (c != T(0));
            if (coupled && gateOpen) {
                if (limits.axis.feedforwardLaws[i]) {
                    const auto fe =
                        limits.axis.feedforwardLaws[i]->evaluate(v);
                    g = static_cast<T>(fe.f1);
                    h = static_cast<T>(fe.f2);
                    q3 = static_cast<T>(fe.f3);
                } else {
                    g = c;
                }
            }
            if (g != T(0) || h != T(0)) rep.gateActive = true;

            const T vPhys = v + g * a;
            const T aPhys = a + g * j + h * a * a;

            if (std::abs(vPhys) > rep.peakPhysicalVelocity) {
                rep.peakPhysicalVelocity = std::abs(vPhys);
                rep.timeOfPeakPhysicalVelocity = tq;
            }
            if (std::abs(aPhys) > rep.peakPhysicalAcceleration) {
                rep.peakPhysicalAcceleration = std::abs(aPhys);
                rep.timeOfPeakPhysicalAcceleration = tq;
            }

            // Approximate physical jerk via central-difference snap.
            if (havePrev2 && (g != T(0) || h != T(0) || q3 != T(0))) {
                const T snap = (j - prevJerk2[i]) / (T(2) * sampleInterval);
                const T jPhys = j + g * snap +
                                T(3) * h * a * j + q3 * a * a * a;
                rep.peakPhysicalJerk =
                    std::max(rep.peakPhysicalJerk, std::abs(jPhys));
            } else {
                rep.peakPhysicalJerk =
                    std::max(rep.peakPhysicalJerk, std::abs(j));
            }
            prevJerk2[i] = prevJerk[i];
            prevJerk[i] = j;
        }
        havePrev2 = havePrev;
        havePrev = true;
    }

    for (std::size_t i = 0; i < Dim; ++i) {
        auto& rep = cert.axes[i];
        if (rep.velocityLimit > T(0)) {
            rep.velocityUtilization =
                rep.peakPhysicalVelocity / rep.velocityLimit;
            rep.velocityExceeded =
                rep.peakPhysicalVelocity >
                rep.velocityLimit * (T(1) + T(1e-9));
        }
        if (rep.accelerationLimit > T(0)) {
            rep.accelerationUtilization =
                rep.peakPhysicalAcceleration / rep.accelerationLimit;
            rep.accelerationExceeded =
                rep.peakPhysicalAcceleration >
                rep.accelerationLimit * (T(1) + T(1e-9));
        }
        if (rep.jerkLimit > T(0) && limits.axis.jerkLimitEnabled) {
            rep.jerkExceeded = rep.peakPhysicalJerk > rep.jerkLimit;
        }
        if (rep.velocityExceeded || rep.accelerationExceeded) {
            cert.allWithinLimits = false;
        }
    }
    return cert;
}

} // namespace MotionPlanner
