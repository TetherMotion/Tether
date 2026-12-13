/**
 * @file SnapBrakingOracle.hpp
 * @brief Exact maximum-braking oracle for snap-limited (4th-order) motion.
 *
 * @details
 * Foundation of the Stage-2 emission rewrite (docs/motion/
 * SnapspaceStage2Design.md): feasibility of a hot state (v, a, j) with
 * respect to a downstream velocity constraint is a 1D exact question —
 * maximum-effort braking computes the minimum reachable velocity at
 * every downstream point, and the state is feasible iff that minimum
 * satisfies the constraint. No 3D controllable sets, no margins, no
 * cold-state proxies.
 *
 * The braking extremal is bang-singular in snap with the exact phase
 * structure:
 *
 *   1. σ = −σmax — drive jerk negative as fast as possible. Ends at the
 *      earliest of: v = 0 (truncated stop), the switching curve
 *      a = −amax + j²/(2σmax) (from which the σ = +σmax return arrives
 *      at (−amax, j=0) simultaneously — required because a cannot
 *      cross −amax while j < 0 without violating), or j = −jmax.
 *   2. (optional) jerk-hold j = −jmax until the switching curve.
 *   3. σ = +σmax — jerk return ending exactly at (a = −amax, j = 0).
 *   4. (optional) accel plateau a = −amax, j = 0 until v = 0.
 *
 * Every phase is integrated in closed form (quartic in τ); truncation
 * at v = 0 uses the exact cubic/quartic root, never the full-phase
 * distance. The oracle reports the full phase sequence so the emission
 * layer can both measure (distance/velocity queries) and re-emit the
 * arcs verbatim.
 *
 * Contrast with the legacy `sStopFromState` inside the pareto planner:
 * that one holds j = −jmax while a → −amax and silently resets jerk
 * for the plateau — physically infeasible continuation that
 * underestimates stopping distance (the unsafe direction for a
 * braking feasibility test) and additionally forgets truncation when
 * v reaches zero inside the first snap phase.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace MotionPlanner {
namespace analytical {

/** One exact constant-snap or constant-jerk phase of the extremal. */
struct BrakePhase {
    double sigma = 0.0;   /**< snap during the phase (0 on plateaus) */
    double duration = 0.0;
    bool singular = false; /**< true: constant-jerk (jerk-hold/accel-plateau) */
    // Terminal state of the phase (exact closed form).
    double v = 0.0, a = 0.0, j = 0.0, ds = 0.0;
};

/** Result of the maximum-braking extremal computation. */
struct BrakeExtremal {
    std::vector<BrakePhase> phases;
    double stopDistance = 0.0; /**< exact distance to v = 0 */
    double stopTime = 0.0;
    bool valid = false;
    /**
     * Entry-state viability: false when (a0, j0) lies outside the
     * viability kernel — no control can avoid violating the accel
     * bound, so the extremal is a best-effort curve that itself
     * violates. The emission layer must treat nonviable entries as
     * infeasible, never emit them.
     */
    bool viableEntry = true;
};

/**
 * Exact maximum-braking oracle. Stateless apart from the limits —
 * construction is trivial, queries are closed form.
 */
class SnapBrakingOracle {
public:
    SnapBrakingOracle(double amax, double jmax, double smax)
        : am_(amax), jm_(jmax), sm_(smax) {}

    /**
     * Exact propagation integrals for constant snap σ over τ from
     * (v, a, j). Exposed static: emission reuses the identical math.
     */
    static void propSnap(double& v, double& a, double& j, double sigma,
                         double tau) {
        const double v0 = v, a0 = a, j0 = j;
        j = j0 + sigma * tau;
        a = a0 + j0 * tau + 0.5 * sigma * tau * tau;
        v = v0 + a0 * tau + 0.5 * j0 * tau * tau +
            (1.0 / 6.0) * sigma * tau * tau * tau;
    }
    static double dsSnap(double v, double a, double j, double sigma,
                         double tau) {
        return v * tau + 0.5 * a * tau * tau +
               (1.0 / 6.0) * j * tau * tau * tau +
               (1.0 / 24.0) * sigma * tau * tau * tau * tau;
    }
    static void propSing(double& v, double& a, double& j, double tau) {
        // Constant jerk (j unchanged), sigma = 0.
        const double v0 = v, a0 = a, j0 = j;
        a = a0 + j0 * tau;
        v = v0 + a0 * tau + 0.5 * j0 * tau * tau;
    }
    static double dsSing(double v, double a, double j, double tau) {
        return v * tau + 0.5 * a * tau * tau +
               (1.0 / 6.0) * j * tau * tau * tau;
    }

    /**
     * Smallest positive root of v(τ) = 0 inside a snap phase, or NaN
     * when v stays positive throughout [0, tauMax]. Newton-bisection on
     * the monotone-decreasing tail — the function is a cubic in τ.
     */
    static double tauToZeroVelSnap(double v, double a, double j,
                                   double sigma, double tauMax) {
        auto vel = [&](double t) {
            return v + a * t + 0.5 * j * t * t +
                   (1.0 / 6.0) * sigma * t * t * t;
        };
        if (vel(tauMax) > 0.0)
            return std::numeric_limits<double>::quiet_NaN();
        double lo = 0.0, hi = tauMax;
        for (int i = 0; i < 100; ++i) {
            const double mid = 0.5 * (lo + hi);
            if (vel(mid) > 0.0) lo = mid; else hi = mid;
            if (hi - lo < 1e-14 * (1.0 + hi)) break;
        }
        return 0.5 * (lo + hi);
    }
    /** Same for a constant-jerk phase (quadratic in τ — closed form). */
    static double tauToZeroVelSing(double v, double a, double j,
                                   double tauMax) {
        // v + a·τ + ½·j·τ² = 0 — pick the smallest positive root.
        if (std::abs(j) < 1e-30) {
            if (std::abs(a) < 1e-30)
                return std::numeric_limits<double>::quiet_NaN();
            const double t = -v / a;
            return (t > 0.0 && t <= tauMax)
                ? t : std::numeric_limits<double>::quiet_NaN();
        }
        const double disc = a * a - 2.0 * j * v;
        if (disc < 0.0) return std::numeric_limits<double>::quiet_NaN();
        const double sq = std::sqrt(disc);
        double best = std::numeric_limits<double>::quiet_NaN();
        for (double t : {(-a + sq) / j, (-a - sq) / j}) {
            if (t > 0.0 && t <= tauMax &&
                (std::isnan(best) || t < best))
                best = t;
        }
        return best;
    }

    /**
     * Exact viability of a hot state with respect to the accel bound.
     *
     * Positive jerk must be shed before acceleration can fall; during
     * the fastest possible shed (σ = −σmax) the acceleration still
     * rises by exactly j²/(2σmax). The state is viable iff that
     * unavoidable peak does not cross the bound — and symmetrically
     * for negative jerk:
     *
     *   j > 0:  viable iff  a + j²/(2σmax) ≤ +amax
     *   j < 0:  viable iff  a − j²/(2σmax) ≥ −amax
     *
     * These parabolas are the exact viability kernel boundary in the
     * (j, a) plane — the same switching curves the braking extremal
     * rides. States outside the kernel are physically unreachable
     * without an earlier constraint violation; emission must never
     * produce them.
     */
    static bool viableState(double a, double j, double amax,
                            double jmax, double smax) {
        if (std::abs(a) > amax * (1.0 + 1e-12) + 1e-12) return false;
        if (std::abs(j) > jmax * (1.0 + 1e-12) + 1e-12) return false;
        const double rise = j * j / (2.0 * smax);
        if (j > 0.0) return a + rise <= amax * (1.0 + 1e-12) + 1e-12;
        if (j < 0.0) return a - rise >= -amax * (1.0 + 1e-12) - 1e-12;
        return true;
    }

    /**
     * Compute the exact maximum-braking extremal from a hot state.
     *
     * @param v0 velocity (must be ≥ 0; zero/negative → empty stop)
     * @param a0 acceleration — arbitrary sign (hot entry supported)
     * @param j0 jerk — arbitrary sign
     */
    BrakeExtremal maxBrake(double v0, double a0, double j0) const {
        BrakeExtremal out;
        out.valid = true;
        out.viableEntry = viableState(a0, j0, am_, jm_, sm_);
        if (v0 <= 0.0) return out;

        double v = v0, a = a0, j = j0;
        double sTot = 0.0, tTot = 0.0;

        auto pushSnap = [&](double sigma, double tau) {
            if (tau <= 0.0) return;
            BrakePhase ph;
            ph.sigma = sigma;
            ph.duration = tau;
            ph.singular = false;
            const double dss = dsSnap(v, a, j, sigma, tau);
            propSnap(v, a, j, sigma, tau);
            ph.v = v; ph.a = a; ph.j = j; ph.ds = dss;
            sTot += dss; tTot += tau;
            out.phases.push_back(ph);
        };
        auto pushSing = [&](double tau) {
            if (tau <= 0.0) return;
            BrakePhase ph;
            ph.sigma = 0.0;
            ph.duration = tau;
            ph.singular = true;
            const double dss = dsSing(v, a, j, tau);
            propSing(v, a, j, tau);
            ph.v = v; ph.a = a; ph.j = j; ph.ds = dss;
            sTot += dss; tTot += tau;
            out.phases.push_back(ph);
        };
        // Truncation check inside the next snap phase: returns the
        // truncated tau (and applies the stop) or NaN.
        auto tryStopSnap = [&](double sigma, double tauMax) -> double {
            const double tz =
                tauToZeroVelSnap(v, a, j, sigma, tauMax);
            if (!std::isnan(tz)) {
                pushSnap(sigma, tz);
                out.stopDistance = sTot;
                out.stopTime = tTot;
                return tz;
            }
            return std::numeric_limits<double>::quiet_NaN();
        };
        auto tryStopSing = [&](double tauMax) -> double {
            const double tz = tauToZeroVelSing(v, a, j, tauMax);
            if (!std::isnan(tz)) {
                pushSing(tz);
                out.stopDistance = sTot;
                out.stopTime = tTot;
                return tz;
            }
            return std::numeric_limits<double>::quiet_NaN();
        };

        // ---- Phases 1–3: jerk excursion to (a = −amax, j = 0) -------
        // Closed-form switch: under σ = −σmax the (j, a) trajectory is
        //   a(j) = a0 + (j0² − j²)/(2σmax)
        // and the return curve (states landing exactly at (−amax, 0)
        // under σ = +σmax) is
        //   a_sc(j) = −amax + j²/(2σmax).
        // Equating gives the exact switch jerk
        //   j* = −sqrt(σmax·(a0 + amax) + j0²/2)   (negative root)
        // — the same closed form the legacy driveExc uses. When |j*|
        // exceeds jmax the excursion caps at −jmax, holds, and returns
        // from the curve point a = −amax + jmax²/(2σmax).
        {
            const double disc = sm_ * (a + am_) + j * j / 2.0;
            const double jStar = disc > 0.0
                ? -std::sqrt(disc) : 0.0;
            // Phase 1 duration: jerk from j0 to the deeper of j* or
            // −jmax. When the state already sits beyond the switch
            // jerk (j0 < j* — nonviable-ish entry), duration is zero.
            double tau1;
            bool capped = false;
            if (jStar <= -jm_) {
                capped = true;
                tau1 = std::max(0.0, (j - (-jm_)) / sm_);
            } else {
                tau1 = std::max(0.0, (j - jStar) / sm_);
            }
            // Truncation: v may hit zero inside phase 1.
            if (tau1 > 0.0) {
                const double tz =
                    tauToZeroVelSnap(v, a, j, -sm_, tau1);
                if (!std::isnan(tz)) {
                    pushSnap(-sm_, tz);
                    out.stopDistance = sTot;
                    out.stopTime = tTot;
                    return out;
                }
                pushSnap(-sm_, tau1);
            }
            // Phase 2 (optional): jerk-hold at −jmax until the curve.
            if (capped && v > 0.0) {
                const double aCurve = -am_ + jm_ * jm_ / (2.0 * sm_);
                double tau2 = std::max(0.0, (a - aCurve) / jm_);
                if (tau2 > 0.0) {
                    const double tz = tauToZeroVelSing(v, a, j, tau2);
                    if (!std::isnan(tz)) {
                        pushSing(tz);
                        out.stopDistance = sTot;
                        out.stopTime = tTot;
                        return out;
                    }
                    pushSing(tau2);
                }
            }
            // Phase 3: σ = +σmax return to j = 0 — lands at a = −amax
            // exactly on the switching curve (bisection-free).
            if (v > 0.0 && j < 0.0) {
                double tau3 = -j / sm_;
                const double tz =
                    tauToZeroVelSnap(v, a, j, +sm_, tau3);
                if (!std::isnan(tz)) {
                    pushSnap(+sm_, tz);
                    out.stopDistance = sTot;
                    out.stopTime = tTot;
                    return out;
                }
                pushSnap(+sm_, tau3);
                j = 0.0;  // exact by construction
                // Residual accel error is fp-scale; clamp to bound.
                if (a < -am_) a = -am_;
            }
        }

        // ---- Phase 4: accel plateau a = −amax, j = 0 until v = 0 -----
        if (v > 0.0) {
            // During the plateau a = −amax exactly; entry accel may be
            // slightly above −amax when the switching-curve bisection
            // terminated early — treat as plateau regardless.
            const double aPlateau = std::min(a, 0.0);
            const double decel = std::abs(aPlateau) > 1e-30
                ? std::abs(aPlateau) : am_;
            const double tau4 = v / decel;
            pushSing(tau4);
            // Exact stop: v reaches zero at the plateau end.
            v = 0.0;
            out.stopDistance = sTot;
            out.stopTime = tTot;
            return out;
        }

        out.stopDistance = sTot;
        out.stopTime = tTot;
        return out;
    }

    /** Exact stopping distance from a hot state. */
    double stopDistance(double v, double a, double j) const {
        return maxBrake(v, a, j).stopDistance;
    }

    double amax() const { return am_; }
    double jmax() const { return jm_; }
    double smax() const { return sm_; }

private:
    double am_, jm_, sm_;
};

} // namespace analytical
} // namespace MotionPlanner
