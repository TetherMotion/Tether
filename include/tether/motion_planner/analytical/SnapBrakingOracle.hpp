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

/** State of the maximum-braking extremal after covering a distance. */
struct BrakeDistanceState {
    double v = 0.0, a = 0.0, j = 0.0;
    double distance = 0.0;   /**< distance actually covered (stop distance when stopped) */
    bool stopped = false;    /**< true when v reached zero before the requested distance */
    bool viableEntry = true;
};

/**
 * Hot forward state on the exact reverse boundary extremal: the state
 * at `distance` upstream of a cold terminal boundary `(vTerminal,0,0)`.
 * The reverse-time construction maximizes backward acceleration; converted
 * back to forward signs it yields negative acceleration with positive jerk.
 */
struct ReverseBoundaryState {
    double v = 0.0, a = 0.0, j = 0.0;
    bool viable = true;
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

    /**
     * Exact state of the maximum-braking extremal after covering
     * `distance` millimetres. Distance inversion inside a phase uses
     * monotone bisection on the exact quartic/cubic distance integral;
     * the phase structure itself is never sampled or approximated.
     */
    BrakeDistanceState brakeStateAtDistance(double v0, double a0, double j0,
                                            double distance) const {
        BrakeDistanceState out;
        out.v = v0; out.a = a0; out.j = j0;
        out.viableEntry = viableState(a0, j0, am_, jm_, sm_);
        if (distance <= 0.0 || v0 <= 0.0) return out;

        const BrakeExtremal ex = maxBrake(v0, a0, j0);
        return brakeStateAtDistance(v0, a0, j0, distance, ex);
    }

    /**
     * Distance query with a caller-supplied extremal for the same entry
     * state. Dense ceiling-contact checks sample many distances along one
     * unchanged extremal; recomputing its phase sequence for every sample
     * is pure overhead. The distance inversion itself is unchanged.
     */
    BrakeDistanceState brakeStateAtDistance(double v0, double a0, double j0,
                                            double distance,
                                            const BrakeExtremal& ex) const {
        BrakeDistanceState out;
        out.v = v0; out.a = a0; out.j = j0;
        out.viableEntry = viableState(a0, j0, am_, jm_, sm_);
        if (distance <= 0.0 || v0 <= 0.0) return out;

        if (!std::isfinite(ex.stopDistance) || ex.phases.empty()) {
            out.stopped = v0 <= 0.0;
            return out;
        }
        if (distance >= ex.stopDistance) {
            out.distance = ex.stopDistance;
            out.stopped = true;
            out.v = 0.0;
            if (!ex.phases.empty()) {
                out.a = ex.phases.back().a;
                out.j = ex.phases.back().j;
            }
            return out;
        }

        double v = v0, a = a0, j = j0;
        double covered = 0.0;
        for (const auto& ph : ex.phases) {
            const double rem = distance - covered;
            if (ph.ds >= rem) {
                auto dsAt = [&](double tau) {
                    return ph.singular
                        ? dsSing(v, a, j, tau)
                        : dsSnap(v, a, j, ph.sigma, tau);
                };
                double lo = 0.0, hi = ph.duration;
                for (int k = 0; k < 100; ++k) {
                    const double mid = 0.5 * (lo + hi);
                    if (dsAt(mid) < rem) lo = mid; else hi = mid;
                    if (hi - lo < 1e-14 * (1.0 + hi)) break;
                }
                const double tau = 0.5 * (lo + hi);
                if (ph.singular) {
                    covered += dsSing(v, a, j, tau);
                    propSing(v, a, j, tau);
                } else {
                    covered += dsSnap(v, a, j, ph.sigma, tau);
                    propSnap(v, a, j, ph.sigma, tau);
                }
                out.v = v; out.a = a; out.j = j;
                out.distance = covered;
                return out;
            }
            covered += ph.ds;
            v = ph.v; a = ph.a; j = ph.j;
        }
        // fp fallback: the requested distance was within roundoff of the
        // computed stop distance.
        out.v = 0.0; out.a = a; out.j = j;
        out.distance = covered;
        out.stopped = true;
        return out;
    }

    /**
     * Exact hot boundary state `distance` upstream of a cold terminal
     * boundary `(vTerminal,0,0)`, obtained by time reversal.
     *
     * With x measuring distance upstream and backward time τ, the reversed
     * chain is u' = A, A' = J, J' = Σ with u=v, A=-a, J=+j. Maximizing the
     * upstream velocity means maximizing reverse acceleration: Σ = +σmax
     * until the exact switching curve, an optional +jmax hold, Σ = −σmax
     * back to J=0 at A=+amax, then the A=+amax plateau. The returned state
     * is converted to forward signs `(u, -A, +J)`.
     */
    ReverseBoundaryState reverseColdBoundaryState(double vTerminal,
                                                  double distance) const {
        ReverseBoundaryState out;
        out.v = vTerminal;
        if (distance <= 0.0) return out;

        double u = vTerminal, A = 0.0, J = 0.0, x = 0.0;
        auto advanceSnap = [&](double sigma, double tauMax) -> bool {
            const double u0 = u, A0 = A, J0 = J;
            auto dist = [&](double tau) {
                return dsSnap(u0, A0, J0, sigma, tau);
            };
            if (dist(tauMax) < distance - x) {
                x += dist(tauMax);
                propSnap(u, A, J, sigma, tauMax);
                return false;
            }
            double lo = 0.0, hi = tauMax;
            for (int k = 0; k < 100; ++k) {
                const double mid = 0.5 * (lo + hi);
                if (dist(mid) < distance - x) lo = mid; else hi = mid;
                if (hi - lo < 1e-14 * (1.0 + hi)) break;
            }
            const double tau = 0.5 * (lo + hi);
            x += dist(tau);
            propSnap(u, A, J, sigma, tau);
            return true;
        };
        auto advanceSing = [&](double tauMax) -> bool {
            const double u0 = u, A0 = A, J0 = J;
            auto dist = [&](double tau) {
                return dsSing(u0, A0, J0, tau);
            };
            if (dist(tauMax) < distance - x) {
                x += dist(tauMax);
                propSing(u, A, J, tauMax);
                return false;
            }
            double lo = 0.0, hi = tauMax;
            for (int k = 0; k < 100; ++k) {
                const double mid = 0.5 * (lo + hi);
                if (dist(mid) < distance - x) lo = mid; else hi = mid;
                if (hi - lo < 1e-14 * (1.0 + hi)) break;
            }
            const double tau = 0.5 * (lo + hi);
            x += dist(tau);
            propSing(u, A, J, tau);
            return true;
        };

        // Reverse acceleration spin-up. From cold start the uncapped
        // switch jerk is sqrt(σmax·amax); cap at +jmax when necessary.
        const double jSwitch = std::sqrt(sm_ * am_);
        const bool capped = jSwitch > jm_;
        const double tauUp = (capped ? jm_ : jSwitch) / sm_;
        if (advanceSnap(+sm_, tauUp)) {
            out.v = u; out.a = -A; out.j = J;
            out.viable = viableState(out.a, out.j, am_, jm_, sm_);
            return out;
        }
        if (capped && J > 0.0) {
            const double aCurve = am_ - jm_ * jm_ / (2.0 * sm_);
            const double tauHold = std::max(0.0, (aCurve - A) / J);
            if (tauHold > 0.0 && advanceSing(tauHold)) {
                out.v = u; out.a = -A; out.j = J;
                out.viable = viableState(out.a, out.j, am_, jm_, sm_);
                return out;
            }
        }
        if (J > 0.0) {
            const double tauDown = J / sm_;
            if (advanceSnap(-sm_, tauDown)) {
                out.v = u; out.a = -A; out.j = J;
                out.viable = viableState(out.a, out.j, am_, jm_, sm_);
                return out;
            }
        }
        // Reverse acceleration plateau A=+amax, J=0, unbounded duration.
        {
            const double u0 = u, A0 = A, J0 = J;
            auto dist = [&](double tau) { return dsSing(u0, A0, J0, tau); };
            double lo = 0.0;
            double hi = std::max(1.0, (distance - x) /
                                     std::max(vTerminal, 1e-9));
            while (dist(hi) < distance - x) hi *= 2.0;
            for (int k = 0; k < 100; ++k) {
                const double mid = 0.5 * (lo + hi);
                if (dist(mid) < distance - x) lo = mid; else hi = mid;
                if (hi - lo < 1e-14 * (1.0 + hi)) break;
            }
            const double tau = 0.5 * (lo + hi);
            propSing(u, A, J, tau);
        }
        out.v = u; out.a = -A; out.j = J;
        out.viable = viableState(out.a, out.j, am_, jm_, sm_);
        return out;
    }

    /**
     * Incremental tracer for the reverse-time boundary extremal: the
     * same phase sequence reverseColdBoundaryState integrates in one
     * shot (snap spin-up, optional jerk-capped singular hold, snap
     * spin-down, unbounded acceleration plateau), but evaluated
     * parametrically in reverse time so a backward pass can sample the
     * extremal at arbitrary upstream distances. Reverse-time sign
     * convention: u is velocity, A reverse acceleration (positive —
     * forward braking), J reverse jerk. Forward signs are
     * (v = u, a = -A, j = +J).
     */
    class ReverseExtremalTracer {
    public:
        ReverseExtremalTracer(double vTerminal, double amax,
                              double jmax, double smax)
            : u_(vTerminal), am_(amax), jm_(jmax), sm_(smax) {
            const double jSwitch = std::sqrt(smax * amax);
            capped_ = jSwitch > jmax;
            tauUp_ = (capped_ ? jmax : jSwitch) / smax;
        }

        /** Reverse-time state (u, A, J) and distance x at time t. */
        void eval(double t, double& u, double& A, double& J,
                  double& x) const {
            u = u_; A = 0.0; J = 0.0; x = 0.0;
            double rem = t;
            // Phase 1: snap +sm spin-up.
            {
                const double dt = std::min(rem, tauUp_);
                x += dsSnap(u, A, J, sm_, dt);
                propSnap(u, A, J, sm_, dt);
                rem -= dt;
                if (rem <= 0.0) return;
            }
            // Phase 2 (jerk-capped only): singular hold on the jerk
            // limit until A reaches the switching curve.
            if (capped_ && J > 0.0) {
                const double aCurve = am_ - jm_ * jm_ / (2.0 * sm_);
                const double tauHold =
                    std::max(0.0, (aCurve - A) / J);
                const double dt = std::min(rem, tauHold);
                x += dsSing(u, A, J, dt);
                propSing(u, A, J, dt);
                rem -= dt;
                if (rem <= 0.0) return;
                if (dt < tauHold) return;
            }
            // Phase 3: snap -sm spin-down to J = 0.
            if (J > 0.0) {
                const double tauDown = J / sm_;
                const double dt = std::min(rem, tauDown);
                x += dsSnap(u, A, J, -sm_, dt);
                propSnap(u, A, J, -sm_, dt);
                rem -= dt;
                if (rem <= 0.0) return;
            }
            // Phase 4: unbounded singular plateau (J = 0, A const).
            if (rem > 0.0) {
                x += dsSing(u, A, J, rem);
                propSing(u, A, J, rem);
            }
        }

    private:
        double u_;
        double am_, jm_, sm_;
        double tauUp_ = 0.0;
        bool capped_ = false;
    };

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
