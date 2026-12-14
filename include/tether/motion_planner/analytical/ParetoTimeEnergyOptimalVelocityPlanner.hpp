/**
 * @file ParetoTimeEnergyOptimalVelocityPlanner.hpp
 * @brief Snapspace time-energy-optimal path tracking for NURBS chains.
 *
 * @details
 * This profiler implements the weighted-cost optimal control problem
 * in **snapspace** (4th-order dynamics):
 *
 *      minimize  J = ∫_0^T [ w_t + w_j · j(t)² + w_a · a(t)² ] dt
 *
 * where w_t is the weight on time, w_j is the weight on jerk energy,
 * and w_a is the weight on acceleration energy.
 *
 * The state vector is (s, v, a, j) — 4D. The control input is **snap**
 * σ = dj/dt (the derivative of jerk). The solution is built from two
 * primitive arc types identified by Pontryagin's maximum principle:
 *
 * - **SNAP arcs** (σ = ±σ_max): quartic-in-time transitions where snap
 *   is at its bound. These ramp jerk up or down.
 * - **SINGULAR arcs** (σ = 0, j = j* = const): constant-jerk cruising.
 *   The singular jerk level j* is the single optimization parameter,
 *   selected by minimizing the closed-form scalar cost J(j*).
 *
 * ## Weight extremes
 *
 * - w_j = 0, w_a = 0 → pure time-optimal (j* → j_max)
 * - w_t = 0 → ill-posed (infinite time); always keep w_t > 0
 * - Both > 0 → configurable compromise (smooth, energy-optimal)
 *
 * ## Algorithm
 *
 * 1. Sample the path envelope and derive one conservative global bound for
 *    velocity, acceleration, and jerk.
 * 2. Construct exact symmetric SNAP/SINGULAR acceleration and braking
 *    pulses for a candidate smoothness scale.
 * 3. Search a deterministic finite family of scales and select the feasible
 *    candidate with minimum closed-form weighted cost.
 *
 * The trajectory stored in the WSS is exactly the one costed and sampled;
 * no output-time constraint clamping, penalty acceptance, or heuristic
 * backward braking factor is used.
 *
 * ## Boundary conditions
 *
 * Rest-to-rest-to-rest: v(0)=0, a(0)=0, j(0)=0, v(T)=0, a(T)=0, j(T)=0.
 *
 * ## Constraint handling
 *
 * Uses the existing ConstraintEvaluator for:
 * - Velocity limit v_lim(s) from curvature, feed rate, per-axis limits
 * - Acceleration bounds [a_min, a_max] at (s, v)
 * - Jerk bounds [j_min, j_max] at (s, v, a)
 * - Path snap limit σ_max from KinematicLimits
 *
 * Per-axis snap limits are explicitly unsupported until the geometry layer
 * provides fourth arc-length derivatives; requesting them returns no profile
 * and an explanatory diagnostic rather than a false feasibility claim.
 *
 * ## Output
 *
 * - **VelocityProfile<T>**: tabulated v(s) profile (backward compatible)
 * - **WeightedSwitchingStructure**: exact analytic sampling (position,
 *   velocity, acceleration, jerk at any time t)
 *
 * @see VelocityProfiler.hpp for the abstract interface.
 * @see ConstraintEvaluator.hpp for constraint algebra.
 */

#pragma once

#include "AnalyticalTypes.hpp"
#include "ConstraintEvaluator.hpp"
#include "ExactEnvelope.hpp"
#include "NumericalUtils.hpp"
#include "SnapBrakingOracle.hpp"
#include "AnalyticalTOPPRA.hpp"
#include "AnalyticalSSRVelocityProfile.hpp"
#include "../VelocityProfile.hpp"
#include "../VelocityProfiler.hpp"
#include "../PathAdapter.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

namespace MotionPlanner::analytical {

// ============================================================================
// Section 5: Data Structures
// ============================================================================

/**
 * @brief Weights for the snapspace time-energy cost functional.
 *
 * J = ∫ [w_t + w_j · j(t)² + w_a · a(t)²] dt
 *
 * w_t must always be > 0 (w_t = 0 is ill-posed — the solver would take
 * infinite time). w_j = 0 and w_a = 0 recovers pure time-optimal.
 *
 */
struct CostWeights {
    /**Weight on time (must be > 0). Units: dimensionless. */
    double w_t = 1.0;

    /**
     * Weight on jerk energy (≥ 0). Units: time⁵.
     * 0 → no jerk penalty; large → very smooth (low jerk).
     */
    double w_j = 0.0;

    /**
     * Weight on acceleration energy (≥ 0). Units: time³.
     * 0 → no acceleration penalty; large → low peak acceleration.
     */
    double w_a = 0.0;

    /**
     * @brief Compute the singular jerk magnitude for a given
     *        costate level c.
     *
     * j* = sqrt((c + w_t) / w_j)  (requires w_j > 0)
     *
     * @param c Costate level (energy constant from Pontryagin analysis)
     * @return Singular jerk magnitude
     */
    double j_star(double c) const {
        return (w_j > 0.0)
            ? std::sqrt(std::max(0.0, (c + w_t) / w_j))
            : 0.0;
    }

    /**
     * @brief Compute the costate level c from a target singular jerk.
     *
     * c = w_j · j*² - w_t
     *
     * @param j_star Target jerk level [units/s^3].
     * @return Costate level c corresponding to j*.
     */
    double costateFromJStar(double j_star) const {
        return w_j * j_star * j_star - w_t;
    }

    // --- Backward compatibility aliases (deprecated) ---

    /**
     * @deprecated Use j_star() instead.
     * @param c Costate level.
     * @return Jerk level j* for costate c.
     */
    double a_star(double c) const { return j_star(c); }

    /**
     * @deprecated Use costateFromJStar() instead.
     * @param a_star Jerk level j*.
     * @return Costate level c corresponding to the jerk level.
     */
    double costateFromAStar(double a_star) const {
        return costateFromJStar(a_star);
    }
};

/**
 * @brief Arc type in the weighted switching structure (snapspace).
 */
enum class WeightedArcType : uint8_t {
    SNAP_PLUS, /**< σ = +σ_max (raising jerk toward j*) */
    SNAP_MINUS, /**< σ = -σ_max (lowering jerk toward j*) */
    SINGULAR, /**< σ = 0, j = j* (constant jerk cruising) */
    WALL, /**< v = v_wall(u(s)); acceleration slaved to geometry */
    DWELL, /**< v = 0, a = 0, j = 0, s = const (G4 dwell pause) */
};

/**
 * @brief Get human-readable name for a weighted arc type.
 * @param type Arc type to name.
 * @return Static arc-type name.
 */
inline const char* weightedArcTypeName(WeightedArcType type) {
    switch (type) {
        case WeightedArcType::SNAP_PLUS:    return "SNAP_PLUS";
        case WeightedArcType::SNAP_MINUS:   return "SNAP_MINUS";
        case WeightedArcType::SINGULAR:     return "SINGULAR";
        case WeightedArcType::WALL:         return "WALL";
        case WeightedArcType::DWELL:        return "DWELL";
    }
    return "UNKNOWN";
}

/**
 * @brief A single arc in the weighted switching structure (WSS).
 *
 * All arcs are analytically integrable in the time domain (snapspace):
 * - SNAP: j(t) = j0 + σ·τ, a(t) = a0 + j0·τ + ½σ·τ²,
 *         v(t) = v0 + a0·τ + ½j0·τ² + (1/6)σ·τ³,
 *         Δs = v0·τ + ½a0·τ² + (1/6)j0·τ³ + (1/24)σ·τ⁴
 * - SINGULAR: j(t) = j*, a(t) = a0 + j*·τ,
 *             v(t) = v0 + a0·τ + ½j*·τ²,
 *             Δs = v0·τ + ½a0·τ² + (1/6)j*·τ³
 * - WALL: v(s) = v_wall(u(s)); requires ODE integration (quadrature)
 */
struct WeightedArc {
    WeightedArcType type = WeightedArcType::SINGULAR;

    /**Arc-length span [s0, s1] */
    double s0 = 0.0;
    double s1 = 0.0;

    /**Absolute time at s0 */
    double t0 = 0.0;

    /**State at s0 (4D: velocity, acceleration, jerk) */
    double v0 = 0.0;
    double a0 = 0.0;
    double j0 = 0.0;

    /**Geometric parameter at s0 (NURBS u) */
    double u0 = 0.0;

    /**SNAP: constant snap value used (σ = dj/dt) */
    double sigma = 0.0;

    /**SINGULAR: constant jerk level (j*) */
    double j_star = 0.0;

    /**Arc duration (time span), computed during solve */
    double duration = 0.0;

    /**
     * State at s1, propagated from the stored polynomial. Keeping both
     * endpoints makes continuity independently auditable and ensures that a
     * consumer never has to re-run a potentially ambiguous inverse solve.
     */
    double v1 = 0.0;
    double a1 = 0.0;
    double j1 = 0.0;

    /**
     * Bit mask describing which constraints supplied this arc's global
     * certified-at-grid limits: velocity=1, acceleration=2, jerk=4,
     * snap=8. It is diagnostic only; it never changes the trajectory.
     */
    uint8_t activeConstraints = 0;

    /**
     * Check if this arc is valid (non-empty domain)
     * @return true when s1 > s0.
     */
    bool valid() const { return s1 > s0; }

    /**
     * Arc length span
     * @return s1 - s0 [units].
     */
    double length() const { return s1 - s0; }

    // --- Backward compatibility accessors (deprecated) ---

    /**@deprecated Use sigma instead. Returns snap as "eta" for old code. */
    double eta = 0.0;

    /**@deprecated Use j_star instead. Returns singular jerk as "a_star". */
    double a_star = 0.0;
};

// ============================================================================
// Section 10: Analytic Arc Propagation (closed-form formulas)
// ============================================================================

/**
 * @brief Result of a single forward pass simulation.
 *
 * The forward pass is a standalone, reusable method that takes a
 * pre-computed v_lim profile and produces a deterministic arc sequence.
 * It does NOT depend on any backward-pass internals.
 */
struct ForwardPassResult {
    /**Produced arc sequence */
    std::vector<WeightedArc> arcs;

    /**Total cost J = ∫(w_t + w_j·j² + w_a·a²)dt */
    double cost = 0.0;

    /**Final arc length reached */
    double finalS = 0.0;

    /**Final velocity */
    double finalV = 0.0;

    /**Final acceleration */
    double finalA = 0.0;

    /**Final jerk */
    double finalJ = 0.0;

    /**Total traversal time */
    double totalTime = 0.0;

    /**Whether the pass reached sEnd with v ≈ vf */
    bool feasible = false;

    /**If not feasible, human-readable reason */
    std::string failureReason;
};

/** @brief Exact scalar snap-space state at a WSS boundary. */
struct WeightedState {
    double s = 0.0;
    double v = 0.0;
    double a = 0.0;
    double j = 0.0;
};

/**
 * @brief Singular-Jerk arc propagation formulas (j = j* = const, σ = 0).
 *
 * For a singular arc with constant jerk j*:
 *   j(τ) = j*
 *   a(τ) = a0 + j*·τ
 *   v(τ) = v0 + a0·τ + ½·j*·τ²
 *   Δs(τ) = v0·τ + ½·a0·τ² + (1/6)·j*·τ³
 *
 * The inverse (given Δs, find τ) requires solving a cubic.
 */
struct SingularJSeg {
    static double a(double a0, double j_star, double tau) {
        return a0 + j_star * tau;
    }
    static double v(double v0, double a0, double j_star, double tau) {
        return v0 + a0 * tau + 0.5 * j_star * tau * tau;
    }
    static double ds(double v0, double a0, double j_star, double tau) {
        return v0 * tau + 0.5 * a0 * tau * tau
               + (1.0 / 6.0) * j_star * tau * tau * tau;
    }

    /**
     * @brief Solve for τ given Δs: smallest positive root of
     *        (j_star/6)τ³ + (a0/2)τ² + v0·τ - ds = 0
     *
    * Safeguarded Newton-bisection hybrid. Returns NaN when `ds` cannot be
    * reached while the arc remains forward-monotone.
     * @param v0 Initial velocity [units/s].
     * @param a0 Initial acceleration [units/s^2].
     * @param j_star Target jerk level [units/s^3].
     * @param ds Arc-length increment [units].
     * @return Smallest positive duration, or NaN when unreachable.
     */
    static double tau_for_ds(double v0, double a0, double j_star, double ds) {
        if (ds <= 0.0) return 0.0;

        auto f = [&](double t) {
            return v0 * t + 0.5 * a0 * t * t
                   + (j_star / 6.0) * t * t * t;
        };

        // Find bracket by doubling
        double lo = 0.0;
        double hi = std::max(ds / std::max(v0, 1e-3), 1e-6);
        const double kMaxHi = 1e6;
        while (f(hi) < ds) {
            if (v(v0, a0, j_star, hi) <= 0.0 || hi >= kMaxHi) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            hi *= 2.0;
        }

        double tau = 0.5 * (lo + hi);
        for (int i = 0; i < 100; ++i) {
            double val = f(tau) - ds;
            double der = v0 + a0 * tau + 0.5 * j_star * tau * tau;
            if (val > 0.0) { hi = tau; } else { lo = tau; }
            double next = (std::abs(der) > 1e-14) ? tau - val / der
                                                  : 0.5 * (lo + hi);
            if (next <= lo || next >= hi) next = 0.5 * (lo + hi);
            tau = next;
            if (hi - lo < 1e-13 * (1.0 + tau)) break;
        }

        return tau;
    }
};

/**
 * @brief Snap arc propagation formulas (σ = const, snapspace).
 *
 * For a snap arc with constant snap σ, starting from (j0, a0, v0) at τ=0:
 *   j(τ) = j0 + σ·τ
 *   a(τ) = a0 + j0·τ + ½·σ·τ²
 *   v(τ) = v0 + a0·τ + ½·j0·τ² + (1/6)·σ·τ³
 *   Δs(τ) = v0·τ + ½·a0·τ² + (1/6)·j0·τ³ + (1/24)·σ·τ⁴
 *
 * The inverse (given Δs, find τ) requires solving a quartic. The quartic
 * is monotone in the region of interest (ds/dτ = v > 0), so Newton's
 * method converges quickly.
 */
struct SnapSeg {
    static double j(double j0, double sigma, double tau) {
        return j0 + sigma * tau;
    }
    static double a(double a0, double j0, double sigma, double tau) {
        return a0 + j0 * tau + 0.5 * sigma * tau * tau;
    }
    static double v(double v0, double a0, double j0, double sigma, double tau) {
        return v0 + a0 * tau + 0.5 * j0 * tau * tau
               + (1.0 / 6.0) * sigma * tau * tau * tau;
    }
    static double ds(double v0, double a0, double j0, double sigma, double tau) {
        return v0 * tau + 0.5 * a0 * tau * tau
               + (1.0 / 6.0) * j0 * tau * tau * tau
               + (1.0 / 24.0) * sigma * tau * tau * tau * tau;
    }

    /**
     * Velocity derivative (for Newton's method): dv/dτ = a(τ)
     * @param a0 Initial acceleration [units/s^2].
     * @param j0 Initial jerk [units/s^3].
     * @param sigma Snap [units/s^4].
     * @param tau Time at which the derivative is evaluated [s].
     * @return dv/dτ at @p tau.
     */
    static double dv_dt(double a0, double j0, double sigma, double tau) {
        return a0 + j0 * tau + 0.5 * sigma * tau * tau;
    }

    /**
     * @brief Solve for τ given Δs: smallest positive root of
     *        (σ/24)τ⁴ + (j0/6)τ³ + (a0/2)τ² + v0·τ - ds = 0
     *
     * Safeguarded Newton-bisection hybrid. The quartic is strictly
     * increasing while v > 0, so a bracket [0, τ_hi] can be established
    * by doubling. Returns NaN when `ds` cannot be reached while the arc
    * remains forward-monotone.
     * @param v0 Initial velocity [units/s].
     * @param a0 Initial acceleration [units/s^2].
     * @param j0 Initial jerk [units/s^3].
     * @param sigma Snap (jerk derivative) [units/s^4].
     * @param ds Arc-length increment [units].
     * @return Smallest positive duration, or NaN when unreachable.
     */
    static double tau_for_ds(double v0, double a0, double j0, double sigma,
                              double ds) {
        if (ds <= 0.0) return 0.0;

        auto f = [&](double t) {
            return v0 * t + 0.5 * a0 * t * t
                   + (j0 / 6.0) * t * t * t
                   + (sigma / 24.0) * t * t * t * t;
        };
        auto fprime = [&](double t) {
            return v0 + a0 * t + 0.5 * j0 * t * t
                   + (sigma / 6.0) * t * t * t;
        };

        // Find bracket by doubling
        double lo = 0.0;
        double hi = std::max(ds / std::max(v0, 1e-3), 1e-6);
        const double kMaxHi = 1e6;
        while (f(hi) < ds) {
            if (fprime(hi) <= 0.0 || hi >= kMaxHi) {
                return std::numeric_limits<double>::quiet_NaN();
            }
            hi *= 2.0;
        }

        // Newton-bisection hybrid
        double tau = 0.5 * (lo + hi);
        for (int i = 0; i < 100; ++i) {
            double val = f(tau) - ds;
            double der = fprime(tau);
            if (val > 0.0) {
                hi = tau;
            } else {
                lo = tau;
            }
            double next = (std::abs(der) > 1e-14) ? tau - val / der
                                                  : 0.5 * (lo + hi);
            if (next <= lo || next >= hi) next = 0.5 * (lo + hi);
            tau = next;
            if (hi - lo < 1e-13 * (1.0 + tau)) break;
        }

        return tau;
    }

    /**
     * @brief Smallest positive time τ such that v(τ) = 0.
     *
     * Solves: (σ/6)τ³ + (j0/2)τ² + a0·τ + v0 = 0
     * Uses Newton's method with bracketing.
     *
     * Returns +∞ if v(t) stays positive for all τ > 0.
     * @param v0 Initial velocity [units/s].
     * @param a0 Initial acceleration [units/s^2].
     * @param j0 Initial jerk [units/s^3].
     * @param sigma Snap (jerk derivative) [units/s^4].
     * @return Time to reach v = 0, or +inf when v stays positive.
     */
    static double timeToStop(double v0, double a0, double j0, double sigma) {
        if (v0 <= 0.0) return 0.0;

        // f(τ) = v(τ) = v0 + a0·τ + ½·j0·τ² + (1/6)·σ·τ³
        // f'(τ) = a(τ) = a0 + j0·τ + ½·σ·τ²
        auto f = [&](double t) {
            return v0 + a0 * t + 0.5 * j0 * t * t
                   + (1.0 / 6.0) * sigma * t * t * t;
        };
        auto fprime = [&](double t) {
            return a0 + j0 * t + 0.5 * sigma * t * t;
        };

        // Find bracket where f changes sign
        double hi = 1.0;
        while (f(hi) > 0.0 && hi < 1e6) hi *= 2.0;
        if (f(hi) > 0.0) return std::numeric_limits<double>::infinity();

        double lo = 0.0;
        double tau = 0.5 * (lo + hi);
        for (int i = 0; i < 100; ++i) {
            double val = f(tau);
            double der = fprime(tau);
            if (val > 0.0) lo = tau; else hi = tau;
            double next = (std::abs(der) > 1e-14) ? tau - val / der
                                                  : 0.5 * (lo + hi);
            if (next <= lo || next >= hi) next = 0.5 * (lo + hi);
            tau = next;
            if (hi - lo < 1e-13 * (1.0 + tau)) break;
        }
        return tau;
    }

    /**
     * @brief Maximum forward distance reachable while keeping v ≥ 0.
     * @param v0 Initial velocity [units/s].
     * @param a0 Initial acceleration [units/s^2].
     * @param j0 Initial jerk [units/s^3].
     * @param sigma Snap (jerk derivative) [units/s^4].
     * @return Maximum distance reachable while v >= 0.
     */
    static double maxForwardDistance(double v0, double a0, double j0,
                                      double sigma) {
        double tStop = timeToStop(v0, a0, j0, sigma);
        if (!std::isfinite(tStop) || tStop <= 0.0)
            return std::numeric_limits<double>::infinity();
        return ds(v0, a0, j0, sigma, tStop);
    }

    /**
     * @brief Terminal arc: solve a 2-arc sequence that brings
     * (v, a, j) → (0, 0, 0) at exactly sRemaining.
     *
     * Arc 1 (SNAP): bring j to 0.
     *   σ1 = -j0 / τ1
     *   After: j=0, a1 = a0 + ½·j0·τ1, v1 = v0 + a0·τ1 + (1/3)·j0·τ1²
     *
     * Arc 2 (constant jerk jTerm): bring (v, a) → (0, 0) with j=0.
     *   τ2 = -2·v1/a1, jTerm = a1²/(2·v1)  (requires a1 < 0, v1 > 0)
     *
     * @return true if feasible, populating sigma1, tau1, jTerm, tau2.
     * @param v0 Initial velocity [units/s].
     * @param a0 Initial acceleration [units/s^2].
     * @param j0 Initial jerk [units/s^3].
     * @param sRemaining Input value.
     * @param sigmaMax Snap limit [units/s^4].
     * @param jMax Jerk limit [units/s^3].
     * @param sigma1 Input value.
     * @param tau1 Input value.
     * @param jTerm Input value.
     * @param tau2 Input value.
     */
    static bool terminalArc2(double v0, double a0, double j0, double sRemaining,
                             double sigmaMax, double jMax,
                             double& sigma1, double& tau1,
                             double& jTerm, double& tau2) {
        if (sRemaining <= 0.0) {
            sigma1 = 0; tau1 = 0; jTerm = 0; tau2 = 0;
            return true;
        }
        if (v0 <= 0.0) return false;

        // If j ≈ 0, skip arc 1 and just do arc 2
        if (std::abs(j0) < 1e-12) {
            tau1 = 0; sigma1 = 0;
            if (a0 >= 0.0 || v0 <= 0.0) return false;
            tau2 = -2.0 * v0 / a0;
            jTerm = a0 * a0 / (2.0 * v0);
            if (std::abs(jTerm) > jMax) return false;
            return tau2 > 0.0 && std::isfinite(tau2);
        }

        // Arc 1: bring j to 0.
        // σ1 = -j0/τ1, need |σ1| ≤ σMax → τ1 ≥ |j0|/σMax
        double tau1Min = std::abs(j0) / std::max(sigmaMax, 1e-12);

        // State after arc 1:
        // a1 = a0 + ½·j0·τ1
        // v1 = v0 + a0·τ1 + (1/3)·j0·τ1²
        // s1 = v0·τ1 + ½·a0·τ1² + (1/6)·j0·τ1³ - (1/24)·j0·τ1⁴

        // Arc 2 (constant jerk jTerm):
        // τ2 = -2·v1/a1, jTerm = a1²/(2·v1)
        // s2 = v1·τ2 + ½·a1·τ2² + (1/6)·jTerm·τ2³

        auto totalDistance = [&](double t1) -> double {
            double s1 = v0 * t1 + 0.5 * a0 * t1 * t1
                        + (1.0 / 6.0) * j0 * t1 * t1 * t1
                        - (1.0 / 24.0) * j0 * t1 * t1 * t1 * t1;
            double a1 = a0 + 0.5 * j0 * t1;
            double v1 = v0 + a0 * t1 + (1.0 / 3.0) * j0 * t1 * t1;
            if (a1 >= 0.0 || v1 <= 0.0)
                return std::numeric_limits<double>::infinity();
            double t2 = -2.0 * v1 / a1;
            double jt = a1 * a1 / (2.0 * v1);
            if (std::abs(jt) > jMax)
                return std::numeric_limits<double>::infinity();
            double s2 = v1 * t2 + 0.5 * a1 * t2 * t2
                        + (1.0 / 6.0) * jt * t2 * t2 * t2;
            return s1 + s2;
        };

        // Find τ1 by bisection: totalDistance(τ1) = sRemaining
        double lo = tau1Min;
        double hi = tau1Min * 2.0 + 1.0;
        for (int k = 0; k < 60 && std::isfinite(totalDistance(hi)) &&
             totalDistance(hi) > sRemaining; ++k) {
            hi *= 2.0;
        }

        double dLo = totalDistance(lo);
        double dHi = totalDistance(hi);
        if (!std::isfinite(dLo) || dLo < sRemaining) return false;
        if (!std::isfinite(dHi) || dHi > sRemaining) return false;

        // Bisect
        for (int iter = 0; iter < 80; ++iter) {
            double mid = 0.5 * (lo + hi);
            double dMid = totalDistance(mid);
            if (!std::isfinite(dMid)) { hi = mid; dHi = dMid; continue; }
            if (dMid > sRemaining) { lo = mid; dLo = dMid; }
            else { hi = mid; dHi = dMid; }
            if (hi - lo < 1e-13 * (1.0 + mid)) break;
        }

        tau1 = 0.5 * (lo + hi);
        sigma1 = -j0 / std::max(tau1, 1e-12);
        if (std::abs(sigma1) > sigmaMax) return false;

        double a1 = a0 + 0.5 * j0 * tau1;
        double v1 = v0 + a0 * tau1 + (1.0 / 3.0) * j0 * tau1 * tau1;
        if (a1 >= 0.0 || v1 <= 0.0) return false;
        tau2 = -2.0 * v1 / a1;
        jTerm = a1 * a1 / (2.0 * v1);
        if (std::abs(jTerm) > jMax) return false;

        return tau2 > 0.0 && std::isfinite(tau2);
    }

    /**
     * @brief Estimate the minimum stopping distance from (v, a, j) to (0, 0, 0).
     *
     * Uses a conservative multi-phase estimate:
     * 1. SNAP to bring j to 0 (distance ≈ v·|j|/σMax)
     * 2. Constant jerk to bring a to 0 (distance ≈ v·|a|/jMax)
     * 3. Constant -aMax deceleration to v=0 (distance ≈ v²/(2·aMax))
     * @param v0 Initial velocity [units/s].
     * @param a0 Initial acceleration [units/s^2].
     * @param j0 Initial jerk [units/s^3].
     * @param sigmaMax Snap limit [units/s^4].
     * @param jMax Jerk limit [units/s^3].
     * @param aMax Acceleration limit [units/s^2].
     * @return Minimum distance the 2-arc terminal sequence needs.
     */
    static double terminalMinDistance(double v0, double a0, double j0,
                                       double sigmaMax, double jMax,
                                       double aMax) {
        if (v0 <= 0.0) return 0.0;
        double s = 0.0;
        double v = v0, a = a0, j = j0;

        // Phase 1: bring j to 0
        if (std::abs(j) > 1e-12) {
            double tau1 = std::abs(j) / std::max(sigmaMax, 1e-12);
            double sigma = -j / std::max(tau1, 1e-12);
            s += ds(v, a, j, sigma, tau1);
            v = SnapSeg::v(v, a, j, sigma, tau1);
            a = SnapSeg::a(a, j, sigma, tau1);
            j = 0.0;
        }

        // Phase 2: bring a to 0 (if a > 0)
        if (a > 0.0) {
            double tau2 = a / std::max(jMax, 1e-12);
            s += SingularJSeg::ds(v, a, -jMax, tau2);
            v = SingularJSeg::v(v, a, -jMax, tau2);
            a = 0.0;
        }

        // Phase 3: constant deceleration at -aMax to v=0
        if (v > 0.0) {
            s += v * v / (2.0 * std::max(aMax, 1e-12));
        }

        return s;
    }

    /**
     * @brief 3-arc terminal: handles a ≥ 0 by first decelerating a to negative.
     *
     * Arc 0 (SNAP): bring j to -jMax (start decelerating).
     *   After: j=-jMax, a0' = a0 + j0·τ0 + ½·σ0·τ0², v0' = ...
     *
     * Arc 1 (SNAP): bring j from -jMax to 0 while a reaches a negative value.
     *   After: j=0, a1 < 0, v1 > 0
     *
     * Arc 2 (constant jerk jTerm): bring (v, a) → (0, 0) with j=0.
     *   τ2 = -2·v1/a1, jTerm = a1²/(2·v1)
     *
     * @return true if feasible, populating sigma0, tau0, sigma1, tau1, jTerm, tau2.
     * @param v0 Initial velocity [units/s].
     * @param a0 Initial acceleration [units/s^2].
     * @param j0 Initial jerk [units/s^3].
     * @param sRemaining Input value.
     * @param sigmaMax Snap limit [units/s^4].
     * @param jMax Jerk limit [units/s^3].
     * @param sigma0 Input value.
     * @param tau0 Input value.
     * @param sigma1 Input value.
     * @param tau1 Input value.
     * @param jTerm Input value.
     * @param tau2 Input value.
     */
    static bool terminalArc3(double v0, double a0, double j0, double sRemaining,
                             double sigmaMax, double jMax,
                             double& sigma0, double& tau0,
                             double& sigma1, double& tau1,
                             double& jTerm, double& tau2) {
        if (sRemaining <= 0.0 || v0 <= 0.0) {
            sigma0 = 0; tau0 = 0; sigma1 = 0; tau1 = 0; jTerm = 0; tau2 = 0;
            return sRemaining <= 0.0;
        }

        // Strategy: use bisection on tau0 (duration of phase 0).
        // Phase 0: SNAP to bring j to -jMax.
        //   sigma0 = (-jMax - j0) / tau0
        //   After phase 0: j = -jMax
        //   a_after0 = a0 + j0*tau0 + 0.5*sigma0*tau0²
        //   v_after0 = v0 + a0*tau0 + 0.5*j0*tau0² + (1/6)*sigma0*tau0³
        //   s_after0 = ds(v0, a0, j0, sigma0, tau0)
        //
        // Then call terminalArc2 with the state after phase 0.

        auto tryTerminal = [&](double t0, double& sTotal) -> bool {
            double sig0 = (-jMax - j0) / std::max(t0, 1e-12);
            if (std::abs(sig0) > sigmaMax) { sTotal = 0; return false; }

            double j1 = -jMax;
            double a1 = a0 + j0 * t0 + 0.5 * sig0 * t0 * t0;
            double v1 = v0 + a0 * t0 + 0.5 * j0 * t0 * t0
                        + (1.0/6.0) * sig0 * t0 * t0 * t0;
            double s1 = ds(v0, a0, j0, sig0, t0);

            if (v1 <= 0.0) { sTotal = 0; return false; }

            double sRem = sRemaining - s1;
            if (sRem <= 0.0) { sTotal = s1; return false; }

            // Now use terminalArc2 with (v1, a1, j1=-jMax)
            double sig2, t2, jt, t3;
            bool ok = terminalArc2(v1, a1, j1, sRem, sigmaMax, jMax,
                                   sig2, t2, jt, t3);
            if (!ok) { sTotal = 0; return false; }

            sTotal = s1 + (v1 * t2 + 0.5 * a1 * t2 * t2
                           + (1.0/6.0) * j1 * t2 * t2 * t2)  // s for arc 1 of terminalArc2
                     + (v1 * t3 + 0.5 * a1 * t3 * t3
                        + (1.0/6.0) * jt * t3 * t3 * t3);  // s for arc 2
            // Actually, terminalArc2 already computes the total distance
            // internally. We just need to check it matches sRem.
            // Let's store the parameters for later use.
            sigma0 = sig0;
            tau0 = t0;
            sigma1 = sig2;
            tau1 = t2;
            jTerm = jt;
            tau2 = t3;
            return true;
        };

        // Find tau0 by scanning. We want the total distance to equal sRemaining.
        // Try a range of tau0 values.
        double bestErr = 1e18;
        double bestT0 = 0;
        double sBest = 0;

        for (int k = 0; k < 100; ++k) {
            double t0 = 0.001 + 0.01 * k;  // 0.001 to 1.0
            double sTot;
            // We need to actually call terminalArc2 and check
            double sig0 = (-jMax - j0) / std::max(t0, 1e-12);
            if (std::abs(sig0) > sigmaMax) continue;

            double j1 = -jMax;
            double a1 = a0 + j0 * t0 + 0.5 * sig0 * t0 * t0;
            double v1 = v0 + a0 * t0 + 0.5 * j0 * t0 * t0
                        + (1.0/6.0) * sig0 * t0 * t0 * t0;
            double s1 = ds(v0, a0, j0, sig0, t0);
            if (v1 <= 0.0) continue;

            double sRem = sRemaining - s1;
            if (sRem <= 0.0) continue;

            double sig2, t2, jt, t3;
            bool ok = terminalArc2(v1, a1, j1, sRem, sigmaMax, jMax,
                                   sig2, t2, jt, t3);
            if (!ok) continue;

            // terminalArc2 guarantees the distance matches sRem.
            // So total distance = s1 + sRem = sRemaining. Perfect.
            sigma0 = sig0;
            tau0 = t0;
            sigma1 = sig2;
            tau1 = t2;
            jTerm = jt;
            tau2 = t3;
            return true;
        }

        (void)bestErr; (void)bestT0; (void)sBest; (void)tryTerminal;
        return false;
    }
};

// ============================================================================
// Backward compatibility aliases (deprecated)
// ============================================================================

/**
 * @deprecated Legacy third-order constant-jerk primitive. New snap-space
 * code must use `SnapSeg` or `SingularJSeg`; this wrapper exists only for
 * source compatibility with the former jerk-space API.
 */
struct BangSeg {
    static double a(double a0, double eta, double /*aStar*/, double tau) {
        return a0 + eta * tau;
    }
    static double v(double v0, double a0, double eta, double /*aStar*/,
                    double tau) {
        return v0 + a0 * tau + 0.5 * eta * tau * tau;
    }
    static double ds(double v0, double a0, double eta, double /*aStar*/,
                     double tau) {
        return v0 * tau + 0.5 * a0 * tau * tau +
               eta * tau * tau * tau / 6.0;
    }
    static double tau_for_ds(double v0, double a0, double eta,
                             double /*aStar*/, double distance) {
        return SingularJSeg::tau_for_ds(v0, a0, eta, distance);
    }
};

/**
 * @deprecated Legacy second-order constant-acceleration primitive. New
 * snap-space code must use `SnapSeg` or `SingularJSeg`.
 */
struct SingSeg {
    static double v(double v0, double aStar, double /*unused*/, double tau) {
        return v0 + aStar * tau;
    }
    static double ds(double v0, double aStar, double /*unused*/, double tau) {
        return v0 * tau + 0.5 * aStar * tau * tau;
    }
    static double tau_for_ds(double v0, double aStar, double /*unused*/,
                             double distance) {
        if (distance <= 0.0) return 0.0;
        if (std::abs(aStar) <= 1e-14) {
            return v0 > 0.0 ? distance / v0
                             : std::numeric_limits<double>::quiet_NaN();
        }
        const double discriminant = v0 * v0 + 2.0 * aStar * distance;
        if (discriminant < 0.0) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        const double root = std::sqrt(discriminant);
        const double first = (-v0 + root) / aStar;
        const double second = (-v0 - root) / aStar;
        if (first >= 0.0) return first;
        if (second >= 0.0) return second;
        return std::numeric_limits<double>::quiet_NaN();
    }
};

/**
 * @brief Closed-form braking distance estimate (snapspace).
 *
 * Estimates the distance to bring (v, a, j) → (0, 0, 0).
 *
 * @param v Current velocity [units/s].
 * @param a Current acceleration [units/s^2].
 * @param j Current jerk [units/s^3].
 * @param sigmaMax Snap limit [units/s^4].
 * @param jMax Jerk limit [units/s^3].
 * @param aMax Acceleration limit [units/s^2].
 * @return Estimated braking distance [units].
 */
inline double brake_distance(double v, double a, double j,
                              double sigmaMax, double jMax, double aMax) {
    return SnapSeg::terminalMinDistance(v, a, j, sigmaMax, jMax, aMax);
}

/**
 * @deprecated Old jerkspace brake_distance signature.
 * @param v Current velocity [units/s].
 * @param a_star Deceleration level [units/s^2].
 * @param eta_min Lower jerk level bound (unused).
 * @param eta_max Upper jerk level bound (unused).
 * @return Estimated braking distance v²/(2·a*).
 */
inline double brake_distance(double v, double a_star,
                              double eta_min, double eta_max) {
    if (v <= 0.0) return 0.0;
    a_star = std::max(std::abs(a_star), 1e-12);
    return v * v / (2.0 * a_star);
}

// ============================================================================
// Golden Section Search (for minimizing J(a*))
// ============================================================================

/**
 * @brief Golden section search for the minimum of a unimodal function.
 *
 * @param f Function to minimize (must be unimodal on [a, b])
 * @param a Left bracket
 * @param b Right bracket
 * @param tol Tolerance on the bracket width
 * @return Pair (argmin, fmin)
 */
inline std::pair<double, double> goldenSection(
    const std::function<double(double)>& f,
    double a, double b, double tol = 1e-8) {
    const double gr = (std::sqrt(5.0) + 1.0) / 2.0;  // golden ratio ≈ 1.618
    double c = b - (b - a) / gr;
    double d = a + (b - a) / gr;
    double fc = f(c);
    double fd = f(d);

    for (int iter = 0; iter < 100 && (b - a) > tol; ++iter) {
        if (fc < fd) {
            b = d;
            d = c;
            fd = fc;
            c = b - (b - a) / gr;
            fc = f(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + (b - a) / gr;
            fd = f(d);
        }
    }
    double xopt = (a + b) / 2.0;
    return {xopt, f(xopt)};
}

// ============================================================================
// Section 7: Weighted Switching Structure (WSS)
// ============================================================================

/**
 * @brief Weighted switching structure — the output representation.
 *
 * Stores the arc list and provides exact analytic sampling of
 * position, velocity, acceleration, and jerk at any time t.
 *
 * All BANG and SINGULAR arcs are sampled in closed form (polynomial
 * evaluation + one NURBS evaluation). WALL arcs use precomputed
 * quadrature tables.
 *
 * Implements the AnalyticalTrajectorySource interface for compatibility
 * with TrajectorySampler and MotionPlan.
 */
template<size_t Dim, typename T = double>
class WeightedSwitchingStructure : public AnalyticalTrajectorySource<Dim, T> {
public:
    using Path = PathAdapter<Dim, T>;
    using Arc = WeightedArc;

    /**
     * @brief Construct the WSS from a path and arc list.
     *
     * The WSS keeps the path alive via shared_ptr, eliminating the
     * lifetime hazard of the previous const-reference design.
     *
     * @param path The path (shared ownership)
     * @param arcs The weighted arcs (the solution)
     * @param w The cost weights used
     * @param evaluator The constraint evaluator (for velocity limit
     *                  queries during sampling)
     * @param optimalAStar The optimal singular acceleration level found by
     *                     the solver (used by optimalAStar())
     */
    WeightedSwitchingStructure(
        std::shared_ptr<const Path> path,
        std::vector<Arc> arcs,
        CostWeights w,
        ConstraintEvaluator<Dim, T> evaluator,
        double optimalAStar = 0.0)
        : pathPtr_(std::move(path))
        , arcs_(std::move(arcs))
        , w_(w)
        , evaluator_(std::move(evaluator))
        , optimalAStar_(optimalAStar) {

        // Use pre-computed t0 and duration from the solver.
        // Recompute total time from the arc list.
        totalTime_ = 0.0;
        double tAccum = 0.0;
        for (auto& arc : arcs_) {
            arc.t0 = tAccum;
            // Only recompute durations for WALL arcs (which need the
            // velocity-limit quadrature). For SNAP and SINGULAR arcs,
            // trust the solver's computed duration — recomputing via
            // tau_for_ds can find the wrong root when velocity goes
            // negative during deceleration arcs.
            if (arc.type == WeightedArcType::WALL) {
                arc.duration = computeArcDuration(arc);
            }
            tAccum += arc.duration;
        }
        totalTime_ = tAccum;
    }

    // --- AnalyticalTrajectorySource interface ---

    T totalTime() const override { return static_cast<T>(totalTime_); }
    T totalLength() const override { return pathPtr_->totalLength(); }

    /**
     * @brief Compute the time at which the trajectory reaches arc length s.
     *
     * Inverts each arc's s(t) relation exactly (BANG/SINGULAR via closed-form
     * polynomials, WALL via the velocity-limit quadrature).
     * @param s_query Input value.
     * @return Time [s] at which the given arc length is reached.
     */
    T timeAtArcLength(T s_query) const override {
        double s = static_cast<double>(s_query);
        if (arcs_.empty()) return T(0);
        // Binary search for the first arc with s1 >= s. The arcs tile the
        // path consecutively (a forward-moving trajectory), so the s1
        // sequence is non-decreasing — zero-length dwells share their
        // position key, which the partition point tolerates. This finds
        // exactly the arc the former linear scan would return.
        std::size_t lo = 0, hi = arcs_.size();
        while (lo < hi) {
            const std::size_t mid = (lo + hi) / 2;
            if (arcs_[mid].s1 < s) lo = mid + 1;
            else hi = mid;
        }
        if (lo < arcs_.size()) {
            const auto& arc = arcs_[lo];
            if (arc.type == WeightedArcType::DWELL) {
                return static_cast<T>(arc.t0);
            }
            return static_cast<T>(arc.t0 + invertNonzeroArcAtPosition(arc, s));
        }
        return static_cast<T>(totalTime_);
    }

    /**
     * @brief Side-aware time queries: exact at dwell boundaries.
     */
    T timeAtArcLengthLeft(T s_query) const override {
        const double q = static_cast<double>(s_query);
        if (arcs_.empty()) return T(0);
        const double eps = std::max(
            1e-12, static_cast<double>(this->totalLength()) * 1e-12);
        if (q <= eps) return T(0);
        // Binary search for the first arc with s1 >= q - eps, then scan
        // forward with the original windowed condition. Arcs before the
        // partition point have s1 < q - eps and so fail q <= s1 + eps —
        // they can never match, hence skipping them is exact. The forward
        // scan only traverses the local dwell cluster before the matching
        // nonzero-length arc.
        std::size_t lo = 0, hi = arcs_.size();
        while (lo < hi) {
            const std::size_t mid = (lo + hi) / 2;
            if (arcs_[mid].s1 < q - eps) lo = mid + 1;
            else hi = mid;
        }
        for (std::size_t i = lo; i < arcs_.size(); ++i) {
            const auto& arc = arcs_[i];
            if (arc.s1 > arc.s0 + eps && q >= arc.s0 - eps &&
                q <= arc.s1 + eps) {
                return static_cast<T>(arc.t0 +
                                      invertNonzeroArcAtPosition(arc, q));
            }
            // Once s0 passes q + eps the window can never match again
            // (s0 is non-decreasing along the consecutive tiling).
            if (arc.s0 > q + eps) break;
        }
        // Beyond the last nonzero-progress motion: return its end time
        // (this excludes trailing dwells). Scan backwards — the first
        // nonzero-length arc from the end is the last one overall.
        for (std::size_t i = arcs_.size(); i-- > 0;) {
            if (arcs_[i].s1 > arcs_[i].s0 + eps)
                return static_cast<T>(arcs_[i].t0 + arcs_[i].duration);
        }
        return T(0);
    }

    /**
     * @brief Side-aware time queries: exact at dwell boundaries.
     */
    T timeAtArcLengthRight(T s_query) const override {
        const double q = static_cast<double>(s_query);
        if (arcs_.empty()) return T(0);
        const double eps = std::max(
            1e-12, static_cast<double>(this->totalLength()) * 1e-12);
        if (q <= eps) {
            double t = 0.0;
            for (const auto& arc : arcs_) {
                if (std::abs(arc.s0) <= eps && std::abs(arc.s1) <= eps) {
                    t = std::max(t, arc.t0 + arc.duration);
                } else {
                    break;
                }
            }
            return static_cast<T>(t);
        }
        // Same binary-search + local scan acceleration as
        // timeAtArcLengthLeft — exact because arcs before the partition
        // point cannot satisfy the window condition.
        std::size_t lo = 0, hi = arcs_.size();
        while (lo < hi) {
            const std::size_t mid = (lo + hi) / 2;
            if (arcs_[mid].s1 < q - eps) lo = mid + 1;
            else hi = mid;
        }
        for (std::size_t i = lo; i < arcs_.size(); ++i) {
            const auto& arc = arcs_[i];
            if (arc.s1 > arc.s0 + eps && q >= arc.s0 - eps &&
                q <= arc.s1 + eps) {
                double t = arc.t0 + invertNonzeroArcAtPosition(arc, q);
                if (std::abs(q - arc.s1) <= eps) {
                    for (std::size_t j = i + 1; j < arcs_.size(); ++j) {
                        const auto& nx = arcs_[j];
                        if (std::abs(nx.s0 - q) <= eps &&
                            std::abs(nx.s1 - q) <= eps) {
                            t = std::max(t, nx.t0 + nx.duration);
                        } else {
                            break;
                        }
                    }
                }
                return static_cast<T>(t);
            }
            if (arc.s0 > q + eps) break;
        }
        return static_cast<T>(totalTime_);
    }

    bool hasSideAwareTimeAtArcLength() const override { return true; }

    Vec<Dim, T> position(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        auto eval = pathPtr_->evaluateAtArcLength(static_cast<T>(s));
        return eval.position;
    }

    Vec<Dim, T> velocity(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        auto eval = pathPtr_->evaluateAtArcLength(static_cast<T>(s));
        // qdot = T * v (tangent * path velocity)
        Vec<Dim, T> result;
        for (size_t i = 0; i < Dim; ++i)
            result[i] = eval.tangent[i] * static_cast<T>(v);
        return result;
    }

    Vec<Dim, T> acceleration(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        auto eval = pathPtr_->evaluateAtArcLength(static_cast<T>(s));
        // qddot = κ⃗ * v² + T * a (curvature * v² + tangent * a)
        Vec<Dim, T> result;
        for (size_t i = 0; i < Dim; ++i) {
            result[i] = eval.normal[i] * eval.curvature * static_cast<T>(v * v)
                      + eval.tangent[i] * static_cast<T>(a);
        }
        return result;
    }

    T arcLength(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        return static_cast<T>(s);
    }

    T pathVelocity(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        return static_cast<T>(v);
    }

    T pathAcceleration(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        return static_cast<T>(a);
    }

    T pathJerk(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        return static_cast<T>(eta);
    }

    T curvature(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        return pathPtr_->curvatureAtArcLength(static_cast<T>(s));
    }

    SourceReference sourceRef(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        return pathPtr_->sourceRefAtArcLength(static_cast<T>(s));
    }

    size_t segmentIndex(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        auto eval = pathPtr_->evaluateAtArcLength(static_cast<T>(s));
        return eval.segmentIndex;
    }

    T segmentParameter(T t) const override {
        auto [arcIdx, tau, s, v, a, eta] = locateAndState(t);
        auto eval = pathPtr_->evaluateAtArcLength(static_cast<T>(s));
        return eval.localParameter;
    }

    const char* representationName() const override {
        return "WeightedSwitchingStructure";
    }

    ProfileDerivativeOrder derivativeOrder() const override {
        return ProfileDerivativeOrder::Snap;
    }

    // --- Accessors ---

    const std::vector<Arc>& arcs() const { return arcs_; }
    const CostWeights& weights() const { return w_; }
    double costValue() const { return costValue_; }
    void setCostValue(double J) { costValue_ = J; }

    /**
     * @brief The optimal singular acceleration level a* found by the solver.
     * @return Optimal jerk level of the solution.
     */
    double optimalAStar() const { return optimalAStar_; }

    /**
     * Exact start state encoded by the first stored arc.
     * @return Initial (s, v, a, j) state, or a zero state when empty.
     */
    WeightedState startState() const {
        if (arcs_.empty()) return {};
        const auto& arc = arcs_.front();
        return {arc.s0, arc.v0, arc.a0, arc.j0};
    }

    /**
     * Exact terminal state encoded by the final stored arc.
     * @return Final (s, v, a, j) state, or a zero state when empty.
     */
    WeightedState endState() const {
        if (arcs_.empty()) return {};
        const auto& arc = arcs_.back();
        return {arc.s1, arc.v1, arc.a1, arc.j1};
    }

    /**
     * @brief Sample the WSS at uniform arc-length intervals to produce
     *        a tabulated SampledVelocityProfile.
     *
     * @param numSamples Number of sample points along the path.
     * @param startAcceleration Initial acceleration at the path start.
     * @return A sampled velocity profile compatible with the tabulated API.
     */
    SampledVelocityProfile toVelocityProfile(
        size_t numSamples,
        T startAcceleration = T(0)) const {
        SampledVelocityProfile profile;
        T pathLength = totalLength();
        if (pathLength <= T(0) || numSamples < 2) return profile;

        T ds = pathLength / T(numSamples - 1);
        profile.reserve(numSamples);

        for (size_t i = 0; i < numSamples; ++i) {
            T s = std::min(T(i) * ds, pathLength);

            // Find time at this arc length using the exact WSS mapping
            T t = timeAtArcLength(s);

            // Sample state from WSS
            T v = pathVelocity(t);
            T a = pathAcceleration(t);
            T j = pathJerk(t);

            VelocityProfilePoint pt;
            pt.arcLength = static_cast<double>(s);
            pt.velocity = static_cast<double>(v);
            // The WSS has an exact stored initial state. Do not replace it
            // with an API compatibility argument that may disagree with the
            // trajectory that was actually solved.
            (void)startAcceleration;
            pt.acceleration = static_cast<double>(a);
            pt.jerk = static_cast<double>(j);
            pt.time = static_cast<double>(t);

            const auto type = arcTypeAt(t);
            if (type == WeightedArcType::DWELL) {
                pt.limitedBy = VelocityProfilePoint::LimitType::None;
            } else if (type == WeightedArcType::WALL) {
                pt.limitedBy = VelocityProfilePoint::LimitType::Curvature;
            } else if (std::abs(j) > T(1e-10)) {
                pt.limitedBy = VelocityProfilePoint::LimitType::Jerk;
            } else if (std::abs(a) > T(1e-10)) {
                pt.limitedBy = a > T(0)
                    ? VelocityProfilePoint::LimitType::ForwardAccel
                    : VelocityProfilePoint::LimitType::BackwardDecel;
            } else {
                pt.limitedBy = VelocityProfilePoint::LimitType::None;
            }

            profile.addPoint(pt);
        }

        return profile;
    }

    /**
     * @brief The arc type active at time t.
     * @param t Time [s].
     * @return Arc type at @p t (SINGULAR when the structure is empty).
     */
    WeightedArcType arcTypeAt(T t) const {
        double tD = static_cast<double>(t);
        if (arcs_.empty()) return WeightedArcType::SINGULAR;

        size_t lo = 0, hi = arcs_.size();
        while (lo < hi) {
            size_t mid = (lo + hi) / 2;
            if (arcs_[mid].t0 + arcs_[mid].duration < tD)
                lo = mid + 1;
            else
                hi = mid;
        }
        size_t idx = std::min(lo, arcs_.size() - 1);
        return arcs_[idx].type;
    }

    /**
     * Access the path (kept alive by the WSS).
     * @return Path the structure was built for.
     */
    std::shared_ptr<const Path> path() const { return pathPtr_; }

private:
    std::shared_ptr<const Path> pathPtr_;
    std::vector<Arc> arcs_;
    CostWeights w_;
    ConstraintEvaluator<Dim, T> evaluator_;
    double totalTime_ = 0.0;
    double costValue_ = 0.0;
    double optimalAStar_ = 0.0;

    /**
     * @brief Locate the arc containing time t and compute the full state.
     *
     * @return Tuple (arcIdx, tau, s, v, a, j) where tau = t - arc.t0
     *         and j is the jerk (snapspace 4D state).
     */
    std::tuple<size_t, double, double, double, double, double>
    locateAndState(T t_query) const {
        double t = static_cast<double>(t_query);
        if (arcs_.empty()) return {0, 0, 0, 0, 0, 0};

        // Binary search for the arc containing t
        size_t lo = 0, hi = arcs_.size();
        while (lo < hi) {
            size_t mid = (lo + hi) / 2;
            if (arcs_[mid].t0 + arcs_[mid].duration < t)
                lo = mid + 1;
            else
                hi = mid;
        }
        size_t idx = std::min(lo, arcs_.size() - 1);

        const auto& arc = arcs_[idx];
        double tau = t - arc.t0;
        if (tau < 0.0) tau = 0.0;
        if (tau > arc.duration) tau = arc.duration;

        // Compute state at tau using closed-form snapspace arc formulas
        double s, v, a, jerk;
        if (arc.type == WeightedArcType::DWELL) {
            // DWELL: v=0, a=0, j=0, s=const
            s = arc.s0;
            v = 0.0;
            a = 0.0;
            jerk = 0.0;
        } else if (arc.type == WeightedArcType::SINGULAR) {
            // SINGULAR: constant jerk j*
            jerk = arc.j_star;
            a = SingularJSeg::a(arc.a0, arc.j_star, tau);
            v = SingularJSeg::v(arc.v0, arc.a0, arc.j_star, tau);
            s = arc.s0 + SingularJSeg::ds(arc.v0, arc.a0, arc.j_star, tau);
        } else if (arc.type == WeightedArcType::WALL) {
            // WALL: follow the velocity-limit curve exactly.
            s = wallTimeToS(arc, tau);
            v = wallVelocityLimit(s);
            a = wallAcceleration(s);
            jerk = wallJerk(s);
        } else {
            // SNAP_PLUS or SNAP_MINUS: constant snap σ
            double sigma = arc.sigma;
            jerk = SnapSeg::j(arc.j0, sigma, tau);
            a = SnapSeg::a(arc.a0, arc.j0, sigma, tau);
            v = SnapSeg::v(arc.v0, arc.a0, arc.j0, sigma, tau);
            s = arc.s0 + SnapSeg::ds(arc.v0, arc.a0, arc.j0, sigma, tau);
        }

        return {idx, tau, s, v, a, jerk};
    }

    /**
     * @brief Invert one nonzero-progress arc at arc length s.
     * @param arc Arc to invert (must have s1 > s0).
     * @param s   Arc length within the arc.
     * @return Elapsed time from the arc start.
     */
    double invertNonzeroArcAtPosition(const Arc& arc, double s) const {
        double dsLocal = s - arc.s0;
        dsLocal = std::clamp(dsLocal, 0.0, arc.s1 - arc.s0);
        if (arc.type == WeightedArcType::WALL) {
            return wallDuration(arc.s0, arc.s0 + dsLocal);
        }
        if (dsLocal >= arc.s1 - arc.s0 - 1e-13 * (1.0 + arc.length())) {
            return arc.duration;
        }
        // A stored trajectory is forward-moving by construction. Bisection
        // over its known duration is therefore monotone and avoids
        // quartic/cubic roots beyond a deceleration arc.
        double lo = 0.0;
        double hi = arc.duration;
        for (int iter = 0; iter < 100; ++iter) {
            const double mid = 0.5 * (lo + hi);
            const double distance =
                arc.type == WeightedArcType::SINGULAR
                    ? SingularJSeg::ds(arc.v0, arc.a0, arc.j_star, mid)
                    : SnapSeg::ds(arc.v0, arc.a0, arc.j0, arc.sigma, mid);
            if (distance < dsLocal) lo = mid;
            else hi = mid;
            if (hi - lo <= 1e-13 * (1.0 + arc.duration)) break;
        }
        return 0.5 * (lo + hi);
    }

    /**
     * @brief Compute the duration of an arc (time span).
     */
    double computeArcDuration(const Arc& arc) const {
        if (arc.type == WeightedArcType::DWELL) {
            return arc.duration;  // dwell time is pre-set
        }
        double ds = arc.s1 - arc.s0;
        if (ds <= 0.0) return 0.0;

        if (arc.type == WeightedArcType::SINGULAR) {
            return SingularJSeg::tau_for_ds(arc.v0, arc.a0, arc.j_star, ds);
        } else if (arc.type == WeightedArcType::WALL) {
            return wallDuration(arc.s0, arc.s1);
        } else {
            // SNAP_PLUS or SNAP_MINUS
            return SnapSeg::tau_for_ds(arc.v0, arc.a0, arc.j0, arc.sigma, ds);
        }
    }

    /**8-point Gauss-Legendre quadrature for ∫_{s0}^{s1} 1/v_lim(s) ds. */
    double wallDuration(double s0, double s1) const {
        const double mid = 0.5 * (s0 + s1);
        const double half = 0.5 * (s1 - s0);
        const std::array<double, 4> nodes = {
            0.9602898564975363,
            0.7966664774136268,
            0.5255324099163290,
            0.1834346424956498
        };
        const std::array<double, 4> weights = {
            0.1012285362903763,
            0.2223810344533745,
            0.3137066458778873,
            0.3626837833783620
        };
        double sum = 0.0;
        for (size_t i = 0; i < nodes.size(); ++i) {
            double x = nodes[i];
            double w = weights[i];
            double sPlus = mid + half * x;
            double sMinus = mid - half * x;
            double vPlus = wallVelocityLimit(sPlus);
            double vMinus = wallVelocityLimit(sMinus);
            sum += w * (1.0 / std::max(vPlus, 1e-12) +
                        1.0 / std::max(vMinus, 1e-12));
        }
        return half * sum;
    }

    /**
     * Invert the wall time integral: find s in [arc.s0, arc.s1] such that
     * ∫_{arc.s0}^{s} 1/v_lim(σ) dσ = tau.
     */
    double wallTimeToS(const Arc& arc, double tau) const {
        double s0 = arc.s0;
        double s1 = arc.s1;
        double tTotal = wallDuration(s0, s1);
        if (tTotal <= 0.0 || tau <= 0.0) return s0;
        if (tau >= tTotal) return s1;

        double lo = s0, hi = s1;
        for (int iter = 0; iter < 80; ++iter) {
            double mid = 0.5 * (lo + hi);
            double tMid = wallDuration(s0, mid);
            if (tMid < tau) {
                lo = mid;
            } else {
                hi = mid;
            }
            if (hi - lo < 1e-13 * (1.0 + std::abs(mid))) break;
        }
        return 0.5 * (lo + hi);
    }

    /**Velocity limit at arc length s. */
    double wallVelocityLimit(double s) const {
        return static_cast<double>(
            evaluator_.velocityLimit(static_cast<T>(s), *pathPtr_));
    }

    /**Wall acceleration a = v * dv_lim/ds. */
    double wallAcceleration(double s) const {
        const double eps = 1e-6;
        double vL = wallVelocityLimit(s - eps);
        double vC = wallVelocityLimit(s);
        double vR = wallVelocityLimit(s + eps);
        double dvds = (vR - vL) / (2.0 * eps);
        double a = vC * dvds;

        return a;
    }

    /**
     * Wall jerk j = v * da/ds, evaluated consistently with the wall's
     * finite-difference derivative model. No feasibility clamp is applied.
     */
    double wallJerk(double s) const {
        const double eps = 1e-5;
        const double aL = wallAcceleration(s - eps);
        const double aR = wallAcceleration(s + eps);
        return wallVelocityLimit(s) * (aR - aL) / (2.0 * eps);
    }
};

// ============================================================================
// Section 6: The Solver
// ============================================================================

/**
 * @brief Weighted time-energy solver.
 *
 * Solves the weighted-cost optimal control problem by:
 * 1. Golden-section search over a* (singular acceleration level)
 * 2. For each a*, forward state-machine simulation producing arcs
 * 3. Closed-form cost evaluation J(a*)
 *
 * The state machine control law (from Pontryagin analysis):
 * - a < a* → η = +η_max (BANG_PLUS)
 * - a > a* → η = -η_max (BANG_MINUS)
 * - a ≈ a* → η = 0 (SINGULAR)
 * - v ≥ v_wall → follow wall (WALL)
 *
 * Braking is initiated when the remaining distance equals the closed-form
 * braking distance brake_distance(v, a*, η_min, η_max).
 */
template<size_t Dim, typename T = double>
class WeightedTimeEnergySolver {
public:
    using Path = PathAdapter<Dim, T>;
    using Limits = KinematicLimits<Dim, T>;
    using Evaluator = ConstraintEvaluator<Dim, T>;
    using Arc = WeightedArc;
    using WSS = WeightedSwitchingStructure<Dim, T>;

    /**
     * @brief Constructor.
     * @param path The path to profile
     * @param limits Kinematic limits
     * @param w Cost weights
     * @param feedRate Feed rate
     */
    WeightedTimeEnergySolver(const Path& path, Limits limits,
                              CostWeights w, T feedRate)
        : path_(path)
        , limits_(std::move(limits))
        , w_(w)
        , feedRate_(feedRate)
        , evaluator_(limits_, feedRate) {
        sTotal_ = static_cast<double>(path_.totalLength());
    }

    /**
     * @brief Solve the weighted-cost problem (snapspace).
     *
     * Optimizes over j* (singular jerk level) using golden-section search.
     *
     * @param startVelocity Initial velocity (default 0)
     * @param endVelocity Final velocity (default 0)
     * @param constraintCacheSize Number of grid points for the constraint cache
     * @return Vector of weighted arcs (the solution)
     */
    std::vector<Arc> solve(T startVelocity = T(0),
                            T endVelocity = T(0),
                            size_t constraintCacheSize = 200) {
        v0_ = static_cast<double>(startVelocity);
        vf_ = static_cast<double>(endVelocity);
        constraintCacheSize_ = std::max(constraintCacheSize, size_t(10));
        // Reuse intervalBound()'s envelope + bounds when fresh — the
        // certified envelope is resolution-independent, so the former
        // grid-size equality condition is gone.
        const bool haveBounds = intervalBoundsValid_;
        intervalBoundsValid_ = false;
        if (!haveBounds) {
            buildConstraintCache();
        } else {
            // The cache was built by intervalBound() before vf_ was
            // known — patch the terminal corner stamp so look-ahead
            // consumers see the real end velocity.
            for (auto it = corners_.rbegin(); it != corners_.rend(); ++it) {
                if (std::abs(it->first - sTotal_) < 1e-6) {
                    it->second = vf_;
                    break;
                }
            }
        }

        const auto vLimit = [this](double s) {
            return velocityLimitAt(s);
        };
        auto result = optimizePulsePlan(
            vLimit, v0_, vf_, haveBounds ? &lastIntervalBounds_ : nullptr,
            /*envelopeTrusted=*/true);

        arcs_ = std::move(result.arcs);
        lastCost_ = result.cost;
        lastS_ = result.finalS;
        lastV_ = result.finalV;
        lastFailure_ = result.failureReason;
        lastJStar_ = 0.0;
        for (const auto& arc : arcs_) {
            lastJStar_ = std::max(lastJStar_, std::abs(arc.j0));
            lastJStar_ = std::max(lastJStar_, std::abs(arc.j1));
        }
        if (!result.feasible) arcs_.clear();
        return arcs_;

        // Historical heuristic retained only for source archaeology. The
        // exact pulse kernel above is the sole compiled implementation.
    #if 0
        v0_ = static_cast<double>(startVelocity);
        vf_ = static_cast<double>(endVelocity);
        constraintCacheSize_ = std::max(constraintCacheSize, size_t(10));

        buildConstraintCache();

        // Estimate max reachable jerk
        double jMax = estimateMaxReachableJerk();

        // Golden-section search over j* ∈ (0, jMax]
        auto J = [this](double j_star) {
            return simulateAndCost(j_star, /*record=*/false);
        };

        double jLo = 1e-6 * jMax;
        double jHi = jMax;

        // Coarse log-spaced grid scan
        const int coarseN = 17;
        double jBest = jLo;
        double JBest = std::numeric_limits<double>::infinity();
        for (int i = 0; i < coarseN; ++i) {
            double t = static_cast<double>(i) / (coarseN - 1.0);
            double j = jLo * std::pow(jHi / jLo, t);
            double Ji = simulateAndCost(j, /*record=*/false);
            if (Ji < JBest) {
                JBest = Ji;
                jBest = j;
            }
        }

        // Golden-section in the two cells surrounding the best grid point.
        double cellLo = std::max(jLo, jBest * std::pow(jHi / jLo, -1.0 / (coarseN - 1.0)));
        double cellHi = std::min(jHi, jBest * std::pow(jHi / jLo,  1.0 / (coarseN - 1.0)));
        if (cellLo >= cellHi) { cellLo = jLo; cellHi = jHi; }

        double tol = std::max(1e-6 * jMax, 0.01);
        auto [jOpt, Jmin] = goldenSection(J, cellLo, cellHi, tol);

        // The endpoint jHi can be optimal for w_j = 0, w_a = 0 (time-optimal).
        if (jOpt < jHi) {
            double Jhi = simulateAndCost(jHi, /*record=*/false);
            if (Jhi < Jmin) {
                jOpt = jHi;
                Jmin = Jhi;
            }
        }

        // Rebuild the optimal arc list
        arcs_.clear();
        double Jfinal = simulateAndCost(jOpt, /*record=*/true);

        // Coalesce consecutive arcs with identical type/sigma/j_star
        std::vector<Arc> coalesced;
        coalesced.reserve(arcs_.size());
        for (auto& arc : arcs_) {
            bool canCoalesce = false;
            if (!coalesced.empty() &&
                coalesced.back().type == arc.type &&
                coalesced.back().sigma == arc.sigma &&
                coalesced.back().j_star == arc.j_star &&
                std::abs(coalesced.back().s1 - arc.s0) < 1e-12) {
                if (arc.type == WeightedArcType::SNAP_PLUS ||
                    arc.type == WeightedArcType::SNAP_MINUS) {
                    // For SNAP arcs, check j0 continuity:
                    // j1 of previous = j0_prev + sigma * dur_prev
                    // must equal j0 of current
                    double j1Prev = coalesced.back().j0 +
                                    coalesced.back().sigma *
                                    coalesced.back().duration;
                    canCoalesce = (std::abs(j1Prev - arc.j0) < 1.0);
                } else {
                    // WALL and SINGULAR: safe to coalesce
                    canCoalesce = true;
                }
            }
            if (canCoalesce) {
                coalesced.back().s1 = arc.s1;
                coalesced.back().duration += arc.duration;
            } else {
                coalesced.push_back(std::move(arc));
            }
        }
        arcs_ = std::move(coalesced);

        (void)Jfinal;

        // Feasibility check: reject if the solver cannot satisfy the boundary
        // conditions. Two cases:
        // 1. vf > 0 (flying end): the solver must reach v ≈ vf. If the residual
        //    is large, the boundary is physically impossible → reject.
        // 2. vf ≈ 0 (rest end): the solver may have a small residual due to
        //    discretization. Only reject if it also didn't reach the end of
        //    the path (the solver got stuck or stopped early).
        if (vf_ > 1e-3) {
            // Flying end: check terminal velocity residual
            if (std::abs(lastV_ - vf_) > 5.0) {
                arcs_.clear();
                return arcs_;
            }
        } else {
            // Rest end: only reject if solver didn't reach the end
            if (lastS_ < sTotal_ - 1e-6) {
                arcs_.clear();
                return arcs_;
            }
        }

        return arcs_;
    #endif
    }

    /**
     * @brief Get the achieved cost value.
     * @return Weighted cost J of the last solution.
     */
    double costValue() const { return lastCost_; }

    /**
     * @brief Get the optimal j* found by the solver.
     * @return Optimal jerk level j*.
     */
    double optimalJStar() const { return lastJStar_; }

    /**
     * Whether the latest `solve()` call reached all requested boundaries.
     * @return true when arcs were produced and no failure was recorded.
     */
    bool feasible() const { return arcs_.size() > 0 && lastFailure_.empty(); }

    /**
     * Empty on success; otherwise explains why `solve()` returned no arcs.
     * @return Failure description (empty on success).
     */
    const std::string& failureReason() const { return lastFailure_; }

    /**
     * @deprecated Use optimalJStar() instead. Returns j* clamped to aMax
     * for backward compatibility with callers expecting an acceleration-like
     * value bounded by aMax.
     * @return j* clamped to the path acceleration limit.
     */
    double optimalAStar() const {
        double aMax = static_cast<double>(limits_.path.maxPathAcceleration);
        return std::min(lastJStar_, aMax);
    }

    /**
     * @brief Get the total traversal time of the solution.
     * @return Total duration [s].
     */
    double totalTime() const {
        if (arcs_.empty()) return 0.0;
        double t = 0.0;
        for (const auto& arc : arcs_)
            t += arc.duration;
        return t;
    }

    /**
     * @brief Get the constraint evaluator.
     * @return Constraint evaluator in use.
     */
    const Evaluator& evaluator() const { return evaluator_; }

    /**
     * @brief Velocity envelope over the whole path.
     *
     * Builds the constraint cache and runs the same globalBounds
     * computation solve() uses, storing the result for
     * boundaryTransitionFeasible() and returning its velocity entry:
     * the interval-minimum feasible speed. Split-point boundary
     * velocities are clamped to the interval bounds of BOTH adjacent
     * pieces, so each sub-solve's boundary stays inside the envelope
     * it computes.
     */
    double intervalBound(
        size_t constraintCacheSize = 200,
        double entryCap = std::numeric_limits<double>::infinity(),
        double exitCap = std::numeric_limits<double>::infinity()) {
        constraintCacheSize_ = std::max(constraintCacheSize, size_t(10));
        buildConstraintCache();
        const auto vLimit = [this](double s) {
            return velocityLimitAt(s);
        };
        // Attainable boundary speeds are capped by BOTH the explicit
        // request and the velocity-limit dip at each interval end:
        // interior-min splits sit at dips, so an auto crossing can
        // never exceed the endpoint limit either. Tightening the caps
        // with vLimit extends the transition-consistency check to
        // auto-bounded pieces — a bound pair that cannot service the
        // crossing the dips imply would only get equalized down.
        lastIntervalBounds_ = globalBounds(
            vLimit, sTotal_,
            std::min(entryCap, vLimit(0.0)),
            std::min(exitCap, vLimit(sTotal_)),
            /*envelopeTrusted=*/true);
        // solve() reuses this cache + bounds when called at the same
        // grid size, halving the split-solve cost per piece.
        intervalBoundsValid_ = true;
        cacheGridSize_ = constraintCacheSize_;
        // The stored bounds exclude the enforced endpoints (a pulse owns
        // the open interval, the boundary speed owns the split point),
        // but split-boundary clamping must still see a dip sitting
        // exactly at a split — return the inclusive minimum instead.
        return std::min({lastIntervalBounds_.velocity,
                         vLimit(0.0), vLimit(sTotal_)});
    }

    /**
     * @brief Whether a v0 -> vf transition fits `length` under the
     * bounds computed by the last intervalBound() call.
     *
     * Mirrors the two feasibility gates in buildPulsePlan: both
     * boundary velocities inside the envelope and the peak-transition
     * distance not exceeding the piece length.
     */
    bool boundaryTransitionFeasible(double v0, double vf,
                                    double length) const {
        const auto& bounds = lastIntervalBounds_;
        if (v0 < 0.0 || vf < 0.0 ||
            v0 > bounds.velocity + 1e-10 ||
            vf > bounds.velocity + 1e-10 ||
            !(bounds.velocity > 0.0)) {
            return false;
        }
        const double peak = std::max(v0, vf);
        return minimumDistanceForPeak(peak, v0, vf, bounds) <=
               length + 1e-9;
    }

    /**
     * @brief Distance feasibility of a v0 → vf transition over `length`
     *        under the last intervalBound() bounds — WITHOUT the
     *        interval velocity-minimum cap.
     *
     * The time-optimal sweep lets boundary speeds and pulse peaks exceed
     * the interval minimum of the velocity envelope (the envelope is
     * verified pointwise by the caller), so only the
     * acceleration/jerk/snap-limited transition distance gates here.
     */
    bool transitionDistanceFeasible(double v0, double vf,
                                    double length) const {
        const auto& bounds = lastIntervalBounds_;
        if (v0 < 0.0 || vf < 0.0 ||
            !(bounds.acceleration > 0.0) || !(bounds.jerk > 0.0) ||
            !(bounds.snap > 0.0)) {
            return false;
        }
        return minimumDistanceForPeak(std::max(v0, vf), v0, vf, bounds) <=
               length + 1e-9;
    }

    /**
     * @brief Exact cold-to-cold transition distance under the last
     *        intervalBound() bounds.
     *
     * Both endpoints have (a,j)=0. The result is the exact snap-space
     * distance of the 7-segment pulse family used by makePulse(); +inf
     * when the bounds are unusable.
     */
    double coldTransitionDistance(double v0, double vf) const {
        const auto& bounds = lastIntervalBounds_;
        if (v0 < 0.0 || vf < 0.0 ||
            !(bounds.acceleration > 0.0) || !(bounds.jerk > 0.0) ||
            !(bounds.snap > 0.0)) {
            return std::numeric_limits<double>::infinity();
        }
        return minimumDistanceForPeak(std::max(v0, vf), v0, vf, bounds);
    }

    /**
     * @brief Largest pulse peak reachable over `length` between boundary
     *        speeds v0/vf under the last intervalBound() bounds.
     *
     * Returns NaN when the plain transition does not fit. The velocity
     * bound is not consulted — bisection is over the dynamic reach
     * only; the caller clamps the result by its own envelope analysis.
     */
    double reachablePeak(double v0, double vf, double length) const {
        const auto& bounds = lastIntervalBounds_;
        if (!(bounds.acceleration > 0.0) || !(bounds.jerk > 0.0) ||
            !(bounds.snap > 0.0)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        double peak = std::max(v0, vf);
        if (minimumDistanceForPeak(peak, v0, vf, bounds) >
            length + 1e-9) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        double lo = peak, hi = peak + 1.0;
        for (int i = 0;
             i < 200 &&
             minimumDistanceForPeak(hi, v0, vf, bounds) <= length;
             ++i) {
            hi *= 2.0;
        }
        for (int i = 0; i < 80; ++i) {
            const double mid = 0.5 * (lo + hi);
            if (minimumDistanceForPeak(mid, v0, vf, bounds) <= length)
                lo = mid;
            else
                hi = mid;
        }
        return lo;
    }

    /**
     * @brief Build a boundary-transition pulse with the peak capped at
     *        `peakCap` rather than the interval velocity bound.
     *
     * The acceleration/jerk/snap bounds come from the last
     * intervalBound() call. Used by the time-optimal path, where the
     * velocity envelope is enforced pointwise by the caller's
     * arc-level envelope check instead of a scalar interval minimum.
     */
    ForwardPassResult buildTransitionPlan(double v0, double vf,
                                          double length,
                                          double peakCap,
                                          bool decelFirst = false) const {
        PlanningBounds bounds = lastIntervalBounds_;
        bounds.velocity = peakCap;
        return buildPulsePlan(bounds, v0, vf, length, 0.0, 1.0, decelFirst);
    }

    /** Acceleration bound from the last intervalBound() call. */
    double accelBound() const {
        return lastIntervalBounds_.acceleration;
    }
    /** Jerk bound from the last intervalBound() call. */
    double jerkBound() const { return lastIntervalBounds_.jerk; }
    /** Snap bound from the last intervalBound() call. */
    double snapBound() const { return lastIntervalBounds_.snap; }

    /**
     * @brief Prepare the solver for forward-pass testing.
     *
     * Builds the constraint cache and fine velocity grid, and sets up
     * the boundary velocities. After calling this, forwardPass() can
     * be called with any v_lim function.
     *
     * @param startVelocity Initial velocity
     * @param endVelocity Final velocity
     * @param constraintCacheSize Grid resolution
     */
    void prepareForForwardPass(T startVelocity = T(0),
                                T endVelocity = T(0),
                                size_t constraintCacheSize = 200) {
        v0_ = static_cast<double>(startVelocity);
        vf_ = static_cast<double>(endVelocity);
        constraintCacheSize_ = std::max(constraintCacheSize, size_t(10));
        buildConstraintCache();
    }

    /**
     * @brief Get the default v_lim profile (exact limit + look-ahead).
     *
     * This is the v_lim function used by the standard solver. It can be
     * passed to forwardPass() for testing.
     * @return Default velocity limit at that arc length.
     * @param s Arc length [units].
     */
    double defaultVLimAt(double s) const {
        return lookAheadVLimit(s, velocityLimitAt(s));
    }

    /**
     * @brief Get the path length.
     * @return Total path length [units].
     */
    double pathLength() const { return sTotal_; }

    /**
     * @brief Get the grid step size.
     * @return Arc-length grid step [units].
     */
    double gridStep() const { return ds_; }

    /**
     * @brief Run a single forward pass with a given v_lim profile.
     *
     * This is the core reusable method. It takes a pre-computed v_lim
     * profile (as a function object mapping s → v_lim) and produces
     * a deterministic arc sequence.
     *
     * @param jStar The singular jerk level
     * @param vLimFn Function object: double vLimFn(double s) → v_lim at s
     * @param v0 Initial velocity
     * @param vf Final velocity (target)
     * @param sTotal Total path length
     * @return ForwardPassResult with arcs, cost, final state, feasibility
     */
    ForwardPassResult forwardPass(
        double jStar,
        std::function<double(double)> vLimFn,
        double v0,
        double vf,
        double sTotal) const {

        return buildPulsePlan(globalBounds(vLimFn, sTotal), v0, vf, sTotal,
                              std::max(0.0, jStar), 1.0);

    #if 0
        ForwardPassResult result;
        result.finalS = 0.0;
        result.finalV = v0;
        result.finalA = 0.0;
        result.finalJ = 0.0;
        result.cost = 0.0;
        result.totalTime = 0.0;
        result.feasible = false;

        if (sTotal <= 0.0) {
            result.feasible = (v0 <= 0.001 && vf <= 0.001);
            if (!result.feasible)
                result.failureReason = "Zero-length path with non-zero velocity";
            return result;
        }

        double s = 0.0, t = 0.0;
        double v = v0, a = 0.0, j = 0.0;
        double J = 0.0;

        double sigmaMax = static_cast<double>(limits_.path.maxPathSnap);
        if (sigmaMax <= 0.0) sigmaMax = 50000.0;
        double jMax = static_cast<double>(limits_.path.maxPathJerk);
        if (jMax <= 0.0) jMax = 5000.0;
        double aMax = static_cast<double>(limits_.path.maxPathAcceleration);
        if (aMax <= 0.0) aMax = 500.0;

        // Clamp jStar to valid range
        jStar = std::clamp(jStar, 0.0, jMax);

        const double dsStep = ds_;
        const double sEnd = sTotal;
        bool infeasible = false;
        std::string failReason;
        int maxIter = static_cast<int>(constraintCacheSize_) * 200;

        double sPrev = -1.0;  // for stuck detection
        for (int iter = 0; iter < maxIter && s < sEnd - 1e-10; ++iter) {
            // If v has dropped to ~0 after starting, can't continue
            if (iter > 0 && v < 1e-6 && s < sEnd - 1e-6) {
                infeasible = true;
                failReason = "Velocity dropped to zero before path end";
                break;
            }

            // If v=0 and desired acceleration is 0, the solver is stuck
            // (can't move from rest with no jerk). This happens when
            // j*=0 and v0=0.
            if (iter > 0 && v < 1e-6 && s < sEnd - 1e-6) {
                infeasible = true;
                failReason = "Stuck at v=0 with no acceleration";
                break;
            }

            // Query acceleration bounds
            auto aBounds = accelBoundsFromCache(gridIndex(s), v);
            if (aBounds.first > aBounds.second) {
                infeasible = true;
                failReason = "Infeasible acceleration bounds at s=" +
                             std::to_string(s) + " v=" + std::to_string(v);
                break;
            }
            double aBoundMin = static_cast<double>(aBounds.first);
            double aBoundMax = static_cast<double>(aBounds.second);

            // Query v_lim
            double vLimNow  = vLimFn(s);
            double vLimNext = vLimFn(std::min(s + dsStep, sEnd));

            // Acceleration to track v_lim
            double aTrack = (vLimNext * vLimNext - v * v) / (2.0 * dsStep);
            double aHi = std::min(aBoundMax, aTrack);
            double aLo = aBoundMin;
            if (aHi < aLo) aHi = aLo;

            // Choose desired acceleration and jerk based on v vs v_lim.
            //
            // The control law has three modes:
            // 1. Accelerating (v well below v_lim): use j* as target jerk,
            //    let acceleration build up naturally.
            // 2. Tracking v_lim (v near v_lim): follow the v_lim slope.
            // 3. Braking (v above v_lim): decelerate as hard as possible.
            //
            // The margin defines the "near v_lim" zone. It's based on
            // the velocity change achievable in one step at the current
            // speed, clamped to avoid huge values when v≈0.
            double a_des;
            double dtEst = dsStep / std::max(v, 1e-3);
            double dtForMargin = std::min(dtEst, 0.1);
            double margin = aMax * dtForMargin + 1e-3;

            if (v > vLimNow + 1e-6) {
                // Overshooting v_lim — brake hard
                a_des = aLo;
            } else if (v >= vLimNow - margin && v > 0.1) {
                // Near v_lim and moving — track it
                a_des = std::clamp(aTrack, aLo, aHi);
            } else {
                // Below v_lim (or at rest) — accelerate using j*
                double aFromJ = a + jStar * dtEst;
                a_des = std::min(aFromJ, aHi);
            }
            a_des = std::clamp(a_des, aLo, aHi);

            // Choose desired jerk
            double dtEff = std::min(dtEst, 1.0);
            double j_des;
            if (v > vLimNow + 1e-6) {
                // Braking — compute jerk from a_des
                j_des = (a_des - a) / std::max(dtEff, 1e-6);
                j_des = std::clamp(j_des, -jMax, jMax);
            } else if (v >= vLimNow - margin && v > 0.1) {
                // Tracking — compute jerk from a_des
                j_des = (a_des - a) / std::max(dtEff, 1e-6);
                j_des = std::clamp(j_des, -jMax, jMax);
            } else {
                // Accelerating — use j* as target jerk
                j_des = std::clamp(jStar, -jMax, jMax);
            }

            // Choose snap (bang-bang in snap)
            double sigmaDes;
            double jErr = j_des - j;
            if (std::abs(jErr) < 0.5) {
                sigmaDes = 0.0;
            } else {
                sigmaDes = std::copysign(sigmaMax, jErr);
            }

            // Determine arc type
            WeightedArcType arcType;
            double sigma;
            double jStarEff = j_des;

            if (v > 1e-6 && v >= vLimNow - margin && v <= vLimNow + 1e-6
                && std::abs(a) < 2.0 && std::abs(j) < 2.0
                && std::abs(sigmaDes) < 1.0) {
                arcType = WeightedArcType::WALL;
                sigma = 0.0;
                j = 0.0;
                a = 0.0;
            } else if (std::abs(sigmaDes) < 1e-9) {
                arcType = WeightedArcType::SINGULAR;
                sigma = 0.0;
            } else if (sigmaDes > 0) {
                arcType = WeightedArcType::SNAP_PLUS;
                sigma = sigmaDes;
            } else {
                arcType = WeightedArcType::SNAP_MINUS;
                sigma = sigmaDes;
            }

            // Clamp snap if jerk at bounds
            if (sigma > 0.0 && j >= jMax - 1e-6) {
                sigma = 0.0; arcType = WeightedArcType::SINGULAR;
            }
            if (sigma < 0.0 && j <= -jMax + 1e-6) {
                sigma = 0.0; arcType = WeightedArcType::SINGULAR;
            }

            // Step size
            double dsArc = dsStep;
            if (s + dsArc > sEnd) dsArc = sEnd - s;

            // Limit arc when j reaches j_des (SNAP arcs)
            if (arcType == WeightedArcType::SNAP_PLUS ||
                arcType == WeightedArcType::SNAP_MINUS) {
                double tauJ = (j_des - j) / sigma;
                if (tauJ > 1e-12 && tauJ < 1e6) {
                    double dsJ = SnapSeg::ds(v, a, j, sigma, tauJ);
                    if (dsJ > 0.0 && dsJ < dsArc) dsArc = dsJ;
                }
                // Also limit by jMax: if jerk would exceed ±jMax during
                // this arc, shorten the arc to stop at jMax.
                double jEndApprox = j + sigma * (dsArc / std::max(v, 1e-3));
                if (std::abs(jEndApprox) > jMax) {
                    double tauJMax = (std::copysign(jMax, sigma) - j) / sigma;
                    if (tauJMax > 1e-12 && tauJMax < 1e6) {
                        double dsJMax = SnapSeg::ds(v, a, j, sigma, tauJMax);
                        if (dsJMax > 0.0 && dsJMax < dsArc) dsArc = dsJMax;
                    }
                }
            }

            // Limit arc at corners
            if (!corners_.empty()) {
                auto it = std::lower_bound(corners_.begin(), corners_.end(),
                    s, [](const std::pair<double,double>& c, double val) {
                        return c.first < val; });
                for (; it != corners_.end() && it->first <= s + dsArc + 1e-9; ++it) {
                    double dCorner = it->first - s;
                    if (dCorner <= 1e-9) continue;
                    double vCorner = it->second;
                    if (vCorner >= v - 1e-6) continue;
                    double vAtCorner;
                    if (arcType == WeightedArcType::WALL) {
                        vAtCorner = v;
                    } else if (arcType == WeightedArcType::SINGULAR) {
                        double tau_c = SingularJSeg::tau_for_ds(v, a, jStarEff, dCorner);
                        vAtCorner = SingularJSeg::v(v, a, jStarEff, tau_c);
                    } else {
                        double tau_c = SnapSeg::tau_for_ds(v, a, j, sigma, dCorner);
                        vAtCorner = SnapSeg::v(v, a, j, sigma, tau_c);
                    }
                    if (vAtCorner > vCorner + 1e-6) {
                        dsArc = dCorner; break;
                    }
                }
            }

            // Limit arc when a reaches a bound (SNAP arcs)
            if (arcType == WeightedArcType::SNAP_PLUS ||
                arcType == WeightedArcType::SNAP_MINUS) {
                for (double aBound : {aBoundMax, aBoundMin}) {
                    if (std::abs(sigma) < 1e-12) continue;
                    double disc = j * j - 2.0 * sigma * (a - aBound);
                    if (disc < 0.0) continue;
                    double sq = std::sqrt(disc);
                    for (double tauA : {(-j + sq) / sigma, (-j - sq) / sigma}) {
                        if (tauA > 1e-12 && tauA < 1e6) {
                            double dsA = SnapSeg::ds(v, a, j, sigma, tauA);
                            if (dsA > 0.0 && dsA < dsArc) dsArc = dsA;
                        }
                    }
                }
            }

            if (dsArc < 1e-12) dsArc = 1e-12;
            if (dsArc > dsStep) dsArc = dsStep;

            // Propagate
            double tau, v1, a1, j1;
            bool stoppedBeforeEnd = false;

            if (arcType == WeightedArcType::WALL) {
                tau = dsArc / std::max(v, 1e-12);
                v1 = v; a1 = 0.0; j1 = 0.0;
            } else if (arcType == WeightedArcType::SINGULAR) {
                double jUse = jStarEff;
                double sMax = std::numeric_limits<double>::infinity();
                if (a < 0.0 && jUse <= 0.0) {
                    double tStop = SnapSeg::timeToStop(v, a, jUse, 0.0);
                    if (std::isfinite(tStop))
                        sMax = SingularJSeg::ds(v, a, jUse, tStop);
                }
                if (sMax < dsArc) {
                    dsArc = std::max(sMax, 0.0);
                    tau = SingularJSeg::tau_for_ds(v, a, jUse, dsArc);
                    v1 = 0.0;
                    a1 = SingularJSeg::a(a, jUse, tau);
                    j1 = jUse;
                    stoppedBeforeEnd = (s + dsArc < sEnd - 1e-6);
                } else {
                    tau = SingularJSeg::tau_for_ds(v, a, jUse, dsArc);
                    v1 = SingularJSeg::v(v, a, jUse, tau);
                    a1 = SingularJSeg::a(a, jUse, tau);
                    j1 = jUse;
                }
            } else {
                double sMax = SnapSeg::maxForwardDistance(v, a, j, sigma);
                if (sMax < dsArc) {
                    dsArc = std::max(sMax, 0.0);
                    tau = SnapSeg::tau_for_ds(v, a, j, sigma, dsArc);
                    if (tau <= 0.0) tau = 1e-12;
                    v1 = SnapSeg::v(v, a, j, sigma, tau);
                    a1 = SnapSeg::a(a, j, sigma, tau);
                    j1 = SnapSeg::j(j, sigma, tau);
                    if (v1 < 0.0) { v1 = 0.0; stoppedBeforeEnd = (s + dsArc < sEnd - 1e-6); }
                } else {
                    tau = SnapSeg::tau_for_ds(v, a, j, sigma, dsArc);
                    // Check if jerk exceeds ±jMax during this arc.
                    // If so, limit tau to the time when jerk hits jMax.
                    double jEnd = SnapSeg::j(j, sigma, tau);
                    if (std::abs(jEnd) > jMax) {
                        double tauJMax = (std::copysign(jMax, sigma) - j) / sigma;
                        if (tauJMax > 1e-15 && tauJMax < tau) {
                            tau = tauJMax;
                            dsArc = SnapSeg::ds(v, a, j, sigma, tau);
                        }
                    }
                    v1 = SnapSeg::v(v, a, j, sigma, tau);
                    a1 = SnapSeg::a(a, j, sigma, tau);
                    j1 = SnapSeg::j(j, sigma, tau);
                }
            }

            // Clamp v1 to vLim at end of arc
            double vLimEnd = vLimFn(std::min(s + dsArc, sEnd));
            if (v1 > vLimEnd + 1e-6) {
                if (arcType == WeightedArcType::SNAP_PLUS ||
                    arcType == WeightedArcType::SNAP_MINUS) {
                    auto fval = [&](double tt) {
                        return SnapSeg::v(v, a, j, sigma, tt) - vLimEnd; };
                    double lo = 0.0, hi = tau;
                    if (fval(lo) <= 0.0 && fval(hi) >= 0.0) {
                        for (int b = 0; b < 60; ++b) {
                            double mid = 0.5*(lo+hi);
                            if (fval(mid) > 0) hi = mid; else lo = mid;
                            if (hi - lo < 1e-14) break;
                        }
                        tau = 0.5*(lo+hi);
                        dsArc = SnapSeg::ds(v, a, j, sigma, tau);
                        v1 = vLimEnd;
                        a1 = SnapSeg::a(a, j, sigma, tau);
                        j1 = SnapSeg::j(j, sigma, tau);
                    }
                } else if (arcType == WeightedArcType::SINGULAR) {
                    double jUse = jStarEff;
                    if (std::abs(jUse) > 1e-12) {
                        double disc = a*a - 2.0*jUse*(v - vLimEnd);
                        if (disc > 0.0) {
                            double tauV = (-a + std::sqrt(disc)) / jUse;
                            if (tauV > 0.0 && tauV < tau) {
                                tau = tauV;
                                dsArc = SingularJSeg::ds(v, a, jUse, tau);
                                v1 = vLimEnd;
                                a1 = SingularJSeg::a(a, jUse, tau);
                                j1 = jUse;
                            }
                        }
                    } else if (std::abs(a) > 1e-12) {
                        double tauV = (vLimEnd - v) / a;
                        if (tauV > 0.0 && tauV < tau) {
                            tau = tauV;
                            dsArc = SingularJSeg::ds(v, a, jUse, tau);
                            v1 = vLimEnd; a1 = a; j1 = jUse;
                        }
                    }
                }
            }

            if (v1 < 0.0) v1 = 0.0;
            if (dsArc < 1e-12) dsArc = 1e-12;
            if (dsArc > dsStep) dsArc = dsStep;
            j1 = std::clamp(j1, -jMax, jMax);
            auto aEndB = accelBoundsFromCache(gridIndex(s + dsArc), v1);
            a1 = std::clamp(a1, static_cast<double>(aEndB.first),
                                 static_cast<double>(aEndB.second));

            // Cost increment
            double dJ;
            if (arcType == WeightedArcType::SINGULAR) {
                double jUse = jStarEff;
                double intJ2 = jUse * jUse * tau;
                double intA2 = a*a*tau + a*jUse*tau*tau
                    + (jUse*jUse)/3.0 * tau*tau*tau;
                dJ = w_.w_t * tau + w_.w_j * intJ2 + w_.w_a * intA2;
            } else if (arcType == WeightedArcType::WALL) {
                dJ = w_.w_t * tau;
            } else {
                double s_ = sigma;
                double intJ2 = j*j*tau + j*s_*tau*tau
                    + (s_*s_*tau*tau*tau)/3.0;
                double intA2 = a*a*tau + a*j*tau*tau
                    + (j*j + a*s_)/3.0 * tau*tau*tau
                    + (j*s_)/4.0 * tau*tau*tau*tau
                    + (s_*s_)/20.0 * tau*tau*tau*tau*tau;
                dJ = w_.w_t * tau + w_.w_j * intJ2 + w_.w_a * intA2;
            }
            J += dJ;

            // Record arc
            Arc arc;
            arc.type = arcType;
            arc.s0 = s;
            arc.s1 = s + dsArc;
            arc.t0 = t;
            arc.v0 = v;
            arc.a0 = a;
            arc.j0 = j;
            arc.sigma = sigma;
            arc.j_star = jStarEff;
            arc.duration = tau;
            arc.eta = sigma;
            arc.a_star = jStarEff;
            result.arcs.push_back(arc);

            // Advance
            s += dsArc;
            t += tau;
            v = v1;
            // Clamp acceleration and jerk to their limits (safety — arc
            // limiting should prevent this, but floating-point errors can
            // cause small overshoots)
            a = std::clamp(a1, -aMax, aMax);
            j = std::clamp(j1, -jMax, jMax);

            if (s < 0.0 || !std::isfinite(v) || !std::isfinite(s)) {
                infeasible = true;
                failReason = "Invalid state: s=" + std::to_string(s) +
                             " v=" + std::to_string(v);
                break;
            }

            // Stuck detection: if s didn't advance, the solver is stuck
            if (s - sPrev < 1e-14) {
                infeasible = true;
                failReason = "Stuck: s not advancing at s=" + std::to_string(s) +
                             " v=" + std::to_string(v);
                break;
            }
            sPrev = s;

            if (stoppedBeforeEnd) {
                J += 1e8 * (sEnd - s);
                infeasible = true;
                failReason = "Stopped before path end at s=" + std::to_string(s);
                break;
            }
        }

        // Feasibility
        result.cost = J;
        result.finalS = s;
        result.finalV = v;
        result.finalA = a;
        result.finalJ = j;
        result.totalTime = t;

        if (infeasible || s < sEnd - 1e-6) {
            result.feasible = false;
            result.failureReason = failReason;
        } else if (std::abs(v - vf) > 0.5) {
            result.feasible = false;
            result.failureReason = "Terminal velocity mismatch: v=" +
                std::to_string(v) + " vf=" + std::to_string(vf);
        } else {
            result.feasible = true;
        }

        return result;
    #endif
    }

private:
    struct PlanningBounds {
        double velocity = 0.0;
        double acceleration = 0.0;
        double jerk = 0.0;
        double snap = 0.0;
        std::string failureReason;

        bool feasible() const {
            return velocity >= 0.0 && acceleration > 0.0 && jerk > 0.0 &&
                   snap > 0.0 && failureReason.empty();
        }
    };

    struct AccelerationPulse {
        double snapTime = 0.0;
        double jerkTime = 0.0;
        double plateauTime = 0.0;
        double peakJerk = 0.0;
        double peakAcceleration = 0.0;
        double velocityChange = 0.0;

        double duration() const {
            return 4.0 * snapTime + 2.0 * jerkTime + plateauTime;
        }
    };

    /**
     * @brief Build conservative path-wide bounds from the full constraint
     * grid. Axis snap limits are intentionally rejected: a valid conversion
     * needs the fourth arc-length derivative of geometry, which the current
     * path interface does not expose. Path snap remains fully enforced.
     */
    PlanningBounds globalBounds(
        const std::function<double(double)>& vLimit,
        double sTotal,
        double entryCap = std::numeric_limits<double>::infinity(),
        double exitCap = std::numeric_limits<double>::infinity(),
        bool envelopeTrusted = false) const {
        PlanningBounds bounds;
        if (!(sTotal > 0.0)) {
            bounds.failureReason = "Path has non-positive length";
            return bounds;
        }
        if (limits_.axis.snapLimitEnabled) {
            bounds.failureReason =
                "Per-axis snap limits require fourth-order path derivatives";
            return bounds;
        }
        // The snap-space planner requires positive jerk and snap limits.
        // When the user disables jerk limiting (maxPathJerk = 0), use
        // a large default so the planner degenerates to a trapezoidal-like
        // profile (jerk ramps are negligible). This matches the fallback
        // already used in estimateMaxReachableJerk and brakeDistance.
        T effectiveJerk = limits_.path.maxPathJerk;
        if (effectiveJerk <= T(0)) effectiveJerk = T(5000);
        T effectiveSnap = limits_.path.maxPathSnap;
        if (effectiveSnap <= T(0)) effectiveSnap = T(50000);

        if (effectiveSnap <= T(0) ||
            effectiveJerk <= T(0) ||
            limits_.path.maxPathAcceleration <= T(0)) {
            bounds.failureReason =
                "SnapSpace requires positive path acceleration, jerk, and snap limits";
            return bounds;
        }

        bounds.velocity = std::numeric_limits<double>::infinity();
        bounds.acceleration = static_cast<double>(limits_.path.maxPathAcceleration);
        bounds.jerk = static_cast<double>(effectiveJerk);
        bounds.snap = static_cast<double>(effectiveSnap);

        // Evaluation positions: the certified envelope's interior
        // candidates (every point where the velocity limit can be
        // extremal or switch its binding term) plus its authority
        // probes (per-axis κ_i² and κ²·v_axis⁴ stationary points where
        // centripetal consumption can peak without an envelope
        // extremum). Endpoint candidates are EXCLUDED — a pointwise dip
        // exactly at an enforced boundary is honoured by the boundary
        // speed, so it must not collapse the interior envelope — while
        // a dip infinitesimally inside the interval is a real interior
        // constraint and stays.
        //
        // For the production callable (velocityLimitAt, the evaluator's
        // closed-form limit) this set is exact: between consecutive
        // candidates the envelope is single-term and monotone, so the
        // candidate minimum IS the interval minimum — no sampling.
        // For an opaque callable (forwardPass test injection) adaptive
        // midpoint discovery below follows every dip a bracket reveals
        // and descends flat-but-wide gaps to a bounded depth — bisection,
        // not a dense grid.
        const double sEps = 1e-9 * std::max(1.0, sTotal);
        std::vector<double> envPts;    // interior candidates
        std::vector<double> probePts;  // interior authority probes
        if (envelope_) {
            envPts.reserve(envelope_->candidates.size());
            for (const auto& c : envelope_->candidates) {
                if (c.s > sEps && c.s < sTotal - sEps)
                    envPts.push_back(c.s);
            }
            probePts.reserve(envelope_->authorityProbes.size());
            for (const double s : envelope_->authorityProbes) {
                if (s > sEps && s < sTotal - sEps) probePts.push_back(s);
            }
        }

        // Seed evaluations: both endpoints (bracketing only — their
        // values never enter the interior bound) plus interior seeds.
        // For the trusted envelope the values are already computed:
        // candidate vg is exactly what the evaluator's velocityLimit
        // returns (geometric terms only — stamps are point constraints
        // owned by boundary velocities, so they must not collapse the
        // interior bound; this also keeps interior dwell stamps (v=0)
        // out of the bound, as the pre-envelope grid did).
        struct EvalPt { double s, v; };
        std::vector<EvalPt> evals;
        if (envelopeTrusted && envelope_) {
            for (const auto& c : envelope_->candidates) {
                if (!std::isfinite(c.vg) || c.vg < 0.0) {
                    bounds.failureReason =
                        "Non-finite or negative velocity limit";
                    return bounds;
                }
                if (c.s > sEps && c.s < sTotal - sEps) {
                    bounds.velocity = std::min(bounds.velocity, c.vg);
                }
            }
            if (!std::isfinite(bounds.velocity)) {
                // No interior candidates: the open interval is
                // provably single-term and monotone (any extremum or
                // term crossing would be a candidate), so its infimum
                // is the smaller one-sided geometric limit at an
                // endpoint.
                for (const auto& c : envelope_->candidates) {
                    bounds.velocity = std::min(bounds.velocity, c.vg);
                }
            }
        } else {
            evals.reserve(envPts.size() + 2);
            evals.push_back({0.0, vLimit(0.0)});
            for (const double s : envPts) evals.push_back({s, vLimit(s)});
            evals.push_back({sTotal, vLimit(sTotal)});
            for (const auto& e : evals) {
                if (!std::isfinite(e.v) || e.v < 0.0) {
                    bounds.failureReason =
                        "Non-finite or negative velocity limit";
                    return bounds;
                }
            }
            for (std::size_t i = 1; i + 1 < evals.size(); ++i) {
                bounds.velocity = std::min(bounds.velocity, evals[i].v);
            }
        }

        // Adaptive discovery: bisect brackets where the callable dips
        // below both endpoints (a hidden dip), or where a flat bracket
        // is wide enough to hide structure an opaque callable may have.
        // Skipped entirely for the envelope-backed production callable:
        // between consecutive candidates the envelope is single-term and
        // monotone, so no midpoint can undercut its bracket — the whole
        // discovery could only burn evaluations for points that cannot
        // change the bound. It exists solely for opaque callables
        // (forwardPass test injection), where it must stay bisection,
        // not a dense grid.
        std::vector<double> discovered;
        if (!envelopeTrusted) {
            struct Bracket { double lo, vLo, hi, vHi; int depth; };
            std::vector<Bracket> stack;
            stack.reserve(evals.size());
            for (std::size_t i = 0; i + 1 < evals.size(); ++i) {
                stack.push_back({evals[i].s, evals[i].v,
                                 evals[i + 1].s, evals[i + 1].v, 0});
            }
            std::size_t discoveredCount = 0;
            while (!stack.empty() && discoveredCount < 2048) {
                const Bracket b = stack.back();
                stack.pop_back();
                const double width = b.hi - b.lo;
                if (!(width > sEps)) continue;
                const double m = 0.5 * (b.lo + b.hi);
                const double vm = vLimit(m);
                if (!std::isfinite(vm) || vm < 0.0) {
                    bounds.failureReason =
                        "Non-finite or negative velocity limit";
                    return bounds;
                }
                bounds.velocity = std::min(bounds.velocity, vm);
                discovered.push_back(m);
                ++discoveredCount;
                const bool dip = vm < 0.995 * std::min(b.vLo, b.vHi);
                if (dip && b.depth < 12) {
                    stack.push_back({b.lo, b.vLo, m, vm, b.depth + 1});
                    stack.push_back({m, vm, b.hi, b.vHi, b.depth + 1});
                } else if (!dip && b.depth < 8 &&
                           width > sTotal / 256.0) {
                    stack.push_back({b.lo, b.vLo, m, vm, b.depth + 1});
                    stack.push_back({m, vm, b.hi, b.vHi, b.depth + 1});
                }
            }
        }
        if (!(bounds.velocity > 0.0) || !std::isfinite(bounds.velocity)) {
            bounds.failureReason = "Path velocity envelope contains a stop";
            return bounds;
        }

        // Authority evaluation positions: interior candidates ∪ probes ∪
        // discovered points. Geometric coefficients (tangent, curvature,
        // jounce) depend only on s — evaluated ONCE per point and reused
        // by every bound query and bisection iteration at that point, so
        // the headroom searches cost pure algebra, not path evaluations.
        std::vector<double> authPts = envPts;
        authPts.insert(authPts.end(), probePts.begin(), probePts.end());
        authPts.insert(authPts.end(), discovered.begin(), discovered.end());
        std::sort(authPts.begin(), authPts.end());
        authPts.erase(std::unique(authPts.begin(), authPts.end(),
                                  [sEps](double a, double b) {
                                      return b - a < sEps;
                                  }),
                      authPts.end());

        std::vector<KinematicCoefficients> authCoeffs;
        authCoeffs.reserve(authPts.size());
        for (const double s : authPts) {
            authCoeffs.push_back(evaluator_.computeCoefficients(
                static_cast<T>(s), T(0), T(0), path_));
        }

        // Worst-case jerk the pulse construction can command. The
        // coupling reserve for the c·T·η term must cover the jerk that
        // can physically coincide with high acceleration inside a pulse.
        // The pulse construction itself caps peak jerk at
        // min(jerkBound, sqrt(accel·snap)) — see makePulse() — so the
        // reserve uses that pulse-realizable jerk rather than the raw
        // configured jerk limit (which no pulse ever reaches, and whose
        // use would make realistic extruder configurations infeasible
        // outright). Because the pulse-realizable jerk depends on the
        // accel bound and the reserve is computed before the pass, the
        // initial (largest) accel budget is used — the piece accel bound
        // only shrinks from here, so the reserve stays sound throughout.
        // ── Jerk/accel consistency resolution for coupled axes ──────
        // The worst-case coincidence reserve |f′·T|·η in the coupled
        // acceleration constraint assumes pulse jerk peaks simultaneously
        // with peak acceleration — realizable for triangular pulses, so
        // the reserve is genuine, not pessimistic slack. When tight
        // coupled limits make that reserve alone exceed the axis
        // acceleration budget, the correct planner response is to reduce
        // the jerk the pulse may command: the pair (A, J) is a joint
        // control-space tradeoff, and feasibility only requires *some*
        // consistent combination. The split chosen here caps the reserve
        // at half the axis acceleration budget — reserving the other
        // half as acceleration authority — because move time is far more
        // sensitive to acceleration than to jerk. The reduced budget is
        // enforced on the piece jerk bound itself, so the pulse can
        // never command jerk beyond what the reserve accounted for:
        // the reserve stays sound by construction. Gain coverage uses
        // the law's upper bound over the piece velocity range (exact
        // for linear laws, conservative for velocity-dependent ones).
        if (limits_.axis.hasFeedforwardCoupling()) {
            double jerkCap = bounds.jerk;
            const double vRange = std::max(bounds.velocity, 1.0);
            for (std::size_t pi = 0; pi < authCoeffs.size(); ++pi) {
                const auto& c = authCoeffs[pi];
                for (std::size_t i = 0; i < Dim && i < c.tangent.size(); ++i) {
                    const double Ti = std::abs(c.tangent[i]);
                    if (Ti < 1e-9) continue;
                    double gmax = 0.0;
                    if (limits_.axis.feedforwardLaws[i]) {
                        gmax = limits_.axis.feedforwardLaws[i]->maxGain(vRange);
                    } else {
                        gmax = std::abs(static_cast<double>(
                            limits_.axis.velocityFeedforward[i]));
                    }
                    if (gmax * Ti < 1e-12) continue;
                    const double amaxI =
                        static_cast<double>(limits_.axis.maxAcceleration[i]);
                    if (amaxI <= 0.0) continue;
                    // Reserve cap: half the axis budget for jerk
                    // coincidence, half retained as accel authority.
                    const double cap = 0.5 * amaxI / (gmax * Ti);
                    jerkCap = std::min(jerkCap, cap);
                }
            }
            if (jerkCap < bounds.jerk) {
                bounds.jerk = std::max(jerkCap, 1.0);
            }
        }

        const double etaBudgetShared = std::min(
            bounds.jerk,
            std::sqrt(std::max(bounds.acceleration, 1.0) * bounds.snap));
        // Worst-case snap budget for the c·snap jerk-coupling reserve.
        const double snapBudget = bounds.snap;
        const auto accelBoundsAt = [&](size_t i, double velocity) {
            return accelBoundsFromCoeffs(authCoeffs[i], velocity,
                                         etaBudgetShared);
        };
        const auto etaBoundsAt = [&](size_t i, double velocity,
                                     double accel) -> EtaBounds {
            return etaBoundsFromCoeffs(authCoeffs[i], velocity, accel,
                                       snapBudget);
        };

        // Acceleration constraints depend on speed. The symmetric
        // tangential acceleration at a sample shrinks as the centripetal
        // term κv² eats the axis accel budget; at the worst-curvature
        // point it can drop to ~0 even though the rest of the path has
        // full authority. Each sample is therefore evaluated at its
        // locally feasible velocity min(envelope, vLim(s)), and when the
        // authority there falls below the headroom floor the envelope is
        // tightened to the greatest velocity that keeps positive headroom
        // (a necessary condition — no feasible trajectory can pass that
        // point faster). This replaces the old behaviour where a single
        // curvature point could collapse the bound to ~0 and make the
        // whole path crawl (T ~ 1e6 s on some toolpaths).
        const double accelHeadroom = std::max(
            1.0, 0.02 * bounds.acceleration);

        // The bound pair (V, A) must additionally admit the boundary
        // transition the piece can actually be asked to perform. Split
        // boundaries with an explicit request (junction stamps, dwell
        // stops, caller endpoints) force a crossing speed the piece
        // cannot negotiate down; auto interior-min splits carry +inf
        // requests and impose no requirement — the equalizer can always
        // lower them (their attainable crossing is still capped by the
        // endpoint dips). The check below evaluates the minimum pulse
        // distance for the piece's FULL transition: enter at the capped
        // request, reach the candidate bound v, and return to the
        // capped exit — minDist(min(v,capIn) -> v -> min(v,capOut)).
        // Requiring only the boundary transition (peak = max(vIn,vOut))
        // leaves the bound velocity unconstrained: a piece ending at a
        // 5 mm/s junction would accept a (V=39, A=12) pair that cannot
        // actually reach — much less stop from — its own bound, so the
        // solve bisects the peak down to ~14 under the starved accel.
        // With the full pulse the knee lands on a self-consistent
        // operating point (~37, ~150) instead.
        const auto pulseFits = [&](double v, double a, double j) {
            const double vIn = std::min(v, entryCap);
            const double vOut = std::min(v, exitCap);
            PlanningBounds probe;
            probe.velocity = v;
            probe.acceleration = a;
            probe.jerk = j;
            probe.snap = bounds.snap;
            // Margin below the interval length: the piece solve applies
            // a stricter tolerance (1e-10) than this check, so landing
            // exactly at sTotal would leave the piece marginally
            // infeasible and force a whole-path fallback.
            return minimumDistanceForPeak(v, vIn, vOut, probe) <=
                   sTotal * (1.0 - 1e-6);
        };

        for (std::size_t pi = 0; pi < authPts.size(); ++pi) {
            const double s = authPts[pi];
            double vLocal = std::min(
                bounds.velocity,
                envelopeTrusted
                    ? vLimFromCoeffs(authCoeffs[pi], s)
                    : static_cast<double>(vLimit(s)));

            const auto symmetricAt = [&](double v) {
                const auto [aMin, aMax] = accelBoundsAt(pi, v);
                return std::min(aMax, -aMin);
            };
            // Coupled velocity feasibility: the physical velocity demand
            // of feedforward-coupled axes (v + c·a in the worst-case
            // sign alignment) must fit the axis velocity limit. The
            // trial accel is the piece's own symmetric authority at v,
            // capped by the running accel bound — consistent with what
            // the pulse can actually command here.
            const auto coupledVelOk = [&](double v, double aSym) {
                return coupledVelocityFeasible(
                    authCoeffs[pi], v,
                    std::min(aSym, bounds.acceleration));
            };

            double symmetric = symmetricAt(vLocal);
            if (symmetric < accelHeadroom ||
                !coupledVelOk(vLocal, symmetric) ||
                !pulseFits(vLocal,
                           std::min(symmetric, bounds.acceleration),
                           bounds.jerk)) {
                double lo = 0.0, hi = vLocal;
                for (int iter = 0; iter < 60; ++iter) {
                    const double mid = 0.5 * (lo + hi);
                    const double sym = symmetricAt(mid);
                    if (sym >= accelHeadroom &&
                        coupledVelOk(mid, sym) &&
                        pulseFits(mid,
                                  std::min(sym, bounds.acceleration),
                                  bounds.jerk)) lo = mid;
                    else hi = mid;
                }
                if (lo > 0.0) {
                    bounds.velocity = std::min(bounds.velocity, lo);
                    vLocal = lo;
                    symmetric = symmetricAt(lo);
                }
                // Degenerate geometry (no authority even at v → 0): keep
                // a small positive floor so the trajectory can still pass.
                if (symmetric <= 0.0) {
                    symmetric = std::min(bounds.acceleration, 1.0);
                }
            }
            bounds.acceleration = std::min(bounds.acceleration, symmetric);
        }
        if (!(bounds.acceleration > 0.0) || !std::isfinite(bounds.acceleration)) {
            bounds.failureReason = "No symmetric tangential acceleration is feasible";
            return bounds;
        }

        // Minimum positive symmetric-jerk headroom the pulse plan needs to
        // remain well-behaved. 2% of the path jerk limit (at least 1 mm/s³)
        // keeps the centripetal term from consuming the entire axis budget.
        const double jerkHeadroom = std::max(1.0, 0.02 * bounds.jerk);

        for (std::size_t pi = 0; pi < authPts.size(); ++pi) {
            const double s = authPts[pi];
            // Evaluate jerk bounds at the local velocity limit, not the
            // global envelope. At high-curvature points (corners), the
            // velocity limit drops, reducing centripetal jerk consumption
            // and leaving more tangential jerk authority. Using the global
            // envelope velocity here would make corners with high curvature
            // incorrectly drive the jerk bound negative for the entire path.
            double vLocal = std::min(
                bounds.velocity,
                envelopeTrusted
                    ? vLimFromCoeffs(authCoeffs[pi], s)
                    : static_cast<double>(vLimit(s)));

            // Best (widest) symmetric tangential jerk this sample affords
            // at a given velocity, over the extreme acceleration levels.
            // Deliberately NOT seeded with bounds.jerk: the headroom
            // bisection below asks whether a *lower* velocity re-opens
            // jerk authority, which it cannot answer while capped by the
            // running bound (once bounds.jerk < jerkHeadroom every query
            // fails and the whole piece collapses to the 1 mm/s³ floor).
            const auto symmetricAt = [&](double v) {
                double sym = std::numeric_limits<double>::max();
                for (const double a : {-bounds.acceleration, 0.0,
                                       bounds.acceleration}) {
                    const auto interval = etaBoundsAt(pi, v, a);
                    sym = std::min(sym, std::min(interval.eta_max,
                                                 -interval.eta_min));
                }
                return sym;
            };

            double symmetric = symmetricAt(vLocal);
            if (symmetric < jerkHeadroom ||
                !pulseFits(vLocal, bounds.acceleration,
                           std::min(symmetric, bounds.jerk))) {
                // The geometric jerk terms (jounce·v³ + 3κ·v·a) leave too
                // little tangential-jerk authority at vLocal. As in the
                // acceleration loop above, trade a little velocity for
                // authority: tighten the envelope to the greatest speed
                // that restores the designed headroom — far better than
                // letting one tight sample crush bounds.jerk to ~1 mm/s³
                // and making the whole piece crawl.
                double lo = 0.0, hi = vLocal;
                for (int iter = 0; iter < 60; ++iter) {
                    const double mid = 0.5 * (lo + hi);
                    const double sym = symmetricAt(mid);
                    if (sym >= jerkHeadroom &&
                        pulseFits(mid, bounds.acceleration,
                                  std::min(sym, bounds.jerk))) lo = mid;
                    else hi = mid;
                }
                if (lo > 0.0) {
                    bounds.velocity = std::min(bounds.velocity, lo);
                    vLocal = lo;
                    symmetric = symmetricAt(lo);
                }
                // If even v → 0 leaves no headroom (degenerate geometry),
                // fall back to the small positive floor so the trajectory
                // can still transition through the corner.
                if (symmetric <= 0.0) {
                    symmetric = std::min(bounds.jerk, 1.0);
                }
            }
            bounds.jerk = std::min(bounds.jerk, symmetric);
        }
        if (!(bounds.jerk > 0.0) || !std::isfinite(bounds.jerk)) {
            bounds.failureReason = "No symmetric tangential jerk is feasible";
        }
        return bounds;
    }

    static AccelerationPulse makePulse(
        double velocityChange, const PlanningBounds& bounds) {
        AccelerationPulse pulse;
        pulse.velocityChange = std::max(0.0, velocityChange);
        if (pulse.velocityChange <= 1e-14) return pulse;

        // The snap-up/snap-down pair must not itself exceed a_max.
        const double maxJerk = std::min(
            bounds.jerk, std::sqrt(bounds.acceleration * bounds.snap));
        if (!(maxJerk > 0.0)) return pulse;

        // Velocity change of a purely triangular jerk pulse (jerkTime = 0)
        // at maxJerk: Δv = j*·(2·t_s²) = 2·maxJerk³/snap²
        const double vTriangularAtMaxJerk =
            2.0 * maxJerk * maxJerk * maxJerk / (bounds.snap * bounds.snap);
        double peakJerk = maxJerk;
        if (pulse.velocityChange < vTriangularAtMaxJerk) {
            // Sub-triangular: jerkTime = 0, solve Δv = 2·peakJerk³/snap²
            peakJerk = std::cbrt(pulse.velocityChange * bounds.snap *
                                 bounds.snap / 2.0);
        }

        pulse.peakJerk = peakJerk;
        pulse.snapTime = peakJerk / bounds.snap;
        const double jerkPlateauAtAMax = std::max(
            0.0, bounds.acceleration / peakJerk - pulse.snapTime);
        // Velocity change of the 7-segment pulse without the acceleration
        // plateau. Derived from exact snap-space integration of the 4 snap
        // segments + 2 jerk segments (starting from rest, a=0, j=0):
        //   Δv = j*·(2·t_s² + 3·t_s·t_j + t_j²)
        // The factor 2 on t_s² accounts for the velocity contribution of all
        // four snap segments (two on each half of the symmetric pulse).
        const double velocityWithoutAccelPlateau = peakJerk *
            (2.0 * pulse.snapTime * pulse.snapTime +
             3.0 * pulse.snapTime * jerkPlateauAtAMax +
             jerkPlateauAtAMax * jerkPlateauAtAMax);

        if (pulse.velocityChange <= velocityWithoutAccelPlateau) {
            // Triangular jerk pulse (no acceleration plateau).
            // Solve j*·(2·t_s² + 3·t_s·t_j + t_j²) = Δv for t_j:
            //   t_j² + 3·t_s·t_j + (2·t_s² - Δv/j*) = 0
            //   t_j = (-3·t_s + sqrt(t_s² + 4·Δv/j*)) / 2
            const double discriminant = std::max(
                0.0, pulse.snapTime * pulse.snapTime +
                4.0 * pulse.velocityChange / peakJerk);
            pulse.jerkTime = std::max(
                0.0, 0.5 * (-3.0 * pulse.snapTime +
                            std::sqrt(discriminant)));
        } else {
            pulse.jerkTime = jerkPlateauAtAMax;
            pulse.peakAcceleration = peakJerk *
                (pulse.snapTime + pulse.jerkTime);
            pulse.plateauTime = (pulse.velocityChange -
                velocityWithoutAccelPlateau) / pulse.peakAcceleration;
        }
        pulse.peakAcceleration = peakJerk *
            (pulse.snapTime + pulse.jerkTime);
        return pulse;
    }

    static double pulseDistance(const AccelerationPulse& pulse, double sign,
                                double startVelocity,
                                const PlanningBounds& bounds) {
        // Replicate the 7-segment structure of appendPulse exactly:
        //   snap(+sign*sigma, snapTime)
        //   singular(+sign*peakJerk, jerkTime)
        //   snap(-sign*sigma, snapTime)
        //   singular(0, plateauTime)
        //   snap(-sign*sigma, snapTime)
        //   singular(-sign*peakJerk, jerkTime)
        //   snap(+sign*sigma, snapTime)
        double v = startVelocity, a = 0.0, j = 0.0, s = 0.0;
        const double sigma = bounds.snap;

        auto stepSnap = [&](double sigmaVal, double dur) {
            if (dur <= 1e-14) return;
            double vOld = v, aOld = a, jOld = j;
            s += SnapSeg::ds(vOld, aOld, jOld, sigmaVal, dur);
            j = jOld + sigmaVal * dur;
            a = aOld + jOld * dur + 0.5 * sigmaVal * dur * dur;
            v = vOld + aOld * dur + 0.5 * jOld * dur * dur
                + (1.0/6.0) * sigmaVal * dur * dur * dur;
        };
        auto stepSingular = [&](double jerkVal, double dur) {
            if (dur <= 1e-14) return;
            double vOld = v, aOld = a;
            s += SingularJSeg::ds(vOld, aOld, jerkVal, dur);
            a = aOld + jerkVal * dur;
            v = vOld + aOld * dur + 0.5 * jerkVal * dur * dur;
            j = jerkVal;
        };

        stepSnap(sign * sigma, pulse.snapTime);
        stepSingular(sign * pulse.peakJerk, pulse.jerkTime);
        stepSnap(-sign * sigma, pulse.snapTime);
        stepSingular(0.0, pulse.plateauTime);
        stepSnap(-sign * sigma, pulse.snapTime);
        stepSingular(-sign * pulse.peakJerk, pulse.jerkTime);
        stepSnap(sign * sigma, pulse.snapTime);

        return s;
    }

    static double minimumDistanceForPeak(
        double peakVelocity, double startVelocity, double endVelocity,
        const PlanningBounds& bounds) {
        const auto up = makePulse(peakVelocity - startVelocity, bounds);
        const auto down = makePulse(peakVelocity - endVelocity, bounds);
        // Use exact snap-space integration instead of the trapezoidal
        // approximation 0.5*(v0+peak)*duration. The trapezoidal formula
        // assumes linear velocity ramp, but the actual velocity profile is
        // quartic (snap-limited), so the approximation systematically
        // underestimates the distance, causing the peak-velocity binary
        // search to select a peak that overshoots the path length.
        return pulseDistance(up, 1.0, startVelocity, bounds) +
               pulseDistance(down, -1.0, peakVelocity, bounds);
    }

    static double snapArcCost(const CostWeights& w, double a0, double j0,
                              double sigma, double duration) {
        const double intJ2 = j0 * j0 * duration + j0 * sigma * duration * duration +
            sigma * sigma * duration * duration * duration / 3.0;
        const double intA2 = a0 * a0 * duration + a0 * j0 * duration * duration +
            (j0 * j0 + a0 * sigma) * duration * duration * duration / 3.0 +
            j0 * sigma * std::pow(duration, 4) / 4.0 +
            sigma * sigma * std::pow(duration, 5) / 20.0;
        return w.w_t * duration + w.w_j * intJ2 + w.w_a * intA2;
    }

    static double singularArcCost(const CostWeights& w, double a0, double jerk,
                                  double duration) {
        const double intJ2 = jerk * jerk * duration;
        const double intA2 = a0 * a0 * duration + a0 * jerk * duration * duration +
            jerk * jerk * duration * duration * duration / 3.0;
        return w.w_t * duration + w.w_j * intJ2 + w.w_a * intA2;
    }

    ForwardPassResult buildPulsePlan(
        PlanningBounds bounds,
        double startVelocity, double endVelocity, double length,
        double requestedJerk, double limitScale, bool decelFirst = false) const {
        ForwardPassResult result;
        result.finalV = startVelocity;
        if (length <= 0.0) {
            result.feasible = std::abs(startVelocity - endVelocity) <= 1e-12 &&
                              std::abs(startVelocity) <= 1e-12;
            result.failureReason = result.feasible ? "" :
                "Zero-length path has incompatible boundary velocity";
            return result;
        }

        bounds.acceleration *= limitScale;
        bounds.jerk *= limitScale;
        bounds.snap *= limitScale;
        if (requestedJerk > 0.0) bounds.jerk = std::min(bounds.jerk, requestedJerk);
        if (!bounds.feasible()) {
            result.failureReason = bounds.failureReason.empty()
                ? "Non-positive scaled snap-space limit" : bounds.failureReason;
            return result;
        }
        if (startVelocity < 0.0 || endVelocity < 0.0 ||
            startVelocity > bounds.velocity + 1e-10 ||
            endVelocity > bounds.velocity + 1e-10) {
            result.failureReason = "Boundary velocity lies outside the path envelope";
            return result;
        }

        const double minimumPeak = std::max(startVelocity, endVelocity);
        if (minimumDistanceForPeak(minimumPeak, startVelocity, endVelocity,
                                   bounds) > length + 1e-10) {
            result.failureReason = "Path is too short for the requested endpoint velocities";
            return result;
        }

        double lo = minimumPeak;
        double hi = bounds.velocity;
        for (int i = 0; i < 100; ++i) {
            const double mid = 0.5 * (lo + hi);
            if (minimumDistanceForPeak(mid, startVelocity, endVelocity, bounds) <= length)
                lo = mid;
            else
                hi = mid;
        }
        const double peakVelocity = lo;
        const auto accelPulse = makePulse(peakVelocity - startVelocity, bounds);
        const auto decelPulse = makePulse(peakVelocity - endVelocity, bounds);
        const double pulseDistance = minimumDistanceForPeak(
            peakVelocity, startVelocity, endVelocity, bounds);
        const double cruiseTime = peakVelocity > 1e-14
            ? std::max(0.0, (length - pulseDistance) / peakVelocity) : 0.0;

        double s = 0.0;
        double t = 0.0;
        double v = startVelocity;
        double a = 0.0;
        double j = 0.0;
        auto normalize = [](double value) {
            return std::abs(value) < 1e-11 ? 0.0 : value;
        };
        auto appendSnap = [&](double sigma, double duration) {
            if (duration <= 1e-14) {
                // An instantaneous snap phase emits no arc, but its jerk
                // jump is finite: sigma*duration stays large even as the
                // duration underflows (snap -> infinity collapses the jerk
                // ramp to a jump). Skipping the update entirely strands
                // the terminal jerk at +/-peakJerk, which both fails the
                // cold-endpoint feasibility check and corrupts the j0
                // bookkeeping of every following arc. The v/a integrals
                // over the phase vanish with the duration; only the jerk
                // state jumps.
                if (duration > 0.0)
                    j = normalize(j + sigma * duration);
                return;
            }
            Arc arc;
            arc.type = sigma >= 0.0 ? WeightedArcType::SNAP_PLUS
                                    : WeightedArcType::SNAP_MINUS;
            arc.s0 = s; arc.t0 = t; arc.v0 = v; arc.a0 = a; arc.j0 = j;
            arc.sigma = sigma;
            arc.activeConstraints = 0x08; // snap control is saturated
            const double distance = SnapSeg::ds(v, a, j, sigma, duration);
            arc.duration = duration; arc.s1 = s + distance;
            arc.v1 = normalize(SnapSeg::v(v, a, j, sigma, duration));
            arc.a1 = normalize(SnapSeg::a(a, j, sigma, duration));
            arc.j1 = normalize(SnapSeg::j(j, sigma, duration));
            result.cost += snapArcCost(w_, a, j, sigma, duration);
            result.arcs.push_back(arc);
            s = arc.s1; t += duration; v = arc.v1; a = arc.a1; j = arc.j1;
        };
        auto appendSingular = [&](double jerk, double duration,
                      uint8_t activeConstraints = 0) {
            if (duration <= 1e-14) return;
            Arc arc;
            arc.type = WeightedArcType::SINGULAR;
            arc.s0 = s; arc.t0 = t; arc.v0 = v; arc.a0 = a; arc.j0 = j;
            arc.j_star = jerk;
            arc.a_star = jerk; // legacy name; value represents constant jerk
            arc.activeConstraints = activeConstraints;
            const double distance = SingularJSeg::ds(v, a, jerk, duration);
            arc.duration = duration; arc.s1 = s + distance;
            arc.v1 = normalize(SingularJSeg::v(v, a, jerk, duration));
            arc.a1 = normalize(SingularJSeg::a(a, jerk, duration));
            arc.j1 = normalize(jerk);
            result.cost += singularArcCost(w_, a, jerk, duration);
            result.arcs.push_back(arc);
            s = arc.s1; t += duration; v = arc.v1; a = arc.a1; j = arc.j1;
        };
        auto appendPulse = [&](const AccelerationPulse& pulse, double sign) {
            appendSnap(sign * bounds.snap, pulse.snapTime);
            appendSingular(sign * pulse.peakJerk, pulse.jerkTime, 0x04);
            appendSnap(-sign * bounds.snap, pulse.snapTime);
            appendSingular(0.0, pulse.plateauTime, 0x02);
            appendSnap(-sign * bounds.snap, pulse.snapTime);
            appendSingular(-sign * pulse.peakJerk, pulse.jerkTime, 0x04);
            appendSnap(sign * bounds.snap, pulse.snapTime);
        };

        if (decelFirst) {
            // Brake-first ordering for pure deceleration pieces
            // (peak == startVelocity): the decel pulse executes where the
            // envelope is still high and the trajectory then cruises at
            // endVelocity. Same closed-form pulses, marginal time cost
            // (cruise at endVelocity rather than peak) — but pointwise
            // strictly slower, which is exactly what certifies tangential
            // cold landings onto flat envelope segments.
            appendPulse(decelPulse, -1.0);
            const double cruiseEnd =
                endVelocity > 1e-14
                    ? std::max(0.0, (length - pulseDistance) / endVelocity)
                    : 0.0;
            appendSingular(0.0, cruiseEnd, 0x01);
            appendPulse(accelPulse, 1.0);
        } else {
            appendPulse(accelPulse, 1.0);
            appendSingular(0.0, cruiseTime, 0x01);
            appendPulse(decelPulse, -1.0);
        }

        result.finalS = s;
        result.finalV = v;
        result.finalA = a;
        result.finalJ = j;
        result.totalTime = t;
        const double sTolerance = 1e-8 * std::max(1.0, length);
        result.feasible = !result.arcs.empty() &&
            std::abs(s - length) <= sTolerance &&
            std::abs(v - endVelocity) <= 1e-9 &&
            std::abs(a) <= 1e-9 && std::abs(j) <= 1e-9;
        if (!result.feasible) {
            result.failureReason = "Exact snap-space terminal state was not reached";
        }
        return result;
    }

    ForwardPassResult optimizePulsePlan(
        const std::function<double(double)>& vLimit,
        double startVelocity, double endVelocity,
        const PlanningBounds* precomputedBounds = nullptr,
        bool envelopeTrusted = false) const {
        ForwardPassResult best;
        best.failureReason = "No feasible snap-space pulse candidate";
        double bestCost = std::numeric_limits<double>::infinity();

        // The candidate family is deterministic and spans two decades of
        // smoothness. Every member is exactly propagated and independently
        // feasible; the selected point minimizes the stated weighted cost.
        //
        // The envelope computation depends only on (vLimit, sTotal_), not on
        // the per-candidate limit scale — compute it once instead of inside
        // every buildPulsePlan call. When intervalBound() already produced
        // the identical envelope, solve() passes it in to skip the rescan.
        const auto baseBounds = precomputedBounds
            ? *precomputedBounds
            : globalBounds(vLimit, sTotal_, std::numeric_limits<double>::infinity(),
                           std::numeric_limits<double>::infinity(),
                           envelopeTrusted);
        constexpr size_t kCandidates = 41;
        for (size_t i = 0; i < kCandidates; ++i) {
            const double fraction = static_cast<double>(i) /
                                    static_cast<double>(kCandidates - 1);
            const double scale = std::pow(0.01, fraction);
            auto candidate = buildPulsePlan(baseBounds, startVelocity,
                                            endVelocity, sTotal_, 0.0, scale);
            if (candidate.feasible && candidate.cost < bestCost) {
                bestCost = candidate.cost;
                best = std::move(candidate);
            } else if (!candidate.feasible) {
                // Prefer specific failure reasons (e.g. "fourth-order") over
                // the generic "No feasible snap-space pulse candidate".
                if (best.failureReason == "No feasible snap-space pulse candidate" ||
                    best.failureReason == "Exact snap-space terminal state was not reached") {
                    best.failureReason = candidate.failureReason;
                }
            }
        }
        return best;
    }

    const Path& path_;
    Limits limits_;
    CostWeights w_;
    T feedRate_;
    Evaluator evaluator_;

    double sTotal_ = 0.0;
    double v0_ = 0.0;
    double vf_ = 0.0;
    size_t constraintCacheSize_ = 200;
    double ds_ = 0.0;

    PlanningBounds lastIntervalBounds_;
    bool intervalBoundsValid_ = false; /**< intervalBound() cache+bounds
        are fresh for a following solve() at cacheGridSize_. */
    size_t cacheGridSize_ = 0;

    std::vector<std::pair<double, double>> corners_;
    double aMaxForLookahead_ = 0.0;

    /**Certified per-piece velocity-envelope analysis — replaces the
        former sampled constraint grids. Set by buildConstraintCache()
        (the name is kept; it now builds the exact envelope). */
    std::optional<typename ExactEnvelope<Dim, T>::Result> envelope_;

    std::vector<Arc> arcs_;
    double lastCost_ = 0.0;
    double lastJStar_ = 0.0;
    double lastS_ = 0.0;
    double lastV_ = 0.0;
    std::string lastFailure_;

    /**
     * @brief Estimate the maximum reachable jerk.
     */
    double estimateMaxReachableJerk() const {
        double jMax = static_cast<double>(limits_.path.maxPathJerk);
        if (jMax <= 0.0) jMax = 5000.0;  // fallback
        // Also consider snap limit: jerk can change at most sigmaMax per second,
        // so the effective jerk is also limited by how fast we can reach it.
        double sigmaMax = static_cast<double>(limits_.path.maxPathSnap);
        if (sigmaMax > 0.0 && sTotal_ > 0.0) {
            // Rough estimate: time to traverse path ≈ sTotal / vMax
            // Max jerk reachable in that time ≈ sigmaMax * time
            double vMax = static_cast<double>(limits_.path.maxPathVelocity);
            if (vMax > 0.0) {
                double tEst = sTotal_ / vMax;
                double jFromSnap = sigmaMax * tEst;
                jMax = std::min(jMax, jFromSnap);
            }
        }
        return std::max(jMax, 1e-6);
    }

    /**@deprecated Use estimateMaxReachableJerk() instead. */
    double estimateMaxReachableAccel() const {
        double aMax = static_cast<double>(limits_.path.maxPathAcceleration);
        if (sTotal_ > 0.0) {
            T sMid = static_cast<T>(sTotal_ * 0.5);
            auto eval = path_.evaluateAtArcLength(sMid);
            T aAxis = limits_.maxAccelerationForDirection(
                eval.tangent, eval.curvature, T(0));
            aMax = std::min(aMax, static_cast<double>(aAxis));
        }
        return std::max(aMax, 1e-6);
    }

    /**
     * Snapspace stopping distance from arbitrary state (v, a, j) to v=0.
     * Optimal braking: σ=-σMax until j=-jMax, then j=-jMax until a=-aMax,
     * then a=-aMax until v=0. Handles non-zero initial a and j.
     */
    double sStopFromState(double v, double a, double j) const {
        if (v <= 0.0) return 0.0;
        double sigmaMax = static_cast<double>(limits_.path.maxPathSnap);
        if (sigmaMax <= 0.0) sigmaMax = 50000.0;
        double jMax = static_cast<double>(limits_.path.maxPathJerk);
        if (jMax <= 0.0) jMax = 5000.0;
        double aMax = static_cast<double>(limits_.path.maxPathAcceleration);
        if (aMax <= 0.0) aMax = 500.0;

        double sTotal = 0.0;
        double vCur = v, aCur = a, jCur = j;

        // Phase 1: snap σ=-σMax until j=-jMax (if j > -jMax)
        if (jCur > -jMax) {
            double tau1 = (jCur - (-jMax)) / sigmaMax;  // = (jCur + jMax) / sigmaMax
            if (tau1 < 0.0) tau1 = 0.0;
            // Propagate: j1 = jCur - sigmaMax*tau1, a1 = aCur + jCur*tau1 - sigmaMax*tau1²/2
            // v1 = vCur + aCur*tau1 + jCur*tau1²/2 - sigmaMax*tau1³/6
            // s1 = vCur*tau1 + aCur*tau1²/2 + jCur*tau1³/6 - sigmaMax*tau1⁴/24
            double v1 = vCur + aCur * tau1 + jCur * tau1 * tau1 / 2.0
                        - sigmaMax * std::pow(tau1, 3) / 6.0;
            double s1 = vCur * tau1 + aCur * tau1 * tau1 / 2.0
                        + jCur * std::pow(tau1, 3) / 6.0
                        - sigmaMax * std::pow(tau1, 4) / 24.0;
            sTotal += s1;
            if (v1 <= 0.0) return std::max(sTotal, 0.0);
            vCur = v1;
            aCur = aCur + jCur * tau1 - sigmaMax * tau1 * tau1 / 2.0;
            jCur = jCur - sigmaMax * tau1;  // = -jMax
        }

        // Phase 2: jerk j=-jMax until a=-aMax (if a > -aMax)
        if (aCur > -aMax) {
            double tau2 = (aCur - (-aMax)) / jMax;  // = (aCur + aMax) / jMax
            if (tau2 < 0.0) tau2 = 0.0;
            double v2 = vCur + aCur * tau2 - jMax * tau2 * tau2 / 2.0;
            double s2 = vCur * tau2 + aCur * tau2 * tau2 / 2.0
                        - jMax * std::pow(tau2, 3) / 6.0;
            sTotal += s2;
            if (v2 <= 0.0) {
                // v reaches 0 during phase 2. Solve: vCur + aCur*t - jMax*t²/2 = 0
                double disc = aCur * aCur + 2.0 * jMax * vCur;
                if (disc < 0.0) return sTotal - s2;  // shouldn't happen
                double tStop = (aCur + std::sqrt(disc)) / jMax;
                if (tStop < 0.0 || tStop > tau2) tStop = (aCur - std::sqrt(disc)) / jMax;
                double s2corr = vCur * tStop + aCur * tStop * tStop / 2.0
                                - jMax * std::pow(tStop, 3) / 6.0;
                return std::max(sTotal - s2 + s2corr, 0.0);
            }
            vCur = v2;
            aCur = -aMax;
            // jCur is already -jMax
        }

        // Phase 3: constant a=-aMax until v=0
        if (vCur > 0.0) {
            double s3 = vCur * vCur / (2.0 * aMax);
            sTotal += s3;
        }

        return std::max(sTotal, 0.0);
    }

    /**
     * Snapspace stopping distance from state (v, a=0, j=0) to (0, 0, 0).
     * Convenience wrapper around sStopFromState.
     */
    double sStopFromRest(double v) const {
        return sStopFromState(v, 0.0, 0.0);
    }

    /**
     * Inverse of sStopFromRest: given a distance d, find the max v such that
     * sStopFromRest(v) <= d. Used in the backward pass.
     * By time-reversal symmetry, this is the same as the maximum velocity
     * reachable by accelerating from rest over distance d.
     */
    double sStopFromRestInverse(double d) const {
        if (d <= 0.0) return 0.0;
        // Bisection: find max v such that sStopFromRest(v) <= d
        double lo = 0.0, hi = 1e6;
        for (int b = 0; b < 60; ++b) {
            double mid = 0.5 * (lo + hi);
            if (sStopFromRest(mid) <= d) lo = mid; else hi = mid;
            if (hi - lo < 1e-6) break;
        }
        return lo;
    }

    /**
     * Inverse of sStopFromState with worst-case (aMax, jMax): given a
     * distance d, find the max v such that
     * sStopFromState(v, aMax, jMax) - sStopFromRest(vCorner) <= d.
     * This accounts for the extra braking distance when the solver has
     * non-zero (a, j) at the switching point.
     */
    double sStopFromStateInverse(double d, double vCorner = 0.0) const {
        if (d <= 0.0) return 0.0;
        double aMax = static_cast<double>(limits_.path.maxPathAcceleration);
        if (aMax <= 0.0) aMax = 500.0;
        double jMax = static_cast<double>(limits_.path.maxPathJerk);
        if (jMax <= 0.0) jMax = 5000.0;
        double sStopCorner = sStopFromRest(vCorner);
        double targetDist = d + sStopCorner;
        // Bisection: find max v such that sStopFromState(v, aMax, jMax) <= targetDist
        double lo = 0.0, hi = 1e6;
        for (int b = 0; b < 60; ++b) {
            double mid = 0.5 * (lo + hi);
            if (sStopFromState(mid, aMax, jMax) <= targetDist) lo = mid; else hi = mid;
            if (hi - lo < 1e-6) break;
        }
        return lo;
    }

    /**
     * Snapspace-aware braking distance from state (v, a, j) to vCorner.
     * This is sStopFromState(v, a, j) - sStopFromRest(vCorner), which equals
     * the distance needed to decelerate from (v, a, j) to (vCorner, 0, 0).
     */
    double brakeDistanceFromState(double v, double a, double j, double vCorner) const {
        return sStopFromState(v, a, j) - sStopFromRest(vCorner);
    }

    /**
     * @brief Build the certified velocity-envelope analysis of the path.
     *
     * Replaces the former coarse/fine constraint grids: ExactEnvelope
     * derives every point where the velocity limit can be minimal or
     * change its binding term (all curvature/per-axis extrema, pairwise
     * term crossings, segment-feed steps, corner stamps) via certified
     * Bernstein-form root isolation on each Bézier span — no sampling,
     * no missed dips, grid-resolution independent. The result drives
     * globalBounds() evaluation positions and the look-ahead corner set.
     */
    void buildConstraintCache() {
        if (sTotal_ <= 0.0 || constraintCacheSize_ == 0) return;
        // Nominal step retained only for the legacy gridStep() accessor.
        ds_ = sTotal_ / static_cast<double>(constraintCacheSize_);

        envelope_ = ExactEnvelope<Dim, T>().analyze(
            path_, limits_, feedRate_, 0.0, sTotal_);

        // Look-ahead corner set: every certified local minimum of the
        // envelope (junction stamps are folded in as point dips), plus
        // feed step-down boundaries, plus the enforced terminal point —
        // the same role the fine-grid dip scan played, at exact
        // positions and values.
        corners_.clear();
        for (const auto& m : envelope_->localMinima) {
            corners_.emplace_back(m.s, m.v);
        }
        const auto& cand = envelope_->candidates;
        for (std::size_t i = 1; i < cand.size(); ++i) {
            // A sharp drop between consecutive candidates that does not
            // bottom out at a local minimum is a step-down boundary
            // (feed change) — the look-ahead must brake into it.
            if (cand[i].v < 0.7 * cand[i - 1].v &&
                !(i + 1 < cand.size() && cand[i].v < cand[i + 1].v)) {
                corners_.emplace_back(cand[i].s, cand[i].v);
            }
        }

        if (aMaxForLookahead_ <= 0.0) {
            aMaxForLookahead_ = static_cast<double>(
                limits_.path.maxPathAcceleration);
            if (aMaxForLookahead_ <= 0.0) aMaxForLookahead_ = 500.0;
        }
        bool hasTerminal = false;
        for (const auto& [sC, vC] : corners_) {
            if (std::abs(sC - sTotal_) < 1e-6) { hasTerminal = true; break; }
        }
        if (!hasTerminal) {
            corners_.emplace_back(sTotal_, vf_);
        }
        std::sort(corners_.begin(), corners_.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
    }

    /**
     * Analytical TOPPRA backward pass (look-ahead): computes the maximum
     * velocity at position s such that the tool can decelerate to the
     * corner velocity by the time it reaches each upcoming corner.
     *
     * For each corner at (s_c, v_c) ahead of s, the required velocity at s
     * is: v_req = sqrt(v_c² + 2 * a_max * (s_c - s)).
     *
     * This is the continuous form of the TOPPRA backward pass, evaluated at
     * the exact corner position. It works regardless of grid resolution,
     * which is critical for large paths where the grid step can be much
     * larger than the braking distance.
     *
     * @param s Current arc length position
     * @param vGridLim Velocity limit from the fine/coarse grid at s
     * @return The effective velocity limit (min of grid and look-ahead)
     */
    double lookAheadVLimit(double s, double vGridLim) const {
        if (corners_.empty() || aMaxForLookahead_ <= 0.0) return vGridLim;

        // Binary search for the first corner at or after s.
        auto it = std::lower_bound(corners_.begin(), corners_.end(), s,
            [](const std::pair<double, double>& c, double val) {
                return c.first < val;
            });

        // Check upcoming corners within braking distance.
        //
        // For intermediate corners (vCorner > 0), use the constant-acceleration
        // TOPPRA formula: v_req = sqrt(v_c² + 2·aMax·d). This is slightly
        // aggressive (ignores jerk/snap ramp time) but works well in practice
        // because the solver's v_lim tracking logic handles the extra distance.
        //
        // For intermediate corners, use the constant-acceleration TOPPRA
        // formula: v_req = sqrt(v_c² + 2·aMax·d).
        //
        // For the terminal corner (vCorner ≈ 0, rest-to-stop), use
        // sStopFromRestInverse(d) with a safety factor. The snapspace
        // braking distance from v to 0 is significantly larger than
        // v²/(2·aMax) because the solver must first reverse jerk and
        // acceleration. The predictive braking safety net in the forward
        // pass also handles this, but having the v_lim profile start
        // dropping earlier prevents the solver from accelerating too long.
        double vEff = vGridLim;
        double dMax = vGridLim * vGridLim / (2.0 * aMaxForLookahead_);

        for (; it != corners_.end(); ++it) {
            double sCorner = it->first;
            double vCorner = it->second;
            double d = sCorner - s;
            if (d < 0.0) continue;

            double vReq;
            if (vCorner < 1e-3) {
                // Terminal corner: use snapspace formula with safety factor.
                // Don't skip based on dMax — the snapspace braking distance
                // can exceed the TOPPRA dMax.
                vReq = sStopFromRestInverse(d) * 0.7;
            } else {
                // Intermediate corner: use TOPPRA formula
                if (d > dMax) break;
                vReq = std::sqrt(vCorner * vCorner + 2.0 * aMaxForLookahead_ * d);
            }
            if (vReq < vEff) vEff = vReq;
        }

        return vEff;
    }

    /**
     * @brief Velocity limit at arc length s — exact point evaluation.
     *
     * The evaluator's closed-form limit (feed, path cap, per-segment
     * feed, centripetal, per-axis) evaluated directly at s; every point
     * where its value can be extremal or change binding term is already
     * a certified envelope candidate, so point queries need no grid.
     */
    double velocityLimitAt(double s) const {
        s = std::clamp(s, 0.0, sTotal_);
        return static_cast<double>(evaluator_.velocityLimit(
            static_cast<T>(s), path_));
    }

    /**
     * @brief Velocity limit at s recomputed from point coefficients.
     *
     * Identical formula to ConstraintEvaluator::velocityLimit's
     * non-grid path — feed cap, path cap, per-segment feed, centripetal
     * √(a_cent/κ), per-axis vmax/|T_i| — but the κ and tangent come from
     * coefficients already evaluated at s, so the authority loops avoid
     * a second path evaluation per point.
     */
    double vLimFromCoeffs(const KinematicCoefficients& c,
                          double s) const {
        double limit = static_cast<double>(feedRate_);
        limit = std::min(limit,
                         static_cast<double>(limits_.path.maxPathVelocity));
        limit = std::min(limit, static_cast<double>(
            path_.maxVelocityAtArcLength(static_cast<T>(s))));
        if (c.kappa > static_cast<double>(MathConstants::EPSILON) &&
            limits_.path.maxCentripetalAcceleration > T(0)) {
            limit = std::min(limit, std::sqrt(
                static_cast<double>(limits_.path.maxCentripetalAcceleration) /
                c.kappa));
        }
        Vec<Dim, T> tangent;
        for (std::size_t i = 0; i < Dim; ++i) {
            tangent[i] = static_cast<T>(c.tangent[i]);
        }
        limit = std::min(limit, static_cast<double>(
            limits_.maxVelocityForDirection(tangent)));
        return std::max(limit, 0.0);
    }

    /**
     * @brief Effective compensation-law jet for an axis at a point.
     *
     * Evaluates the axis's feedforward law at the instantaneous axis
     * velocity `T_axis·v` and returns its derivative jet
     * `(f, f′, f″, f‴)`. Resolution: a non-null entry in
     * `feedforwardLaws` takes precedence over the scalar
     * `velocityFeedforward` coefficient (the degenerate linear law).
     * Returns the zero jet — no coupling — when neither is configured,
     * or when the `feedforwardRequiresOtherAxes` gate applies and no
     * other axis has a significant tangent component here (the classic
     * pressure-advance gate: no coupling on extrusion-only motion).
     *
     * The law itself implements one-sidedness and clamping: power-law
     * and Cross-WLF compensation return the zero jet for non-positive
     * axis velocity and vanishing derivatives beyond their compensation
     * clamp, reproducing the application-side semantics exactly.
     */
    /**
     * @brief Coupling coefficients for constraint evaluation at a point.
     *
     * `jet` is the law's derivative jet at the maximum-gain velocity of
     * the transit range (the gain-position coefficients); `hmax` and
     * `qmax` are the worst-case magnitudes of the second and third
     * derivatives over the same range — needed because the curvature
     * extrema generally occur at velocities other than the gain
     * extremum, and piece-uniform control bounds must cover them
     * independently. Zero throughout when no coupling applies.
     */
    struct CouplingCoeffs {
        FeedforwardLawEval jet{};
        double hmax = 0.0;
        double qmax = 0.0;
    };

    CouplingCoeffs couplingCoeffsAtPoint(
        const KinematicCoefficients& c, std::size_t axis, double v) const {
        CouplingCoeffs out{};
        const auto& law = limits_.axis.feedforwardLaws[axis];
        const double ci =
            static_cast<double>(limits_.axis.velocityFeedforward[axis]);
        if (!law && ci == 0.0) return out;
        if (limits_.axis.feedforwardRequiresOtherAxes[axis]) {
            bool otherMoving = false;
            for (std::size_t j = 0; j < c.dim; ++j) {
                if (j != axis && std::abs(c.tangent[j]) > 1e-3) {
                    otherMoving = true;
                    break;
                }
            }
            if (!otherMoving) return CouplingCoeffs{};
        }
        if (law) {
            // Worst-case coefficients over the velocity range the pulse
            // transits within the piece — see the law interface's
            // evalAtMaxGain contract. The range in axis-velocity units
            // is (0, T·v] for forward extrusion; for reverse axis motion
            // the one-sided laws yield zero coupling themselves.
            const double uMax = c.tangent[axis] * v;
            if (uMax <= 0.0) return CouplingCoeffs{};
            out.jet = law->evalAtMaxGain(uMax);
            out.hmax = law->maxAbsSecondDeriv(uMax);
            out.qmax = law->maxAbsThirdDeriv(uMax);
            return out;
        }
        out.jet.f0 = ci * c.tangent[axis] * v;
        out.jet.f1 = ci;
        return out;
    }

    /**
     * @brief Interval of the quadratic slack inequality containing zero.
     *
     * Solves |A·a² + B·a + C| ≤ budget for the connected component of
     * feasible accelerations that contains a = 0, given that a = 0 is
     * itself feasible (|C| ≤ budget — checked by the caller). The
     * component ends in each direction at the nearest root of either
     * boundary equation; directions without roots are unbounded and
     * reported as ±infinity (the intersection with the path-level
     * acceleration bound makes them finite downstream).
     *
     * Uses the numerically stable root formula. Caller guarantees A is
     * non-negligible (the linear case is handled separately).
     */
    static std::pair<double, double> quadraticSlackInterval(
        double A, double B, double C, double budget) {
        double aLo = -std::numeric_limits<double>::infinity();
        double aHi =  std::numeric_limits<double>::infinity();
        for (const double sign : {1.0, -1.0}) {
            // A·a² + B·a + (C − sign·budget) = 0
            const double Cp = C - sign * budget;
            const double disc = B * B - 4.0 * A * Cp;
            if (disc < 0.0) continue;  // boundary never reached this side
            const double sq = std::sqrt(disc);
            // Stable form: q0 avoids the catastrophic cancellation.
            const double q0 = -0.5 * (B + (B >= 0.0 ? sq : -sq));
            double roots[2];
            int nRoots = 0;
            if (q0 != 0.0) {
                roots[nRoots++] = q0 / A;
                if (Cp != 0.0) roots[nRoots++] = Cp / q0;
                else roots[nRoots++] = 0.0;
            } else {
                // B ± sq both ~0: degenerate double root at 0 or flat.
                roots[nRoots++] = -B / (2.0 * A);
            }
            for (int r = 0; r < nRoots; ++r) {
                const double x = roots[r];
                if (!std::isfinite(x)) continue;
                if (x > 0.0) aHi = std::min(aHi, x);
                else if (x < 0.0) aLo = std::max(aLo, x);
                else {
                    // Boundary passes exactly through the origin: the
                    // zero-control state sits on the constraint edge
                    // (|C| = budget). The feasible component extends
                    // only into the direction where the parabola
                    // re-enters the band; the exit direction is the
                    // sign of q′(0)·sign(C) = B·sign(C).
                    if (B * (C >= 0.0 ? 1.0 : -1.0) > 0.0) {
                        aHi = std::min(aHi, 0.0);
                    } else {
                        aLo = std::max(aLo, 0.0);
                    }
                }
            }
        }
        return {aLo, aHi};
    }

    /**
     * @brief Acceleration bounds [a_min, a_max] from point coefficients.
     *
     * For axes with a feedforward compensation law f, the constraint
     * applies to the *physical* acceleration the hardware executes.
     * With u = T_i·v the instantaneous axis velocity and
     * (g, h) = (f′(u), f″(u)) the law's first two derivatives there,
     * the demand chain gives
     *
     *   a_phys,i = a_e + f′(v_e)·j_e + f″(v_e)·a_e²
     *            = h·T_i²·a²
     *            + (T_i + 2h·T_i·κ_i·v² + 3g·κ_i·v)·a
     *            + (κ_i·v² + h·κ_i²·v⁴ + g·jounce_i·v³)
     *            + g·T_i·η
     *
     * — a quadratic in the control variable a with velocity-dependent
     * scalar coefficients, plus the not-yet-bounded jerk term. The
     * nonlinear structure appears because differentiating the offset
     * chain twice picks up f″·(dv_e/dt)²: the physical acceleration
     * responds quadratically to the nominal one whenever the
     * compensation gain itself changes with velocity. For the linear
     * law (h = 0, g = c constant) the expression collapses exactly to
     * the original coupled-linear form.
     *
     * The jerk η is worst-cased over ±etaBudget exactly as in the
     * linear treatment (the reserve is sound because piece jerk bounds
     * only shrink). The quadratic slack inequality
     * |A·a² + B·a + C| ≤ budget is then solved analytically for the
     * connected feasible component containing a = 0 — see
     * quadraticSlackInterval(). Law coefficients are worst-case over
     * the velocity range the pulse transits (the laws'
     * evalAtMaxGain/maxAbsSecondDeriv contracts), since piece-uniform
     * control bounds apply across the whole range — instantaneous
     * evaluation at the probe velocity provably escapes the
     * amplification where the clamp zeroes derivatives at cruise.
     * The remaining within-piece approximation class is identical to
     * the classical geometric terms (κv² etc. are likewise only
     * evaluated at probe points). The post-planning certifier closes
     * the loop exactly.
     */
    std::pair<double, double> accelBoundsFromCoeffs(
        const KinematicCoefficients& c, double v, double etaBudget = 0.0) const {
        double a_min = -static_cast<double>(limits_.path.maxPathAcceleration);
        double a_max =  static_cast<double>(limits_.path.maxPathAcceleration);

        double v2 = v * v;
        double v3 = v2 * v;
        double v4 = v2 * v2;
        for (size_t i = 0; i < Dim && i < c.tangent.size(); ++i) {
            double Ti = c.tangent[i];
            double ki = c.curvature[i];
            double kappai_v2 = ki * v2;
            double axMaxI = static_cast<double>(limits_.axis.maxAcceleration[i]);

            const CouplingCoeffs cc = couplingCoeffsAtPoint(c, i, v);
            const double g = cc.jet.f1;
            const double hmax = cc.hmax;
            // Worst-case reserve for the uncontrolled jerk contribution.
            const double reserve = std::abs(g * Ti) * etaBudget;
            const double budget = axMaxI - reserve;

            // Reserve collapse: even the zero-control state violates the
            // axis budget — no feasible acceleration exists here.
            if (budget <= 0.0) {
                return {1.0, -1.0};  // infeasible
            }

            // The physical acceleration's coefficients in the control
            // variable a are *linear* in the law curvature h (see the
            // demand-chain expansion). The true h at any instant lies
            // within ±hmax, so evaluating the slack inequality at both
            // extreme signs covers every intermediate value rigorously:
            // for fixed a the polynomial is linear in h, hence its value
            // at any interior h is a convex combination of the extremes
            // and cannot exceed them in magnitude. Each extreme is a
            // self-consistent quadratic slack problem; the feasible
            // acceleration must lie in the intersection.
            double axisLo = -std::numeric_limits<double>::infinity();
            double axisHi =  std::numeric_limits<double>::infinity();
            bool axisInfeasible = false;
            const double hSigns[2] = {1.0, -1.0};
            for (int hs = 0; hs < 2; ++hs) {
                const double h = hmax * hSigns[hs];
                // Quadratic/linear/constant coefficients of the physical
                // acceleration in the control variable a; identical to
                // the uncoupled form when g = h = 0 and to the original
                // linear coupling when h = 0.
                const double A2 = h * Ti * Ti;
                const double B =
                    Ti + 2.0 * h * Ti * ki * v2 + 3.0 * g * ki * v;
                const double constTerm =
                    kappai_v2 + h * ki * ki * v4 + g * c.jounce[i] * v3;

                if (std::abs(A2) > 1e-12) {
                    if (std::abs(constTerm) > budget) {
                        axisInfeasible = true;
                        break;
                    }
                    const auto [qLo, qHi] =
                        quadraticSlackInterval(A2, B, constTerm, budget);
                    axisLo = std::max(axisLo, qLo);
                    axisHi = std::min(axisHi, qHi);
                } else if (std::abs(B) >
                           static_cast<double>(MathConstants::EPSILON)) {
                    double a_lo = (-budget - constTerm) / B;
                    double a_hi = ( budget - constTerm) / B;
                    if (a_lo > a_hi) std::swap(a_lo, a_hi);
                    axisLo = std::max(axisLo, a_lo);
                    axisHi = std::min(axisHi, a_hi);
                } else {
                    if (std::abs(constTerm) > budget) {
                        axisInfeasible = true;
                        break;
                    }
                }
                // Linear coupling (hmax = 0): both sign passes are
                // identical — one suffices.
                if (hmax == 0.0) break;
            }
            if (axisInfeasible) {
                return {1.0, -1.0};  // infeasible
            }
            a_min = std::max(a_min, axisLo);
            a_max = std::min(a_max, axisHi);
        }
        return {a_min, a_max};
    }

    /**
     * @brief Eta bounds [eta_min, eta_max] from point coefficients.
     *
     * For coupled axes the physical jerk demand generalizes the linear
     * j_phys = j + c·s chain. Differentiating the acceleration demand
     * once more gives
     *
     *   j_phys,i = j_e + f′·s_e + 3f″·a_e·j_e + f‴·a_e³
     *
     * with a_e = T_i·a + κ_i·v² at the trial acceleration a and
     * j_e = T_i·η + jounce_i·v³ + 3κ_i·v·a. Collecting the control
     * variable η — which enters both j_e directly and the mixed term
     * 3f″·a_e·j_e — yields the linear-in-η constraint
     *
     *   |alpha_eff·η + beta_eff| ≤ jmax_i − reserve
     *
     *   alpha_eff = T_i·(1 + 3h·(T_i·a + κ_i·v²))
     *   beta_eff  = (jounce_i·v³ + 3κ_i·v·a)·(1 + 3h·(T_i·a + κ_i·v²))
     *             + q·(T_i·a + κ_i·v²)³
     *
     * with (g, h, q) = (f′, f″, f‴) at the instantaneous axis velocity.
     * The coefficient of η can pass through zero where
     * 3f″·a_e ≈ −1 — the physical jerk there is locally insensitive to
     * the tangential jerk control, a genuine nonlinear effect the
     * constant-term branch handles. With h = q = 0 the form collapses
     * exactly to the linear coupling.
     *
     * The snap reserve worst-cases the tangential snap component
     * f′·T_i·σ over ±snapBudget — the same documented limitation as
     * the linear treatment: geometric snap contributions would require
     * fourth-order arc-length derivatives the path interface does not
     * expose.
     */
    EtaBounds etaBoundsFromCoeffs(
        const KinematicCoefficients& c, double v, double a,
        double snapBudget = 0.0) const {
        EtaBounds b;
        b.eta_min = -static_cast<double>(limits_.path.maxPathJerk);
        b.eta_max =  static_cast<double>(limits_.path.maxPathJerk);

        if (!limits_.path.jerkLimitEnabled) {
            b.eta_min = -1e18;
            b.eta_max =  1e18;
        }

        double jEff = std::max(
            static_cast<double>(limits_.path.maxPathJerk),
            1000.0 * static_cast<double>(limits_.path.maxPathAcceleration));
        if (jEff > 0.0) {
            b.eta_min = std::max(b.eta_min, -jEff);
            b.eta_max = std::min(b.eta_max,  jEff);
        }

        double v2 = v * v;
        double v3 = v2 * v;
        double va = v * a;
        for (size_t i = 0; i < Dim && i < c.tangent.size(); ++i) {
            double alpha = c.tangent[i];
            double beta = c.jounce[i] * v3 + 3.0 * c.curvature[i] * va;
            double jMaxI = static_cast<double>(limits_.axis.maxJerk[i]);

            if (!limits_.axis.jerkLimitEnabled || jMaxI <= 0.0) continue;

            // Generalized coupling: worst-case derivative coverage over
            // the transit range. The gain-position coefficients use the
            // maximum-gain jet; the curvature h in the mixed term is
            // worst-cased by evaluating both sign extremes (rigorous
            // coverage — alpha/beta are linear in h, so interior values
            // are convex combinations), and the cubic coefficient q is
            // worst-cased as an additive reserve on the constant side:
            // |X + q·a_e³| ≤ |X| + |q|·|a_e|³, so tightening the budget
            // by |qmax·a_e³| is sound for every q in range.
            const CouplingCoeffs cc = couplingCoeffsAtPoint(c, i, v);
            const double g = cc.jet.f1;
            if (g != 0.0 || cc.hmax != 0.0 || cc.qmax != 0.0) {
                const double ae = alpha * a + c.curvature[i] * v2;
                const double qReserve =
                    std::abs(cc.qmax * ae * ae * ae);
                double axisEtaLo =
                    -std::numeric_limits<double>::infinity();
                double axisEtaHi =
                    std::numeric_limits<double>::infinity();
                bool etaInfeasible = false;
                for (const double hSign : {1.0, -1.0}) {
                    const double h = cc.hmax * hSign;
                    const double mix = 1.0 + 3.0 * h * ae;
                    const double alphaH = alpha * mix;
                    const double betaH = beta * mix;
                    double jMaxIH =
                        jMaxI - std::abs(g * c.tangent[i]) * snapBudget -
                        qReserve;
                    if (jMaxIH <= 0.0) {
                        etaInfeasible = true;
                        break;
                    }
                    if (std::abs(alphaH) >
                        static_cast<double>(MathConstants::EPSILON)) {
                        double lo = (-jMaxIH - betaH) / alphaH;
                        double hi = ( jMaxIH - betaH) / alphaH;
                        if (lo > hi) std::swap(lo, hi);
                        axisEtaLo = std::max(axisEtaLo, lo);
                        axisEtaHi = std::min(axisEtaHi, hi);
                    } else {
                        if (std::abs(betaH) > jMaxIH) {
                            etaInfeasible = true;
                            break;
                        }
                    }
                    if (cc.hmax == 0.0) break;  // signs identical
                }
                if (etaInfeasible) {
                    b.eta_min = 1.0;
                    b.eta_max = -1.0;
                    return b;
                }
                b.eta_min = std::max(b.eta_min, axisEtaLo);
                b.eta_max = std::min(b.eta_max, axisEtaHi);
                continue;
            }

            // Coupling reserve: worst-case f′·snap contribution.
            jMaxI -= std::abs(g * c.tangent[i]) * snapBudget;
            if (jMaxI <= 0.0) {
                b.eta_min = 1.0;
                b.eta_max = -1.0;
                return b;
            }

            if (std::abs(alpha) > static_cast<double>(MathConstants::EPSILON)) {
                double eta_lo = (-jMaxI - beta) / alpha;
                double eta_hi = ( jMaxI - beta) / alpha;
                if (eta_lo > eta_hi) std::swap(eta_lo, eta_hi);
                b.eta_min = std::max(b.eta_min, eta_lo);
                b.eta_max = std::min(b.eta_max, eta_hi);
            } else {
                if (std::abs(beta) > jMaxI) {
                    b.eta_min = 1.0;
                    b.eta_max = -1.0;
                    return b;
                }
            }
        }
        return b;
    }

    /**
     * @brief Coupled velocity feasibility at (coeffs, v, aBudget).
     *
     * The physical velocity demand of a coupled axis is
     *
     *   v_phys,i = T_i·v + f′(u)·(T_i·a + κ_i·v²),   u = T_i·v
     *
     * which the planner must keep within ±vmax_i. The gain f′ is the
     * law's derivative at the instantaneous axis velocity — constant c
     * for linear PA, velocity-dependent for nonlinear laws. Since the
     * velocity envelope is evaluated before the pulse shape is known,
     * the accel contribution is worst-cased over ±aBudget with sign
     * alignment:
     *
     *   |T_i|·v + |f′·T_i|·aBudget + |f′·κ_i|·v² ≤ vmax_i
     *
     * This is conservative during cruise (where a = 0 and the coupling
     * term vanishes) but sound everywhere. Purely geometric for
     * uncoupled axes — with f′ = 0 the check reduces to the classical
     * per-axis velocity limit already present in the envelope.
     */
    bool coupledVelocityFeasible(const KinematicCoefficients& c, double v,
                                 double aBudget) const {
        if (!limits_.axis.hasFeedforwardCoupling()) return true;
        const double v2 = v * v;
        for (size_t i = 0; i < Dim && i < c.tangent.size(); ++i) {
            const CouplingCoeffs cc = couplingCoeffsAtPoint(c, i, v);
            const double g = cc.jet.f1;
            if (g == 0.0) continue;
            const double Ti = std::abs(c.tangent[i]);
            const double demand = Ti * v +
                                  std::abs(g * c.tangent[i]) * aBudget +
                                  std::abs(g * c.curvature[i]) * v2;
            if (demand > static_cast<double>(limits_.axis.maxVelocity[i])) {
                return false;
            }
        }
        return true;
    }


    /**
     * @brief Forward state-machine simulation for fixed j* (snapspace).
     *
     * Walks the path from s=0 to s=s_f with 4D state (s, v, a, j),
     * selecting snap control at each step based on the j* guidance law.
     * Produces a sequence of SNAP and SINGULAR arcs. Computes the cost
     * J = ∫(w_t + w_j·j² + w_a·a²)dt in closed form.
     *
     * @param jStar The singular jerk level
     * @param record If true, store the arcs in arcs_
     * @return The total cost J
     */
#if 0 // Replaced by buildPulsePlan(); retained temporarily for algorithm history.
    double simulateAndCost(double jStar, bool record) {
        std::vector<Arc> tmp;
        double s = 0.0, t = 0.0;
        double v = v0_, a = 0.0, j = 0.0;
        double J = 0.0;

        const double dsStep = ds_;
        const double sEnd = sTotal_;

        double sigmaMax = static_cast<double>(limits_.path.maxPathSnap);
        if (sigmaMax <= 0.0) sigmaMax = 50000.0;
        double jMax = static_cast<double>(limits_.path.maxPathJerk);
        if (jMax <= 0.0) jMax = 5000.0;
        double aMax = static_cast<double>(limits_.path.maxPathAcceleration);
        if (aMax <= 0.0) aMax = 500.0;

        // v_lim query: backward-pass result (look-ahead from corners)
        auto vLimAt = [&](double sCur) -> double {
            double vGrid = vLimFineGrid_[fineGridIndex(sCur)];
            return lookAheadVLimit(sCur, vGrid);
        };

        // ── Forward pass (TOPP-RA) ──────────────────────────────────
        // At each grid step:
        //   1. vLim_now  = vLimAt(s)
        //   2. vLim_next = vLimAt(s + ds)
        //   3. a_max = min(aBoundMax, (vLim_next² - v²) / (2·ds))   ← don't overshoot
        //      a_min = max(aBoundMin, ...)                            ← don't undershoot
        //   4. a_des = choose based on j*:
        //        - v < vLim - margin → ramp jerk toward j*, let a build up
        //        - v ≈ vLim           → track vLim slope
        //        - v > vLim            → a_des = a_min (decelerate)
        //   5. j_des = (a_des - a) / dt
        //   6. σ_des = (j_des - j) / dt   (clamped to ±σMax)
        //   7. Propagate (s,v,a,j) by dt

        bool infeasible = false;
        int maxIter = static_cast<int>(constraintCacheSize_) * 200;
        double sPrevStuck = -1.0;
        int stuckCount = 0;

        for (int iter = 0; iter < maxIter && s < sEnd - 1e-10; ++iter) {
            // If v has dropped to ~0 after starting, the solver can't
            // continue (would need to re-accelerate from rest). Mark as
            // infeasible. Skip this check at the very start (iter==0)
            // since v0 may legitimately be 0.
            // Also skip if we're near a corner position — the solver may
            // legitimately have v≈0 at a corner with vC=0.
            if (iter > 0 && v < 1e-6 && s < sEnd - 1e-6) {
                // Check if we're near a corner with vC > 0 — if so, the solver
                // should be able to re-accelerate from the corner velocity.
                bool nearCorner = false;
                for (const auto& [sC, vC] : corners_) {
                    if (std::abs(sC - s) < dsStep * 2.0 && vC > 1e-3) {
                        nearCorner = true;
                        break;
                    }
                }
                if (!nearCorner) {
                    infeasible = true; break;
                }
            }

            auto aBounds = accelBoundsFromCache(gridIndex(s), v);
            if (aBounds.first > aBounds.second) {
                infeasible = true; break;
            }
            double aBoundMin = static_cast<double>(aBounds.first);
            double aBoundMax = static_cast<double>(aBounds.second);

            double vLimNow  = vLimAt(s);
            double vLimNext = vLimAt(std::min(s + dsStep, sEnd));

            // Acceleration that would bring v to vLimNext after ds:
            // v_next² = v² + 2·a·ds  →  a = (vLimNext² - v²) / (2·ds)
            double aTrack = (vLimNext * vLimNext - v * v) / (2.0 * dsStep);

            // a_max: don't accelerate more than needed to stay at/below vLim
            double aHi = std::min(aBoundMax, aTrack);
            // a_min: physical lower bound (can always decelerate)
            double aLo = aBoundMin;
            // If aHi < aLo, vLim is dropping faster than we can decelerate.
            if (aHi < aLo) aHi = aLo;

            // Choose desired acceleration based on v vs vLim.
            // The vLim profile from the backward pass encodes the braking
            // distance from rest (a=0, j=0), but the solver may have non-zero
            // (a, j) when braking begins. As a safety net, also check the
            // actual snapspace stopping distance from the current state.
            // If sStopFromState(v, a, j) exceeds the remaining distance to
            // the terminal corner, brake immediately regardless of v_lim.
            double a_des;
            double dtEst = dsStep / std::max(v, 1e-3);
            double margin = aMax * dtEst + 1e-3;

            // Predictive braking: check if we need to start braking now
            // to reach the nearest upcoming corner at the right velocity.
            // This catches cases where the v_lim profile (based on
            // sStopFromRest) is too aggressive.
            // We only check the NEAREST upcoming corner, not all corners,
            // because the solver needs to pass intermediate corners before
            // braking for the terminal one.
            // Skip predictive braking if the solver is already braking
            // (a < 0 and j < 0) — the v_lim tracking logic handles it.
            bool mustBrake = false;
            if (v > 1e-3 && (a > 0.0 || j > 0.0)) {
                double sStopCurrent = sStopFromState(v, a, j);
                for (const auto& [sC, vC] : corners_) {
                    if (sC <= s + 1e-6) continue;
                    // Found the nearest upcoming corner
                    double d = sC - s;
                    double sStopCorner = sStopFromRest(vC);
                    double decelDist = sStopCurrent - sStopCorner;
                    if (decelDist > d - 1e-6) {
                        mustBrake = true;
                    }
                    break;  // only check the nearest corner
                }
            }

            if (mustBrake || v > vLimNow + 1e-6) {
                // Must brake — decelerate as hard as possible
                a_des = aLo;
            } else if (v >= vLimNow - margin) {
                // At vLim — track it (follow the vLim slope)
                a_des = std::clamp(aTrack, aLo, aHi);
            } else {
                // Below vLim — accelerate using j* as the target jerk.
                // Don't clamp to aHi here — aHi may be very negative if
                // v_lim is dropping fast (e.g. after a corner with a
                // terminal corner ahead). The solver needs to accelerate
                // to re-gain speed after passing a corner, even if v_lim
                // is low. The v_lim tracking will catch up when v approaches
                // v_lim.
                double aFromJ = a + jStar * dtEst;
                a_des = std::max(aFromJ, aLo);
                // Only clamp to aLo (physical lower bound), not aHi
                // (which may be artificially low from v_lim tracking)
            }

            // Desired jerk to reach a_des. When accelerating from rest
            // (v < vLim, a < aHi), use j* as the target jerk. Otherwise
            // compute from a_des/dtEst. The dtEst clamp at 1.0s prevents
            // the v→0 singularity from making j_des → 0.
            // When mustBrake, use -jMax to reverse acceleration as fast as
            // possible (don't derive from a_des/dt which may be too slow).
            double dtEff = std::min(dtEst, 1.0);
            double j_des;
            if (mustBrake) {
                // Predictive braking: ramp jerk to -jMax immediately
                j_des = -jMax;
            } else if (v < vLimNow - margin && a < aHi - 1e-6 && a_des > 0.0) {
                // Acceleration phase: target jerk is j*
                j_des = std::clamp(jStar, -jMax, jMax);
            } else {
                j_des = (a_des - a) / std::max(dtEff, 1e-6);
                j_des = std::clamp(j_des, -jMax, jMax);
            }

            // Desired snap: bang-bang in snap (always use ±sigmaMax to
            // ramp jerk as fast as possible). The arc limiting logic
            // below shortens the arc when jerk reaches j_des, so the
            // SNAP arc covers exactly the distance needed to ramp.
            // When jerk is already at j_des, use sigma=0 (SINGULAR).
            double sigmaDes;
            double jErr = j_des - j;
            if (std::abs(jErr) < 0.5) {
                sigmaDes = 0.0;  // jerk is at target — SINGULAR
            } else {
                sigmaDes = std::copysign(sigmaMax, jErr);
            }

            // Determine arc type
            WeightedArcType arcType;
            double sigma;
            double jStarEff = j_des;

            if (v > 1e-6 && v >= vLimNow - margin && v <= vLimNow + 1e-6
                && std::abs(a) < 2.0 && std::abs(j) < 2.0
                && std::abs(sigmaDes) < 1.0) {
                // Cruise at vLim (only when v > 0)
                arcType = WeightedArcType::WALL;
                sigma = 0.0;
                j = 0.0;
                a = 0.0;
            } else if (std::abs(sigmaDes) < 1e-9) {
                arcType = WeightedArcType::SINGULAR;
                sigma = 0.0;
            } else if (sigmaDes > 0) {
                arcType = WeightedArcType::SNAP_PLUS;
                sigma = sigmaDes;
            } else {
                arcType = WeightedArcType::SNAP_MINUS;
                sigma = sigmaDes;
            }

            // Clamp snap if jerk would exceed bounds
            if (sigma > 0.0 && j >= jMax - 1e-6) {
                sigma = 0.0; arcType = WeightedArcType::SINGULAR;
            }
            if (sigma < 0.0 && j <= -jMax + 1e-6) {
                sigma = 0.0; arcType = WeightedArcType::SINGULAR;
            }

            // ── Step size: limit arc at switching points ──
            double dsArc = dsStep;
            if (s + dsArc > sEnd) dsArc = sEnd - s;

            // Limit arc when j reaches j_des (for SNAP arcs)
            if (arcType == WeightedArcType::SNAP_PLUS ||
                arcType == WeightedArcType::SNAP_MINUS) {
                double tauJ = (j_des - j) / sigma;
                if (tauJ > 1e-12 && tauJ < 1e6) {
                    double dsJ = SnapSeg::ds(v, a, j, sigma, tauJ);
                    if (dsJ > 0.0 && dsJ < dsArc) dsArc = dsJ;
                }
            }

            // Limit arc at corners
            if (!corners_.empty()) {
                auto it = std::lower_bound(corners_.begin(), corners_.end(),
                    s, [](const std::pair<double,double>& c, double val) {
                        return c.first < val; });
                for (; it != corners_.end() && it->first <= s + dsArc + 1e-9; ++it) {
                    double dCorner = it->first - s;
                    if (dCorner <= 1e-9) continue;
                    double vCorner = it->second;
                    if (vCorner >= v - 1e-6) continue;
                    double vAtCorner;
                    if (arcType == WeightedArcType::WALL) {
                        vAtCorner = v;
                    } else if (arcType == WeightedArcType::SINGULAR) {
                        double tau_c = SingularJSeg::tau_for_ds(v, a, jStarEff, dCorner);
                        vAtCorner = SingularJSeg::v(v, a, jStarEff, tau_c);
                    } else {
                        double tau_c = SnapSeg::tau_for_ds(v, a, j, sigma, dCorner);
                        vAtCorner = SnapSeg::v(v, a, j, sigma, tau_c);
                    }
                    if (vAtCorner > vCorner + 1e-6) {
                        dsArc = dCorner; break;
                    }
                }
            }

            // Limit arc when a reaches a bound (for SNAP arcs)
            if (arcType == WeightedArcType::SNAP_PLUS ||
                arcType == WeightedArcType::SNAP_MINUS) {
                for (double aBound : {aBoundMax, aBoundMin}) {
                    if (std::abs(sigma) < 1e-12) continue;
                    double disc = j * j - 2.0 * sigma * (a - aBound);
                    if (disc < 0.0) continue;
                    double sq = std::sqrt(disc);
                    for (double tauA : {(-j + sq) / sigma, (-j - sq) / sigma}) {
                        if (tauA > 1e-12 && tauA < 1e6) {
                            double dsA = SnapSeg::ds(v, a, j, sigma, tauA);
                            if (dsA > 0.0 && dsA < dsArc) dsArc = dsA;
                        }
                    }
                }
            }

            if (dsArc < 1e-12) dsArc = 1e-12;
            if (dsArc > dsStep) dsArc = dsStep;  // safety: don't exceed step size

            // ── Propagate ──
            double tau, v1, a1, j1;
            bool stoppedBeforeEnd = false;

            if (arcType == WeightedArcType::WALL) {
                tau = dsArc / std::max(v, 1e-12);
                v1 = v; a1 = 0.0; j1 = 0.0;
            } else if (arcType == WeightedArcType::SINGULAR) {
                double jUse = jStarEff;
                double sMax = std::numeric_limits<double>::infinity();
                if (a < 0.0 && jUse <= 0.0) {
                    double tStop = SnapSeg::timeToStop(v, a, jUse, 0.0);
                    if (std::isfinite(tStop))
                        sMax = SingularJSeg::ds(v, a, jUse, tStop);
                }
                if (sMax < dsArc) {
                    dsArc = std::max(sMax, 0.0);
                    tau = SingularJSeg::tau_for_ds(v, a, jUse, dsArc);
                    v1 = 0.0;
                    a1 = SingularJSeg::a(a, jUse, tau);
                    j1 = jUse;
                    stoppedBeforeEnd = (s + dsArc < sEnd - 1e-6);
                } else {
                    tau = SingularJSeg::tau_for_ds(v, a, jUse, dsArc);
                    v1 = SingularJSeg::v(v, a, jUse, tau);
                    a1 = SingularJSeg::a(a, jUse, tau);
                    j1 = jUse;
                }
            } else {
                // SNAP
                double sMax = SnapSeg::maxForwardDistance(v, a, j, sigma);
                if (sMax < dsArc) {
                    dsArc = std::max(sMax, 0.0);
                    tau = SnapSeg::tau_for_ds(v, a, j, sigma, dsArc);
                    if (tau <= 0.0) tau = 1e-12;
                    v1 = SnapSeg::v(v, a, j, sigma, tau);
                    a1 = SnapSeg::a(a, j, sigma, tau);
                    j1 = SnapSeg::j(j, sigma, tau);
                    if (v1 < 0.0) { v1 = 0.0; stoppedBeforeEnd = (s + dsArc < sEnd - 1e-6); }
                } else {
                    tau = SnapSeg::tau_for_ds(v, a, j, sigma, dsArc);
                    v1 = SnapSeg::v(v, a, j, sigma, tau);
                    a1 = SnapSeg::a(a, j, sigma, tau);
                    j1 = SnapSeg::j(j, sigma, tau);
                }
            }

            // Clamp v1 to vLim at end of arc
            double vLimEnd = vLimAt(std::min(s + dsArc, sEnd));
            if (v1 > vLimEnd + 1e-6) {
                // Shorten arc to where v reaches vLimEnd (bisection on tau)
                if (arcType == WeightedArcType::SNAP_PLUS ||
                    arcType == WeightedArcType::SNAP_MINUS) {
                    auto fval = [&](double tt) {
                        return SnapSeg::v(v, a, j, sigma, tt) - vLimEnd; };
                    double lo = 0.0, hi = tau;
                    if (fval(lo) <= 0.0 && fval(hi) >= 0.0) {
                        for (int b = 0; b < 60; ++b) {
                            double mid = 0.5*(lo+hi);
                            if (fval(mid) > 0) hi = mid; else lo = mid;
                            if (hi - lo < 1e-14) break;
                        }
                        tau = 0.5*(lo+hi);
                        dsArc = SnapSeg::ds(v, a, j, sigma, tau);
                        v1 = vLimEnd;
                        a1 = SnapSeg::a(a, j, sigma, tau);
                        j1 = SnapSeg::j(j, sigma, tau);
                    }
                } else if (arcType == WeightedArcType::SINGULAR) {
                    double jUse = jStarEff;
                    if (std::abs(jUse) > 1e-12) {
                        double disc = a*a - 2.0*jUse*(v - vLimEnd);
                        if (disc > 0.0) {
                            double tauV = (-a + std::sqrt(disc)) / jUse;
                            if (tauV > 0.0 && tauV < tau) {
                                tau = tauV;
                                dsArc = SingularJSeg::ds(v, a, jUse, tau);
                                v1 = vLimEnd;
                                a1 = SingularJSeg::a(a, jUse, tau);
                                j1 = jUse;
                            }
                        }
                    } else if (std::abs(a) > 1e-12) {
                        double tauV = (vLimEnd - v) / a;
                        if (tauV > 0.0 && tauV < tau) {
                            tau = tauV;
                            dsArc = SingularJSeg::ds(v, a, jUse, tau);
                            v1 = vLimEnd; a1 = a; j1 = jUse;
                        }
                    }
                }
            }
            if (v1 < 0.0) v1 = 0.0;
            // Safety: ensure dsArc is still valid after vLim clamping
            if (dsArc < 1e-12) dsArc = 1e-12;
            if (dsArc > dsStep) dsArc = dsStep;
            j1 = std::clamp(j1, -jMax, jMax);
            auto aEndB = accelBoundsFromCache(gridIndex(s + dsArc), v1);
            a1 = std::clamp(a1, static_cast<double>(aEndB.first),
                                 static_cast<double>(aEndB.second));

            // ── Cost increment (closed-form ∫(w_t + w_j·j² + w_a·a²)dt) ──
            double dJ;
            if (arcType == WeightedArcType::SINGULAR) {
                double jUse = jStarEff;
                double intJ2 = jUse * jUse * tau;
                double intA2 = a*a*tau + a*jUse*tau*tau
                    + (jUse*jUse)/3.0 * tau*tau*tau;
                dJ = w_.w_t * tau + w_.w_j * intJ2 + w_.w_a * intA2;
            } else if (arcType == WeightedArcType::WALL) {
                dJ = w_.w_t * tau;
            } else {
                double s_ = sigma;
                double intJ2 = j*j*tau + j*s_*tau*tau
                    + (s_*s_*tau*tau*tau)/3.0;
                double intA2 = a*a*tau + a*j*tau*tau
                    + (j*j + a*s_)/3.0 * tau*tau*tau
                    + (j*s_)/4.0 * tau*tau*tau*tau
                    + (s_*s_)/20.0 * tau*tau*tau*tau*tau;
                dJ = w_.w_t * tau + w_.w_j * intJ2 + w_.w_a * intA2;
            }
            J += dJ;

            // ── Record arc ──
            if (record) {
                Arc arc;
                arc.type = arcType;
                arc.s0 = s;
                arc.s1 = s + dsArc;
                arc.t0 = t;
                arc.v0 = v;
                arc.a0 = a;
                arc.j0 = j;
                arc.sigma = sigma;
                arc.j_star = jStarEff;
                arc.duration = tau;
                arc.eta = sigma;
                arc.a_star = jStarEff;
                tmp.push_back(arc);
            }

            // Advance
            s += dsArc;
            t += tau;
            v = v1;
            a = a1;
            j = j1;

            // Safety: if s went backwards or v is NaN, something is wrong
            if (s < 0.0 || !std::isfinite(v) || !std::isfinite(s)) {
                infeasible = true; break;
            }

            // Stuck detection: if s didn't advance meaningfully, count it.
            // If stuck for too many iterations, mark infeasible.
            if (s - sPrevStuck < 1e-9) {
                ++stuckCount;
                if (stuckCount > 200) {
                    infeasible = true; break;
                }
            } else {
                stuckCount = 0;
                sPrevStuck = s;
            }

            if (stoppedBeforeEnd) {
                J += 1e8 * (sEnd - s);
                break;
            }
        }

        // ── Feasibility check ──
        if (infeasible || s < sEnd - 1e-6) {
            if (record) arcs_.clear();
            lastCost_ = 1e12;
            lastS_ = s;
            lastV_ = v;
            return 1e12;
        }

        // Terminal velocity tolerance: allow small residual (snapspace
        // discretization makes exact v=0 difficult)
        if (std::abs(v - vf_) > 0.5) {
            // Large residual — add heavy penalty (consistent for record/non-record)
            J += 1e6 * std::abs(v - vf_);
        } else if (std::abs(v - vf_) > 1e-3) {
            // Small residual — add penalty but don't reject
            J += 1e3 * std::abs(v - vf_);
        }

        if (record) {
            arcs_ = std::move(tmp);
            lastJStar_ = jStar;
        }

        lastCost_ = J;
        lastS_ = s;
        lastV_ = v;
        return J;
    }
#endif
};


// ============================================================================
// Section 6+7: The VelocityProfiler Adapter
// ============================================================================

/**
 * @brief Pareto time-energy-optimal velocity profiler.
 *
 * Implements the VelocityProfiler interface. Solves the weighted-cost
 * optimal control problem J = ∫[w_t + w_a·a²]dt using Pontryagin's
 * maximum principle, producing a trajectory of BANG and SINGULAR arcs.
 *
 * The weight ratio w_a/w_t controls the time-energy tradeoff:
 * - w_a = 0 → pure time-optimal (TOPPRA; a* → a_max)
 * - w_a > 0 → smooth compromise (a* < a_max, less jerk, more time)
 *
 * The output is both a tabulated VelocityProfile (for backward
 * compatibility) and a WeightedSwitchingStructure (for exact sampling).
 *
 * @tparam Dim Spatial dimension
 * @tparam T   Numeric type (default: double)
 */
template<size_t Dim, typename T = double>
class ParetoTimeEnergyOptimalVelocityPlanner : public VelocityProfiler<Dim, T> {
public:
    using Path = PathAdapter<Dim, T>;
    using Limits = KinematicLimits<Dim, T>;
    using Evaluator = ConstraintEvaluator<Dim, T>;
    using WSS = WeightedSwitchingStructure<Dim, T>;
    using Solver = WeightedTimeEnergySolver<Dim, T>;

    /**
     * @brief Constructor.
     * @param limits Kinematic limits (per-axis and path-level).
     * @param w Cost weights (w_t must be > 0; w_a = 0 recovers TOPPRA).
     */
    explicit ParetoTimeEnergyOptimalVelocityPlanner(
        Limits limits = {},
        CostWeights w = {})
        : limits_(std::move(limits))
        , weights_(w) {}

    /**
     * @brief Compute a weighted time-energy-optimal velocity profile.
     *
     * Solves the weighted-cost problem and produces a WeightedSwitchingStructure
     * wrapped in an AnalyticalSSRVelocityProfile.
     * @param path Path to profile.
     * @param feedRate Nominal feed rate [units/s].
     * @param startVelocity Initial velocity [units/s] (default 0).
     * @param endVelocity Final velocity [units/s] (default 0).
     * @param constraintCacheSize Number of cached constraint samples.
     * @param startAcceleration Initial acceleration [units/s^2] (default 0).
     * @param startJerk Initial jerk [units/s^3] (default 0).
     * @return Generated profile (never null; falls back to a sampled profile
     *         when the problem is infeasible — inspect failureReason()).
     */
    std::unique_ptr<VelocityProfile> computeProfile(
        const Path& path,
        T feedRate,
        T startVelocity = T(0),
        T endVelocity = T(0),
        size_t constraintCacheSize = 100,
        T startAcceleration = T(0),
        T startJerk = T(0)) override {

        wss_.reset();
        pathCopy_.reset();
        lastFailure_.clear();

        if (path.numSegments() == 0) {
            lastFailure_ = "Path contains no segments";
            return std::make_unique<SampledVelocityProfile>();
        }

        T pathLength = path.totalLength();
        if (pathLength <= T(0)) {
            lastFailure_ = "Path has non-positive length";
            return std::make_unique<SampledVelocityProfile>();
        }

        // Validate inputs (same guards as other profilers)
        if (constraintCacheSize < 2) {
            lastFailure_ = "At least two constraint samples are required";
            return std::make_unique<SampledVelocityProfile>();
        }
        if (feedRate <= T(0)) {
            lastFailure_ = "Feed rate must be positive";
            return std::make_unique<SampledVelocityProfile>();
        }
        if (limits_.path.maxPathAcceleration <= T(0)) {
            lastFailure_ = "Path acceleration limit must be positive";
            return std::make_unique<SampledVelocityProfile>();
        }
        if (limits_.path.maxCentripetalAcceleration < T(0)) {
            lastFailure_ = "Centripetal acceleration limit cannot be negative";
            return std::make_unique<SampledVelocityProfile>();
        }
        if (std::abs(startAcceleration) > T(1e-12) ||
            std::abs(startJerk) > T(1e-12)) {
            // The current endpoint API has no final acceleration/jerk
            // parameters. Treating nonzero initial higher derivatives as
            // zero would silently create a discontinuity, so reject them.
            lastFailure_ =
                "Nonzero initial acceleration or jerk is not representable by this endpoint API";
            return std::make_unique<SampledVelocityProfile>();
        }

        // If w_a = 0, this degenerates to time-optimal. We still solve
        // via the same machinery (a* → a_max), but the user could also
        // use AnalyticalJerkLimitedTOPPRA directly for that case.
        CostWeights wEff = weights_;
        if (wEff.w_t <= 0.0) {
            // The problem is ill-posed without a positive time weight.
            lastFailure_ = "Time weight must be positive";
            return std::make_unique<SampledVelocityProfile>();
        }

        // Clamp an overspeed start velocity to the lesser of the feed rate
        // and the actual velocity limit at the path start.
        T v0 = startVelocity;
        Evaluator startEval(limits_, feedRate);
        T vStartLim = std::min(feedRate,
                               startEval.velocityLimit(T(0), path));
        if (v0 > vStartLim) {
            v0 = vStartLim;
        }

        // Keep the path alive for the WSS by taking shared ownership.
        auto pathCopy = std::make_shared<Path>(path);
        pathCopy_ = pathCopy;

        // --- Dwell handling: split path at dwell points ---
        //
        // G4 dwell commands require the tool to stop (v=0) at specific arc
        // lengths for a given duration. If we solve the entire path at once,
        // the velocity limit function returns 0 at dwell positions (corner
        // velocity = 0), which makes the WALL arc duration integral
        // ∫ 1/v_lim ds diverge. Clamping to a small positive value is a
        // workaround that fails with consecutive dwells on short segments.
        //
        // The correct approach is to split the path at dwell points into
        // sub-paths, solve each sub-path independently with v=0 boundary
        // conditions at the split points, then insert DWELL arcs between
        // the sub-path solutions. This way:
        //   - The velocity limit never returns 0 inside a sub-path
        //   - Any number of consecutive dwells works (zero-length sub-paths
        //     produce no arcs, just the DWELL arcs)
        //   - Each dwell is individually trackable as a separate DWELL arc
        //
        const auto& dwellPoints = pathCopy->dwellPoints();
        std::vector<typename WSS::Arc> arcs;
        double optimalAStar = 0.0;
        double costValue = 0.0;

        // --- Split handling: partition the path into sub-paths ---
        //
        // A sub-path solve uses one snap-space pulse under bounds taken as
        // the *minimum* of the velocity/acceleration/jerk limits over its
        // interval (see globalBounds). That conservatism is fine for a
        // homogeneous interval, but collapses a heterogeneous toolpath to
        // its weakest point: a slow extrusion segment caps adjacent rapids,
        // a restrictive corner imposes its crossing speed on the whole
        // path, and a curvature discontinuity drags down jerk everywhere.
        //
        // Two kinds of split points localize the min bounds to the
        // interval they actually govern:
        //   1. Dwell points (G4): boundary velocity 0 plus a DWELL arc
        //      (the original splitting mechanism — it also keeps the
        //      1/v_lim wall-duration integral finite).
        //   2. Limit discontinuities: piece boundaries where the per-piece
        //      feed rate changes or where the junction model demands a
        //      real slowdown (finite, binding corner velocity). The
        //      enforced boundary velocity is the junction crossing speed
        //      min(cornerVel, feedL, feedR, machine caps).
        //
        // If any sub-path solve fails, the junction splits are dropped and
        // the code falls back to the previous behaviour (dwell-only splits,
        // or a single whole-path solve), so correctness is never worse
        // than before.
        struct PathSplit {
            double s;         /**< Arc-length position of the split */
            double boundaryV; /**< Enforced crossing velocity (0 for dwells) */
            double dwell;     /**< Dwell duration in seconds (may be 0) */
            bool isDwell;     /**< True for G4 dwells (even zero-duration),
                                   false for velocity junctions */
            bool interiorMin = false; /**< True for splits at interior
                                   velocity-limit minima — the newest
                                   mechanism, dropped first on fallback */
            bool isStamp = false;   /**< True when a binding corner-velocity
                                   stamp forces this split — a hard point
                                   constraint that survives EVERY fallback
                                   (a feed-step-only split may be dropped;
                                   a stamp may never be crossed faster) */
        };

        std::vector<PathSplit> splits;
        for (const auto& [s, dur] : dwellPoints)
            splits.push_back({s, 0.0, dur, true});
        bool haveJunctionSplits = false;

        if (pathCopy->hasPerSegmentVelocityLimits()) {
            const auto& segs = pathCopy->segments();
            const auto& feeds = pathCopy->segmentMaxVelocities();
            const auto& corners = pathCopy->cornerVelocities();
            const double infD = std::numeric_limits<double>::infinity();
            const double machineCap = std::min(
                static_cast<double>(feedRate),
                static_cast<double>(limits_.path.maxPathVelocity));
            for (size_t i = 1; i < segs.size(); ++i) {
                const double fL = (i - 1 < feeds.size()) ? feeds[i - 1] : infD;
                const double fR = (i < feeds.size()) ? feeds[i] : infD;
                const double cornerV =
                    (i < corners.size()) ? corners[i] : infD;
                const bool feedChange =
                    (std::isinf(fL) != std::isinf(fR)) ||
                    (std::isfinite(fL) && std::isfinite(fR) &&
                     std::abs(fL - fR) > 1e-3 * std::min(fL, fR));
                const bool bindingCorner =
                    std::isfinite(cornerV) &&
                    cornerV < 0.98 * std::min({fL, fR, machineCap});
                if (!feedChange && !bindingCorner) continue;
                const double crossV =
                    std::min({cornerV, fL, fR, machineCap});
                splits.push_back(
                    {segs[i].cumulativeArcLength, crossV, 0.0, false,
                     false, bindingCorner});
                haveJunctionSplits = true;
            }
        }

        // Certified envelope over the whole path: every point where the
        // limit can be extremal or change binding term — the deep valleys
        // the level-set partition exists to isolate are exactly its local
        // minima and the factor-2 transitions between adjacent candidates.
        // Replaces the former 1024-sample scan. Computed once here and
        // reused by the time-optimal split generation below.
        const auto envRes = ExactEnvelope<Dim, T>().analyze(
            *pathCopy, limits_, feedRate, 0.0,
            static_cast<double>(pathLength));

        // 3. Interior level-set splitting: a sub-path's scalar bounds are
        //    the MINIMUM of its velocity-limit samples, so one low point
        //    caps the whole interval it sits in. Partition the path into
        //    pieces where the limit varies by less than a factor of two —
        //    a staircase approximation of the true envelope: pieces grow
        //    dense in deep valleys (cusps, hairpins) and vanish on flats.
        //    Split points carry the +inf "auto" marker: solveSplit
        //    clamps each to the interval bound of BOTH adjacent pieces,
        //    so a crossing speed can never exceed what either side's
        //    own envelope supports.
        {
            const double Ltot = static_cast<double>(pathLength);
            if (Ltot > 0.0) {
                const auto& cand = envRes.candidates;
                const int nC = static_cast<int>(cand.size());
                if (nC >= 3) {
                    // Flank window: the former ±24 grid cells of a
                    // 1024-sample scan, expressed in path length.
                    const double W = 24.0 * Ltot / 1024.0;
                    const double dsScan = Ltot / 1024.0;
                    const int maxCuts = 32;
                    std::vector<double> cutS;
                    // Flank maxima over distance windows — two-pointer
                    // window on the sorted candidates, O(n).
                    std::vector<int> wl(nC), wr(nC);
                    {
                        int loI = 0, hiI = 0;
                        for (int i = 0; i < nC; ++i) {
                            while (loI < i &&
                                   cand[i].s - cand[loI].s > W) ++loI;
                            wl[i] = loI;
                            while (hiI < nC &&
                                   cand[hiI].s - cand[i].s <= W) ++hiI;
                            wr[i] = hiI;  // exclusive
                        }
                    }
                    const auto flankSide = [&](int i, bool left) {
                        double f = 0.0;
                        if (left) {
                            for (int k = wl[i]; k < i; ++k)
                                f = std::max(f, cand[k].v);
                        } else {
                            for (int k = i + 1; k < wr[i]; ++k)
                                f = std::max(f, cand[k].v);
                        }
                        return f;
                    };
                    const auto deepAt = [&](int i) -> bool {
                        const double flank =
                            std::min(flankSide(i, true), flankSide(i, false));
                        return flank > 0.0 && cand[i].v < 0.5 * flank;
                    };
                    // Certified candidates are sparse: between consecutive
                    // ones the limit has no interior extremum or term
                    // crossing, so it is monotone there. Edge cuts are
                    // bisected threshold crossings of the limit function
                    // itself — candidate positions alone cannot bracket a
                    // narrow valley.
                    Evaluator edgeEval(limits_, feedRate);
                    const auto vLimAt = [&](double s) {
                        return static_cast<double>(edgeEval.velocityLimit(
                            static_cast<T>(s), *pathCopy));
                    };
                    // First s in [lo,hi] with vLim < thr (left valley
                    // edge); if v(lo) is already below, returns ~lo —
                    // the valley extends past the bracket.
                    const auto leftEdge = [&](double lo, double hi,
                                              double thr) {
                        for (int it = 0; it < 60; ++it) {
                            const double m = 0.5 * (lo + hi);
                            if (vLimAt(m) < thr) hi = m; else lo = m;
                        }
                        return hi;
                    };
                    // First s ≥ lo with vLim ≥ thr (right valley edge);
                    // if v(hi) stays below, returns hi.
                    const auto rightEdge = [&](double lo, double hi,
                                               double thr) {
                        for (int it = 0; it < 60; ++it) {
                            const double m = 0.5 * (lo + hi);
                            if (vLimAt(m) < thr) lo = m; else hi = m;
                        }
                        return hi;
                    };
                    for (int i = 1; i + 1 < nC; ++i) {
                        if (!deepAt(i)) continue;
                        // A deep run is bracketed by cuts at the valley
                        // EDGES — the positions where the limit crosses
                        // back to flank level — so the whole dip lives
                        // strictly INSIDE a slow piece. Cutting inside
                        // the valley (at a deep candidate or at a sparse
                        // flanking candidate) leaves κ/jounce tails inside
                        // the neighbouring fast pieces, whose
                        // interval-minimum bounds then collapse to the
                        // dip speed via the authority-headroom checks.
                        const int i0 = i;
                        const double thrL = flankSide(i0, true);
                        if (thrL > 0.0) {
                            int iL = i0 - 1;
                            while (iL > 0 && cand[iL].v < thrL) --iL;
                            double edge =
                                leftEdge(cand[iL].s, cand[i0].s, thrL);
                            // Prefer the structural boundary: the nearest
                            // segment junction at or before the bisected
                            // crossing. The v_lim crossing saturates at
                            // the feed cap while κ/jounce are still
                            // large — a blend's shoulder can extend past
                            // the crossing, so cutting there leaves the
                            // tail inside the fast piece, whose
                            // authority-headroom checks then collapse
                            // its bound. At a junction κ,jounce → 0 by
                            // construction. The search window is centred
                            // on the crossing itself — candidate
                            // positions sit a few nm inside the blend,
                            // which previously excluded the junction.
                            {
                                const double snapW =
                                    std::max(4.0 * dsScan, 0.5);
                                double bestJ = -1.0;
                                for (const auto& sg :
                                     pathCopy->segments()) {
                                    const double sj = static_cast<double>(
                                        sg.cumulativeArcLength);
                                    if (sj >= edge) break;
                                    if (sj < edge - snapW) continue;
                                    if (vLimAt(sj) <
                                        thrL * (1.0 - 1e-9))
                                        continue;
                                    bestJ = sj;
                                }
                                if (bestJ >= 0.0) edge = bestJ;
                            }
                            cutS.push_back(edge);
                        }
                        double level = cand[i].v;
                        while (i + 1 < nC) {
                            const int j = i + 1;
                            if (!deepAt(j)) break;
                            ++i;
                            // Inside a deep run: factor-of-two level set
                            // on consecutive deep candidates.
                            if (cand[j].v < 0.5 * level ||
                                cand[j].v > 2.0 * level) {
                                level = cand[j].v;
                                cutS.push_back(cand[j].s);
                                if (static_cast<int>(cutS.size()) >=
                                    maxCuts)
                                    break;
                            }
                        }
                        const double thrR = flankSide(i, false);
                        if (thrR > 0.0) {
                            int iR = i + 1;
                            while (iR + 1 < nC && cand[iR].v < thrR) ++iR;
                            double edge =
                                rightEdge(cand[i].s, cand[iR].s, thrR);
                            // Same junction preference as the left edge:
                            // nearest recovered junction at or after the
                            // crossing, windowed around the crossing
                            // rather than the candidate span.
                            {
                                const double snapW =
                                    std::max(4.0 * dsScan, 0.5);
                                for (const auto& sg :
                                     pathCopy->segments()) {
                                    const double sj = static_cast<double>(
                                        sg.cumulativeArcLength);
                                    if (sj <= edge) continue;
                                    if (sj > edge + snapW) break;
                                    if (vLimAt(sj) <
                                        thrR * (1.0 - 1e-9))
                                        continue;
                                    edge = sj;
                                    break;
                                }
                            }
                            cutS.push_back(edge);
                        }
                    }
                    // Collapse only near-coincident cuts (adjacent runs
                    // can emit the same bracket edge). A wider merge
                    // window would fuse a narrow valley's two edge cuts
                    // back into one, re-creating the dip-inside-piece
                    // collapse the bracketing exists to prevent.
                    {
                        std::vector<double> filtered;
                        const double mergeD =
                            1e-6 * std::max(1.0, Ltot);
                        for (const double s : cutS) {
                            if (filtered.empty() ||
                                s - filtered.back() > mergeD)
                                filtered.push_back(s);
                        }
                        cutS = std::move(filtered);
                    }
                    for (const double sCut : cutS) {
                        if (sCut < 4.0 * dsScan ||
                            sCut > Ltot - 4.0 * dsScan)
                            continue;
                        // Skip cuts adjacent to dwell/junction splits —
                        // that machinery already localises those regions.
                        bool nearSplit = false;
                        for (const auto& sp : splits) {
                            if (sp.interiorMin) continue;
                            if (std::abs(sp.s - sCut) < 6.0 * dsScan) {
                                nearSplit = true;
                                break;
                            }
                        }
                        if (nearSplit) continue;
                        // +inf boundary is the "auto" marker: solveSplit
                        // clamps it to min(bound_left, bound_right), the
                        // optimal consistent crossing speed.
                        splits.push_back(
                            {sCut,
                             std::numeric_limits<double>::infinity(),
                             0.0, false, true});
                        haveJunctionSplits = true;
                    }
                }
            }
        }

        // Sort by arc length and merge coincident points. A dwell always
        // wins over a junction (its boundary velocity is 0 anyway), but
        // consecutive dwells at the same position are kept as separate
        // entries — each G4 produces its own DWELL arc.
        std::stable_sort(splits.begin(), splits.end(),
                  [](const PathSplit& a, const PathSplit& b) {
                      return a.s < b.s;
                  });
        {
            std::vector<PathSplit> merged;
            merged.reserve(splits.size());
            for (const auto& sp : splits) {
                if (!merged.empty() && sp.s - merged.back().s < 1e-9) {
                    if (sp.isDwell) {
                        if (merged.back().isDwell) {
                            merged.push_back(sp);  // dwell after dwell
                        } else {
                            // Junction coincident with a dwell: drop it.
                            merged.back() = sp;
                        }
                    } else if (!merged.back().isDwell) {
                        merged.back().boundaryV = std::min(
                            merged.back().boundaryV, sp.boundaryV);
                        merged.back().isStamp =
                            merged.back().isStamp || sp.isStamp;
                    }
                    // else: junction coincident with a dwell -> dropped
                } else {
                    merged.push_back(sp);
                }
            }
            splits = std::move(merged);
        }

        // Helper: create a DWELL arc at position s with duration dur
        auto makeDwellArc = [](double s, double dur) {
            typename WSS::Arc arc;
            arc.type = WeightedArcType::DWELL;
            arc.s0 = s;
            arc.s1 = s;
            arc.v0 = 0.0;
            arc.a0 = 0.0;
            arc.eta = 0.0;
            arc.a_star = 0.0;
            arc.duration = dur;
            return arc;
        };

        // Solve the path split into sub-paths at the given split points.
        // On success fills `arcs`, `optimalAStar`, `costValue` and returns
        // true; on failure sets `failReason` and returns false, leaving
        // the output vectors untouched.
        const auto solveSplit = [&](const std::vector<PathSplit>& sp,
                                    std::string& failReason) -> bool {
            std::vector<typename WSS::Arc> tmpArcs;
            double tmpCost = 0.0;
            double tmpAStar = 0.0;
            bool firstSolve = true;

            const auto& originalPath = pathCopy->inner();

            // Phase 1 — per-piece contexts: trimmed sub-path, feed/corner
            // mapping, solver, and the piece's own interval bound. The
            // bounds are needed up front because every split boundary is
            // clamped to what BOTH adjacent pieces actually support —
            // a crossing speed either side cannot reach makes the whole
            // split infeasible, and only the sub-solve's own bound
            // computation knows it. deque keeps the Path objects at
            // stable addresses (Solver stores a reference).
            struct PieceCtx {
                double sStart = 0.0;
                double sEnd = 0.0;
                std::unique_ptr<Path> adapter;
                std::unique_ptr<Solver> solver;
                double bound =
                    std::numeric_limits<double>::infinity();
                bool haveBound = false;  /**< bound was computed */
                size_t cacheSize = 200;  /**< length-scaled grid size */
            };
            std::deque<PieceCtx> pcs(sp.size() + 1);
            for (size_t i = 0; i <= sp.size(); ++i) {
                auto& pc = pcs[i];
                pc.sStart = (i == 0) ? 0.0 : sp[i - 1].s;
                pc.sEnd = (i == sp.size())
                    ? static_cast<double>(pathLength) : sp[i].s;
                if (pc.sEnd - pc.sStart < 1e-9) continue;  // zero-length

                auto subNurbsPath = originalPath.trim(pc.sStart, pc.sEnd);
                pc.adapter =
                    std::make_unique<Path>(std::move(subNurbsPath));

                // Set segment velocity limits and corner velocities on
                // the sub-path. We need to map the original path's
                // per-segment feed rates and corner velocities to the
                // sub-path's segments.
                //
                // Important: we must NOT use maxVelocityAtArcLength() on
                // the original path, because it includes the dwell corner
                // velocities (set to 0 by setDwellPoints), which would
                // make the sub-path's feed rates 0 near dwell positions.
                // Instead, we use segmentMaxVelocities() directly and
                // recompute corner velocities fresh on the sub-path.
                if (pathCopy->hasPerSegmentVelocityLimits()) {
                    // Map original segment feed rates to sub-path segments.
                    // The original path's segments are indexed by piece
                    // index. The sub-path's pieces may be trimmed versions
                    // of the original pieces, so we need to find which
                    // original piece each sub-path piece corresponds to.
                    const auto& origFeedRates =
                        pathCopy->segmentMaxVelocities();
                    const auto& subSegs = pc.adapter->segments();

                    std::vector<double> subFeedRates;
                    subFeedRates.reserve(subSegs.size());
                    for (size_t j = 0; j < subSegs.size(); ++j) {
                        // Find the original segment that contains the
                        // midpoint of this sub-path segment.
                        double subMidLocal =
                            subSegs[j].cumulativeArcLength +
                            subSegs[j].arcLength * 0.5;
                        double globalS = pc.sStart + subMidLocal;
                        // Binary search for the original segment containing
                        // globalS. origSegs is sorted by cumulativeArcLength.
                        size_t origIdx = pathCopy->segmentIndexAtArcLength(
                            static_cast<T>(globalS));
                        if (origIdx < origFeedRates.size()) {
                            subFeedRates.push_back(origFeedRates[origIdx]);
                        } else {
                            subFeedRates.push_back(
                                std::numeric_limits<double>::infinity());
                        }
                    }
                    pc.adapter->setSegmentVelocityLimits(subFeedRates);

                    // Compute corner velocities on the sub-path fresh.
                    // This computes the correct corner velocities at
                    // internal junctions based on the sub-path's geometry.
                    // At the sub-path boundaries (s=0 and s=end), the
                    // corner velocities default to infinity, which is
                    // correct since the boundary velocity constraint is
                    // enforced by the solver's boundary velocities.
                    //
                    // Use the same centripetal acceleration limit as the
                    // planner's kinematic limits. The junction deviation
                    // (0.05 mm) is a fixed default — PathAdapter doesn't
                    // store the value used by the caller, so we use the
                    // same default as GCodeProcessor.
                    pc.adapter->computeCornerVelocities(
                        0.05,
                        static_cast<double>(
                            limits_.path.maxCentripetalAcceleration));
                }

                pc.solver = std::make_unique<Solver>(
                    *pc.adapter, limits_, wEff, feedRate);
                // Grid density ~0.1 mm/node (capped at the caller's
                // cache size, floored at 32) keeps the bound build
                // proportional to piece length: a 1.5 mm sliver between
                // junctions does not need 200 coefficient evaluations.
                const double pieceLen = pc.sEnd - pc.sStart;
                pc.cacheSize = std::max<size_t>(
                    32, std::min(constraintCacheSize,
                        static_cast<size_t>(std::ceil(pieceLen / 0.1)) + 1));
                // Every split boundary is clamped to the interval bound
                // of BOTH adjacent pieces (phase 2), and the
                // transition-length enforcement (phase 2.5) needs the
                // same bound — compute it for every non-empty piece.
                // The bound build also checks that the piece can
                // execute its worst-case REQUESTED boundary transition:
                // junction/dwell stamps and the caller endpoints are
                // non-negotiable, while interior-min splits carry the
                // +inf auto marker (no requirement).
                const double entryReq = (i == 0)
                    ? static_cast<double>(v0) : sp[i - 1].boundaryV;
                const double exitReq = (i == sp.size())
                    ? static_cast<double>(endVelocity) : sp[i].boundaryV;
                pc.bound = pc.solver->intervalBound(
                    pc.cacheSize, entryReq, exitReq);
                pc.haveBound = true;
            }

            // Phase 2 — effective boundary velocities. Each split's
            // requested crossing speed is clamped to the interval bounds
            // of BOTH adjacent pieces: interior-min splits carry the
            // +inf "auto" marker (becoming min(boundL, boundR), the
            // optimal consistent crossing), while dwell and junction
            // requests can only ever be tightened, never raised.
            std::vector<double> effB(sp.size());
            for (size_t j = 0; j < sp.size(); ++j) {
                effB[j] = std::min({sp[j].boundaryV,
                                    pcs[j].bound, pcs[j + 1].bound});
            }
            // Phase 2.5 — transition-length enforcement: a piece too
            // short for its boundary-velocity pulse under its own bounds
            // would be reported infeasible by its sub-solve (e.g. a
            // narrow valley-bottom piece whose jerk bound degenerates).
            // Equalising its two boundary speeds to the lower value
            // gives a constant-speed crawl that always fits, so the
            // staircase keeps a slower but feasible solution instead of
            // dropping to the fallback.
            //
            // Iterate to a FIXED POINT: lowering a shared boundary can
            // *lengthen* the transition a decelerating left neighbour
            // needs (it must shed more speed), so a tightening cascades
            // up the chain — the former bounded-pass loop exited
            // mid-cascade and left pieces infeasible at solve time.
            // effB values only decrease and are bounded below, so the
            // loop converges; the pass cap is a safety net only.
            // Feasibility is checked against safeLen (stricter than the
            // solve-time gate's len+1e-10) so landed values cannot slip
            // through a tolerance gap.
            for (int pass = 0; pass < 256; ++pass) {
                bool changed = false;
                for (size_t i = 0; i <= sp.size(); ++i) {
                    auto& pc = pcs[i];
                    if (!pc.solver || !pc.haveBound) continue;
                    const double len = pc.sEnd - pc.sStart;
                    const double safeLen = len * (1.0 - 1e-6);
                    const double vL = (i == 0)
                        ? static_cast<double>(v0) : effB[i - 1];
                    const double vR = (i == sp.size())
                        ? static_cast<double>(endVelocity) : effB[i];
                    if (pc.solver->boundaryTransitionFeasible(
                            vL, vR, safeLen))
                        continue;
                    // Asymmetric remedy: keep the already-feasible
                    // side and bisect only the higher boundary down
                    // to the largest transition the piece can
                    // actually execute — min(vL,vR) forfeits real
                    // carry speed on short connectors. Feasibility
                    // is monotone in the varied side (accel distance
                    // grows with the exit speed, decel distance with
                    // the entry speed).
                    double lo = std::min(vL, vR);
                    double hi = std::max(vL, vR);
                    for (int k = 0; k < 24; ++k) {
                        const double mid = 0.5 * (lo + hi);
                        const double tL = (vR > vL) ? vL : mid;
                        const double tR = (vR > vL) ? mid : vR;
                        if (pc.solver->boundaryTransitionFeasible(
                                tL, tR, safeLen))
                            lo = mid;
                        else
                            hi = mid;
                    }
                    if (vR > vL) {
                        if (i < sp.size() && effB[i] > lo) {
                            effB[i] = lo;
                            changed = true;
                        }
                    } else {
                        if (i > 0 && effB[i - 1] > lo) {
                            effB[i - 1] = lo;
                            changed = true;
                        }
                    }
                }
                if (!changed) break;
            }
            // Safety net for the (unseen) non-converged case: any piece
            // still infeasible gets its higher boundary clamped to the
            // lower side — a constant-speed pulse always fits
            // (minDist(v,v,v)=0). Clamping re-cascades, so loop until
            // stable; values still only decrease.
            for (int pass = 0; pass < 32; ++pass) {
                bool changed = false;
                for (size_t i = 0; i <= sp.size(); ++i) {
                    auto& pc = pcs[i];
                    if (!pc.solver || !pc.haveBound) continue;
                    const double len = pc.sEnd - pc.sStart;
                    const double vL = (i == 0)
                        ? static_cast<double>(v0) : effB[i - 1];
                    const double vR = (i == sp.size())
                        ? static_cast<double>(endVelocity) : effB[i];
                    if (pc.solver->boundaryTransitionFeasible(
                            vL, vR, len * (1.0 - 1e-6)))
                        continue;
                    const double m = std::min(vL, vR);
                    if (vL > vR && i > 0 && effB[i - 1] > m) {
                        effB[i - 1] = m; changed = true;
                    }
                    if (vR > vL && i < sp.size() && effB[i] > m) {
                        effB[i] = m; changed = true;
                    }
                }
                if (!changed) break;
            }

            // Phase 3 — solve each non-empty piece between its effective
            // boundaries; original boundary velocities at the path ends.
            //
            // The per-piece solves are independent (each Solver owns its
            // trimmed sub-path and mutable caches), so they run on a
            // worker pool; arc assembly stays sequential to preserve
            // ordering and first-failure semantics.
            std::vector<std::vector<typename WSS::Arc>> subResults(
                pcs.size());
            std::vector<char> subOk(pcs.size(), 1);
            std::vector<std::string> subFail(pcs.size());
            {
                std::atomic<size_t> work{0};
                const size_t nWork = pcs.size();
                const auto solveOne = [&](size_t i) {
                    auto& pc = pcs[i];
                    if (pc.sEnd - pc.sStart < 1e-9 || !pc.solver) return;
                    const T subV0 = (i == 0)
                        ? v0 : static_cast<T>(effB[i - 1]);
                    const T subVEnd = (i == sp.size())
                        ? endVelocity : static_cast<T>(effB[i]);
                    auto subArcs =
                        pc.solver->solve(subV0, subVEnd, pc.cacheSize);
                    if (subArcs.empty()) {
                        subOk[i] = 0;
                        subFail[i] = pc.solver->failureReason();
                        return;
                    }
                    for (auto& arc : subArcs) {
                        arc.s0 += pc.sStart;
                        arc.s1 += pc.sStart;
                    }
                    subResults[i] = std::move(subArcs);
                };
                unsigned hw = std::thread::hardware_concurrency();
                const char* envT = std::getenv("TETHER_PLANNER_THREADS");
                size_t nThreads = envT ? std::strtoul(envT, nullptr, 10)
                                       : static_cast<size_t>(hw);
                if (nThreads == 0) nThreads = 1;
                nThreads = std::min(nThreads, std::max<size_t>(nWork, 1));
                if (nThreads <= 1 || nWork < 64) {
                    for (size_t i = 0; i < nWork; ++i) solveOne(i);
                } else {
                    // Hand out contiguous blocks: pieces solved
                    // together were allocated together in Phase 1, so a
                    // worker sweeping a block keeps its solver data
                    // cache-local instead of chasing scattered pieces.
                    constexpr size_t BLOCK = 256;
                    std::vector<std::thread> pool;
                    pool.reserve(nThreads);
                    for (size_t t = 0; t < nThreads; ++t) {
                        pool.emplace_back([&]() {
                            for (;;) {
                                const size_t i = work.fetch_add(BLOCK);
                                if (i >= nWork) break;
                                const size_t e =
                                    std::min(i + BLOCK, nWork);
                                for (size_t j = i; j < e; ++j)
                                    solveOne(j);
                            }
                        });
                    }
                    for (auto& th : pool) th.join();
                }
            }
            for (size_t i = 0; i <= sp.size(); ++i) {
                auto& pc = pcs[i];

                // Insert the DWELL arc that precedes this sub-path
                // (only when the split point is an actual dwell).
                if (i > 0 && sp[i - 1].isDwell) {
                    tmpArcs.push_back(
                        makeDwellArc(pc.sStart, sp[i - 1].dwell));
                    tmpCost += wEff.w_t * sp[i - 1].dwell;
                }

                // Skip zero-length sub-paths (consecutive splits)
                if (pc.sEnd - pc.sStart < 1e-9) continue;

                if (!subOk[i]) {
                    failReason = subFail[i];
                    return false;
                }
                if (firstSolve) {
                    tmpAStar = pc.solver->optimalAStar();
                    firstSolve = false;
                }
                tmpCost += pc.solver->costValue();

                tmpArcs.insert(tmpArcs.end(),
                               std::make_move_iterator(
                                   subResults[i].begin()),
                               std::make_move_iterator(
                                   subResults[i].end()));
            }

            arcs = std::move(tmpArcs);
            optimalAStar = tmpAStar;
            costValue = tmpCost;
            return true;
        };

        // ---------------------------------------------------------------
        // Time-optimal construction (snap-space TOPP-RA equivalent).
        //
        // Constraint points sit at every certified envelope candidate,
        // so each piece carries a single monotone envelope term. Boundary
        // speeds come from the classic backward/forward reachable sweep —
        // inverting the snap-limited transition distance at each
        // constraint point — and each piece's pulse peak is verified
        // pointwise against the envelope instead of capped at the
        // interval minimum. No interval-min collapse, no dense sampling:
        // the only envelope evaluations are at candidate positions and
        // at pulse-arc extrema, plus bisection root-finding.
        Evaluator envEvaluator(limits_, feedRate);
        const auto envAt = [&](double sGlobal) -> double {
            const double s = std::clamp(
                sGlobal, 0.0, static_cast<double>(pathLength));
            return static_cast<double>(envEvaluator.velocityLimit(
                static_cast<T>(s), *pathCopy)) *
                (1.0 - 1e-9);
        };
        constexpr double kEnvTol = 1e-6;
        // "At the ceiling" ease band: envAt carries a 1e-9 certification
        // margin, and boundary speeds are evaluated at neighbouring
        // positions, so a state sitting on the raw envelope can be a
        // few ulps above the margin-scaled value. States within the
        // band are legal ceiling states; the band is far below any
        // physical tolerance (~1e-7·v mm/s).
        const auto envEase = [](double v) {
            return 1e-7 * (1.0 + std::abs(v));
        };

        // Single numerical distance threshold for solver feasibility
        // decisions. Distances below 1e-5 mm are roundoff-scale artifacts,
        // not physical constraint violations.
        constexpr double kSolverEpsS = 1e-5;

        // Certified adaptive scan of g(τ) = v(τ) − env(s0 + ds(τ)) over
        // τ∈[0,dur]: returns the first τ where the envelope constraint
        // cannot be certified — a point evaluation below the envelope,
        // or an unresolved fp-scale gap — or +inf when the whole phase
        // is certified. The envelope is single-term and monotone
        // between consecutive ExactEnvelope candidates (its term only
        // changes at candidates), so a τ-interval is certified when
        //   max(v(ta), v(tb)) + J·h²/8  ≤  min(env(sa), env(sb))
        // with J = max|j| over the interval bounding |v''|. Failing
        // intervals split at interior env breakpoints first (the
        // monotone-env bound only holds within one term-span), then
        // halve in τ — adaptive refinement, never dense sampling.
        const auto firstEnvViolation =
            [&](double s0, double dur, const auto& vAtF,
                const auto& dsAtF, const auto& jAtF) -> double {
            const double infD =
                std::numeric_limits<double>::infinity();
            if (!(dur > 0.0)) return infD;
            if (vAtF(0.0) > envAt(s0) + envEase(vAtF(0.0)))
                return 0.0;
            const double sEnd = s0 + dsAtF(dur);
            if (vAtF(dur) > envAt(sEnd) + envEase(vAtF(dur)))
                return dur;
            // Arc-bounded ds→τ inverse: ds(τ) is monotone on a valid
            // phase (v ≥ 0), so bisection on the arc's own duration is
            // robust where an extrapolating bracket could overshoot
            // into the post-arc region.
            const auto tauInArc = [&](double dsq) {
                if (dsq <= 0.0) return 0.0;
                if (dsAtF(dur) <= dsq) return dur;
                double lo = 0.0, hi = dur;
                for (int k = 0; k < 60; ++k) {
                    const double mid = 0.5 * (lo + hi);
                    (dsAtF(mid) < dsq) ? lo = mid : hi = mid;
                }
                return 0.5 * (lo + hi);
            };
            // τ-positions of env breakpoints inside the arc's s-span.
            std::vector<double> tBps;
            for (const auto& c : envRes.candidates) {
                if (c.s <= s0 + 1e-9) continue;
                if (c.s >= sEnd - 1e-9) break;
                const double tb = tauInArc(c.s - s0);
                if (std::isfinite(tb) && tb > 1e-12 &&
                    tb < dur - 1e-12)
                    tBps.push_back(tb);
            }
            std::sort(tBps.begin(), tBps.end());
            tBps.push_back(dur);
            double bad = infD;
            double ta = 0.0, va = vAtF(0.0);
            const auto walk = [&](auto&& self, double la, double lb,
                                  double lva, double lvb) -> bool {
                const double h = lb - la;
                const double sa = s0 + dsAtF(la);
                const double sb = s0 + dsAtF(lb);
                const double eLo = std::min(envAt(sa), envAt(sb));
                const double J =
                    std::max(std::abs(jAtF(la)), std::abs(jAtF(lb)));
                const double vHi =
                    std::max(lva, lvb) + J * h * h * 0.125;
                if (vHi <= eLo + envEase(vHi))
                    return false;  // certified under the envelope
                if (h < 1e-12) {
                    const double lm = 0.5 * (la + lb);
                    if (vAtF(lm) > envAt(s0 + dsAtF(lm)) +
                                       envEase(vAtF(lm))) {
                        bad = lm;
                        return true;
                    }
                    return false;  // fp-scale residual: accept
                }
                const double lm = 0.5 * (la + lb);
                const double lvm = vAtF(lm);
                if (self(self, la, lm, lva, lvm)) return true;
                return self(self, lm, lb, lvm, lvb);
            };
            for (const double tb : tBps) {
                if (walk(walk, ta, tb, va, vAtF(tb))) break;
                ta = tb;
                va = vAtF(tb);
            }
            return bad;
        };

        // Arc-level envelope check: arc v(τ) must not exceed env(s).
        // Endpoints and interiorCap point constraints are checked
        // exactly; the interior is certified by firstEnvViolation's
        // adaptive bounded scan (no dense sampling). Arcs carry global
        // s — pass sOff=0 when they do.
        const auto arcsWithinEnvelope =
            [&](const std::vector<typename WSS::Arc>& wArcs,
                double sOff,
                const std::vector<std::pair<double, double>>*
                    interiorCaps = nullptr) -> bool {
            for (const auto& arc : wArcs) {
                if (arc.type == WeightedArcType::DWELL) continue;
                const double s0 = arc.s0 + sOff;
                const double s1 = arc.s1 + sOff;
                // Interior constraint points (skipped candidates) must
                // be satisfied exactly at their s-position.
                if (interiorCaps) {
                    for (const auto& [cs, cap] : *interiorCaps) {
                        if (cs <= s0 + 1e-9 || cs >= s1 - 1e-9)
                            continue;
                        // Arc-bounded ds→τ inverse: bisection on
                        // [0, dur] (ds monotone for a valid arc)
                        // — the extrapolating tau_for_ds can
                        // overshoot into the post-arc region and
                        // fail to converge.
                        double lo = 0.0, hi = arc.duration;
                        const auto dsOf = [&](double t) {
                            return arc.type ==
                                    WeightedArcType::SINGULAR
                                ? SingularJSeg::ds(arc.v0, arc.a0,
                                                   arc.j_star, t)
                                : SnapSeg::ds(arc.v0, arc.a0, arc.j0,
                                              arc.sigma, t);
                        };
                        for (int k = 0; k < 60; ++k) {
                            const double mid = 0.5 * (lo + hi);
                            (dsOf(mid) < cs - s0) ? lo = mid
                                                  : hi = mid;
                        }
                        const double tau = 0.5 * (lo + hi);
                        const double vMid =
                            arc.type == WeightedArcType::SINGULAR
                                ? SingularJSeg::v(arc.v0, arc.a0,
                                                  arc.j_star, tau)
                                : SnapSeg::v(arc.v0, arc.a0,
                                             arc.j0, arc.sigma, tau);
                        // envEase band: the emission lands on the
                        // margin-scaled envelope — a systematic
                        // ~1e-9·v excess over a cap folded from
                        // envAt is at-cap, not a violation.
                        if (vMid > cap + envEase(vMid)) {
                            if (std::getenv("TETHER_DEBUG_TOPRA"))
                                std::fprintf(stderr,
                                    "[TOPRA capV] s=[%.4f,%.4f] "
                                    "cs=%.4f vMid=%.4f cap=%.4f "
                                    "v0=%.4f v1=%.4f a0=%.2f j0=%.2f "
                                    "sig=%.0f dur=%.4g\n",
                                    s0, s1, cs, vMid, cap, arc.v0,
                                    arc.v1, arc.a0, arc.j0,
                                    arc.sigma, arc.duration);
                            return false;
                        }
                    }
                }
                const double e0 = envAt(s0);
                const double e1 = envAt(s1);
                if (arc.v0 > e0 + envEase(arc.v0) ||
                    arc.v1 > e1 + envEase(arc.v1)) {
                    if (std::getenv("TETHER_DEBUG_TOPRA"))
                        std::fprintf(stderr,
                            "[TOPRA endV] s=[%.4f,%.4f] v0=%.4f "
                            "v1=%.4f e0=%.4f e1=%.4f a0=%.2f j0=%.2f "
                            "sig=%.0f dur=%.4g\n",
                            s0, s1, arc.v0, arc.v1, e0, e1, arc.a0,
                            arc.j0, arc.sigma, arc.duration);
                    return false;
                }
                const bool isSnap =
                    arc.type == WeightedArcType::SNAP_PLUS ||
                    arc.type == WeightedArcType::SNAP_MINUS;
                const double sig = isSnap ? arc.sigma : 0.0;
                const double jk = isSnap ? arc.j0 : arc.j_star;
                auto vAt = [&](double tau) {
                    return isSnap
                        ? SnapSeg::v(arc.v0, arc.a0, arc.j0, sig, tau)
                        : SingularJSeg::v(arc.v0, arc.a0, jk, tau);
                };
                auto dsAt = [&](double tau) {
                    return isSnap
                        ? SnapSeg::ds(arc.v0, arc.a0, arc.j0, sig, tau)
                        : SingularJSeg::ds(arc.v0, arc.a0, jk, tau);
                };
                const double dur = arc.duration;
                const auto jAt = [&](double tau) {
                    return isSnap ? arc.j0 + sig * tau : jk;
                };
                const double vio = firstEnvViolation(
                    s0, dur, vAt, dsAt, jAt);
                if (std::isfinite(vio)) {
                    if (std::getenv("TETHER_DEBUG_TOPRA"))
                        std::fprintf(stderr,
                            "[TOPRA envV] s=[%.4f,%.4f] tau=%.4g "
                            "v=%.4f env=%.4f v0=%.4f v1=%.4f "
                            "e0=%.4f e1=%.4f a0=%.2f j0=%.2f "
                            "sig=%.0f dur=%.4g\n",
                            s0, s1, vio, vAt(vio),
                            envAt(s0 + dsAt(vio)), arc.v0, arc.v1,
                            e0, e1, arc.a0, arc.j0, sig, dur);
                    return false;
                }
            }
            return true;
        };

        // Solve split pieces with the TOPP-RA sweep + envelope-verified
        // peaks. Same PieceCtx setup as solveSplit; different boundary
        // and per-piece phases.
        const auto solveSplitTopra =
            [&](const std::vector<PathSplit>& sp,
                std::string& failReason) -> bool {
            std::vector<typename WSS::Arc> tmpArcs;
            double tmpCost = 0.0;
            double tmpAStar = 0.0;

            // Candidate thinning: cold (a=j=0) boundary transitions over
            // candidate-dense stretches are reachable only at speeds far
            // below the envelope — adjacent low points would diffuse and
            // collapse the boundary array. Merge soft candidates into
            // longer pieces whenever the merged boundary pair remains
            // cold-feasible; hard points (dwells/stamps) always split,
            // and every skipped point is kept as an interior cap the
            // pulse must satisfy exactly at its s-position.
            Solver mergeProbe(*pathCopy, limits_, wEff, feedRate);
            mergeProbe.intervalBound(constraintCacheSize);
            std::vector<PathSplit> msp;
            std::vector<std::vector<std::pair<double, double>>> caps;
            {
                double pieceStart = 0.0;
                double pendingV = static_cast<double>(v0);
                std::vector<std::pair<double, double>> cur;
                for (const auto& spj : sp) {
                    const double cap =
                        std::min(spj.boundaryV, envAt(spj.s));
                    const double len = spj.s - pieceStart;
                    const bool mergeable =
                        !spj.isDwell && !spj.isStamp &&
                        mergeProbe.transitionDistanceFeasible(
                            pendingV, cap, len * (1.0 - 1e-6));
                    if (mergeable) {
                        cur.emplace_back(spj.s, cap);
                        continue;
                    }
                    msp.push_back(spj);
                    caps.push_back(std::move(cur));
                    cur.clear();
                    pieceStart = spj.s;
                    pendingV = cap;
                }
                caps.push_back(std::move(cur));
            }
            const std::vector<PathSplit>& splits = msp;

            const auto& originalPath = pathCopy->inner();
            struct PieceCtx {
                double sStart = 0.0;
                double sEnd = 0.0;
                std::unique_ptr<Path> adapter;
                std::unique_ptr<Solver> solver;
                size_t cacheSize = 200;
                const std::vector<std::pair<double, double>>*
                    interiorCaps = nullptr;
            };
            std::deque<PieceCtx> pcs(splits.size() + 1);
            for (size_t i = 0; i <= splits.size(); ++i) {
                auto& pc = pcs[i];
                pc.sStart = (i == 0) ? 0.0 : splits[i - 1].s;
                pc.sEnd = (i == splits.size())
                    ? static_cast<double>(pathLength) : splits[i].s;
                pc.interiorCaps = &caps[i];
                if (pc.sEnd - pc.sStart < 1e-9) continue;
                auto subNurbsPath = originalPath.trim(pc.sStart, pc.sEnd);
                pc.adapter =
                    std::make_unique<Path>(std::move(subNurbsPath));
                if (pathCopy->hasPerSegmentVelocityLimits()) {
                    const auto& origFeedRates =
                        pathCopy->segmentMaxVelocities();
                    const auto& subSegs = pc.adapter->segments();
                    std::vector<double> subFeedRates;
                    subFeedRates.reserve(subSegs.size());
                    for (size_t j = 0; j < subSegs.size(); ++j) {
                        double subMidLocal =
                            subSegs[j].cumulativeArcLength +
                            subSegs[j].arcLength * 0.5;
                        double globalS = pc.sStart + subMidLocal;
                        size_t origIdx =
                            pathCopy->segmentIndexAtArcLength(
                                static_cast<T>(globalS));
                        subFeedRates.push_back(
                            origIdx < origFeedRates.size()
                                ? origFeedRates[origIdx]
                                : std::numeric_limits<double>::infinity());
                    }
                    pc.adapter->setSegmentVelocityLimits(subFeedRates);
                    pc.adapter->computeCornerVelocities(
                        0.05,
                        static_cast<double>(
                            limits_.path.maxCentripetalAcceleration));
                }
                pc.solver = std::make_unique<Solver>(
                    *pc.adapter, limits_, wEff, feedRate);
                const double pieceLen = pc.sEnd - pc.sStart;
                pc.cacheSize = std::max<size_t>(
                    32, std::min(constraintCacheSize,
                        static_cast<size_t>(
                            std::ceil(pieceLen / 0.1)) + 1));
                pc.solver->intervalBound(pc.cacheSize);
            }

            // Boundary speeds B[0..nsp+1] (split points + endpoints).
            const int nsp = static_cast<int>(splits.size());
            std::vector<double> B(nsp + 2);
            B.front() = static_cast<double>(v0);
            B.back() = static_cast<double>(endVelocity);
            for (int j = 0; j < nsp; ++j) {
                B[j + 1] = std::min(splits[j].boundaryV, envAt(splits[j].s));
                // Cold-landing headroom: a cold boundary state has flat
                // velocity (a=j=0), so a landing exactly at the envelope
                // value loses the pointwise race against any flat or
                // falling envelope segment in the settling tail — the
                // boundary pair is then geometrically infeasible even
                // though the cold transition distance fits (kissen piece
                // 33928: 0.074 mm/s of deceleration needing 1.52 of 1.526
                // mm). A small relative margin below the envelope gives
                // the tangential landing room to converge underneath it.
                // Cost is negligible: worst-case time inflation is the
                // same 1e-4 relative on pieces that ride the envelope.
                if (B[j + 1] > 0.0)
                    B[j + 1] *= (1.0 - 1e-4);
            }

            // ---- Hot-state emission machinery --------------------------
            // Piece boundary states are cold in this construction. Inside
            // a piece the emitters below propagate the full hot (v,a,j)
            // state and simulate the bang-bang snap phases directly (no
            // grid, no fixed step — adaptive root-finds only). Interior
            // caps may be crossed hot; the cold contraction is imposed
            // only at piece boundaries.

            struct HotSt { double v, a, j; };

            const auto dsSnap = [](const HotSt& st, double sigma,
                                   double dur) {
                return SnapSeg::ds(st.v, st.a, st.j, sigma, dur);
            };
            const auto dsSing = [](const HotSt& st, double jh,
                                   double dur) {
                return SingularJSeg::ds(st.v, st.a, jh, dur);
            };
            const auto applySnap = [](HotSt& st, double sigma,
                                      double dur) {
                const double nv = SnapSeg::v(st.v, st.a, st.j, sigma, dur);
                const double na = SnapSeg::a(st.a, st.j, sigma, dur);
                const double nj = SnapSeg::j(st.j, sigma, dur);
                st.v = nv; st.a = na; st.j = nj;
            };
            const auto applySing = [](HotSt& st, double jh,
                                      double dur) {
                const double nv = SingularJSeg::v(st.v, st.a, jh, dur);
                const double na = SingularJSeg::a(st.a, jh, dur);
                st.v = nv; st.a = na; st.j = jh;
            };
            // τ inside a phase where v(τ)=vT (bisection, monotone in
            // the decel direction we use it).
            const auto tauForV = [](const HotSt& st, double sigma,
                                    double jh, bool isSnap,
                                    double vT, double dur) -> double {
                auto vAt = [&](double t) {
                    return isSnap
                        ? SnapSeg::v(st.v, st.a, st.j, sigma, t)
                        : SingularJSeg::v(st.v, st.a, jh, t);
                };
                if ((vAt(0.0) - vT) * (vAt(dur) - vT) > 0.0) return dur;
                double lo = 0.0, hi = dur;
                for (int k = 0; k < 60; ++k) {
                    const double mid = 0.5 * (lo + hi);
                    ((vAt(mid) - vT) * (vAt(0.0) - vT) <= 0.0)
                        ? hi = mid : lo = mid;
                }
                return 0.5 * (lo + hi);
            };
            // τ inside a phase covering `ds` (delegates to the closed
            // solvers).
            const auto tauForDs = [](const HotSt& st, double sigma,
                                     double jh, bool isSnap,
                                     double ds) -> double {
                return isSnap
                    ? SnapSeg::tau_for_ds(st.v, st.a, st.j, sigma, ds)
                    : SingularJSeg::tau_for_ds(st.v, st.a, jh, ds);
            };

            // Drive (a,j) → (aT, 0) via a j-excursion with a closed-form
            // switch. For a0 > aT the σ-/σ+ pair landing a=aT solves
            //   j* = -sqrt(σ(a0 - aT) + j0²/2);
            // when |j*| > jm the excursion caps at ±jm plus a jm-hold
            // until a reaches the return curve aT + j*²/(2σ). `step`
            // advances `tp` (or emits the arc advancing the aliased
            // state) and returns the used duration — a truncated step
            // ends the excursion early.
            const auto driveExc =
                [&](HotSt& tp, double aT, double jm, double sm,
                    const std::function<double(double, double, bool,
                                               double)>& step) {
                bool ok = true;
                auto go = [&](double sigma, double jh, bool isSnap,
                              double dur) {
                    // Tiny positive durations still carry the state
                    // transition — σ legs collapse to instantaneous
                    // j-jumps under a huge snap bound — only emit /
                    // measure work is skipped inside step.
                    if (!ok || dur <= 0.0) return;
                    ok = step(sigma, jh, isSnap, dur) >= dur - 1e-12;
                };
                const double aEps = 1e-9, jEps = 1e-12;
                // Up to two passes: an over-deep j can overshoot the
                // landing — a mirrored second pass corrects it.
                for (int it = 0; it < 2; ++it) {
                if (tp.a > aT + aEps ||
                    (std::abs(tp.a - aT) <= aEps && tp.j > jEps)) {
                    // +a: σ- excursion j0 → -jp → 0.
                    const double jp = std::sqrt(std::max(
                        0.0, sm * (tp.a - aT) + tp.j * tp.j / 2.0));
                    if (jp <= jm + jEps) {
                        if (tp.j > -jp + jEps)
                            go(-sm, 0.0, true, (tp.j + jp) / sm);
                        go(+sm, 0.0, true, -tp.j / sm);
                    } else {
                        if (tp.j > -jm + jEps)
                            go(-sm, 0.0, true, (tp.j + jm) / sm);
                        const double aR = aT + jm * jm / (2.0 * sm);
                        if (tp.j < -jEps && tp.a > aR)
                            go(0.0, tp.j, false,
                               (tp.a - aR) / (-tp.j));
                        go(+sm, 0.0, true, -tp.j / sm);
                    }
                } else if (tp.a < aT - aEps ||
                           (std::abs(tp.a - aT) <= aEps &&
                            tp.j < -jEps)) {
                    // -a: σ+ excursion j0 → +jp → 0.
                    const double jp = std::sqrt(std::max(
                        0.0, sm * (aT - tp.a) + tp.j * tp.j / 2.0));
                    if (jp <= jm + jEps) {
                        if (tp.j < jp - jEps)
                            go(+sm, 0.0, true, (jp - tp.j) / sm);
                        go(-sm, 0.0, true, tp.j / sm);
                    } else {
                        if (tp.j < jm - jEps)
                            go(+sm, 0.0, true, (jm - tp.j) / sm);
                        const double aR = aT - jm * jm / (2.0 * sm);
                        if (tp.j > jEps && tp.a < aR)
                            go(0.0, tp.j, false,
                               (tp.a - aR) / (-tp.j));
                        go(-sm, 0.0, true, tp.j / sm);
                    }
                } else {
                    break;   // converged: a≈aT and j≈0
                }
                }
            };

            // Max-brake from `st` to vT.
            //   cold → land at (vT, a=0, j=j_free)
            //   hot  → land the moment v reaches vT (a=-aE, j=0)
            // The decel level aE is bisected so the minimal sequence
            // (j-excursion → -aE, optional cold tail) drops at most
            // v0 - vT — full -am would overshoot small drops. `emit`
            // is invoked per phase and may truncate; ~0 return stops.
            // Returns {ds, terminal}.
            const auto brakeRun =
                [&](HotSt st, double vT, bool cold, double am,
                    double jm, double sm,
                    const std::function<double(double, double, bool,
                                               double)>& emit,
                    double aEOverride = -1.0)
                    -> std::pair<double, HotSt> {
                double s = 0.0;
                bool stop = false;
                auto step = [&](double sigma, double jh, bool isSnap,
                                double dur) -> double {
                    if (stop || dur <= 0.0) return 0.0;
                    double use = dur;
                    if (emit) {
                        use = emit(sigma, jh, isSnap, dur);
                        if (use <= 0.0) { stop = true; return 0.0; }
                    }
                    s += isSnap ? dsSnap(st, sigma, use)
                                : dsSing(st, jh, use);
                    if (isSnap) applySnap(st, sigma, use);
                    else applySing(st, jh, use);
                    if (use < dur - 1e-12) stop = true;
                    return use;
                };
                // Cold tail lands (vT, 0, 0): a full closed-form
                // excursion from (-aE, j≈0) to zero accel and jerk.
                const auto tailPhases = [&](HotSt& tp,
                                            bool doEmit) -> double {
                    const double vBef = tp.v;
                    if (doEmit) {
                        driveExc(tp, 0.0, jm, sm, step);
                        return 0.0;
                    }
                    const std::function<double(double, double, bool,
                                               double)>
                        sim = [&](double sigma, double jh, bool isSnap,
                                  double dur) {
                            if (isSnap) applySnap(tp, sigma, dur);
                            else applySing(tp, jh, dur);
                            return dur;
                        };
                    driveExc(tp, 0.0, jm, sm, sim);
                    return vBef - tp.v;
                };
                // Excursion-terminal margin at decel level aE:
                // v after the j-excursion to (a=-aE, j=0), minus the
                // reserve the cold tail still needs. Decreasing in
                // aE; the largest aE with margin ≥ 0 is feasible
                // (any surplus is absorbed by the -aE hold).
                const auto excMargin = [&](double aE) {
                    HotSt tp = st;
                    const std::function<double(double, double, bool,
                                               double)>
                        simStep = [&](double sigma, double jh,
                                      bool isSnap,
                                      double dur) -> double {
                        if (isSnap) applySnap(tp, sigma, dur);
                        else applySing(tp, jh, dur);
                        return dur;
                    };
                    driveExc(tp, -aE, jm, sm, simStep);
                    double reserve = vT;
                    if (cold) {
                        HotSt tq = tp;
                        const double vBef = tq.v;
                        tailPhases(tq, false);
                        reserve += vBef - tq.v;
                    }
                    return tp.v - reserve;
                };
                // Choose aE: am when the full sequence leaves margin;
                // otherwise the level whose excursion lands exactly
                // on the reserve (zero hold).
                double aE = am;
                const double dvNeed = st.v - vT;
                // Non-cold targets below vT need nothing. Cold
                // targets with a hot (a,j) still need the shedding
                // excursion — it raises v past vT before the tail
                // lands (vT, a≈0).
                if (dvNeed <= 0.0 &&
                    (!cold || (std::abs(st.a) < 1e-9 &&
                               std::abs(st.j) < 1e-9)))
                    return {0.0, st};
                if (excMargin(am) < 0.0) {
                    if (excMargin(0.0) <= 0.0) {
                        // Even a bleed lands below vT — emit anyway
                        // so the caller sees the overshoot.
                        aE = 0.0;
                    } else {
                        double lo = 0.0, hi = am;
                        for (int k = 0; k < 50; ++k) {
                            const double mid = 0.5 * (lo + hi);
                            (excMargin(mid) < 0.0) ? hi = mid
                                                   : lo = mid;
                        }
                        aE = 0.5 * (lo + hi);
                    }
                }
                if (aEOverride >= 0.0)
                    aE = std::clamp(aEOverride, 0.0, am);
                if (aE > 1e-9)
                    driveExc(st, -aE, jm, sm, step);
                const double tailDv = cold ? [&] {
                    HotSt tp = st;
                    const double vBef = tp.v;
                    tailPhases(tp, false);
                    return vBef - tp.v;
                }() : 0.0;
                if (!stop && st.a < -1e-14 && st.v > vT) {
                    const double vStop = cold ? vT + tailDv : vT;
                    const double t = (st.v - vStop) / (-st.a);
                    if (t > 0.0) step(0.0, 0.0, false, t);
                }
                if (cold && !stop) tailPhases(st, true);
                return {s, st};
            };

            // Distance-only version of brakeRun. +inf when the cold
            // terminal undershoots vT (braking overshot the target).
            const auto brakeDist = [&](const HotSt& st, double vT,
                                       bool cold, double am,
                                       double jm, double sm,
                                       double aEOverride = -1.0) {
                // Below the cap needs no braking — unless a cold
                // target must shed a hot (a,j) before arrival;
                // brakeRun's shedding sequence covers that.
                const bool hot =
                    std::abs(st.a) > 1e-9 || std::abs(st.j) > 1e-9;
                if (st.v <= vT && !(cold && hot)) return 0.0;
                const std::function<double(double, double, bool,
                                           double)>
                    noEmit;
                auto res = brakeRun(st, vT, cold, am, jm, sm, noEmit,
                                    aEOverride);
                // +inf only when the brake sequence lands above the
                // target — undershooting below is legal.
                if (res.second.v > vT + 1e-6 * (1.0 + vT))
                    return std::numeric_limits<double>::infinity();
                return res.first;
            };

            // Bleed (a,j) → (0,0): closed-form excursion via driveExc.
            // With emitFn set the emitted arcs advance the aliased
            // state; empty emitFn simulates on `tp` in place. Returns
            // Δv used (signed: + while bleeding +a).
            const auto bleedRun =
                [&](HotSt& tp,
                    const std::function<double(double, double, bool,
                                               double)>& emitFn,
                    double am, double jm, double sm) -> double {
                (void)am;
                const double vBef = tp.v;
                if (std::abs(tp.a) < 1e-9 && std::abs(tp.j) < 1e-9)
                    return 0.0;
                const auto step = [&](double sigma, double jh,
                                      bool isSnap,
                                      double dur) -> double {
                    if (emitFn) return emitFn(sigma, jh, isSnap, dur);
                    if (isSnap) applySnap(tp, sigma, dur);
                    else applySing(tp, jh, dur);
                    return dur;
                };
                driveExc(tp, 0.0, jm, sm, step);
                return tp.v - vBef;
            };

            // Δv the (a,j)→0 bleed consumes from `q` (simulation).
            const auto bleedDv = [&](const HotSt& q, double am,
                                     double jm, double sm) {
                HotSt tp = q;
                const std::function<double(double, double, bool,
                                           double)>
                    noEmit;
                return bleedRun(tp, noEmit, am, jm, sm);
            };
            // Distance the (a,j)→0 bleed covers from `q`.
            const auto bleedDs = [&](const HotSt& q, double am,
                                     double jm, double sm) {
                HotSt tp = q;
                double ds = 0.0;
                const std::function<double(double, double, bool,
                                           double)>
                    meas = [&](double sigma, double jh, bool isSnap,
                               double dur) -> double {
                        const double d = isSnap
                            ? dsSnap(tp, sigma, dur)
                            : dsSing(tp, jh, dur);
                        if (isSnap) applySnap(tp, sigma, dur);
                        else applySing(tp, jh, dur);
                        ds += d;
                        return dur;
                    };
                bleedRun(tp, meas, am, jm, sm);
                return ds;
            };


            // Piece-local dynamic bounds. The sweep and the emission must
            // use the same bounds model: boundary states are cold in this
            // construction, so there is no hot neighboring-piece interface
            // state whose bounds would need intersecting.
            const auto pieceBounds =
                [&](int i, double& am, double& jm, double& sm) {
                auto& pc = pcs[static_cast<size_t>(i)];
                am = pc.solver ? pc.solver->accelBound() : 0.0;
                jm = pc.solver ? pc.solver->jerkBound() : 0.0;
                sm = pc.solver ? pc.solver->snapBound() : 0.0;
            };
            const auto transitionOk = [&](int i, double vL,
                                          double vR) -> bool {
                auto& pc = pcs[static_cast<size_t>(i)];
                if (!pc.solver) return std::abs(vL - vR) <= 1e-9;
                const double len = pc.sEnd - pc.sStart;
                const double usable = len * (1.0 - 1e-6);
                // Boundary speeds in this construction are cold states.
                // Every transition therefore uses the exact cold-to-cold
                // pulse distance. Mixing a hot reverse manifold into the
                // sweep is inconsistent: it admits entry speeds from which
                // no cold-landing control exists (the downstream emission
                // then starts in an already-unrecoverable state).
                return pc.solver->transitionDistanceFeasible(
                    vL, vR, usable);
            };

            // Largest feasible entry speed <= cap given exit speed vR.
            // For cap > vR the answer is the decel-limit boundary on
            // [vR, cap]; for cap <= vR an infeasible cap means the exit
            // is unreachable from below — return cap unchanged and let
            // the forward pass lower vR instead.
            const auto maxEntry = [&](int i, double vR,
                                      double cap) -> double {
                if (transitionOk(i, cap, vR)) return cap;
                if (cap <= vR || !transitionOk(i, vR, vR)) return cap;
                double lo = vR, hi = cap;
                for (int k = 0; k < 48; ++k) {
                    const double mid = 0.5 * (lo + hi);
                    if (transitionOk(i, mid, vR)) lo = mid;
                    else hi = mid;
                }
                return lo;
            };
            // Largest feasible exit speed <= cap given entry speed vL —
            // mirror image of maxEntry.
            const auto maxExit = [&](int i, double vL,
                                     double cap) -> double {
                if (transitionOk(i, vL, cap)) return cap;
                if (cap <= vL || !transitionOk(i, vL, vL)) return cap;
                double lo = vL, hi = cap;
                for (int k = 0; k < 48; ++k) {
                    const double mid = 0.5 * (lo + hi);
                    if (transitionOk(i, vL, mid)) lo = mid;
                    else hi = mid;
                }
                return lo;
            };
            // Backward/forward reachable sweep, iterated to a fixed
            // point: forward-lowered exits can invalidate entries the
            // backward pass accepted, so the pair repeats until
            // boundary speeds stop moving (they only decrease, so
            // convergence is guaranteed).
            for (int pass = 0; pass < 32; ++pass) {
                bool changed = false;
                for (int i = nsp; i >= 1; --i) {
                    const double prev = B[static_cast<size_t>(i)];
                    const double nv =
                        maxEntry(i, B[static_cast<size_t>(i + 1)], prev);
                    if (nv < prev - 1e-9) {
                        B[static_cast<size_t>(i)] = nv;
                        changed = true;
                    }
                }
                for (int i = 0; i <= nsp; ++i) {
                    const double prev = B[static_cast<size_t>(i + 1)];
                    const double nv =
                        maxExit(i, B[static_cast<size_t>(i)], prev);
                    if (nv < prev - 1e-9) {
                        B[static_cast<size_t>(i + 1)] = nv;
                        changed = true;
                    }
                }
                if (!changed) break;
            }
            if (std::getenv("TETHER_DEBUG_TOPRA_B")) {
                std::fprintf(stderr, "[TOPRA B]");
                for (int j = 0; j <= nsp + 1; j += 20)
                    std::fprintf(stderr, " %d:%.2f", j,
                                 B[static_cast<size_t>(j)]);
                std::fprintf(stderr, "\n");
            }

            // Boundary classification in the cold-to-cold construction:
            // every split boundary is landed cold. Only interior envelope
            // caps may be crossed hot. This is the exact contract assumed
            // by transitionDistanceFeasible() in the sweep; admitting hot
            // mid-run boundary states would make the forward emission and
            // backward reachability solve different problems.
            const auto coldBoundary = [&](int i) -> bool {
                (void)i;
                return true;
            };

            // Forward-emit one piece: max-effort accel until the brake
            // point, then brake onto vT. `st` carries (v,a,j) in/out;
            // coldLand requires the terminal (a,j) to return to zero.
            // Emitted arcs are appended to `out` with global s/t offsets;
            // `tCursor` and `tmpCost` accumulate. Returns false on a
            // boundary miss or a phase that cannot cover distance forward.
            double tCursor = 0.0;
            const auto emitPiece = [&](int i, HotSt& st, double vT,
                                       bool coldLand,
                                       std::vector<typename WSS::Arc>&
                                           out) -> bool {
                auto& pc = pcs[static_cast<size_t>(i)];
                const double len = pc.sEnd - pc.sStart;
                double am, jm, sm;
                pieceBounds(i, am, jm, sm);
                const double bleed = jm * jm / (2.0 * sm);
                const double sOff = pc.sStart;
                if (am <= 0.0 || jm <= 0.0 || sm <= 0.0) return false;
                const SnapBrakingOracle brakeOracle(am, jm, sm);
                const bool dbgPiece = [&] {
                    const char* e = std::getenv("TETHER_DEBUG_TOPRA_PIECE");
                    return e && std::atoi(e) == i;
                }();

                // Exact base case: with no interior caps, a cold-to-cold
                // piece is the solved 7-segment pulse boundary-value
                // problem. Greedy hot-state emission is only needed when
                // interior caps break the single-pulse structure. Using
                // the exact pulse here is not a fallback approximation —
                // it is the time-optimal cold boundary solution and avoids
                // the greedy controller's premature switch to braking on
                // short rest-to-rest pieces.
                // Interior caps do not exclude the exact base case: they
                // are pointwise velocity constraints, so a pulse that
                // satisfies them at their positions is still the optimal
                // cold-to-cold solution. When a cap binds the certificate
                // rejects the pulse and the piece falls through to the
                // ceiling-following greedy emitter — exactly the case
                // where the pure pulse family is not the optimum.
                if (coldLand &&
                    std::abs(st.a) <= 1e-6 &&
                    std::abs(st.j) <= 1e-6) {
                    // buildTransitionPlan deliberately ignores the scalar
                    // interval-minimum velocity as a boundary feasibility
                    // gate. That minimum mixes the geometric envelope with
                    // conservative authority reductions; the time-optimal
                    // construction enforces the envelope pointwise on the
                    // emitted arcs instead. The pulse itself still uses the
                    // exact (a,j,snap) dynamic bounds.
                    // Peak cap: the piece envelope is single-term hence
                    // monotone, so its minimum sits at an endpoint. Capping
                    // there keeps the pulse inside the envelope whenever
                    // the boundaries fit; the max() floor never squeezes
                    // below the sweep-certified boundary speeds themselves
                    // (a boundary riding the ceiling then degenerates the
                    // pulse to the exact constant-velocity cruise). A
                    // rejected certificate still routes to the greedy
                    // emitter — rising-envelope pieces whose optimal peak
                    // exceeds the endpoint minimum are ceiling-followers,
                    // not pure pulses.
                    const double peakCap = std::max(
                        std::min({
                            static_cast<double>(feedRate),
                            std::max(envAt(pc.sStart), envAt(pc.sEnd))}),
                        std::max(st.v, vT));
                    const auto pulse = pc.solver->buildTransitionPlan(
                        st.v, vT, len, peakCap);
                    if (!pulse.feasible &&
                        std::getenv("TETHER_DEBUG_TOPRA"))
                        std::fprintf(stderr,
                            "[TOPRA pulseFail] i=%d len=%.8g v0=%.8g vT=%.8g "
                            "reason=%s\n",
                            i, len, st.v, vT,
                            pulse.failureReason.c_str());
                    bool pulseEnvelopeOk =
                        pulse.feasible && !pulse.arcs.empty() &&
                        arcsWithinEnvelope(pulse.arcs, pc.sStart,
                                           pc.interiorCaps);
                    auto plan = pulse;
                    if (!pulseEnvelopeOk && st.v >= vT) {
                        // Tangential cold landings onto a flat end-of-piece
                        // envelope lose the velocity race in the decel
                        // tail: cold endpoints make the approach flat while
                        // the envelope is already at its floor. The exact
                        // brake-first reordering moves the deceleration
                        // into the high-envelope region and cruises at vT —
                        // same closed-form pulses, marginally longer cruise
                        // — and certifies where the standard ordering
                        // cannot. Peak pinned to v0: a pure decel piece.
                        plan = pc.solver->buildTransitionPlan(
                            st.v, vT, len, st.v, /*decelFirst=*/true);
                        if (!plan.feasible && std::getenv("TETHER_DEBUG_TOPRA"))
                            std::fprintf(stderr,
                                "[TOPRA pulseDFfail] i=%d len=%.8g v0=%.8g "
                                "vT=%.8g reason=%s arcs=%zu finalS=%.8g "
                                "finalV=%.8g\n",
                                i, len, st.v, vT,
                                plan.failureReason.c_str(),
                                plan.arcs.size(), plan.finalS, plan.finalV);
                        pulseEnvelopeOk =
                            plan.feasible && !plan.arcs.empty() &&
                            arcsWithinEnvelope(plan.arcs, pc.sStart,
                                               pc.interiorCaps);
                        if (std::getenv("TETHER_DEBUG_TOPRA") &&
                            std::getenv("TETHER_DEBUG_TOPRA_PIECE") &&
                            std::atoi(std::getenv("TETHER_DEBUG_TOPRA_PIECE")) == i) {
                            std::fprintf(stderr,
                                "  [dfplan] feasible=%d arcs=%zu finalS=%.8g "
                                "finalV=%.8g reason=%s\n",
                                (int)plan.feasible, plan.arcs.size(),
                                plan.finalS, plan.finalV,
                                plan.failureReason.c_str());
                            for (const auto& arc : plan.arcs)
                                std::fprintf(stderr,
                                    "    arc s=[%.6f,%.6f] v=[%.6f,%.6f] "
                                    "a0=%.3f a1=%.3f j0=%.3f sig=%.0f "
                                    "type=%d dur=%.6g env0=%.5f env1=%.5f\n",
                                    arc.s0, arc.s1, arc.v0, arc.v1,
                                    arc.a0, arc.a1, arc.j0, arc.sigma,
                                    (int)arc.type, arc.duration,
                                    envAt(pc.sStart + arc.s0),
                                    envAt(pc.sStart + arc.s1));
                        }
                        if (pulseEnvelopeOk &&
                            std::getenv("TETHER_DEBUG_TOPRA"))
                            std::fprintf(stderr,
                                "[TOPRA pulseDecelFirst] i=%d len=%.8g "
                                "v0=%.8g vT=%.8g\n",
                                i, len, st.v, vT);
                    }
                    if (!pulseEnvelopeOk &&
                        std::getenv("TETHER_DEBUG_TOPRA"))
                        std::fprintf(stderr,
                            "[TOPRA pulseEnv] i=%d len=%.8g v0=%.8g vT=%.8g\n",
                            i, len, st.v, vT);
                    if (pulseEnvelopeOk) {
                        double pieceTime = 0.0;
                        for (auto arc : plan.arcs) {
                            arc.s0 += sOff;
                            arc.s1 += sOff;
                            arc.t0 += tCursor;
                            pieceTime += arc.duration;
                            tmpArcs.push_back(arc);
                        }
                        tCursor += pieceTime;
                        tmpCost += plan.cost;
                        for (const auto& arc : plan.arcs) {
                            tmpAStar = std::max(tmpAStar,
                                std::max(std::abs(arc.a0),
                                         std::abs(arc.a1)));
                        }
                        const auto& last = tmpArcs.back();
                        st = HotSt{last.v1, last.a1, last.j1};
                        return true;
                    }
                }

                // Exact velocity-cap violation after maximum braking over
                // `rem` millimetres. Negative means the downstream cap is
                // reachable even when braking maximally from the current
                // hot state; positive means no control can satisfy it.
                // This replaces the cold-proxy braking-distance heuristic.
                const auto exactHotViolation =
                    [&](const HotSt& q, double rem,
                        double targetV) -> double {
                    if (!SnapBrakingOracle::viableState(
                            q.a, q.j, am, jm, sm))
                        return 1e6;
                    if (rem <= kSolverEpsS) return q.v - targetV;
                    const auto qs = brakeOracle.brakeStateAtDistance(
                        q.v, q.a, q.j, rem);
                    if (!qs.viableEntry) return 1e6;
                    return qs.v - targetV;
                };
                double sAcc = 0.0;
                double sLimit = len;
                // Append a phase as an arc; `use` may truncate `dur`
                // at the current target. Returns the used duration.
                const char* disp = "?";
                const auto emit = [&](double sigma, double jh,
                                      bool isSnap,
                                      double dur) -> double {
                    double use = dur;
                    const double rem = sLimit - sAcc;
                    // Never integrate a phase into negative path velocity.
                    // Braking phases can have v rise first (positive
                    // residual acceleration) and then cross zero before
                    // the nominal phase end; beyond that point the
                    // distance integral decreases and the unbounded
                    // cubic/quartic inverse no longer represents motion.
                    // Clamp at the exact zero-velocity time first, then
                    // solve the target-distance inverse on the bounded
                    // monotone remainder.
                    const double tauZero = isSnap
                        ? SnapBrakingOracle::tauToZeroVelSnap(
                              st.v, st.a, st.j, sigma, use)
                        : SnapBrakingOracle::tauToZeroVelSing(
                              st.v, st.a, jh, use);
                    const double vEnd = isSnap
                        ? SnapSeg::v(st.v, st.a, st.j, sigma, use)
                        : SingularJSeg::v(st.v, st.a, jh, use);
                    // At the end of a braking return leg v=0 is often a
                    // tangential double root (v and a vanish together).
                    // Its time is numerically ill-conditioned even though
                    // the nominal endpoint is exactly the intended stop.
                    // Clamp to tauZero only for a genuinely negative end
                    // velocity, not for roundoff-scale sign noise.
                    if (vEnd < -1e-5 * (1.0 + st.v) &&
                        !std::isnan(tauZero) && tauZero < use)
                        use = tauZero;
                    const double full = isSnap ? dsSnap(st, sigma, use)
                                               : dsSing(st, jh, use);
                    if (full > rem) {
                        auto dsAt = [&](double tau) {
                            return isSnap ? dsSnap(st, sigma, tau)
                                          : dsSing(st, jh, tau);
                        };
                        // A phase overshooting the target distance by less
                        // than the solver artifact budget is completed
                        // dynamically instead of being truncated mid-jerk.
                        // The positional overshoot is below 1e-5 mm and is
                        // explicitly solver noise; truncating the control
                        // phase would leave a large nonphysical hot jerk at
                        // an otherwise cold boundary.
                        if (full - rem <= kSolverEpsS) {
                            use = dur;
                        } else {
                            double lo = 0.0, hi = use;
                            for (int k = 0; k < 80; ++k) {
                                const double mid = 0.5 * (lo + hi);
                                if (dsAt(mid) < rem) lo = mid; else hi = mid;
                                if (hi - lo < 1e-14 * (1.0 + hi)) break;
                            }
                            use = 0.5 * (lo + hi);
                        }
                    }
                    if (use <= 0.0) return 0.0;
                    if (use <= 1e-14) {
                        // Degenerate duration — σ legs collapse to
                        // instantaneous j-jumps under a huge snap
                        // bound. ds≈0, dt≈0: apply the state change,
                        // emit no arc (downstream consumers assume
                        // finite durations).
                        if (isSnap) applySnap(st, sigma, use);
                        else applySing(st, jh, use);
                        tCursor += use;
                        return use;
                    }
                    // Certified mid-phase envelope check: truncate
                    // just before the first point the adaptive scan
                    // cannot certify below env (env breakpoints inside
                    // the phase, v-chord bounds, τ-bisection).
                    {
                        auto vPh = [&](double t) {
                            return isSnap
                                ? SnapSeg::v(st.v, st.a, st.j,
                                             sigma, t)
                                : SingularJSeg::v(st.v, st.a, jh, t);
                        };
                        auto dsPh = [&](double t) {
                            return isSnap
                                ? dsSnap(st, sigma, t)
                                : dsSing(st, jh, t);
                        };
                        auto jPh = [&](double t) {
                            return isSnap ? st.j + sigma * t : jh;
                        };
                        const double vio = firstEnvViolation(
                            sOff + sAcc, use, vPh, dsPh, jPh);
                        if (vio < use) {
                            // Bisect the first crossing env = v.
                            double lo = 0.0, hi = vio;
                            for (int k = 0; k < 40; ++k) {
                                const double mid = 0.5 * (lo + hi);
                                (vPh(mid) >
                                 envAt(sOff + sAcc + dsPh(mid)) +
                                     envEase(vPh(mid)))
                                    ? hi = mid : lo = mid;
                            }
                            use = lo * (1.0 - 1e-9);
                            if (use <= 1e-14) return 0.0;
                        }
                    }
                    typename WSS::Arc arc;
                    arc.type = isSnap
                        ? (sigma >= 0.0 ? WeightedArcType::SNAP_PLUS
                                        : WeightedArcType::SNAP_MINUS)
                        : WeightedArcType::SINGULAR;
                    arc.s0 = sOff + sAcc;
                    arc.t0 = tCursor;
                    arc.v0 = st.v; arc.a0 = st.a; arc.j0 = st.j;
                    arc.sigma = isSnap ? sigma : 0.0;
                    arc.j_star = isSnap ? 0.0 : jh;
                    arc.eta = arc.sigma; arc.a_star = arc.j_star;
                    arc.duration = use;
                    HotSt adv = st;
                    if (isSnap) applySnap(adv, sigma, use);
                    else applySing(adv, jh, use);
                    arc.s1 = sOff + sAcc +
                        (isSnap ? dsSnap(st, sigma, use)
                                : dsSing(st, jh, use));
                    arc.v1 = adv.v; arc.a1 = adv.a; arc.j1 = adv.j;
                    // Distance accumulation can land a few ulps below the
                    // piece origin on a very short phase. A negative local
                    // s makes envAt() evaluate just upstream of the split,
                    // where a feed-step envelope can be much lower, and the
                    // next phase is spuriously truncated to zero. Clamp the
                    // local progress (and the arc endpoint) to the piece.
                    sAcc = std::max(0.0, arc.s1 - sOff);
                    // Sub-epsilon piece-end residuals are solver artifacts.
                    // Represent them exactly at the boundary so downstream
                    // arc-chain continuity does not see a fictitious gap or
                    // overlap from the numerical artifact budget.
                    if (std::abs(len - sAcc) <= kSolverEpsS)
                        sAcc = len;
                    arc.s1 = sOff + sAcc;
                    tCursor += use;
                    tmpAStar = std::max(
                        tmpAStar,
                        std::max(std::abs(arc.a0), std::abs(arc.a1)));
                    // weighted cost increment (time + energy terms)
                    const double tau = use;
                    if (isSnap) {
                        const double intJ2 =
                            st.j * st.j * tau + st.j * sigma * tau * tau
                            + sigma * sigma * tau * tau * tau / 3.0;
                        const double intA2 =
                            st.a * st.a * tau + st.a * st.j * tau * tau
                            + (st.j * st.j + st.a * sigma) / 3.0
                                * tau * tau * tau
                            + st.j * sigma / 4.0 * tau * tau * tau * tau
                            + sigma * sigma / 20.0
                                * tau * tau * tau * tau * tau;
                        tmpCost += wEff.w_t * tau + wEff.w_j * intJ2
                            + wEff.w_a * intA2;
                    } else {
                        const double intJ2 = jh * jh * tau;
                        const double intA2 =
                            st.a * st.a * tau
                            + st.a * jh * tau * tau
                            + jh * jh / 3.0 * tau * tau * tau;
                        tmpCost += wEff.w_t * tau + wEff.w_j * intJ2
                            + wEff.w_a * intA2;
                    }
                    st = adv;
                    out.push_back(arc);
                    return use;
                };
                // Choose the next max-accel phase from the state.
                const auto accelPhase = [&](const HotSt& q,
                                            double& sigma, double& jh,
                                            bool& isSnap,
                                            double& dur) -> bool {
                    const double curve = am - q.j * q.j / (2.0 * sm);
                    if (q.j > 1e-12 && q.a >= curve - 1e-9) {
                        // j-bleed: σ- until j=0 lands a=+am.
                        sigma = -sm; jh = 0.0; isSnap = true;
                        dur = q.j / sm;
                        return true;
                    }
                    // σ+ is productive only while below the accel
                    // bleed curve j_B = sqrt(2·sm·(am - a)): at
                    // a ≈ am there is no room for more jerk — hold
                    // +am instead of ping-ponging j (degenerate with
                    // a huge snap bound, where σ legs are instant).
                    const double jBleed = std::sqrt(std::max(
                        0.0, 2.0 * sm * (am - q.a)));
                    if (q.j < jm - 1e-12 && q.j < jBleed - 1e-9) {
                        // σ+ until j=+jm or the +j bleed curve.
                        sigma = +sm; jh = 0.0; isSnap = true;
                        dur = (jm - q.j) / sm;
                        auto g = [&](double tau) {
                            const double aa = q.a + q.j * tau +
                                0.5 * sm * tau * tau;
                            const double jj = q.j + sm * tau;
                            return aa + jj * jj / (2.0 * sm) - am;
                        };
                        if (g(dur) > 0.0) {
                            double lo = 0.0, hi = dur;
                            for (int k = 0; k < 50; ++k) {
                                const double mid = 0.5 * (lo + hi);
                                (g(mid) > 0.0) ? hi = mid : lo = mid;
                            }
                            dur = 0.5 * (lo + hi);
                        }
                        return true;
                    }
                    if (q.a < am - bleed - 1e-9 && q.j > 1e-12) {
                        // +jm hold until the bleed curve.
                        sigma = 0.0; jh = q.j; isSnap = false;
                        dur = (am - bleed - q.a) / q.j;
                        return true;
                    }
                    // +am hold (unbounded — switch found by caller).
                    sigma = 0.0; jh = 0.0; isSnap = false;
                    dur = std::numeric_limits<double>::infinity();
                    return true;
                };

                // Constraint targets in order: interior caps (skipped
                // candidates — hot landing, a carries through), then
                // the piece boundary.
                struct Tgt { double s; double v; bool cold; };
                std::vector<Tgt> tgts;
                if (pc.interiorCaps) {
                    tgts.reserve(pc.interiorCaps->size() + 1);
                    for (const auto& cp : *pc.interiorCaps)
                        tgts.push_back({cp.first - pc.sStart,
                                        cp.second, false});
                }
                std::sort(tgts.begin(), tgts.end(),
                          [](const Tgt& a, const Tgt& b) {
                              return a.s < b.s;
                          });
                tgts.push_back({len, vT, coldLand});

                // Forward emission with lookahead: at every step the
                // brake slack to EACH remaining target is
                //   slack_k = (s_k - s) - brakeDist(st → t_k);
                // braking starts when the minimum slack reaches 0.
                int guard = 0;
                int stall = 0;
                size_t tIdx = 0;
                sLimit = len;
                // Emit a cold brake whose decel amplitude is inverted from
                // the remaining distance. brakeRun's velocity-only amplitude
                // choice is exact for the endpoint state but not for the
                // distance budget; on a marginal stop the mismatch is only
                // epsilon-scale, yet still leaves a nonzero terminal speed.
                // Stronger decel shortens the closed-form sequence, weaker
                // decel lengthens it, so bisection in aE gives the exact fit.
                const auto emitBrakeFit = [&](double vT, bool cold) {
                    if (!cold) {
                        brakeRun(st, vT, cold, am, jm, sm, emit);
                        return;
                    }
                    const double rem = sLimit - sAcc;
                    const auto distAt = [&](double aE) {
                        return brakeDist(st, vT, cold, am, jm, sm, aE);
                    };
                    // Prefer the ordinary exact-target brake whenever it fits
                    // within the solver distance-artifact budget. Distance-only
                    // inversion is otherwise ill-posed for stronger braking:
                    // overshooting the target velocity can reduce the net
                    // signed distance without representing the desired cold
                    // target arrival.
                    {
                        const std::function<double(double, double, bool,
                                                   double)> noEmit;
                        auto exact = brakeRun(st, vT, cold, am, jm, sm,
                                              noEmit);
                        const bool exactOk =
                            exact.second.v <= vT + 1e-6 * (1.0 + vT);
                        // A brake that stops short of the boundary is
                        // only admissible when the remainder can be
                        // cruised at the target speed. A stop-speed
                        // target (vT~=0) has no cruise continuation:
                        // stopping even epsilon short strands the piece
                        // in a zero-progress state — the exact-fit
                        // bisection below must extend the braking
                        // distance to cover the full remainder.
                        if (exactOk && exact.first <= rem + kSolverEpsS &&
                            (vT > 1e-9 ||
                             exact.first >= rem - kSolverEpsS)) {
                            brakeRun(st, vT, cold, am, jm, sm, emit);
                            return;
                        }
                    }
                    const double dStrong = distAt(am);
                    if (!std::isfinite(dStrong) ||
                        dStrong > rem + kSolverEpsS) {
                        // Already infeasible even at full decel: emit the
                        // automatic sequence so the hard miss diagnostic is
                        // faithful instead of silently clamping.
                        brakeRun(st, vT, cold, am, jm, sm, emit);
                        return;
                    }
                    const double dWeak = distAt(0.0);
                    if (!(dWeak > rem)) {
                        // Even the weakest shedding/braking family fits with
                        // room to spare; the target is not marginal and the
                        // ordinary amplitude selection is appropriate.
                        brakeRun(st, vT, cold, am, jm, sm, emit);
                        return;
                    }
                    double lo = 0.0, hi = am;
                    for (int k = 0; k < 48; ++k) {
                        const double mid = 0.5 * (lo + hi);
                        const double d = distAt(mid);
                        if (!std::isfinite(d) || d > rem) lo = mid;
                        else hi = mid;
                    }
                    const double aE = 0.5 * (lo + hi);
                    brakeRun(st, vT, cold, am, jm, sm, emit, aE);
                };

                // Termination on the exact remainder: len-sAcc is
                // fp-exact for nearby operands (Sterbenz), while the
                // precomputed len-eps form can differ from the
                // accumulated sAcc by one ulp either way and spin the
                // loop inside the artifact budget.
                while (len - sAcc > kSolverEpsS) {
                    if (guard++ > 4096 || stall > 4) {
                        if (std::getenv("TETHER_DEBUG_TOPRA"))
                            std::fprintf(stderr,
                                "[TOPRA stall] i=%d s=%.9f len=%.9f "
                                "st=(%.4f,%.4f,%.4f) tIdx=%zu\n",
                                i, sAcc, len, st.v, st.a, st.j, tIdx);
                        return false;
                    }
                    // Consume targets the trajectory has crossed. Interior
                    // caps are hot crossings usually located mid-phase:
                    // the current state is then well past the cap position
                    // and its velocity says nothing about the crossing
                    // velocity. Those caps are certified exactly at their
                    // s-positions by arcsWithinEnvelope() after the piece —
                    // and by the crossing-state lookahead inside urgent() —
                    // so only cold boundary targets (where emission ends
                    // at the boundary by construction) are checked here.
                    while (tIdx < tgts.size() &&
                           sAcc >= tgts[tIdx].s - kSolverEpsS) {
                        if (tgts[tIdx].cold &&
                            st.v >
                            tgts[tIdx].v + 1e-5 * (1.0 + tgts[tIdx].v)) {
                            if (std::getenv("TETHER_DEBUG_TOPRA"))
                                std::fprintf(stderr,
                                    "[TOPRA miss] i=%d st.v=%.4f > "
                                    "tg.v=%.4f @s=%.4f/%.4f a=%.4f "
                                    "j=%.4f cold=%d\n",
                                    i, st.v, tgts[tIdx].v,
                                    tgts[tIdx].s, len, st.a, st.j,
                                    tgts[tIdx].cold ? 1 : 0);
                            return false;
                        }
                        ++tIdx;
                    }
                    if (tIdx >= tgts.size()) break;
                    const double envNow = envAt(sOff + sAcc);
                    const double dv = bleedDv(st, am, jm, sm);
                    // Binding decel target over the remainder. The
                    // ease band matches the consume tolerance: a state
                    // marginally above a cap (the env certification
                    // margin) is at-cap, not over-cap.
                    const auto tgtEase = [](double v) {
                        return 1e-5 * (1.0 + v);
                    };
                    // Unified target violation. Interior velocity caps
                    // are a pure hot-state question. Cold boundaries are
                    // different: the velocity is only an upper bound, but
                    // the hot state must be shed to (a,j)=0 before the
                    // boundary because the backward sweep assumes cold
                    // boundary states. Below the cap the feasibility
                    // question is therefore bleed distance first, not a
                    // cold pulse that artificially reaches the cap speed.
                    const auto targetViolation =
                        [&](const HotSt& q, double rem,
                            const Tgt& tg) -> double {
                        if (!tg.cold)
                            return exactHotViolation(q, rem, tg.v);
                        const double scale =
                            std::max(1.0, tg.v) /
                            std::max(1.0, rem);
                        // Above the cap this is a true braking problem and
                        // the emitted brake distance is the exact measure.
                        if (q.v > tg.v + tgtEase(tg.v)) {
                            const double bD = brakeDist(
                                q, tg.v, true, am, jm, sm);
                            if (!std::isfinite(bD)) return 1e6;
                            return (bD - rem) * scale;
                        }
                        // At/below the cap: any velocity is acceptable,
                        // but the mechanical state must be cold at the
                        // boundary. Measure the exact bleed. If bleeding
                        // raises velocity above the cap, the residual
                        // braking distance after the bleed counts too.
                        HotSt q1 = q;
                        double ds1 = 0.0;
                        const std::function<double(
                            double, double, bool, double)>
                            meas = [&](double sigma, double jh,
                                       bool isSnap, double dur) {
                                const double d = isSnap
                                    ? dsSnap(q1, sigma, dur)
                                    : dsSing(q1, jh, dur);
                                if (isSnap) applySnap(q1, sigma, dur);
                                else applySing(q1, jh, dur);
                                ds1 += d;
                                return dur;
                            };
                        bleedRun(q1, meas, am, jm, sm);
                        double need = ds1;
                        if (q1.v > tg.v + tgtEase(tg.v)) {
                            const double bD = brakeDist(
                                q1, tg.v, true, am, jm, sm);
                            if (!std::isfinite(bD)) return 1e6;
                            need += bD;
                        }
                        return (need - rem) * scale;
                    };
                    // targetViolation returns a velocity-scaled measure.
                    // Convert the solver's absolute distance epsilon into
                    // the same units when testing feasibility inside the
                    // emission dispatch; mixing raw velocity units with a
                    // 1e-5 mm distance budget creates contradictory
                    // marginal decisions.
                    const auto scaledEps = [&](double rem,
                                               const Tgt& tg) {
                        return kSolverEpsS *
                            std::max(1.0, tg.v) /
                            std::max(1.0, rem);
                    };
                    double bestSlack =
                        std::numeric_limits<double>::infinity();
                    size_t bind = tgts.size();
                    for (size_t k = tIdx; k < tgts.size(); ++k) {
                        const double remK = tgts[k].s - sAcc;
                        // Exact immediate-braking feasibility against
                        // every downstream target. This must be evaluated
                        // even when the current scalar speed is below the
                        // cap: positive hotness can first raise velocity
                        // and make the target unreachable — the cold
                        // scalar sweep could not represent that case.
                        const double slack =
                            -targetViolation(st, remK, tgts[k]);
                        if (slack < bestSlack) {
                            bestSlack = slack;
                            bind = k;
                        }
                    }
                    if (dbgPiece)
                        std::fprintf(stderr,
                            "  iter i=%d s=%.8g st=(%.8g,%.8g,%.8g) "
                            "env=%.8g dv=%.8g slack=%.8g bind=%zu cold=%d\n",
                            i, sAcc, st.v, st.a, st.j, envNow, dv,
                            bestSlack, bind,
                            bind < tgts.size() ? (int)tgts[bind].cold : -1);
                    // Emit-capable bleed with post-bleed brake
                    // feasibility: simulate the bleed first, then
                    // require the brake to every later decel/cold
                    // target still to fit — the bleed itself eats
                    // braking distance.
                    const auto tryBleed = [&]() -> bool {
                        if (std::abs(st.a) < 1e-9 &&
                            std::abs(st.j) < 1e-9)
                            return false;
                        HotSt q1 = st;
                        double ds1 = 0.0;
                        const std::function<double(double, double,
                                                   bool, double)>
                            meas =
                                [&](double sigma, double jh,
                                    bool isSnap, double dur) {
                                    const double d = isSnap
                                        ? dsSnap(q1, sigma, dur)
                                        : dsSing(q1, jh, dur);
                                    if (isSnap)
                                        applySnap(q1, sigma, dur);
                                    else
                                        applySing(q1, jh, dur);
                                    ds1 += d;
                                    return dur;
                                };
                        bleedRun(q1, meas, am, jm, sm);
                        const double dsEnd = sAcc + ds1;
                        for (size_t k = tIdx; k < tgts.size(); ++k) {
                            const double remK = tgts[k].s - dsEnd;
                            const double vio =
                                targetViolation(q1, remK, tgts[k]);
                            // The bleed consumes distance while velocity
                            // may continue rising. It is legal only when
                            // exact maximum braking from the post-bleed
                            // state still satisfies every downstream cap.
                            if (vio > scaledEps(remK, tgts[k]))
                                return false;
                        }
                        bleedRun(st, emit, am, jm, sm);
                        return true;
                    };
                    // A) Bleed (a,j)→0 when the accel-state energy
                    // would carry v to the env cap, or when a cold
                    // target's shed distance is already overdue.
                    const double capA = envNow;
                    bool wantBleed =
                        st.v + dv >= capA - 1e-9 * (1.0 + capA);
                    if (!wantBleed) {
                        const double bDs = bleedDs(st, am, jm, sm);
                        for (size_t k = tIdx; k < tgts.size(); ++k) {
                            if (tgts[k].cold &&
                                bDs > tgts[k].s - sAcc) {
                                wantBleed = true;
                                break;
                            }
                        }
                    }
                    if (wantBleed && (disp = "bleed", tryBleed()))
                        continue;
                    // B) Brake slack exhausted → max-brake to the
                    // binding target (may span several caps).
                    if (bind < tgts.size() && bestSlack <= 1e-9) {
                        // Cold landing toward a target ABOVE the current
                        // speed is an acceleration-cutoff/shed problem,
                        // not a brake problem. Braking would move away
                        // from the target and can never recover the
                        // distance. The exact bleed is the legal action;
                        // if it does not fit, no admissible control can
                        // rescue the already-committed state.
                        if (tgts[bind].v >
                            st.v + tgtEase(tgts[bind].v)) {
                            if ((disp = "bleedCold", tryBleed()))
                                continue;
                            return false;
                        }
                        disp = "brakeB";
                        sLimit = tgts[bind].s;
                        emitBrakeFit(tgts[bind].v, tgts[bind].cold);
                        sLimit = len;
                        continue;
                    }
                    // Cover microscopic residuals to the piece end with
                    // a constant-velocity hold when the state is already
                    // cold. Re-spinning the acceleration chain over a
                    // sub-micron leftover produces a large hot jerk at the
                    // boundary — physically legal in isolation, but often
                    // outside the next piece's tighter local jerk bound.
                    if (len - sAcc < 1e-3 && st.v > 1e-9 &&
                        std::abs(st.a) < 1e-8 &&
                        std::abs(st.j) < 1e-8) {
                        disp = "residualCruise";
                        emit(0.0, 0.0, false,
                             (len - sAcc) / st.v);
                        continue;
                    }
                    // C) Accelerate or cruise: at the envelope
                    // ceiling with ~zero hot state the correct
                    // action is a j=0 hold (constant v), not more
                    // acceleration. Otherwise one accel phase whose
                    // switch is found by the urgency bisection.
                    double sigma = 0.0, jh = 0.0, dur = 0.0;
                    bool isSnap = false;
                    const bool atCap =
                        dv <= 1e-6 &&
                        st.v >= envNow - envEase(envNow);
                    if (atCap && (std::abs(st.a) > 1e-9 ||
                                  std::abs(st.j) > 1e-9)) {
                        // Tiny residual (a,j): kill it and land
                        // back on the ceiling.
                        disp = "killRes";
                        bleedRun(st, emit, am, jm, sm);
                        continue;
                    }
                    if (atCap) {
                        disp = "cruise";
                        isSnap = false;
                        jh = 0.0;
                        dur = (sLimit - sAcc) /
                            std::max(st.v, 1e-9);
                    } else {
                        disp = "accel";
                        if (!accelPhase(st, sigma, jh, isSnap, dur))
                            return false;
                        if (!isSnap && jh == 0.0) {
                            const double disc = st.v * st.v +
                                2.0 * am * (len - sAcc);
                            dur = std::max(
                                (-st.v + std::sqrt(disc)) / am,
                                1e-12);
                        }
                    }
                    if (dbgPiece)
                        std::fprintf(stderr,
                            "    phase disp=%s sigma=%.4g jh=%.4g snap=%d "
                            "dur=%.8g sAcc=%.8g sLimit=%.8g\n",
                            disp, sigma, jh, isSnap ? 1 : 0, dur,
                            sAcc, sLimit);
                    auto urgent = [&](double tau,
                                      bool headroom = true) -> double {
                        HotSt q = st;
                        const double dq = isSnap
                            ? dsSnap(st, sigma, tau)
                            : dsSing(st, jh, tau);
                        if (isSnap) applySnap(q, sigma, tau);
                        else applySing(q, jh, tau);
                        const double envQ = envAt(sOff + sAcc + dq);
                        const double dv2 = bleedDv(q, am, jm, sm);
                        // Envelope ceiling: the bleed-back must stay
                        // under the envelope at every point. The ease
                        // band absorbs envAt's certification margin —
                        // an at-cap state reads ~1e-9·v over the
                        // margin-scaled envelope, which is not a
                        // violation and must not bisect the phase.
                        double u = q.v + dv2 - envQ - envEase(q.v);
                        for (size_t k = tIdx; k < tgts.size(); ++k) {
                            const double remK =
                                tgts[k].s - sAcc - dq;
                            if (remK <= 0.0) {
                                // Crossed target k inside the candidate
                                // phase. Feasibility must be evaluated at
                                // the crossing itself, not at the phase
                                // end: a cold boundary is already violated
                                // when the phase cuts through it with a
                                // hot (a,j), even if the later endpoint
                                // velocity happens to be below the cap.
                                const double remBefore =
                                    std::max(0.0, tgts[k].s - sAcc);
                                double tauX = tau;
                                if (dq > remBefore && tau > 0.0) {
                                    double lo = 0.0, hi = tau;
                                    for (int it = 0; it < 64; ++it) {
                                        const double mid = 0.5 * (lo + hi);
                                        const double dm = isSnap
                                            ? dsSnap(st, sigma, mid)
                                            : dsSing(st, jh, mid);
                                        if (dm < remBefore) lo = mid;
                                        else hi = mid;
                                    }
                                    tauX = 0.5 * (lo + hi);
                                }
                                HotSt qx = st;
                                if (isSnap) applySnap(qx, sigma, tauX);
                                else applySing(qx, jh, tauX);
                                if (tgts[k].cold) {
                                    u = std::max(u, targetViolation(
                                        qx, 0.0, tgts[k]));
                                } else {
                                    u = std::max(u, qx.v - tgts[k].v -
                                        tgtEase(tgts[k].v));
                                }
                                continue;
                            }
                            // Exact hot-state braking feasibility after
                            // the candidate acceleration phase — no cold
                            // proxy and no heuristic distance margin.
                            // The 1e-5 mm headroom is a distance budget
                            // and belongs only to cold distance-to-go
                            // targets. Interior caps already return a
                            // velocity-space oracle violation; converting
                            // the distance epsilon into that scale creates
                            // spurious zero-progress brake commands.
                            u = std::max(
                                u, targetViolation(q, remK, tgts[k]) +
                                       (headroom && tgts[k].cold
                                            ? scaledEps(remK, tgts[k])
                                            : 0.0));
                        }
                        return u;
                    };
                    if (dbgPiece)
                        std::fprintf(stderr,
                            "    urgentEdges dur=%.8g uDur=%.8g u0=%.8g "
                            "ease=%.8g\n",
                            dur, dur > 1e-14 ? urgent(dur) : 0.0,
                            urgent(0.0, false), envEase(st.v));
                    if (dur > 1e-14 && urgent(dur) > 0.0 &&
                        urgent(0.0, false) <= envEase(st.v)) {
                        double lo = 0.0, hi = dur;
                        for (int k = 0; k < 48; ++k) {
                            const double mid = 0.5 * (lo + hi);
                            (urgent(mid) > 0.0) ? hi = mid : lo = mid;
                        }
                        dur = 0.5 * (lo + hi);
                        if (dbgPiece)
                            std::fprintf(stderr,
                                "    bisected dur=%.8g u=%.8g\n",
                                dur, urgent(dur));
                        if (dur < 1e-9) {
                            // Bisected to ~0: the constraint is binding
                            // now. A cold state already riding exactly at
                            // the binding target has a trivial feasible
                            // continuation — cruise. This case is important
                            // on sub-mm dense-stamp pieces whose equal
                            // boundary speeds leave no distance for any
                            // accel/brake pulse at all. Braking there would
                            // manufacture the hot boundary state it is
                            // supposed to avoid.
                            if (bind < tgts.size() &&
                                std::abs(st.a) <= 1e-8 &&
                                std::abs(st.j) <= 1e-8 &&
                                std::abs(st.v - tgts[bind].v) <=
                                    tgtEase(tgts[bind].v) &&
                                st.v > 1e-9) {
                                disp = "cruiseTarget";
                                sLimit = tgts[bind].s;
                                emit(0.0, 0.0, false,
                                     (tgts[bind].s - sAcc) / st.v);
                                sLimit = len;
                                continue;
                            }
                            // If the state is at/above the target speed,
                            // shedding (a,j) cannot reduce velocity —
                            // braking is the only useful action. Trying
                            // the bleed first is a no-op under a huge
                            // snap bound (it instantaneously resets j
                            // and then the same state recurs).
                            if (bind < tgts.size() &&
                                st.v >= tgts[bind].v -
                                    tgtEase(tgts[bind].v)) {
                                disp = "brakeB0";
                                sLimit = tgts[bind].s;
                                emitBrakeFit(tgts[bind].v,
                                             tgts[bind].cold);
                                sLimit = len;
                                continue;
                            }
                            if ((disp = "bleedB0", tryBleed()))
                                continue;
                            if (bind < tgts.size()) {
                                disp = "brakeB0";
                                sLimit = tgts[bind].s;
                                emitBrakeFit(tgts[bind].v,
                                             tgts[bind].cold);
                                sLimit = len;
                                continue;
                            }
                        }
                    } else if (urgent(0.0, false) > envEase(st.v)) {
                        // Already overdue: shed hot state via the
                        // feasibility-checked bleed, else run the
                        // shedding brake to the binding target
                        // regardless of slack — it's the only
                        // remaining legal action.
                        if ((disp = "bleedOD", tryBleed()))
                            continue;
                        if (bind < tgts.size()) {
                            disp = "brakeOD";
                            sLimit = tgts[bind].s;
                            emitBrakeFit(tgts[bind].v, tgts[bind].cold);
                            sLimit = len;
                            continue;
                        }
                        dur = 0.0;
                    }
                    const double used = emit(sigma, jh, isSnap, dur);
                    if (used <= 0.0) {
                        if (std::getenv("TETHER_DEBUG_TOPRA"))
                            std::fprintf(stderr,
                                "[TOPRA emit fail] i=%d s=%.4f/%.4f "
                                "st=(%.4f,%.4f,%.4f) "
                                "ph=(%.1f,%.1f,%d,dur=%.4g)\n",
                                i, sAcc, len, st.v, st.a, st.j,
                                sigma, jh, isSnap ? 1 : 0, dur);
                        ++stall;
                        // Cover a tiny residual to the piece end
                        // with a j=0 hold rather than spin.
                        if (len - sAcc < 1e-4 && st.v > 1e-9 &&
                            std::abs(st.a) < 1e-9 &&
                            std::abs(st.j) < 1e-9) {
                            emit(0.0, 0.0, false,
                                 (len - sAcc) / st.v);
                            stall = 0;
                        }
                        continue;
                    }
                    stall = 0;
                }
                // Consume the terminal target for the boundary check.
                // Same hot-crossing reasoning as in the emission loop:
                // only cold boundary targets are checked against the
                // terminal state; interior caps are certified pointwise.
                while (tIdx < tgts.size() &&
                       sAcc >= tgts[tIdx].s - kSolverEpsS) {
                    if (tgts[tIdx].cold &&
                        st.v >
                        tgts[tIdx].v + 1e-5 * (1.0 + tgts[tIdx].v)) {
                        if (std::getenv("TETHER_DEBUG_TOPRA"))
                            std::fprintf(stderr,
                                "[TOPRA miss] i=%d st.v=%.4f > "
                                "tg.v=%.4f @s=%.4f/%.4f cold=%d\n",
                                i, st.v, tgts[tIdx].v,
                                tgts[tIdx].s, len,
                                tgts[tIdx].cold ? 1 : 0);
                        return false;
                    }
                    ++tIdx;
                }
                if (sAcc < len - kSolverEpsS &&
                    std::getenv("TETHER_DEBUG_TOPRA"))
                    std::fprintf(stderr,
                        "[TOPRA short] i=%d s=%.4f < len=%.4f\n",
                        i, sAcc, len);
                if (coldLand && sAcc >= len - kSolverEpsS &&
                    (std::abs(st.a) > 1e-6 ||
                     std::abs(st.j) > 1e-6)) {
                    if (std::getenv("TETHER_DEBUG_TOPRA"))
                        std::fprintf(stderr,
                            "[TOPRA hot boundary] i=%d st=(%.4f,%.4f,%.4f) "
                            "vT=%.8g @s=%.6f/%.6f\n",
                            i, st.v, st.a, st.j, vT, sAcc, len);
                    return false;
                }
                return sAcc >= len - kSolverEpsS;
            };

            // Sequential emission: interior hot state carries through each
            // piece; every split boundary is contracted back to cold.
            HotSt st{static_cast<double>(v0), 0.0, 0.0};
            for (int i = 0; i <= nsp; ++i) {
                auto& pc = pcs[static_cast<size_t>(i)];
                const double len = pc.sEnd - pc.sStart;
                // Dwell arc precedes this sub-path — emitted even for
                // zero-length pieces (consecutive dwells at one point).
                if (i > 0 && splits[static_cast<size_t>(i - 1)].isDwell) {
                    auto dArc = makeDwellArc(pc.sStart,
                        splits[static_cast<size_t>(i - 1)].dwell);
                    dArc.t0 = tCursor;
                    tCursor += dArc.duration;
                    tmpArcs.push_back(dArc);
                    tmpCost += wEff.w_t *
                        splits[static_cast<size_t>(i - 1)].dwell;
                    st = HotSt{0.0, 0.0, 0.0};
                }
                if (!pc.solver || len < 1e-9) continue;
                const double vT = B[static_cast<size_t>(i + 1)];
                const bool coldLand = coldBoundary(i + 1);
                const size_t arcBef = tmpArcs.size();
                if (!emitPiece(i, st, vT, coldLand, tmpArcs)) {
                    failReason = "Snap-space emission failed in "
                                 "time-optimal solve";
                    return false;
                }
                // Pointwise envelope certification on the emitted arcs.
                std::vector<typename WSS::Arc> pieceArcs(
                    tmpArcs.begin() + static_cast<long>(arcBef),
                    tmpArcs.end());
                if (!arcsWithinEnvelope(pieceArcs, 0.0,
                                        pc.interiorCaps)) {
                    failReason = "Envelope violation in time-optimal "
                                 "emission";
                    return false;
                }
                // Boundary-speed miss on hard points → fail.
                if (coldLand && st.v > vT + 1e-6 * (1.0 + vT)) {
                    failReason = "Cold boundary miss in time-optimal "
                                 "emission";
                    return false;
                }
            }
            arcs = std::move(tmpArcs);
            optimalAStar = tmpAStar;
            costValue = tmpCost;
            return true;
        };

        const auto solveWhole = [&](std::string& failReason) -> bool {
            Solver solver(*pathCopy, limits_, wEff, feedRate);
            arcs = solver.solve(v0, endVelocity, constraintCacheSize);
            if (arcs.empty()) {
                failReason = solver.failureReason();
                return false;
            }
            optimalAStar = solver.optimalAStar();
            costValue = solver.costValue();
            return true;
        };

        std::string failReason;
        bool solved = false;
        timeOptimalExactSolve_ = false;
        // Time-optimal construction when the weight fraction on time
        // meets the configured threshold: split at every certified
        // envelope candidate, sweep boundary speeds forward/backward,
        // and verify each piece's pulse pointwise against the envelope.
        const double wSum = wEff.w_t + wEff.w_a + wEff.w_j;
        const bool timeOptimal = wSum > 0.0 &&
            wEff.w_t >= timeOptimalThreshold_ * wSum;
        if (timeOptimal) {
            std::vector<PathSplit> topraSplits;
            for (const auto& [s, dur] : dwellPoints)
                topraSplits.push_back({s, 0.0, dur, true});
            const double Ltot = static_cast<double>(pathLength);
            const double eps =
                std::max(1e-4 * Ltot, 1e-3);
            for (const auto& c : envRes.candidates) {
                if (c.s <= 1e-9 || c.s >= Ltot - 1e-9) continue;
                // Hard boundaries: corner stamps, envelope local
                // minima, and envelope discontinuities (feed steps).
                // The optimal profile is kinked at these points, so a
                // smooth pulse cannot substitute for a real boundary.
                bool hard =
                    c.term == ExactEnvelope<Dim, T>::Term::Stamp;
                if (!hard) {
                    for (const auto& m : envRes.localMinima) {
                        if (std::abs(m.s - c.s) < 1e-6 * Ltot + 1e-6) {
                            hard = true;
                            break;
                        }
                    }
                }
                if (!hard) {
                    const double eL = envAt(c.s - eps);
                    const double eR = envAt(c.s + eps);
                    if (std::abs(eR - eL) >
                        1e-3 * std::max(eL, 1.0))
                        hard = true;
                }
                topraSplits.push_back(
                    {c.s, c.v, 0.0, false, false, hard});
            }
            std::stable_sort(topraSplits.begin(), topraSplits.end(),
                [](const PathSplit& a, const PathSplit& b) {
                    return a.s < b.s;
                });
            {
                std::vector<PathSplit> merged;
                for (const auto& sp : topraSplits) {
                    if (!merged.empty() && sp.s - merged.back().s < 1e-9 &&
                        !sp.isDwell && !merged.back().isDwell) {
                        merged.back().boundaryV = std::min(
                            merged.back().boundaryV, sp.boundaryV);
                        merged.back().isStamp =
                            merged.back().isStamp || sp.isStamp;
                    } else {
                        merged.push_back(sp);
                    }
                }
                topraSplits = std::move(merged);
            }
            solved = solveSplitTopra(topraSplits, failReason);
            timeOptimalExactSolve_ = solved;
            if (std::getenv("TETHER_DEBUG_TOPRA_CANDS"))
                for (const auto& sp : topraSplits)
                    std::fprintf(stderr,
                        "  cand s=%.4f v=%.4f env=%.4f dwell=%d "
                        "stamp=%d\n",
                        sp.s, sp.boundaryV, envAt(sp.s),
                        (int)sp.isDwell, (int)sp.isStamp);
            if (std::getenv("TETHER_DEBUG_TOPRA")) {
                std::fprintf(stderr,
                    "[TOPRA] splits=%zu solved=%d reason=%s\n",
                    topraSplits.size(), solved ? 1 : 0,
                    failReason.c_str());
                if (solved && std::getenv("TETHER_DEBUG_TOPRA_DUMP"))
                    for (const auto& a : arcs)
                        std::fprintf(stderr,
                            "  arc s=[%.3f,%.3f] v=[%.3f,%.3f] "
                            "a0=%.2f j0=%.2f type=%d dur=%.4g "
                            "env0=%.2f env1=%.2f\n",
                            a.s0, a.s1, a.v0, a.v1, a.a0, a.j0,
                            static_cast<int>(a.type), a.duration,
                            envAt(a.s0), envAt(a.s1));
            }
        }

        if (!solved && !splits.empty()) {
            solved = solveSplit(splits, failReason);
            if (!solved) {
                // First fallback: drop the interior-minimum splits (the
                // newest, least-proven mechanism) and retry with
                // junctions + dwells.
                std::vector<PathSplit> noInterior;
                for (const auto& sp : splits)
                    if (!sp.interiorMin) noInterior.push_back(sp);
                if (noInterior.size() < splits.size()) {
                    solved = noInterior.empty()
                        ? solveWhole(failReason)
                        : solveSplit(noInterior, failReason);
                }
                // Second fallback: junction splitting produced an
                // infeasible sub-problem (e.g. a boundary velocity the
                // neighbours cannot reach). Keep every HARD point
                // constraint — dwells and binding corner stamps —
                // dropping only the soft feed-step junctions. Stamps
                // are non-negotiable: a whole-path solve could cross a
                // stamped junction above its corner speed, which is a
                // real constraint violation, not just a quality loss.
                if (!solved && haveJunctionSplits) {
                    std::vector<PathSplit> hardOnly;
                    for (const auto& sp : splits)
                        if (sp.isDwell || sp.isStamp)
                            hardOnly.push_back(sp);
                    solved = hardOnly.empty()
                        ? solveWhole(failReason)
                        : solveSplit(hardOnly, failReason);
                }
            }
        } else if (!solved) {
            solved = solveWhole(failReason);
        }

        if (!solved) {
            wss_.reset();
            pathCopy_.reset();
            lastFailure_ = failReason;
            return std::make_unique<SampledVelocityProfile>();
        }
        // Build the WSS.
        //
        // When dwell points are present, the pathCopy has corner velocities
        // set to 0 at dwell positions (by setDwellPoints). The WSS uses
        // wallVelocityLimit(s) which calls evaluator_.velocityLimit(s, path)
        // to compute WALL arc durations via quadrature. If the path has v=0
        // at dwell positions, the 1/v integral diverges, producing huge
        // durations (e.g. 1e14 s).
        //
        // Fix: create a "clean" path for the WSS that has the same NURBS
        // path and segment velocity limits, but with corner velocities
        // recomputed without dwell zeroing. This way, wallVelocityLimit
        // returns the true corner velocity at dwell positions (not 0),
        // and the WALL arc duration integral converges.
        std::shared_ptr<Path> wssPath = pathCopy;
        if (!dwellPoints.empty()) {
            wssPath = std::make_shared<Path>(pathCopy->inner());
            if (pathCopy->hasPerSegmentVelocityLimits()) {
                wssPath->setSegmentVelocityLimits(
                    pathCopy->segmentMaxVelocities());
                wssPath->computeCornerVelocities(
                    0.05,
                    static_cast<double>(
                        limits_.path.maxCentripetalAcceleration));
                // Do NOT call setDwellPoints — we want clean corner velocities.
            }
        }

        Evaluator evaluator(limits_, feedRate);
        auto wss = std::make_shared<WSS>(
            wssPath, std::move(arcs), wEff, std::move(evaluator),
            optimalAStar);
        wss_ = wss;
        wss_->setCostValue(costValue);
        lastFailure_.clear();
        // Keep the WSS path alive (may differ from pathCopy when dwells exist).
        pathCopy_ = wssPath;

        // Return an analytical profile that wraps the WSS.
        return std::make_unique<AnalyticalSSRVelocityProfile<Dim, T>>(wss_);
    }

    /**
     * @brief Get the weighted switching structure (for exact sampling).
     * @return Weighted source view of the produced profile.
     */
    std::shared_ptr<WSS> weightedSource() const { return wss_; }

    /**
     * @brief Get the achieved cost value J.
     * @return Weighted cost of the last solution (0 when none).
     */
    double costValue() const {
        return wss_ ? wss_->costValue() : 0.0;
    }

    /**
     * @brief Get the optimal singular acceleration a*.
     * @return Optimal singular acceleration of the last solution (0 when none).
     */
    double optimalAStar() const {
        return wss_ ? wss_->optimalAStar() : 0.0;
    }

    /**
     * Empty on success; otherwise the reason the last solve returned empty.
     * @return Failure description (empty on success).
     */
    const std::string& failureReason() const { return lastFailure_; }

    /**
     * True when the last profile in time-optimal mode was produced by the
     * exact split-sweep construction itself rather than one of the weighted
     * fallback solves. Returns false for weighted (non-time-optimal) runs
     * and before the first solve. Production diagnostics only — the
     * fallback output is certified either way, but optimality comparisons
     * are meaningless when the exact construction silently fell back.
     */
    bool timeOptimalExactSolve() const { return timeOptimalExactSolve_; }

    /**
     * @brief Get the cost weights.
     * @return Cost weights in use.
     */
    CostWeights weights() const { return weights_; }

    /**
     * @brief Set the cost weights.
     * @param w New cost weights (w_t must be > 0).
     */
    void setWeights(CostWeights w) { weights_ = w; }

    /**
     * @brief Fraction of total cost weight on time at/above which the
     *        planner switches to the time-optimal construction.
     *
     * When w_t / (w_t + w_a + w_j) >= timeOptimalThreshold, computeProfile
     * builds the snap-space TOPP-RA–equivalent profile: constraint points
     * at every certified envelope candidate, boundary speeds from a
     * backward/forward reachable sweep, and per-interval peaks verified
     * pointwise against the velocity envelope (no interval-min collapse,
     * no dense sampling). Default 0.999999 — the time-optimal
     * construction ignores w_a/w_j entirely, so it must only engage
     * when the energy weight is numerically negligible; any
     * physically-meaningful energy weight routes to the weighted
     * solve where it can actually trade time against energy.
     */
    double timeOptimalThreshold() const { return timeOptimalThreshold_; }
    void setTimeOptimalThreshold(double t) {
        timeOptimalThreshold_ = std::clamp(t, 0.0, 1.0);
    }

    // --- VelocityProfiler interface ---

    Limits limits() const override { return limits_; }

    ProfilerType type() const override {
        return ProfilerType::ParetoTimeEnergy;
    }

    const char* name() const override {
        return "ParetoTimeEnergyOptimalVelocityPlanner "
               "(weighted time-energy optimal)";
    }

private:
    Limits limits_;
    CostWeights weights_;
    double timeOptimalThreshold_ = 0.999999;
    bool timeOptimalExactSolve_ = false;
    std::shared_ptr<const Path> pathCopy_;
    std::shared_ptr<WSS> wss_;
    std::string lastFailure_;
};

} // namespace MotionPlanner::analytical
