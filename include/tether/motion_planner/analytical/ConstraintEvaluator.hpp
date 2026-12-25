/**
 * @file ConstraintEvaluator.hpp
 * @brief Computes feasible jerk (eta) bounds from NURBS geometry and limits.
 *
 * @details
 * The ConstraintEvaluator transforms kinematic constraints (per-axis
 * velocity, acceleration, jerk limits; path-level limits; centripetal
 * acceleration) into bounds on the control input eta = da/dt at a given
 * state (s, v, a).
 *
 * ## Mathematical Foundation
 *
 * Using the arc-length parameterization, the task-space quantities are:
 *
 *   qdot  = T * v                          (velocity)
 *   qddot = κ⃗ * v² + T * a                (acceleration)
 *   qddd  = j⃗ * v³ + 3*κ⃗*v*a + T * eta   (jerk)
 *
 * where T = dp/ds (unit tangent), κ⃗ = d²p/ds² (curvature vector),
 * j⃗ = d³p/ds³ (jounce vector), and eta = da/dt is the control input.
 *
 * ### Velocity Constraints
 *
 * Per-axis: |T_i * v| <= v_max_i  =>  v <= v_max_i / |T_i|
 * Path-level: v <= v_path_max
 * Feed rate: v <= v_feed
 * Centripetal: v² * κ <= a_cent_max  =>  v <= sqrt(a_cent_max / κ)
 *
 * These give a velocity limit v_lim(s) that is independent of (a, eta).
 *
 * ### Acceleration Constraints
 *
 * Per-axis: |κ⃗_i * v² + T_i * a| <= a_max_i
 *   If T_i > epsilon:  a ∈ [(−a_max_i − κ⃗_i*v²)/T_i, (a_max_i − κ⃗_i*v²)/T_i]
 *   If |T_i| < epsilon:  |κ⃗_i * v²| <= a_max_i  (constraint on v only)
 * Path-level: |a| <= a_path_max
 *
 * These give an acceleration bound [a_min, a_max] at (s, v).
 *
 * ### Jerk Constraints
 *
 * Per-axis: |j⃗_i * v³ + 3*κ⃗_i*v*a + T_i * eta| <= j_max_i
 *   Writing qddd_i = alpha_i * eta + beta_i where:
 *     alpha_i = T_i
 *     beta_i  = j⃗_i * v³ + 3*κ⃗_i * v * a
 *   If alpha_i > epsilon:
 *     eta ∈ [(−j_max_i − beta_i)/alpha_i, (j_max_i − beta_i)/alpha_i]
 *   If alpha_i < −epsilon: (flipped)
 *     eta ∈ [(j_max_i − beta_i)/alpha_i, (−j_max_i − beta_i)/alpha_i]
 *   If |alpha_i| < epsilon:  |beta_i| <= j_max_i  (constraint on v,a only)
 * Path-level: |eta| <= j_path_max
 *
 * The overall eta bounds are the intersection of all per-axis and
 * path-level jerk constraints.
 *
 * @see AnalyticalTypes.hpp for the EtaBounds and KinematicCoefficients types.
 * @see ../geometry/NurbsCurve.hpp for arcDerivatives (T, κ⃗, j⃗).
 */

#pragma once

#include "AnalyticalTypes.hpp"
#include "../VelocityProfile.hpp"
#include "../PathAdapter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace MotionPlanner::analytical {

/**
 * @brief Evaluates kinematic constraints to compute feasible eta bounds.
 *
 * The evaluator works with the existing PathAdapter (which wraps
 * PiecewiseNurbsPath) and KinematicLimits from the MotionPlanner namespace.
 *
 * It computes:
 * 1. Velocity limit v_lim(s) from curvature, feed rate, and per-axis limits
 * 2. Acceleration bounds [a_min, a_max] at (s, v)
 * 3. Jerk (eta) bounds [eta_min, eta_max] at (s, v, a)
 */
template<size_t Dim, typename T = double>
class ConstraintEvaluator {
public:
    using Path = PathAdapter<Dim, T>;
    using Limits = KinematicLimits<Dim, T>;

    /**
     * @brief Construct with kinematic limits and feed rate.
     * @param limits    Kinematic limits (accel/jerk/decel).
     * @param feedRate  Programmed feed rate.
     */
    ConstraintEvaluator(Limits limits, T feedRate)
        : limits_(std::move(limits))
        , feedRate_(feedRate) {}

    /**
     * @brief Precompute arc-derivative geometry on a uniform s grid.
     *
     * The forward/backward passes query constraint bounds at ~10³–10⁵
     * substep positions; each query otherwise costs an order-3 NURBS
     * evaluation (plus locate/invertLength). The geometry is a function
     * of s only, so a per-window table + linear interpolation serves the
     * queries at the same accuracy the grid discretization already
     * commits to. Call once per solve window; queries outside the grid
     * fall back to direct evaluation.
     */
    void buildGeometryGrid(T sBegin, T ds, std::size_t n,
                           const Path& path) const {
        geomGrid_.sBegin = static_cast<double>(sBegin);
        geomGrid_.dsInv = ds > T(0) ? 1.0 / static_cast<double>(ds) : 0.0;
        geomGrid_.n = n;
        geomGrid_.tangent.assign(n, {});
        geomGrid_.curvature.assign(n, {});
        geomGrid_.jounce.assign(n, {});
        geomGrid_.kappa.assign(n, 0.0);
        geomGrid_.vLimNode.assign(n,
                                  std::numeric_limits<double>::infinity());
        geomGrid_.cellSegLim.clear();
        geomGrid_.active = n >= 2 && path.hasInner();
        if (!geomGrid_.active) return;
        const auto& inner = path.inner();
        for (std::size_t i = 0; i < n; ++i) {
            const T s = sBegin + T(i) * ds;
            tether::motion::ArcDerivatives derivs;
            try {
                derivs = inner.evaluate(static_cast<double>(s), 3);
            } catch (...) {
                try {
                    derivs = inner.evaluate(static_cast<double>(s), 2);
                } catch (...) {
                    continue;
                }
            }
            const std::size_t dMax =
                std::min<std::size_t>(Dim, derivs.position.dim());
            for (std::size_t d = 0; d < dMax; ++d) {
                geomGrid_.tangent[i][d] = derivs.tangent.unchecked(d);
                geomGrid_.curvature[i][d] = derivs.curvature.unchecked(d);
                if (derivs.jounce.dim() > d) {
                    geomGrid_.jounce[i][d] = derivs.jounce.unchecked(d);
                }
            }
            geomGrid_.kappa[i] = derivs.curvature.norm();

            // Geometric velocity limit at this node (feed, path cap,
            // centripetal, per-axis direction) — everything in
            // velocityLimit() except the per-segment feed, which is
            // handled per cell below. Reuses the already-evaluated
            // derivs, so this is ~free relative to the NURBS eval.
            double vLim = static_cast<double>(feedRate_);
            vLim = std::min(vLim,
                            static_cast<double>(limits_.path.maxPathVelocity));
            const double kappa_i = geomGrid_.kappa[i];
            if (kappa_i > static_cast<double>(MathConstants::EPSILON) &&
                limits_.path.maxCentripetalAcceleration > T(0)) {
                vLim = std::min(vLim,
                    std::sqrt(static_cast<double>(
                        limits_.path.maxCentripetalAcceleration) /
                              kappa_i));
            }
            Vec<Dim, T> tangentVec;
            for (std::size_t d = 0; d < dMax; ++d) {
                tangentVec[d] = static_cast<T>(geomGrid_.tangent[i][d]);
            }
            vLim = std::min(vLim,
                static_cast<double>(limits_.maxVelocityForDirection(
                    tangentVec)));
            geomGrid_.vLimNode[i] = std::max(vLim, 0.0);
        }

        // Per-cell minimum segment feed. A cell can span several tiny
        // segments (dense polylines); taking min over every segment
        // overlapping the cell keeps interior feed drops from leaking
        // through the endpoint lookup.
        geomGrid_.cellSegLim.assign(n - 1,
                                    std::numeric_limits<double>::infinity());
        const auto& segs = path.segments();
        const auto& segMaxV = path.segmentMaxVelocities();
        if (!segMaxV.empty()) {
            std::size_t segIdx = 0;
            while (segIdx < segs.size() &&
                   segs[segIdx].cumulativeArcLength +
                           segs[segIdx].arcLength <=
                       sBegin) {
                ++segIdx;
            }
            for (std::size_t i = 0; i + 1 < n && segIdx < segs.size(); ++i) {
                const double cellLo =
                    geomGrid_.sBegin + static_cast<double>(i) *
                    static_cast<double>(ds);
                const double cellHi = cellLo + static_cast<double>(ds);
                while (segIdx < segs.size() &&
                       segs[segIdx].cumulativeArcLength < cellHi) {
                    const double segHi =
                        static_cast<double>(segs[segIdx].cumulativeArcLength) +
                        static_cast<double>(segs[segIdx].arcLength);
                    if (segHi > cellLo && segIdx < segMaxV.size()) {
                        geomGrid_.cellSegLim[i] = std::min(
                            geomGrid_.cellSegLim[i], segMaxV[segIdx]);
                    }
                    // A segment extending past the cell still overlaps
                    // the next cell — leave segIdx on it so the next
                    // iteration re-examines it.
                    if (segHi > cellHi) break;
                    ++segIdx;
                }
            }
        }
    }

    /// Deactivate the grid (queries fall back to direct evaluation).
    void clearGeometryGrid() const { geomGrid_.active = false; }

    /**
     * @brief Compute the velocity limit v_lim at arc length s.
     *
     * The velocity is limited by:
     * - Feed rate
     * - Path-level max velocity
     * - Centripetal acceleration: v² * κ <= a_cent_max
     * - Per-axis velocity: |T_i * v| <= v_max_i
     *
     * @param s Arc length position
     * @param path The path to evaluate
     * @return Maximum feasible velocity at s
     */
    T velocityLimit(T s, const Path& path) const {
        // Grid fast path: the node/cell tables were built by
        // buildGeometryGrid. The cell value is min(endpoint node
        // limits, min segment feed over the cell) — conservative vs
        // linear interpolation, and interior feed drops can't leak.
        // Interior sub-cell curvature spikes are bounded by the same
        // grid resolution the accel/jerk bound tables commit to.
        if (geomGrid_.active && geomGrid_.n >= 2) {
            const double x = (static_cast<double>(s) - geomGrid_.sBegin) *
                             geomGrid_.dsInv;
            if (x >= 0.0 && x <= static_cast<double>(geomGrid_.n - 1)) {
                std::size_t i = static_cast<std::size_t>(x);
                if (i >= geomGrid_.n - 1) i = geomGrid_.n - 2;
                double limit = std::min(geomGrid_.vLimNode[i],
                                        geomGrid_.vLimNode[i + 1]);
                if (!geomGrid_.cellSegLim.empty()) {
                    limit = std::min(limit, geomGrid_.cellSegLim[i]);
                }
                return static_cast<T>(std::max(limit, 0.0));
            }
        }

        T limit = feedRate_;
        limit = std::min(limit, limits_.path.maxPathVelocity);

        // Per-segment feed rate and corner velocity limits
        // (from G-code F-values and junction deviation model)
        T segLimit = static_cast<T>(path.maxVelocityAtArcLength(s));
        limit = std::min(limit, segLimit);

        // Single path evaluation supplies both the curvature (centripetal)
        // limit and the tangent for per-axis limits.
        T kappa;
        Vec<Dim, T> tangent;
        if (GridGeom g; interpolateGeometry(s, g)) {
            kappa = static_cast<T>(g.kappa);
            for (std::size_t d = 0; d < Dim; ++d) {
                tangent[d] = static_cast<T>(g.tangent[d]);
            }
        } else {
            auto eval = path.evaluateAtArcLength(s);
            kappa = eval.curvature;
            tangent = eval.tangent;
        }

        // Curvature (centripetal) limit
        if (kappa > MathConstants::EPSILON &&
            limits_.path.maxCentripetalAcceleration > T(0)) {
            T curvatureLimit = std::sqrt(
                limits_.path.maxCentripetalAcceleration / kappa);
            limit = std::min(limit, curvatureLimit);
        }

        // Per-axis velocity limits
        limit = std::min(limit, limits_.maxVelocityForDirection(tangent));

        return std::max(limit, T(0));
    }

    /**
     * @brief Compute the kinematic coefficients at (s, v, a).
     *
     * Evaluates the NURBS arc-length derivatives (T, κ⃗, j⃗) and computes
     * the alpha and beta coefficients for the jerk constraint.
     *
     * @param s Arc length position
     * @param v Current velocity ds/dt
     * @param a Current acceleration dv/dt
     * @param path The path to evaluate
     * @return Kinematic coefficients
     */
    KinematicCoefficients computeCoefficients(T s, T v, T a, const Path& path) const {
        KinematicCoefficients coeffs;

        // Guard against NaN/infinity from numerical drift in time-domain
        // re-integration. The path geometry evaluation requires finite s
        // within [0, totalLength]; out-of-range values cause segfaults in
        // the NURBS curve length/inversion code.
        if (!std::isfinite(static_cast<double>(s)) || s < T(0)) {
            s = T(0);
        }
        const T pathLen = path.totalLength();
        if (s > pathLen) s = pathLen;

        // Get arc-length derivatives from the geometry core. Prefer the
        // per-window grid (buildGeometryGrid) — the passes query this
        // thousands of times and the geometry depends only on s.
        if (GridGeom g; interpolateGeometry(s, g)) {
            coeffs.dim = Dim;
            for (std::size_t i = 0; i < Dim; ++i) {
                coeffs.tangent[i] = g.tangent[i];
                coeffs.curvature[i] = g.curvature[i];
                coeffs.jounce[i] = g.jounce[i];
            }
            coeffs.kappa = g.kappa;
        } else if (!path.hasInner()) {
            // Fallback: use the adapter's evaluateAtArcLength (order 2 only)
            auto eval = path.evaluateAtArcLength(s);
            coeffs.dim = Dim;
            for (size_t i = 0; i < Dim; ++i) {
                coeffs.tangent[i] = static_cast<double>(eval.tangent[i]);
                coeffs.jounce[i] = 0.0;
            }
            // curvature vector = curvature * normal
            T kappa = eval.curvature;
            coeffs.kappa = static_cast<double>(kappa);
            // We don't have the curvature vector directly from the adapter;
            // approximate: κ⃗ ≈ kappa * normal (if available)
            for (size_t i = 0; i < Dim; ++i) {
                coeffs.curvature[i] = static_cast<double>(eval.normal[i]) *
                                      static_cast<double>(kappa);
            }
            // Jounce not available from adapter; set to zero
            // (this means jerk constraints will only use the T*eta term)
        } else {
            const auto& inner = path.inner();
            // Evaluate arc derivatives up to order 3
            tether::motion::ArcDerivatives derivs;
            try {
                derivs = inner.evaluate(static_cast<double>(s), 3);
            } catch (...) {
                // Fallback to order 2 if order 3 fails (degenerate)
                try {
                    derivs = inner.evaluate(static_cast<double>(s), 2);
                } catch (...) {
                    derivs = inner.evaluate(static_cast<double>(s), 0);
                }
            }

            coeffs.dim = derivs.position.dim();
            coeffs.jounce.fill(0.0);
            for (std::size_t i = 0; i < coeffs.dim; ++i) {
                coeffs.tangent[i] = derivs.tangent.unchecked(i);
                coeffs.curvature[i] = derivs.curvature.unchecked(i);
                if (derivs.jounce.dim() > i) {
                    coeffs.jounce[i] = derivs.jounce.unchecked(i);
                }
            }

            coeffs.kappa = derivs.curvature.norm();
        }

        // Compute alpha and beta for jerk constraint
        // qddd_i = alpha_i * eta + beta_i
        // alpha_i = T_i
        // beta_i  = j⃗_i * v³ + 3 * κ⃗_i * v * a
        const std::size_t dim = coeffs.dim;

        double v_d = static_cast<double>(v);
        double a_d = static_cast<double>(a);
        double v3 = v_d * v_d * v_d;
        double va = v_d * a_d;

        for (std::size_t i = 0; i < dim; ++i) {
            coeffs.alpha_jerk[i] = coeffs.tangent[i];
            coeffs.beta_jerk[i] = coeffs.jounce[i] * v3 +
                                  3.0 * coeffs.curvature[i] * va;
        }

        return coeffs;
    }

    /**
     * @brief Compute acceleration bounds [a_min, a_max] at (s, v).
     *
     * From per-axis acceleration constraints:
     *   |κ⃗_i * v² + T_i * a| <= a_max_i
     *
     * And path-level: |a| <= a_path_max
     *
     * @param s Arc length
     * @param v Current velocity
     * @param path The path
     * @return Pair (a_min, a_max)
     */
    std::pair<T, T> accelerationBounds(T s, T v, const Path& path) const {
        T a_min = -limits_.path.maxPathAcceleration;
        T a_max =  limits_.path.maxPathAcceleration;

        auto coeffs = computeCoefficients(s, v, T(0), path);
        double v2 = static_cast<double>(v) * static_cast<double>(v);

        Vec<Dim, T> tangentVec{};
        Vec<Dim, T> curvatureVec{};
        for (std::size_t i = 0; i < Dim; ++i) {
            tangentVec[i] = static_cast<T>(coeffs.tangent[i]);
            curvatureVec[i] = static_cast<T>(coeffs.curvature[i]);
        }
        const auto [subspaceLo, subspaceHi] =
            limits_.subspaceAccelerationBounds(tangentVec, curvatureVec, v);
        a_min = std::max(a_min, subspaceLo);
        a_max = std::min(a_max, subspaceHi);

        const std::size_t dim = coeffs.dim;
        for (std::size_t i = 0; i < dim && i < Dim; ++i) {
            double Ti = coeffs.tangent[i];
            double kappai_v2 = coeffs.curvature[i] * v2;

            double axMaxI = limits_.axis.maxAcceleration[i];

            if (std::abs(Ti) > MathConstants::EPSILON) {
                double a_lo = (-axMaxI - kappai_v2) / Ti;
                double a_hi = (axMaxI - kappai_v2) / Ti;
                if (a_lo > a_hi) std::swap(a_lo, a_hi);
                a_min = std::max(a_min, static_cast<T>(a_lo));
                a_max = std::min(a_max, static_cast<T>(a_hi));
            } else {
                // Tangent component ~ 0: constraint is |κ⃗_i * v²| <= a_max_i
                // This is a constraint on v, not on a. If violated, infeasible.
                if (std::abs(kappai_v2) > axMaxI) {
                    // Infeasible velocity — return empty interval
                    return {T(1), T(-1)};  // a_min > a_max signals infeasible
                }
            }
        }

        return {a_min, a_max};
    }

    /**
     * @brief Compute jerk (eta) bounds [eta_min, eta_max] at (s, v, a).
     *
     * From per-axis jerk constraints:
     *   |alpha_i * eta + beta_i| <= j_max_i
     *
     * And path-level: |eta| <= j_path_max
     *
     * @param s Arc length
     * @param v Current velocity
     * @param a Current acceleration
     * @param path The path
     * @return Eta bounds (feasible interval for eta)
     */
    EtaBounds etaBounds(T s, T v, T a, const Path& path) const {
        EtaBounds bounds;
        bounds.eta_min = -limits_.path.maxPathJerk;
        bounds.eta_max =  limits_.path.maxPathJerk;

        // If jerk limiting is not enabled, use large bounds
        if (!limits_.path.jerkLimitEnabled) {
            bounds.eta_min = -1e18;
            bounds.eta_max =  1e18;
        }

        auto coeffs = computeCoefficients(s, v, a, path);

        const std::size_t dim = coeffs.dim;
        for (std::size_t i = 0; i < dim && i < Dim; ++i) {
            double alpha = coeffs.alpha_jerk[i];
            double beta = coeffs.beta_jerk[i];
            double jMaxI = limits_.axis.maxJerk[i];

            // Only apply per-axis jerk if enabled and positive
            if (!limits_.axis.jerkLimitEnabled || jMaxI <= 0) continue;

            if (std::abs(alpha) > MathConstants::EPSILON) {
                double eta_lo = (-jMaxI - beta) / alpha;
                double eta_hi = (jMaxI - beta) / alpha;
                if (eta_lo > eta_hi) std::swap(eta_lo, eta_hi);
                bounds.eta_min = std::max(bounds.eta_min, eta_lo);
                bounds.eta_max = std::min(bounds.eta_max, eta_hi);
            } else {
                // alpha ~ 0: constraint is |beta| <= j_max_i (on v, a only)
                // If violated, no eta can fix it — infeasible
                if (std::abs(beta) > jMaxI) {
                    bounds.eta_min = 1.0;
                    bounds.eta_max = -1.0;  // infeasible
                    return bounds;
                }
            }
        }

        return bounds;
    }

    /**
     * @brief Clamp an integrated (v, a) state to the feasible region at s.
     *
     * Enforces, in order:
     * - v >= 0 and v <= velocityLimit(s) (feed, path, per-segment,
     *   centripetal, and per-axis velocity limits);
     * - a inside accelerationBounds(s, v) — the COUPLED per-axis bound
     *   |T_i·a + κ_i·v²| <= aMax_i, which shrinks as centripetal
     *   acceleration consumes axis authority;
     * - when the bound signals infeasibility (a_min > a_max: per-axis
     *   κ_i·v² alone exceeds the axis accel budget, e.g. a velocity
     *   that slipped past the geometric cap), v is walked down until a
     *   feasible accel window reopens (κv² shrinks quadratically, so
     *   this terminates quickly); if still infeasible, a collapses to 0.
     *
     * All integrators and arc samplers must route their states through
     * this — clamping a to the path-level cap alone silently violates
     * the per-axis bound on curved geometry.
     *
     * @param s Arc length position
     * @param v Path velocity
     * @param a Path acceleration
     * @param path The path to evaluate
     * @return (vClamped, aClamped)
     */
    std::pair<T, T> enforceStateLimits(
        T s, T v, T a, const Path& path) const {

        T vClamped = std::clamp(v, T(0), velocityLimit(s, path));
        auto [aMin, aMax] = accelerationBounds(s, vClamped, path);
        if (!(aMin <= aMax)) {
            aMin = aMax = T(0);
            for (int it = 0; it < 32 && vClamped > T(0); ++it) {
                vClamped *= T(0.7);
                auto b = accelerationBounds(s, vClamped, path);
                if (b.first <= b.second) {
                    aMin = b.first;
                    aMax = b.second;
                    break;
                }
            }
        }
        return {vClamped, std::clamp(a, aMin, aMax)};
    }

    /**
     * @brief Get the kinematic limits.
     * @return limits used by the evaluator.
     */
    const Limits& limits() const { return limits_; }

    /**
     * @brief Get the feed rate.
     * @return programmed feed rate.
     */
    T feedRate() const { return feedRate_; }

private:
    /// Interpolated arc-derivative geometry at one s position.
    struct GridGeom {
        // Capacity must fit the executor dimension ceiling: writes are
        // indexed by curve/executor dimension without bounds checks.
        std::array<double, tether::motion::RVec::kMaxDim> tangent{};   // unit tangent T (renormalized)
        std::array<double, tether::motion::RVec::kMaxDim> curvature{}; // curvature vector κ⃗
        std::array<double, tether::motion::RVec::kMaxDim> jounce{};    // jounce vector j⃗
        double kappa = 0.0;                // |κ⃗|
    };

    /// Per-window geometry table (see buildGeometryGrid).
    struct GeometryGrid {
        bool active = false;
        double sBegin = 0.0;
        double dsInv = 0.0;
        std::size_t n = 0;
        // Per-node coefficient vectors. Capacity is the axis ceiling —
        // a smaller cap is silent memory corruption: node i's overflow
        // lands in node i+1's first component and is then overwritten,
        // so the corruption is invisible except at the last node (heap
        // overflow) and for readers of the higher axis coefficients
        // (which would silently read the NEXT node's low-axis values).
        std::vector<std::array<double, tether::motion::RVec::kMaxDim>> tangent;
        std::vector<std::array<double, tether::motion::RVec::kMaxDim>> curvature;
        std::vector<std::array<double, tether::motion::RVec::kMaxDim>> jounce;
        std::vector<double> kappa;
        // Node velocity limits (feed/path/centripetal/axis, no segment
        // feed) and per-cell minimum segment feed — together they let
        // velocityLimit() answer in O(1) inside the grid range.
        std::vector<double> vLimNode;
        std::vector<double> cellSegLim;
    };

    /**
     * @brief Linearly interpolate grid geometry at s.
     * @return false when no grid is built or s is outside its range.
     */
    bool interpolateGeometry(T s, GridGeom& out) const {
        if (!geomGrid_.active || geomGrid_.n < 2) return false;
        const double x = (static_cast<double>(s) - geomGrid_.sBegin) *
                         geomGrid_.dsInv;
        if (!(x >= 0.0) || x > static_cast<double>(geomGrid_.n - 1)) {
            return false;
        }
        std::size_t i = static_cast<std::size_t>(x);
        if (i >= geomGrid_.n - 1) i = geomGrid_.n - 2;
        const double f = std::clamp(x - static_cast<double>(i), 0.0, 1.0);
        double tLen = 0.0;
        for (std::size_t d = 0; d < Dim; ++d) {
            out.tangent[d] = geomGrid_.tangent[i][d] * (1.0 - f) +
                             geomGrid_.tangent[i + 1][d] * f;
            out.curvature[d] = geomGrid_.curvature[i][d] * (1.0 - f) +
                               geomGrid_.curvature[i + 1][d] * f;
            out.jounce[d] = geomGrid_.jounce[i][d] * (1.0 - f) +
                            geomGrid_.jounce[i + 1][d] * f;
            tLen += out.tangent[d] * out.tangent[d];
        }
        // Lerp shortens the unit tangent; renormalize so per-axis
        // projections keep the correct direction.
        if (tLen > 1e-24) {
            const double inv = 1.0 / std::sqrt(tLen);
            for (std::size_t d = 0; d < Dim; ++d) out.tangent[d] *= inv;
        }
        out.kappa = geomGrid_.kappa[i] * (1.0 - f) +
                    geomGrid_.kappa[i + 1] * f;
        return true;
    }

    Limits limits_;
    T feedRate_;
    mutable GeometryGrid geomGrid_;
};

} // namespace MotionPlanner::analytical
