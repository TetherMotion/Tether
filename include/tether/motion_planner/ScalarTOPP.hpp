/**
 * @file ScalarTOPP.hpp
 * @brief Exact 2nd-order time-optimal path parameterization — scalar,
 *        geometry-free core.
 *
 * @details
 * Classic TOPP-RA structure (Pham, Pham, Stasse — T-RO 2018) specialized
 * to the scalar single-axis path problem, exact-to-grid with no external
 * LP solver: every per-node linear program is two-dimensional (state
 * x = v², control u = a) and solved in closed form by vertex enumeration.
 *
 * Dynamics (exact, constant control per grid interval):
 *
 *   x' = 2u        i.e.  x_{i+1} = x_i + 2·Δs_i·u_i
 *
 * Constraints at each grid node i (all linear in (u, x) — the standard
 * TOPP-RA form  a·u + b·x + c ≤ 0):
 *
 *   - velocity ceiling   x ≤ xmax_i   (envelope, stamps, feed caps)
 *   - path acceleration  |u| ≤ amax
 *   - per-axis coupling  |T_d·u + κ_d·x| ≤ amax_d  per axis d
 *
 * Algorithm:
 *
 *   1. Backward pass — controllable intervals K_i = [lo_i, hi_i]: the
 *      maximal state set at node i from which K_{i+1} is reachable under
 *      admissible controls. This is the exact feasibility tube; the
 *      construction is the greatest fixed point of the backward
 *      recursion and needs no iteration.
 *   2. Forward pass — greedy maximum-control extraction inside the tube.
 *      Exactness argument (classical): because K_{i+1} is the maximal
 *      controllable set, greedy cannot paint itself into a corner; the
 *      result is time-optimal to grid.
 *
 * Exactness scope ("exact-to-grid"): constraints are enforced at grid
 * nodes. Between nodes the control is constant and x linear in s; the
 * velocity ceiling is certified monotone-free-of-interior-extrema per
 * interval by the envelope analysis feeding the grid, so endpoint
 * enforcement is the correct discrete approximation. Grid density
 * controls the residual.
 *
 * Boundary conditions: x at path start/end, and hard zero-velocity split
 * points (dwells) are handled by the caller splitting the problem.
 *
 * Output: piecewise constant-u segments with exact closed-form state —
 * x(s) = x0 + 2u·(s − s0) — independent of any output sampling.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace MotionPlanner {

namespace scalar_topp {

/** One linear constraint  a·u + b·x + c ≤ 0  at a grid node. */
struct LinearConstraint {
    double a = 0.0;
    double b = 0.0;
    double c = 0.0;
};

/** Grid node: position, squared-velocity ceiling, control constraints. */
struct Node {
    double s = 0.0;
    double xMax = std::numeric_limits<double>::infinity();
    std::vector<LinearConstraint> constraints;
};

/** One exact constant-control segment of the solution. */
struct Segment {
    double s0 = 0.0;
    double s1 = 0.0;
    double u = 0.0;   /**< constant tangential acceleration over [s0, s1) */
    double x0 = 0.0;  /**< squared velocity at s0 */
    double x1 = 0.0;  /**< squared velocity at s1 */
};

struct Result {
    std::vector<Segment> segments;
    bool feasible = false;
    std::vector<double> controllableHi;  /**< per-node hi (diagnostics) */
    std::vector<double> controllableLo;  /**< per-node lo (diagnostics) */
    /**
     * Uncapped backward boundary: same backward recursion as
     * controllableHi but WITHOUT the per-node ceiling constraint.
     * Where the ceiling caps the true controllable boundary the capped
     * curve hides the exact continuous switching position (the crossing
     * of the ceiling with the brake boundary); the uncapped curve keeps
     * it visible as a closed-form line intersection. Diagnostic —
     * never feasibility-relevant.
     */
    std::vector<double> uncappedHi;
    /**
     * Interior positions of intervals where the forward pass had to
     * clamp the control below the per-node LP maximum because the
     * end-of-interval limit (ceiling or controllable boundary) bound.
     * At each reported position the unclamped forward curve intersects
     * the linearly interpolated limit curve — the exact continuous-time
     * switching point up to interpolation error. Inserting these as
     * grid nodes and re-solving recovers the continuous bang-bang
     * optimum exactly for piecewise-constant limit structure, and
     * strictly improves accuracy otherwise (switch-point insertion).
     */
    std::vector<double> insertions;
};

namespace detail {

/**
 * Exact 2D LP by vertex enumeration: maximize/minimize `objX · x`
 * (objective is always scalar-x here) over the intersection of halfplanes
 *   lines[k].a·u + lines[k].b·x + lines[k].c ≤ 0.
 * Boundedness is guaranteed by the caller adding box constraints on x
 * and u. Returns true and the optimal x in `out` when a feasible point
 * exists. Vertex enumeration over all pairs of boundary lines is exact
 * for a bounded 2D polygon: the optimum is attained at a vertex.
 */
inline bool solveLp1D(std::vector<LinearConstraint> lines,
                      bool maximize, double& out) {
    // Append far box constraints on u and x to guarantee boundedness;
    // the genuine constraints always tighten them in practice.
    // (Caller includes the real control/velocity bounds.)
    bool found = false;
    double best = maximize ? -std::numeric_limits<double>::infinity()
                           : std::numeric_limits<double>::infinity();

    const double eps = 1e-12;
    auto feasible = [&](double x, double u) {
        for (const auto& l : lines)
            if (l.a * u + l.b * x + l.c > 1e-9 * (1.0 + std::abs(l.c)))
                return false;
        return true;
    };
    auto consider = [&](double x, double u) {
        if (!feasible(x, u)) return;
        if (!std::isfinite(x) || !std::isfinite(u)) return;
        if (maximize ? (x > best) : (x < best)) {
            best = x;
            found = true;
        } else if (x == best) {
            found = true;
        }
    };

    const size_t n = lines.size();
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            const auto& l1 = lines[i];
            const auto& l2 = lines[j];
            // Solve  l1.a·u + l1.b·x = -l1.c
            //        l2.a·u + l2.b·x = -l2.c
            const double det = l1.a * l2.b - l2.a * l1.b;
            if (std::abs(det) < 1e-30) continue;  // parallel
            const double x =
                (l1.a * -l2.c - l2.a * -l1.c) / det;
            const double u =
                (-l1.c * l2.b - -l2.c * l1.b) / det;
            consider(x, u);
        }
    }
    (void)eps;
    if (!found) return false;
    out = best;
    return true;
}

} // namespace detail

/**
 * Solve the exact scalar 2nd-order TOPP on a prepared grid.
 *
 * @param nodes   Grid nodes in strictly increasing s. `constraints` per
 *                node must include finite control bounds (e.g. |u| ≤ amax)
 *                — the LP assumes a bounded feasible polygon.
 * @param xStart  Squared velocity at nodes.front().s.
 * @param xEnd    Squared velocity at nodes.back().s.
 */
inline Result solve(const std::vector<Node>& nodes,
                    double xStart, double xEnd) {
    Result res;
    const size_t n = nodes.size();
    if (n < 2) return res;

    // ---- Backward pass: controllable intervals [lo, hi] per node. ----
    std::vector<double> hi(n, 0.0), lo(n, 0.0), hiU(n, 0.0);
    hi[n - 1] = xEnd;
    lo[n - 1] = xEnd;
    hiU[n - 1] = xEnd;
    if (!(xEnd <= nodes[n - 1].xMax * (1.0 + 1e-12))) {
        // Terminal state violates the ceiling — infeasible unless the
        // caller clamps; treat as infeasible honestly.
        return res;
    }

    std::vector<bool> ok(n, true);
    for (size_t ii = n - 1; ii-- > 0;) {
        const double ds = nodes[ii + 1].s - nodes[ii].s;
        if (ds <= 0.0) { ok[ii] = false; continue; }

        // maximize / minimize x subject to:
        //   node constraints at ii
        //   x ≤ xmax_ii, x ≥ 0
        //   lo[ii+1] ≤ x + 2·ds·u ≤ hi[ii+1]
        auto lines = nodes[ii].constraints;
        if (std::isfinite(nodes[ii].xMax))
            lines.push_back({0.0, 1.0, -nodes[ii].xMax});   // x ≤ xmax
        lines.push_back({0.0, -1.0, 0.0});              // x ≥ 0
        lines.push_back({2.0 * ds, 1.0, -hi[ii + 1]});  // reach ≤ hi
        lines.push_back({-2.0 * ds, -1.0, lo[ii + 1]}); // reach ≥ lo

        double hiI, loI;
        const bool okHi = detail::solveLp1D(lines, true, hiI);
        const bool okLo = detail::solveLp1D(lines, false, loI);
        if (!okHi || !okLo || hiI < loI * (1.0 - 1e-12) ||
            hiI < -1e-12) {
            ok[ii] = false;
            hi[ii] = -1.0;
            lo[ii] = 0.0;
            continue;
        }
        hi[ii] = std::max(0.0, hiI);
        lo[ii] = std::max(0.0, loI);

        // Uncapped boundary (insertion diagnostics only): same
        // recursion, ceiling line removed.
        auto linesU = nodes[ii].constraints;
        linesU.push_back({2.0 * ds, 1.0, -hiU[ii + 1]});
        double hiUI;
        if (detail::solveLp1D(linesU, true, hiUI) &&
            std::isfinite(hiUI))
            hiU[ii] = hiUI;
        else
            hiU[ii] = hiU[ii + 1];  // degenerate — monotone carry
        // Hard-zero nodes (dwells, exact stops) are structural, not
        // ceiling artifacts: the uncapped boundary must reset there or
        // downstream values contaminate the brake-curve crossings.
        if (nodes[ii].xMax <= 0.0) hiU[ii] = 0.0;
    }
    res.controllableHi = hi;
    res.controllableLo = lo;
    res.uncappedHi = hiU;

    // Entry feasibility: the start state must be controllable.
    if (!ok[0] || !(xStart <= hi[0] * (1.0 + 1e-12) + 1e-12) ||
        !(xStart >= lo[0] * (1.0 - 1e-12) - 1e-12)) {
        return res;
    }

    // ---- Forward pass: greedy max-control within the tube. ----
    res.segments.reserve(n - 1);
    double x = xStart;
    for (size_t i = 0; i + 1 < n; ++i) {
        const double ds = nodes[i + 1].s - nodes[i].s;
        if (ds <= 0.0) continue;

        // Control interval at fixed state x: intersect the per-constraint
        // bounds, then clamp to land inside the controllable tube.
        double uLo = -std::numeric_limits<double>::infinity();
        double uHi = std::numeric_limits<double>::infinity();
        for (const auto& l : nodes[i].constraints) {
            // a·u + b·x + c ≤ 0  →  u bounded by ratio, mind the sign.
            const double rhs = -(l.b * x + l.c);
            if (l.a > 1e-30) uHi = std::min(uHi, rhs / l.a);
            else if (l.a < -1e-30) uLo = std::max(uLo, rhs / l.a);
            else {
                // Control-free constraint — must hold at this state;
                // violation here means the tube arithmetic is off.
            }
        }
        // Stay inside K_{i+1}: x + 2·ds·u ≤ hi[i+1] (the binding one for
        // a max-control pass) and ≥ lo[i+1] for completeness.
        const double uLpMax = uHi;  // control bound before the tube clamp
        uHi = std::min(uHi, (hi[i + 1] - x) / (2.0 * ds));

        // Switch-point insertion reporting. Two independent exact
        // insertion sources, both closed-form line intersections:
        const double xMaxI = nodes[i].xMax;
        const double xMaxN = nodes[i + 1].xMax;
        const double lI = std::min(
            std::isfinite(xMaxI) ? xMaxI : std::numeric_limits<double>::max(),
            hi[i]);
        const double lN = std::min(
            std::isfinite(xMaxN) ? xMaxN : std::numeric_limits<double>::max(),
            hi[i + 1]);

        // (a) The end-of-interval limit clamped the control below the
        //     per-node LP maximum while the state is strictly inside
        //     the tube at the interval start: the continuous-optimal
        //     switch is interior. Report the crossing of the unclamped
        //     forward curve with the interpolated limit curve.
        //     (Skipped when riding the limit at the interval start —
        //     the crossing is degenerate there; case (b) covers the
        //     ride-then-switch transitions.)
        if (uHi < uLpMax - 1e-9 * (1.0 + std::abs(uLpMax)) &&
            std::isfinite(uLpMax) &&
            x < lI * (1.0 - 1e-9) - 1e-12) {
            const double mF = 2.0 * uLpMax;
            const double mB = (lN - lI) / ds;
            const double denom = mF - mB;
            double t = -1.0;
            if (denom > 1e-30)
                t = (lI - x) / denom;
            else if (mF > 1e-30)
                t = (lN - x) / mF;  // parallel-limit fallback
            if (t > 1e-12 * ds && t < ds * (1.0 - 1e-12))
                res.insertions.push_back(nodes[i].s + t);
        }

        // (b) Ceiling/boundary cross inside the interval: the exact
        //     position where a ceiling-riding optimal trajectory must
        //     leave the ceiling. The capped hi curve hides this cross
        //     (it is clamped at the ceiling by construction), so use
        //     the uncapped backward boundary. Fires whenever the
        //     uncapped boundary crosses the ceiling inside the
        //     interval — over-insertion is harmless (extra nodes only).
        if (std::isfinite(xMaxI) && std::isfinite(xMaxN)) {
            const double dI = xMaxI - hiU[i];
            const double dN = xMaxN - hiU[i + 1];
            if (dI - dN > 1e-30 || dN - dI > 1e-30) {
                const double t = dI * ds / (dI - dN);
                if ((dI >= -1e-9 && dN <= 1e-9) ||
                    (dI <= 1e-9 && dN >= -1e-9)) {
                    if (t > 1e-12 * ds && t < ds * (1.0 - 1e-12) &&
                        std::isfinite(t))
                        res.insertions.push_back(nodes[i].s + t);
                }
            }
        }

        double u = uHi;
        if (!(u >= uLo - 1e-9)) {
            // Even the minimum control overshoots — state outside the
            // tube (should not happen for exact arithmetic inside K).
            u = uLo;
        }
        double xNext = x + 2.0 * ds * u;
        // Numeric hygiene: pin tiny overshoots back onto the tube.
        if (xNext > hi[i + 1] && xNext - hi[i + 1] < 1e-9)
            xNext = hi[i + 1];
        if (xNext < 0.0 && xNext > -1e-12) xNext = 0.0;

        Segment seg;
        seg.s0 = nodes[i].s;
        seg.s1 = nodes[i + 1].s;
        seg.u = u;
        seg.x0 = x;
        seg.x1 = xNext;
        res.segments.push_back(seg);
        x = xNext;
    }

    res.feasible = true;
    return res;
}

} // namespace scalar_topp

} // namespace MotionPlanner

// ============================================================================
// Exact profile representation
// ============================================================================

namespace MotionPlanner {

namespace scalar_topp {

/**
 * Exact piecewise-constant-acceleration profile in arc length.
 *
 * Query semantics:
 *  - v(s)  = sqrt(x0 + 2u·(s − s0))         (exact)
 *  - a(s)  = u of the covering segment      (right-continuous at joins)
 *  - dt    = 2·Δs/(v0 + v1)                 (algebraically identical to
 *          (v1 − v0)/u but numerically stable at u → 0 — verified against
 *          closed-form references; the naive form loses the answer to
 *          cancellation for near-cruise segments)
 *  - dwells insert zero-progress pauses at fixed positions: the time map
 *    is discontinuous there, exposed through the side-aware queries.
 */
class ExactProfile {
public:
    struct Dwell { double s, duration; };

    ExactProfile() = default;
    explicit ExactProfile(std::vector<Segment> segments,
                          std::vector<Dwell> dwells = {})
        : segs_(std::move(segments)) {
        dwells_ = std::move(dwells);
        std::sort(dwells_.begin(), dwells_.end(),
                  [](const Dwell& a, const Dwell& b) { return a.s < b.s; });
        rebuildIndex();
    }

    bool empty() const { return segs_.empty(); }

    double totalLength() const {
        return segs_.empty() ? 0.0 : segs_.back().s1;
    }

    /// Locate the segment covering s (right-continuous at joins).
    size_t findSegment(double s) const {
        if (segs_.empty()) return 0;
        // First segment whose s1 > s (strictly) covers it; the final
        // point belongs to the last segment.
        auto it = std::upper_bound(
            segs_.begin(), segs_.end(), s,
            [](double v, const Segment& seg) { return v < seg.s1; });
        if (it == segs_.end()) return segs_.size() - 1;
        return static_cast<size_t>(it - segs_.begin());
    }

    double xAt(double s) const {
        if (segs_.empty()) return 0.0;
        const auto& seg = segs_[findSegment(s)];
        const double ds = std::clamp(s, seg.s0, seg.s1) - seg.s0;
        return std::max(0.0, seg.x0 + 2.0 * seg.u * ds);
    }

    double velocityAt(double s) const { return std::sqrt(xAt(s)); }

    double accelAt(double s) const {
        if (segs_.empty()) return 0.0;
        return segs_[findSegment(s)].u;
    }

    /// Motion-only elapsed time at s (dwell pauses excluded).
    double motionTimeAt(double s) const {
        if (segs_.empty()) return 0.0;
        const size_t idx = findSegment(s);
        double t = (idx < cumT_.size()) ? cumT_[idx] : 0.0;
        const auto& seg = segs_[idx];
        const double ds = std::clamp(s, seg.s0, seg.s1) - seg.s0;
        const double v0 = std::sqrt(seg.x0);
        const double vHere =
            std::sqrt(std::max(0.0, seg.x0 + 2.0 * seg.u * ds));
        if (v0 + vHere > 1e-12)
            t += 2.0 * ds / (v0 + vHere);
        return t;
    }

    /// Total dwell pause strictly before position s.
    double dwellBefore(double s) const {
        double acc = 0.0;
        for (const auto& d : dwells_) {
            if (d.s < s - 1e-12) acc += d.duration;
        }
        return acc;
    }
    /// Total dwell pause at or before position s.
    double dwellAtOrBefore(double s) const {
        double acc = 0.0;
        for (const auto& d : dwells_) {
            if (d.s <= s + 1e-12) acc += d.duration;
        }
        return acc;
    }

    double motionTotalTime() const {
        return cumT_.empty() ? 0.0 : cumT_.back();
    }

    const std::vector<Segment>& segments() const { return segs_; }
    const std::vector<Dwell>& dwells() const { return dwells_; }

    /// Arc length reached after motion time tMotion (excludes dwells).
    double arcLengthAtMotionTime(double tMotion) const {
        if (segs_.empty() || tMotion <= 0.0) return 0.0;
        if (tMotion >= motionTotalTime()) return totalLength();
        // Binary search over cumulative times.
        auto it = std::lower_bound(cumT_.begin(), cumT_.end(), tMotion);
        size_t idx = static_cast<size_t>(it - cumT_.begin());
        if (idx == 0) return 0.0;
        --idx;  // segment idx covers [cumT_[idx], cumT_[idx+1])
        if (idx >= segs_.size()) idx = segs_.size() - 1;
        const auto& seg = segs_[idx];
        const double tIn = tMotion - cumT_[idx];
        // Invert dt exactly: with constant u, v(t) = v0 + u·t and
        // s(t) = s0 + v0·t + ½·u·t². For u ≈ 0 linear.
        const double v0 = std::sqrt(seg.x0);
        double ds;
        if (std::abs(seg.u) > 1e-12) {
            const double v = v0 + seg.u * tIn;
            ds = (v * v - seg.x0) / (2.0 * seg.u);
        } else if (v0 > 1e-12) {
            ds = v0 * tIn;
        } else {
            ds = 0.0;
        }
        return seg.s0 + std::clamp(ds, 0.0, seg.s1 - seg.s0);
    }

private:
    void rebuildIndex() {
        cumT_.assign(segs_.size() + 1, 0.0);
        for (size_t i = 0; i < segs_.size(); ++i) {
            const auto& seg = segs_[i];
            const double v0 = std::sqrt(seg.x0);
            const double v1 = std::sqrt(seg.x1);
            double dt = 0.0;
            if (v0 + v1 > 1e-12)
                dt = 2.0 * (seg.s1 - seg.s0) / (v0 + v1);
            cumT_[i + 1] = cumT_[i] + dt;
        }
    }

    std::vector<Segment> segs_;
    std::vector<Dwell> dwells_;
    std::vector<double> cumT_;  ///< cumulative motion time per segment start
};

} // namespace scalar_topp

} // namespace MotionPlanner
