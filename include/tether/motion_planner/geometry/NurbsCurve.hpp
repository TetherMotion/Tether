/**
 * @file NurbsCurve.hpp
 * @brief NURBS curve over RVec (runtime dimension 1..5) — new geometry core
 *
 * @details
 * This is the canonical curve representation of the rewritten path-blending
 * stack (plan §4.1): lines are degree-1 curves, arcs are exact rational
 * quadratics, and B-spline/NURBS inputs pass through unchanged.
 *
 * Capabilities:
 * - Exact evaluation by De Boor in homogeneous coordinates.
 * - Parametric derivatives up to order 3 via the quotient rule on the
 *   homogeneous curve (GeometryFoundations.md eq. (G.14)–(G.16)).
 * - Arc-length derivatives (p, T, κ⃗, j⃗) in N-D, eq. (G.18)–(G.21).
 * - Arc length by adaptive 8-point Gauss–Legendre quadrature with error
 *   estimate (eq. (G.24)); degree-1 curves use an exact closed form.
 * - Arc-length inversion s→u by Newton–Raphson bracketed by bisection
 *   (eq. (G.26)); degree-1 curves use an exact closed form.
 * - Exact split at a parameter by knot insertion to full multiplicity,
 *   arc-length trimming, and Bézier decomposition.
 *
 * Thread-safety: NOT thread-safe. Arc-length results are memoized in a
 * mutable per-curve cache, so concurrent queries on one shared curve race.
 * Convention for now: one path (and its curves) per thread.
 *
 * Ownership model (copy-cost restructuring): the geometric data (control
 * points, weights, knots, the constant-channel analysis) AND the lazy
 * arc-length caches live in a shared immutable backing store — copies of
 * a NurbsCurve are reference-count bumps, not deep copies. Curves are
 * immutable after construction by design (no mutators exist), so sharing
 * is semantically invisible; the caches are pure functions of the shared
 * geometry, so they are shared too — one copy's arc-length LUT build
 * serves every copy. SHARPENED THREAD HAZARD: copies now share the cache
 * state — two copies racing on queries from different threads race the
 * same cache. Keep one backing geometry per thread, exactly as before.
 * In exchange, copying a pathful of curves (piece splitting, blending,
 * adapter construction) no longer duplicates control-point vectors and
 * arc-length tables — the dominant measured planning-cost churn.
 *
 * Degenerate inputs are rejected with exceptions (std::invalid_argument /
 * std::domain_error), never undefined behavior.
 *
 * Math reference: (M3) NURBS in homogeneous form, (M4) rational derivatives,
 * (M5) arc-length derivatives up to order 3, (M6) exact circular arcs as
 * rational quadratics, (M7) splitting by knot insertion.
 * See docs/motion/BlendingAlgorithm.md for proofs.
 */
#pragma once

#include "tether/motion_planner/geometry/Vector.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

namespace tether::motion {

/**
 * Arc-length derivatives of a curve at one parameter value.
 * Field validity depends on the requested order:
 * - order 0: position only
 * - order 1: + tangent (unit)
 * - order 2: + curvature vector κ⃗ = d²p/ds²
 * - order 3: + jounce vector j⃗ = d³p/ds³
 */
struct ArcDerivatives {
    RVec position;
    RVec tangent;
    RVec curvature;
    RVec jounce;
};

class NurbsCurve {
public:
    // ========================================================================
    // Construction / validation
    // ========================================================================

    /**
     * @brief Construct a NURBS curve.
     * @param controlPoints n+1 control points, all of the same dimension 1..5
     * @param weights n+1 strictly positive weights
     * @param knots n+p+2 knot values, non-decreasing
     * @param degree curve degree p ≥ 1; requires n+1 ≥ p+1
     * @throws std::invalid_argument on any inconsistency (diagnostic, not UB)
     */
    NurbsCurve(std::vector<RVec> controlPoints, std::vector<double> weights,
               std::vector<double> knots, int degree);

    /**
     * Degree-1 line from a to b; knots {0,0,1,1}, weights {1,1}.
     * @throws std::invalid_argument if a == b (zero-length) or dim mismatch.
     */
    static NurbsCurve fromLine(const RVec& a, const RVec& b);

    /**
     * @brief Exact rational quadratic circular arc.
     *
     * Convention (single, documented): the arc lies in the plane through
     * `center` spanned by the orthonormal vectors `axis1`, `axis2` ⊂ ℝ^dim.
     * Points on the arc satisfy
     *   p(θ) = center + radius·(cos θ·axis1 + sin θ·axis2),
     * θ ∈ [startAngle, startAngle + sweepAngle]  (sweep may be negative).
     *
     * Construction: per span of ≤ maxSpanSweep (default 2π/3, the largest
     * sweep keeping the middle weight cos(span/2) safely nonzero), three
     * control points with middle weight cos(span/2) — exact circle, see
     * GeometryFoundations.md proof P0. Sweeps > maxSpanSweep are split
     * into multiple spans joined with single internal knots (the result
     * is C¹, as the spans lie on one circle). Request a smaller
     * maxSpanSweep when the control points will be lifted into a helix —
     * more spans give a tighter linear-in-angle ramp.
     *
     * @throws std::invalid_argument if radius ≤ 0, sweep == 0, |sweep| > 2π,
     *         maxSpanSweep ≤ 0 or > π, or axis1/axis2 are not orthonormal
     *         (tol 1e-9).
     */
    static NurbsCurve fromArc(const RVec& center, double radius,
                              const RVec& axis1, const RVec& axis2,
                              double startAngle, double sweepAngle,
                              double maxSpanSweep =
                                  2.09439510239319549231 /* 2π/3 */);

    // ========================================================================
    // Properties
    // ========================================================================

    int degree() const noexcept { return g_->degree; }
    std::size_t numControlPoints() const noexcept { return g_->controlPoints.size(); }
    std::size_t dim() const noexcept { return g_->dim; }

    const std::vector<RVec>& controlPoints() const noexcept { return g_->controlPoints; }
    const std::vector<double>& weights() const noexcept { return g_->weights; }
    const std::vector<double>& knots() const noexcept { return g_->knots; }

    /**Parameter domain [knotMin, knotMax]. */
    double knotMin() const noexcept { return g_->knots[g_->degree]; }
    double knotMax() const noexcept { return g_->knots[g_->knots.size() - g_->degree - 1]; }

    RVec startPoint() const { return evaluate(knotMin()); }
    RVec endPoint() const { return evaluate(knotMax()); }

    /**True for degree-1 curves (piecewise-linear; arc length is exact). */
    bool isPolyline() const noexcept { return g_->degree == 1; }

    // ========================================================================
    // Evaluation and derivatives
    // ========================================================================

    /**Evaluate position at u (clamped to the domain). Exact (De Boor). */
    RVec evaluate(double u) const;

    /**
     * @brief Parametric derivative d^kC/du^k at u, order 0..3.
     * Orders above the curve degree return the zero vector.
     * Rational curves: quotient rule on the homogeneous curve,
     * GeometryFoundations.md eq. (G.14)–(G.16).
     */
    RVec derivative(double u, int order) const;

    /**
     * @brief Arc-length derivatives at u (eq. (G.18)–(G.21)).
     * @param u     Parameter on the curve.
     * @param order 0..3, see ArcDerivatives for field validity
     * @throws std::domain_error if order ≥ 1 and |C'(u)| is (near-)zero
     *         (degenerate parameterization — diagnostic, not UB)
     */
    ArcDerivatives arcDerivatives(double u, int order) const;

    // ========================================================================
    // Arc length (lazy, memoized; NOT thread-safe — one path per thread)
    // ========================================================================

    /**Total arc length. Memoized after the first call. */
    double length() const;

    /**
     * Arc length from knotMin() to u (u clamped). Exact for polylines;
     * circular arcs (the fromArc() form, including multi-span
     * sweeps) use the closed-form tangent half-angle map; otherwise the uniform arc-length lookup
     * table is built lazily and only the residual sub-interval is
     * quadrature-integrated — much cheaper than integrating
     * [knotMin, u] on every call.
     */
    double arcLengthTo(double u) const;

    /**
     * @brief Inverse arc length: parameter u with arcLengthTo(u) == s.
     * Closed form for polylines and detected circular arcs; otherwise
     * Newton–Raphson on f(u) = arcLengthTo(u) − s with ds/du = |C'(u)|,
     * bracketed by bisection on [knotMin, knotMax] (monotone, eq. (G.26)).
     * The starting u is seeded from the arc-length lookup table, so
     * convergence typically takes one iteration.
     * s is clamped to [0, length()].
     * @throws std::domain_error on a zero-length curve.
     */
    double invertLength(double s) const;

    /**
     * Number of adaptive-quadrature integrations performed on this curve
     * (test/diagnostic counter proving laziness: 0 for pure line curves).
     */
    std::size_t arcLengthComputationCount() const noexcept {
        return g_->arcLengthComputations;
    }

    /**Approximate memory footprint in bytes (object + heap), for tests. */
    std::size_t estimatedMemoryBytes() const noexcept;

    // ========================================================================
    // Exact parameter operations
    // ========================================================================

    /**
     * @brief Split the curve at parameter u into [left, right] sub-curves.
     * Exact: u is knot-inserted to multiplicity == degree (closed form);
     * both halves share the junction control point bitwise. u is clamped
     * strictly inside the domain; splitting at a domain end returns
     * {*this-clipped, degenerate} — instead, callers should clamp u to the
     * open interval (knotMin, knotMax); out-of-range u throws.
     * @throws std::invalid_argument if u is outside the open domain.
     */
    std::pair<NurbsCurve, NurbsCurve> split(double u) const;

    /**
     * Arc-length trim: sub-curve between lengths s0 ≤ s1 (clamped to
     * [0, length()]). Exact up to the invertLength tolerance.
     */
    NurbsCurve trim(double s0, double s1) const;

    /**
     * Decompose into single-span Bézier pieces (exact knot insertion).
     * Each piece has knots {a×(p+1), b×(p+1)} and p+1 control points.
     */
    std::vector<NurbsCurve> bezierDecompose() const;

    /**
     * @brief Split the curve at interior tangent discontinuities.
     *
     * Detection is exact: the curve is Bézier-decomposed (closed-form knot
     * insertion) and at every span join the end/start tangent directions
     * are compared. Rational end tangents run along the control-polygon
     * edges (the weights scale magnitude, not direction), so no numerical
     * differentiation is involved. A join whose tangent angle has
     * sin(half-angle) >= @p sinHalfThetaEps is a hard corner.
     *
     * The result is a sequence of clamped multi-span pieces whose
     * concatenation reproduces this curve EXACTLY: pieces are reassembled
     * directly from the Bézier control net (full-multiplicity joins), no
     * re-fitting or approximation is involved. Interior joins smoother
     * than the threshold stay inside their piece — the pieces are the
     * maximal C1-continuous runs of the curve.
     *
     * Returns {*this} (representation preserved bitwise, including any
     * circular-arc detection) when no discontinuity is found, so the
     * common smooth case costs one decomposition and nothing else.
     *
     * The default threshold separates floating-point noise (~1e-12 for
     * exactly-constructed C1 joins) from physical tangent jumps: even a
     * shallow bed-mesh slope break of 1e-4 rad has sin(half-angle)
     * ~5e-5, five orders of magnitude above the noise floor.
     */
    std::vector<NurbsCurve> splitAtTangentDiscontinuities(
        double sinHalfThetaEps = 1e-9) const;

private:
    // Homogeneous control point: (w·P, w) with dim+1 components.
    // Capacity is the axis ceiling plus the homogeneous weight channel —
    // a smaller cap is silent de Boor stack corruption.
    struct HomPoint {
        double c[RVec::kMaxDim + 1]; // c[0..dim-1] = w·P, c[dim] = w
    };

    int findSpan(double u) const;
    int knotMultiplicity(double u) const;
    NurbsCurve insertKnot(double u) const;

    /**De Boor in homogeneous coordinates; returns (w·C, w). */
    HomPoint evaluateHomogeneous(double u) const;

    /**
     * All parametric derivatives of the homogeneous curve up to order k
     * (Piegl & Tiller A2.3 basis derivatives applied to (w·P, w)).
     * out[kk][0..dim] = d^kk/du^kk (w·C, w); kk = 0..k (capped at degree).
     */
    void homogeneousDerivatives(double u, int k, std::vector<HomPoint>& out) const;

    /**
     * Allocation-free overload writing k+1 entries into caller storage.
     * Preferred on hot query paths; the vector overload delegates here.
     */
    void homogeneousDerivatives(double u, int k, HomPoint* out) const;

    double clampToDomain(double u) const;

    // Degree-1 exact arc-length helpers.
    double polylineArcLengthTo(double u) const;
    double polylineInvertLength(double s) const;

    /**
     * Lazily detect the circular-arc form emitted by fromArc(): degree
     * 2, independent rational-quadratic spans, symmetric endpoint/shoulder
     * weights, and uniform full-multiplicity internal knots. For such
     * curves the tangent half-angle is linear in each span's Bézier
     * parameter, so arc length and its inverse are closed form — detection
     * verifies circularity and the angle map numerically and rejects
     * anything else (which keeps the quadrature path).
     * circArcState_: 0 = unchecked, 1 = circular, -1 = not circular.
     * Only scalars are kept: with θ(t) = halfSweep + 2·atan((2t−1)·k)
     * and s = r·θ, neither the center nor the in-plane frame is needed
     * after detection (keeps per-object overhead small).
     */
    struct CircArcParams {
        double radius = 0.0;
        double halfSweep = 0.0;  // sweep/2 (mid-arc angle in the frame)
        double tanQuarter = 0.0; // tan(sweep/4)
        double uMin = 0.0;
        double uMax = 1.0;
        int numSpans = 1;
    };
    void ensureCircularArc() const;

    // Adaptive 8-point Gauss–Legendre with subdivision error estimate.
    double quadrature(double a, double b, double tol) const;
    double quadratureRecursive(double a, double b, double tol, int depth) const;
    double gaussLegendre8(double a, double b) const;
    double speed(double u) const;

    /**
     * Build the uniform-parameter arc-length lookup table on first use.
     * `lutU_` is a uniform grid over [knotMin, knotMax]; `lutS_` is the
     * cumulative arc length at each grid point, computed by per-interval
     * quadrature at a tolerance tightened in proportion to the interval
     * count. `lutTol_` is the per-interval tolerance, reused for the
     * residual interval in arcLengthTo().
     */
    void ensureArcLengthLut() const;

    /**
     * Shared immutable geometry backing. Everything in here is written
     * only during construction and is effectively const thereafter — the
     * class exposes no mutators, so copies may share it safely. The lazy
     * caches are mutable members because they are pure functions of the
     * immutable geometry; sharing them across copies is semantically
     * transparent (and avoids duplicating the arc-length LUT build).
     */
    struct GeometryData {
        std::vector<RVec> controlPoints;
        std::vector<double> weights;
        std::vector<double> knots;
        int degree = 0;
        std::size_t dim = 0;

        // Constant-channel analysis, computed once at construction. A
        // channel is "constant" when every control point carries the same
        // value in it — exactly the embedding pattern of axes that are
        // stationary through the curve. Its spatial value is the constant
        // everywhere and every derivative contribution is exactly zero,
        // so evaluation hot loops iterate only the moving channels. This
        // is exact, not approximate; it is what makes full-dimensional
        // axis-space embedding affordable when the machine dimension
        // exceeds the actively moving axes. Bitwise-equality detection is
        // deliberately strict: near-constant channels simply do not
        // participate in the optimization.
        std::array<double, RVec::kMaxDim> constantValue{};
        std::array<std::uint8_t, RVec::kMaxDim> movingChannels{};
        std::uint8_t numMoving = 0;
        // isConstant(c) <=> c not in movingChannels[0, numMoving)
        std::array<bool, RVec::kMaxDim> channelConstant{};

        // Lazy arc-length cache (mutable; not thread-safe by design).
        mutable double cachedLength = -1.0; // < 0 means "not computed"
        mutable std::size_t arcLengthComputations = 0;
        mutable std::vector<double> lutU;
        mutable std::vector<double> lutS;
        /// Inverse derivative du/ds at each LUT grid point. Used only to
        /// construct a cubic-Hermite Newton seed; the Newton/bracket
        /// polish remains the exact inversion step.
        mutable std::vector<double> lutDuDs;
        mutable double lutTol = 0.0;
        // Exact point-query memoization. Keys/values are bitwise results of
        // the deterministic quadrature/inversion routines below — never
        // interpolation or tolerance relaxation. Lazily allocated: lines
        // and circular arcs never reach quadrature, so their closed-form
        // fast paths must not pay any cache footprint (huge-path memory is
        // regression-tested per piece).
        struct PointCaches {
            std::unordered_map<double, double> arcLengthTo;
            std::unordered_map<double, double> invertLength;
        };
        mutable std::unique_ptr<PointCaches> pointCaches;
        mutable int circArcState = 0;
        mutable CircArcParams circArc{};
    };
    std::shared_ptr<GeometryData> g_;
};

} // namespace tether::motion
