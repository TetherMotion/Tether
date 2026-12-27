/**
 * @file NurbsCurve.cpp
 * @brief Implementation of tether::motion::NurbsCurve (see header for docs).
 *
 * Equation numbers (G.x) refer to docs/motion/GeometryFoundations.md.
 */

#include "tether/motion_planner/geometry/NurbsCurve.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <cstdlib>

namespace {

bool nurbsPointCacheDisabled() {
    static const bool disabled = std::getenv("TETHER_DISABLE_NURBS_POINT_CACHE") != nullptr;
    return disabled;
}

} // namespace

#include <string>

namespace tether::motion {

namespace {

constexpr double kPi = 3.14159265358979323846;

// 8-point Gauss–Legendre nodes/weights on [-1, 1] ( Abramowitz & Stegun ).
constexpr double kGLNodes[4] = {0.18343464249564980, 0.52553240991632899,
                                0.79666647741362674, 0.96028985649753623};
constexpr double kGLWeights[4] = {0.36268378337836198, 0.31370664587788729,
                                  0.22238103445337448, 0.10122853629037626};

} // namespace

// ============================================================================
// Construction / validation
// ============================================================================

NurbsCurve::NurbsCurve(std::vector<RVec> controlPoints,
                       std::vector<double> weights,
                       std::vector<double> knots, int degree)
    : g_(std::make_shared<GeometryData>()) {
    g_->controlPoints = std::move(controlPoints);
    g_->weights = std::move(weights);
    g_->knots = std::move(knots);
    g_->degree = degree;
    g_->dim = 0;
    if (g_->controlPoints.empty()) {
        throw std::invalid_argument("NurbsCurve: no control points");
    }
    if (degree < 1) {
        throw std::invalid_argument("NurbsCurve: degree must be >= 1");
    }
    if (g_->controlPoints.size() < static_cast<std::size_t>(degree) + 1) {
        throw std::invalid_argument(
            "NurbsCurve: need at least degree+1 control points");
    }
    g_->dim = g_->controlPoints[0].dim();
    if (g_->dim < 1 || g_->dim > RVec::kMaxDim) {
        throw std::invalid_argument("NurbsCurve: control point dim must be 1..5");
    }
    for (const RVec& p : g_->controlPoints) {
        if (p.dim() != g_->dim) {
            throw std::invalid_argument(
                "NurbsCurve: control point dimension mismatch");
        }
    }
    if (g_->weights.size() != g_->controlPoints.size()) {
        throw std::invalid_argument(
            "NurbsCurve: weights size must equal number of control points");
    }
    for (double w : g_->weights) {
        if (!(w > 0.0) || !std::isfinite(w)) {
            throw std::invalid_argument(
                "NurbsCurve: weights must be positive and finite");
        }
    }
    if (g_->knots.size() != g_->controlPoints.size() + static_cast<std::size_t>(degree) + 1) {
        throw std::invalid_argument(
            "NurbsCurve: knot vector size must be n + p + 2");
    }
    for (std::size_t i = 1; i < g_->knots.size(); ++i) {
        if (g_->knots[i] < g_->knots[i - 1]) {
            throw std::invalid_argument(
                "NurbsCurve: knot vector must be non-decreasing");
        }
        if (!std::isfinite(g_->knots[i])) {
            throw std::invalid_argument("NurbsCurve: knots must be finite");
        }
    }
    if (knotMax() <= knotMin()) {
        throw std::invalid_argument("NurbsCurve: empty parameter domain");
    }

    // Constant-channel analysis: a channel is constant when all control
    // points agree in it. See the member documentation in the header —
    // stationary embedded axes hit this exactly.
    g_->channelConstant.fill(true);
    g_->numMoving = 0;
    for (std::size_t c = 0; c < g_->dim; ++c) {
        const double v0 = g_->controlPoints[0].unchecked(c);
        g_->constantValue[c] = v0;
        bool constant = true;
        for (std::size_t i = 1; i < g_->controlPoints.size(); ++i) {
            if (g_->controlPoints[i].unchecked(c) != v0) {
                constant = false;
                break;
            }
        }
        g_->channelConstant[c] = constant;
        if (!constant) {
            g_->movingChannels[g_->numMoving++] = static_cast<std::uint8_t>(c);
        }
    }
}

NurbsCurve NurbsCurve::fromLine(const RVec& a, const RVec& b) {
    if (a.dim() != b.dim()) {
        throw std::invalid_argument("NurbsCurve::fromLine: dim mismatch");
    }
    if (a == b) {
        throw std::invalid_argument("NurbsCurve::fromLine: zero-length line");
    }
    return NurbsCurve({a, b}, {1.0, 1.0}, {0.0, 0.0, 1.0, 1.0}, 1);
}

NurbsCurve NurbsCurve::fromArc(const RVec& center, double radius,
                               const RVec& axis1, const RVec& axis2,
                               double startAngle, double sweepAngle,
                               double maxSpanSweep) {
    const std::size_t d = center.dim();
    if (axis1.dim() != d || axis2.dim() != d) {
        throw std::invalid_argument("NurbsCurve::fromArc: dim mismatch");
    }
    if (!(radius > 0.0) || !std::isfinite(radius)) {
        throw std::invalid_argument("NurbsCurve::fromArc: radius must be > 0");
    }
    if (sweepAngle == 0.0 || std::abs(sweepAngle) > 2.0 * kPi + 1e-12) {
        throw std::invalid_argument(
            "NurbsCurve::fromArc: sweep must be non-zero, |sweep| <= 2*pi");
    }
    const double tol = 1e-9;
    if (std::abs(axis1.norm() - 1.0) > tol || std::abs(axis2.norm() - 1.0) > tol ||
        std::abs(axis1.dot(axis2)) > tol) {
        throw std::invalid_argument(
            "NurbsCurve::fromArc: axis1/axis2 must be orthonormal");
    }

    // One span covers at most maxSpanSweep (default 120° = 2π/3): the
    // middle weight is cos(span/2), which stays safely away from 0
    // (cos(60°) = 0.5). At 180° the weight would be cos(90°) ≈ 0 —
    // numerically degenerate, hence the π cap.
    if (!(maxSpanSweep > 0.0) || maxSpanSweep > kPi) {
        throw std::invalid_argument(
            "NurbsCurve::fromArc: maxSpanSweep must be in (0, pi]");
    }
    const int nSpans =
        std::max(1, static_cast<int>(std::ceil(std::abs(sweepAngle) / maxSpanSweep)));
    const double spanSweep = sweepAngle / nSpans;
    const double half = spanSweep / 2.0;
    const double w = std::cos(half); // middle weight, proof P0
    const double invCosHalf = 1.0 / w;

    std::vector<RVec> cps;
    std::vector<double> wts;
    cps.reserve(2 * nSpans + 1);
    wts.reserve(2 * nSpans + 1);

    for (int s = 0; s < nSpans; ++s) {
        const double a0 = startAngle + s * spanSweep;
        const double a1 = a0 + half;
        const double a2 = a0 + spanSweep;

        const RVec onCircle0 =
            center + (axis1 * std::cos(a0) + axis2 * std::sin(a0)) * radius;
        const RVec shoulder =
            center + (axis1 * std::cos(a1) + axis2 * std::sin(a1)) *
                         (radius * invCosHalf);
        const RVec onCircle2 =
            center + (axis1 * std::cos(a2) + axis2 * std::sin(a2)) * radius;

        if (s == 0) {
            cps.push_back(onCircle0);
            wts.push_back(1.0);
        }
        cps.push_back(shoulder);
        wts.push_back(w);
        cps.push_back(onCircle2);
        wts.push_back(1.0);
    }

    // Clamped knot vector with full-multiplicity (p=2) internal knots: each
    // span is an independent rational-quadratic Bézier. The spans lie on one
    // circle, so they meet with G¹ continuity (same tangent direction and
    // curvature) even though the parameterization is C⁰ at the junctions.
    // Knot count: (p+1) + (nSpans-1)·p + (p+1) = 2·nSpans + 4 = n + p + 2. ✓
    std::vector<double> knots = {0.0, 0.0, 0.0};
    for (int i = 1; i < nSpans; ++i) {
        const double k = static_cast<double>(i) / nSpans;
        knots.push_back(k);
        knots.push_back(k); // full multiplicity p = 2
    }
    knots.insert(knots.end(), {1.0, 1.0, 1.0});

    return NurbsCurve(std::move(cps), std::move(wts), std::move(knots), 2);
}

// ============================================================================
// Span finding / domain helpers
// ============================================================================

int NurbsCurve::findSpan(double u) const {
    // Piegl & Tiller, The NURBS Book, Algorithm A2.1.
    const int n = static_cast<int>(g_->controlPoints.size()) - 1;
    if (u >= g_->knots[n + 1]) return n;
    if (u <= g_->knots[g_->degree]) return g_->degree;

    int low = g_->degree;
    int high = n + 1;
    int mid = (low + high) / 2;
    while (u < g_->knots[mid] || u >= g_->knots[mid + 1]) {
        if (u < g_->knots[mid]) {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) / 2;
    }
    return mid;
}

int NurbsCurve::knotMultiplicity(double u) const {
    int count = 0;
    for (double k : g_->knots) {
        if (k == u) ++count;
    }
    return count;
}

double NurbsCurve::clampToDomain(double u) const {
    return std::max(knotMin(), std::min(u, knotMax()));
}

// ============================================================================
// Evaluation
// ============================================================================

NurbsCurve::HomPoint NurbsCurve::evaluateHomogeneous(double u) const {
    // De Boor applied to the homogeneous control points (w·P, w),
    // GeometryFoundations.md eq. (G.12).
    const int p = g_->degree;
    const int span = findSpan(u);

    // Stack storage for production degrees (≤ 10) — this function is on
    // the hot query path (velocity limits, inversion, quadrature) and the
    // per-call vector allocation dominated the planner's runtime cost.
    constexpr int kStackDegree = 10;
    HomPoint dStack[kStackDegree + 1];
    std::vector<HomPoint> dHeap;
    HomPoint* d = dStack;
    if (p > kStackDegree) {
        dHeap.assign(p + 1, HomPoint{});
        d = dHeap.data();
    } else {
        for (int j = 0; j <= p; ++j) dStack[j] = HomPoint{};
    }
    for (int j = 0; j <= p; ++j) {
        const int idx = span - p + j;
        const double w = g_->weights[idx];
        const RVec& cp = g_->controlPoints[idx];
        for (std::size_t mi = 0; mi < g_->numMoving; ++mi) {
            const std::size_t c = g_->movingChannels[mi];
            d[j].c[c] = cp.unchecked(c) * w;
        }
        d[j].c[g_->dim] = w;
    }

    for (int r = 1; r <= p; ++r) {
        for (int j = p; j >= r; --j) {
            const int i = span - p + j;
            const double denom = g_->knots[i + p + 1 - r] - g_->knots[i];
            const double alpha = (denom > 0.0) ? (u - g_->knots[i]) / denom : 0.0;
            const double beta = 1.0 - alpha;
            for (std::size_t mi = 0; mi < g_->numMoving; ++mi) {
                const std::size_t c = g_->movingChannels[mi];
                d[j].c[c] = beta * d[j - 1].c[c] + alpha * d[j].c[c];
            }
            d[j].c[g_->dim] = beta * d[j - 1].c[g_->dim] + alpha * d[j].c[g_->dim];
        }
    }
    // Constant channels need no recurrence: their homogeneous value is
    // exactly constantValue * w at every parameter. Reconstructing after
    // the fact is both cheaper and at least as accurate.
    const double wOut = d[p].c[g_->dim];
    for (std::size_t c = 0; c < g_->dim; ++c) {
        if (g_->channelConstant[c])
            d[p].c[c] = g_->constantValue[c] * wOut;
    }
    return d[p];
}

RVec NurbsCurve::evaluate(double u) const {
    u = clampToDomain(u);
    const HomPoint h = evaluateHomogeneous(u);
    const double w = h.c[g_->dim];
    if (std::abs(w) < std::numeric_limits<double>::min()) {
        throw std::domain_error("NurbsCurve::evaluate: vanishing weight");
    }
    RVec result = RVec::zero(g_->dim);
    for (std::size_t mi = 0; mi < g_->numMoving; ++mi) {
        const std::size_t c = g_->movingChannels[mi];
        result[c] = h.c[c] / w;
    }
    // Constant channels are exact by construction — immune to the
    // rounding of the (x·w)/w round trip, so endpoint positions of
    // stationary axes reproduce input values bitwise.
    for (std::size_t c = 0; c < g_->dim; ++c) {
        if (g_->channelConstant[c])
            result[c] = g_->constantValue[c];
    }
    return result;
}

// ============================================================================
// Derivatives
// ============================================================================

void NurbsCurve::homogeneousDerivatives(double u, int k,
                                        std::vector<HomPoint>& out) const {
    out.assign(k + 1, HomPoint{});
    homogeneousDerivatives(u, k, out.data());
}

void NurbsCurve::homogeneousDerivatives(double u, int k,
                                        HomPoint* out) const {
    // Basis function derivatives, Piegl & Tiller Algorithm A2.3, applied to
    // the homogeneous control points. Orders above the degree are zero.
    //
    // All temporaries use fixed stack storage for degrees up to 10 — the
    // vector-of-vectors formulation allocated ~10 heap blocks per call and
    // dominated the velocity planner's runtime (quadrature/inversion call
    // this at high frequency). Higher degrees fall back to heap storage.
    const int p = g_->degree;
    const int span = findSpan(u);
    const int nd = std::min(k, p);

    constexpr int kStackDegree = 10;
    const bool useStack = (p <= kStackDegree);

    // --- A2.3: ders[kk][j] = d^kk N_{span-p+j,p} / du^kk at u -------------
    // ndu/partial indexing: [i*(p+1) + j], sizes (p+1)^2 etc.
    double nduStack[(kStackDegree + 1) * (kStackDegree + 1)];
    double lrStack[2 * (kStackDegree + 1)];
    double dersStack[4 * (kStackDegree + 1)];
    double aStack[2 * (kStackDegree + 1)];
    std::vector<double> heap;
    double* ndu = nduStack;
    double* left = lrStack;
    double* right = lrStack + (kStackDegree + 1);
    double* ders = dersStack;
    double* a = aStack;
    const int stride = useStack ? (kStackDegree + 1) : (p + 1);
    if (!useStack) {
        const std::size_t row = static_cast<std::size_t>(p + 1);
        heap.assign((p + 1) * row + 2 * row + 4 * row + 2 * row, 0.0);
        ndu = heap.data();
        left = ndu + (p + 1) * row;
        right = left + row;
        ders = right + row;
        a = ders + 4 * row;
    } else {
        const std::size_t row = static_cast<std::size_t>(stride);
        std::fill(ndu, ndu + (p + 1) * row, 0.0);
        std::fill(ders, ders + 4 * row, 0.0);
        std::fill(a, a + 2 * row, 0.0);
    }
    auto NDU = [&](int i, int j) -> double& { return ndu[i * stride + j]; };
    auto DERS = [&](int i, int j) -> double& { return ders[i * stride + j]; };
    auto AA = [&](int i, int j) -> double& { return a[i * stride + j]; };

    NDU(0, 0) = 1.0;
    for (int j = 1; j <= p; ++j) {
        left[j] = u - g_->knots[span + 1 - j];
        right[j] = g_->knots[span + j] - u;
        double saved = 0.0;
        for (int r = 0; r < j; ++r) {
            NDU(j, r) = right[r + 1] + left[j - r];
            const double temp =
                (NDU(j, r) != 0.0) ? NDU(r, j - 1) / NDU(j, r) : 0.0;
            NDU(r, j) = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        NDU(j, j) = saved;
    }

    for (int j = 0; j <= p; ++j) DERS(0, j) = NDU(j, p);

    for (int r = 0; r <= p; ++r) {
        int s1 = 0, s2 = 1;
        AA(0, 0) = 1.0;
        for (int kk = 1; kk <= nd; ++kk) {
            double d = 0.0;
            const int rk = r - kk;
            const int pk = p - kk;
            if (r >= kk) {
                const double denom = NDU(pk + 1, rk);
                AA(s2, 0) = (denom != 0.0) ? AA(s1, 0) / denom : 0.0;
                d = AA(s2, 0) * NDU(rk, pk);
            }
            const int j1 = (rk >= -1) ? 1 : -rk;
            const int j2 = (r - 1 <= pk) ? kk - 1 : p - r;
            for (int j = j1; j <= j2; ++j) {
                const double denom = NDU(pk + 1, rk + j);
                AA(s2, j) = (denom != 0.0)
                               ? (AA(s1, j) - AA(s1, j - 1)) / denom
                               : 0.0;
                d += AA(s2, j) * NDU(rk + j, pk);
            }
            if (r <= pk) {
                const double denom = NDU(pk + 1, r);
                AA(s2, kk) = (denom != 0.0) ? -AA(s1, kk - 1) / denom : 0.0;
                d += AA(s2, kk) * NDU(r, pk);
            }
            DERS(kk, r) = d;
            std::swap(s1, s2);
        }
    }

    double factor = static_cast<double>(p);
    for (int kk = 1; kk <= nd; ++kk) {
        for (int j = 0; j <= p; ++j) DERS(kk, j) *= factor;
        factor *= static_cast<double>(p - kk);
    }

    // --- Combine with homogeneous control points ---------------------------
    for (int kk = 0; kk <= k; ++kk) out[kk] = HomPoint{};
    for (int kk = 0; kk <= nd; ++kk) {
        for (int j = 0; j <= p; ++j) {
            const int idx = span - p + j;
            const double w = g_->weights[idx];
            const double coeff = DERS(kk, j);
            const RVec& cp = g_->controlPoints[idx];
            for (std::size_t mi = 0; mi < g_->numMoving; ++mi) {
                const std::size_t c = g_->movingChannels[mi];
                out[kk].c[c] += coeff * w * cp.unchecked(c);
            }
            out[kk].c[g_->dim] += coeff * w;
        }
    }
    // Constant channels: homogeneous value x·w(u), so the order-kk
    // derivative is exactly x · w^(kk)(u) — reconstruct from the weight
    // channel instead of burning arithmetic in the combination loop.
    for (int kk = 0; kk <= nd; ++kk) {
        const double wk = out[kk].c[g_->dim];
        for (std::size_t c = 0; c < g_->dim; ++c) {
            if (g_->channelConstant[c])
                out[kk].c[c] = g_->constantValue[c] * wk;
        }
    }
    // Orders above the degree stay zero (out initialized to zero).
}

RVec NurbsCurve::derivative(double u, int order) const {
    if (order < 0 || order > 3) {
        throw std::invalid_argument("NurbsCurve::derivative: order must be 0..3");
    }
    u = clampToDomain(u);
    if (order == 0) return evaluate(u);
    // NOTE: do NOT short-circuit `order > g_->degree` to zero. For *rational*
    // curves the parametric derivative above the degree is NONZERO: the
    // homogeneous derivatives A⁽ᵏ⁾, w⁽ᵏ⁾ are zero for k > p, but the quotient
    // rule (G.14)–(G.16) combines lower-order terms (e.g. C‴ = −(3w′C″ +
    // 3w″C′)/w for a degree-2 rational curve). For polynomial curves
    // (w ≡ 1) the quotient rule naturally yields zero, so removing the
    // check is safe for both cases.

    HomPoint hd[4];
    homogeneousDerivatives(u, order, hd);

    // Quotient rule on C = A/w with A = w·C, eq. (G.14)–(G.16).
    auto w = [&](int i) { return hd[i].c[g_->dim]; };

    const double w0 = w(0);
    if (std::abs(w0) < std::numeric_limits<double>::min()) {
        throw std::domain_error("NurbsCurve::derivative: vanishing weight");
    }

    // Channel-wise quotient rule over the moving channels only. For a
    // constant channel x: A(k) = x·w(k) at every order, so the quotient
    // collapses to C(0) = x and C(k) = 0 exactly — no arithmetic needed,
    // and the result is free of the rounding noise the general recurrence
    // would re-introduce. Coefficient arrays are indexed [order][channel]
    // in fixed stack storage to avoid four full-dimension RVec
    // constructions per call.
    double cq[4][RVec::kMaxDim] = {};
    for (std::size_t mi = 0; mi < g_->numMoving; ++mi) {
        const std::size_t c = g_->movingChannels[mi];
        const double A0 = hd[0].c[c];
        cq[0][c] = A0 / w0;
        if (order >= 1)
            cq[1][c] = (hd[1].c[c] - cq[0][c] * w(1)) / w0;
        if (order >= 2)
            cq[2][c] = (hd[2].c[c] - cq[1][c] * (2.0 * w(1)) -
                        cq[0][c] * w(2)) /
                       w0;
        if (order >= 3)
            cq[3][c] = (hd[3].c[c] - cq[2][c] * (3.0 * w(1)) -
                        cq[1][c] * (3.0 * w(2)) - cq[0][c] * w(3)) /
                       w0;
    }
    RVec result = RVec::zero(g_->dim);
    if (order == 0) {
        for (std::size_t mi = 0; mi < g_->numMoving; ++mi)
            result[g_->movingChannels[mi]] = cq[0][g_->movingChannels[mi]];
        for (std::size_t c = 0; c < g_->dim; ++c)
            if (g_->channelConstant[c]) result[c] = g_->constantValue[c];
    } else {
        for (std::size_t mi = 0; mi < g_->numMoving; ++mi)
            result[g_->movingChannels[mi]] = cq[order][g_->movingChannels[mi]];
        // constant channels: derivative is exactly zero — already zero.
    }
    return result;
}

double NurbsCurve::speed(double u) const {
    u = clampToDomain(u);

    // Hot path for independent quadratic Bézier spans — exactly the
    // representation produced by fromArc() (including helically lifted
    // arcs). The generic A2.3 derivative machinery is degree-independent
    // and cost ~2 µs/evaluation in this Debug build; the direct rational
    // quadratic quotient below is mathematically identical but more than
    // an order of magnitude cheaper. Arc-length inversion evaluates speed
    // millions of times during exact motion planning, so this hot path is
    // load-bearing rather than a micro-optimization.
    if (g_->degree == 2) {
        const int n = static_cast<int>(g_->controlPoints.size()) - 1;
        const int span = findSpan(u);
        const double u0 = g_->knots[span];
        const double u1 = g_->knots[span + 1];
        const bool leftBezier =
            (span == g_->degree) || (span > 0 && g_->knots[span - 1] == u0);
        const bool rightBezier =
            (span == n) ||
            (static_cast<std::size_t>(span + 2) < g_->knots.size() &&
             g_->knots[span + 2] == u1);
        if (leftBezier && rightBezier && u1 > u0) {
            const double width = u1 - u0;
            const double t = std::clamp((u - u0) / width, 0.0, 1.0);
            const int i0 = span - g_->degree;
            const double w0 = g_->weights[static_cast<std::size_t>(i0)];
            const double w1 = g_->weights[static_cast<std::size_t>(i0 + 1)];
            const double w2 = g_->weights[static_cast<std::size_t>(i0 + 2)];
            const RVec& P0 = g_->controlPoints[static_cast<std::size_t>(i0)];
            const RVec& P1 = g_->controlPoints[static_cast<std::size_t>(i0 + 1)];
            const RVec& P2 = g_->controlPoints[static_cast<std::size_t>(i0 + 2)];

            const double mt = 1.0 - t;
            const double b0 = mt * mt;
            const double b1 = 2.0 * t * mt;
            const double b2 = t * t;
            const double w = b0 * w0 + b1 * w1 + b2 * w2;
            if (std::abs(w) >= std::numeric_limits<double>::min()) {
                const double wp = 2.0 * (mt * (w1 - w0) + t * (w2 - w1));
                double sumSq = 0.0;
                for (std::size_t mi = 0; mi < g_->numMoving; ++mi) {
                    const std::size_t c = g_->movingChannels[mi];
                    const double a0 = w0 * P0.unchecked(c);
                    const double a1 = w1 * P1.unchecked(c);
                    const double a2 = w2 * P2.unchecked(c);
                    const double A = b0 * a0 + b1 * a1 + b2 * a2;
                    const double Ap =
                        2.0 * (mt * (a1 - a0) + t * (a2 - a1));
                    const double dCdt = (Ap * w - A * wp) / (w * w);
                    const double dCdu = dCdt / width;
                    sumSq += dCdu * dCdu;
                }
                return std::sqrt(sumSq);
            }
        }
    }
    // General-degree Bézier-span hot path: the same direct rational
    // quotient evaluation as the quadratic path above, generalized to
    // degrees 3..10. Blend pieces (degree 5-7) dominate arc-length
    // quadrature cost in exact planning — every envelope candidate
    // conversion integrates this function — and the generic A2.3
    // derivative machinery carries knot-structure generality that
    // single-span Bézier curves never use. Mathematically identical to
    // the generic path (same rational arithmetic, different evaluation
    // order).
    if (g_->degree >= 3 && g_->degree <= 10) {
        const int p = g_->degree;
        const int n = static_cast<int>(g_->controlPoints.size()) - 1;
        const int span = findSpan(u);
        const double u0 = g_->knots[span];
        const double u1 = g_->knots[span + 1];
        const bool leftBezier =
            (span == g_->degree) || (span > 0 && g_->knots[span - 1] == u0);
        const bool rightBezier =
            (span == n) ||
            (static_cast<std::size_t>(span + 2) < g_->knots.size() &&
             g_->knots[span + 2] == u1);
        if (leftBezier && rightBezier && u1 > u0) {
            const double width = u1 - u0;
            const double t = std::clamp((u - u0) / width, 0.0, 1.0);
            const int i0 = span - p;

            // Bernstein basis rows B^p and B^{p-1} at t, shared across
            // channels. In-place recurrence descending in i:
            // B_i^j = (1-t)·B_i^{j-1} + t·B_{i-1}^{j-1}.
            constexpr int kMaxP = 10;
            double bp[kMaxP + 2] = {};
            double bm[kMaxP + 2] = {};
            bp[0] = 1.0;
            for (int j = 1; j <= p; ++j) {
                for (int i = j; i >= 1; --i) {
                    bp[i] = (1.0 - t) * bp[i] + t * bp[i - 1];
                }
                bp[0] = (1.0 - t) * bp[0];
            }
            bm[0] = 1.0;
            for (int j = 1; j <= p - 1; ++j) {
                for (int i = j; i >= 1; --i) {
                    bm[i] = (1.0 - t) * bm[i] + t * bm[i - 1];
                }
                bm[0] = (1.0 - t) * bm[0];
            }

            // w(t), w'(t) — the latter as the Bernstein polynomial with
            // coefficients p·(w_{i+1} − w_i).
            double w = 0.0, wp = 0.0;
            for (int i = 0; i <= p; ++i) {
                w += bp[i] * g_->weights[static_cast<std::size_t>(i0 + i)];
            }
            for (int i = 0; i <= p - 1; ++i) {
                wp += bm[i] * static_cast<double>(p) *
                      (g_->weights[static_cast<std::size_t>(i0 + i + 1)] -
                       g_->weights[static_cast<std::size_t>(i0 + i)]);
            }
            if (std::abs(w) >= std::numeric_limits<double>::min()) {
                double sumSq = 0.0;
                for (std::size_t mi = 0; mi < g_->numMoving; ++mi) {
                    const std::size_t c = g_->movingChannels[mi];
                    double A = 0.0, Ap = 0.0;
                    double aPrev = g_->weights[static_cast<std::size_t>(i0)] *
                        g_->controlPoints[static_cast<std::size_t>(i0)].unchecked(c);
                    double ai = aPrev;
                    for (int i = 0; i <= p; ++i) {
                        ai = g_->weights[static_cast<std::size_t>(i0 + i)] *
                             g_->controlPoints[static_cast<std::size_t>(i0 + i)].unchecked(c);
                        A += bp[i] * ai;
                        if (i > 0) {
                            Ap += bm[i - 1] * static_cast<double>(p) * (ai - aPrev);
                            aPrev = ai;
                        }
                    }
                    const double dCdt = (Ap * w - A * wp) / (w * w);
                    const double dCdu = dCdt / width;
                    sumSq += dCdu * dCdu;
                }
                return std::sqrt(sumSq);
            }
        }
    }
    return derivative(u, 1).norm();
}

ArcDerivatives NurbsCurve::arcDerivatives(double u, int order) const {
    if (order < 0 || order > 3) {
        throw std::invalid_argument(
            "NurbsCurve::arcDerivatives: order must be 0..3");
    }
    u = clampToDomain(u);

    ArcDerivatives out;
    out.position = evaluate(u);
    if (order == 0) return out;

    // Parametric derivatives v = C', a = C'', j = C''' (zero above degree).
    const RVec v = derivative(u, 1);
    const double s1 = v.norm(); // ds/du = |C'(u)|, eq. (G.17)

    // Degenerate-parameterization guard (duplicate control points, cusps).
    double scale = 0.0;
    for (std::size_t i = 1; i < g_->controlPoints.size(); ++i) {
        scale += g_->controlPoints[i].distanceTo(g_->controlPoints[i - 1]);
    }
    scale = std::max(scale, std::numeric_limits<double>::min());
    if (!(s1 > 1e-14 * scale)) {
        char diagnostic[256];
        std::snprintf(diagnostic, sizeof(diagnostic),
                      "NurbsCurve::arcDerivatives: |C'(u)| ~ 0 "
                      "(degenerate parameterization, u=%.12g, |C'|=%.6g, "
                      "scale=%.6g, span=%d, degree=%d)",
                      u, s1, scale, findSpan(u), g_->degree);
        throw std::domain_error(diagnostic);
    }

    // Eq. (G.18): unit tangent.
    out.tangent = v / s1;
    if (order == 1) return out;

    const RVec a = derivative(u, 2);
    const double s2 = s1 * s1;
    const double s4 = s2 * s2;
    const double va = v.dot(a);

    // Eq. (G.19): curvature vector κ⃗ = d²p/ds².
    out.curvature = a / s2 - v * (va / s4);
    if (order == 2) return out;

    const RVec j = derivative(u, 3);
    const double s3 = s2 * s1;
    const double s5 = s4 * s1;
    const double s7 = s4 * s3;
    const double aa = a.normSq();
    const double vj = v.dot(j);

    // Eq. (G.20): jounce vector j⃗ = d³p/ds³.
    out.jounce = j / s3 - a * (3.0 * va / s5) - v * ((aa + vj) / s5) +
                 v * (4.0 * va * va / s7);
    return out;
}

// ============================================================================
// Arc length
// ============================================================================

double NurbsCurve::gaussLegendre8(double a, double b) const {
    const double mid = 0.5 * (a + b);
    const double half = 0.5 * (b - a);
    double sum = 0.0;
    for (int i = 0; i < 4; ++i) {
        const double dx = half * kGLNodes[i];
        sum += kGLWeights[i] * (speed(mid - dx) + speed(mid + dx));
    }
    return half * sum;
}

double NurbsCurve::quadratureRecursive(double a, double b, double tol,
                                       int depth) const {
    const double whole = gaussLegendre8(a, b);
    const double mid = 0.5 * (a + b);
    const double refined = gaussLegendre8(a, mid) + gaussLegendre8(mid, b);

    // Error estimate: difference between the 8-point rule on [a,b] and the
    // composite 2×8-point rule, eq. (G.25).
    if (std::abs(whole - refined) <= tol || depth >= 40) {
        return refined;
    }
    return quadratureRecursive(a, mid, 0.5 * tol, depth + 1) +
           quadratureRecursive(mid, b, 0.5 * tol, depth + 1);
}

double NurbsCurve::quadrature(double a, double b, double tol) const {
    ++g_->arcLengthComputations;
    if (!(b > a)) return 0.0;

    // Full-multiplicity knots are only C0 in the curve parameter (and
    // lifting/blending can make speed genuinely non-smooth there). A
    // Gauss rule straddling such a knot converges algebraically and the
    // adaptive recursion explodes — measured ~700 µs versus ~16 µs per
    // residual in Debug. Split exactly at knot discontinuities so every
    // quadrature interval is smooth. This is not an approximation: the
    // subintegrals sum to the same certified integral.
    std::vector<double> cuts;
    for (double k : g_->knots) {
        if (k > a + 1e-14 && k < b - 1e-14 &&
            (cuts.empty() || k != cuts.back())) {
            cuts.push_back(k);
        }
    }
    if (cuts.empty())
        return quadratureRecursive(a, b, tol, 0);

    double result = 0.0;
    double lo = a;
    const double partTol = tol / static_cast<double>(cuts.size() + 1);
    for (double hi : cuts) {
        result += quadratureRecursive(lo, hi, partTol, 0);
        lo = hi;
    }
    result += quadratureRecursive(lo, b, partTol, 0);
    return result;
}

// ============================================================================
// Circular-arc fast path
// ============================================================================

void NurbsCurve::ensureCircularArc() const {
    if (g_->circArcState != 0) return;
    g_->circArcState = -1;

    // Structural gate for the exact NurbsCurve::fromArc() representation:
    // degree 2 with n independent rational-quadratic Bézier spans. Each
    // span has three control points, single-multiplicity end weights and
    // one shared shoulder weight; internal knots have multiplicity two
    // and are uniformly spaced. Multi-span arcs are important in practice:
    // fromArc() caps one span at 120°, so semicircles and full circles
    // would otherwise fall back to quadrature inversion despite having a
    // closed-form angle map on every span.
    if (g_->degree != 2 || g_->dim < 2 || g_->controlPoints.size() < 3 ||
        (g_->controlPoints.size() % 2) == 0 ||
        g_->weights.size() != g_->controlPoints.size()) {
        return;
    }
    const int nSpans =
        static_cast<int>((g_->controlPoints.size() - 1) / 2);
    if (g_->knots.size() != g_->controlPoints.size() +
                            static_cast<std::size_t>(g_->degree) + 1) {
        return;
    }

    const double u0 = knotMin();
    const double u1 = knotMax();
    if (!(u1 > u0)) return;
    const double width = (u1 - u0) / nSpans;
    const double knotTol =
        1e-10 * std::max(1.0, std::abs(u1 - u0));
    auto knotNear = [&](double a, double b) {
        return std::abs(a - b) <= knotTol;
    };
    if (!knotNear(g_->knots[0], u0) || !knotNear(g_->knots[1], u0) ||
        !knotNear(g_->knots[2], u0)) {
        return;
    }
    for (int j = 1; j < nSpans; ++j) {
        const std::size_t idx = 3 + 2 * static_cast<std::size_t>(j - 1);
        const double expected = u0 + j * width;
        if (idx + 1 >= g_->knots.size() ||
            !knotNear(g_->knots[idx], expected) ||
            !knotNear(g_->knots[idx + 1], expected)) {
            return;
        }
    }
    const std::size_t nk = g_->knots.size();
    if (!knotNear(g_->knots[nk - 3], u1) ||
        !knotNear(g_->knots[nk - 2], u1) ||
        !knotNear(g_->knots[nk - 1], u1)) {
        return;
    }

    // Uniform endpoint/shoulder weight pattern. The absolute scale of
    // weights is irrelevant in a rational curve, so compare ratios.
    const double wEnd0 = g_->weights[0];
    if (!(wEnd0 > 0.0)) return;
    const double wMidRatio0 = g_->weights[1] / wEnd0;
    if (!(wMidRatio0 > 0.0)) return;
    for (int j = 0; j < nSpans; ++j) {
        const std::size_t base = static_cast<std::size_t>(2 * j);
        const double wr0 = g_->weights[base] / wEnd0;
        const double wr1 = g_->weights[base + 1] / g_->weights[base];
        const double wr2 = g_->weights[base + 2] / wEnd0;
        if (std::abs(wr0 - 1.0) > 1e-10 ||
            std::abs(wr1 - wMidRatio0) > 1e-10 ||
            std::abs(wr2 - 1.0) > 1e-10) {
            return;
        }
    }

    const int d = static_cast<int>(g_->dim);
    using Vec = Eigen::Matrix<double, Eigen::Dynamic, 1>;
    auto toEigen = [&](const RVec& X) {
        Vec out(d);
        for (int i = 0; i < d; ++i) out[i] = X.unchecked(i);
        return out;
    };
    auto evalSpan = [&](int span, double t) {
        const double g =
            (static_cast<double>(span) + t) / nSpans;
        return evaluate(u0 + g * (u1 - u0));
    };

    // Circumcenter of the first span's endpoints and true mid-arc point:
    // O = P0 + x·a + y·b with a = M−P0, b = P2−P0 solving the 2×2 Gram
    // system [a·a a·b; a·b b·b]·[x;y] = ½·[a·a; b·b].
    const Vec p00 = toEigen(g_->controlPoints[0]);
    const Vec p02 = toEigen(g_->controlPoints[2]);
    const Vec pm0 = toEigen(evalSpan(0, 0.5));
    const Vec a = pm0 - p00;
    const Vec b = p02 - p00;
    const double aa = a.squaredNorm();
    const double bb = b.squaredNorm();
    const double ab = a.dot(b);
    const double det = aa * bb - ab * ab;
    if (!(det > 1e-24 * aa * bb)) return;
    const double x = bb * (aa - ab) / (2.0 * det);
    const double y = aa * (bb - ab) / (2.0 * det);
    const Vec O = p00 + x * a + y * b;

    // In-plane orthonormal frame: axis1 radial at the start point and
    // axis2 toward the direction of traversal. This absorbs the original
    // sweep sign, so span angles below are always positive.
    Vec e1 = p00 - O;
    const double radius = e1.norm();
    if (!(radius > 0.0) || !std::isfinite(radius)) return;
    e1 /= radius;
    const Vec m0 = pm0 - O;
    Vec mPerp = m0 - m0.dot(e1) * e1;
    const double mPerpN = mPerp.norm();
    if (!(mPerpN > 0.0) || !std::isfinite(mPerpN)) return;
    const Vec e2 = mPerp / mPerpN;

    auto angleOf = [&](const Vec& X) {
        const Vec q = X - O;
        return std::atan2(q.dot(e2), q.dot(e1));
    };
    const double aMid = angleOf(pm0);
    double spanSweep = angleOf(p02);
    if (spanSweep < 0.0 && std::abs(spanSweep + 2.0 * kPi) < 1e-10)
        spanSweep = 2.0 * kPi; // exact π endpoint can round-sign
    if (!(aMid > 0.0) || !(spanSweep > 0.0) ||
        spanSweep > kPi + 1e-9 ||
        std::abs(spanSweep - 2.0 * aMid) > 1e-8) {
        return;
    }

    // The shoulder weight fixes the sweep independently. This both
    // validates the weight pattern and rejects rational quadratic curves
    // that happen to pass through circular endpoints but use a different
    // Bézier parameterization.
    const double halfSweep = 0.5 * spanSweep;
    const double tanQuarter = std::tan(0.25 * spanSweep);
    if (!(tanQuarter > 0.0) ||
        std::abs(wMidRatio0 - std::cos(halfSweep)) > 1e-8) {
        return;
    }

    // Verify every span geometrically and parametrically. A helical or
    // extrusion-lifted arc fails here because its full-dimensional radius
    // is not constant; such curves correctly keep the general quadrature
    // inverse. The angle check is the circular half-angle map
    //   θ(t) = half + 2·atan((2t−1)·tan(span/4)).
    constexpr double kTwoPi = 2.0 * kPi;
    const double tolR = 1e-8 * std::max(radius, 1.0);
    const double tolA = 1e-7;
    auto angleError = [&](double actual, double expected) {
        return std::abs(std::remainder(actual - expected, kTwoPi));
    };

    for (int j = 0; j < nSpans; ++j) {
        const double baseAngle = j * spanSweep;
        for (int endpoint = 0; endpoint <= 1; ++endpoint) {
            const Vec p = toEigen(
                g_->controlPoints[static_cast<std::size_t>(2 * j +
                                                        2 * endpoint)]);
            if (std::abs((p - O).norm() - radius) > tolR) return;
            const double expected =
                baseAngle + endpoint * spanSweep;
            if (angleError(angleOf(p), expected) > tolA) return;
        }

        // Shoulder control point: same angular midpoint, radius r/cos(half).
        const Vec sh = toEigen(
            g_->controlPoints[static_cast<std::size_t>(2 * j + 1)]);
        const double shoulderRadius = radius / std::cos(halfSweep);
        if (std::abs((sh - O).norm() - shoulderRadius) >
            tolR / std::max(0.2, std::cos(halfSweep))) {
            return;
        }
        if (angleError(angleOf(sh), baseAngle + halfSweep) > tolA)
            return;

        for (double t : {0.19, 0.53, 0.81}) {
            const Vec X = toEigen(evalSpan(j, t));
            if (std::abs((X - O).norm() - radius) > tolR) return;
            const double thetaLocal =
                halfSweep +
                2.0 * std::atan((2.0 * t - 1.0) * tanQuarter);
            if (angleError(angleOf(X), baseAngle + thetaLocal) > tolA)
                return;
        }
    }

    CircArcParams c;
    c.radius = radius;
    c.halfSweep = halfSweep;
    c.tanQuarter = tanQuarter;
    c.uMin = u0;
    c.uMax = u1;
    c.numSpans = nSpans;
    g_->circArc = c;
    g_->circArcState = 1;
}

// ============================================================================
// Arc length
// ============================================================================

double NurbsCurve::length() const {
    if (g_->cachedLength >= 0.0) return g_->cachedLength;
    double result;
    if (isPolyline()) {
        result = polylineArcLengthTo(knotMax()); // exact, no quadrature
    } else {
        ensureCircularArc();
        if (g_->circArcState == 1) {
            result = g_->circArc.radius * 2.0 * g_->circArc.halfSweep *
                   static_cast<double>(g_->circArc.numSpans);
        } else {
            // Tolerance relative to the control-polygon scale.
            double scale = 0.0;
            for (std::size_t i = 1; i < g_->controlPoints.size(); ++i) {
                scale += g_->controlPoints[i].distanceTo(g_->controlPoints[i - 1]);
            }
            const double tol = 1e-11 * std::max(scale, 1.0);
            result = quadrature(knotMin(), knotMax(), tol);
        }
    }
    g_->cachedLength = result;
    return result;
}

void NurbsCurve::ensureArcLengthLut() const {
    if (!g_->lutU.empty()) return;
    // Table density ~4 entries per knot span, clamped to [16, 128]. A
    // degree-p piece with few spans (e.g. a recompressor fit) needs far
    // fewer quadrature intervals than a fixed 128 for a reliable Newton
    // seed; complex pieces keep the historical 128-entry resolution.
    int nSpan = 0;
    for (std::size_t i = g_->degree;
         i + 1 < g_->knots.size() && i < g_->degree + g_->controlPoints.size(); ++i) {
        if (g_->knots[i + 1] > g_->knots[i]) ++nSpan;
    }
    const int N = std::clamp(4 * nSpan, 16, 128);
    const double u0 = knotMin(), u1 = knotMax();
    g_->lutU.resize(N + 1);
    g_->lutS.resize(N + 1);
    g_->lutU[0] = u0;
    g_->lutS[0] = 0.0;
    double scale = 0.0;
    for (std::size_t i = 1; i < g_->controlPoints.size(); ++i) {
        scale += g_->controlPoints[i].distanceTo(g_->controlPoints[i - 1]);
    }
    // Per-interval tolerance, tightened so the cumulative table keeps
    // the same absolute accuracy as one full-range quadrature call.
    g_->lutTol = 1e-11 * std::max(scale, 1.0) / N;
    for (int i = 1; i <= N; ++i) {
        g_->lutU[i] = u0 + (u1 - u0) * static_cast<double>(i) / N;
        g_->lutS[i] = g_->lutS[i - 1] +
                   quadrature(g_->lutU[i - 1], g_->lutU[i], g_->lutTol);
    }
    // The table's final entry is the best available total length.
    if (g_->cachedLength < 0.0) g_->cachedLength = g_->lutS[N];

    // Inverse-derivative samples for a cubic-Hermite Newton seed. The
    // linear seed can be far enough from the root that the exact polish
    // integrates a substantial residual interval on its first iteration;
    // with derivatives the seed is usually accurate to ~1e-4 of the
    // parameter, so the remaining exact quadrature is tiny. At domain
    // ends (and at possible full-multiplicity knots) sample just inside
    // the represented branch. This is seed data only — correctness still
    // comes from the bracketed exact Newton iteration below.
    g_->lutDuDs.assign(N + 1, 0.0);
    const double edge = 1e-7 * (u1 - u0);
    for (int i = 0; i <= N; ++i) {
        double u = g_->lutU[i];
        if (i == 0)
            u = std::min(u1, u + edge);
        else if (i == N)
            u = std::max(u0, u - edge);
        try {
            const double sp = speed(u);
            if (sp > 0.0 && std::isfinite(sp))
                g_->lutDuDs[i] = 1.0 / sp;
        } catch (...) {
            // Degenerate parameterizations retain the linear fallback.
        }
    }
}

double NurbsCurve::arcLengthTo(double u) const {
    u = clampToDomain(u);
    if (u <= knotMin()) return 0.0;
    if (u >= knotMax()) return length();
    if (isPolyline()) return polylineArcLengthTo(u);

    // Closed form for detected circular arcs: the tangent half-angle is
    // linear in the Bézier parameter, so θ(t) = aMid + 2·atan((2t−1)·k)
    // and s = r·θ.
    ensureCircularArc();
    if (g_->circArcState == 1) {
        const CircArcParams& c = g_->circArc;
        const double t = (u - c.uMin) / (c.uMax - c.uMin);
        const double scaled = t * static_cast<double>(c.numSpans);
        const int span = std::min(c.numSpans - 1,
                                  static_cast<int>(std::floor(scaled)));
        const double localT = scaled - span;
        const double thetaLocal =
            c.halfSweep +
            2.0 * std::atan((2.0 * localT - 1.0) * c.tanQuarter);
        const double thetaTotal =
            span * 2.0 * c.halfSweep + thetaLocal;
        return c.radius * thetaTotal;
    }

    const bool useCache = !nurbsPointCacheDisabled();
    if (useCache && g_->pointCaches) {
        if (const auto it = g_->pointCaches->arcLengthTo.find(u);
            it != g_->pointCaches->arcLengthTo.end())
            return it->second;
    }

    // LUT acceleration: integrate only the residual sub-interval
    // instead of the full [knotMin, u] range.
    ensureArcLengthLut();
    const auto it = std::lower_bound(g_->lutU.begin() + 1, g_->lutU.end(), u);
    const std::size_t i = static_cast<std::size_t>(
        std::distance(g_->lutU.begin(), it) - 1);
    const double result = g_->lutS[i] + quadrature(g_->lutU[i], u, g_->lutTol);
    if (useCache) {
        if (!g_->pointCaches)
            g_->pointCaches = std::make_unique<GeometryData::PointCaches>();
        g_->pointCaches->arcLengthTo.emplace(u, result);
    }
    return result;
}

double NurbsCurve::invertLength(double s) const {
    const double L = length();
    if (!(L > 0.0)) {
        throw std::domain_error("NurbsCurve::invertLength: zero-length curve");
    }
    s = std::max(0.0, std::min(s, L));
    if (s <= 0.0) return knotMin();
    if (s >= L) return knotMax();
    if (isPolyline()) return polylineInvertLength(s);

    // Newton inversion accepts an arc-length residual rather than an exact
    // parameter value. Consequently a target length that is numerically
    // indistinguishable from the length of an existing knot can return a
    // parameter a tiny distance either side of that knot. Feeding such a
    // parameter to split() would insert a sub-ulp-width Bézier span whose
    // derivative control differences round to zero. Snap those marginal
    // results back to the structurally intended knot. The snap window is
    // derived from the accepted length residual (sub-picometre for
    // millimetre-scale curves), so this cannot merge geometrically
    // meaningful spans.
    const double tolS = 1e-12 * std::max(L, 1.0);
    const auto snapToCoincidentKnot = [&](double u) {
        const double domain = knotMax() - knotMin();
        const double meanSpeed = domain > 0.0 ? L / domain : 0.0;
        if (!(meanSpeed > 0.0) || !std::isfinite(meanSpeed)) return u;
        const double uTol = 4.0 * tolS / meanSpeed;
        double best = u;
        double bestDist = uTol;
        double lastKnot = std::numeric_limits<double>::quiet_NaN();
        for (const double k : g_->knots) {
            if (!std::isnan(lastKnot) && k == lastKnot) continue;
            lastKnot = k;
            const double d = std::abs(u - k);
            if (d <= bestDist) {
                bestDist = d;
                best = k;
            }
        }
        return best;
    };

    // Closed-form inverse for detected circular arcs:
    // θ* = s/r, then t = ½·(1 + tan((θ*−aMid)/2)/tan(sweep/4)).
    ensureCircularArc();
    if (g_->circArcState == 1) {
        const CircArcParams& c = g_->circArc;
        const double thetaTotal = s / c.radius;
        const double spanSweep = 2.0 * c.halfSweep;
        const int span = std::min(
            c.numSpans - 1,
            static_cast<int>(std::floor(thetaTotal / spanSweep)));
        const double thetaLocal = thetaTotal - span * spanSweep;
        const double localT = std::clamp(
            0.5 * (1.0 +
                   std::tan(0.5 * (thetaLocal - c.halfSweep)) /
                       c.tanQuarter),
            0.0, 1.0);
        const double t =
            (static_cast<double>(span) + localT) / c.numSpans;
        return snapToCoincidentKnot(c.uMin + t * (c.uMax - c.uMin));
    }

    const bool useInvCache = !nurbsPointCacheDisabled();
    if (useInvCache && g_->pointCaches) {
        if (const auto it = g_->pointCaches->invertLength.find(s);
            it != g_->pointCaches->invertLength.end())
            return it->second;
    }
    const auto storeInv = [&](double key, double value) {
        if (!useInvCache) return;
        if (!g_->pointCaches)
            g_->pointCaches = std::make_unique<GeometryData::PointCaches>();
        g_->pointCaches->invertLength.emplace(key, value);
    };

    // Newton–Raphson on f(u) = arcLengthTo(u) − s, f'(u) = |C'(u)| > 0,
    // bracketed by bisection (monotone, eq. (G.26)).
    const double tolU = 1e-14 * (knotMax() - knotMin()) +
                        4.0 * std::numeric_limits<double>::epsilon() *
                            std::max(std::abs(knotMin()), std::abs(knotMax()));

    double a = knotMin();
    double b = knotMax();

    // Seed u from the LUT's inverse linear interpolation — lands
    // within one table interval of the root, so Newton converges in
    // ~1 iteration instead of ~6.
    ensureArcLengthLut();
    const auto it = std::lower_bound(g_->lutS.begin(), g_->lutS.end(), s);
    const std::size_t i0 = (it == g_->lutS.begin())
        ? 0
        : static_cast<std::size_t>(std::distance(g_->lutS.begin(), it) - 1);
    const std::size_t i1 = std::min(i0 + 1, g_->lutS.size() - 1);
    double u;
    if (g_->lutS[i1] > g_->lutS[i0]) {
        const double s0 = g_->lutS[i0];
        const double s1 = g_->lutS[i1];
        const double uA = g_->lutU[i0];
        const double uB = g_->lutU[i1];
        const double h = s1 - s0;
        const double x = (s - s0) / h;
        const double linear =
            uA + x * (uB - uA);
        u = linear;
        if (i0 < g_->lutDuDs.size() && i1 < g_->lutDuDs.size() &&
            g_->lutDuDs[i0] > 0.0 && g_->lutDuDs[i1] > 0.0) {
            const double x2 = x * x;
            const double x3 = x2 * x;
            const double h00 = 2.0 * x3 - 3.0 * x2 + 1.0;
            const double h10 = x3 - 2.0 * x2 + x;
            const double h01 = -2.0 * x3 + 3.0 * x2;
            const double h11 = x3 - x2;
            const double hermite =
                h00 * uA + h10 * g_->lutDuDs[i0] * h +
                h01 * uB + h11 * g_->lutDuDs[i1] * h;
            // Hermite seeds are interpolation only; clamp tiny endpoint
            // ringing back into the bracketed LUT cell.
            if (hermite >= std::min(uA, uB) &&
                hermite <= std::max(uA, uB))
                u = hermite;
        }
    } else {
        u = a + (b - a) * (s / L);
    }

    for (int iter = 0; iter < 60; ++iter) {
        const double f = arcLengthTo(u) - s;
        if (std::abs(f) <= tolS) {
            const double result = snapToCoincidentKnot(u);
            storeInv(s, result);
            return result;
        }
        if (f > 0.0) {
            b = u;
        } else {
            a = u;
        }
        if (b - a <= tolU) {
            const double result = snapToCoincidentKnot(0.5 * (a + b));
            storeInv(s, result);
            return result;
        }

        const double sp = speed(u);
        double un = u;
        if (sp > 0.0) un = u - f / sp; // Newton step
        if (!(un > a && un < b)) un = 0.5 * (a + b); // stay in bracket
        u = un;
    }
    const double result = snapToCoincidentKnot(0.5 * (a + b));
    storeInv(s, result);
    return result; // converged bracket (best effort)
}

double NurbsCurve::polylineArcLengthTo(double u) const {
    // Degree-1 B-spline == control polygon with knot-mapped parameter.
    const int n = static_cast<int>(g_->controlPoints.size()) - 1;
    double acc = 0.0;
    for (int i = 1; i <= n; ++i) {
        const double u0 = g_->knots[i];
        const double u1 = g_->knots[i + 1];
        if (u1 <= u0) continue; // zero-width span (repeated knot)
        const double segLen =
            g_->controlPoints[i].distanceTo(g_->controlPoints[i - 1]);
        if (u >= u1) {
            acc += segLen;
        } else if (u > u0) {
            acc += segLen * (u - u0) / (u1 - u0);
            break;
        } else {
            break;
        }
    }
    return acc;
}

double NurbsCurve::polylineInvertLength(double s) const {
    const int n = static_cast<int>(g_->controlPoints.size()) - 1;
    double acc = 0.0;
    for (int i = 1; i <= n; ++i) {
        const double u0 = g_->knots[i];
        const double u1 = g_->knots[i + 1];
        if (u1 <= u0) continue;
        const double segLen =
            g_->controlPoints[i].distanceTo(g_->controlPoints[i - 1]);
        if (segLen <= 0.0) continue; // duplicate control points
        if (acc + segLen >= s) {
            return u0 + (u1 - u0) * (s - acc) / segLen;
        }
        acc += segLen;
    }
    return knotMax();
}

std::size_t NurbsCurve::estimatedMemoryBytes() const noexcept {
    // Shared backing counted fully per object — copies share it, so the
    // sum over copies overestimates; documented as approximate.
    return sizeof(NurbsCurve) + sizeof(GeometryData) +
           g_->controlPoints.capacity() * sizeof(RVec) +
           g_->weights.capacity() * sizeof(double) +
           g_->knots.capacity() * sizeof(double);
}

// ============================================================================
// Knot insertion / split / trim / Bézier decomposition
// ============================================================================

NurbsCurve NurbsCurve::insertKnot(double u) const {
    // Boehm's algorithm in homogeneous coordinates, eq. (G.27).
    const int p = g_->degree;
    const int n = static_cast<int>(g_->controlPoints.size()) - 1;
    const int span = findSpan(u);
    const int s = knotMultiplicity(u);
    if (s >= p) return *this;

    std::vector<double> newKnots(g_->knots.size() + 1);
    for (int i = 0; i <= span; ++i) newKnots[i] = g_->knots[i];
    newKnots[span + 1] = u;
    for (std::size_t i = span + 1; i < g_->knots.size(); ++i) {
        newKnots[i + 1] = g_->knots[i];
    }

    std::vector<RVec> newPts(g_->controlPoints.size() + 1);
    std::vector<double> newWts(g_->weights.size() + 1);

    for (int i = 0; i <= span - p; ++i) {
        newPts[i] = g_->controlPoints[i];
        newWts[i] = g_->weights[i];
    }
    for (int i = span - s; i <= n; ++i) {
        newPts[i + 1] = g_->controlPoints[i];
        newWts[i + 1] = g_->weights[i];
    }
    for (int i = span - p + 1; i <= span - s; ++i) {
        const double denom = g_->knots[i + p] - g_->knots[i];
        const double alpha = (denom > 0.0) ? (u - g_->knots[i]) / denom : 0.0;
        // Interpolate in homogeneous coordinates, then project back.
        const double w0 = g_->weights[i - 1];
        const double w1 = g_->weights[i];
        const double newW = (1.0 - alpha) * w0 + alpha * w1;
        RVec newP = RVec::zero(g_->dim);
        for (std::size_t c = 0; c < g_->dim; ++c) {
            newP[c] = ((1.0 - alpha) * g_->controlPoints[i - 1].unchecked(c) * w0 +
                       alpha * g_->controlPoints[i].unchecked(c) * w1) /
                      newW;
        }
        newPts[i] = newP;
        newWts[i] = newW;
    }

    return NurbsCurve(std::move(newPts), std::move(newWts),
                      std::move(newKnots), p);
}

std::pair<NurbsCurve, NurbsCurve> NurbsCurve::split(double u) const {
    if (!(u > knotMin() && u < knotMax())) {
        throw std::invalid_argument(
            "NurbsCurve::split: u must lie inside the open domain");
    }
    const int p = g_->degree;

    // Insert u to multiplicity == p (full multiplicity): the curve then
    // interpolates the junction control point, eq. (G.28).
    NurbsCurve refined = *this;
    const int s = refined.knotMultiplicity(u);
    for (int i = s; i < p; ++i) {
        refined = refined.insertKnot(u);
    }

    // u-block: knots[k-p+1 .. k] == u (p copies); junction cp index j = k-p.
    int k = -1;
    for (int i = static_cast<int>(refined.g_->knots.size()) - 1; i >= 0; --i) {
        if (refined.g_->knots[i] == u) {
            k = i;
            break;
        }
    }
    if (k < 0) {
        throw std::runtime_error("NurbsCurve::split: knot insertion failed");
    }
    const int j = k - p;

    std::vector<RVec> leftPts(refined.g_->controlPoints.begin(),
                              refined.g_->controlPoints.begin() + j + 1);
    std::vector<double> leftWts(refined.g_->weights.begin(),
                                refined.g_->weights.begin() + j + 1);
    std::vector<double> leftKnots(refined.g_->knots.begin(),
                                  refined.g_->knots.begin() + k + 1);
    leftKnots.push_back(u); // clamp the left curve at its end

    std::vector<RVec> rightPts(refined.g_->controlPoints.begin() + j,
                               refined.g_->controlPoints.end());
    std::vector<double> rightWts(refined.g_->weights.begin() + j,
                                 refined.g_->weights.end());
    std::vector<double> rightKnots(p + 1, u); // clamp the right curve at start
    rightKnots.insert(rightKnots.end(), refined.g_->knots.begin() + k + 1,
                      refined.g_->knots.end());

    return {NurbsCurve(std::move(leftPts), std::move(leftWts),
                       std::move(leftKnots), p),
            NurbsCurve(std::move(rightPts), std::move(rightWts),
                       std::move(rightKnots), p)};
}

NurbsCurve NurbsCurve::trim(double s0, double s1) const {
    const double L = length();
    s0 = std::max(0.0, std::min(s0, L));
    s1 = std::max(0.0, std::min(s1, L));
    if (s1 < s0) std::swap(s0, s1);
    if (s1 - s0 <= 0.0) {
        throw std::invalid_argument(
            "NurbsCurve::trim: zero-length trim is not representable");
    }

    const double u0 = invertLength(s0);
    const double u1 = invertLength(s1);

    NurbsCurve result = *this;
    if (u1 < knotMax()) {
        result = result.split(u1).first;
    }
    if (u0 > result.knotMin() && u0 < result.knotMax()) {
        // u0 is a knot value of the original curve; after the first split it
        // remains a valid interior parameter of the left part.
        result = result.split(u0).second;
    }
    return result;
}

std::vector<NurbsCurve> NurbsCurve::bezierDecompose() const {
    const int p = g_->degree;

    // Raise every internal knot to multiplicity == p.
    NurbsCurve refined = *this;
    std::vector<double> uniqueInternal;
    for (std::size_t i = g_->degree + 1; i < g_->knots.size() - g_->degree - 1; ++i) {
        if (uniqueInternal.empty() || g_->knots[i] != uniqueInternal.back()) {
            uniqueInternal.push_back(g_->knots[i]);
        }
    }
    for (double uk : uniqueInternal) {
        const int mult = refined.knotMultiplicity(uk);
        for (int i = mult; i < p; ++i) {
            refined = refined.insertKnot(uk);
        }
    }

    // After refinement: m spans × p control points + 1; span b uses control
    // points [b·p, b·p + p] and knots {u_b × (p+1), u_{b+1} × (p+1)}.
    const std::size_t numSpans = (refined.numControlPoints() - 1) / p;

    // Distinct knot values in order.
    std::vector<double> breaks;
    for (double kv : refined.g_->knots) {
        if (breaks.empty() || kv != breaks.back()) breaks.push_back(kv);
    }

    std::vector<NurbsCurve> pieces;
    pieces.reserve(numSpans);
    for (std::size_t b = 0; b < numSpans; ++b) {
        std::vector<RVec> pts(refined.g_->controlPoints.begin() + b * p,
                              refined.g_->controlPoints.begin() + b * p + p + 1);
        std::vector<double> wts(refined.g_->weights.begin() + b * p,
                                refined.g_->weights.begin() + b * p + p + 1);
        std::vector<double> kn(p + 1, breaks[b]);
        kn.insert(kn.end(), p + 1, breaks[b + 1]);
        pieces.emplace_back(std::move(pts), std::move(wts), std::move(kn), p);
    }
    return pieces;
}

std::vector<NurbsCurve> NurbsCurve::splitAtTangentDiscontinuities(
    double sinHalfThetaEps) const
{
    const std::vector<NurbsCurve> spans = bezierDecompose();
    if (spans.size() < 2) {
        return {*this};
    }
    const int p = g_->degree;

    // End/start tangent directions of a Bézier span along its control
    // polygon. Rational end tangents are scalar multiples of the polygon
    // edge, so the direction is exact. Degenerate (coincident-point)
    // edges are skipped inward/outward; an all-degenerate span yields
    // the zero vector and its joins are treated as continuous.
    const auto endTangent = [&](const NurbsCurve& bez) {
        const auto& cps = bez.controlPoints();
        for (std::size_t i = cps.size() - 1; i-- > 0;) {
            RVec d = cps[i + 1] - cps[i];
            if (d.norm() > 1e-300) return d;
            if (i == 0) break;
        }
        return RVec::zero(g_->dim);
    };
    const auto startTangent = [&](const NurbsCurve& bez) {
        const auto& cps = bez.controlPoints();
        for (std::size_t i = 0; i + 1 < cps.size(); ++i) {
            RVec d = cps[i + 1] - cps[i];
            if (d.norm() > 1e-300) return d;
        }
        return RVec::zero(g_->dim);
    };

    std::vector<char> breakAt(spans.size(), 0);
    bool anyBreak = false;
    for (std::size_t j = 1; j < spans.size(); ++j) {
        RVec tl = endTangent(spans[j - 1]);
        RVec tr = startTangent(spans[j]);
        const double nl = tl.norm(), nr = tr.norm();
        if (nl <= 1e-300 || nr <= 1e-300) continue;
        // sin(half the tangent angle) = half the chord |t1 - t2| for unit
        // tangents — cancellation-free down to machine scale, unlike the
        // dot-product form sqrt((1-cos)/2) which rounds to zero below
        // ~1e-8 rad.
        const RVec diff = (tl / nl) - (tr / nr);
        const double sht = 0.5 * diff.norm();
        if (sht >= sinHalfThetaEps) {
            breakAt[j] = 1;
            anyBreak = true;
        }
    }
    if (!anyBreak) {
        return {*this};
    }

    // Reassemble maximal C1 runs directly from the Bézier control net.
    // Consecutive spans share their junction control point bitwise (knot
    // insertion is exact), so concatenation with multiplicity-p interior
    // knots reproduces the refined curve restricted to each group.
    const auto reconstruct = [&](std::size_t a, std::size_t b) {
        if (b - a == 1) {
            return spans[a];
        }
        std::vector<RVec> pts;
        std::vector<double> wts;
        std::vector<double> kn(p + 1, spans[a].knotMin());
        const auto appendSpan = [&](const NurbsCurve& bez, bool first) {
            const auto& cps = bez.controlPoints();
            const auto& ws = bez.weights();
            const std::size_t begin = first ? 0 : 1;
            for (std::size_t i = begin; i < cps.size(); ++i) {
                pts.push_back(cps[i]);
                wts.push_back(ws[i]);
            }
        };
        appendSpan(spans[a], true);
        for (std::size_t k = a + 1; k < b; ++k) {
            for (int r = 0; r < p; ++r) {
                kn.push_back(spans[k].knotMin());
            }
            appendSpan(spans[k], false);
        }
        for (int r = 0; r < p + 1; ++r) {
            kn.push_back(spans[b - 1].knotMax());
        }
        return NurbsCurve(std::move(pts), std::move(wts), std::move(kn), p);
    };

    std::vector<NurbsCurve> out;
    std::size_t groupStart = 0;
    for (std::size_t j = 1; j <= spans.size(); ++j) {
        if (j == spans.size() || breakAt[j]) {
            out.push_back(reconstruct(groupStart, j));
            groupStart = j;
        }
    }
    return out;
}

} // namespace tether::motion
