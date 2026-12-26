/**
 * @file PointCurveDistance.cpp
 * @brief Implementation of certified point-to-NURBS distance.
 *
 * Equation numbers (G.x) refer to docs/motion/GeometryFoundations.md.
 */

#include "tether/motion_planner/geometry/PointCurveDistance.hpp"

#include "tether/motion_planner/geometry/Bernstein.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <memory>
#include <vector>

namespace tether::motion {

namespace {

// Squared distance |C(t) − p|² on one Bézier span, evaluated exactly by
// De Casteljau. `aCoeffs[d]` holds the Bernstein coefficients of the
// homogeneous numerator A_d = w·C_d (NOT the rational control points C_d),
// so C_d(t) = A_d(t) / w(t) is computed by one division.
double squaredDistance(const std::vector<std::vector<double>>& aCoeffs,
                       const std::vector<double>& wCoeffs, const RVec& p,
                       double t) {
    const double w = bernstein::evaluate(wCoeffs, t);
    double d2 = 0.0;
    for (std::size_t d = 0; d < p.dim(); ++d) {
        const double s = bernstein::evaluate(aCoeffs[d], t) / w; // A_d/w = C_d
        const double diff = s - p.unchecked(d);
        d2 += diff * diff;
    }
    return d2;
}

// One Newton-polish of a root of the Bernstein polynomial N inside [lo, hi].
double polishRoot(const std::vector<double>& n,
                  const std::vector<double>& nPrime, double lo, double hi) {
    double t = 0.5 * (lo + hi);
    for (int i = 0; i < 25; ++i) {
        const double fv = bernstein::evaluate(n, t);
        const double dfv = bernstein::evaluate(nPrime, t);
        if (dfv == 0.0) break; // multiple root; midpoint is good enough
        double tn = t - fv / dfv;
        tn = std::max(lo, std::min(tn, hi));
        if (std::abs(tn - t) <= 1e-15) {
            t = tn;
            break;
        }
        t = tn;
    }
    return t;
}

} // namespace

namespace {

// Per-span precomputed Bernstein data. Everything here depends only on the
// curve span, never on the query point:
//   wCoeffs  — weight polynomial coefficients (degree deg)
//   aCoeffs  — homogeneous numerator coefficients A_d = w·C_d per dimension
//   gD       — the factor G_d = A_d′·w − A_d·w′ (degree 2·deg−1) per dim
//   box      — control-point AABB (convex-hull bound for positive weights)
struct SpanPrecomp {
    double ua = 0.0, ub = 0.0;
    int deg = 0;
    const NurbsCurve* span = nullptr;
    std::vector<double> wCoeffs;
    std::vector<std::vector<double>> aCoeffs;
    std::vector<std::vector<double>> gD;
    std::vector<double> boxMin, boxMax;

    // Exact conservative lower bound: squared distance from p to the
    // control-point box. The rational curve with positive weights lies in
    // the convex hull of its control points, hence inside the box.
    double boxLowerBound2(const RVec& p, std::size_t dim) const {
        double d2 = 0.0;
        for (std::size_t d = 0; d < dim; ++d) {
            const double v = p.unchecked(d);
            double e = 0.0;
            if (v < boxMin[d]) e = boxMin[d] - v;
            else if (v > boxMax[d]) e = v - boxMax[d];
            d2 += e * e;
        }
        return d2;
    }
};

std::vector<SpanPrecomp> precomputeSpans(
    const std::vector<NurbsCurve>& spans, std::size_t dim) {
    std::vector<SpanPrecomp> out;
    out.reserve(spans.size());
    for (const NurbsCurve& span : spans) {
        SpanPrecomp sp;
        sp.deg = span.degree();
        sp.ua = span.knotMin();
        sp.ub = span.knotMax();
        sp.span = &span;
        const int deg = sp.deg;

        sp.wCoeffs.resize(deg + 1);
        for (int i = 0; i <= deg; ++i) sp.wCoeffs[i] = span.weights()[i];

        sp.aCoeffs.resize(dim);
        sp.gD.resize(dim);
        const std::vector<double> wPrime = bernstein::derivative(sp.wCoeffs);
        for (std::size_t d = 0; d < dim; ++d) {
            sp.aCoeffs[d].resize(deg + 1);
            for (int i = 0; i <= deg; ++i) {
                sp.aCoeffs[d][i] =
                    sp.wCoeffs[i] * span.controlPoints()[i].unchecked(d);
            }
            const std::vector<double> aPrime =
                bernstein::derivative(sp.aCoeffs[d]);
            std::vector<double> g = bernstein::multiply(aPrime, sp.wCoeffs);
            const std::vector<double> aTimesWPrime =
                bernstein::multiply(sp.aCoeffs[d], wPrime);
            for (std::size_t i = 0; i < g.size(); ++i) g[i] -= aTimesWPrime[i];
            sp.gD[d] = std::move(g);
        }

        sp.boxMin.assign(dim, std::numeric_limits<double>::infinity());
        sp.boxMax.assign(dim, -std::numeric_limits<double>::infinity());
        for (const RVec& cp : span.controlPoints()) {
            for (std::size_t d = 0; d < dim; ++d) {
                sp.boxMin[d] = std::min(sp.boxMin[d], cp.unchecked(d));
                sp.boxMax[d] = std::max(sp.boxMax[d], cp.unchecked(d));
            }
        }
        out.push_back(std::move(sp));
    }
    return out;
}

// Exact certified processing of one span — the same algebra as before,
// now consuming precomputed curve-only data. Only F_d = A_d − p_d·w and
// the final products F_d·G_d are rebuilt per query.
void processSpanExact(const SpanPrecomp& sp, const RVec& p, std::size_t dim,
                      double& bestD2, DistanceResult& best) {
    const int deg = sp.deg;

    // N(t) = Σ_d (A_d − p_d·w)·G_d  — degree 3·deg−1, eq. (G.30).
    std::vector<double> nPoly;
    for (std::size_t d = 0; d < dim; ++d) {
        std::vector<double> fD(deg + 1);
        const double pd = p.unchecked(d);
        for (int i = 0; i <= deg; ++i) {
            fD[i] = sp.aCoeffs[d][i] - pd * sp.wCoeffs[i];
        }
        const std::vector<double> term = bernstein::multiply(fD, sp.gD[d]);
        if (nPoly.empty()) {
            nPoly = term;
        } else {
            for (std::size_t i = 0; i < nPoly.size(); ++i) nPoly[i] += term[i];
        }
    }

    std::vector<double> candidates = {0.0, 1.0};
    const std::vector<bernstein::Interval> roots =
        bernstein::isolateRoots(nPoly, 1e-9);
    const std::vector<double> nPrime = bernstein::derivative(nPoly);
    for (const bernstein::Interval& iv : roots) {
        candidates.push_back(polishRoot(nPoly, nPrime, iv.lo, iv.hi));
    }

    for (double t : candidates) {
        const double d2 = squaredDistance(sp.aCoeffs, sp.wCoeffs, p, t);
        if (d2 < bestD2) {
            const double u = sp.ua + t * (sp.ub - sp.ua);
            bestD2 = d2;
            best.distance = std::sqrt(d2);
            best.u = u;
            best.closestPoint = sp.span->evaluate(u);
        }
    }
}

// Exact certified query over precomputed spans with convex-hull pruning.
// Pruning uses only exact conservative bounds, so the result is identical
// to processing every span.
DistanceResult queryPrecomputed(const std::vector<SpanPrecomp>& spans,
                                const RVec& p, std::size_t dim,
                                double knotMin, const RVec& startPoint) {
    double bestD2 = std::numeric_limits<double>::infinity();
    DistanceResult best;
    best.distance = std::numeric_limits<double>::infinity();
    best.u = knotMin;
    best.closestPoint = startPoint;

    // Seed with the exact endpoint distances so pruning is effective from
    // the first span. Endpoints are candidates in the exact machinery
    // anyway (t = 0/1 of the terminal spans), so this changes only order.
    // Process spans ordered by box lower bound: near spans first tighten
    // bestD2 early, pruning distant spans entirely.
    std::vector<const SpanPrecomp*> order;
    order.reserve(spans.size());
    for (const SpanPrecomp& sp : spans) order.push_back(&sp);
    std::sort(order.begin(), order.end(), [&](const SpanPrecomp* a,
                                              const SpanPrecomp* b) {
        return a->boxLowerBound2(p, dim) < b->boxLowerBound2(p, dim);
    });

    for (const SpanPrecomp* sp : order) {
        if (sp->boxLowerBound2(p, dim) >= bestD2) continue; // cannot improve
        processSpanExact(*sp, p, dim, bestD2, best);
    }
    return best;
}

} // namespace

struct PointCurveDistanceOracle::Impl {
    std::vector<NurbsCurve> spans;       // owned decomposition
    std::vector<SpanPrecomp> pre;
    std::size_t dim = 0;
    double knotMin = 0.0;
    RVec startPoint;

    explicit Impl(const NurbsCurve& c)
        : spans(c.bezierDecompose()), dim(c.dim()),
          knotMin(c.knotMin()), startPoint(c.startPoint()) {
        pre = precomputeSpans(spans, dim);
    }
};

PointCurveDistanceOracle::PointCurveDistanceOracle(const NurbsCurve& c)
    : impl_(std::make_unique<Impl>(c)) {}
PointCurveDistanceOracle::~PointCurveDistanceOracle() = default;
PointCurveDistanceOracle::PointCurveDistanceOracle(
    PointCurveDistanceOracle&&) noexcept = default;
PointCurveDistanceOracle& PointCurveDistanceOracle::operator=(
    PointCurveDistanceOracle&&) noexcept = default;

DistanceResult PointCurveDistanceOracle::distance(const RVec& p) const {
    if (p.dim() != impl_->dim) {
        throw std::invalid_argument(
            "PointCurveDistanceOracle: dimension mismatch between point and curve");
    }
    return queryPrecomputed(impl_->pre, p, impl_->dim, impl_->knotMin,
                            impl_->startPoint);
}

std::size_t PointCurveDistanceOracle::dim() const { return impl_->dim; }

DistanceResult pointCurveDistance(const NurbsCurve& c, const RVec& p) {
    if (p.dim() != c.dim()) {
        throw std::invalid_argument(
            "pointCurveDistance: dimension mismatch between point and curve");
    }
    PointCurveDistanceOracle oracle(c);
    return oracle.distance(p);
}

} // namespace tether::motion
