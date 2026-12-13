/**
 * @file GCodePrimitiveFitter.cpp
 * @brief Deterministic line/arc fitting.
 */

#include "tether/export/GCodePrimitiveFitter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>
#include <vector>

namespace GCodeExport {

namespace {

using tether::motion::RVec;

constexpr double kTwoPi = 2.0 * std::numbers::pi;
constexpr double kAngularFitToleranceRad = 1e-10;

struct PlaneAxes2 {
    std::size_t u = 0;
    std::size_t v = 1;
    std::size_t w = 2;
};

PlaneAxes2 planeAxes2(ExportArcPlane plane) {
    switch (plane) {
        case ExportArcPlane::XY: return {0, 1, 2};
        case ExportArcPlane::XZ: return {2, 0, 1};
        case ExportArcPlane::YZ: return {1, 2, 0};
    }
    return {0, 1, 2};
}

/** Circle through three planar points; returns false when collinear. */
bool circleThrough3Points(double au, double av, double bu, double bv,
                          double cu, double cv, double& centerU,
                          double& centerV, double& radius) {
    const double Bu = bu - au;
    const double Bv = bv - av;
    const double Cu = cu - au;
    const double Cv = cv - av;
    const double cross = Bu * Cv - Bv * Cu;
    const double den = 2.0 * cross;
    const double scale2 =
        std::max({Bu * Bu + Bv * Bv, (cu - bu) * (cu - bu) + (cv - bv) * (cv - bv),
                  Cu * Cu + Cv * Cv});
    if (!(scale2 > 0.0) || std::abs(den) <= 1e-12 * scale2) return false;

    const double B2 = Bu * Bu + Bv * Bv;
    const double C2 = Cu * Cu + Cv * Cv;
    const double relU = (B2 * Cv - C2 * Bv) / den;
    const double relV = (Bu * C2 - Cu * B2) / den;
    centerU = au + relU;
    centerV = av + relV;
    radius = std::hypot(au - centerU, av - centerV);
    return std::isfinite(radius) && radius > 0.0;
}

std::vector<double> realRootsAscending(double A, double B, double C) {
    std::vector<double> roots;
    const double s = std::max({std::abs(A), std::abs(B), std::abs(C)});
    if (!std::isfinite(s) || s == 0.0) return roots;
    A /= s;
    B /= s;
    C /= s;
    const double coeffEps = 1e-14;
    if (std::abs(A) <= coeffEps) {
        if (std::abs(B) <= coeffEps) return roots;
        roots.push_back(-C / B);
        return roots;
    }
    double disc = B * B - 4.0 * A * C;
    if (disc < 0.0) {
        if (disc > -1e-12 * std::max({1.0, B * B, std::abs(4.0 * A * C)})) {
            disc = 0.0;
        } else {
            return roots;
        }
    }
    const double sq = std::sqrt(disc);
    const double q = -0.5 * (B + (B >= 0.0 ? sq : -sq));
    if (q == 0.0) {
        roots.push_back(0.0);
        return roots;
    }
    roots.push_back(q / A);
    roots.push_back(C / q);
    std::sort(roots.begin(), roots.end());
    return roots;
}

struct Interval1D {
    double lo = 0.0;
    double hi = 0.0;
};

/** Minimal interval arithmetic for the fixed-end arc existence gate. */
struct Iv {
    double lo = 0.0;
    double hi = 0.0;
};

Iv ivScale(Iv a, double s) {
    return s >= 0.0 ? Iv{a.lo * s, a.hi * s} : Iv{a.hi * s, a.lo * s};
}

Iv ivAdd(Iv a, Iv b) { return {a.lo + b.lo, a.hi + b.hi}; }

Iv ivSub(Iv a, Iv b) { return {a.lo - b.hi, a.hi - b.lo}; }

Iv ivSquare(Iv a) {
    if (a.lo <= 0.0 && a.hi >= 0.0) {
        return {0.0, std::max(a.lo * a.lo, a.hi * a.hi)};
    }
    return {std::min(a.lo * a.lo, a.hi * a.hi),
            std::max(a.lo * a.lo, a.hi * a.hi)};
}

/** Union of feasible closed intervals and isolated feasible points. */
struct FeasibleSet {
    std::vector<Interval1D> intervals;
    std::vector<double> points;

    bool empty() const { return intervals.empty() && points.empty(); }

    void merge() {
        std::sort(intervals.begin(), intervals.end(),
                  [](const Interval1D& a, const Interval1D& b) {
                      return a.lo < b.lo;
                  });
        std::vector<Interval1D> merged;
        for (const auto& iv : intervals) {
            if (!merged.empty() && iv.lo <= merged.back().hi) {
                merged.back().hi = std::max(merged.back().hi, iv.hi);
            } else {
                merged.push_back(iv);
            }
        }
        intervals = std::move(merged);
        std::sort(points.begin(), points.end());
        points.erase(std::unique(points.begin(), points.end()), points.end());
    }
};

/** Parameters of the fixed-end arc center family on the chord bisector. */
struct AnnulusParams {
    double mu = 0.0;
    double mv = 0.0;
    double nu = 0.0;
    double nv = 0.0;
    double h = 0.0;
    double lambdaMin = 0.0;
    double lambdaMax = 0.0;
    double eps = 0.0;
};

/**
 * Joint vertex-annulus feasibility over bisector parameter lambda.
 * Returns the merged feasible set (empty when any vertex is incompatible
 * or the intersection is empty). Shared by fitArc and the reach-bound
 * probe `arcVertexAnnulusFeasible`.
 */
FeasibleSet vertexAnnulusFeasibleSet(
    const std::vector<std::pair<double, double>>& vertsUV,
    const AnnulusParams& ap) {
    const auto vertexOk = [&](double pU, double pV, double lambda) {
        const double qU = pU - ap.mu;
        const double qV = pV - ap.mv;
        const double a = ap.nu * qU + ap.nv * qV;
        const double d0 = qU * qU + qV * qV - ap.h * ap.h;
        const double r = std::sqrt(ap.h * ap.h + lambda * lambda);
        const double D = d0 - 2.0 * a * lambda;
        const bool upperOk = (D - ap.eps * ap.eps) <= 2.0 * ap.eps * r;
        const bool lowerOk =
            (r < ap.eps) || ((D - ap.eps * ap.eps) >= -2.0 * ap.eps * r);
        return upperOk && lowerOk;
    };

    FeasibleSet feasible;
    bool firstVertex = true;
    for (const auto& pv : vertsUV) {
        const double pU = pv.first;
        const double pV = pv.second;
        const double qU = pU - ap.mu;
        const double qV = pV - ap.mv;
        const double a = ap.nu * qU + ap.nv * qV;
        const double d0 = qU * qU + qV * qV - ap.h * ap.h;

        std::vector<double> breaks{ap.lambdaMin, ap.lambdaMax};
        const auto addRoots = [&](double A, double B, double C) {
            for (double r : realRootsAscending(A, B, C)) {
                if (r > ap.lambdaMin && r < ap.lambdaMax) breaks.push_back(r);
            }
        };
        addRoots(4.0 * (a * a - ap.eps * ap.eps),
                 -4.0 * a * (d0 - ap.eps * ap.eps),
                 (d0 - ap.eps * ap.eps) * (d0 - ap.eps * ap.eps) -
                     4.0 * ap.eps * ap.eps * ap.h * ap.h);
        const double K = ap.eps * ap.eps - d0;
        addRoots(4.0 * (ap.eps * ap.eps - a * a), -4.0 * a * K,
                 4.0 * ap.eps * ap.eps * ap.h * ap.h - K * K);
        if (ap.eps * ap.eps - ap.h * ap.h > 0.0) {
            const double rr = std::sqrt(ap.eps * ap.eps - ap.h * ap.h);
            if (rr > ap.lambdaMin && rr < ap.lambdaMax) breaks.push_back(rr);
            if (-rr > ap.lambdaMin && -rr < ap.lambdaMax) breaks.push_back(-rr);
        }
        std::sort(breaks.begin(), breaks.end());
        const double lambdaEps =
            std::max(1e-12, 1e-12 * std::max(std::abs(ap.lambdaMin),
                                             std::abs(ap.lambdaMax)));
        std::vector<double> uniq;
        for (double v : breaks) {
            if (uniq.empty() || v - uniq.back() > lambdaEps) uniq.push_back(v);
        }

        FeasibleSet thisVertex;
        for (std::size_t j = 0; j < uniq.size(); ++j) {
            if (vertexOk(pU, pV, uniq[j])) thisVertex.points.push_back(uniq[j]);
            if (j + 1 < uniq.size() && uniq[j + 1] > uniq[j]) {
                const double mid = 0.5 * (uniq[j] + uniq[j + 1]);
                if (vertexOk(pU, pV, mid)) {
                    thisVertex.intervals.push_back({uniq[j], uniq[j + 1]});
                }
            }
        }
        thisVertex.merge();

        if (firstVertex) {
            feasible = std::move(thisVertex);
            firstVertex = false;
        } else {
            // Intersect interval/point sets.
            FeasibleSet inter;
            for (const auto& iv : feasible.intervals) {
                for (const auto& jv : thisVertex.intervals) {
                    const double lo = std::max(iv.lo, jv.lo);
                    const double hi = std::min(iv.hi, jv.hi);
                    if (hi > lo) inter.intervals.push_back({lo, hi});
                }
                for (double p : thisVertex.points) {
                    if (p >= iv.lo && p <= iv.hi) {
                        inter.points.push_back(p);
                    }
                }
            }
            for (double p : feasible.points) {
                for (const auto& jv : thisVertex.intervals) {
                    if (p >= jv.lo && p <= jv.hi) inter.points.push_back(p);
                }
                for (double q : thisVertex.points) {
                    if (p == q) inter.points.push_back(p);
                }
            }
            inter.merge();
            feasible = std::move(inter);
        }
        if (feasible.empty()) return feasible;
    }
    return feasible;
}

} // namespace

PrimitiveFitter::PrimitiveFitter(const CompressionOptions& options)
    : options_(options), certifier_(options) {}

FitResult PrimitiveFitter::fitLine(const PathIntervalView& interval) const {
    FitResult result;
    const RVec p0 = interval.begin();
    const RVec p1 = interval.end();

    for (std::size_t i = 0; i < p0.dim(); ++i) {
        if (!std::isfinite(p0.unchecked(i)) || !std::isfinite(p1.unchecked(i))) {
            result.failureReason = "NonFiniteEndpoint";
            return result;
        }
    }

    const std::size_t spatialDim = std::min<std::size_t>(p0.dim(), 3);
    double d2 = 0.0;
    for (std::size_t i = 0; i < spatialDim; ++i) {
        const double d = p1.unchecked(i) - p0.unchecked(i);
        d2 += d * d;
    }
    if (!(std::sqrt(d2) > 1e-12)) {
        result.failureReason = "ZeroLengthLine";
        return result;
    }

    ExportedPrimitive prim;
    prim.kind = PrimitiveKind::Line;
    prim.sourceS0 = interval.s0();
    prim.sourceS1 = interval.s1();
    prim.begin = p0;
    prim.end = p1;

    prim.certificate = certifier_.certifyLine(interval, p0, p1);
    if (!prim.certificate.feasible) {
        result.failureReason = prim.certificate.rejectionReason;
        return result;
    }
    result.success = true;
    result.primitive = std::move(prim);
    return result;
}

FitResult PrimitiveFitter::fitArc(const PathIntervalView& interval,
                                 ExportArcPlane plane,
                                 bool counterClockwise) const {
    FitResult result;
    const std::size_t dim = interval.path().dim();
    if (dim != 2 && dim != 3) {
        result.failureReason = "PlaneUnsupportedForPathDimension";
        return result;
    }
    if (dim == 2 && plane != ExportArcPlane::XY) {
        result.failureReason = "PlaneUnsupportedForPathDimension";
        return result;
    }

    const PlaneAxes2 ax = planeAxes2(plane);
    const RVec p0 = interval.begin();
    const RVec p1 = interval.end();

    const double chordPlane =
        std::hypot(p1.unchecked(ax.u) - p0.unchecked(ax.u),
                   p1.unchecked(ax.v) - p0.unchecked(ax.v));

    if (chordPlane <= 1e-12) {
        if (!options_.allowFullCircle) {
            result.failureReason = "FullCircleDisallowed";
            return result;
        }
        return fitExactInputFullCircle(interval, plane, counterClockwise);
    }

    const double s0 = interval.s0();
    const double s1 = interval.s1();
    const RVec pm = interval.evaluatePosition(0.5 * (s0 + s1));

    double centerU = 0.0, centerV = 0.0, radius = 0.0;
    if (!circleThrough3Points(p0.unchecked(ax.u), p0.unchecked(ax.v),
                              pm.unchecked(ax.u), pm.unchecked(ax.v),
                              p1.unchecked(ax.u), p1.unchecked(ax.v), centerU,
                              centerV, radius)) {
        result.failureReason = "CollinearPoints";
        return result;
    }
    if (!(radius > 0.0) || !std::isfinite(radius) ||
        radius > options_.maxArcRadiusMm) {
        result.failureReason = "RadiusOutOfRange";
        return result;
    }

    const double theta0 =
        std::atan2(p0.unchecked(ax.v) - centerV, p0.unchecked(ax.u) - centerU);
    const double theta1 =
        std::atan2(p1.unchecked(ax.v) - centerV, p1.unchecked(ax.u) - centerU);
    const double thetaM =
        std::atan2(pm.unchecked(ax.v) - centerV, pm.unchecked(ax.u) - centerU);

    double d = theta1 - theta0;
    double dm = thetaM - theta0;
    double sweep = 0.0;
    if (counterClockwise) {
        d = std::fmod(d, kTwoPi);
        if (d <= 0.0) d += kTwoPi;
        dm = std::fmod(dm, kTwoPi);
        if (dm < 0.0) dm += kTwoPi;
        if (dm > d + kAngularFitToleranceRad) {
            result.failureReason = "MidpointNotOnArc";
            return result;
        }
        sweep = d;
    } else {
        d = std::fmod(d, kTwoPi);
        if (d >= 0.0) d -= kTwoPi;
        dm = std::fmod(dm, kTwoPi);
        if (dm > 0.0) dm -= kTwoPi;
        if (dm < d - kAngularFitToleranceRad) {
            result.failureReason = "MidpointNotOnArc";
            return result;
        }
        sweep = d;
    }
    if (!std::isfinite(sweep) || sweep == 0.0) {
        result.failureReason = "ZeroSweep";
        return result;
    }

    RVec center = RVec::zero(dim);
    center[ax.u] = centerU;
    center[ax.v] = centerV;
    if (dim == 3) center[ax.w] = p0.unchecked(ax.w);

    ExportedPrimitive prim;
    prim.kind = counterClockwise ? PrimitiveKind::ArcCCW : PrimitiveKind::ArcCW;
    prim.sourceS0 = s0;
    prim.sourceS1 = s1;
    prim.begin = p0;
    prim.end = p1;
    prim.plane = plane;
    prim.center = center;
    prim.radiusMm = radius;
    prim.sweepRad = sweep;

    prim.certificate = certifier_.certifyArc(interval, plane, center, radius, sweep);
    if (prim.certificate.feasible) {
        result.success = true;
        result.primitive = std::move(prim);
        return result;
    }
    result.failureReason = prim.certificate.rejectionReason;

    // In fast mode the constructive fixed-end attempt is skipped unless
    // explicitly re-enabled: its branch-and-bound search is the dominant
    // compression cost on non-arc geometry, and recompressed input — the
    // fast mode's target — carries exact arc pieces that the direct
    // three-point fit above already certifies. Strict mode always runs
    // the complete gate, so the piecewise-linear exactness claim of
    // OptimalityMode::PieceVertexOptimal is unaffected.
    if (options_.optimalityMode == OptimalityMode::FastGreedyContinuous &&
        !options_.enableArcSecondChanceInFastMode) {
        return result;
    }

    // Constructive fixed-end vertex-annulus attempt for polyline input.
    //
    // This uses the radial vertex constraints from §8.4.2 and certifies the
    // resulting candidate. The §8.4.3 gate — a complete certified existence
    // proof over all centers that also encodes continuous source-edge and
    // angular-sector constraints — is intentionally not implemented here, so
    // the compressor must not claim a proof-complete fixed-end arc optimum.
    // The certificate remains authoritative for every candidate produced.
    bool allLines = true;
    for (const auto& ps : interval.spans()) {
        const auto* active = ps.active();
        if (!active || active->degree() != 1) {
            allLines = false;
            break;
        }
    }
    if (!allLines) return result;

    const double geoTol =
        options_.toleranceMm - options_.textEmissionMarginMm;
    const double eps =
        (geoTol - options_.certificateSafetyMarginMm) / (1.0 + 1e-12);
    if (!(eps > 0.0)) return result;

    // Center parameterization on the perpendicular bisector.
    const double c = chordPlane;
    const double mu = 0.5 * (p0.unchecked(ax.u) + p1.unchecked(ax.u));
    const double mv = 0.5 * (p0.unchecked(ax.v) + p1.unchecked(ax.v));
    const double du = (p1.unchecked(ax.u) - p0.unchecked(ax.u)) / c;
    const double dv = (p1.unchecked(ax.v) - p0.unchecked(ax.v)) / c;
    const double nu = -dv;
    const double nv = du;
    const double h = 0.5 * c;
    if (h > options_.maxArcRadiusMm) return result;
    const double lambdaCap =
        std::sqrt(std::max(0.0, options_.maxArcRadiusMm * options_.maxArcRadiusMm -
                                    h * h));
    const double lambdaMin = -lambdaCap;
    const double lambdaMax = lambdaCap;

    AnnulusParams ap;
    ap.mu = mu;
    ap.mv = mv;
    ap.nu = nu;
    ap.nv = nv;
    ap.h = h;
    ap.lambdaMin = lambdaMin;
    ap.lambdaMax = lambdaMax;
    ap.eps = eps;

    // Intermediate vertices: all piece boundaries strictly inside the interval.
    std::vector<RVec> vertices;
    {
        const auto spans = interval.spans();
        for (std::size_t i = 0; i + 1 < spans.size(); ++i) {
            vertices.push_back(interval.evaluatePosition(spans[i].globalS1));
        }
    }
    std::vector<std::pair<double, double>> vertsUV;
    vertsUV.reserve(vertices.size());
    for (const RVec& P : vertices) {
        vertsUV.emplace_back(P.unchecked(ax.u), P.unchecked(ax.v));
    }

    FeasibleSet feasible = vertexAnnulusFeasibleSet(vertsUV, ap);
    if (feasible.empty()) return result;

    const auto tryLambda = [&](double lambda) -> FitResult {
        FitResult attempt;
        const double annCenterU = mu + lambda * nu;
        const double annCenterV = mv + lambda * nv;
        const double annRadius = std::sqrt(h * h + lambda * lambda);

        const double aTheta0 = std::atan2(p0.unchecked(ax.v) - annCenterV,
                                          p0.unchecked(ax.u) - annCenterU);
        const double aTheta1 = std::atan2(p1.unchecked(ax.v) - annCenterV,
                                          p1.unchecked(ax.u) - annCenterU);
        double aSweep = aTheta1 - aTheta0;
        if (counterClockwise) {
            aSweep = std::fmod(aSweep, kTwoPi);
            if (aSweep <= 0.0) aSweep += kTwoPi;
        } else {
            aSweep = std::fmod(aSweep, kTwoPi);
            if (aSweep >= 0.0) aSweep -= kTwoPi;
        }

        RVec annCenter = RVec::zero(dim);
        annCenter[ax.u] = annCenterU;
        annCenter[ax.v] = annCenterV;
        if (dim == 3) annCenter[ax.w] = p0.unchecked(ax.w);

        ExportedPrimitive annPrim;
        annPrim.kind =
            counterClockwise ? PrimitiveKind::ArcCCW : PrimitiveKind::ArcCW;
        annPrim.sourceS0 = s0;
        annPrim.sourceS1 = s1;
        annPrim.begin = p0;
        annPrim.end = p1;
        annPrim.plane = plane;
        annPrim.center = annCenter;
        annPrim.radiusMm = annRadius;
        annPrim.sweepRad = aSweep;

        annPrim.certificate =
            certifier_.certifyArc(interval, plane, annCenter, annRadius, aSweep);
        if (annPrim.certificate.feasible) {
            attempt.success = true;
            attempt.primitive = std::move(annPrim);
        } else {
            attempt.failureReason = annPrim.certificate.rejectionReason;
        }
        return attempt;
    };

    // ------------------------------------------------------------------
    // §8.4.3 complete fixed-end existence gate: certified 1-D
    // branch-and-bound over the bisector parameter lambda. The vertex
    // annulus above supplies a necessary domain restriction; inside it we
    // prune lambda-intervals whose edge-interior radial, angular-sector,
    // and sweep constraints are provably violated everywhere, and certify
    // midpoint witnesses with the authoritative arc certificate.
    // ------------------------------------------------------------------

    // Perpendicular constancy is lambda-independent: every candidate arc
    // uses center.w = begin.w, so out-of-plane source variation makes the
    // whole family infeasible before any search.
    if (dim == 3) {
        const double w0 = p0.unchecked(ax.w);
        double wMaxDev = std::abs(p1.unchecked(ax.w) - w0);
        for (const RVec& V : vertices) {
            wMaxDev =
                std::max(wMaxDev, std::abs(V.unchecked(ax.w) - w0));
        }
        if (wMaxDev > options_.perpendicularConstantTolMm) {
            result.failureReason = "OutOfPlaneVariation";
            return result;
        }
    }

    // Straight source edges in canonical (u,v) coordinates. Consecutive
    // polyline vertices always lie on a single degree-1 piece, so each
    // edge is exactly straight.
    struct EdgeUV {
        double au = 0.0, av = 0.0, bu = 0.0, bv = 0.0;
    };
    std::vector<EdgeUV> edges;
    {
        std::vector<std::pair<double, double>> pts;
        pts.reserve(vertices.size() + 2);
        pts.push_back({p0.unchecked(ax.u), p0.unchecked(ax.v)});
        for (const RVec& V : vertices) {
            pts.push_back({V.unchecked(ax.u), V.unchecked(ax.v)});
        }
        pts.push_back({p1.unchecked(ax.u), p1.unchecked(ax.v)});
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            edges.push_back({pts[i].first, pts[i].second, pts[i + 1].first,
                             pts[i + 1].second});
        }
    }

    const auto sweepForLambda = [&](double lambda) {
        const double cu = mu + lambda * nu;
        const double cv = mv + lambda * nv;
        const double t0 = std::atan2(p0.unchecked(ax.v) - cv,
                                      p0.unchecked(ax.u) - cu);
        const double t1 = std::atan2(p1.unchecked(ax.v) - cv,
                                      p1.unchecked(ax.u) - cu);
        double sw = t1 - t0;
        if (counterClockwise) {
            sw = std::fmod(sw, kTwoPi);
            if (sw <= 0.0) sw += kTwoPi;
        } else {
            sw = std::fmod(sw, kTwoPi);
            if (sw >= 0.0) sw -= kTwoPi;
        }
        return sw;
    };

    // Exact point evaluation of the necessary constraint conjunction:
    // per-edge radial containment including the interior stationary point
    // of rho^2(t), per-edge angular sign, and the normalized sweep bound.
    const auto pointOk = [&](double lambda) {
        const double ou = mu + lambda * nu;
        const double ov = mv + lambda * nv;
        const double r = std::sqrt(h * h + lambda * lambda);
        for (const EdgeUV& e : edges) {
            const double eu = e.bu - e.au;
            const double ev = e.bv - e.av;
            const double a2 = eu * eu + ev * ev;
            if (!(a2 > 0.0)) continue;
            const double wx = e.au - ou;
            const double wy = e.av - ov;
            const double b2 = 2.0 * (wx * eu + wy * ev);
            const double c2 = wx * wx + wy * wy;
            const double tStar = std::clamp(-b2 / (2.0 * a2), 0.0, 1.0);
            double r2min = std::numeric_limits<double>::infinity();
            double r2max = 0.0;
            for (double t : {0.0, 1.0, tStar}) {
                const double r2 = a2 * t * t + b2 * t + c2;
                r2min = std::min(r2min, r2);
                r2max = std::max(r2max, r2);
            }
            const double rhoMin = std::sqrt(std::max(0.0, r2min));
            const double rhoMax = std::sqrt(std::max(0.0, r2max));
            const double dev =
                std::max(std::abs(rhoMin - r), std::abs(rhoMax - r));
            if (dev > eps) return false;
            const double cr = wx * ev - wy * eu;
            const double angEps = 1e-14 * std::max(1.0, std::abs(cr));
            if (counterClockwise ? (cr < -angEps) : (cr > angEps)) {
                return false;
            }
        }
        const double sw = sweepForLambda(lambda);
        return std::isfinite(sw) && sw != 0.0 &&
               std::abs(sw) <= options_.maxArcSweepRad;
    };

    // Interval evaluation: returns true only when some constraint is
    // provably violated for EVERY lambda in [lo,hi] (and every edge
    // parameter), making the whole box infeasible.
    const auto boxViolates = [&](double lo, double hi) {
        const double lam2min = (lo <= 0.0 && hi >= 0.0)
                                   ? 0.0
                                   : std::min(lo * lo, hi * hi);
        const double lam2max = std::max(lo * lo, hi * hi);
        const double rLo = std::sqrt(h * h + lam2min);
        const double rHi = std::sqrt(h * h + lam2max);

        // Sweep bound via the chord/radius relation. For lambda > 0 the
        // center lies to the left of p0->p1: CCW takes the minor arc,
        // CW the major one; lambda < 0 swaps the branches.
        {
            const double argHi = std::min(1.0, h / rHi);
            const double argLo = std::min(1.0, h / rLo);
            const double minorLo = 2.0 * std::asin(argHi);
            const double minorHi = 2.0 * std::asin(argLo);
            bool sweepPossible = false;
            if (hi > 0.0) {
                const double sLo = counterClockwise ? minorLo
                                                    : kTwoPi - minorHi;
                if (sLo <= options_.maxArcSweepRad) sweepPossible = true;
            }
            if (lo < 0.0) {
                const double sLo = counterClockwise ? kTwoPi - minorHi
                                                    : minorLo;
                if (sLo <= options_.maxArcSweepRad) sweepPossible = true;
            }
            if (!sweepPossible) return true;
        }

        for (const EdgeUV& e : edges) {
            const double eu = e.bu - e.au;
            const double ev = e.bv - e.av;
            const double a2 = eu * eu + ev * ev;
            if (!(a2 > 0.0)) continue;

            const double ouLo = std::min(mu + lo * nu, mu + hi * nu);
            const double ouHi = std::max(mu + lo * nu, mu + hi * nu);
            const double ovLo = std::min(mv + lo * nv, mv + hi * nv);
            const double ovHi = std::max(mv + lo * nv, mv + hi * nv);
            const Iv dOu{e.au - ouHi, e.au - ouLo};
            const Iv dOv{e.av - ovHi, e.av - ovLo};

            // rho^2(t) = a2 t^2 + b t + c with t in [0,1]; interval bounds
            // over the lambda box (t and lambda treated independently —
            // conservative).
            const Iv bIv = ivScale(
                ivAdd(ivScale(dOu, eu), ivScale(dOv, ev)), 2.0);
            const Iv cIv = ivAdd(ivSquare(dOu), ivSquare(dOv));
            const double rho2Lo = cIv.lo + std::min(0.0, bIv.lo);
            const double rho2Hi = cIv.hi + std::max(0.0, bIv.hi) + a2;
            const double rhoLo = std::sqrt(std::max(0.0, rho2Lo));
            const double rhoHi = std::sqrt(std::max(0.0, rho2Hi));

            if (rhoLo - rHi > eps) return true; // every point too far out
            if (rLo - rhoHi > eps) return true; // every point too close in

            const Iv crIv = ivSub(ivScale(dOu, ev), ivScale(dOv, eu));
            const double crScale =
                1e-14 * std::max({1.0, std::abs(crIv.lo), std::abs(crIv.hi)});
            if (counterClockwise ? (crIv.hi < -crScale)
                                 : (crIv.lo > crScale)) {
                return true;
            }
        }
        return false;
    };

    // Boundary witnesses first: interval endpoints and isolated feasible
    // points are exactly where vertex constraints are tight, so they are
    // certified unconditionally (the certificate stays authoritative).
    std::string lastReason;
    auto tryWitness = [&](double lambda) -> bool {
        FitResult attempt = tryLambda(lambda);
        if (attempt.success) {
            result.success = true;
            result.primitive = std::move(attempt.primitive);
            return true;
        }
        lastReason = attempt.failureReason;
        return false;
    };
    for (const auto& iv : feasible.intervals) {
        if (tryWitness(iv.lo) || tryWitness(iv.hi)) return result;
    }
    for (double pt : feasible.points) {
        if (tryWitness(pt)) return result;
    }

    // Branch-and-bound over the vertex-feasible domain.
    struct LamBox {
        double lo = 0.0;
        double hi = 0.0;
    };
    std::vector<LamBox> work;
    if (vertices.empty()) {
        work.push_back({lambdaMin, lambdaMax});
    } else {
        for (const auto& iv : feasible.intervals) {
            work.push_back({iv.lo, iv.hi});
        }
    }
    const double lambdaFloor =
        std::max(1e-12, 1e-12 *
                            std::max(std::abs(lambdaMin), std::abs(lambdaMax)));
    constexpr std::size_t kMaxBnBIterations = 100000;
    constexpr std::size_t kMaxWitnessAttempts = 512;
    std::size_t iterations = 0;
    std::size_t witnessAttempts = 0;
    bool inconclusive = false;
    std::size_t head = 0;
    while (head < work.size()) {
        if (++iterations > kMaxBnBIterations ||
            witnessAttempts >= kMaxWitnessAttempts) {
            inconclusive = true;
            break;
        }
        const LamBox box = work[head++];
        const double mid = 0.5 * (box.lo + box.hi);
        if (pointOk(mid)) {
            ++witnessAttempts;
            if (tryWitness(mid)) return result;
        }
        if (boxViolates(box.lo, box.hi)) continue;
        if (box.hi - box.lo <= lambdaFloor) continue;
        work.push_back({box.lo, mid});
        work.push_back({mid, box.hi});
    }
    if (!inconclusive) {
        // Every box was pruned or reached the resolution floor with a
        // failed midpoint: no certifiable center exists within the
        // declared numerical resolution.
        result.failureReason =
            lastReason.empty() ? "NoCertifiedFixedEndArc" : lastReason;
        return result;
    }

    // Inconclusive: fall back to the dense constructive candidate sweep.
    std::vector<double> candidateLambdas;
    if (vertices.empty()) {
        candidateLambdas.push_back(0.0);
    } else {
        for (const auto& iv : feasible.intervals) {
            candidateLambdas.push_back(0.5 * (iv.lo + iv.hi));
        }
        for (double pt : feasible.points) candidateLambdas.push_back(pt);
    }
    for (double lambda : candidateLambdas) {
        if (tryWitness(lambda)) return result;
    }
    result.failureReason = lastReason.empty() ? "NoCertifiedFixedEndArc"
                                              : lastReason;
    return result;
}

bool PrimitiveFitter::arcVertexAnnulusFeasible(
    const RVec& begin, const RVec& end, ExportArcPlane plane,
    const std::vector<RVec>& interiorVertices) const {
    const std::size_t dim = begin.dim();
    if (dim != 2 && dim != 3) return true; // cannot prove -> do not prune
    if (dim == 2 && plane != ExportArcPlane::XY) return true;
    const PlaneAxes2 ax = planeAxes2(plane);

    const double chordPlane =
        std::hypot(end.unchecked(ax.u) - begin.unchecked(ax.u),
                   end.unchecked(ax.v) - begin.unchecked(ax.v));
    if (!(chordPlane > 1e-12)) return true; // degenerate chord: no pruning

    const double geoTol =
        options_.toleranceMm - options_.textEmissionMarginMm;
    const double eps =
        (geoTol - options_.certificateSafetyMarginMm) / (1.0 + 1e-12);
    if (!(eps > 0.0)) return false; // tolerance exhausted: proven infeasible

    const double c = chordPlane;
    const double mu = 0.5 * (begin.unchecked(ax.u) + end.unchecked(ax.u));
    const double mv = 0.5 * (begin.unchecked(ax.v) + end.unchecked(ax.v));
    const double du = (end.unchecked(ax.u) - begin.unchecked(ax.u)) / c;
    const double dv = (end.unchecked(ax.v) - begin.unchecked(ax.v)) / c;
    const double nu = -dv;
    const double nv = du;
    const double h = 0.5 * c;
    if (!(h <= options_.maxArcRadiusMm)) return false;
    const double lambdaCap =
        std::sqrt(std::max(0.0, options_.maxArcRadiusMm * options_.maxArcRadiusMm -
                                    h * h));
    if (!(lambdaCap >= 0.0) || !std::isfinite(lambdaCap)) return false;

    if (interiorVertices.empty()) return true;

    AnnulusParams ap;
    ap.mu = mu;
    ap.mv = mv;
    ap.nu = nu;
    ap.nv = nv;
    ap.h = h;
    ap.lambdaMin = -lambdaCap;
    ap.lambdaMax = lambdaCap;
    ap.eps = eps;

    std::vector<std::pair<double, double>> vertsUV;
    vertsUV.reserve(interiorVertices.size());
    for (const RVec& P : interiorVertices) {
        vertsUV.emplace_back(P.unchecked(ax.u), P.unchecked(ax.v));
    }
    return !vertexAnnulusFeasibleSet(vertsUV, ap).empty();
}

FitResult PrimitiveFitter::fitExactInputFullCircle(
    const PathIntervalView& interval, ExportArcPlane plane,
    bool counterClockwise) const {
    FitResult result;
    const std::size_t dim = interval.path().dim();
    const PlaneAxes2 ax = planeAxes2(plane);

    const double s0 = interval.s0();
    const double s1 = interval.s1();
    const RVec p0 = interval.evaluatePosition(s0);
    const RVec pa = interval.evaluatePosition(s0 + (s1 - s0) / 3.0);
    const RVec pb = interval.evaluatePosition(s0 + 2.0 * (s1 - s0) / 3.0);

    double centerU = 0.0, centerV = 0.0, radius = 0.0;
    if (!circleThrough3Points(p0.unchecked(ax.u), p0.unchecked(ax.v),
                              pa.unchecked(ax.u), pa.unchecked(ax.v),
                              pb.unchecked(ax.u), pb.unchecked(ax.v), centerU,
                              centerV, radius)) {
        result.failureReason = "CollinearPoints";
        return result;
    }
    if (!(radius > 0.0) || !std::isfinite(radius) ||
        radius > options_.maxArcRadiusMm) {
        result.failureReason = "RadiusOutOfRange";
        return result;
    }

    RVec center = RVec::zero(dim);
    center[ax.u] = centerU;
    center[ax.v] = centerV;
    if (dim == 3) center[ax.w] = p0.unchecked(ax.w);

    const double sweep = counterClockwise ? kTwoPi : -kTwoPi;

    ExportedPrimitive prim;
    prim.kind = counterClockwise ? PrimitiveKind::ArcCCW : PrimitiveKind::ArcCW;
    prim.sourceS0 = s0;
    prim.sourceS1 = s1;
    prim.begin = p0;
    prim.end = p0;
    prim.plane = plane;
    prim.center = center;
    prim.radiusMm = radius;
    prim.sweepRad = sweep;

    prim.certificate =
        certifier_.certifyArc(interval, plane, center, radius, sweep);
    if (!prim.certificate.feasible) {
        result.failureReason = prim.certificate.rejectionReason;
        return result;
    }
    // Exact-circle recognition: the recognition threshold never replaces the
    // user tolerance.
    if (!(prim.certificate.upperMm <= options_.exactCircularInputTolMm)) {
        result.failureReason = "NotExactCircle";
        return result;
    }
    result.success = true;
    result.primitive = std::move(prim);
    return result;
}

} // namespace GCodeExport
