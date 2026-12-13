/**
 * @file CircularArcFitter.cpp
 * @brief Exact rational arc fitting from tessellated polylines (see header)
 */

#include "tether/motion_planner/geometry/recompress/CircularArcFitter.hpp"
#include "tether/motion_planner/geometry/recompress/detail/NurbsBasis.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include <cstdio>
#include <cstdlib>

namespace tether::motion::recompress {

namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kTwoPi = 2.0 * M_PI;
constexpr double kEps = 1e-12;

/**One candidate circular arc over a vertex window [s, e]. */
struct ArcCandidate {
    bool ok = false;
    const char* reason = "";
    double cx = 0.0, cy = 0.0, r = 0.0;
    double a0 = 0.0;
    double sweep = 0.0;
    double deviation = std::numeric_limits<double>::infinity();
    std::size_t splitHint = 0;
};

/**Wrap an angle difference into (0, 2π]. */
double wrapPositive(double a) {
    a = std::fmod(a, kTwoPi);
    if (a <= 0.0) a += kTwoPi;
    return a;
}

/**
 * Total signed turning of the polyline over vertices [s, e]:
 * Σ atan2(cross(e1,e2), dot(e1,e2)) at the interior vertices.
 */
double windingOf(const std::vector<RVec>& vts, std::size_t s, std::size_t e) {
    double w = 0.0;
    for (std::size_t i = s + 1; i < e; ++i) {
        const RVec e1 = vts[i] - vts[i - 1];
        const RVec e2 = vts[i + 1] - vts[i];
        const double cross = e1[0] * e2[1] - e1[1] * e2[0];
        const double dot = e1[0] * e2[0] + e1[1] * e2[1];
        if (std::hypot(e1[0], e1[1]) < kEps ||
            std::hypot(e2[0], e2[1]) < kEps)
            continue;
        w += std::atan2(cross, dot);
    }
    return w;
}

/**Golden-section minimization of `f` on [a, b]. */
template <typename Fn>
double goldenMin(const Fn& f, double a, double b, int iters = 120) {
    constexpr double kPhi = 0.6180339887498949;
    double c = b - kPhi * (b - a);
    double d = a + kPhi * (b - a);
    double fc = f(c), fd = f(d);
    for (int i = 0; i < iters; ++i) {
        if (fc < fd) {
            b = d; d = c; fd = fc;
            c = b - kPhi * (b - a);
            fc = f(c);
        } else {
            a = c; c = d; fc = fd;
            d = a + kPhi * (b - a);
            fd = f(d);
        }
    }
    return 0.5 * (a + b);
}

/**
 * @brief Bisector-parameterized circle through vts[s] and vts[e].
 *
 * Returns the minimizing t, the center and radius, and the max radial
 * residual. `ok == false` means the geometry cannot be a circle at all
 * (coincident endpoints, degenerate chord).
 */
ArcCandidate fitCircleThroughEndpoints(const std::vector<RVec>& vts,
                                       std::size_t s, std::size_t e,
                                       const CircularArcFitConfig& cfg) {
    ArcCandidate out;
    const RVec& A = vts[s];
    const RVec& B = vts[e];
    const double dx = B[0] - A[0];
    const double dy = B[1] - A[1];
    const double L = std::hypot(dx, dy);
    if (L < kEps) {
        out.reason = "degenerate-chord";
        return out;
    }
    const double mx = 0.5 * (A[0] + B[0]);
    const double my = 0.5 * (A[1] + B[1]);
    const double nx = -dy / L;
    const double ny = dx / L;

    // Scale-relative bracket. A chord-relative bracket alone is wrong for
    // shallow arcs: there the center sits far outside the chord (|t| ≈ r ≫ L),
    // while for near-closed sweeps L → 0 but the radius does not. Combine the
    // chord, the vertex extent and a sagitta-derived |t| estimate.
    double scale = L;
    double hMax = 0.0;
    for (std::size_t i = s; i <= e; ++i) {
        scale = std::max(scale, std::hypot(vts[i][0] - mx, vts[i][1] - my));
        if (i == s || i == e) continue;
        // Signed distance of v_i from the chord line (positive along n).
        const double h = (vts[i][0] - A[0]) * (-dy / L) +
                         (vts[i][1] - A[1]) * (dx / L);
        if (std::abs(h) > std::abs(hMax)) hMax = h;
    }
    // Sagitta relation: a point at height h from the chord implies
    // t = (h² − (L/2)²) / (2h).
    double tEst = 0.0;
    if (std::abs(hMax) > 1e-9)
        tEst = (hMax * hMax - 0.25 * L * L) / (2.0 * hMax);
    double half = std::max(10.0 * L, 4.0 * scale);
    half = std::max(half, 3.0 * std::abs(tEst) + 10.0 * L);
    const double tLo = -half, tHi = half;

    auto residualAt = [&](double t) {
        const double cx = mx + t * nx;
        const double cy = my + t * ny;
        const double r = std::sqrt(0.25 * L * L + t * t);
        double worst = 0.0;
        for (std::size_t i = s + 1; i < e; ++i) {
            const double d = std::hypot(vts[i][0] - cx, vts[i][1] - cy);
            worst = std::max(worst, std::abs(d - r));
        }
        return worst;
    };

    // Coarse bracket scan seeds a unimodal window for golden section.
    constexpr int kCoarse = 128;
    double tBest = tLo, fBest = residualAt(tLo);
    for (int k = 1; k <= kCoarse; ++k) {
        const double t = tLo + (tHi - tLo) * k / kCoarse;
        const double f = residualAt(t);
        if (f < fBest) { fBest = f; tBest = t; }
    }
    const double step = (tHi - tLo) / kCoarse;
    const double a = std::max(tLo, tBest - step);
    const double b = std::min(tHi, tBest + step);
    const double tStar = goldenMin(residualAt, a, b);

    out.cx = mx + tStar * nx;
    out.cy = my + tStar * ny;
    out.r = std::sqrt(0.25 * L * L + tStar * tStar);
    if (out.r > cfg.maxRadiusMm) {
        out.reason = "line-like";
        return out;
    }
    if (out.r < cfg.minRadiusMm) {
        out.reason = "radius-too-small";
        return out;
    }
    out.ok = true;
    return out;
}

/**Max sagitta (arc-vs-chord deviation between vertices) for radius r. */
double maxSagitta(const std::vector<RVec>& vts, std::size_t s, std::size_t e,
                  double r) {
    double worst = 0.0;
    for (std::size_t i = s; i < e; ++i) {
        const double chord = std::hypot(vts[i + 1][0] - vts[i][0],
                                        vts[i + 1][1] - vts[i][1]);
        worst = std::max(worst, chord * chord / (8.0 * r));
    }
    return worst;
}

/**
 * @brief Verify the emitted pieces form a G0 chain (and, when applicable,
 *        that the chain's ends coincide with the span's end vertices).
 *
 * Every fitted piece must start exactly where its predecessor ended: the
 * downstream motion planner and G-code exporter reject non-G0-connected
 * paths. A fitter that cannot pin its endpoints must decline instead of
 * emitting a path with a sub-tolerance gap.
 */
bool piecesChained(const std::vector<NurbsCurve>& pieces,
                   const RVec& spanStart, const RVec& spanEnd,
                   bool checkSpanEnds, double tol = 1e-9) {
    if (pieces.empty()) return false;
    for (std::size_t i = 0; i + 1 < pieces.size(); ++i) {
        if (pieces[i].endPoint().distanceTo(pieces[i + 1].startPoint()) > tol)
            return false;
    }
    if (checkSpanEnds) {
        if (pieces.front().startPoint().distanceTo(spanStart) > tol)
            return false;
        if (pieces.back().endPoint().distanceTo(spanEnd) > tol) return false;
    }
    return true;
}

/**
 * Build the arc for an accepted center/radius and validate direction and
 * end tangents. Fills `out.sweep`/`out.a0` on success.
 */
bool finalizeArc(const std::vector<RVec>& vts, std::size_t s, std::size_t e,
                 const CircularArcFitConfig& cfg, double winding,
                 ArcCandidate& out) {
    const double a0 = std::atan2(vts[s][1] - out.cy, vts[s][0] - out.cx);
    const double a1 = std::atan2(vts[e][1] - out.cy, vts[e][0] - out.cx);
    const double ccw = wrapPositive(a1 - a0);
    const double cw = ccw - kTwoPi;
    const double sweep = std::abs(ccw - winding) <= std::abs(cw - winding)
                             ? ccw
                             : cw;
    if (std::abs(sweep) < 1e-9 || std::abs(sweep) > kTwoPi - 1e-6) {
        out.reason = "degenerate-sweep";
        return false;
    }
    if (std::abs(winding) > 1e-9 && (sweep > 0.0) != (winding > 0.0)) {
        out.reason = "orientation";
        return false;
    }

    // End-tangent agreement (protects velocity junctions downstream).
    const double dir = sweep > 0.0 ? 1.0 : -1.0;
    const double tStartAng = a0;
    const double tEndAng = a0 + sweep;
    const double tanStartX = -std::sin(tStartAng) * dir;
    const double tanStartY = std::cos(tStartAng) * dir;
    const double tanEndX = -std::sin(tEndAng) * dir;
    const double tanEndY = std::cos(tEndAng) * dir;

    const double sdx = vts[s + 1][0] - vts[s][0];
    const double sdy = vts[s + 1][1] - vts[s][1];
    const double edx = vts[e][0] - vts[e - 1][0];
    const double edy = vts[e][1] - vts[e - 1][1];
    const double sl = std::hypot(sdx, sdy);
    const double el = std::hypot(edx, edy);
    const double cosMax = std::cos(cfg.tangentDeviationDeg * kDegToRad);
    if (sl > kEps) {
        const double dot = (sdx / sl) * tanStartX + (sdy / sl) * tanStartY;
        if (dot < cosMax) { out.reason = "start-tangent"; return false; }
    }
    if (el > kEps) {
        const double dot = (edx / el) * tanEndX + (edy / el) * tanEndY;
        if (dot < cosMax) { out.reason = "end-tangent"; return false; }
    }

    out.a0 = a0;
    out.sweep = sweep;
    return true;
}

/**Build the NURBS arc piece for a finalized candidate over vts[s]. */
NurbsCurve buildArc(const std::vector<RVec>& vts, std::size_t s,
                    const ArcCandidate& c) {
    const std::size_t dim = vts[s].dim();
    RVec center = vts[s];
    center[0] = c.cx;
    center[1] = c.cy;
    RVec axis1 = RVec::zero(dim);
    axis1[0] = 1.0;
    RVec axis2 = RVec::zero(dim);
    axis2[1] = 1.0;
    return NurbsCurve::fromArc(center, c.r, axis1, axis2, c.a0, c.sweep);
}

/**Renormalized chord parameters for the sub-chain [s, e]. */
bool windowParams(const SpanInput& span, std::size_t s, std::size_t e,
                  std::vector<double>& out) {
    const double base = span.chordParams[s];
    const double total = span.chordParams[e] - base;
    if (total <= kEps) return false;
    out.resize(e - s + 1);
    for (std::size_t i = s; i <= e; ++i)
        out[i - s] = (span.chordParams[i] - base) / total;
    return true;
}

/**Slice the vertex sub-chain [s, e]. */
std::vector<RVec> windowVertices(const std::vector<RVec>& vts, std::size_t s,
                                 std::size_t e) {
    return std::vector<RVec>(vts.begin() + s, vts.begin() + e + 1);
}

/**
 * @brief Try a single arc over the window [s, e]; certify it on success.
 *
 * Returns ok == false with `reason`/`splitHint` set when the window is not a
 * certifiable circular arc.
 */
ArcCandidate tryArcWindow(const SpanInput& span, std::size_t s, std::size_t e,
                          const CircularArcFitConfig& cfg, double tolerance,
                          const HausdorffCertifier& certifier) {
    // Planarity is a per-window property: the self-segmenting driver skips
    // non-planar pieces (z-hops, layer-change vertices) individually, so a
    // single z-moving piece must not poison arc fitting for its neighbours.
    // A helix-like window is not a planar arc and is rejected here before
    // the (much more expensive) circle fit and certification run.
    if (span.vertices.front().dim() >= 3) {
        double zmin = span.vertices[s][2], zmax = span.vertices[s][2];
        for (std::size_t i = s + 1; i <= e; ++i) {
            zmin = std::min(zmin, span.vertices[i][2]);
            zmax = std::max(zmax, span.vertices[i][2]);
        }
        if (zmax - zmin > cfg.planeZTolerance) {
            ArcCandidate rej;
            rej.reason = "non-planar-window";
            rej.splitHint = s + (e - s) / 2;
            return rej;
        }
    }
    ArcCandidate cand = fitCircleThroughEndpoints(span.vertices, s, e, cfg);
    if (!cand.ok) {
        cand.splitHint = s + (e - s) / 2;
        return cand;
    }
    const double sagitta = maxSagitta(span.vertices, s, e, cand.r);
    const double radial = [&] {
        double worst = 0.0;
        for (std::size_t i = s + 1; i < e; ++i) {
            const double d = std::hypot(span.vertices[i][0] - cand.cx,
                                        span.vertices[i][1] - cand.cy);
            worst = std::max(worst, std::abs(d - cand.r));
        }
        return worst;
    }();
    if (radial + sagitta > tolerance) {
        cand.ok = false;
        cand.reason = "residual";
        cand.splitHint = s + (e - s) / 2;
        return cand;
    }
    const double winding = windingOf(span.vertices, s, e);
    if (!finalizeArc(span.vertices, s, e, cfg, winding, cand)) {
        cand.ok = false;
        cand.splitHint = s + (e - s) / 2;
        return cand;
    }

    // Numerical certification against the sub-polyline (belt and braces).
    try {
        const NurbsCurve arc = buildArc(span.vertices, s, cand);
        std::vector<double> params;
        if (!windowParams(span, s, e, params)) {
            cand.ok = false;
            cand.reason = "degenerate-params";
            return cand;
        }
        const auto cert = certifier.certify(arc, windowVertices(span.vertices, s, e),
                                           params, tolerance);
        if (!cert.ok) {
            cand.ok = false;
            cand.reason = "certification";
            cand.splitHint = s + std::min<std::size_t>(cert.splitHint,
                                                       e - s - 1);
            return cand;
        }
        // Report the analytic bound (radial residual for direction 1, chord
        // sagitta for direction 2) rather than the certifier's deliberately
        // conservative interval bound — it is exact for circular geometry.
        cand.deviation = radial + sagitta;
    } catch (const std::exception&) {
        cand.ok = false;
        cand.reason = "degenerate-arc";
        return cand;
    }
    return cand;
}

/**Kasa least-squares circle fit (full-circle / closed-loop path). */
bool kasaFit(const std::vector<RVec>& vts, std::size_t s, std::size_t e,
             double& cx, double& cy, double& r) {
    double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
    double sxz = 0, syz = 0, sz = 0;
    const double n = static_cast<double>(e - s);
    if (n < 3.0) return false;
    for (std::size_t i = s; i < e; ++i) {  // exclude the duplicated last vertex
        const double x = vts[i][0], y = vts[i][1];
        const double z = x * x + y * y;
        sx += x; sy += y;
        sxx += x * x; sxy += x * y; syy += y * y;
        sxz += x * z; syz += y * z; sz += z;
    }
    // Solve [sxx sxy sx; sxy syy sy; sx sy n] · [D E F]ᵀ = −[sxz syz sz]ᵀ
    double A[3][4] = {
        {sxx, sxy, sx, -sxz},
        {sxy, syy, sy, -syz},
        {sx, sy, n, -sz},
    };
    for (int k = 0; k < 3; ++k) {
        int piv = k;
        for (int i = k + 1; i < 3; ++i)
            if (std::abs(A[i][k]) > std::abs(A[piv][k])) piv = i;
        if (std::abs(A[piv][k]) < 1e-12) return false;
        if (piv != k)
            for (int j = 0; j < 4; ++j) std::swap(A[k][j], A[piv][j]);
        for (int i = k + 1; i < 3; ++i) {
            const double f = A[i][k] / A[k][k];
            for (int j = k; j < 4; ++j) A[i][j] -= f * A[k][j];
        }
    }
    double sol[3];
    for (int i = 2; i >= 0; --i) {
        double sum = A[i][3];
        for (int j = i + 1; j < 3; ++j) sum -= A[i][j] * sol[j];
        sol[i] = sum / A[i][i];
    }
    cx = -0.5 * sol[0];
    cy = -0.5 * sol[1];
    const double r2 = cx * cx + cy * cy - sol[2];
    if (r2 <= 0.0) return false;
    r = std::sqrt(r2);
    return true;
}

} // namespace

FitOutcome CircularArcFitter::tryFit(const SpanInput& span, double tolerance,
                                     const HausdorffCertifier& certifier) const {
    FitOutcome out;
    const std::vector<RVec>& vts = span.vertices;
    const std::size_t n = vts.size();
    if (n < cfg_.minVertices) {
        out.declineReason = "too-short";
        out.splitHint = n > 2 ? n / 2 : 0;
        return out;
    }
    // No span-level planarity check: z-moving pieces are skipped
    // individually by the driver below (per-window planarity test).

    // ── Step 5: closed loops ────────────────────────────────────────────────
    if (span.closedLoop) {
        double cx = 0.0, cy = 0.0, r = 0.0;
        if (!kasaFit(vts, 0, n - 1, cx, cy, r)) {
            out.declineReason = "kasa-singular";
            out.splitHint = n / 2;
            return out;
        }
        if (r > cfg_.maxRadiusMm) {
            out.declineReason = "line-like";
            out.splitHint = n / 2;
            return out;
        }
        if (r < cfg_.minRadiusMm) {
            out.declineReason = "radius-too-small";
            out.splitHint = n / 2;
            return out;
        }
        // Pin the circle through the span's start vertex. The Kasa fit only
        // approximates it, and an unpinned radius leaves the emitted arcs
        // offset from the neighbouring pieces by the fit residual — which
        // breaks G0 chaining of the output path (the exporter rejects it).
        r = std::hypot(vts[0][0] - cx, vts[0][1] - cy);
        if (r < cfg_.minRadiusMm) {
            out.declineReason = "radius-too-small";
            out.splitHint = n / 2;
            return out;
        }
        const double a0 = std::atan2(vts[0][1] - cy, vts[0][0] - cx);
        const double winding = windingOf(vts, 0, n - 1);
        const double sweep = winding >= 0.0 ? kTwoPi : -kTwoPi;

        // Split point: interior vertex closest to the antipodal angle.
        std::size_t split = n / 2;
        double bestErr = std::numeric_limits<double>::infinity();
        const double target = a0 + (sweep > 0.0 ? M_PI : -M_PI);
        for (std::size_t i = 1; i + 1 < n; ++i) {
            const double a = std::atan2(vts[i][1] - cy, vts[i][0] - cx);
            double d = std::remainder(a - target, kTwoPi);
            if (std::abs(d) < bestErr) { bestErr = std::abs(d); split = i; }
        }
        if (split < 1 || split + 1 > n - 1) {
            out.declineReason = "degenerate-split";
            out.splitHint = n / 2;
            return out;
        }

        // Two semicircles; certify each against its own sub-polyline.
        double radial = 0.0;
        for (std::size_t i = 0; i + 1 < n; ++i) {
            const double d = std::hypot(vts[i][0] - cx, vts[i][1] - cy);
            radial = std::max(radial, std::abs(d - r));
        }
        const double sagitta = maxSagitta(vts, 0, n - 1, r);
        if (radial + sagitta > tolerance) {
            out.declineReason = "residual";
            out.splitHint = n / 2;
            return out;
        }
        ArcCandidate c1;
        c1.ok = true;
        c1.cx = cx; c1.cy = cy; c1.r = r;
        c1.a0 = a0;
        c1.sweep = sweep > 0.0 ? M_PI : -M_PI;
        ArcCandidate c2 = c1;
        c2.a0 = a0 + c1.sweep;

        std::vector<NurbsCurve> pieces;
        for (int k = 0; k < 2; ++k) {
            const std::size_t s = k == 0 ? 0 : split;
            const std::size_t e = k == 0 ? split : n - 1;
            try {
                pieces.push_back(buildArc(vts, s, k == 0 ? c1 : c2));
            } catch (const std::exception&) {
                out.declineReason = "degenerate-arc";
                out.splitHint = n / 2;
                return out;
            }
            std::vector<double> params;
            if (!windowParams(span, s, e, params)) {
                out.declineReason = "degenerate-params";
                out.splitHint = n / 2;
                return out;
            }
            const auto cert = certifier.certify(
                pieces.back(), windowVertices(vts, s, e), params, tolerance);
            if (!cert.ok) {
                out.declineReason = "certification";
                out.splitHint = n / 2;
                return out;
            }
        }
        out.success = true;
        out.pieces = std::move(pieces);
        out.pieceRanges = {{span.sourcePieceBegin, span.sourcePieceBegin + split},
                           {span.sourcePieceBegin + split,
                            span.sourcePieceEnd}};
        out.certifiedDeviation = radial + sagitta;
        if (!piecesChained(out.pieces, vts.front(), vts.back(), true)) {
            out.pieces.clear();
            out.pieceRanges.clear();
            out.success = false;
            out.declineReason = "not-g0-chained";
            out.splitHint = n / 2;
        }
        return out;
    }

    // ── Self-segmenting greedy driver ─────────────────────────────────────
    //
    // Sweep the span left to right. At every vertex, grow the largest
    // certifiable arc window; when even the minimum window cannot be a
    // certified arc (corner, zigzag, straight section, z-moving piece) the
    // single source piece at that vertex is emitted as an exact degree-1
    // line — the source geometry itself, deviation zero — and the sweep
    // advances one piece. Spans therefore come back fully covered in one
    // pass: arcs where the geometry is circular, exact lines elsewhere.
    // The collinear pass afterwards merges the straight runs; no recursive
    // splitting is needed for the common case, which the old design could
    // not represent at all (it declined the whole span when any tail piece
    // was unfittable, and the depth-capped refiner then fell back to
    // verbatim for long chains).
    std::vector<NurbsCurve> pieces;
    std::vector<std::pair<std::size_t, std::size_t>> ranges;
    double worstDev = 0.0;
    std::size_t s = 0;
    const std::size_t last = n - 1;

    while (s < last) {
        bool advanced = false;
        if (s + cfg_.minVertices - 1 <= last) {
            const std::size_t eMin = s + cfg_.minVertices - 1;
            ArcCandidate first = tryArcWindow(span, s, eMin, cfg_, tolerance,
                                              certifier);
            if (first.ok) {
                // Exponential growth up to maxGrowBatch extra vertices, then
                // bisect inside the failing bracket. Jumping straight at the
                // span end is not viable: contiguous chains can be tens of
                // thousands of vertices long, and every window evaluation is
                // linear in the window size, so the naive whole-span probe
                // is quadratic in the span length. Capping the growth only
                // means an over-long circular run becomes two adjacent arcs
                // instead of one — compression is barely affected.
                std::size_t lo = eMin;
                ArcCandidate best = first;
                const std::size_t cap =
                    std::min(last, s + cfg_.minVertices - 1 +
                                       cfg_.maxGrowBatch);
                // Grow: double the window extension until failure or cap.
                std::size_t step = cfg_.minVertices;
                std::size_t probe = lo;
                while (probe < cap) {
                    std::size_t next = std::min(cap, probe + step);
                    if (next == probe) break;
                    ArcCandidate c = tryArcWindow(span, s, next, cfg_,
                                                  tolerance, certifier);
                    if (!c.ok) {
                        // Bisect between probe (passing) and next (failing).
                        std::size_t good = probe, bad = next;
                        while (bad - good > 1) {
                            const std::size_t mid = good + (bad - good) / 2;
                            ArcCandidate bc = tryArcWindow(span, s, mid, cfg_,
                                                           tolerance, certifier);
                            if (bc.ok) { good = mid; best = bc; }
                            else { bad = mid; }
                        }
                        probe = good;
                        break;
                    }
                    best = c;
                    probe = next;
                    step *= 2;
                }
                lo = probe;

                if (std::abs(best.sweep) >= cfg_.minSweepRad) {
                    try {
                        pieces.push_back(buildArc(vts, s, best));
                    } catch (const std::exception&) {
                        out.declineReason = "degenerate-arc";
                        out.splitHint = std::clamp<std::size_t>(s, 1, n - 2);
                        return out;
                    }
                    ranges.emplace_back(span.sourcePieceBegin + s,
                                        span.sourcePieceBegin + lo);
                    worstDev = std::max(worstDev, best.deviation);
                    s = lo;
                    advanced = true;
                }
            }
        }
        if (!advanced) {
            // Exact source piece: a degree-1 line over the piece's own
            // vertices is the source geometry itself (deviation zero).
            try {
                pieces.push_back(NurbsCurve::fromLine(vts[s], vts[s + 1]));
            } catch (const std::exception&) {
                out.declineReason = "degenerate-line";
                out.splitHint = std::clamp<std::size_t>(s, 1, n - 2);
                return out;
            }
            ranges.emplace_back(span.sourcePieceBegin + s,
                                span.sourcePieceBegin + s + 1);
            s += 1;
        }
    }

    out.success = true;
    out.pieces = std::move(pieces);
    out.pieceRanges = std::move(ranges);
    out.certifiedDeviation = worstDev;
    if (!piecesChained(out.pieces, vts.front(), vts.back(), true)) {
        out.pieces.clear();
        out.pieceRanges.clear();
        out.success = false;
        out.declineReason = "not-g0-chained";
        out.splitHint = n / 2;
    }
    return out;
}

} // namespace tether::motion::recompress
