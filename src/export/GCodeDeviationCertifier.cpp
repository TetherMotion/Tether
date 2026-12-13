/**
 * @file GCodeDeviationCertifier.cpp
 * @brief Analytical line/arc deviation certificates.
 */

#include "tether/export/GCodeDeviationCertifier.hpp"

#include "tether/motion_planner/geometry/Bernstein.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace GCodeExport {

namespace {

using tether::motion::RVec;
namespace bernstein = tether::motion::bernstein;

constexpr double kTwoPi = 2.0 * std::numbers::pi;

// ---------------------------------------------------------------------------
// Bernstein algebra helpers
// ---------------------------------------------------------------------------

std::vector<double> elevateDegree(const std::vector<double>& b) {
    const std::size_t n = b.size() - 1;
    std::vector<double> c(n + 2, 0.0);
    c.front() = b.front();
    c.back() = b.back();
    for (std::size_t i = 1; i <= n; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(n + 1);
        c[i] = t * b[i - 1] + (1.0 - t) * b[i];
    }
    return c;
}

std::pair<std::vector<double>, std::vector<double>> alignDegrees(
    std::vector<double> a, std::vector<double> b) {
    while (a.size() < b.size()) a = elevateDegree(a);
    while (b.size() < a.size()) b = elevateDegree(b);
    return {std::move(a), std::move(b)};
}

std::vector<double> add(const std::vector<double>& a,
                        const std::vector<double>& b) {
    if (a.empty() || b.empty()) {
        throw std::invalid_argument("Bernstein add: empty coefficient vector");
    }
    auto [x, y] = alignDegrees(a, b);
    for (std::size_t i = 0; i < x.size(); ++i) x[i] += y[i];
    return x;
}

std::vector<double> subtract(const std::vector<double>& a,
                             const std::vector<double>& b) {
    if (a.empty() || b.empty()) {
        throw std::invalid_argument(
            "Bernstein subtract: empty coefficient vector");
    }
    auto [x, y] = alignDegrees(a, b);
    for (std::size_t i = 0; i < x.size(); ++i) x[i] -= y[i];
    return x;
}

std::vector<double> scale(const std::vector<double>& a, double s) {
    std::vector<double> out(a);
    for (double& v : out) v *= s;
    return out;
}

std::vector<double> negate(const std::vector<double>& a) { return scale(a, -1.0); }

std::vector<double> restrictBernstein(const std::vector<double>& coeffs,
                                      double lo, double hi) {
    if (!(0.0 <= lo && lo <= hi && hi <= 1.0)) {
        throw std::invalid_argument(
            "restrictBernstein: require 0 <= lo <= hi <= 1");
    }
    if (coeffs.empty()) return coeffs;
    if (lo == 0.0 && hi == 1.0) return coeffs;
    if (lo == hi) {
        const double v = bernstein::evaluate(coeffs, lo);
        return std::vector<double>(coeffs.size(), v);
    }
    if (hi == 1.0) {
        auto halves = bernstein::subdivide(coeffs, lo);
        return halves.second;
    }
    auto halvesHi = bernstein::subdivide(coeffs, hi);
    if (lo == 0.0) return halvesHi.first;
    auto halvesLo = bernstein::subdivide(halvesHi.first, lo / hi);
    return halvesLo.second;
}

double maxAbs(const std::vector<double>& a) {
    double m = 0.0;
    for (double v : a) m = std::max(m, std::abs(v));
    return m;
}

bool isIdenticallyZero(const std::vector<double>& a) {
    const double eps = 1e-14 * std::max(1.0, maxAbs(a));
    for (double v : a) {
        if (std::abs(v) > eps) return false;
    }
    return true;
}

double scaleAwareZeroEps(const std::vector<double>& a) {
    return 1e-14 * std::max(1.0, maxAbs(a));
}

double polishRoot(const std::vector<double>& n,
                  const std::vector<double>& nPrime, double lo, double hi) {
    double t = 0.5 * (lo + hi);
    for (int i = 0; i < 25; ++i) {
        const double fv = bernstein::evaluate(n, t);
        const double dfv = bernstein::evaluate(nPrime, t);
        if (dfv == 0.0) break;
        double tn = t - fv / dfv;
        tn = std::clamp(tn, lo, hi);
        if (std::abs(tn - t) <= 1e-15) {
            t = tn;
            break;
        }
        t = tn;
    }
    return t;
}

// ---------------------------------------------------------------------------
// Rational scan over a sub-interval
// ---------------------------------------------------------------------------

struct RationalScanResult {
    double minRatio = std::numeric_limits<double>::infinity();
    double maxRatio = -std::numeric_limits<double>::infinity();

    double minEvaluatedRatio = std::numeric_limits<double>::infinity();
    double maxEvaluatedRatio = -std::numeric_limits<double>::infinity();

    double normalizedT = 0.0;
    double normalizedMinT = 0.0;
    double normalizedEvaluatedMaxT = 0.0;
    double normalizedEvaluatedMinT = 0.0;

    // Set when a denominator coefficient envelope could not be proven
    // positive; the caller must treat the result as undecided.
    bool denominatorUnproven = false;
};

RationalScanResult scanSquaredRationalOnSubinterval(
    const std::vector<double>& H, const std::vector<double>& w, double lo,
    double hi, double rootIsolationTol) {
    if (!(0.0 <= lo && lo < hi && hi <= 1.0)) {
        throw std::invalid_argument(
            "scanSquaredRationalOnSubinterval: require 0 <= lo < hi <= 1");
    }
    RationalScanResult res;

    std::vector<double> Hr = restrictBernstein(H, lo, hi);
    std::vector<double> wr = restrictBernstein(w, lo, hi);

    const auto ratioAt = [&](double t) {
        const double wv = bernstein::evaluate(wr, t);
        const double hv = bernstein::evaluate(Hr, t);
        return hv / (wv * wv);
    };
    const auto track = [&](double t, double value, bool evaluated) {
        if (value > res.maxRatio) {
            res.maxRatio = value;
            res.normalizedT = lo + t * (hi - lo);
        }
        if (value < res.minRatio) {
            res.minRatio = value;
            res.normalizedMinT = lo + t * (hi - lo);
        }
        if (evaluated) {
            if (value > res.maxEvaluatedRatio) {
                res.maxEvaluatedRatio = value;
                res.normalizedEvaluatedMaxT = lo + t * (hi - lo);
            }
            if (value < res.minEvaluatedRatio) {
                res.minEvaluatedRatio = value;
                res.normalizedEvaluatedMinT = lo + t * (hi - lo);
            }
        }
    };

    // Stationary numerator of H/w² in the local coordinate.
    const std::vector<double> Hrp = bernstein::derivative(Hr);
    const std::vector<double> wrp = bernstein::derivative(wr);
    const std::vector<double> stat =
        subtract(bernstein::multiply(Hrp, wr),
                 scale(bernstein::multiply(Hr, wrp), 2.0));

    std::vector<bernstein::Interval> roots;
    if (!isIdenticallyZero(stat)) {
        roots = bernstein::isolateRoots(stat, rootIsolationTol);
    }

    track(0.0, ratioAt(0.0), true);
    track(1.0, ratioAt(1.0), true);

    const std::vector<double> statPrime = bernstein::derivative(stat);
    for (const auto& iv : roots) {
        track(iv.lo, ratioAt(iv.lo), true);
        track(iv.hi, ratioAt(iv.hi), true);
        const double polished = polishRoot(stat, statPrime, iv.lo, iv.hi);
        track(polished, ratioAt(polished), true);

        if (iv.hi > iv.lo) {
            const std::vector<double> hSub = restrictBernstein(Hr, iv.lo, iv.hi);
            const std::vector<double> wSub = restrictBernstein(wr, iv.lo, iv.hi);
            double hLo = hSub.front(), hHi = hSub.front();
            for (double v : hSub) {
                hLo = std::min(hLo, v);
                hHi = std::max(hHi, v);
            }
            double wLo = wSub.front(), wHi = wSub.front();
            for (double v : wSub) {
                wLo = std::min(wLo, v);
                wHi = std::max(wHi, v);
            }
            if (!(wLo > 0.0)) {
                res.denominatorUnproven = true;
                continue;
            }
            const double upperEnv = std::max(0.0, hHi) / (wLo * wLo);
            const double lowerEnv = std::max(0.0, hLo) / (wHi * wHi);
            if (upperEnv > res.maxRatio) {
                res.maxRatio = upperEnv;
                res.normalizedT = lo + iv.hi * (hi - lo);
            }
            if (lowerEnv < res.minRatio) {
                res.minRatio = lowerEnv;
                res.normalizedMinT = lo + iv.lo * (hi - lo);
            }
        }
    }

    if (!std::isfinite(res.maxRatio)) res.maxRatio = 0.0;
    if (!std::isfinite(res.minRatio)) res.minRatio = 0.0;
    if (!std::isfinite(res.maxEvaluatedRatio)) res.maxEvaluatedRatio = 0.0;
    if (!std::isfinite(res.minEvaluatedRatio)) res.minEvaluatedRatio = 0.0;
    return res;
}

// ---------------------------------------------------------------------------
// Sign partitioning
// ---------------------------------------------------------------------------

struct SignPartition {
    std::vector<std::pair<double, double>> freeIntervals;
    std::vector<std::pair<double, double>> transitionZones;
    // Parallel to transitionZones: bit i set when signPolynomials[i] has a
    // certified root inside the zone. Used to tighten the conservative union
    // bound to the regions that are actually reachable in that zone.
    std::vector<unsigned> transitionZoneMasks;
};

SignPartition criticalParameters(
    std::initializer_list<const std::vector<double>*> signPolynomials,
    double rootIsolationTol) {
    struct RawZone {
        double lo;
        double hi;
        unsigned mask;
    };
    std::vector<RawZone> zones;
    unsigned index = 0;
    for (const std::vector<double>* poly : signPolynomials) {
        const unsigned bit = 1u << index;
        ++index;
        if (!poly || poly->empty() || isIdenticallyZero(*poly)) continue;
        for (const auto& iv : bernstein::isolateRoots(*poly, rootIsolationTol)) {
            double lo = std::clamp(iv.lo, 0.0, 1.0);
            double hi = std::clamp(iv.hi, 0.0, 1.0);
            if (hi > lo) zones.push_back({lo, hi, bit});
        }
    }

    std::sort(zones.begin(), zones.end(),
              [](const RawZone& a, const RawZone& b) { return a.lo < b.lo; });
    std::vector<RawZone> merged;
    for (const auto& z : zones) {
        if (!merged.empty() && z.lo <= merged.back().hi) {
            merged.back().hi = std::max(merged.back().hi, z.hi);
            merged.back().mask |= z.mask;
        } else {
            merged.push_back(z);
        }
    }

    SignPartition out;
    double cursor = 0.0;
    for (const auto& z : merged) {
        out.transitionZones.emplace_back(z.lo, z.hi);
        out.transitionZoneMasks.push_back(z.mask);
        if (z.lo > cursor) out.freeIntervals.emplace_back(cursor, z.lo);
        cursor = std::max(cursor, z.hi);
    }
    if (cursor < 1.0) out.freeIntervals.emplace_back(cursor, 1.0);
    return out;
}

enum class ProvenSign { Positive, Negative, ZeroOrUnknown, Mixed };

ProvenSign proveBernsteinSignOnSubinterval(const std::vector<double>& coeffs,
                                           double lo, double hi, double zeroEps,
                                           double rootIsolationTol,
                                           unsigned depth = 0) {
    if (!(hi > lo)) return ProvenSign::ZeroOrUnknown;
    const std::vector<double> sub = restrictBernstein(coeffs, lo, hi);
    double mn = sub.front(), mx = sub.front();
    for (double v : sub) {
        mn = std::min(mn, v);
        mx = std::max(mx, v);
    }
    if (mn > zeroEps) return ProvenSign::Positive;
    if (mx < -zeroEps) return ProvenSign::Negative;

    if (depth < 12 && (hi - lo) > rootIsolationTol) {
        const double mid = 0.5 * (lo + hi);
        const ProvenSign a =
            proveBernsteinSignOnSubinterval(coeffs, lo, mid, zeroEps,
                                            rootIsolationTol, depth + 1);
        const ProvenSign b =
            proveBernsteinSignOnSubinterval(coeffs, mid, hi, zeroEps,
                                            rootIsolationTol, depth + 1);
        if (a == ProvenSign::Positive && b == ProvenSign::Positive) {
            return ProvenSign::Positive;
        }
        if (a == ProvenSign::Negative && b == ProvenSign::Negative) {
            return ProvenSign::Negative;
        }
        const bool aSign = a == ProvenSign::Positive || a == ProvenSign::Negative;
        const bool bSign = b == ProvenSign::Positive || b == ProvenSign::Negative;
        if (aSign && bSign && a != b) return ProvenSign::Mixed;
        return ProvenSign::ZeroOrUnknown;
    }
    return ProvenSign::ZeroOrUnknown;
}

// ---------------------------------------------------------------------------
// Span extraction and measured-axis helpers
// ---------------------------------------------------------------------------

struct SpanData {
    std::vector<double> w;
    std::vector<std::vector<double>> A; // [dim][i]
    double ua = 0.0;
    double ub = 1.0;
};

bool spanDataValid(const SpanData& d) {
    for (double v : d.w) {
        if (!std::isfinite(v) || v <= 0.0) return false;
    }
    for (const auto& a : d.A) {
        for (double v : a) {
            if (!std::isfinite(v)) return false;
        }
    }
    return true;
}

SpanData extractSpan(const tether::motion::NurbsCurve& bezier,
                     std::size_t dim) {
    SpanData d;
    d.ua = bezier.knotMin();
    d.ub = bezier.knotMax();
    const int deg = bezier.degree();
    const auto& cps = bezier.controlPoints();
    const auto& ws = bezier.weights();
    d.w.resize(static_cast<std::size_t>(deg) + 1);
    d.A.assign(dim, std::vector<double>(static_cast<std::size_t>(deg) + 1));
    for (int i = 0; i <= deg; ++i) {
        const double wi = ws[static_cast<std::size_t>(i)];
        d.w[static_cast<std::size_t>(i)] = wi;
        for (std::size_t k = 0; k < dim; ++k) {
            d.A[k][static_cast<std::size_t>(i)] =
                wi * cps[static_cast<std::size_t>(i)].unchecked(k);
        }
    }
    return d;
}

std::vector<std::size_t> measuredAxisIndices(
    std::size_t pathDim, const std::array<bool, 3>& errorAxes) {
    std::vector<std::size_t> out;
    for (std::size_t i = 0; i < 3 && i < pathDim; ++i) {
        if (errorAxes[i]) out.push_back(i);
    }
    return out;
}

double measuredDistance(const RVec& C, const RVec& P,
                        const std::vector<std::size_t>& M) {
    double sum = 0.0;
    for (std::size_t d : M) {
        const double x = C.unchecked(d) - P.unchecked(d);
        sum += x * x;
    }
    return std::sqrt(std::max(0.0, sum));
}

double finiteSegmentDistance(const RVec& C, const RVec& P0, const RVec& P1,
                             const std::vector<std::size_t>& M, double L,
                             const std::vector<double>& e) {
    if (!(L > 0.0)) return measuredDistance(C, P0, M);
    double q = 0.0;
    for (std::size_t k = 0; k < M.size(); ++k) {
        q += e[k] * (C.unchecked(M[k]) - P0.unchecked(M[k]));
    }
    if (q <= 0.0) return measuredDistance(C, P0, M);
    if (q >= L) return measuredDistance(C, P1, M);
    double g0 = 0.0;
    for (std::size_t d : M) {
        const double x = C.unchecked(d) - P0.unchecked(d);
        g0 += x * x;
    }
    return std::sqrt(std::max(0.0, g0 - q * q));
}

// ---------------------------------------------------------------------------
// Arc plane axis mapping
// ---------------------------------------------------------------------------

struct PlaneAxes {
    std::size_t u = 0;
    std::size_t v = 1;
    std::size_t w = 2;
    bool hasW = true;
};

PlaneAxes planeAxes(ExportArcPlane plane) {
    switch (plane) {
        case ExportArcPlane::XY: return {0, 1, 2, true};
        case ExportArcPlane::XZ: return {2, 0, 1, true}; // canonical (Z,X)
        case ExportArcPlane::YZ: return {1, 2, 0, true};
    }
    return {0, 1, 2, true};
}

} // namespace

PrimitiveDeviationCertifier::PrimitiveDeviationCertifier(
    const CompressionOptions& options)
    : options_(options) {}

// ===========================================================================
// Line certificate
// ===========================================================================

DeviationCertificate PrimitiveDeviationCertifier::certifyLine(
    const PathIntervalView& interval, const RVec& begin, const RVec& end) const {
    const double geoTol = options_.toleranceMm - options_.textEmissionMarginMm;

    DeviationCertificate cert;
    cert.feasible = false;

    const std::size_t dim = interval.path().dim();
    const std::vector<std::size_t> M = measuredAxisIndices(dim, options_.errorAxes);
    if (M.empty()) {
        cert.rejectionReason = "NoMeasuredAxes";
        return cert;
    }

    // Endpoint separation in the measured projection.
    double L2 = 0.0;
    for (std::size_t d : M) {
        const double x = end.unchecked(d) - begin.unchecked(d);
        L2 += x * x;
    }
    const double L = std::sqrt(std::max(0.0, L2));
    const double coordScale = [&] {
        double m = 1.0;
        for (std::size_t i = 0; i < dim; ++i) {
            m = std::max(m, std::abs(begin.unchecked(i)));
            m = std::max(m, std::abs(end.unchecked(i)));
        }
        return m;
    }();
    const bool degenerateProjection = L <= 1e-12 * coordScale;

    std::vector<double> e(M.size(), 0.0);
    if (!degenerateProjection) {
        for (std::size_t k = 0; k < M.size(); ++k) {
            e[k] = (end.unchecked(M[k]) - begin.unchecked(M[k])) / L;
        }
    }

    const auto spans = interval.spans();
    const double floorTol =
        std::min(1e-12, options_.rootIsolationTol);

    // Decide with adaptive refinement. The whole undecided band
    // (lower <= geoTol < upper) refines: finite-width certified root
    // intervals leave envelope slack even when nothing is flagged
    // unproven, and tightening `working` shrinks that slack.
    double working = options_.rootIsolationTol;
    for (int round = 0; round <= 8; ++round) {
        double maxSq = 0.0;
        double lowerDist = 0.0;
        double witnessS = interval.s0();
        RVec witness = begin;

        const auto considerUpper = [&](double sq, double s, const RVec& pt) {
            if (sq > maxSq) {
                maxSq = sq;
                witnessS = s;
                witness = pt;
            }
        };
        const auto considerLower = [&](double dist) {
            if (dist > lowerDist) lowerDist = dist;
        };

        for (const auto& ps : spans) {
            const tether::motion::NurbsCurve* active = ps.active();
            if (!active) {
                cert.rejectionReason = "SpanWithoutActivePiece";
                return cert;
            }

            const bool fast = active->degree() == 1;
            if (fast) {
                // Exact for straight source edges: distance to a convex
                // segment is convex, so the maximum is at an edge endpoint.
                for (double gs : {ps.globalS0, ps.globalS1}) {
                    const RVec C = interval.path().evaluatePosition(gs);
                    const double d =
                        finiteSegmentDistance(C, begin, end, M, L, e);
                    considerUpper(d * d, gs, C);
                    considerLower(d);
                }
                continue;
            }

            for (const auto& bezier : active->bezierDecompose()) {
                const SpanData sd = extractSpan(bezier, dim);
                if (!spanDataValid(sd)) {
                    cert.rejectionReason = "InvalidSpanData";
                    return cert;
                }

                const auto globalS = [&](double t) {
                    const double u = sd.ua + t * (sd.ub - sd.ua);
                    return ps.globalS0 + active->arcLengthTo(u);
                };
                const auto rationalPoint = [&](double t) {
                    const double wv = bernstein::evaluate(sd.w, t);
                    RVec p = RVec::zero(dim);
                    for (std::size_t k = 0; k < dim; ++k) {
                        p[k] = bernstein::evaluate(sd.A[k], t) / wv;
                    }
                    return p;
                };
                const auto trueDistanceAt = [&](double t) {
                    return finiteSegmentDistance(rationalPoint(t), begin, end, M,
                                                 L, e);
                };

                // Homogeneous offsets F0 = A - P0*w, F1 = A - P1*w.
                std::vector<std::vector<double>> F0(dim), F1(dim);
                for (std::size_t k = 0; k < dim; ++k) {
                    F0[k].resize(sd.w.size());
                    F1[k].resize(sd.w.size());
                    for (std::size_t i = 0; i < sd.w.size(); ++i) {
                        F0[k][i] = sd.A[k][i] - begin.unchecked(k) * sd.w[i];
                        F1[k][i] = sd.A[k][i] - end.unchecked(k) * sd.w[i];
                    }
                }

                std::vector<double> qnum;      // Σ e_d F0_d
                std::vector<double> G0;        // Σ F0_d²
                std::vector<double> G1;        // Σ F1_d²
                for (std::size_t k = 0; k < M.size(); ++k) {
                    const std::size_t d = M[k];
                    const std::vector<double> term =
                        scale(F0[d], e[k]);
                    qnum = qnum.empty() ? term : add(qnum, term);
                }
                for (std::size_t d : M) {
                    const std::vector<double> term =
                        bernstein::multiply(F0[d], F0[d]);
                    G0 = G0.empty() ? term : add(G0, term);
                }
                for (std::size_t d : M) {
                    const std::vector<double> term =
                        bernstein::multiply(F1[d], F1[d]);
                    G1 = G1.empty() ? term : add(G1, term);
                }

                const std::vector<double> qnumMinusLw =
                    subtract(qnum, scale(sd.w, L));
                std::vector<double> Hperp = subtract(
                    G0, bernstein::multiply(qnum, qnum));

                if (degenerateProjection) {
                    // Point-distance special case: maximum of G0/w².
                    const RationalScanResult scan =
                        scanSquaredRationalOnSubinterval(G0, sd.w, 0.0, 1.0,
                                                         working);
                    considerUpper(scan.maxRatio, globalS(scan.normalizedT),
                                  rationalPoint(scan.normalizedT));
                    considerLower(trueDistanceAt(0.0));
                    considerLower(trueDistanceAt(1.0));
                    considerLower(trueDistanceAt(scan.normalizedEvaluatedMaxT));
                    continue;
                }

                const SignPartition part =
                    criticalParameters({&qnum, &qnumMinusLw}, working);

                const auto scanRegion = [&](const std::vector<double>& H,
                                            double lo, double hi) {
                    const RationalScanResult scan =
                        scanSquaredRationalOnSubinterval(H, sd.w, lo, hi,
                                                         working);
                    considerUpper(scan.maxRatio, globalS(scan.normalizedT),
                                  rationalPoint(scan.normalizedT));
                    considerLower(trueDistanceAt(scan.normalizedEvaluatedMaxT));
                };

                for (const auto& fi : part.freeIntervals) {
                    if (!(fi.second > fi.first)) continue;
                    const std::vector<double> qSub =
                        restrictBernstein(qnum, fi.first, fi.second);
                    const std::vector<double> qlSub =
                        restrictBernstein(qnumMinusLw, fi.first, fi.second);
                    double qMin = qSub.front(), qMax = qSub.front();
                    for (double v : qSub) {
                        qMin = std::min(qMin, v);
                        qMax = std::max(qMax, v);
                    }
                    double qlMin = qlSub.front(), qlMax = qlSub.front();
                    for (double v : qlSub) {
                        qlMin = std::min(qlMin, v);
                        qlMax = std::max(qlMax, v);
                    }
                    const double ze =
                        std::max(scaleAwareZeroEps(qSub),
                                 scaleAwareZeroEps(qlSub));

                    enum class Region { Before, Interior, After, Unknown };
                    Region region = Region::Unknown;
                    if (qMax < -ze) {
                        region = Region::Before;
                    } else if (qlMin > ze) {
                        region = Region::After;
                    } else if (qMin > ze && qlMax < -ze) {
                        region = Region::Interior;
                    }

                    switch (region) {
                        case Region::Before: scanRegion(G0, fi.first, fi.second); break;
                        case Region::Interior:
                            scanRegion(Hperp, fi.first, fi.second);
                            break;
                        case Region::After: scanRegion(G1, fi.first, fi.second); break;
                        case Region::Unknown:
                            // Conservative union bound over all three.
                            scanRegion(G0, fi.first, fi.second);
                            scanRegion(Hperp, fi.first, fi.second);
                            scanRegion(G1, fi.first, fi.second);
                            break;
                    }
                }

                for (std::size_t zi = 0; zi < part.transitionZones.size();
                     ++zi) {
                    const auto& tz = part.transitionZones[zi];
                    if (!(tz.second > tz.first)) continue;
                    const unsigned mask = part.transitionZoneMasks[zi];
                    const bool crossesZero = (mask & 1u) != 0u;
                    const bool crossesL = (mask & 2u) != 0u;
                    if (crossesZero && crossesL) {
                        scanRegion(G0, tz.first, tz.second);
                        scanRegion(Hperp, tz.first, tz.second);
                        scanRegion(G1, tz.first, tz.second);
                    } else if (crossesZero) {
                        // q crosses 0: only Before or Interior are reachable.
                        scanRegion(G0, tz.first, tz.second);
                        scanRegion(Hperp, tz.first, tz.second);
                    } else if (crossesL) {
                        // q crosses L: only Interior or After are reachable.
                        scanRegion(Hperp, tz.first, tz.second);
                        scanRegion(G1, tz.first, tz.second);
                    } else {
                        scanRegion(G0, tz.first, tz.second);
                        scanRegion(Hperp, tz.first, tz.second);
                        scanRegion(G1, tz.first, tz.second);
                    }
                }

                // Include exact span endpoints.
                for (double t : {0.0, 1.0}) {
                    const double d = trueDistanceAt(t);
                    considerUpper(d * d, globalS(t), rationalPoint(t));
                    considerLower(d);
                }
            }
        }

        const double upperBefore = std::sqrt(std::max(0.0, maxSq));
        const double upper = upperBefore * (1.0 + 1e-12) +
                             options_.certificateSafetyMarginMm;

        cert.lowerMm = lowerDist;
        cert.upperMm = upper;
        cert.witnessS = witnessS;
        cert.witnessPoint = witness;

        if (upper <= geoTol) {
            cert.feasible = true;
            return cert;
        }
        if (lowerDist > geoTol) {
            cert.rejectionReason = "DeviationExceedsTolerance";
            return cert;
        }

        // Undecided band (lower <= geoTol < upper): refine — the envelope
        // width from finite root-isolation intervals shrinks with `working`
        // even when no scan flagged an unproven denominator.
        double next = working * 0.5;
        if (next < floorTol) next = floorTol;
        if (next >= working) break;
        working = next;
    }

    cert.rejectionReason = "CertificateUndecidedWithinNumericalSafetyBand";
    return cert;
}

// ===========================================================================
// Arc certificate
// ===========================================================================

DeviationCertificate PrimitiveDeviationCertifier::certifyArc(
    const PathIntervalView& interval, ExportArcPlane plane, const RVec& center,
    double radiusMm, double signedSweepRad) const {
    const double geoTol = options_.toleranceMm - options_.textEmissionMarginMm;

    DeviationCertificate cert;
    cert.feasible = false;

    const std::size_t dim = interval.path().dim();
    if (dim != 2 && dim != 3) {
        cert.rejectionReason = "PlaneUnsupportedForPathDimension";
        return cert;
    }
    if (radiusMm <= 0.0 || !std::isfinite(radiusMm)) {
        cert.rejectionReason = "InvalidRadius";
        return cert;
    }
    if (signedSweepRad == 0.0 || !std::isfinite(signedSweepRad)) {
        cert.rejectionReason = "ZeroSweep";
        return cert;
    }
    if (std::abs(signedSweepRad) > options_.maxArcSweepRad) {
        cert.rejectionReason = "SweepLimit";
        return cert;
    }
    if (dim == 2 && plane != ExportArcPlane::XY) {
        cert.rejectionReason = "PlaneUnsupportedForPathDimension";
        return cert;
    }

    const PlaneAxes ax = planeAxes(plane);
    const bool hasW = dim == 3;
    if (!options_.errorAxes[ax.u] || !options_.errorAxes[ax.v] ||
        (hasW && !options_.errorAxes[ax.w])) {
        cert.rejectionReason = "ArcAxesNotMeasured";
        return cert;
    }

    const bool requiredPositive = signedSweepRad > 0.0;

    const RVec begin = interval.begin();
    const RVec end = interval.end();

    const double beginRadialError =
        std::abs(std::hypot(begin.unchecked(ax.u) - center.unchecked(ax.u),
                            begin.unchecked(ax.v) - center.unchecked(ax.v)) -
                 radiusMm);
    const double endRadialError =
        std::abs(std::hypot(end.unchecked(ax.u) - center.unchecked(ax.u),
                            end.unchecked(ax.v) - center.unchecked(ax.v)) -
                 radiusMm);
    double perpErr = 0.0;
    if (hasW) {
        perpErr = std::max(std::abs(end.unchecked(ax.w) -
                                    begin.unchecked(ax.w)),
                           std::abs(center.unchecked(ax.w) -
                                    begin.unchecked(ax.w)));
    }

    const double thetaBegin =
        std::atan2(begin.unchecked(ax.v) - center.unchecked(ax.v),
                   begin.unchecked(ax.u) - center.unchecked(ax.u));
    const double thetaCanonicalEnd = thetaBegin + signedSweepRad;
    const double canonicalEndU =
        center.unchecked(ax.u) + radiusMm * std::cos(thetaCanonicalEnd);
    const double canonicalEndV =
        center.unchecked(ax.v) + radiusMm * std::sin(thetaCanonicalEnd);
    const double endpointSweepErrorMm =
        std::hypot(canonicalEndU - end.unchecked(ax.u),
                   canonicalEndV - end.unchecked(ax.v));

    const double endpointConstructionErrorMm =
        std::max({beginRadialError, endRadialError,
                  hasW ? perpErr : 0.0, endpointSweepErrorMm});

    const double endpointOnCircleTolMm = std::max(1e-8, 1e-7 * radiusMm);
    if (endpointConstructionErrorMm > endpointOnCircleTolMm) {
        cert.rejectionReason = "EndpointConstructionInconsistent";
        return cert;
    }

    const double z0 = hasW ? begin.unchecked(ax.w) : 0.0;
    const double centerEps = std::max(1e-12, 1e-9 * radiusMm);
    const auto spans = interval.spans();
    const double floorTol = std::min(1e-12, options_.rootIsolationTol);

    double working = options_.rootIsolationTol;
    for (int round = 0; round <= 8; ++round) {
        bool unproven = false;
        bool reject = false;
        std::string rejectReason;

        double maxRadial = 0.0;
        double maxPerp = 0.0;
        double radialLower = 0.0;
        double perpLower = 0.0;
        double certifiedRhoMin = std::numeric_limits<double>::infinity();
        bool anyAngularMotion = false;
        bool anyMatchingRegion = false;
        double witnessS = interval.s0();
        RVec witness = begin;

        for (const auto& ps : spans) {
            const tether::motion::NurbsCurve* active = ps.active();
            if (!active) {
                reject = true;
                rejectReason = "SpanWithoutActivePiece";
                break;
            }

            // Degree-1 fast path: a straight edge needs no Bezier
            // decomposition, no span extraction and no Bernstein machinery —
            // the perpendicular deviation is an endpoint test, the angular
            // velocity is a constant 2x2 determinant and the radial distance
            // is a quadratic. Mathematically identical to the generic path
            // applied to a straight edge, at a small fraction of the cost.
            if (active->degree() == 1) {
                const RVec A = active->startPoint();
                const RVec B = active->endPoint();
                if (hasW) {
                    const double perp = std::max(
                        std::abs(A.unchecked(ax.w) - z0),
                        std::abs(B.unchecked(ax.w) - z0));
                    maxPerp = std::max(maxPerp, perp);
                    perpLower = std::max(perpLower, perp);
                    if (maxPerp > options_.perpendicularConstantTolMm) {
                        reject = true;
                        rejectReason = "OutOfPlaneVariation";
                        break;
                    }
                }
                const double pu0 = A.unchecked(ax.u) - center.unchecked(ax.u);
                const double pv0 = A.unchecked(ax.v) - center.unchecked(ax.v);
                const double du = B.unchecked(ax.u) - A.unchecked(ax.u);
                const double dv = B.unchecked(ax.v) - A.unchecked(ax.v);
                const double cross = pu0 * dv - pv0 * du;
                const double scale = std::abs(pu0 * dv) + std::abs(pv0 * du);
                const double eps = 1e-11 * scale + 1e-300;
                bool pieceAngZero = true;
                if (std::abs(cross) > eps) {
                    pieceAngZero = false;
                    anyAngularMotion = true;
                    const bool positive = cross > 0.0;
                    if (positive != requiredPositive) {
                        reject = true;
                        rejectReason = "WrongOrientation";
                        break;
                    }
                    anyMatchingRegion = true;
                }
                const double qa = du * du + dv * dv;
                const double qb = 2.0 * (pu0 * du + pv0 * dv);
                const double qc = pu0 * pu0 + pv0 * pv0;
                const auto rho2At = [&](double t) {
                    return std::max(0.0, qa * t * t + qb * t + qc);
                };
                const double tStar = qa > 0.0 ? -qb / (2.0 * qa) : -1.0;
                double minR2 = std::numeric_limits<double>::infinity();
                double maxR2 = 0.0;
                double bestRadial = -1.0;
                double rhoWitnessT = 0.0;
                for (double t : {0.0, 1.0, tStar}) {
                    if (t < 0.0 || t > 1.0) continue;
                    const double r2 = rho2At(t);
                    const double rho = std::sqrt(r2);
                    minR2 = std::min(minR2, r2);
                    maxR2 = std::max(maxR2, r2);
                    const double err = std::abs(rho - radiusMm);
                    radialLower = std::max(radialLower, err);
                    if (err > bestRadial) {
                        bestRadial = err;
                        rhoWitnessT = t;
                    }
                }
                const double rhoMin = std::sqrt(std::max(0.0, minR2));
                const double rhoMax = std::sqrt(std::max(0.0, maxR2));
                certifiedRhoMin = std::min(certifiedRhoMin, rhoMin);
                if (rhoMin <= centerEps && !pieceAngZero) {
                    reject = true;
                    rejectReason = "CenterClearanceUnproven";
                    break;
                }
                const double radial =
                    std::max(std::abs(rhoMin - radiusMm),
                             std::abs(rhoMax - radiusMm));
                if (radial > maxRadial) {
                    maxRadial = radial;
                    witnessS = ps.globalS0 +
                               rhoWitnessT * active->length();
                    witness = A + (B - A) * rhoWitnessT;
                }
                continue;
            }

            for (const auto& bezier : active->bezierDecompose()) {
                const SpanData sd = extractSpan(bezier, dim);
                if (!spanDataValid(sd)) {
                    reject = true;
                    rejectReason = "InvalidSpanData";
                    break;
                }
                const auto globalS = [&](double t) {
                    const double u = sd.ua + t * (sd.ub - sd.ua);
                    return ps.globalS0 + active->arcLengthTo(u);
                };
                const auto rationalPoint = [&](double t) {
                    const double wv = bernstein::evaluate(sd.w, t);
                    RVec p = RVec::zero(dim);
                    for (std::size_t k = 0; k < dim; ++k) {
                        p[k] = bernstein::evaluate(sd.A[k], t) / wv;
                    }
                    return p;
                };

                // Xn/Yn feed only the generic (curved-piece) angular and
                // radial scans — straight edges use closed forms below.
                const bool deg1 = active->degree() == 1;
                std::vector<double> Xn, Yn;
                if (!deg1) {
                    Xn.resize(sd.w.size());
                    Yn.resize(sd.w.size());
                    for (std::size_t i = 0; i < sd.w.size(); ++i) {
                        Xn[i] = sd.A[ax.u][i] -
                                center.unchecked(ax.u) * sd.w[i];
                        Yn[i] = sd.A[ax.v][i] -
                                center.unchecked(ax.v) * sd.w[i];
                    }
                }

                // Perpendicular constancy for 3D.
                if (hasW) {
                    if (deg1) {
                        // z(t) is affine along a straight edge — the maximum
                        // of |z - z0| is attained at an endpoint. Exact, no
                        // Bernstein machinery needed.
                        const RVec A = active->startPoint();
                        const RVec B = active->endPoint();
                        const double perp = std::max(
                            std::abs(A.unchecked(ax.w) - z0),
                            std::abs(B.unchecked(ax.w) - z0));
                        maxPerp = std::max(maxPerp, perp);
                        perpLower = std::max(perpLower, perp);
                        if (maxPerp > options_.perpendicularConstantTolMm) {
                            reject = true;
                            rejectReason = "OutOfPlaneVariation";
                            break;
                        }
                    } else {
                        std::vector<double> Zn(sd.w.size());
                        for (std::size_t i = 0; i < sd.w.size(); ++i) {
                            Zn[i] = sd.A[ax.w][i] - z0 * sd.w[i];
                        }
                        const std::vector<double> Z2 =
                            bernstein::multiply(Zn, Zn);
                        const RationalScanResult zScan =
                            scanSquaredRationalOnSubinterval(Z2, sd.w, 0.0, 1.0,
                                                             working);
                        if (zScan.denominatorUnproven) unproven = true;
                        const double perp =
                            std::sqrt(std::max(0.0, zScan.maxRatio));
                        maxPerp = std::max(maxPerp, perp);
                        perpLower = std::max(
                            perpLower,
                            std::sqrt(std::max(0.0, zScan.maxEvaluatedRatio)));
                        if (maxPerp > options_.perpendicularConstantTolMm) {
                            reject = true;
                            rejectReason = "OutOfPlaneVariation";
                            break;
                        }
                    }
                }

                // Angular monotonicity. For a straight (degree-1) edge the
                // signed angular velocity around the center is constant:
                // cross(p(t) - c, dp/dt) = (A - c) x d for all t, since the
                // t-dependent term is d x d = 0. One exact 2x2 determinant
                // replaces the derivative/multiply/root-isolation cascade.
                // When cancellation makes the sign numerically ambiguous the
                // piece is nearly radial — perpendicular to the arc tangent —
                // so its angular effect is negligible and it is treated like
                // the generic path's identically-zero case: the radial
                // certificate captures its entire deviation either way.
                bool angZero;
                if (deg1) {
                    const RVec A = active->startPoint();
                    const RVec B = active->endPoint();
                    const double pu0 = A.unchecked(ax.u) - center.unchecked(ax.u);
                    const double pv0 = A.unchecked(ax.v) - center.unchecked(ax.v);
                    const double du = B.unchecked(ax.u) - A.unchecked(ax.u);
                    const double dv = B.unchecked(ax.v) - A.unchecked(ax.v);
                    const double cross = pu0 * dv - pv0 * du;
                    const double scale =
                        std::abs(pu0 * dv) + std::abs(pv0 * du);
                    const double eps = 1e-11 * scale + 1e-300;
                    if (std::abs(cross) <= eps) {
                        angZero = true;
                    } else {
                        angZero = false;
                        anyAngularMotion = true;
                        const bool positive = cross > 0.0;
                        if (positive != requiredPositive) {
                            reject = true;
                            rejectReason = "WrongOrientation";
                            break;
                        }
                        anyMatchingRegion = true;
                    }
                } else {
                    // Angular numerator.
                    const std::vector<double> wp = bernstein::derivative(sd.w);
                    const std::vector<double> Xnp = bernstein::derivative(Xn);
                    const std::vector<double> Ynp = bernstein::derivative(Yn);
                    const std::vector<double> term1 = bernstein::multiply(
                        Xn, subtract(bernstein::multiply(Ynp, sd.w),
                                     bernstein::multiply(Yn, wp)));
                    const std::vector<double> term2 = bernstein::multiply(
                        Yn, subtract(bernstein::multiply(Xnp, sd.w),
                                     bernstein::multiply(Xn, wp)));
                    const std::vector<double> angNum = subtract(term1, term2);
                    const double angZeroEps = scaleAwareZeroEps(angNum);
                    angZero = isIdenticallyZero(angNum);

                    if (!angZero) {
                        anyAngularMotion = true;
                        const SignPartition part =
                            criticalParameters({&angNum}, working);
                        for (const auto& fi : part.freeIntervals) {
                            if (!(fi.second > fi.first)) continue;
                            const ProvenSign s = proveBernsteinSignOnSubinterval(
                                angNum, fi.first, fi.second, angZeroEps, working);
                            if (s == ProvenSign::Mixed) {
                                reject = true;
                                rejectReason = "AngularMonotonicityUnproven";
                                break;
                            }
                            if (s == ProvenSign::Positive) {
                                if (!requiredPositive) {
                                    reject = true;
                                    rejectReason = "WrongOrientation";
                                    break;
                                }
                                anyMatchingRegion = true;
                            } else if (s == ProvenSign::Negative) {
                                if (requiredPositive) {
                                    reject = true;
                                    rejectReason = "WrongOrientation";
                                    break;
                                }
                                anyMatchingRegion = true;
                            } else {
                                unproven = true;
                            }
                        }
                        if (reject) break;
                        for (const auto& tz : part.transitionZones) {
                            if (!(tz.second > tz.first)) continue;
                            const std::vector<double> sub =
                                restrictBernstein(angNum, tz.first, tz.second);
                            double mn = sub.front(), mx = sub.front();
                            for (double v : sub) {
                                mn = std::min(mn, v);
                                mx = std::max(mx, v);
                            }
                            const bool allNonNeg = mn >= -angZeroEps;
                            const bool allNonPos = mx <= angZeroEps;
                            if (allNonNeg && allNonPos) continue;
                            if (allNonNeg) {
                                if (!requiredPositive) {
                                    reject = true;
                                    rejectReason = "WrongOrientation";
                                    break;
                                }
                            } else if (allNonPos) {
                                if (requiredPositive) {
                                    reject = true;
                                    rejectReason = "WrongOrientation";
                                    break;
                                }
                            } else {
                                unproven = true;
                            }
                        }
                        if (reject) break;
                    }


                }

                // Radial scan. For degree-1 spans use the exact quadratic
                // fast path from §8.4.3; otherwise use the generic rational
                // certificate. Both are mathematically equivalent for a
                // straight edge, but the quadratic is cheaper and easier to
                // audit.
                double rhoMin = 0.0;
                double rhoMax = 0.0;
                double rhoWitnessT = 0.0;
                if (active->degree() == 1) {
                    const RVec A = active->startPoint();
                    const RVec B = active->endPoint();
                    const double pu0 = A.unchecked(ax.u) - center.unchecked(ax.u);
                    const double pv0 = A.unchecked(ax.v) - center.unchecked(ax.v);
                    const double du = B.unchecked(ax.u) - A.unchecked(ax.u);
                    const double dv = B.unchecked(ax.v) - A.unchecked(ax.v);
                    const double qa = du * du + dv * dv;
                    const double qb = 2.0 * (pu0 * du + pv0 * dv);
                    const double qc = pu0 * pu0 + pv0 * pv0;
                    const auto rho2At = [&](double t) {
                        return std::max(0.0, qa * t * t + qb * t + qc);
                    };
                    const double tStar = qa > 0.0 ? -qb / (2.0 * qa) : -1.0;
                    double minR2 = std::numeric_limits<double>::infinity();
                    double maxR2 = 0.0;
                    double bestRadial = -1.0;
                    for (double t : {0.0, 1.0, tStar}) {
                        if (t < 0.0 || t > 1.0) continue;
                        const double r2 = rho2At(t);
                        const double rho = std::sqrt(r2);
                        minR2 = std::min(minR2, r2);
                        maxR2 = std::max(maxR2, r2);
                        const double err = std::abs(rho - radiusMm);
                        radialLower = std::max(radialLower, err);
                        if (err > bestRadial) {
                            bestRadial = err;
                            rhoWitnessT = t;
                        }
                    }
                    rhoMin = std::sqrt(std::max(0.0, minR2));
                    rhoMax = std::sqrt(std::max(0.0, maxR2));
                } else {
                    const std::vector<double> R2 = add(
                        bernstein::multiply(Xn, Xn),
                        bernstein::multiply(Yn, Yn));
                    const RationalScanResult rhoScan =
                        scanSquaredRationalOnSubinterval(R2, sd.w, 0.0, 1.0,
                                                         working);
                    if (rhoScan.denominatorUnproven) unproven = true;
                    rhoMin = std::sqrt(std::max(0.0, rhoScan.minRatio));
                    rhoMax = std::sqrt(std::max(0.0, rhoScan.maxRatio));
                    rhoWitnessT = rhoScan.normalizedT;
                    const double rEvalLo =
                        std::sqrt(std::max(0.0, rhoScan.minEvaluatedRatio));
                    const double rEvalHi =
                        std::sqrt(std::max(0.0, rhoScan.maxEvaluatedRatio));
                    radialLower = std::max(
                        radialLower,
                        std::max(std::abs(rEvalLo - radiusMm),
                                 std::abs(rEvalHi - radiusMm)));
                }

                certifiedRhoMin = std::min(certifiedRhoMin, rhoMin);
                if (rhoMin <= centerEps && !angZero) {
                    reject = true;
                    rejectReason = "CenterClearanceUnproven";
                    break;
                }
                const double radial =
                    std::max(std::abs(rhoMin - radiusMm),
                             std::abs(rhoMax - radiusMm));
                if (radial > maxRadial) {
                    maxRadial = radial;
                    witnessS = globalS(rhoWitnessT);
                    witness = rationalPoint(rhoWitnessT);
                }
            }
            if (reject) break;
        }

        if (reject) {
            cert.rejectionReason = rejectReason;
            return cert;
        }
        if (!anyAngularMotion) {
            cert.rejectionReason = "AngularMotionZero";
            return cert;
        }
        if (!anyMatchingRegion) {
            cert.rejectionReason = unproven ? "AngularMonotonicityUnproven"
                                            : "WrongOrientation";
            return cert;
        }

        // Winding guard.
        if (std::isfinite(certifiedRhoMin) && certifiedRhoMin > 0.0) {
            const double requiredForOneExtraTurn =
                certifiedRhoMin * (std::abs(signedSweepRad) + kTwoPi);
            if (interval.length() >= requiredForOneExtraTurn - 1e-8) {
                cert.rejectionReason = "AngularWindingAmbiguous";
                return cert;
            }
        }

        const double combinedBefore =
            std::sqrt(maxRadial * maxRadial + maxPerp * maxPerp) +
            endpointConstructionErrorMm;
        const double upper = combinedBefore * (1.0 + 1e-12) +
                             options_.certificateSafetyMarginMm;
        const double lower = std::max(radialLower, perpLower);

        cert.lowerMm = lower;
        cert.upperMm = upper;
        cert.witnessS = witnessS;
        cert.witnessPoint = witness;

        if (upper <= geoTol) {
            cert.feasible = true;
            return cert;
        }
        if (lower > geoTol) {
            cert.rejectionReason = "DeviationExceedsTolerance";
            return cert;
        }

        // Undecided band: refine regardless of the unproven flag — certified
        // root-interval width alone can keep the upper bound above geoTol.
        double next = working * 0.5;
        if (next < floorTol) next = floorTol;
        if (next >= working) break;
        working = next;
    }

    cert.rejectionReason = "CertificateUndecidedWithinNumericalSafetyBand";
    return cert;
}

} // namespace GCodeExport
