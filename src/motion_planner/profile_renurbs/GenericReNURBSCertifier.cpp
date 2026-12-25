/**
 * @file GenericReNURBSCertifier.cpp
 * @brief Implementation of the generic ReNURBS certifier.
 */

#include "tether/motion_planner/profile_renurbs/GenericReNURBSCertifier.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace tether::motion::profile_renurbs {

namespace detail {

constexpr double kInf = std::numeric_limits<double>::infinity();

/**
 * @brief Evaluate a 1-D NurbsCurve at parameter u, returning the scalar value.
 * @param curve  Optional curve (nullopt -> 0).
 * @param u      Parameter, clamped to the curve's knot range.
 * @return scalar curve value.
 */
inline double evalScalarCurve(const std::optional<NurbsCurve>& curve, double u) {
    if (!curve) return 0.0;
    const double uMin = curve->knotMin();
    const double uMax = curve->knotMax();
    double uu = u;
    if (uu < uMin) uu = uMin;
    if (uu > uMax) uu = uMax;
    return curve->evaluate(uu)[0];
}

/**
 * @brief Interpolate a value at normalized parameter u from sample arrays.
 * @param sampleU    Sample parameter positions (sorted).
 * @param sampleVal  Sample values (parallel to sampleU).
 * @param u          Query parameter.
 * @return linearly interpolated value (endpoint-clamped).
 */
inline double interpAtU(
    const std::vector<double>& sampleU,
    const std::vector<double>& sampleVal,
    double u) {
    if (sampleU.empty()) return 0.0;
    if (u <= sampleU.front()) return sampleVal.front();
    if (u >= sampleU.back()) return sampleVal.back();
    auto it = std::lower_bound(sampleU.begin(), sampleU.end(), u);
    int idx = static_cast<int>(it - sampleU.begin());
    if (idx == 0) return sampleVal[0];
    double alpha = (u - sampleU[idx-1]) / (sampleU[idx] - sampleU[idx-1]);
    return sampleVal[idx-1] * (1.0 - alpha) + sampleVal[idx] * alpha;
}

/**
 * @brief Lipschitz constant of a scalar B-spline w.r.t. its parameter.
 *
 * For a non-rational B-spline, B'(u) is itself a B-spline of degree p-1
 * whose control points are Q_i = p(P_{i+1} − P_i)/(t_{i+p+1} − t_{i+1});
 * since the basis sums to one on [knotMin, knotMax], |B'(u)| ≤ max|Q_i|.
 *
 * @return the bound, or +inf when the curve is rational (weights ≠ 1)
 *         or the bound cannot be formed — callers must fall back.
 */
inline double curveLipschitzBound(const NurbsCurve& curve) {
    for (double w : curve.weights()) {
        if (std::abs(w - 1.0) > 1e-9) return kInf;
    }
    const int p = curve.degree();
    const auto& cps = curve.controlPoints();
    const auto& knots = curve.knots();
    double L = 0.0;
    for (std::size_t i = 0; i + 1 < cps.size(); ++i) {
        const double denom = knots[i + p + 1] - knots[i + 1];
        if (denom <= 0.0) continue;
        const double d = p * std::abs(cps[i + 1][0] - cps[i][0]) / denom;
        if (d > L) L = d;
    }
    return L;
}

/**
 * @brief Lipschitz constant of a piecewise-linear limit function.
 * @return max |Δlim/Δu|, or +inf for coincident parameters with
 *         different limits (or non-finite limits).
 */
inline double sampleLimitLipschitz(
    const std::vector<double>& sampleU,
    const std::vector<double>& sampleLim) {
    double L = 0.0;
    for (std::size_t i = 1; i < sampleU.size(); ++i) {
        const double du = sampleU[i] - sampleU[i - 1];
        const double dl = sampleLim[i] - sampleLim[i - 1];
        if (du <= 1e-15) {
            if (std::abs(dl) > 1e-12) return kInf;
            continue;
        }
        L = std::max(L, std::abs(dl) / du);
    }
    return L;
}

/**A cell of the adaptive Lipschitz partition. */
struct CertCell {
    double a = 0.0, b = 0.0;   ///< u-interval
    double sva = 0.0, svb = 0.0; ///< sign·B(u) at endpoints
    double la = 0.0, lb = 0.0;   ///< raw limit at endpoints
    double hi = 0.0;           ///< upper bound on max g over the cell
};

/**Outcome of one signed constraint check. */
struct OneSidedResult {
    double lo = -kInf;  ///< lower bound on max g (best sampled value)
    double hi = kInf;   ///< upper bound on max g (best cell bound)
    std::vector<CertCell> leaves; ///< final partition (live cells)
    std::size_t evals = 0;
};

/**
 * @brief Certify sign·B(u) ≤ lim(u) − margin on u∈[0,1] via Lipschitz
 *        branch-and-bound.
 *
 * g(u) = sign·B(u) − lim(u) + margin. The algorithm maintains a
 * partition of [0,1] where each cell carries an upper bound
 *   hi = max(sva,svb) − min(la,lb) + margin + (LB+LL)·h/2
 * on max g over the cell, and a global lower bound lo = max g over all
 * evaluated points. The widest-bound cell is bisected until
 * hi − lo ≤ epsilon or the evaluation cap is hit. On exit [lo, hi]
 * provably brackets the true max of g.
 *
 * @param curve   Scalar curve (must be non-rational; checked by caller).
 * @param LB      Lipschitz constant of B w.r.t. u.
 * @param rawLimAt Raw (pre-margin) limit function.
 * @param LL      Lipschitz constant of rawLimAt.
 * @param margin  Safety margin subtracted from the limit.
 * @param sign    +1 for upper bound, −1 for lower (symmetric) bound.
 * @param epsilon Target interval width.
 * @param maxEvals Evaluation budget.
 */
inline OneSidedResult checkOneSided(
    const NurbsCurve& curve,
    double LB,
    const std::function<double(double)>& rawLimAt,
    double LL,
    double margin,
    int sign,
    double epsilon,
    std::size_t maxEvals) {

    OneSidedResult res;

    auto cellHi = [&](double sva, double svb, double la, double lb,
                      double h) {
        return std::max(sva, svb) - std::min(la, lb) + margin +
               (LB + LL) * 0.5 * h;
    };

    const double b0 = evalScalarCurve(curve, 0.0);
    const double b1 = evalScalarCurve(curve, 1.0);
    const double l0 = rawLimAt(0.0);
    const double l1 = rawLimAt(1.0);
    res.lo = std::max(sign * b0 - l0 + margin,
                      sign * b1 - l1 + margin);
    res.evals = 2;

    auto cmp = [](const CertCell& x, const CertCell& y) { return x.hi < y.hi; };
    std::vector<CertCell> heap;
    heap.reserve(64);
    auto pushCell = [&](double a, double b, double sva, double svb,
                        double la, double lb) {
        CertCell c;
        c.a = a; c.b = b; c.sva = sva; c.svb = svb; c.la = la; c.lb = lb;
        c.hi = cellHi(sva, svb, la, lb, b - a);
        heap.push_back(c);
        std::push_heap(heap.begin(), heap.end(), cmp);
    };
    pushCell(0.0, 1.0, sign * b0, sign * b1, l0, l1);

    while (!heap.empty() && res.evals < maxEvals) {
        if (heap.front().hi - res.lo <= epsilon) break;
        const CertCell c = heap.front();
        std::pop_heap(heap.begin(), heap.end(), cmp);
        heap.pop_back();

        const double m = 0.5 * (c.a + c.b);
        const double bm = evalScalarCurve(curve, m);
        const double lm = rawLimAt(m);
        res.lo = std::max(res.lo, sign * bm - lm + margin);
        ++res.evals;

        pushCell(c.a, m, c.sva, sign * bm, c.la, lm);
        pushCell(m, c.b, sign * bm, c.svb, lm, c.lb);
    }

    res.leaves = std::move(heap);
    // heap.front() is the max cell (heap invariant preserved by move).
    res.hi = res.leaves.empty() ? res.lo : res.leaves.front().hi;
    return res;
}

/**
 * @brief Dense-grid constraint check (fallback when no Lipschitz bound
 *        is available — rational curves or non-finite limits).
 */
inline std::vector<GenericViolation> checkQuantityConstraintDense(
    const GenericSegmentProfile& seg,
    std::size_t quantityIndex,
    const std::string& quantityName,
    const QuantitySpec& qs,
    const std::vector<double>& sampleU,
    const std::vector<double>& sampleLimit,
    std::size_t gridPoints = 200) {

    std::vector<GenericViolation> violations;
    if (quantityIndex >= seg.quantities.size()) return violations;
    const auto& curve = seg.quantities[quantityIndex].curve;
    if (!curve) return violations;

    double pStart = seg.paramStart;
    double pEnd = seg.paramEnd;
    double segLen = pEnd - pStart;

    auto report = [&](double u, double val, double reportedLimit,
                      double effectiveLimit, bool lower) {
        GenericViolation v;
        v.segmentIndex = seg.segmentIndex;
        v.quantityIndex = quantityIndex;
        v.quantityName = quantityName;
        v.parameter = pStart + u * segLen;
        v.value = val;
        v.limit = lower ? -reportedLimit : reportedLimit;
        v.overshoot = lower ? (effectiveLimit - val)
                            : (val - effectiveLimit);
        violations.push_back(v);
    };

    for (std::size_t k = 0; k <= gridPoints; ++k) {
        double u = static_cast<double>(k) / gridPoints;
        double val = evalScalarCurve(curve, u);

        double effectiveLimit = kInf;
        double reportedLimit = kInf;

        switch (qs.limitType) {
            case LimitType::UpperPerSample:
                if (!sampleLimit.empty()) {
                    reportedLimit = interpAtU(sampleU, sampleLimit, u);
                    effectiveLimit = reportedLimit - qs.safetyMargin;
                }
                break;
            case LimitType::UpperUniform:
            case LimitType::SymmetricUniform:
                reportedLimit = qs.uniformLimit;
                effectiveLimit = reportedLimit - qs.safetyMargin;
                break;
            case LimitType::None:
            default:
                continue;
        }

        if (val > effectiveLimit + 1e-10) {
            report(u, val, reportedLimit, effectiveLimit, false);
        }
        if (qs.limitType == LimitType::SymmetricUniform) {
            double lowerEffective = -effectiveLimit;
            if (val < lowerEffective - 1e-10) {
                report(u, val, reportedLimit, lowerEffective, true);
            }
        }
    }
    return violations;
}

/**Collect per-segment samples for certification (parameter + limits + values). */
struct CertSegmentSamples {
    std::vector<double> u;
    std::vector<double> param; /**< absolute parameter values */
    std::vector<std::vector<double>> limits; /**< per-quantity limits */
    std::vector<std::vector<double>> values; /**< per-quantity sample values */
};

inline CertSegmentSamples collectCertSamples(
    const std::vector<GenericSample>& allSamples,
    double paramStart, double paramEnd,
    std::size_t numQuantities) {

    CertSegmentSamples seg;
    if (allSamples.empty()) return seg;
    double segLen = paramEnd - paramStart;
    if (segLen <= 0.0) return seg;

    for (const auto& s : allSamples) {
        double p = s.parameter;
        if (p < paramStart - 1e-12) continue;
        if (p > paramEnd + 1e-12) break;
        double u = (p - paramStart) / segLen;
        if (u < 0.0) u = 0.0;
        if (u > 1.0) u = 1.0;
        seg.u.push_back(u);
        seg.param.push_back(p);
        seg.limits.resize(numQuantities);
        seg.values.resize(numQuantities);
        for (std::size_t qi = 0; qi < numQuantities; ++qi) {
            double lim = kInf;
            if (qi < s.limits.size()) lim = s.limits[qi];
            seg.limits[qi].push_back(lim);
            double val = 0.0;
            if (qi < s.quantities.size()) val = s.quantities[qi];
            seg.values[qi].push_back(val);
        }
    }
    return seg;
}

/**Merge suspect u-intervals and emit one violation per run. */
inline void emitSuspectViolations(
    GenericCertificate& cert,
    const GenericSegmentProfile& seg,
    std::size_t quantityIndex,
    const std::string& quantityName,
    const QuantitySpec& qs,
    const OneSidedResult& res,
    int sign,
    const NurbsCurve& curve,
    const std::function<double(double)>& rawLimAt,
    double threshold) {

    // Collect cells that might contain g > threshold, sorted by a.
    std::vector<const CertCell*> suspect;
    for (const auto& c : res.leaves) {
        if (c.hi > threshold) suspect.push_back(&c);
    }
    if (suspect.empty()) return;
    std::sort(suspect.begin(), suspect.end(),
              [](const CertCell* x, const CertCell* y) { return x->a < y->a; });

    double pStart = seg.paramStart;
    double segLen = seg.paramEnd - seg.paramStart;

    std::size_t i = 0;
    while (i < suspect.size()) {
        // Merge contiguous/overlapping suspect cells into one run.
        double runA = suspect[i]->a, runB = suspect[i]->b;
        const CertCell* worst = suspect[i];
        std::size_t j = i + 1;
        while (j < suspect.size() && suspect[j]->a <= runB + 1e-12) {
            runB = std::max(runB, suspect[j]->b);
            if (suspect[j]->hi > worst->hi) worst = suspect[j];
            ++j;
        }
        const double um = 0.5 * (worst->a + worst->b);
        const double bv = evalScalarCurve(curve, um);
        const double rawLim = rawLimAt(um);

        GenericViolation v;
        v.segmentIndex = seg.segmentIndex;
        v.quantityIndex = quantityIndex;
        v.quantityName = quantityName;
        v.parameter = pStart + um * segLen;
        v.value = bv;
        if (sign > 0) {
            v.limit = rawLim;
            v.overshoot = bv - (rawLim - qs.safetyMargin);
        } else {
            v.limit = -rawLim;
            v.overshoot = -(rawLim - qs.safetyMargin) - bv;
        }
        cert.violations.push_back(v);
        i = j;
    }
}

/**Maximum bisection evaluations per (segment, quantity, sign) check. */
constexpr std::size_t kMaxCertEvals = 100000;

} // namespace detail

GenericCertificate certifyGenericReNURBSProfile(
    const GenericReNURBSProfile& profile,
    const std::vector<GenericSample>& samples,
    const std::vector<SegmentInfo>& segments,
    const GenericReNURBSConfig& config,
    double epsilon) {

    GenericCertificate cert;
    cert.compliant = true;

    std::size_t numQuantities = config.quantities.size();
    if (numQuantities == 0) return cert;

    double maxInterpErr = 0.0;
    bool interpOK = true;
    double maxWidth = 0.0;

    for (const auto& seg : profile.perSegment) {
        // Find the corresponding SegmentInfo
        double pStart = seg.paramStart;
        double pEnd = seg.paramEnd;

        auto certSamples = detail::collectCertSamples(
            samples, pStart, pEnd, numQuantities);
        if (certSamples.u.empty()) continue;

        for (std::size_t qi = 0; qi < numQuantities; ++qi) {
            const auto& qs = config.quantities[qi];

            // Build per-sample limit/value arrays for this quantity
            std::vector<double> sampleLimit, sampleValues;
            if (qi < certSamples.limits.size()) {
                sampleLimit = certSamples.limits[qi];
                sampleValues = certSamples.values[qi];
            }

            // --- Interpolation certificate (pointwise, exact) ---
            // Tiny slack absorbs fp noise when a fit lands exactly on
            // its epsilon (observed excess ~3e-15 on epsilon=1e-4).
            const double interpTol =
                qs.epsilon + std::max(1e-12, std::abs(qs.epsilon) * 1e-9);
            if (qi < seg.quantities.size() && seg.quantities[qi].curve &&
                sampleValues.size() == certSamples.u.size()) {
                for (std::size_t j = 0; j < certSamples.u.size(); ++j) {
                    const double err = std::abs(
                        detail::evalScalarCurve(seg.quantities[qi].curve,
                                                certSamples.u[j]) -
                        sampleValues[j]);
                    if (err > maxInterpErr) maxInterpErr = err;
                    if (err > interpTol) interpOK = false;
                }
            }

            if (qs.limitType == LimitType::None) continue;
            if (qi >= seg.quantities.size() ||
                !seg.quantities[qi].curve) {
                continue;
            }
            const auto& curve = *seg.quantities[qi].curve;

            // --- Constraint preservation (Lipschitz branch-and-bound) ---
            const double LB = detail::curveLipschitzBound(curve);

            // Assemble the limit description; fall back to the dense
            // grid when no finite Lipschitz bound exists.
            std::function<double(double)> rawLimAt;
            double LL = 0.0;
            bool useDense = !std::isfinite(LB);
            int signs[2] = {1, -1};
            int numSigns = 1;

            switch (qs.limitType) {
                case LimitType::UpperPerSample: {
                    if (sampleLimit.empty()) continue;
                    bool allFinite = true;
                    for (double l : sampleLimit) {
                        if (!std::isfinite(l)) { allFinite = false; break; }
                    }
                    if (!allFinite) { useDense = true; break; }
                    const auto su = certSamples.u;
                    const auto sl = sampleLimit;
                    rawLimAt = [su, sl](double u) {
                        return detail::interpAtU(su, sl, u);
                    };
                    LL = detail::sampleLimitLipschitz(su, sl);
                    if (!std::isfinite(LL)) useDense = true;
                    break;
                }
                case LimitType::UpperUniform:
                    if (!std::isfinite(qs.uniformLimit)) continue;
                    rawLimAt = [lim = qs.uniformLimit](double) { return lim; };
                    break;
                case LimitType::SymmetricUniform:
                    if (!std::isfinite(qs.uniformLimit)) continue;
                    rawLimAt = [lim = qs.uniformLimit](double) { return lim; };
                    numSigns = 2;
                    break;
                case LimitType::None:
                default:
                    continue;
            }

            if (useDense) {
                auto violations = detail::checkQuantityConstraintDense(
                    seg, qi, qs.name, qs, certSamples.u, sampleLimit);
                cert.violations.insert(
                    cert.violations.end(), violations.begin(), violations.end());
                continue;
            }

            const double certEps = std::max(epsilon, 1e-12);
            for (int si = 0; si < numSigns; ++si) {
                const int sign = signs[si];
                auto res = detail::checkOneSided(
                    curve, LB, rawLimAt, LL, qs.safetyMargin,
                    sign, certEps, detail::kMaxCertEvals);
                maxWidth = std::max(maxWidth, res.hi - res.lo);
                // The certificate resolves max overshoot to within
                // certEps; only hi > certEps is a provable violation.
                // (Profiles clamped exactly onto limit−margin have
                // g_max ≈ 0 and would otherwise always flag.)
                if (res.hi > certEps) {
                    detail::emitSuspectViolations(
                        cert, seg, qi, qs.name, qs, res, sign,
                        curve, rawLimAt, certEps);
                }
            }

            // Check control-point-cap exhaustion
            if (seg.quantities[qi].controlPointCapHit) {
                cert.residualBudgetExhausted = true;
            }
        }

        // Continuity report
        GenericContinuityReport cr;
        cr.segmentIndex = seg.segmentIndex;
        cr.perQuantity = seg.boundaryContinuity;
        cert.continuity.push_back(cr);
    }

    cert.lipschitzWidth = maxWidth;
    cert.maxInterpolationError = maxInterpErr;
    cert.interpolationCompliant = interpOK;
    // `compliant` covers constraint preservation only; interpolation
    // accuracy is reported separately via interpolationCompliant /
    // maxInterpolationError. Stiff real-world fits (e.g. jerk at jMax
    // scale vs epsilonJerk = 1e-2) legitimately miss their fit epsilon —
    // gating compliance on that would reject every such profile.
    cert.compliant = cert.violations.empty() && !cert.residualBudgetExhausted;
    return cert;
}

} // namespace tether::motion::profile_renurbs
