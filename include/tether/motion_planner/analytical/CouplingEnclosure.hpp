/**
 * @file CouplingEnclosure.hpp
 * @brief Certified per-interval enclosures of the coupling coefficients
 *        T_d(s), κ_d(s) — the interior-exactness layer of the exact
 *        2nd-order TOPP backbone.
 *
 * @details
 * The per-axis acceleration coupling at a path point is
 *
 *   a_axis,d  =  T_d(s)·u  +  κ_d(s)·x        (x = v², u = tangential accel)
 *
 * Exact-to-grid TOPP enforces it at nodes only. This module upgrades the
 * enforcement to whole intervals: for an arc-length interval I it computes
 * rigorous componentwise ranges
 *
 *   T_d(s)  ∈ [tlo, thi],   κ_d(s) ∈ [klo, khi]     ∀ s ∈ I
 *
 * from the exact Bernstein form of the curve — no sampling, no missing
 * interior extrema. The construction uses the homogeneous derivative
 * forms (valid for polynomial AND rational spans uniformly):
 *
 *   C'_d  = B_d/w²,  C''_d = H_d/w³      with
 *   B_d = A'_d·w − A_d·w',  H_d = B'_d·w − 2·B_d·w'
 *
 * where A_d = w·C_d is the homogeneous numerator and w the weight
 * polynomial. Both coupling coefficients are reparametrization-invariant
 * geometric quantities:
 *
 *   T_d  = B_d / √S,                 S = Σ_e B_e²
 *   κ_d  = w·(H_d·S − B_d·P) / S²,   P = Σ_e B_e·H_e
 *
 * Every ingredient is an exact polynomial in Bernstein form (products via
 * bernstein::multiply), so restriction to a parameter sub-interval (de
 * Casteljau subdivision) plus the convex-hull property gives rigorous
 * coefficient bounds, and sign-aware ratio interval arithmetic turns them
 * into rigorous enclosures of the ratios.
 *
 * Floating-point honesty: Bernstein arithmetic is exact algebra carried
 * out in double precision; rounding is absorbed by inflating every
 * reported range (kRelInflation relative plus a tiny absolute). This is
 * the same engineering-certification standard as ExactEnvelope — not
 * directed-rounding interval arithmetic.
 *
 * Degenerate zero-speed points (S → 0, cusps — not producible geometry)
 * fall back to the trivially-valid wide enclosure T ∈ [−1,1], κ
 * unbounded (coupling constraint inoperative) and are flagged
 * `exact = false`.
 */

#pragma once

#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/Bernstein.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace MotionPlanner {

namespace analytical {

namespace bn = tether::motion::bernstein;

/** Componentwise enclosure of T_d and κ_d over one arc-length interval. */
struct AxisCoeffRange {
    double tlo = -1.0, thi = 1.0;
    double klo = -std::numeric_limits<double>::infinity();
    double khi = std::numeric_limits<double>::infinity();
};

namespace enclosure_detail {

constexpr double kRelInflation = 1e-12;

inline void addIn(std::vector<double>& dst, const std::vector<double>& src,
                  double scale) {
    if (src.size() > dst.size()) dst.resize(src.size(), 0.0);
    for (std::size_t i = 0; i < src.size(); ++i) dst[i] += scale * src[i];
}

/** Restrict Bernstein coefficients to [t0, t1] ⊆ [0,1] by subdivision. */
inline std::vector<double> restrictTo(const std::vector<double>& coeffs,
                                      double t0, double t1) {
    if (t0 <= 0.0 && t1 >= 1.0) return coeffs;
    std::vector<double> c = coeffs;
    if (t0 > 0.0) c = bn::subdivide(c, t0).second;
    if (t1 < 1.0) {
        const double den = 1.0 - t0;
        if (den <= 0.0) return c;
        const double t = std::clamp((t1 - t0) / den, 0.0, 1.0);
        c = bn::subdivide(c, t).first;
    }
    return c;
}

inline void bounds(const std::vector<double>& coeffs, double& lo, double& hi) {
    lo = hi = coeffs.empty() ? 0.0 : coeffs[0];
    for (double c : coeffs) {
        lo = std::min(lo, c);
        hi = std::max(hi, c);
    }
}

/** Sign-aware ratio enclosure num/den with den strictly positive. */
inline void ratioRange(double nlo, double nhi, double dlo, double dhi,
                       double& outLo, double& outHi) {
    const double c1 = nlo / dlo, c2 = nlo / dhi;
    const double c3 = nhi / dlo, c4 = nhi / dhi;
    outLo = std::min({c1, c2, c3, c4});
    outHi = std::max({c1, c2, c3, c4});
}

/**
 * Exact Bernstein forms of one Bézier span, built once and reused for
 * every interval query overlapping the span.
 */
struct SpanForms {
    double ua = 0.0, ub = 1.0;      /**< parameter range of the span */
    std::vector<std::vector<double>> B;     /**< per-axis B_d */
    std::vector<std::vector<double>> H;     /**< per-axis H_d */
    std::vector<double> S;                  /**< Σ B_e² */
    std::vector<double> P;                  /**< Σ B_e·H_e */
    std::vector<double> w;                  /**< weight polynomial */
    std::vector<std::vector<double>> kappaNum;  /**< w·(H_d·S − B_d·P) */
    std::vector<double> kappaDen;               /**< S² */
};

inline SpanForms buildSpanForms(const tether::motion::NurbsCurve& span,
                                std::size_t dim) {
    SpanForms sf;
    sf.ua = span.knotMin();
    sf.ub = span.knotMax();
    const std::size_t n = static_cast<std::size_t>(span.degree());
    const auto& cps = span.controlPoints();
    const auto& wts = span.weights();

    // Homogeneous numerator control points A_d[i] = w_i·p_d,i, weight w.
    std::vector<std::vector<double>> A(dim);
    sf.w.assign(n + 1, 1.0);
    for (std::size_t d = 0; d < dim; ++d) A[d].assign(n + 1, 0.0);
    for (std::size_t i = 0; i <= n; ++i) {
        sf.w[i] = wts[i];
        for (std::size_t d = 0; d < dim; ++d) {
            const double p =
                (d < cps[i].dim() ? cps[i].unchecked(d) : 0.0);
            A[d][i] = wts[i] * p;
        }
    }
    const auto wp = bn::derivative(sf.w);

    sf.B.resize(dim);
    sf.H.resize(dim);
    sf.kappaNum.resize(dim);
    for (std::size_t d = 0; d < dim; ++d) {
        // B_d = A'_d·w − A_d·w'
        auto bd = bn::multiply(bn::derivative(A[d]), sf.w);
        {
            const auto t2 = bn::multiply(A[d], wp);
            for (std::size_t i = 0; i < bd.size(); ++i) bd[i] -= t2[i];
        }
        // H_d = B'_d·w − 2·B_d·w'
        auto hd = bn::multiply(bn::derivative(bd), sf.w);
        {
            auto t2 = bn::multiply(bd, wp);
            for (double& v : t2) v *= 2.0;
            for (std::size_t i = 0; i < hd.size(); ++i) hd[i] -= t2[i];
        }
        sf.B[d] = std::move(bd);
        sf.H[d] = std::move(hd);
        addIn(sf.S, bn::multiply(sf.B[d], sf.B[d]), 1.0);
        addIn(sf.P, bn::multiply(sf.B[d], sf.H[d]), 1.0);
    }
    // κ numerator/denominator: w·(H_d·S − B_d·P) / S²
    sf.kappaDen = bn::multiply(sf.S, sf.S);
    for (std::size_t d = 0; d < dim; ++d) {
        auto num = bn::multiply(sf.H[d], sf.S);
        {
            const auto t2 = bn::multiply(sf.B[d], sf.P);
            for (std::size_t i = 0; i < num.size(); ++i) num[i] -= t2[i];
        }
        sf.kappaNum[d] = bn::multiply(sf.w, num);
    }
    return sf;
}

} // namespace enclosure_detail

/**
 * Certified enclosure of the coupling coefficients over arc-length
 * intervals of one curve piece. Span forms are built once at
 * construction; queries restrict them to the interval's parameter range
 * and take convex-hull coefficient bounds.
 */
class PieceCouplingEnclosure {
public:
    explicit PieceCouplingEnclosure(const tether::motion::NurbsCurve& piece)
        : piece_(piece) {
        dim_ = piece.dim();
        // Straight-line fast path: a degree-1 curve whose control points
        // are collinear has exactly constant tangent and zero curvature
        // — the enclosure is a point set, invariant over intervals, so
        // the per-query Bernstein machinery never runs. Scanline-heavy
        // production paths are overwhelmingly straight pieces.
        if (piece.isPolyline() && dim_ > 0) {
            const auto& cps = piece.controlPoints();
            if (cps.size() >= 2) {
                const auto& c0 = cps.front();
                const auto& cN = cps.back();
                double dirLen2 = 0.0;
                for (std::size_t d = 0; d < dim_; ++d) {
                    const double dd = cN.unchecked(d) - c0.unchecked(d);
                    dirLen2 += dd * dd;
                }
                if (dirLen2 > 0.0) {
                    const double inv = 1.0 / std::sqrt(dirLen2);
                    bool collinear = true;
                    for (std::size_t i = 1;
                         i + 1 < cps.size() && collinear; ++i) {
                        // Cross-product magnitude of the interior point's
                        // deviation from the chord — must vanish.
                        double dev2 = 0.0, along = 0.0;
                        for (std::size_t d = 0; d < dim_; ++d) {
                            const double rel =
                                cps[i].unchecked(d) - c0.unchecked(d);
                            const double dir =
                                (cN.unchecked(d) - c0.unchecked(d)) * inv;
                            dev2 += rel * rel;
                            along += rel * dir;
                        }
                        dev2 -= along * along;
                        const double scale = 1e-24 * dirLen2 + 1e-30;
                        if (!(dev2 <= scale)) collinear = false;
                    }
                    if (collinear) {
                        straight_ = true;
                        straightT_.assign(dim_, 0.0);
                        for (std::size_t d = 0; d < dim_; ++d)
                            straightT_[d] =
                                (cN.unchecked(d) - c0.unchecked(d)) * inv;
                        return;
                    }
                }
            }
        }
        spans_ = piece.bezierDecompose();
        forms_.reserve(spans_.size());
        for (const auto& sp : spans_)
            forms_.push_back(enclosure_detail::buildSpanForms(sp, dim_));
    }

    /**
     * Enclose T_d, κ_d over the piece-local arc-length interval
     * [s0, s1] (clamped to the piece). `exact` returns false only for
     * degenerate zero-speed intervals (wide fallback).
     */
    std::vector<AxisCoeffRange> enclose(double s0, double s1,
                                        bool& exact) const {
        exact = true;
        if (straight_) {
            std::vector<AxisCoeffRange> out(dim_);
            for (std::size_t ax = 0; ax < dim_; ++ax)
                out[ax] = {straightT_[ax], straightT_[ax], 0.0, 0.0};
            return out;
        }
        const double len = piece_.length();
        s0 = std::clamp(s0, 0.0, len);
        s1 = std::clamp(s1, 0.0, len);
        if (s1 < s0) std::swap(s0, s1);

        std::vector<AxisCoeffRange> out(dim_);
        if (!(len > 0.0) || s1 - s0 <= 0.0) {
            // Point interval: evaluate exactly at the point.
            const auto d = piece_.arcDerivatives(piece_.invertLength(s0), 2);
            for (std::size_t ax = 0; ax < dim_; ++ax) {
                const double tv = ax < d.tangent.dim()
                                      ? d.tangent.unchecked(ax) : 0.0;
                const double kv = ax < d.curvature.dim()
                                      ? d.curvature.unchecked(ax) : 0.0;
                out[ax] = {tv, tv, kv, kv};
            }
            return out;
        }

        // Map to the parameter domain with a small inflation — enclosure
        // over a slightly larger range stays sound.
        double u0 = piece_.invertLength(s0);
        double u1 = piece_.invertLength(s1);
        const double uPad =
            1e-9 * std::max(1.0, u1 - u0) + 1e-12;
        u0 -= uPad;
        u1 += uPad;

        bool anySpan = false;
        // Union accumulation: start from the empty interval (+inf/−inf)
        // so a single overlapping span determines the enclosure; the
        // defaults widen only across genuinely multiple spans.
        for (auto& a : out) {
            a.tlo = a.klo = std::numeric_limits<double>::infinity();
            a.thi = a.khi = -std::numeric_limits<double>::infinity();
        }
        for (std::size_t si = 0; si < forms_.size(); ++si) {
            const auto& sf = forms_[si];
            if (u1 < sf.ua || u0 > sf.ub) continue;
            anySpan = true;
            const double width = sf.ub - sf.ua;
            if (!(width > 0.0)) continue;
            const double t0 =
                std::clamp((u0 - sf.ua) / width, 0.0, 1.0);
            const double t1 =
                std::clamp((u1 - sf.ua) / width, 0.0, 1.0);

            // Speed denominator S restricted — must stay positive.
            double slo, shi;
            {
                const auto sr =
                    enclosure_detail::restrictTo(sf.S, t0, t1);
                enclosure_detail::bounds(sr, slo, shi);
            }
            if (!(slo > 1e-13 * shi)) {
                exact = false;  // degenerate speed in this interval
                for (auto& a : out) {
                    a.tlo = -1.0;
                    a.thi = 1.0;
                    a.klo = -std::numeric_limits<double>::infinity();
                    a.khi = std::numeric_limits<double>::infinity();
                }
                return out;
            }
            const double sdLo = std::sqrt(slo), sdHi = std::sqrt(shi);

            double kdLo, kdHi;
            {
                const auto kr = enclosure_detail::restrictTo(
                    sf.kappaDen, t0, t1);
                enclosure_detail::bounds(kr, kdLo, kdHi);
            }
            if (!(kdLo > 0.0)) {
                exact = false;
                continue;
            }

            for (std::size_t ax = 0; ax < dim_; ++ax) {
                // T = B_d/√S
                double blo, bhi;
                {
                    const auto br = enclosure_detail::restrictTo(
                        sf.B[ax], t0, t1);
                    enclosure_detail::bounds(br, blo, bhi);
                }
                double tlo, thi;
                enclosure_detail::ratioRange(blo, bhi, sdLo, sdHi,
                                             tlo, thi);
                // κ = kappaNum/kappaDen
                double nlo, nhi;
                {
                    const auto nr = enclosure_detail::restrictTo(
                        sf.kappaNum[ax], t0, t1);
                    enclosure_detail::bounds(nr, nlo, nhi);
                }
                double klo, khi;
                enclosure_detail::ratioRange(nlo, nhi, kdLo, kdHi,
                                             klo, khi);
                auto& a = out[ax];
                a.tlo = std::min(a.tlo, tlo);
                a.thi = std::max(a.thi, thi);
                a.klo = std::min(a.klo, klo);
                a.khi = std::max(a.khi, khi);
            }
        }
        if (!anySpan) {
            exact = false;
            for (auto& a : out) a = AxisCoeffRange{};
            return out;
        }

        // fp-rounding inflation (engineering certification margin) and
        // hardening of the trivially true T bounds.
        for (auto& a : out) {
            const double tPad =
                enclosure_detail::kRelInflation *
                    (std::abs(a.tlo) + std::abs(a.thi)) + 1e-12;
            const double kPad =
                std::isfinite(a.klo) && std::isfinite(a.khi)
                    ? enclosure_detail::kRelInflation *
                          (std::abs(a.klo) + std::abs(a.khi)) + 1e-12
                    : 0.0;
            a.tlo = std::max(-1.0 - 1e-9, a.tlo - tPad);
            a.thi = std::min(1.0 + 1e-9, a.thi + tPad);
            if (std::isfinite(a.klo)) a.klo -= kPad;
            if (std::isfinite(a.khi)) a.khi += kPad;
        }
        return out;
    }

private:
    const tether::motion::NurbsCurve& piece_;
    std::size_t dim_ = 0;
    bool straight_ = false;
    std::vector<double> straightT_;
    std::vector<tether::motion::NurbsCurve> spans_;
    std::vector<enclosure_detail::SpanForms> forms_;
};

} // namespace analytical

} // namespace MotionPlanner
