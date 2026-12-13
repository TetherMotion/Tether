/**
 * @file ThermocoupleExact.hpp
 * @brief High-precision inverse thermocouple conversion (emf ->
 *        temperature) by safeguarded Newton iteration on the ITS-90
 *        forward reference.
 *
 * @details
 * `thermocoupleTempExactC` inverts the exact forward reference
 * polynomials (`thermocoupleEmfMv`) with a bracketed Newton solver:
 * each step evaluates E(t) and the analytic Seebeck coefficient E'(t)
 * together (one simultaneous Horner pass over the same coefficient
 * tables), takes a Newton step, and falls back to bisection whenever
 * the step would leave the bracket. The bracket is maintained from
 * the sign of the residual, so convergence is guaranteed for every
 * monotone piece of the reference — typically 1–3 iterations when
 * seeded with the spline predictor, at most ~60 in pathological cases
 * (bounded, deterministic).
 *
 * Accuracy is residual-limited in float64: |t_hat - t*| is bounded by
 * |E(t_hat) - e| / min|E'|, giving ~1e-10 degC worst case over the
 * full range — roughly seven orders of magnitude inside the 1e-3 degC
 * budget of the spline tier and the NIST inverse's own 0.05 degC
 * approximation error. This is the precision tier: use it where
 * float64 is available and iteration cost is acceptable. On
 * single-precision MCUs use `thermocoupleTempSplineC` instead.
 *
 * Coverage matches the forward reference: the full defined range of
 * every type, including the cryogenic end the NIST inverse polynomials
 * do not cover. Type B is restricted to the unique-inverse branch
 * (emf > 0, t > 42.13 degC); the non-monotone emf dip below that is
 * physically ambiguous and returns NaN, as with the other methods.
 *
 * The spline inverse is used as the initial guess, which makes the
 * common case 1–2 Newton refinements; the result is independent of
 * the guess (the bracket guarantees the same root).
 */

#pragma once

#include <cmath>
#include <limits>

#include "tether/control/thermal/Thermocouple.hpp"
#include "tether/control/thermal/ThermocoupleSpline.hpp"

namespace tether::control::thermal {

namespace detail {

/// Monotone temperature bracket [lo, hi] for the inverse. For type B
/// lo is the zero crossing of E(t) (42.1320996573 degC), above which
/// the reference is strictly increasing and the inverse unique.
inline bool tcExactBracket(ThermocoupleType type, double& lo,
                           double& hi) noexcept {
    switch (type) {
    case ThermocoupleType::B: lo = 42.1320996573; hi = 1820.0; return true;
    case ThermocoupleType::E: lo = -270.0; hi = 1000.0; return true;
    case ThermocoupleType::J: lo = -210.0; hi = 1200.0; return true;
    case ThermocoupleType::K: lo = -270.0; hi = 1372.0; return true;
    case ThermocoupleType::N: lo = -270.0; hi = 1300.0; return true;
    case ThermocoupleType::R: lo = -50.0; hi = 1768.1; return true;
    case ThermocoupleType::S: lo = -50.0; hi = 1768.1; return true;
    case ThermocoupleType::T: lo = -270.0; hi = 400.0; return true;
    }
    return false;
}

} // namespace detail

/**
 * @brief High-precision thermocouple temperature from measured emf.
 *
 * Safeguarded Newton inversion of the exact ITS-90 forward reference
 * polynomials (see file documentation). Requires double precision to
 * realize its accuracy; in float32 use `thermocoupleTempSplineC`.
 *
 * @param type            ThermocoupleType selector.
 * @param emfMv           Measured thermoelectric voltage, mV.
 * @param coldJunctionC   Temperature of the reference/cold junction, °C
 *                        (e.g. terminal temperature from a second
 *                        channel). 0 = reference at 0 °C.
 * @return Measuring-junction temperature in °C (ITS-90 t90), or NaN
 *         when the compensated emf falls outside the type's
 *         unique-inverse range (for type B: the emf must be > 0,
 *         excluding the non-monotone dip near room temperature).
 */
inline double thermocoupleTempExactC(ThermocoupleType type,
                                     double emfMv,
                                     double coldJunctionC = 0.0) noexcept {
    const double eCold = thermocoupleEmfMv(type, coldJunctionC);
    if (std::isnan(eCold)) return eCold;
    const double e = emfMv + eCold;

    // Type B: emf <= 0 sits in the non-monotone dip (E(0 C) = E(42.13 C)
    // = 0), where the inverse is physically ambiguous — refuse it
    // outright rather than extrapolating onto the rising branch.
    if (type == ThermocoupleType::B && e <= 0.0) return detail::tcBad();

    double lo, hi;
    if (!detail::tcExactBracket(type, lo, hi)) return detail::tcBad();

    // Residuals at the bracket ends bound the solvable emf range; the
    // tiny tolerance absorbs endpoint rounding (picovolt scale).
    double eLo, sLo, eHi, sHi;
    detail::tcEmfSeebeck(type, lo, eLo, sLo);
    detail::tcEmfSeebeck(type, hi, eHi, sHi);
    constexpr double edgeTol = 1e-12;
    if (e < eLo - edgeTol || e > eHi + edgeTol) return detail::tcBad();

    // Spline predictor: already within ~1e-3 degC, so Newton needs
    // 1-2 refinements in the common case. The bracket below makes the
    // result independent of the guess.
    double t = thermocoupleTempSplineC(type, e);
    if (std::isnan(t) || !(t > lo && t < hi)) t = 0.5 * (lo + hi);

    // Safeguarded Newton: Newton step when it stays inside the
    // residual-sign bracket, bisection otherwise. The forward
    // evaluation has a float64 rounding floor (~1e-11 mV at the cold
    // end where the high-degree polynomial cancels), so once the
    // bracket is narrow the residual stops improving monotonically —
    // detect that stall and return the best-residual point seen.
    double tBest = t;
    double rBest = std::numeric_limits<double>::max();
    int stall = 0;
    for (int i = 0; i < 60; ++i) {
        double eT, sT;
        detail::tcEmfSeebeck(type, t, eT, sT);
        const double r = eT - e;
        const double ar = std::abs(r);
        if (ar < rBest) {
            rBest = ar;
            tBest = t;
            stall = 0;
        } else if (++stall >= 3 && hi - lo < 1e-2) {
            break;  // noise floor: residual bounces, bracket already tight
        }
        if (ar <= 1e-12) break;
        if (r > 0.0) {
            hi = t;
        } else {
            lo = t;
        }
        double tn = t - r / sT;
        if (!(tn > lo && tn < hi) || !(sT > 0.0)) {
            tn = 0.5 * (lo + hi);
        }
        if (std::abs(tn - t) <= 1e-13) {
            tBest = tn;
            break;
        }
        t = tn;
    }
    return tBest;
}

} // namespace tether::control::thermal
