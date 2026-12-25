/**
 * @file PlatinumRtd.hpp
 * @brief Platinum RTD (PTx) linearization — IEC 60751 / ITS-90
 *        Callendar–Van Dusen forward and inverse for PT100, PT500
 *        and PT1000.
 *
 * @details
 * Forward (`platinumRtdResistanceOhm`) evaluates the ITS-90
 * Callendar–Van Dusen equation
 *
 *   R(t) = R0 * (1 + A*t + B*t^2 + C*(t-100)*t^3)     t < 0 °C
 *   R(t) = R0 * (1 + A*t + B*t^2)                    t >= 0 °C
 *
 * with A = 3.9083e-3, B = -5.7750e-7, C = -4.1830e-12 (valid
 * -200..850 °C for all three nominal resistances).
 *
 * Inverse (`platinumRtdTemperatureC`) follows the approach described
 * in "Accurate Calculation of PT100/PT1000 Temperature from
 * Resistance" (UliEngineering): solve the quadratic CVD (the C term
 * is zero for t >= 0, making it exact there), then add a
 * precomputed 5th-degree correction polynomial in resistance for the
 * sub-zero C-term error. Peak residual over -200..850 °C is below
 * 6e-5 °C.
 *
 * Out-of-range inputs return quiet NaN — callers must check
 * `std::isnan` before using the result. All functions are `noexcept`,
 * allocation-free and deterministic, suitable for cyclic tasks.
 *
 * The `PlatinumRtdKind` enumerator values intentionally match the
 * `Type` selector used by the TetherPLC `Atc_TempCtrl` ST library
 * (`F_AtcRtdR`/`F_AtcRtdT`/`FB_AtcRtdIn`): PT100=0, PT500=1, PT1000=2.
 */

#pragma once

#include <cmath>
#include <limits>

namespace tether::control::thermal {

/**@brief Platinum RTD nominal resistance at 0 °C. */
enum class PlatinumRtdKind : int {
    Pt100 = 0, /**< 100 Ω at 0 °C */
    Pt500 = 1, /**< 500 Ω at 0 °C */
    Pt1000 = 2, /**< 1000 Ω at 0 °C */
};

namespace detail {

/// ITS-90 Callendar–Van Dusen coefficients (IEC 60751).
inline constexpr double kPtA = 3.9083e-3;
inline constexpr double kPtB = -5.7750e-7;
inline constexpr double kPtC = -4.1830e-12;

/// UliEngineering-style sub-zero correction polynomials, ascending
/// coefficient order in resistance [Ω]. Fitted against the exact CVD
/// inverse over -200..0 °C; applied only when R < R0.
inline constexpr double kPtCorrPt100[] = {
    4.84112370e+00, -1.61875985e-01, 1.80282972e-03,
    -5.34227299e-06, -2.85842067e-08, 1.51892983e-10,
};
inline constexpr double kPtCorrPt500[] = {
    4.84112370e+00, -3.23751969e-02, 7.21131888e-05,
    -4.27381839e-08, -4.57347308e-11, 4.86057546e-14,
};
inline constexpr double kPtCorrPt1000[] = {
    4.84112370e+00, -1.61875985e-02, 1.80282972e-05,
    -5.34227299e-09, -2.85842067e-12, 1.51892983e-15,
};

inline double ptBad() noexcept {
    return std::numeric_limits<double>::quiet_NaN();
}

inline double ptPoly6(const double* c, double r) noexcept {
    double v = c[5];
    for (int i = 4; i >= 0; --i) v = v * r + c[i];
    return v;
}

} // namespace detail

/**
 * @brief Nominal resistance at 0 °C for a platinum RTD kind.
 * @return 100, 500 or 1000 Ω; NaN for an invalid kind.
 */
inline double platinumRtdNominalOhms(PlatinumRtdKind kind) noexcept {
    switch (kind) {
    case PlatinumRtdKind::Pt100: return 100.0;
    case PlatinumRtdKind::Pt500: return 500.0;
    case PlatinumRtdKind::Pt1000: return 1000.0;
    default: return detail::ptBad();
    }
}

/**
 * @brief Platinum RTD resistance in ohms for a temperature.
 * @param kind  PlatinumRtdKind selector (PT100/PT500/PT1000).
 * @param tempC Temperature, °C, -200..850.
 * @return Resistance in Ω, or NaN when out of range / invalid kind.
 */
inline double platinumRtdResistanceOhm(PlatinumRtdKind kind,
                                       double tempC) noexcept {
    double r0 = platinumRtdNominalOhms(kind);
    if (std::isnan(r0) || tempC < -200.0 || tempC > 850.0) {
        return detail::ptBad();
    }
    double cvd = tempC < 0.0
                     ? detail::kPtC * (tempC - 100.0) * tempC * tempC * tempC
                     : 0.0;
    return r0 * (1.0 + detail::kPtA * tempC + detail::kPtB * tempC * tempC +
                 cvd);
}

/**
 * @brief Platinum RTD temperature from measured resistance.
 * @param kind        PlatinumRtdKind selector.
 * @param resistanceOhm  Measured resistance in Ω.
 * @return Temperature in °C, or NaN when the resistance is outside
 *         the -200..850 °C range (or invalid kind / non-positive R).
 *
 * @details
 * Solves the quadratic Callendar–Van Dusen (exact for t >= 0) and,
 * for R < R0, adds the precomputed 5th-degree correction polynomial
 * for the sub-zero C-term error (UliEngineering approach).
 */
inline double platinumRtdTemperatureC(PlatinumRtdKind kind,
                                      double resistanceOhm) noexcept {
    double r0 = platinumRtdNominalOhms(kind);
    if (std::isnan(r0) || !(resistanceOhm > 0.0)) {
        return detail::ptBad();
    }
    const double* corr;
    switch (kind) {
    case PlatinumRtdKind::Pt100: corr = detail::kPtCorrPt100; break;
    case PlatinumRtdKind::Pt500: corr = detail::kPtCorrPt500; break;
    case PlatinumRtdKind::Pt1000: corr = detail::kPtCorrPt1000; break;
    default: return detail::ptBad();
    }
    // Valid range in resistance: [R(-200), R(850)] from forward CVD.
    double rMin = platinumRtdResistanceOhm(kind, -200.0);
    double rMax = platinumRtdResistanceOhm(kind, 850.0);
    if (resistanceOhm < rMin || resistanceOhm > rMax) {
        return detail::ptBad();
    }
    // Quadratic solution of R0*(1 + A t + B t^2) = R:
    //   2*R0*B*t^2 ... -> t = (-R0*A + sqrt(disc)) / (2*R0*B)
    double disc = r0 * r0 * detail::kPtA * detail::kPtA -
                  4.0 * r0 * detail::kPtB * (r0 - resistanceOhm);
    if (disc < 0.0) return detail::ptBad();
    double t = (-r0 * detail::kPtA + std::sqrt(disc)) /
               (2.0 * r0 * detail::kPtB);
    if (resistanceOhm < r0) {
        t += detail::ptPoly6(corr, resistanceOhm);
    }
    return t;
}

} // namespace tether::control::thermal
