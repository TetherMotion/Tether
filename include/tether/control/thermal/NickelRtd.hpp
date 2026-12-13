/**
 * @file NickelRtd.hpp
 * @brief Nickel RTD linearization — DIN 43760 / IEC 60751 nickel
 *        sensing resistor polynomials for Ni100 and Ni1000.
 *
 * @details
 * Forward (`nickelRtdResistanceOhm`) evaluates the normalized
 * nickel-resistance polynomial
 *
 *   R/R0 = 1 + A*T + B*T^2 + D*T^4 + F*T^6
 *
 * with A = 5.485e-3, B = 6.650e-6, D = 2.805e-11, F = -2.000e-17
 * (R0 = 100 Ω for Ni100, 1000 Ω for Ni1000), valid -60..250 °C.
 *
 * Inverse (`nickelRtdTemperatureC`) solves the sextic by Newton
 * iteration seeded from the linear approximation; the polynomial is
 * monotonic over the range and converges to ~1e-12 °C in a few
 * iterations. A fixed 16-iteration cap keeps the result deterministic
 * and free of convergence checks.
 *
 * Out-of-range inputs return quiet NaN — callers must check
 * `std::isnan` before using the result. All functions are `noexcept`,
 * allocation-free and deterministic, suitable for cyclic tasks.
 *
 * The `NickelRtdKind` enumerator values intentionally match the
 * `Type` selector used by the TetherPLC `Atc_TempCtrl` ST library
 * (`F_AtcRtdR`/`F_AtcRtdT`/`FB_AtcRtdIn`): Ni100=3, Ni1000=4.
 */

#pragma once

#include <cmath>
#include <limits>

namespace tether::control::thermal {

/**@brief Nickel RTD nominal resistance at 0 °C. */
enum class NickelRtdKind : int {
    Ni100 = 3, /**< 100 Ω at 0 °C */
    Ni1000 = 4, /**< 1000 Ω at 0 °C */
};

namespace detail {

/// DIN 43760 nickel sensing resistor coefficients (Ni 6180 ppm/°C).
inline constexpr double kNiA = 5.485e-3;
inline constexpr double kNiB = 6.650e-6;
inline constexpr double kNiD = 2.805e-11;
inline constexpr double kNiF = -2.000e-17;

inline constexpr int kNiNewtonIters = 16;

inline double niBad() noexcept {
    return std::numeric_limits<double>::quiet_NaN();
}

inline double niNominalOhms(NickelRtdKind kind) noexcept {
    switch (kind) {
    case NickelRtdKind::Ni100: return 100.0;
    case NickelRtdKind::Ni1000: return 1000.0;
    default: return niBad();
    }
}

} // namespace detail

/**
 * @brief Nominal resistance at 0 °C for a nickel RTD kind.
 * @return 100 or 1000 Ω; NaN for an invalid kind.
 */
inline double nickelRtdNominalOhms(NickelRtdKind kind) noexcept {
    return detail::niNominalOhms(kind);
}

/**
 * @brief Nickel RTD resistance in ohms for a temperature.
 * @param kind  NickelRtdKind selector (Ni100/Ni1000).
 * @param tempC Temperature, °C, -60..250.
 * @return Resistance in Ω, or NaN when out of range / invalid kind.
 */
inline double nickelRtdResistanceOhm(NickelRtdKind kind,
                                     double tempC) noexcept {
    double r0 = detail::niNominalOhms(kind);
    if (std::isnan(r0) || tempC < -60.0 || tempC > 250.0) {
        return detail::niBad();
    }
    double t2 = tempC * tempC;
    double t4 = t2 * t2;
    double t6 = t4 * t2;
    return r0 * (1.0 + detail::kNiA * tempC + detail::kNiB * t2 +
                 detail::kNiD * t4 + detail::kNiF * t6);
}

/**
 * @brief Nickel RTD temperature from measured resistance.
 * @param kind        NickelRtdKind selector.
 * @param resistanceOhm  Measured resistance in Ω.
 * @return Temperature in °C, or NaN when the resistance is outside
 *         the -60..250 °C range (or invalid kind / non-positive R).
 *
 * @details
 * Newton iteration on R0*(1 + A t + B t^2 + D t^4 + F t^6) = R,
 * seeded at the linear estimate (R/R0 - 1)/A; 16 fixed iterations.
 */
inline double nickelRtdTemperatureC(NickelRtdKind kind,
                                    double resistanceOhm) noexcept {
    double r0 = detail::niNominalOhms(kind);
    if (std::isnan(r0) || !(resistanceOhm > 0.0)) {
        return detail::niBad();
    }
    double rMin = nickelRtdResistanceOhm(kind, -60.0);
    double rMax = nickelRtdResistanceOhm(kind, 250.0);
    if (resistanceOhm < rMin || resistanceOhm > rMax) {
        return detail::niBad();
    }
    double t = (resistanceOhm / r0 - 1.0) / detail::kNiA;
    for (int i = 0; i < detail::kNiNewtonIters; ++i) {
        double t2 = t * t;
        double t3 = t2 * t;
        double t5 = t3 * t2;
        double f = r0 * (1.0 + detail::kNiA * t + detail::kNiB * t2 +
                         detail::kNiD * t2 * t2 + detail::kNiF * t2 * t2 * t2) -
                   resistanceOhm;
        double df = r0 * (detail::kNiA + 2.0 * detail::kNiB * t +
                          4.0 * detail::kNiD * t3 + 6.0 * detail::kNiF * t5);
        t -= f / df;
    }
    return t;
}

} // namespace tether::control::thermal
