/**
 * @file NtcThermistor.hpp
 * @brief NTC thermistor temperature conversion — Beta-parameter and
 *        Steinhart–Hart models.
 *
 * @details
 * Two standard models are provided:
 *
 * - `ntcTemperatureBeta` — the two-constant Beta model, requiring the
 *   thermistor resistance at 25 °C (`r25Ohm`) and the material Beta
 *   value. Exact when Beta is constant; adequate for most industrial
 *   NTCs over moderate spans.
 *
 *   1/T = 1/T25 + (1/Beta) * ln(R/R25),   T in Kelvin.
 *
 * - `ntcTemperatureSteinhartHart` — the three-constant
 *   Steinhart–Hart equation, fitted from three calibration points;
 *   accurate over wide ranges where Beta is not constant.
 *
 *   1/T = a + b*ln(R) + c*ln(R)^3,   T in Kelvin.
 *
 * Out-of-range inputs (non-positive resistance, non-positive Beta,
 * non-finite coefficients) return quiet NaN — callers must check
 * `std::isnan` before using the result. All functions are `noexcept`,
 * allocation-free and deterministic, suitable for cyclic tasks.
 *
 * The TetherPLC `Atc_TempCtrl` ST library mirrors both models as
 * `F_AtcNtcBetaT` and `F_AtcNtcSHT` (and `FB_AtcNtcIn`).
 */

#pragma once

#include <cmath>
#include <limits>

namespace tether::control::thermal {

namespace detail {

inline double ntcBad() noexcept {
    return std::numeric_limits<double>::quiet_NaN();
}

/// Absolute temperature of the 25 °C reference point, Kelvin.
inline constexpr double kNtcT25K = 298.15;

} // namespace detail

/**
 * @brief NTC temperature via the Beta-parameter model.
 * @param resistanceOhm  Measured thermistor resistance, Ω (> 0).
 * @param r25Ohm         Thermistor resistance at 25 °C, Ω (> 0).
 * @param beta           Beta value of the thermistor material (> 0),
 *                        e.g. 3435, 3950, 4400 for common NTCs.
 * @return Temperature in °C, or NaN on invalid inputs.
 */
inline double ntcTemperatureBeta(double resistanceOhm, double r25Ohm,
                                 double beta) noexcept {
    if (!(resistanceOhm > 0.0) || !(r25Ohm > 0.0) || !(beta > 0.0)) {
        return detail::ntcBad();
    }
    double invT = 1.0 / detail::kNtcT25K +
                  std::log(resistanceOhm / r25Ohm) / beta;
    if (!(invT > 0.0)) return detail::ntcBad();
    return 1.0 / invT - 273.15;
}

/**
 * @brief NTC temperature via the Steinhart–Hart equation.
 * @param resistanceOhm  Measured thermistor resistance, Ω (> 0).
 * @param a              Steinhart–Hart coefficient A.
 * @param b              Steinhart–Hart coefficient B.
 * @param c              Steinhart–Hart coefficient C.
 * @return Temperature in °C, or NaN on invalid inputs.
 *
 * @details
 * 1/T = a + b*ln(R) + c*ln(R)^3 with R in Ω and T in Kelvin.
 * Coefficients come from a three-point calibration of the actual
 * thermistor (e.g. at 0/25/85 °C).
 */
inline double ntcTemperatureSteinhartHart(double resistanceOhm, double a,
                                          double b, double c) noexcept {
    if (!(resistanceOhm > 0.0) || !std::isfinite(a) ||
        !std::isfinite(b) || !std::isfinite(c)) {
        return detail::ntcBad();
    }
    double lnr = std::log(resistanceOhm);
    double invT = a + b * lnr + c * lnr * lnr * lnr;
    if (!(invT > 0.0)) return detail::ntcBad();
    return 1.0 / invT - 273.15;
}

} // namespace tether::control::thermal
