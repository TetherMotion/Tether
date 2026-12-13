/**
 * @file SensorLinearization.hpp
 * @brief Umbrella header for resistance/temperature sensor
 *        linearization: thermocouples, platinum RTDs (PTx), nickel
 *        RTDs and NTC thermistors.
 *
 * @details
 * Includes the per-family headers:
 *
 * - `Thermocouple.hpp`      — ITS-90 TC reference functions, types
 *                             B,E,J,K,N,R,S,T (mV <-> °C, cold-junction
 *                             compensation).
 * - `PlatinumRtd.hpp`      — CVD + UliEngineering correction for
 *                             PT100/PT500/PT1000 (Ω <-> °C).
 * - `NickelRtd.hpp`        — DIN 43760 nickel polynomial for
 *                             Ni100/Ni1000 (Ω <-> °C).
 * - `NtcThermistor.hpp`    — Beta and Steinhart–Hart NTC models.
 *
 * This header additionally provides `RtdKind`, a unified RTD
 * selector matching the `Type` input of the TetherPLC
 * `Atc_TempCtrl` ST blocks (`F_AtcRtdR`/`F_AtcRtdT`/`FB_AtcRtdIn`):
 * Pt100=0, Pt500=1, Pt1000=2, Ni100=3, Ni1000=4 — and the
 * `rtdResistanceOhm`/`rtdTemperatureC` dispatchers over it.
 *
 * All conversions return quiet NaN on out-of-range input; check
 * `std::isnan` before use.
 */

#pragma once

#include "Thermocouple.hpp"
#include "PlatinumRtd.hpp"
#include "NickelRtd.hpp"
#include "NtcThermistor.hpp"

namespace tether::control::thermal {

/**@brief Unified RTD kind selector — mirrors the ST `Type` input. */
enum class RtdKind : int {
    Pt100 = 0, /**< 100 Ω platinum at 0 °C */
    Pt500 = 1, /**< 500 Ω platinum at 0 °C */
    Pt1000 = 2, /**< 1000 Ω platinum at 0 °C */
    Ni100 = 3, /**< 100 Ω nickel (DIN 43760 ND) at 0 °C */
    Ni1000 = 4, /**< 1000 Ω nickel (DIN 43760 ND) at 0 °C */
};

namespace detail {

inline double rtdBad() noexcept {
    return std::numeric_limits<double>::quiet_NaN();
}

} // namespace detail

/**
 * @brief Nominal resistance at 0 °C for any RTD kind.
 * @return 100/500/1000 Ω; NaN for an invalid kind.
 */
inline double rtdNominalOhms(RtdKind kind) noexcept {
    switch (kind) {
    case RtdKind::Pt100: return 100.0;
    case RtdKind::Pt500: return 500.0;
    case RtdKind::Pt1000: return 1000.0;
    case RtdKind::Ni100: return 100.0;
    case RtdKind::Ni1000: return 1000.0;
    default: return detail::rtdBad();
    }
}

/**
 * @brief RTD resistance in ohms for a temperature (any RTD kind).
 * @param kind  RtdKind selector.
 * @param tempC Temperature, °C. Valid range depends on the kind:
 *              Pt* -200..850, Ni* -60..250.
 * @return Resistance in Ω, or NaN when out of range / invalid kind.
 */
inline double rtdResistanceOhm(RtdKind kind, double tempC) noexcept {
    switch (kind) {
    case RtdKind::Pt100:
    case RtdKind::Pt500:
    case RtdKind::Pt1000:
        return platinumRtdResistanceOhm(
            static_cast<PlatinumRtdKind>(static_cast<int>(kind)), tempC);
    case RtdKind::Ni100:
    case RtdKind::Ni1000:
        return nickelRtdResistanceOhm(
            static_cast<NickelRtdKind>(static_cast<int>(kind)), tempC);
    default: return detail::rtdBad();
    }
}

/**
 * @brief RTD temperature from measured resistance (any RTD kind).
 * @param kind          RtdKind selector.
 * @param resistanceOhm Measured resistance in Ω.
 * @return Temperature in °C, or NaN when out of range / invalid.
 */
inline double rtdTemperatureC(RtdKind kind, double resistanceOhm) noexcept {
    switch (kind) {
    case RtdKind::Pt100:
    case RtdKind::Pt500:
    case RtdKind::Pt1000:
        return platinumRtdTemperatureC(
            static_cast<PlatinumRtdKind>(static_cast<int>(kind)),
            resistanceOhm);
    case RtdKind::Ni100:
    case RtdKind::Ni1000:
        return nickelRtdTemperatureC(
            static_cast<NickelRtdKind>(static_cast<int>(kind)),
            resistanceOhm);
    default: return detail::rtdBad();
    }
}

} // namespace tether::control::thermal
