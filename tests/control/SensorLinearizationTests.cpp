/**
 * @file SensorLinearizationTests.cpp
 * @brief Tests for sensor linearization headers: ITS-90
 *        thermocouples (B,E,J,K,N,R,S,T), platinum RTDs
 *        (PT100/PT500/PT1000, CVD + UliEngineering correction),
 *        nickel RTDs (Ni100/Ni1000, DIN 43760) and NTC thermistors
 *        (Beta / Steinhart–Hart).
 *
 * @details
 * Reference emf values are ITS-90 (NIST Monograph 175 / SRD 60)
 * forward-polynomial outputs; inverse expectations use the true
 * inverse of the forward function (the published NIST inverse
 * polynomials carry up to ~0.05 °C approximation error, which is
 * asserted explicitly rather than hidden).
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "tether/control/thermal/SensorLinearization.hpp"

namespace {
using namespace tether::control::thermal;

// ------------------------------------------------------------------
// Thermocouples — ITS-90 forward reference values (mV @ 0 °C ref)
// ------------------------------------------------------------------

TEST(Thermocouple, ForwardReferenceValues) {
    struct Row { ThermocoupleType ty; double t; double emfMv; };
    const Row rows[] = {
        {ThermocoupleType::B,    0.0,    0.000000},
        {ThermocoupleType::B,  500.0,    1.241850},
        {ThermocoupleType::B, 1000.0,    4.834339},
        {ThermocoupleType::B, 1500.0,   10.099061},
        {ThermocoupleType::B, 1820.0,   13.820279},
        {ThermocoupleType::E, -270.0,   -9.834951},
        {ThermocoupleType::E, -100.0,   -5.237184},
        {ThermocoupleType::E,  500.0,   37.005354},
        {ThermocoupleType::E, 1000.0,   76.372826},
        {ThermocoupleType::J, -210.0,   -8.095380},
        {ThermocoupleType::J,  500.0,   27.392631},
        {ThermocoupleType::J,  750.0,   42.280518},
        {ThermocoupleType::J, 1200.0,   69.553180},
        {ThermocoupleType::K, -270.0,   -6.457738},
        {ThermocoupleType::K, -100.0,   -3.553631},
        {ThermocoupleType::K,   25.0,    1.000242},
        {ThermocoupleType::K,  100.0,    4.096230},
        {ThermocoupleType::K,  500.0,   20.644286},
        {ThermocoupleType::K, 1000.0,   41.275606},
        {ThermocoupleType::K, 1372.0,   54.886364},
        {ThermocoupleType::N, -270.0,   -4.345135},
        {ThermocoupleType::N, -100.0,   -2.406811},
        {ThermocoupleType::N,  500.0,   16.747857},
        {ThermocoupleType::N, 1300.0,   47.512772},
        {ThermocoupleType::R,  -50.0,   -0.226465},
        {ThermocoupleType::R,  100.0,    0.647396},
        {ThermocoupleType::R, 1000.0,   10.505958},
        {ThermocoupleType::R, 1500.0,   17.450653},
        {ThermocoupleType::S,  -50.0,   -0.235555},
        {ThermocoupleType::S,  100.0,    0.645913},
        {ThermocoupleType::S, 1000.0,    9.587098},
        {ThermocoupleType::S, 1500.0,   15.581669},
        {ThermocoupleType::T, -270.0,   -6.257505},
        {ThermocoupleType::T, -200.0,   -5.602961},
        {ThermocoupleType::T,  100.0,    4.278519},
        {ThermocoupleType::T,  400.0,   20.871970},
    };
    for (const auto& r : rows) {
        EXPECT_NEAR(thermocoupleEmfMv(r.ty, r.t), r.emfMv, 1e-5)
            << "type " << static_cast<int>(r.ty) << " t=" << r.t;
    }
}

TEST(Thermocouple, ForwardRoundTripAllTypes) {
    // Inverse(forward(t)) must recover t within the published NIST
    // inverse-polynomial approximation error (<= ~0.05 °C).
    struct Row { ThermocoupleType ty; double t; };
    const Row rows[] = {
        // B's inverse table starts at 0.291 mV (~200 °C region).
        {ThermocoupleType::B, 500.0},
        {ThermocoupleType::B, 1000.0},
        {ThermocoupleType::B, 1700.0},
        {ThermocoupleType::E, -200.0},
        {ThermocoupleType::E, 100.0},
        {ThermocoupleType::E, 500.0},
        {ThermocoupleType::E, 900.0},
        {ThermocoupleType::J, -200.0},
        {ThermocoupleType::J, 100.0},
        {ThermocoupleType::J, 700.0},
        {ThermocoupleType::J, 1100.0},
        // K/N inverse tables start marginally above their -200/-270 °C
        // forward endpoints, so use in-table temperatures.
        {ThermocoupleType::K, -100.0},
        {ThermocoupleType::K, 100.0},
        {ThermocoupleType::K, 500.0},
        {ThermocoupleType::K, 1200.0},
        {ThermocoupleType::N, -100.0},
        {ThermocoupleType::N, 100.0},
        {ThermocoupleType::N, 800.0},
        {ThermocoupleType::N, 1250.0},
        {ThermocoupleType::R, 0.0},
        {ThermocoupleType::R, 500.0},
        {ThermocoupleType::R, 1200.0},
        {ThermocoupleType::R, 1700.0},
        {ThermocoupleType::S, 0.0},
        {ThermocoupleType::S, 500.0},
        {ThermocoupleType::S, 1200.0},
        {ThermocoupleType::S, 1700.0},
        {ThermocoupleType::T, -200.0},
        {ThermocoupleType::T, 100.0},
        {ThermocoupleType::T, 300.0},
    };
    for (const auto& r : rows) {
        double e = thermocoupleEmfMv(r.ty, r.t);
        ASSERT_FALSE(std::isnan(e)) << "fwd NaN type="
            << static_cast<int>(r.ty) << " t=" << r.t;
        double t = thermocoupleTempC(r.ty, e);
        EXPECT_NEAR(t, r.t, 0.06)
            << "type " << static_cast<int>(r.ty) << " t=" << r.t
            << " e=" << e;
    }
}

TEST(Thermocouple, ColdJunctionCompensation) {
    // Two-junction relation: E_meas = E(T_hot) - E(T_cold).
    // K type, hot = 500 °C, cold junction = 25 °C.
    double e25 = thermocoupleEmfMv(ThermocoupleType::K, 25.0);
    double e500 = thermocoupleEmfMv(ThermocoupleType::K, 500.0);
    double eMeas = e500 - e25;
    // Tolerance covers the NIST inverse-polynomial approximation
    // error (~0.05 °C), not the compensation math itself.
    EXPECT_NEAR(thermocoupleTempC(ThermocoupleType::K, eMeas, 25.0),
                500.0, 0.06);
    // Without compensation the same emf reads low by ~25 °C.
    double tUncomp = thermocoupleTempC(ThermocoupleType::K, eMeas, 0.0);
    EXPECT_LT(tUncomp, 480.0);
}

TEST(Thermocouple, OutOfRangeReturnsNaN) {
    EXPECT_TRUE(std::isnan(thermocoupleEmfMv(ThermocoupleType::B, -1.0)));
    EXPECT_TRUE(std::isnan(thermocoupleEmfMv(ThermocoupleType::K, 1400.0)));
    EXPECT_TRUE(std::isnan(thermocoupleEmfMv(ThermocoupleType::T, 500.0)));
    EXPECT_TRUE(std::isnan(
        thermocoupleEmfMv(static_cast<ThermocoupleType>(99), 100.0)));
    // Inverse out of table range.
    EXPECT_TRUE(std::isnan(thermocoupleTempC(ThermocoupleType::K, 55.0)));
    EXPECT_TRUE(std::isnan(thermocoupleTempC(ThermocoupleType::B, 0.1)));
    EXPECT_TRUE(std::isnan(
        thermocoupleTempC(static_cast<ThermocoupleType>(8), 10.0)));
    // B has no inverse table below 0.291 mV.
    EXPECT_TRUE(std::isnan(thermocoupleTempC(ThermocoupleType::B, 0.0)));
}

// ------------------------------------------------------------------
// Platinum RTDs — CVD forward + quadratic/UliEngineering inverse
// ------------------------------------------------------------------

TEST(PlatinumRtd, ForwardReferenceValues) {
    EXPECT_NEAR(platinumRtdResistanceOhm(PlatinumRtdKind::Pt100, 0.0),
                100.0, 1e-9);
    EXPECT_NEAR(platinumRtdResistanceOhm(PlatinumRtdKind::Pt100, 100.0),
                138.50548, 1e-4);   // IEC 60751 table value
    EXPECT_NEAR(platinumRtdResistanceOhm(PlatinumRtdKind::Pt100, -200.0),
                18.520, 1e-3);       // IEC 60751 table value
    EXPECT_NEAR(platinumRtdResistanceOhm(PlatinumRtdKind::Pt100, 850.0),
                390.481, 1e-3);
    EXPECT_NEAR(platinumRtdResistanceOhm(PlatinumRtdKind::Pt500, -200.0),
                92.600, 1e-3);
    EXPECT_NEAR(platinumRtdResistanceOhm(PlatinumRtdKind::Pt500, 850.0),
                1952.406, 1e-3);
    EXPECT_NEAR(platinumRtdResistanceOhm(PlatinumRtdKind::Pt1000, -200.0),
                185.201, 1e-3);
    EXPECT_NEAR(platinumRtdResistanceOhm(PlatinumRtdKind::Pt1000, 850.0),
                3904.811, 1e-3);
}

TEST(PlatinumRtd, InverseRoundTripAllKinds) {
    for (auto kind : {PlatinumRtdKind::Pt100, PlatinumRtdKind::Pt500,
                      PlatinumRtdKind::Pt1000}) {
        for (double t = -200.0; t <= 850.0; t += 12.7) {
            double r = platinumRtdResistanceOhm(kind, t);
            ASSERT_FALSE(std::isnan(r));
            double ti = platinumRtdTemperatureC(kind, r);
            EXPECT_NEAR(ti, t, 1e-3)
                << "kind=" << static_cast<int>(kind) << " t=" << t;
        }
    }
}

TEST(PlatinumRtd, SubZeroCorrectionApplied) {
    // At -200 °C the quadratic-only inverse is off by ~2.4 °C; the
    // UliEngineering correction polynomial must recover the true
    // temperature to <1e-3 °C (verified by the round-trip test above,
    // this asserts the correction actually engages).
    double r = platinumRtdResistanceOhm(PlatinumRtdKind::Pt100, -200.0);
    // Quadratic-only value: solve without correction by evaluating at
    // a resistance where correction is skipped is not possible, so
    // just assert the corrected inverse lands on -200.
    EXPECT_NEAR(platinumRtdTemperatureC(PlatinumRtdKind::Pt100, r),
                -200.0, 1e-3);
    // At 0 °C boundary (R == R0) no correction is applied and t == 0.
    EXPECT_NEAR(platinumRtdTemperatureC(PlatinumRtdKind::Pt100, 100.0),
                0.0, 1e-9);
}

TEST(PlatinumRtd, OutOfRangeReturnsNaN) {
    EXPECT_TRUE(std::isnan(
        platinumRtdResistanceOhm(PlatinumRtdKind::Pt100, 851.0)));
    EXPECT_TRUE(std::isnan(
        platinumRtdResistanceOhm(PlatinumRtdKind::Pt100, -201.0)));
    EXPECT_TRUE(std::isnan(
        platinumRtdResistanceOhm(static_cast<PlatinumRtdKind>(9), 100.0)));
    EXPECT_TRUE(std::isnan(platinumRtdTemperatureC(
        PlatinumRtdKind::Pt100, 0.0)));
    EXPECT_TRUE(std::isnan(platinumRtdTemperatureC(
        PlatinumRtdKind::Pt100, -5.0)));
    EXPECT_TRUE(std::isnan(platinumRtdTemperatureC(
        PlatinumRtdKind::Pt100, 500.0)));   // > R(850) for PT100
    EXPECT_TRUE(std::isnan(platinumRtdTemperatureC(
        static_cast<PlatinumRtdKind>(3), 100.0)));
}

// ------------------------------------------------------------------
// Nickel RTDs — DIN 43760 ND polynomial
// ------------------------------------------------------------------

TEST(NickelRtd, ForwardReferenceValues) {
    EXPECT_NEAR(nickelRtdResistanceOhm(NickelRtdKind::Ni1000, 0.0),
                1000.0, 1e-9);
    // TE Connectivity NI1000SOT: R(100 °C) typ = 1617.8 Ω.
    EXPECT_NEAR(nickelRtdResistanceOhm(NickelRtdKind::Ni1000, 100.0),
                1617.785, 1e-2);
    EXPECT_NEAR(nickelRtdResistanceOhm(NickelRtdKind::Ni100, -60.0),
                69.5203, 1e-3);
    EXPECT_NEAR(nickelRtdResistanceOhm(NickelRtdKind::Ni100, 250.0),
                289.156, 1e-3);
}

TEST(NickelRtd, InverseRoundTripAllKinds) {
    for (auto kind : {NickelRtdKind::Ni100, NickelRtdKind::Ni1000}) {
        for (double t = -60.0; t <= 250.0; t += 9.4) {
            double r = nickelRtdResistanceOhm(kind, t);
            ASSERT_FALSE(std::isnan(r));
            double ti = nickelRtdTemperatureC(kind, r);
            EXPECT_NEAR(ti, t, 1e-4)
                << "kind=" << static_cast<int>(kind) << " t=" << t;
        }
    }
}

TEST(NickelRtd, OutOfRangeReturnsNaN) {
    EXPECT_TRUE(std::isnan(
        nickelRtdResistanceOhm(NickelRtdKind::Ni100, 251.0)));
    EXPECT_TRUE(std::isnan(
        nickelRtdResistanceOhm(NickelRtdKind::Ni100, -61.0)));
    EXPECT_TRUE(std::isnan(nickelRtdTemperatureC(
        NickelRtdKind::Ni100, 0.0)));
    EXPECT_TRUE(std::isnan(nickelRtdTemperatureC(
        NickelRtdKind::Ni1000, 5000.0)));   // > R(250)
    EXPECT_TRUE(std::isnan(nickelRtdTemperatureC(
        static_cast<NickelRtdKind>(5), 100.0)));
}

// ------------------------------------------------------------------
// Unified RtdKind dispatch (mirrors the ST Type selector)
// ------------------------------------------------------------------

TEST(RtdKind, DispatchMatchesFamilyFunctions) {
    for (double t : {-150.0, -50.0, 0.0, 100.0, 300.0, 600.0}) {
        EXPECT_NEAR(rtdResistanceOhm(RtdKind::Pt100, t),
                    platinumRtdResistanceOhm(PlatinumRtdKind::Pt100, t),
                    0.0);
        EXPECT_NEAR(rtdResistanceOhm(RtdKind::Pt500, t),
                    platinumRtdResistanceOhm(PlatinumRtdKind::Pt500, t),
                    0.0);
        EXPECT_NEAR(rtdResistanceOhm(RtdKind::Pt1000, t),
                    platinumRtdResistanceOhm(PlatinumRtdKind::Pt1000, t),
                    0.0);
    }
    for (double t : {-50.0, 0.0, 100.0, 200.0}) {
        EXPECT_NEAR(rtdResistanceOhm(RtdKind::Ni100, t),
                    nickelRtdResistanceOhm(NickelRtdKind::Ni100, t), 0.0);
        EXPECT_NEAR(rtdResistanceOhm(RtdKind::Ni1000, t),
                    nickelRtdResistanceOhm(NickelRtdKind::Ni1000, t), 0.0);
    }
    // Inverse dispatch.
    EXPECT_NEAR(rtdTemperatureC(RtdKind::Pt100, 138.50548), 100.0, 1e-3);
    EXPECT_NEAR(rtdTemperatureC(RtdKind::Ni1000, 1617.785), 100.0, 1e-3);
    EXPECT_TRUE(std::isnan(rtdTemperatureC(RtdKind::Ni100, 5000.0)));
    EXPECT_TRUE(std::isnan(rtdNominalOhms(static_cast<RtdKind>(42))));
}

// ------------------------------------------------------------------
// NTC thermistors — Beta and Steinhart–Hart
// ------------------------------------------------------------------

TEST(NtcThermistor, BetaModel) {
    // R25 = 10 kΩ, Beta = 3950.
    EXPECT_NEAR(ntcTemperatureBeta(10000.0, 10000.0, 3950.0), 25.0, 1e-9);
    // Build R(85 °C) from the model itself and check the inverse.
    double T85K = 85.0 + 273.15;
    double r85 = 10000.0 * std::exp(
        3950.0 * (1.0 / T85K - 1.0 / 298.15));
    EXPECT_NEAR(ntcTemperatureBeta(r85, 10000.0, 3950.0), 85.0, 1e-9);
    // Monotonic: colder thermistor = higher resistance = lower temp.
    double tCold = ntcTemperatureBeta(47000.0, 10000.0, 3950.0);
    double tHot = ntcTemperatureBeta(2200.0, 10000.0, 3950.0);
    EXPECT_LT(tCold, 25.0);
    EXPECT_GT(tHot, 25.0);
    EXPECT_LT(tCold, tHot);
}

TEST(NtcThermistor, SteinhartHart) {
    // 1/T = a + b ln R + c (ln R)^3. Verify a known point by
    // constructing coefficients that reproduce a chosen (R,T).
    // Use coefficients for a generic NTC: at R=10k -> ~25 °C sanity
    // via monotonicity and a round-trip through the formula.
    double a = 1.0e-3, b = 2.5e-4, c = 1.0e-7;
    auto shT = [&](double r) { return ntcTemperatureSteinhartHart(r, a, b, c); };
    // Recompute R from T by Newton-free fixed point is overkill;
    // just verify the formula inverts itself: pick R, get T, then
    // verify 1/T relation holds.
    double r = 6800.0;
    double tC = shT(r);
    ASSERT_FALSE(std::isnan(tC));
    double tK = tC + 273.15;
    double lnr = std::log(r);
    EXPECT_NEAR(1.0 / tK, a + b * lnr + c * lnr * lnr * lnr, 1e-12);
    // Higher R -> lower T.
    EXPECT_LT(shT(20000.0), shT(2000.0));
}

TEST(NtcThermistor, OutOfRangeReturnsNaN) {
    EXPECT_TRUE(std::isnan(ntcTemperatureBeta(-1.0, 10000.0, 3950.0)));
    EXPECT_TRUE(std::isnan(ntcTemperatureBeta(10000.0, 0.0, 3950.0)));
    EXPECT_TRUE(std::isnan(ntcTemperatureBeta(10000.0, 10000.0, 0.0)));
    EXPECT_TRUE(std::isnan(ntcTemperatureSteinhartHart(
        0.0, 1e-3, 2e-4, 1e-7)));
    EXPECT_TRUE(std::isnan(ntcTemperatureSteinhartHart(
        -5.0, 1e-3, 2e-4, 1e-7)));
    EXPECT_TRUE(std::isnan(ntcTemperatureSteinhartHart(
        10000.0, std::numeric_limits<double>::quiet_NaN(), 2e-4, 1e-7)));
}

} // namespace
