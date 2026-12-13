/**
 * @file ThermocoupleExactTests.cpp
 * @brief Certification tests for the safeguarded-Newton high-precision
 *        inverse thermocouple conversion (thermocoupleTempExactC).
 *
 * @details
 * Sweeps every type over its full temperature range, forwards through
 * the ITS-90 reference polynomials and back through the Newton
 * inversion, in float64. The certified bound is ~1e-7 degC — the
 * observed worst case is ~4e-8 degC at the type-T cryogenic corner,
 * where the forward polynomial's own float64 rounding floor
 * (~1e-11 mV residual noise) is amplified by the smallest Seebeck
 * coefficient (~1.3e-3 mV/degC). That floor is irreducible without
 * changing the reference evaluation itself; it is still four orders
 * of magnitude inside the spline tier's float64 error.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "tether/control/thermal/ThermocoupleExact.hpp"

namespace {
using namespace tether::control::thermal;

struct TypeInfo {
    ThermocoupleType ty;
    const char* name;
    double tMin, tMax;
};

const TypeInfo kTypes[] = {
    {ThermocoupleType::B, "B",  42.14, 1820.0},
    {ThermocoupleType::E, "E", -270.0, 1000.0},
    {ThermocoupleType::J, "J", -210.0, 1200.0},
    {ThermocoupleType::K, "K", -270.0, 1372.0},
    {ThermocoupleType::N, "N", -270.0, 1300.0},
    {ThermocoupleType::R, "R",  -50.0, 1768.1},
    {ThermocoupleType::S, "S",  -50.0, 1768.1},
    {ThermocoupleType::T, "T", -270.0,  400.0},
};

TEST(ThermocoupleExact, RoundTripDouble) {
    constexpr int kSweep = 20001;
    constexpr double kTol = 1.5e-7;  // ~4x margin over measured worst
    for (const auto& info : kTypes) {
        double worst = 0.0;
        double worstAt = 0.0;
        int nanCount = 0;
        for (int i = 0; i < kSweep; ++i) {
            const double t =
                info.tMin + (info.tMax - info.tMin) * i / (kSweep - 1);
            const double e = thermocoupleEmfMv(info.ty, t);
            if (std::isnan(e)) continue;
            const double r = thermocoupleTempExactC(info.ty, e);
            if (std::isnan(r)) { ++nanCount; continue; }
            const double err = std::fabs(r - t);
            if (err > worst) { worst = err; worstAt = t; }
        }
        EXPECT_EQ(nanCount, 0) << "type " << info.name;
        EXPECT_LT(worst, kTol)
            << "type " << info.name << " worst " << worst
            << " degC at t=" << worstAt;
    }
}

TEST(ThermocoupleExact, ColdJunctionCompensation) {
    // measured emf = E(500) - E(25); CJ at 25 degC must recover 500
    const double eK500 = thermocoupleEmfMv(ThermocoupleType::K, 500.0);
    const double eK25 = thermocoupleEmfMv(ThermocoupleType::K, 25.0);
    const double r = thermocoupleTempExactC(
        ThermocoupleType::K, eK500 - eK25, 25.0);
    EXPECT_NEAR(r, 500.0, 1e-9);
}

TEST(ThermocoupleExact, OutOfRangeReturnsNan) {
    for (const auto& info : kTypes) {
        EXPECT_TRUE(std::isnan(
            thermocoupleTempExactC(info.ty, -1.0e6)));
        EXPECT_TRUE(std::isnan(
            thermocoupleTempExactC(info.ty, +1.0e6)));
    }
}

TEST(ThermocoupleExact, TypeBDipIsAmbiguous) {
    // E(0 C) = E(42.13 C) = 0 mV: two temperatures share the emf, so
    // the whole non-positive-emf region must return NaN
    EXPECT_TRUE(std::isnan(thermocoupleTempExactC(ThermocoupleType::B, 0.0)));
    EXPECT_TRUE(std::isnan(thermocoupleTempExactC(ThermocoupleType::B, -0.001)));
    EXPECT_TRUE(std::isnan(thermocoupleTempExactC(ThermocoupleType::B, -0.0025)));
    // just above the zero crossing the rising branch is unique again
    const double r = thermocoupleTempExactC(ThermocoupleType::B, 1.0e-9);
    EXPECT_FALSE(std::isnan(r));
    EXPECT_NEAR(r, 42.1321, 1e-3);
}

TEST(ThermocoupleExact, InvalidColdJunctionPropagates) {
    EXPECT_TRUE(std::isnan(thermocoupleTempExactC(
        ThermocoupleType::K, 4.0, 5000.0)));
}

TEST(ThermocoupleExact, ConsistentWithSplineTier) {
    // both approximate the same inverse; they must agree well inside
    // the spline's certified float64 bound (~3e-4 degC)
    constexpr int kSweep = 5001;
    for (const auto& info : kTypes) {
        double worst = 0.0;
        for (int i = 0; i < kSweep; ++i) {
            const double t =
                info.tMin + (info.tMax - info.tMin) * i / (kSweep - 1);
            const double e = thermocoupleEmfMv(info.ty, t);
            if (std::isnan(e)) continue;
            const double rExact = thermocoupleTempExactC(info.ty, e);
            const double rSpline = thermocoupleTempSplineC<double>(info.ty, e);
            if (std::isnan(rExact) || std::isnan(rSpline)) continue;
            worst = std::max(worst, std::fabs(rExact - rSpline));
        }
        EXPECT_LT(worst, 6e-4)
            << "type " << info.name << " exact-vs-spline worst " << worst;
    }
}

} // namespace
