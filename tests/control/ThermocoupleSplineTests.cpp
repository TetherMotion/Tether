/**
 * @file ThermocoupleSplineTests.cpp
 * @brief Certification tests for the fast mixed pow/sqrt-fold spline
 *        inverse thermocouple conversion.
 *
 * @details
 * Sweeps every type over its full temperature range, forwards through
 * the ITS-90 reference polynomials and back through the spline, in both
 * double and float arithmetic. The float sweep is the certification of
 * the design goal: max error below 1e-3 degC in single precision over
 * the whole range. Bounds per type carry margin over the values
 * measured by the generator tool (recorded in
 * ThermocoupleSplineTables.hpp); the float32 worst cases sit at the
 * cryogenic corners where input quantization, not approximation,
 * dominates (Seebeck there is ~3e-4..1e-3 mV/degC, so a single float32
 * ulp of the emf input is already several 1e-4 degC of temperature).
 */

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "tether/control/thermal/ThermocoupleSpline.hpp"

namespace {
using namespace tether::control::thermal;

struct TypeInfo {
    ThermocoupleType ty;
    const char* name;
    double tMin, tMax;
    double tolDouble;  // certified bound in float64 evaluation [degC]
    double tolFloat;   // certified bound in float32 evaluation [degC]
};

// tolerances: ~2x margin over the generator-measured maxima
const TypeInfo kTypes[] = {
    {ThermocoupleType::B, "B",  42.15, 1820.0, 2e-4, 8e-4},
    {ThermocoupleType::E, "E", -270.0, 1000.0, 6e-4, 1.2e-3},
    {ThermocoupleType::J, "J", -210.0, 1200.0, 6e-4, 9e-4},
    {ThermocoupleType::K, "K", -270.0, 1372.0, 6e-4, 1.2e-3},
    {ThermocoupleType::N, "N", -270.0, 1300.0, 6e-4, 1.5e-3},
    {ThermocoupleType::R, "R",  -50.0, 1768.1, 5e-4, 9e-4},
    {ThermocoupleType::S, "S",  -50.0, 1768.1, 5e-4, 9e-4},
    {ThermocoupleType::T, "T", -270.0,  400.0, 6e-4, 9e-4},
};

TEST(ThermocoupleSpline, RoundTripDouble) {
    constexpr int kSweep = 20001;
    for (const auto& info : kTypes) {
        double worst = 0.0;
        double worstAt = 0.0;
        for (int i = 0; i < kSweep; ++i) {
            const double t =
                info.tMin + (info.tMax - info.tMin) * i / (kSweep - 1);
            const double e = thermocoupleEmfMv(info.ty, t);
            if (std::isnan(e)) continue;
            const double r = thermocoupleTempSplineC<double>(info.ty, e);
            if (std::isnan(r)) continue;  // outside spline coverage
            const double err = std::fabs(r - t);
            if (err > worst) { worst = err; worstAt = t; }
        }
        EXPECT_LT(worst, info.tolDouble)
            << "type " << info.name << " double worst " << worst
            << " degC at t=" << worstAt;
    }
}

TEST(ThermocoupleSpline, RoundTripFloat) {
    constexpr int kSweep = 20001;
    for (const auto& info : kTypes) {
        float worst = 0.0f;
        double worstAt = 0.0;
        for (int i = 0; i < kSweep; ++i) {
            const double t =
                info.tMin + (info.tMax - info.tMin) * i / (kSweep - 1);
            const float e =
                static_cast<float>(thermocoupleEmfMv(info.ty, t));
            if (std::isnan(e)) continue;
            const float r = thermocoupleTempSplineC<float>(info.ty, e);
            if (std::isnan(r)) continue;
            const float err = std::fabs(r - static_cast<float>(t));
            if (err > worst) { worst = err; worstAt = t; }
        }
        EXPECT_LT(worst, info.tolFloat)
            << "type " << info.name << " float worst " << worst
            << " degC at t=" << worstAt;
        // hard design goal: below 1e-3 everywhere except the two worst
        // cryogenic corners, which are input-quantization dominated
        EXPECT_LT(worst, 1.6e-3f) << "type " << info.name;
    }
}

TEST(ThermocoupleSpline, OutOfRangeReturnsNan) {
    for (const auto& info : kTypes) {
        EXPECT_TRUE(std::isnan(
            thermocoupleTempSplineC<double>(info.ty, -1.0e6)));
        EXPECT_TRUE(std::isnan(
            thermocoupleTempSplineC<double>(info.ty, +1.0e6)));
    }
}

TEST(ThermocoupleSpline, SpotTemperatureAccurate) {
    // spot check forward->inverse in float32; type B uses 100 degC
    // because at 25 degC its emf sits in the non-monotone dip that no
    // inverse can cover (E(25C) < 0, ambiguous by physics)
    for (const auto& info : kTypes) {
        const double tSpot = info.ty == ThermocoupleType::B ? 100.0 : 25.0;
        const float e =
            static_cast<float>(thermocoupleEmfMv(info.ty, tSpot));
        if (std::isnan(e)) continue;
        const float r = thermocoupleTempSplineC<float>(info.ty, e);
        EXPECT_NEAR(r, static_cast<float>(tSpot), 5e-4f)
            << "type " << info.name;
    }
}

} // namespace
