/**
 * @file ReNURBSTestHelpers.hpp
 * @brief Shared test helpers for the ReNURBS test suite (ReNURBS §7.5).
 *
 * Consolidates the path/profile builders that were previously duplicated
 * across the profile_renurbs test translation units, plus the optional
 * real-G-code fixture loader.
 */
#pragma once

#include "tether/motion_planner/PathAdapter.hpp"
#include "tether/motion_planner/VelocityProfile.hpp"
#include "tether/motion_planner/SourceReference.hpp"
#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"

#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

namespace renurbs_test {

using MotionPlanner::KinematicLimits;
using MotionPlanner::PathAdapter;
using MotionPlanner::SampledVelocityProfile;
using MotionPlanner::SourceReference;
using MotionPlanner::VelocityProfilePoint;
using tether::motion::NurbsCurve;
using tether::motion::PiecewiseNurbsPath;
using tether::motion::RVec;

/// Strictly-increasing u in [0,1] with n points.
inline std::vector<double> linspace(std::size_t n) {
    std::vector<double> u(n);
    for (std::size_t i = 0; i < n; ++i)
        u[i] = static_cast<double>(i) / (n - 1);
    return u;
}

/// Single-segment linear 2D path of the given length along +X.
inline PathAdapter<2, double> makeLinearPath2D(double length) {
    auto line = NurbsCurve::fromLine(RVec{0.0, 0.0}, RVec{length, 0.0});
    PiecewiseNurbsPath path({line});
    return PathAdapter<2, double>(std::move(path), {SourceReference{}});
}

/// Two-segment 2D path: +X by len1, then +Y by len2 (a right-angle corner).
inline PathAdapter<2, double> makeTwoSegmentPath2D(double len1, double len2) {
    RVec a{0.0, 0.0};
    RVec b{len1, 0.0};
    RVec c{len1, len2};
    auto line1 = NurbsCurve::fromLine(a, b);
    auto line2 = NurbsCurve::fromLine(b, c);
    PiecewiseNurbsPath path({line1, line2});
    return PathAdapter<2, double>(std::move(path),
        {SourceReference{}, SourceReference{}});
}

/// nSegs collinear 2D segments of segLen each along +X.
inline PathAdapter<2, double> makeMultiSegmentPath(std::size_t nSegs,
                                                    double segLen) {
    std::vector<NurbsCurve> curves;
    std::vector<SourceReference> refs;
    RVec prev{0.0, 0.0};
    for (std::size_t i = 0; i < nSegs; ++i) {
        RVec next{prev[0] + segLen, 0.0};
        curves.push_back(NurbsCurve::fromLine(prev, next));
        refs.push_back(SourceReference{});
        prev = next;
    }
    PiecewiseNurbsPath path(std::move(curves));
    return PathAdapter<2, double>(std::move(path), std::move(refs));
}

/// Cosine-bell velocity profile with analytic acceleration.
inline SampledVelocityProfile makeSimpleProfile(double pathLength,
                                                double vMax,
                                                std::size_t n = 50) {
    SampledVelocityProfile profile;
    double ds = pathLength / (n - 1);
    double t = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = vMax;
        pt.accelerationLimit = 500.0;
        pt.velocity = vMax * (1.0 - std::cos(M_PI * s / pathLength)) / 2.0;
        pt.acceleration = vMax * M_PI / (2 * pathLength) *
                          std::sin(M_PI * s / pathLength);
        pt.jerk = 0;
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }
    return profile;
}

/// Trapezoidal profile (accel, cruise, decel); degenerates to a triangle
/// when the path is too short for a cruise phase.
inline SampledVelocityProfile makeTrapezoidalProfile(
    double pathLength, double vMax, double aMax, std::size_t n = 100) {
    SampledVelocityProfile profile;
    double ds = pathLength / (n - 1);
    double t = 0.0;
    double accelDist = (vMax * vMax) / (2.0 * aMax);
    double decelDist = accelDist;
    double cruiseDist = pathLength - 2 * accelDist;
    if (cruiseDist < 0) {
        accelDist = pathLength / 2;
        decelDist = pathLength / 2;
        cruiseDist = 0;
    }
    for (std::size_t i = 0; i < n; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = vMax;
        pt.accelerationLimit = aMax;
        if (s < accelDist) {
            pt.velocity = std::sqrt(2 * aMax * s);
            pt.acceleration = aMax;
            pt.jerk = 0;
        } else if (s < accelDist + cruiseDist) {
            pt.velocity = vMax;
            pt.acceleration = 0;
            pt.jerk = 0;
        } else {
            double sDecel = s - accelDist - cruiseDist;
            pt.velocity = std::sqrt(std::max(0.0, vMax * vMax - 2 * aMax * sDecel));
            pt.acceleration = -aMax;
            pt.jerk = 0;
        }
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }
    return profile;
}

/// S-curve-like profile: cosine-bell velocity with analytic a/j.
inline SampledVelocityProfile makeSCurveProfile(
    double pathLength, double vMax, double aMax, double jMax,
    std::size_t n = 100) {
    (void)jMax;
    SampledVelocityProfile profile;
    double ds = pathLength / (n - 1);
    double t = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        double s = i * ds;
        double u = s / pathLength;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = vMax;
        pt.accelerationLimit = aMax;
        pt.velocity = vMax * (1.0 - std::cos(M_PI * u)) / 2.0;
        pt.acceleration = vMax * M_PI * M_PI / (2 * pathLength) *
                          std::cos(M_PI * u);
        pt.jerk = -vMax * M_PI * M_PI * M_PI / (2 * pathLength * pathLength) *
                  std::sin(M_PI * u);
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }
    return profile;
}

/// Velocity ramps up, drops to exactly 0 over u∈[0.4,0.6], ramps back up.
inline SampledVelocityProfile makeProfileWithZeroVelocityMiddle(
    double pathLength, double vMax, std::size_t n = 100) {
    SampledVelocityProfile profile;
    double ds = pathLength / (n - 1);
    double t = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = vMax;
        pt.accelerationLimit = 500.0;
        double u = s / pathLength;
        if (u < 0.4) {
            pt.velocity = vMax * u / 0.4;
        } else if (u < 0.6) {
            pt.velocity = 0.0;
        } else {
            pt.velocity = vMax * (u - 0.6) / 0.4;
        }
        pt.acceleration = 0;
        pt.jerk = 0;
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
            else t += ds / 1e-6;
        }
        pt.time = t;
        profile.addPoint(pt);
    }
    return profile;
}

/// Bang-bang (accel then immediate decel) profile.
inline SampledVelocityProfile makeBangBangProfile(
    double pathLength, double vMax, double aMax, std::size_t n = 100) {
    SampledVelocityProfile profile;
    double ds = pathLength / (n - 1);
    double t = 0.0;
    double accelDist = pathLength / 2;
    for (std::size_t i = 0; i < n; ++i) {
        double s = i * ds;
        VelocityProfilePoint pt;
        pt.arcLength = s;
        pt.velocityLimit = vMax;
        pt.accelerationLimit = aMax;
        if (s < accelDist) {
            pt.velocity = std::sqrt(2 * aMax * s);
            pt.acceleration = aMax;
            pt.jerk = 0;
        } else {
            double sDecel = s - accelDist;
            pt.velocity = std::sqrt(std::max(0.0, vMax * vMax - 2 * aMax * sDecel));
            pt.acceleration = -aMax;
            pt.jerk = 0;
        }
        if (i > 0) {
            double prevV = profile.points().back().velocity;
            double avgV = (prevV + pt.velocity) / 2;
            if (avgV > 1e-12) t += ds / avgV;
        }
        pt.time = t;
        profile.addPoint(pt);
    }
    return profile;
}

/// Load the optional real-G-code fixture (plan §7.5).
///
/// The fixture is NOT stored in the repo. Set the environment variable
/// TETHER_RENURBS_GCODE to a .gcode file path to enable the fixture-backed
/// tests; when unset or unreadable this returns std::nullopt and callers
/// should GTEST_SKIP(). Same pattern as the kissen-punctperi fixture in
/// test_analytical_extrusion_gcode.cpp.
inline std::optional<std::string> loadGcodeFixture() {
    const char* path = std::getenv("TETHER_RENURBS_GCODE");
    if (!path || !*path) return std::nullopt;
    std::ifstream in(path);
    if (!in) return std::nullopt;
    std::ostringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

} // namespace renurbs_test
