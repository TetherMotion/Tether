/**
 * @file test_CornerVelocityPlantAudit.cpp
 * @brief Validate the PathAdapter corner-velocity model against
 *        curvature-limited simulated axis plants (issue #48, epic #43).
 *
 * computeCornerVelocities() stamps v_corner = sqrt(a_max·delta/sin(θ/2))
 * at each tangent-discontinuous junction, where θ must be measured from
 * ENDPOINT tangents. AGENTS.md documents the regression this guards: a
 * 90° rapid→arc seam whose midpoint tangent looks collinear produced an
 * infinite stamp and ~38 mm/s was carried through the corner.
 *
 * This suite goes beyond stamp-value unit tests: it plans the trajectory
 * (Pareto WSS), tracks X/Y through simulated axis plants, and audits the
 * REALIZED Cartesian speed at each junction against the stamp, plus the
 * realized centripetal acceleration v²·κ on curved pieces against the
 * physical a_max the model was designed around.
 */

#include <gtest/gtest.h>

#include "PlannerAxisSimHarness.hpp"

#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using namespace MotionPlanner;
using namespace PlannerSim;
namespace mpa = MotionPlanner::analytical;
namespace Sim = Simulation;

namespace {

// ============================================================================
// Scenario paths
// ============================================================================

// 90° line->arc seam, arc sweep 170° (the documented midpoint-tangent
// failure mode): the incoming move travels -X; the arc's entry tangent
// is -Y (a true 90 deg corner) while its midpoint tangent is ~parallel
// to -X. A midpoint-tangent implementation measures ~5 deg and stamps
// ~4x too fast; the endpoint implementation must stamp ~11.9 mm/s.
//
//   J=(20,0): line arrives heading -X, G2 arc leaves heading -Y,
//   center (0,0) r=20, sweep -170 deg -> end (-19.696,-3.473).
std::string rapidToArcSeamGcode() {
    std::ostringstream os;
    os << "G21\nG90\n";
    os << "G0 X60 Y0 F6000\n";
    os << "G1 X20 Y0 F6000\n";              // arrive at J heading -X
    os << "G2 X-19.696 Y-3.473 I-20 J0 F6000\n";  // CW 170 deg arc
    os << "G1 X-19.696 Y20 F6000\n";        // ~collinear with arc exit
    return os.str();
}

// Arc->arc tangent discontinuity: arc1 exits (0,-20) heading +X on
// center (0,0); arc2 enters the same point heading +Y on center (20,-20)
// -> true 90 deg junction between two curved pieces.
std::string arcToArcCornerGcode() {
    std::ostringstream os;
    os << "G21\nG90\n";
    os << "G0 X-20 Y0 F6000\n";
    os << "G3 X0 Y-20 I20 J0 F6000\n";      // CCW 90 deg, exit tangent +X
    os << "G2 X20 Y0 I20 J0 F6000\n";       // CW 90 deg, entry tangent +Y
    os << "G1 X40 Y0 F6000\n";              // collinear with arc2 exit +X
    return os.str();
}

// Plain 90 deg polyline corner (baseline).
std::string lineToLineCornerGcode() {
    std::ostringstream os;
    os << "G21\nG90\n";
    os << "G0 X0 Y0 F6000\n";
    os << "G1 X40 Y0 F6000\n";
    os << "G1 X40 Y40 F6000\n";
    os << "G1 X0 Y40 F6000\n";
    return os.str();
}

// ============================================================================
// Audit helpers
// ============================================================================

struct CornerSample {
    size_t junction = 0;
    double sJunction = 0.0;
    double stamp = 0.0;          // cornerVelocities()[junction]
    double tJunction = 0.0;      // time WSS arc length crosses sJunction
    double planSpeed = 0.0;      // WSS pathVelocity at tJunction
    double realSpeed = 0.0;      // realized Cartesian speed at tJunction
    double realSpeedMax = 0.0;   // max realized speed in +/-30 ms window
    double midStamp = 0.0;       // stamp a midpoint-tangent impl would give
};

/**Find the time at which the WSS arc-length coordinate crosses s. */
double timeAtArcLength(const mpa::WeightedSwitchingStructure<3, double>& wss,
                       double s) {
    const double T = wss.totalTime();
    const int n = 8000;
    double prevS = wss.arcLength(0.0);
    for (int i = 1; i <= n; ++i) {
        const double t = T * i / n;
        const double cur = wss.arcLength(t);
        if (cur >= s) {
            // linear interpolation within the sample interval
            const double t0 = T * (i - 1) / n;
            if (cur > prevS)
                return t0 + (t - t0) * (s - prevS) / (cur - prevS);
            return t;
        }
        prevS = cur;
    }
    return T;
}

/**Midpoint-tangent corner stamp for junction `j` (the documented bug:
 *  tangents sampled at each piece's parameter midpoint instead of the
 *  junction endpoint).*/
double midpointStamp(const MotionPlanner::PathAdapter<3, double>& path,
                     size_t j, double junctionDeviation,
                     double maxCentripetalAccel) {
    const auto& pieces = path.inner();
    if (j == 0 || j >= pieces.numPieces())
        return std::numeric_limits<double>::infinity();
    auto tangentMid = [&](std::size_t idx) {
        const auto& p = pieces.piece(idx);
        try {
            tether::motion::RVec t =
                p.derivative(0.5 * (p.knotMin() + p.knotMax()), 1);
            return t.norm() > 1e-12 ? t.normalized() : t;
        } catch (...) {
            return tether::motion::RVec::zero(p.dim());
        }
    };
    const auto tA = tangentMid(j - 1);
    const auto tB = tangentMid(j);
    const double dot = std::clamp(tA.dot(tB), -1.0, 1.0);
    const double sinHalf = std::sqrt(std::max(0.0, (1.0 - dot) / 2.0));
    if (sinHalf < 1e-12) return std::numeric_limits<double>::infinity();
    return std::sqrt(maxCentripetalAccel * junctionDeviation / sinHalf);
}

/**Indices of interior junctions carrying a finite corner stamp. */
std::vector<size_t> finiteStampJunctions(
    const MotionPlanner::PathAdapter<3, double>& path) {
    std::vector<size_t> out;
    const auto& stamps = path.cornerVelocities();
    const size_t N = path.numSegments();
    for (size_t j = 1; j < N && j < stamps.size(); ++j)
        if (std::isfinite(stamps[j])) out.push_back(j);
    return out;
}

struct CornerAuditResult {
    std::vector<CornerSample> samples;
    double maxRealCentripetal = 0.0;   // max v_real^2 * kappa over curved pieces
    double maxKappaSeen = 0.0;
    std::vector<std::string> violations;
};

/**Audit realized motion at junctions and on curved pieces. */
CornerAuditResult auditCorners(
    const PlannedRun& run,
    const AxisSimResult& simX, const AxisSimResult& simY,
    double aCMax, double junctionDeviation) {
    CornerAuditResult out;
    const auto& wss = *run.wss;
    const auto& path = run.path;
    const size_t N = path.numSegments();
    const auto& stamps = path.cornerVelocities();
    if (stamps.empty()) { out.violations.push_back("no corner stamps"); return out; }

    const auto& recX = simX.record;
    const auto& recY = simY.record;
    const size_t n = std::min(recX.times.size(), recY.times.size());

    // Realized Cartesian speed at each sample.
    auto realSpeedAt = [&](size_t k) {
        const double vx = recX.states[k][1];
        const double vy = recY.states[k][1];
        return std::hypot(vx, vy);
    };

    // Nearest record index for time t.
    auto nearestIdx = [&](double t) {
        // records are uniformly sampled at cfg.dt = 1 ms
        const double dt = recX.times.size() > 1
                              ? recX.times[1] - recX.times[0] : 0.001;
        long idx = std::lround(t / dt);
        return static_cast<size_t>(std::clamp<long>(idx, 0, (long)n - 1));
    };

    // --- Junction audit ---
    for (size_t j = 1; j < N; ++j) {
        const double stamp = stamps[j];
        if (!std::isfinite(stamp)) continue;  // collinear junction
        CornerSample cs;
        cs.junction = j;
        cs.sJunction = path.segments()[j].cumulativeArcLength;
        cs.stamp = stamp;
        cs.tJunction = timeAtArcLength(wss, cs.sJunction);
        cs.planSpeed = std::abs(wss.pathVelocity(cs.tJunction));
        cs.midStamp = midpointStamp(path, j, junctionDeviation, aCMax);

        const size_t k0 = nearestIdx(cs.tJunction);
        // +/-30 ms window around the junction.
        const double win = 0.030;
        const size_t kLo = nearestIdx(std::max(0.0, cs.tJunction - win));
        const size_t kHi = nearestIdx(std::min(wss.totalTime(), cs.tJunction + win));
        for (size_t k = kLo; k <= kHi && k < n; ++k)
            cs.realSpeedMax = std::max(cs.realSpeedMax, realSpeedAt(k));
        cs.realSpeed = realSpeedAt(k0);
        out.samples.push_back(cs);
    }

    // --- Curvature audit: realized centripetal accel v_real^2 * kappa(s)
    // swept over the whole trajectory (kappa from the WSS path evaluation,
    // zero on polyline pieces). ---
    const int nT = 2000;
    for (int i = 0; i <= nT; ++i) {
        const double t = wss.totalTime() * i / nT;
        const double kappa = std::abs(wss.curvature(t));
        out.maxKappaSeen = std::max(out.maxKappaSeen, kappa);
        if (kappa <= 1e-9) continue;
        const size_t k = nearestIdx(t);
        if (k >= n) break;
        const double ac = realSpeedAt(k) * realSpeedAt(k) * kappa;
        out.maxRealCentripetal = std::max(out.maxRealCentripetal, ac);
    }
    return out;
}

// ============================================================================
// Tests
// ============================================================================

TEST(CornerVelocityPlantAudit, RapidToArcSeamStampAndRealizedSpeed) {
    const auto L = printerLimits();
    const double aC = L.path.maxCentripetalAcceleration;  // 2000 mm/s^2
    const double delta = 0.05;                            // mm junction dev.
    auto run = runGcode(rapidToArcSeamGcode(), L, 100.0, delta);
    ASSERT_TRUE(run.ok) << "pipeline failed: " << run.failedAt;

    // --- Stamp-level checks (endpoint vs midpoint tangent) ---
    // Pieces: rapid, feed line, arc, line. Junctions: a 180 deg rapid->line
    // reversal (stamp 10), the 90 deg line->arc seam (stamp ~11.89), and a
    // shallow arc->line kink. Select the seam by proximity to the analytic
    // 90 deg stamp.
    const auto& stamps = run.path.cornerVelocities();
    const auto fj = finiteStampJunctions(run.path);
    ASSERT_FALSE(fj.empty()) << "no finite corner stamps";
    const double expected =
        std::sqrt(aC * delta / std::sqrt(0.5));  // sin(45 deg) for 90 deg corner
    size_t cornerJ = fj.front();
    double bestErr = std::abs(stamps[cornerJ] - expected);
    for (size_t j : fj) {
        const double err = std::abs(stamps[j] - expected);
        if (err < bestErr) { bestErr = err; cornerJ = j; }
    }
    EXPECT_LT(bestErr, expected * 0.05)
        << "no junction carries the analytic 90 deg corner stamp";

    // Teeth: the midpoint-tangent variant must disagree strongly —
    // otherwise this test cannot catch a regression to midpoint tangents.
    {
        auto mid = midpointStamp(run.path, cornerJ, delta, aC);
        ASSERT_TRUE(std::isfinite(mid));
        EXPECT_GT(mid / stamps[cornerJ], 2.0)
            << "midpoint-tangent stamp not sufficiently different; "
               "test would not catch the documented regression";
    }

    // --- Plant-level audit ---
    std::vector<Sim::SensorConfig> sensors(2);
    auto simX = simulateAxis(*run.wss, 0, kKp, kKd, 1.0, sensors,
                             L.axis.maxAcceleration[0], L.axis.maxJerk[0]);
    auto simY = simulateAxis(*run.wss, 1, kKp, kKd, 1.0, sensors,
                             L.axis.maxAcceleration[1], L.axis.maxJerk[1]);
    auto audit = auditCorners(run, simX, simY, aC, delta);
    ASSERT_FALSE(audit.samples.empty());

    for (const auto& cs : audit.samples) {
        std::cout << "junction " << cs.junction << " s=" << cs.sJunction
                  << " stamp=" << cs.stamp << " planV=" << cs.planSpeed
                  << " realV=" << cs.realSpeed
                  << " realVmax=" << cs.realSpeedMax
                  << " midStamp=" << cs.midStamp << "\n";
        // Planner must respect its own stamp.
        EXPECT_LE(cs.planSpeed, cs.stamp * 1.02 + 0.5)
            << "planned speed exceeds corner stamp";
        // Realized speed through the junction must stay near the stamp —
        // a midpoint-tangent regression (stamp ~4x) would blow this bound.
        EXPECT_LE(cs.realSpeedMax, cs.stamp * 1.6 + 3.0)
            << "realized corner speed exceeds stamp bound";
    }
    // Curvature bound on the 170 deg arc (kappa = 1/20).
    EXPECT_GT(audit.maxKappaSeen, 0.04);
    EXPECT_LE(audit.maxRealCentripetal, aC * 1.3)
        << "realized centripetal accel " << audit.maxRealCentripetal
        << " exceeds a_c max " << aC;
    for (const auto& v : audit.violations)
        ADD_FAILURE() << "audit violation: " << v;
}

TEST(CornerVelocityPlantAudit, ArcToArcCornerRespectsStamp) {
    const auto L = printerLimits();
    const double aC = L.path.maxCentripetalAcceleration;
    const double delta = 0.05;
    auto run = runGcode(arcToArcCornerGcode(), L, 100.0, delta);
    ASSERT_TRUE(run.ok) << "pipeline failed: " << run.failedAt;

    const auto& stamps = run.path.cornerVelocities();
    const auto fj = finiteStampJunctions(run.path);
    ASSERT_FALSE(fj.empty());
    const double expected =
        std::sqrt(aC * delta / std::sqrt(0.5));
    // The arc->arc 90 deg corner is the junction nearest the analytic stamp.
    size_t cornerJ = fj.front();
    double bestErr = std::abs(stamps[cornerJ] - expected);
    for (size_t j : fj) {
        const double err = std::abs(stamps[j] - expected);
        if (err < bestErr) { bestErr = err; cornerJ = j; }
    }
    EXPECT_LT(bestErr, expected * 0.05);

    std::vector<Sim::SensorConfig> sensors(2);
    auto simX = simulateAxis(*run.wss, 0, kKp, kKd, 1.0, sensors,
                             L.axis.maxAcceleration[0], L.axis.maxJerk[0]);
    auto simY = simulateAxis(*run.wss, 1, kKp, kKd, 1.0, sensors,
                             L.axis.maxAcceleration[1], L.axis.maxJerk[1]);
    auto audit = auditCorners(run, simX, simY, aC, delta);
    ASSERT_FALSE(audit.samples.empty());
    for (const auto& cs : audit.samples) {
        std::cout << "[arc-arc] junction " << cs.junction
                  << " stamp=" << cs.stamp << " planV=" << cs.planSpeed
                  << " realVmax=" << cs.realSpeedMax << "\n";
        EXPECT_LE(cs.planSpeed, cs.stamp * 1.02 + 0.5);
        EXPECT_LE(cs.realSpeedMax, cs.stamp * 1.6 + 3.0);
    }
    EXPECT_LE(audit.maxRealCentripetal, aC * 1.3);
}

TEST(CornerVelocityPlantAudit, LineToLineCornerBaseline) {
    const auto L = printerLimits();
    const double aC = L.path.maxCentripetalAcceleration;
    const double delta = 0.05;
    auto run = runGcode(lineToLineCornerGcode(), L, 100.0, delta);
    ASSERT_TRUE(run.ok) << "pipeline failed: " << run.failedAt;

    const auto& stamps = run.path.cornerVelocities();
    // Two 90 deg polyline corners -> both stamps finite and equal.
    int finite = 0;
    for (size_t j = 1; j + 1 < stamps.size(); ++j)
        if (std::isfinite(stamps[j])) ++finite;
    EXPECT_EQ(finite, 2);
    for (size_t j = 1; j + 1 < stamps.size(); ++j) {
        if (!std::isfinite(stamps[j])) continue;
        const double expected =
            std::sqrt(aC * delta / std::sqrt(0.5));
        EXPECT_NEAR(stamps[j], expected, expected * 0.05);
    }

    std::vector<Sim::SensorConfig> sensors(2);
    auto simX = simulateAxis(*run.wss, 0, kKp, kKd, 1.0, sensors,
                             L.axis.maxAcceleration[0], L.axis.maxJerk[0]);
    auto simY = simulateAxis(*run.wss, 1, kKp, kKd, 1.0, sensors,
                             L.axis.maxAcceleration[1], L.axis.maxJerk[1]);
    auto audit = auditCorners(run, simX, simY, aC, delta);
    ASSERT_FALSE(audit.samples.empty());
    for (const auto& cs : audit.samples) {
        EXPECT_LE(cs.planSpeed, cs.stamp * 1.02 + 0.5);
        EXPECT_LE(cs.realSpeedMax, cs.stamp * 1.6 + 3.0);
    }
}

} // namespace
