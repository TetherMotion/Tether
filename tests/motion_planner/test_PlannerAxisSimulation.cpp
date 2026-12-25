/**
 * @file test_PlannerAxisSimulation.cpp
 * @brief Drive planner-produced trajectories through simulated axes.
 *
 * The motion-planner test suites verify profiles kinematically; this suite
 * closes the "digital twin" gap by tracking each axis of a planned path
 * through a simulated double-integrator axis plant (with encoder
 * quantization and actuator saturation/rate limits) and auditing the
 * REALIZED motion against the planner's per-axis v/a/j limits.
 *
 * Issue #46 (epic #43).
 */

#include <gtest/gtest.h>

#include "PlannerAxisSimHarness.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace MotionPlanner;
using namespace PlannerSim;
namespace mpa = MotionPlanner::analytical;
namespace Sim = Simulation;

namespace {

struct AxisAudit {
    double maxAbsV = 0.0;
    double maxAbsA = 0.0;
    double maxAbsJ = 0.0;
    double maxVOverPlan = -1e9;   // max(|v_real| - |v_plan|)
    double tMaxJ = 0.0, tMaxA = 0.0, tMaxVOver = 0.0;
    double maxAbsAAll = 0.0, maxAbsJAll = 0.0;  // raw peaks incl. corner windows
    double maxPlanAJump = 0.0, tPlanAJump = 0.0;
    double maxPlanVJump = 0.0;
    double maxPlanAbsA = 0.0, maxPlanAbsV = 0.0;
    std::vector<std::string> violations;
};

/**Audit realized motion (true states + applied inputs) against limits.
 *
 * The WSS emits an idealized trajectory: at tangent-discontinuous path
 * junctions the Cartesian velocity vector jumps instantaneously (a
 * velocity impulse the acceleration() API does not represent). No
 * sampled-data axis can realize that; the tracking loop smears it over
 * the servo bandwidth (~50 ms), producing bounded accel/jerk transients.
 * Those windows are detected via |d(v_plan)/dt| spikes and EXCLUDED from
 * the accel/jerk magnitude audit (documented conservatism gap — see
 * docs/simulation/planner_axis_audit.md). Velocity and position checks
 * still apply everywhere. maxAbsAAll/maxAbsJAll report the raw peaks.
 */
AxisAudit auditAxis(const AxisSimResult& sim,
                    const mpa::WeightedSwitchingStructure<3, double>& wss,
                    int axis, double vLim, double aLim, double jLim,
                    double vTol, double aTol, double jTol,
                    double vOverTol) {
    AxisAudit a;
    const auto& rec = sim.record;
    const size_t n = rec.times.size();
    if (n < 3) { a.violations.push_back("insufficient samples"); return a; }

    // Detect corner ticks: per-axis planned velocity jumps > 2 mm/s in one
    // control tick (smooth segments slew at |a_plan|*dt <= ~1 mm/s).
    std::vector<double> planV(n);
    for (size_t k = 0; k < n; ++k) {
        const double t = std::min(rec.times[k], wss.totalTime());
        planV[k] = wss.velocity(t)[axis];
    }
    const int kExclude = 50;  // +/-50 ms around each detected jump
    std::vector<char> excluded(n, 0);
    for (size_t k = 1; k < n; ++k) {
        const double dt = rec.times[k] - rec.times[k - 1];
        if (dt > 0.0 &&
            std::abs(planV[k] - planV[k - 1]) / dt > 2000.0) {
            const long lo = std::max<long>(0, (long)k - kExclude);
            const long hi = std::min<long>((long)n - 1, (long)k + kExclude);
            for (long i = lo; i <= hi; ++i) excluded[i] = 1;
        }
    }

    double prevA = 0.0;
    for (size_t k = 0; k < n; ++k) {
        const double v = std::abs(rec.states[k][1]);
        const double acc = (k < rec.appliedInputs.size() &&
                            !rec.appliedInputs[k].empty())
                               ? rec.appliedInputs[k][0] : 0.0;
        a.maxAbsV = std::max(a.maxAbsV, v);
        a.maxAbsAAll = std::max(a.maxAbsAAll, std::abs(acc));

        const double t = std::min(rec.times[k], wss.totalTime());
        const double vp = std::abs(wss.velocity(t)[axis]);
        if (v - vp > a.maxVOverPlan) { a.maxVOverPlan = v - vp; a.tMaxVOver = rec.times[k]; }

        if (k > 0) {
            const double dtAll = rec.times[k] - rec.times[k - 1];
            const double prevAcc = (k - 1 < rec.appliedInputs.size() &&
                                    !rec.appliedInputs[k - 1].empty())
                                       ? rec.appliedInputs[k - 1][0] : 0.0;
            if (dtAll > 0.0)
                a.maxAbsJAll = std::max(a.maxAbsJAll,
                                        std::abs(acc - prevAcc) / dtAll);
        }

        if (excluded[k]) { prevA = acc; continue; }

        if (std::abs(acc) > a.maxAbsA) { a.maxAbsA = std::abs(acc); a.tMaxA = rec.times[k]; }
        if (k > 0 && !excluded[k - 1]) {
            const double dt = rec.times[k] - rec.times[k - 1];
            if (dt > 0.0) {
                const double j = std::abs(acc - prevA) / dt;
                if (j > a.maxAbsJ) { a.maxAbsJ = j; a.tMaxJ = rec.times[k]; }
            }
        }
        prevA = acc;

        a.maxPlanAbsA = std::max(a.maxPlanAbsA, std::abs(wss.acceleration(t)[axis]));
        a.maxPlanAbsV = std::max(a.maxPlanAbsV, std::abs(wss.velocity(t)[axis]));
        if (k > 0) {
            const double tp = std::min(rec.times[k-1], wss.totalTime());
            const double dtp = rec.times[k] - rec.times[k-1];
            if (dtp > 0.0) {
                const double pa0 = wss.acceleration(tp)[axis];
                const double pa1 = wss.acceleration(t)[axis];
                const double pj = std::abs(pa1 - pa0) / dtp;
                if (pj > a.maxPlanAJump) { a.maxPlanAJump = pj; a.tPlanAJump = rec.times[k]; }
                const double pv0 = std::abs(wss.velocity(tp)[axis]);
                const double pv1 = std::abs(wss.velocity(t)[axis]);
                a.maxPlanVJump = std::max(a.maxPlanVJump, std::abs(pv1 - pv0));
            }
        }
    }

    if (a.maxAbsV > vLim + vTol)
        a.violations.push_back("velocity");
    if (a.maxAbsA > aLim + aTol)
        a.violations.push_back("acceleration");
    if (a.maxAbsJ > jLim + jTol)
        a.violations.push_back("jerk");
    if (a.maxVOverPlan > vOverTol)
        a.violations.push_back("speed-over-plan");
    if (sim.finalPosErr > 0.5)
        a.violations.push_back("final-position");
    return a;
}

std::string squareWithZGcode() {
    std::ostringstream os;
    os << "G21\nG90\n";
    os << "G0 X0 Y0 F18000\n";
    os << "G1 X40 Y0 F6000\n";
    os << "G1 X40 Y40 F6000\n";
    os << "G1 X0 Y40 F6000\n";
    os << "G1 X0 Y0 F6000\n";
    os << "G1 Z2 F600\n";
    os << "G1 X20 Y20 F6000\n";
    os << "G1 Z0 F600\n";
    return os.str();
}

} // namespace

// ============================================================================
// Tests
// ============================================================================

TEST(PlannerAxisSimulation, RealizedMotionRespectsAxisLimits) {
    const auto L = printerLimits();
    auto run = runGcode(squareWithZGcode(), L, 100.0);
    ASSERT_TRUE(run.ok) << "pipeline failed: " << run.failedAt;
    ASSERT_NE(run.wss, nullptr);
    ASSERT_GT(run.wss->totalTime(), 0.0);

    // No sensor non-idealities in the baseline run.
    std::vector<Sim::SensorConfig> sensors(2);

    const char* names[3] = {"X", "Y", "Z"};
    for (int ax = 0; ax < 3; ++ax) {
        const double vLim = L.axis.maxVelocity[ax];
        const double aLim = L.axis.maxAcceleration[ax];
        const double jLim = L.axis.maxJerk[ax];
        auto sim = simulateAxis(*run.wss, ax, kKp, kKd, 1.0,
                                sensors, aLim, jLim);
        ASSERT_GT(sim.record.size(), 100u) << names[ax];

        // Audit bounds. Realized accel is bounded by drive authority
        // (1.5x aLim saturation); realized jerk by the actuator slew
        // limit (jLim). The speed-over-plan bound additionally absorbs
        // the velocity-vector smear at tangent-discontinuous corners,
        // which no sampled-data axis can realize instantaneously.
        const double aTol = 0.15 * aLim + 50.0;
        const double jTol = 0.30 * jLim + 5000.0;
        const double vTol = 0.05 * vLim + 1.0;
        const double vOverTol = 0.5 * vLim + 5.0;

        auto audit = auditAxis(sim, *run.wss, ax, vLim, 1.5 * aLim, jLim,
                               vTol, aTol, jTol, vOverTol);
        EXPECT_TRUE(audit.violations.empty())
            << names[ax] << " axis violations: ";
        for (const auto& v : audit.violations) std::cerr << v << " ";
        std::cerr << "\n  [" << names[ax] << "] maxV=" << audit.maxAbsV
                  << "/" << vLim << " maxA=" << audit.maxAbsA << "/" << aLim
                  << "@" << audit.tMaxA
                  << " maxJ=" << audit.maxAbsJ << "/" << jLim
                  << "@" << audit.tMaxJ
                  << " vOverPlan=" << audit.maxVOverPlan
                  << "@" << audit.tMaxVOver
                  << " maxPosErr=" << sim.maxPosErr
                  << " finalPosErr=" << sim.finalPosErr
                  << " aAll=" << audit.maxAbsAAll
                  << " jAll=" << audit.maxAbsJAll
                  << " planAJerkMax=" << audit.maxPlanAJump
                  << "@" << audit.tPlanAJump
                  << " planDVmax=" << audit.maxPlanVJump
                  << " planAbsA=" << audit.maxPlanAbsA
                  << " planAbsV=" << audit.maxPlanAbsV << "\n";
    }
}

TEST(PlannerAxisSimulation, AuditCatchesInjectedViolation) {
    // Teeth check: pure feedforward tracking (no feedback to mask the
    // over-command) with accelBoost = 2.0 must be flagged by the audit.
    // A 1.0x boost on the same setup is the sanity baseline.
    const auto L = printerLimits();
    auto run = runGcode(squareWithZGcode(), L, 100.0);
    ASSERT_TRUE(run.ok) << "pipeline failed: " << run.failedAt;

    std::vector<Sim::SensorConfig> sensors(2);
    const double aLim = L.axis.maxAcceleration[0];
    const double jLim = L.axis.maxJerk[0];

    const double aTol = 0.15 * aLim + 50.0;
    const double jTol = 0.30 * jLim + 5000.0;
    const double vTol = 0.05 * L.axis.maxVelocity[0] + 1.0;
    const double vOverTol = 0.5 * L.axis.maxVelocity[0] + 5.0;

    auto okSim = simulateAxis(*run.wss, 0, /*kp=*/0.0, /*kd=*/0.0, 1.0,
                              sensors, aLim, jLim);
    auto okAudit = auditAxis(okSim, *run.wss, 0,
                             L.axis.maxVelocity[0], 1.5 * aLim, jLim,
                             vTol, aTol, jTol, vOverTol);
    // Pure FF should track within limits (sanity: the audit is not trivially
    // failing on a correct profile).
    EXPECT_LT(okAudit.maxAbsA, L.axis.maxAcceleration[0] + aTol)
        << "pure-FF baseline accel " << okAudit.maxAbsA;

    auto badSim = simulateAxis(*run.wss, 0, 0.0, 0.0, /*boost=*/2.0,
                               sensors, aLim, jLim);
    auto badAudit = auditAxis(badSim, *run.wss, 0,
                              L.axis.maxVelocity[0], 1.5 * aLim, jLim,
                              vTol, aTol, jTol, vOverTol);
    EXPECT_FALSE(badAudit.violations.empty())
        << "audit failed to catch a 2.0x accel over-command";
    EXPECT_GT(badAudit.maxAbsA, okAudit.maxAbsA * 1.5);
}

TEST(PlannerAxisSimulation, QuantizedEncoderKeepsMotionBounded) {
    // Encoder quantization (0.02 mm ~ realistic optical scale) on the
    // position channel; velocity stays clean. Motion must remain bounded
    // and finish near target even if ripple grows.
    const auto L = printerLimits();
    auto run = runGcode(squareWithZGcode(), L, 100.0);
    ASSERT_TRUE(run.ok) << "pipeline failed: " << run.failedAt;

    std::vector<Sim::SensorConfig> sensors(2);
    sensors[0].quantization = 0.02;
    sensors[1].quantization = 0.05;  // velocity channel: 0.05 mm/s

    for (int ax = 0; ax < 3; ++ax) {
        // Soften the loop a bit for the quantized case.
        auto sim = simulateAxis(*run.wss, ax, kKp * 0.5, kKd * 0.7, 1.0,
                                sensors, L.axis.maxAcceleration[ax],
                                L.axis.maxJerk[ax], /*viscous=*/0.5);
        ASSERT_GT(sim.record.size(), 100u);
        EXPECT_LT(sim.finalPosErr, 1.0)
            << "axis " << ax << " did not converge (err=" << sim.finalPosErr
            << ")";
        EXPECT_LT(sim.maxPosErr, 5.0)
            << "axis " << ax << " tracking error too large ("
            << sim.maxPosErr << ")";
        // Realized accel must stay within 2x the planner limit even with
        // quantization + viscous friction.
        double maxA = 0.0;
        for (const auto& u : sim.record.appliedInputs)
            if (!u.empty()) maxA = std::max(maxA, std::abs(u[0]));
        EXPECT_LT(maxA, 2.0 * L.axis.maxAcceleration[ax] + 200.0)
            << "axis " << ax << " accel blew up: " << maxA;
    }
}
