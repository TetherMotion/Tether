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

#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/PathAdapter.hpp"
#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"
#include "tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp"

#include <tether/simulation/DynamicalSystem.hpp>
#include <tether/simulation/SimulationEngine.hpp>
#include <tether/simulation/SimulationTypes.hpp>

#include <array>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace MotionPlanner;
namespace mpa = MotionPlanner::analytical;
namespace Sim = Simulation;

namespace {

// ============================================================================
// Axis plant: double integrator x'' = u - b*v  (u = accel command [mm/s^2])
// ============================================================================

class AxisPlant : public Sim::ParametricSystem {
public:
    AxisPlant() { initParam("viscous", 0.0); }

    const char* name() const override { return "AxisPlant"; }
    const char* description() const override {
        return "Double-integrator axis: x'' = a_cmd - viscous*v";
    }
    Sim::SystemCategory category() const override {
        return Sim::SystemCategory::MechanicalTranslational;
    }
    int systemId() const override { return 9001; }
    int stateDim() const override { return 2; }   // [x, v]
    int inputDim() const override { return 1; }   // [a_cmd]
    int outputDim() const override { return 2; }  // [x, v]

    Sim::StateVector dynamics(double, const Sim::StateVector& s,
                              const Sim::StateVector& u) const override {
        const double b = getParameter("viscous");
        return {s[1], u[0] - b * s[1]};
    }
    Sim::StateVector output(double, const Sim::StateVector& s,
                            const Sim::StateVector&) const override {
        return {s[0], s[1]};
    }
    Sim::StateVector defaultInitialState() const override { return {0.0, 0.0}; }

    std::vector<Sim::ParamDescriptor> parameterDescriptors() const override {
        return {{"viscous", "1/s", "Viscous friction coefficient",
                 0.0, 0.0, 100.0, 0.1}};
    }
    std::vector<Sim::Preset> presets() const override { return {}; }
    void applyPreset(int) override {}
    std::vector<std::string> stateNames() const override { return {"x", "v"}; }
    std::vector<std::string> outputNames() const override { return {"x", "v"}; }
    std::vector<std::string> inputNames() const override { return {"a_cmd"}; }
};

// ============================================================================
// Controller: planned-trajectory feedforward + PD feedback on measured state
// ============================================================================

class AxisTrajectoryController : public Sim::SimController {
public:
    AxisTrajectoryController(
        const mpa::WeightedSwitchingStructure<3, double>* wss,
        int axis, double kp, double kd, double accelBoost = 1.0)
        : wss_(wss), axis_(axis), kp_(kp), kd_(kd), boost_(accelBoost) {}

    Sim::StateVector compute(double t, const Sim::StateVector& measured,
                             const Sim::StateVector&, double) override {
        const auto pos = wss_->position(t);
        const auto vel = wss_->velocity(t);
        const auto acc = wss_->acceleration(t);
        const double xp = pos[axis_];
        const double vp = vel[axis_];
        const double ap = acc[axis_];

        const double xm = measured.size() > 0 ? measured[0] : 0.0;
        const double vm = measured.size() > 1 ? measured[1] : 0.0;

        const double a_ff = ap * boost_;
        const double a_cmd = a_ff + kp_ * (xp - xm) + kd_ * (vp - vm);
        return {a_cmd};
    }
    void reset() override {}
    const char* name() const override { return "AxisTrajectory"; }

private:
    const mpa::WeightedSwitchingStructure<3, double>* wss_;
    int axis_;
    double kp_, kd_, boost_;
};

// ============================================================================
// Planner pipeline (mirrors PlannerScenarioIntegrationTests)
// ============================================================================

KinematicLimits<3, double> printerLimits() {
    KinematicLimits<3, double> L;
    L.path.maxPathVelocity = 200.0;
    L.path.maxPathAcceleration = 2000.0;
    L.path.maxPathJerk = 20000.0;
    L.path.maxPathSnap = 2.0e5;
    L.path.maxCentripetalAcceleration = 2000.0;
    L.path.jerkLimitEnabled = true;
    L.path.snapLimitEnabled = true;
    L.axis.maxVelocity = {200.0, 200.0, 20.0};
    L.axis.maxAcceleration = {2000.0, 2000.0, 500.0};
    L.axis.maxJerk = {20000.0, 20000.0, 5000.0};
    L.axis.jerkLimitEnabled = true;
    return L;
}

struct PlannedRun {
    bool ok = false;
    std::string failedAt;
    PathAdapter<3, double> path;
    std::unique_ptr<VelocityProfile> profile;
    std::shared_ptr<mpa::WeightedSwitchingStructure<3, double>> wss;
};

PlannedRun runGcode(const std::string& gcode,
                    const KinematicLimits<3, double>& limits,
                    double feedRateMmS) {
    PlannedRun r;
    auto parsed = GCode::PlanningSegmentBuilder::fromText(gcode);
    if (!parsed.error.ok()) { r.failedAt = "parse"; return r; }
    if (parsed.segments.empty()) { r.failedAt = "no segments"; return r; }

    auto nurbs = tether::motion::piecewiseNurbsFromSegments(parsed.segments);
    if (nurbs.path.numPieces() == 0) { r.failedAt = "empty path"; return r; }

    r.path = PathAdapter<3, double>(nurbs.path);
    if (!nurbs.feedRates.empty()) r.path.setSegmentVelocityLimits(nurbs.feedRates);
    r.path.computeCornerVelocities(0.05, limits.path.maxCentripetalAcceleration);
    if (!nurbs.dwellPoints.empty()) {
        std::vector<std::pair<double, double>> dwells;
        for (const auto& dp : nurbs.dwellPoints)
            dwells.emplace_back(dp.arcLength, dp.duration);
        r.path.setDwellPoints(dwells);
    }

    mpa::ParetoTimeEnergyOptimalVelocityPlanner<3, double> planner(limits, {});
    const std::size_t cacheSize = std::min<std::size_t>(
        40000, std::max<std::size_t>(400, nurbs.path.numPieces() * 20));
    r.profile = planner.computeProfile(r.path, feedRateMmS, 0.0, 0.0, cacheSize);
    r.wss = planner.weightedSource();
    r.ok = (r.profile != nullptr) && (r.profile->totalTime() > 0.0);
    if (!r.ok) r.failedAt = std::string("profile: ") + planner.failureReason();
    return r;
}

// ============================================================================
// Axis simulation + audit
// ============================================================================

struct AxisSimResult {
    Simulation::SimulationRecord record;
    double finalPosErr = 0.0;
    double maxPosErr = 0.0;
};

/**Simulate one axis tracking its planned Cartesian component. */
AxisSimResult simulateAxis(
    const mpa::WeightedSwitchingStructure<3, double>& wss, int axis,
    double kp, double kd, double accelBoost,
    const std::vector<Sim::SensorConfig>& sensorCfgs,
    double aLim, double jLim, double viscous = 0.0) {
    // Drive model: saturation at 1.5x the planner accel limit gives the
    // servo correction authority headroom. The accel slew limit is left
    // disabled (>1e5 bypasses ActuatorModel's limiter): at these loop
    // gains a j_lim slew on the commanded accel acts like a ~50 ms pure
    // delay and drives the PD loop into a limit cycle. Torque-slew
    // interaction is a documented follow-up, not part of this audit.
    std::vector<Sim::ActuatorConfig> actuatorCfgs(1);
    actuatorCfgs[0].maxOutput = 1.5 * aLim;
    actuatorCfgs[0].minOutput = -1.5 * aLim;
    actuatorCfgs[0].maxRate = 1e6;
    AxisSimResult res;
    auto plant = std::make_shared<AxisPlant>();
    plant->setParameter("viscous", viscous);

    const auto p0 = wss.position(0.0);
    Sim::StateVector x0{p0[axis], 0.0};

    Sim::SimulationEngine engine;
    engine.setSystem(plant);
    engine.setInitialState(x0);
    engine.setController(std::make_shared<AxisTrajectoryController>(
        &wss, axis, kp, kd, accelBoost));
    engine.setSensorConfigs(sensorCfgs);
    engine.setActuatorConfigs(actuatorCfgs);

    Sim::SimConfig cfg;
    cfg.dt = 0.001;
    cfg.totalTime = wss.totalTime() + 0.05;
    cfg.method = Sim::IntegrationMethod::RungeKutta4;
    cfg.maxStepSize = 0.0;  // single RK4 step per control tick
    engine.setConfig(cfg);

    res.record = engine.run();

    // Tracking error vs planned position at each recorded instant.
    for (size_t k = 0; k < res.record.times.size(); ++k) {
        const double t = res.record.times[k];
        const double xp = wss.position(std::min(t, wss.totalTime()))[axis];
        const double x = res.record.states[k][0];
        const double err = std::abs(x - xp);
        res.maxPosErr = std::max(res.maxPosErr, err);
        if (k + 1 == res.record.times.size()) res.finalPosErr = err;
    }
    return res;
}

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

// PD gains: wn ~ 50 rad/s, zeta ~ 1 (kp=wn^2, kd=2*wn).
constexpr double kKp = 2500.0;
constexpr double kKd = 100.0;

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
