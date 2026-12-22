/**
 * @file PlannerAxisSimHarness.hpp
 * @brief Shared harness for driving planner trajectories through
 *        simulated axis plants (issues #46/#48, epic #43).
 *
 * Contains the double-integrator AxisPlant, the planned-trajectory
 * tracking controller, the G-code -> WSS planning pipeline, and the
 * per-axis SimulationEngine runner. Audit logic stays in the test files.
 */

#pragma once

#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/PathAdapter.hpp"
#include "tether/motion_planner/geometry/PlanningSegmentConverter.hpp"
#include "tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp"

#include <tether/simulation/DynamicalSystem.hpp>
#include <tether/simulation/SimulationEngine.hpp>
#include <tether/simulation/SimulationTypes.hpp>

#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace PlannerSim {

namespace mpa = MotionPlanner::analytical;
namespace Sim = Simulation;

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

inline MotionPlanner::KinematicLimits<3, double> printerLimits() {
    MotionPlanner::KinematicLimits<3, double> L;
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
    MotionPlanner::PathAdapter<3, double> path;
    std::unique_ptr<MotionPlanner::VelocityProfile> profile;
    std::shared_ptr<mpa::WeightedSwitchingStructure<3, double>> wss;
};

inline PlannedRun runGcode(const std::string& gcode,
                           const MotionPlanner::KinematicLimits<3, double>& limits,
                           double feedRateMmS,
                           double junctionDeviation = 0.05) {
    PlannedRun r;
    auto parsed = GCode::PlanningSegmentBuilder::fromText(gcode);
    if (!parsed.error.ok()) { r.failedAt = "parse"; return r; }
    if (parsed.segments.empty()) { r.failedAt = "no segments"; return r; }

    auto nurbs = tether::motion::piecewiseNurbsFromSegments(parsed.segments);
    if (nurbs.path.numPieces() == 0) { r.failedAt = "empty path"; return r; }

    r.path = MotionPlanner::PathAdapter<3, double>(nurbs.path);
    if (!nurbs.feedRates.empty()) r.path.setSegmentVelocityLimits(nurbs.feedRates);
    r.path.computeCornerVelocities(junctionDeviation,
                                   limits.path.maxCentripetalAcceleration);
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
// Axis simulation
// ============================================================================

struct AxisSimResult {
    Simulation::SimulationRecord record;
    double finalPosErr = 0.0;
    double maxPosErr = 0.0;
};

/**Simulate one axis tracking its planned Cartesian component. */
inline AxisSimResult simulateAxis(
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

// PD gains: wn ~ 50 rad/s, zeta ~ 1 (kp=wn^2, kd=2*wn).
inline constexpr double kKp = 2500.0;
inline constexpr double kKd = 100.0;

} // namespace PlannerSim
