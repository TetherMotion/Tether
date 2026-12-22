/**
 * @file test_extruder_meltzone_pa.cpp
 * @brief Closed-loop pressure-advance verification against the simulated
 *        ExtruderMeltZone plant (issue #49, epic #43).
 *
 * Pipeline: G-code (per-segment E ratios, travels filtered) ->
 * piecewiseNurbsFromSegments -> PathAdapter -> Pareto WSS ->
 * ExtrusionTrajectory -> AnalyticalLinearPressureAdvance feedforward ->
 * ExtruderMeltZone plant (pressure compliance + power-law nozzle).
 *
 * Verifies: (a) plant steady state and step response match theory,
 * (b) tether::identification recovers the melt-zone time constant,
 * (c) PA feedforward reduces simulated over/under-extrusion artifacts
 * at segment boundaries vs the PA-off baseline.
 */

#include <gtest/gtest.h>

#include <tether/gcode/PlanningSegmentBuilder.hpp>
#include <tether/identification/StepResponse.hpp>
#include <tether/motion_planner/MotionPlan.hpp>
#include <tether/motion_planner/PathAdapter.hpp>
#include <tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp>
#include <tether/motion_planner/analytical/extrusion/AnalyticalExtrusionTypes.hpp>
#include <tether/motion_planner/analytical/extrusion/AnalyticalLinearPressureAdvance.hpp>
#include <tether/motion_planner/geometry/PlanningSegmentConverter.hpp>
#include <tether/simulation/SimulationEngine.hpp>
#include <tether/simulation/SimulationTypes.hpp>
#include <tether/simulation/systems/mechanical/ExtruderMeltZone.hpp>
#include <tether/control/extrusion/PressureAdvanceCalibrator.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

namespace Sim = Simulation;
namespace mpa = MotionPlanner::analytical;
namespace mpx = MotionPlanner::analytical::extrusion;

namespace {

// ============================================================================
// Scripted-input runner (same pattern as the identification ground-truth test)
// ============================================================================

class ScriptedInput2 : public Sim::SimController {
public:
    explicit ScriptedInput2(std::function<Sim::StateVector(double)> fn)
        : fn_(std::move(fn)) {}
    Sim::StateVector compute(double t, const Sim::StateVector&,
                             const Sim::StateVector&, double) override {
        return fn_(t);
    }
    void reset() override {}
    const char* name() const override { return "ScriptedInput2"; }
private:
    std::function<Sim::StateVector(double)> fn_;
};

struct RunResult {
    Sim::SimulationRecord record;
};

RunResult runPlant(const Sim::ExtruderMeltZone& proto,
                   const std::function<Sim::StateVector(double)>& inputFn,
                   double dt, double totalTime,
                   const Sim::StateVector& x0 = {}) {
    RunResult r;
    Sim::SimulationEngine engine;
    engine.setSystem(std::make_shared<Sim::ExtruderMeltZone>(proto));
    if (!x0.empty()) engine.setInitialState(x0);
    engine.setController(std::make_shared<ScriptedInput2>(inputFn));
    Sim::SimConfig cfg;
    cfg.dt = dt;
    cfg.totalTime = totalTime;
    cfg.method = Sim::IntegrationMethod::RungeKutta4;
    cfg.adaptiveStep = false;
    engine.setConfig(cfg);
    r.record = engine.run();
    return r;
}

// Heater fraction holding ~210 degC at ambient 25, h=0.15, 60W*0.9:
// u = (210-25)*0.15/(60*0.9) = 0.5139
constexpr double kHeaterFrac = 0.5139;

// ============================================================================
// G-code -> trajectory helpers
// ============================================================================

std::string printLikeGcode() {
    std::ostringstream os;
    os << "G21\nG90\nG92 E0\n";
    os << "G1 X0 Y0 E0 F6000\n";
    os << "G1 X40 Y0 E4 F6000\n";     // ratio 0.10
    os << "G1 X40 Y30 E8 F6000\n";    // ratio 0.1333
    os << "G1 X0 Y30 E12 F6000\n";    // ratio 0.1333
    os << "G1 X0 Y0 E16 F6000\n";     // ratio 0.1333
    os << "G0 X80 Y0\n";              // travel (ratio 0)
    os << "G1 X120 Y0 E18 F6000\n";   // ratio 0.05
    os << "G1 X120 Y30 E22 F6000\n";  // ratio 0.1333
    os << "G1 X80 Y30 E26 F6000\n";   // ratio 0.1333
    os << "G1 X80 Y0 E30 F6000\n";    // ratio 0.1333
    return os.str();
}

struct ExtrusionSetup {
    bool ok = false;
    std::string failedAt;
    MotionPlanner::KinematicLimits<3, double> limits;
    std::shared_ptr<mpa::WeightedSwitchingStructure<3, double>> wss;
    std::unique_ptr<mpx::ExtrusionTrajectory<3, double>> traj;
};

ExtrusionSetup buildExtrusionTrajectory() {
    ExtrusionSetup s;
    auto parsed = GCode::PlanningSegmentBuilder::fromText(printLikeGcode());
    if (!parsed.error.ok() || parsed.segments.empty()) {
        s.failedAt = "parse"; return s;
    }
    auto nurbs = tether::motion::piecewiseNurbsFromSegments(parsed.segments);
    if (nurbs.path.numPieces() == 0) { s.failedAt = "empty"; return s; }

    // Per-PIECE extrusion ratios via source-segment provenance
    // (path-segment aligned, travels carry ratio 0 — AGENTS.md warning).
    const size_t nPieces = nurbs.path.numPieces();
    if (nurbs.sourceSegmentIndices.size() != nPieces) {
        s.failedAt = "no provenance"; return s;
    }
    std::vector<double> pieceRatios(nPieces, 0.0);
    for (size_t p = 0; p < nPieces; ++p) {
        const auto& seg = parsed.segments[nurbs.sourceSegmentIndices[p]];
        if (seg.segmentLength > 1e-9 && seg.extrusionDelta != 0.0)
            pieceRatios[p] = seg.extrusionDelta / seg.segmentLength;
    }

    s.limits = MotionPlanner::KinematicLimits<3, double>{};
    s.limits.path.maxPathVelocity = 200.0;
    s.limits.path.maxPathAcceleration = 2000.0;
    s.limits.path.maxPathJerk = 20000.0;
    s.limits.path.maxPathSnap = 2.0e5;
    s.limits.path.maxCentripetalAcceleration = 2000.0;
    s.limits.path.jerkLimitEnabled = true;
    s.limits.path.snapLimitEnabled = true;
    s.limits.axis.maxVelocity = {200.0, 200.0, 20.0};
    s.limits.axis.maxAcceleration = {2000.0, 2000.0, 500.0};
    s.limits.axis.maxJerk = {20000.0, 20000.0, 5000.0};
    s.limits.axis.jerkLimitEnabled = true;

    MotionPlanner::PathAdapter<3, double> path(nurbs.path);
    if (!nurbs.feedRates.empty()) path.setSegmentVelocityLimits(nurbs.feedRates);
    path.computeCornerVelocities(0.05, s.limits.path.maxCentripetalAcceleration);

    mpa::ParetoTimeEnergyOptimalVelocityPlanner<3, double> planner(s.limits, {});
    auto profile = planner.computeProfile(path, 100.0, 0.0, 0.0, 4000);
    if (!profile || profile->totalTime() <= 0.0) {
        s.failedAt = std::string("profile: ") + planner.failureReason();
        return s;
    }
    s.wss = planner.weightedSource();
    s.traj = std::make_unique<mpx::ExtrusionTrajectory<3, double>>(
        *s.wss, pieceRatios);
    s.ok = true;
    return s;
}

// ============================================================================
// Flow-artifact metric
// ============================================================================

struct FlowArtifact {
    double underMm3 = 0.0;   // demanded but missing flow during moves
    double overMm3 = 0.0;    // excess flow (ooze) after demand stops
    double l1Mm3 = 0.0;      // integral |Q_out - q_dem|
    double totalQOut = 0.0;
    double totalQDem = 0.0;
};

/**Simulate the plant tracking a commanded filament-velocity profile and
 *  score flow artifacts vs the RAW (PA-free) demanded flow. */
FlowArtifact simulateExtrusion(
    const mpx::ExtrusionTrajectory<3, double>& traj,
    const std::vector<double>& cmdVelSeries, double dt,
    const Sim::ExtruderMeltZone& proto) {
    const double totalT = traj.totalTime() + 0.5;

    auto inputFn = [&](double t) -> Sim::StateVector {
        const double idx = t / dt;
        const size_t i = std::min<size_t>(
            static_cast<size_t>(idx), cmdVelSeries.size() - 1);
        return {cmdVelSeries[i], kHeaterFrac};
    };

    Sim::StateVector x0 = proto.defaultInitialState();
    auto res = runPlant(proto, inputFn, dt, totalT, x0);

    FlowArtifact fa;
    const double area = proto.filamentAreaMm2();
    for (size_t k = 0; k < res.record.times.size(); ++k) {
        const double t = res.record.times[k];
        const double qOut = res.record.outputs[k][1];       // mm^3/s
        const double qDem = traj.extruderVelocityAtTime(
                                std::min(t, traj.totalTime())) * area;
        fa.totalQOut += qOut * dt;
        fa.totalQDem += qDem * dt;
        fa.l1Mm3 += std::abs(qOut - qDem) * dt;
        // Under-extrusion only while the path demands flow.
        if (qDem > 1e-6) fa.underMm3 += std::max(0.0, qDem - qOut) * dt;
        // Over-extrusion (ooze) only when demand has stopped.
        if (qDem <= 1e-6) fa.overMm3 += std::max(0.0, qOut) * dt;
    }
    return fa;
}

/**Commanded filament velocity for a given PA amount [s]. */
std::vector<double> commandedVelocities(
    const mpx::ExtrusionTrajectory<3, double>& traj,
    double paSeconds, double dt) {
    const size_t n = static_cast<size_t>(traj.totalTime() / dt) + 2;
    std::vector<double> times(n);
    for (size_t i = 0; i < n; ++i) times[i] = i * dt;

    mpx::AnalyticalLinearPressureAdvance<3, double> pa(
        traj, {paSeconds, 0.0, 0.0});
    const auto eAdj = pa.adjustedExtruderPositionSeries(times);

    std::vector<double> vel(n, 0.0);
    for (size_t i = 0; i + 1 < n; ++i)
        vel[i] = (eAdj[i + 1] - eAdj[i]) / dt;
    vel[n - 1] = vel[n - 2];
    return vel;
}

} // namespace

// ============================================================================
// Tests
// ============================================================================

TEST(ExtruderMeltZonePA, PlantStepResponseMatchesTheory) {
    Sim::ExtruderMeltZone proto;
    proto.applyPreset(0);  // Newtonian-PLA

    // Step filament velocity 0 -> 10 mm/s at t=0.2 s.
    const double qIn = 10.0 * proto.filamentAreaMm2();  // ~24 mm^3/s
    auto res = runPlant(proto,
        [&](double t) -> Sim::StateVector {
            return {t < 0.2 ? 0.0 : 10.0, kHeaterFrac};
        }, 0.001, 2.0);

    ASSERT_GT(res.record.size(), 500u);
    // Steady state: Q_out -> Q_in, pressure -> Q_in/K_q ~ 30 MPa.
    const auto& out = res.record.outputs.back();
    EXPECT_NEAR(out[1], qIn, qIn * 0.02)
        << "steady flow " << out[1] << " vs commanded " << qIn;
    EXPECT_NEAR(out[0], 30.0, 3.0)
        << "steady pressure " << out[0] << " MPa";

    // Step-response identification of the flow channel.
    Identification::StepResponseAnalyzer analyzer;
    analyzer.setStepInput(0.2f, static_cast<float>(qIn));
    for (size_t k = 0; k < res.record.times.size(); ++k)
        analyzer.addSample(static_cast<float>(res.record.times[k]),
                           static_cast<float>(res.record.outputs[k][1]));
    const auto fit = analyzer.analyze();

    // Theory: tau = C/K_q = 8e-8/8e-7 = 0.1 s at the 30 MPa operating point.
    EXPECT_NEAR(fit.time_constant, 0.1, 0.1 * 0.15)
        << "identified tau " << fit.time_constant;
    EXPECT_NEAR(fit.gain, 1.0, 0.1) << "identified gain " << fit.gain;
}

TEST(ExtruderMeltZonePA, PowerLawPresetReachesSameSteadyState) {
    Sim::ExtruderMeltZone proto;
    proto.applyPreset(1);  // PowerLaw n=0.4
    EXPECT_NEAR(proto.getParameter("flowIndex"), 0.4, 1e-9);

    const double qIn = 10.0 * proto.filamentAreaMm2();
    auto res = runPlant(proto,
        [&](double t) -> Sim::StateVector {
            return {t < 0.2 ? 0.0 : 10.0, kHeaterFrac};
        }, 0.001, 3.0);

    const auto& out = res.record.outputs.back();
    EXPECT_NEAR(out[1], qIn, qIn * 0.02)
        << "power-law steady flow " << out[1];
    // P_ss solves K_q*P_ref*(P/P_ref)^(1/n) = Q_in -> ~30 MPa by normalization.
    EXPECT_NEAR(out[0], 30.0, 5.0) << "power-law steady pressure " << out[0];
}

TEST(ExtruderMeltZonePA, PressureAdvanceReducesFlowArtifacts) {
    auto setup = buildExtrusionTrajectory();
    ASSERT_TRUE(setup.ok) << "trajectory build failed: " << setup.failedAt;
    ASSERT_NE(setup.traj, nullptr);
    const auto& traj = *setup.traj;
    ASSERT_GT(traj.numArcs(), 5u);

    Sim::ExtruderMeltZone proto;
    proto.applyPreset(0);
    const double tauTheoretical =
        proto.getParameter("meltComplianceMm3PerPa") /
        proto.getParameter("nozzleConductance");  // 0.1 s (n=1)
    ASSERT_NEAR(tauTheoretical, 0.1, 1e-6);

    const double dt = 0.001;

    // PA sweep: 0 (baseline), then around the theoretical time constant.
    const std::vector<double> paSweep = {0.0, 0.05, 0.1, 0.15, 0.2};
    std::vector<FlowArtifact> artifacts(paSweep.size());
    for (size_t i = 0; i < paSweep.size(); ++i) {
        auto vel = commandedVelocities(traj, paSweep[i], dt);
        artifacts[i] = simulateExtrusion(traj, vel, dt, proto);
        std::cout << "PA=" << paSweep[i] << " under=" << artifacts[i].underMm3
                  << " over=" << artifacts[i].overMm3
                  << " l1=" << artifacts[i].l1Mm3
                  << " Qout=" << artifacts[i].totalQOut
                  << " Qdem=" << artifacts[i].totalQDem << "\n";
    }

    const auto artifactOf = [](const FlowArtifact& f) {
        return f.underMm3 + f.overMm3;
    };
    const double base = artifactOf(artifacts[0]);
    ASSERT_GT(base, 1e-6) << "baseline shows no artifact — test vacuous";

    size_t best = 0;
    for (size_t i = 1; i < paSweep.size(); ++i)
        if (artifactOf(artifacts[i]) < artifactOf(artifacts[best])) best = i;

    // PA must reduce the boundary artifact by a clear margin.
    EXPECT_LT(artifactOf(artifacts[best]), 0.7 * base)
        << "best PA=" << paSweep[best]
        << " artifact " << artifactOf(artifacts[best])
        << " vs baseline " << base;

    // The optimum should sit in the physically meaningful window around
    // the melt-zone time constant (not at a sweep boundary).
    EXPECT_GT(paSweep[best], 0.0);
    EXPECT_NE(best, paSweep.size() - 1)
        << "optimum at sweep edge — tau estimate may be off";

    // Total extruded volume must be conserved (PA only redistributes).
    EXPECT_NEAR(artifacts[best].totalQOut, artifacts[0].totalQOut,
                artifacts[0].totalQOut * 0.05);

    // Calibration-curve fit on the sweep (PressureAdvanceCalibrator API).
    std::vector<tether::control::extrusion::CalibrationPoint> points;
    for (size_t i = 0; i < paSweep.size(); ++i)
        points.push_back({paSweep[i], artifactOf(artifacts[i])});
    const double paFit =
        tether::control::extrusion::PressureAdvanceCalibrator::fitTuningCurve(
            points);
    std::cout << "fitTuningCurve optimum PA=" << paFit << "\n";
    EXPECT_GT(paFit, 0.0);
    EXPECT_LT(std::abs(paFit - paSweep[best]), 0.1);
}
