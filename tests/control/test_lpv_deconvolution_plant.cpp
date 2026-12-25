/**
 * @file test_lpv_deconvolution_plant.cpp
 * @brief LPV deconvolution compensators vs. non-Newtonian melt-zone plants
 *        (issue #50, epic #43).
 *
 * Plants (all subclasses of the #49 ExtruderMeltZone):
 *   - Newtonian:   preset 0, Q_out = K_q·P
 *   - PowerLaw:    preset 1, Q_out = K_q·P_ref·(P/P_ref)^(1/n), n=0.4
 *   - CrossWLF:    CrossWlfRheology::flowFromPressure(P, T_melt) — viscosity
 *                  depends on shear rate AND melt temperature (WLF shift).
 *
 * Per operating point the discrete input->output model is identified from
 * simulated PRBS data (SysID ground-truth path), giving ARX coefficients
 * for ARXLPVInverseFilter and a synthetic impulse response for
 * OverlapAddLPVDeconvolver. Scheduling parameter = demanded volumetric
 * flow (mm^3/s); the temperature-transient test schedules on predicted
 * melt temperature instead.
 */

#include <gtest/gtest.h>

#include <tether/control/extrusion/ARXLPVInverseFilter.hpp>
#include <tether/control/extrusion/CrossWlfRheology.hpp>
#include <tether/control/extrusion/OverlapAddLPVDeconvolver.hpp>
#include <tether/control/extrusion/PowerLawRheology.hpp>
#include <tether/gcode/PlanningSegmentBuilder.hpp>
#include <tether/motion_planner/MotionPlan.hpp>
#include <tether/motion_planner/PathAdapter.hpp>
#include <tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp>
#include <tether/motion_planner/analytical/extrusion/AnalyticalExtrusionTypes.hpp>
#include <tether/motion_planner/geometry/PlanningSegmentConverter.hpp>
#include <tether/simulation/SimulationEngine.hpp>
#include <tether/simulation/SimulationTypes.hpp>
#include <tether/simulation/systems/mechanical/ExtruderMeltZone.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace Sim = Simulation;
namespace mpa = MotionPlanner::analytical;
namespace mpx = MotionPlanner::analytical::extrusion;
namespace xtr = tether::control::extrusion;

namespace {

// ============================================================================
// Plants
// ============================================================================

/**Cross-WLF melt zone: replaces the algebraic nozzle law with the Cross-WLF
 * pipe-flow inversion (shear-rate + WLF temperature dependent).
 *
 * The raw inversion costs ~6 ms/eval (bisection x 64-pt quadrature) — far
 * too slow inside RK4. We tabulate Q(P,T) once on a static (log P, T) grid
 * and bilinearly interpolate log10 Q; the rheology is identical up to
 * interpolation error (<~1%), which the per-point SysID re-identifies
 * anyway. */
class CrossWlfMeltZone final : public Sim::ExtruderMeltZone {
public:
    CrossWlfMeltZone() {
        // Test-tuned rheology/thermal constants:
        //  - WLF C1=6.0 (vs textbook 17.44) keeps viscosity changes over a
        //    realistic +/-5 C print swing in the MPa-range the compliance
        //    state can reach; the standard constants would demand GPa.
        //  - meltHeatCapacityJK=3.0 gives a ~20 s thermal time constant so
        //    heater steps produce a visible melt-temperature transient
        //    inside a print-length simulation (default 25 J/K -> ~167 s).
        setParameter("meltHeatCapacityJK", 3.0);
    }

    double nozzleOutflow(double pressurePa, double meltTempC) const override {
        return lutFlow(pressurePa, meltTempC);
    }

private:
    struct Grid {
        static constexpr int kP = 36;   // log10 P in [4, 8.5]
        static constexpr int kT = 15;   // T in [140, 280] C
        double pLo = 4.0, pHi = 8.5, tLo = 140.0, tHi = 280.0;
        double logQ[kP][kT]{};
        xtr::CrossWlfParams rheo;
        xtr::NozzleGeometry geom;
    };

    static const Grid& grid() {
        static const Grid g = [] {
            Grid g;
            g.geom.radiusMm = 0.2;
            g.geom.lengthMm = 10.0;
            g.rheo.flowIndex = 0.4;
            g.rheo.tauStar = 1.0e5;
            g.rheo.wlfC1 = 6.0;
            g.rheo.wlfC2 = 51.6;
            g.rheo.refTempC = 210.0;
            // Calibrate eta0_ref so Q=25 mm^3/s at T=210 needs ~25 MPa.
            {
                double lo = 1.0, hi = 1.0e7;
                for (int it = 0; it < 40; ++it) {
                    const double mid = std::sqrt(lo * hi);
                    g.rheo.zeroShearViscosityRef = mid;
                    const double p = xtr::CrossWlfRheology::pressureFromFlow(
                        25.0, 210.0, g.rheo, g.geom);
                    if (p < 25.0e6) lo = mid; else hi = mid;
                }
                g.rheo.zeroShearViscosityRef = std::sqrt(lo * hi);
            }
            for (int i = 0; i < Grid::kP; ++i) {
                const double lp = g.pLo + (g.pHi - g.pLo) * i / (Grid::kP - 1);
                const double P = std::pow(10.0, lp);
                for (int j = 0; j < Grid::kT; ++j) {
                    const double T = g.tLo + (g.tHi - g.tLo) * j / (Grid::kT - 1);
                    const double q = xtr::CrossWlfRheology::flowFromPressure(
                        P, T, g.rheo, g.geom);
                    g.logQ[i][j] = std::log10(std::max(q, 1e-3));
                }
            }
            return g;
        }();
        return g;
    }

    static double lutFlow(double pressurePa, double tempC) {
        if (pressurePa <= 0.0) return 0.0;
        const Grid& g = grid();
        const double lp = std::clamp(
            std::log10(std::max(pressurePa, 1.0)), g.pLo, g.pHi);
        const double T = std::clamp(tempC, g.tLo, g.tHi);
        const double fx = (lp - g.pLo) / (g.pHi - g.pLo) * (Grid::kP - 1);
        const double fy = (T - g.tLo) / (g.tHi - g.tLo) * (Grid::kT - 1);
        const int i = std::clamp(static_cast<int>(fx), 0, Grid::kP - 2);
        const int j = std::clamp(static_cast<int>(fy), 0, Grid::kT - 2);
        const double ax = fx - i, ay = fy - j;
        const double lq =
            g.logQ[i][j] * (1 - ax) * (1 - ay) +
            g.logQ[i + 1][j] * ax * (1 - ay) +
            g.logQ[i][j + 1] * (1 - ax) * ay +
            g.logQ[i + 1][j + 1] * ax * ay;
        return std::pow(10.0, lq);
    }
};

using PlantPtr = std::shared_ptr<Sim::DynamicalSystem>;
using PlantFactory = std::function<PlantPtr()>;

// ============================================================================
// Simulation helpers
// ============================================================================

class ScriptedInput : public Sim::SimController {
public:
    explicit ScriptedInput(std::function<Sim::StateVector(double)> fn)
        : fn_(std::move(fn)) {}
    Sim::StateVector compute(double t, const Sim::StateVector&,
                             const Sim::StateVector&, double) override {
        return fn_(t);
    }
    void reset() override {}
    const char* name() const override { return "ScriptedInput"; }
private:
    std::function<Sim::StateVector(double)> fn_;
};

Sim::SimulationRecord runPlant(const PlantFactory& factory,
                               const std::function<Sim::StateVector(double)>& fn,
                               double dt, double totalTime,
                               const Sim::StateVector& x0 = {}) {
    Sim::SimulationEngine engine;
    engine.setSystem(factory());
    if (!x0.empty()) engine.setInitialState(x0);
    engine.setController(std::make_shared<ScriptedInput>(fn));
    Sim::SimConfig cfg;
    cfg.dt = dt;
    cfg.totalTime = totalTime;
    cfg.method = Sim::IntegrationMethod::RungeKutta4;
    cfg.adaptiveStep = false;
    engine.setConfig(cfg);
    return engine.run();
}

constexpr double kHeater210 = 0.5139;  // holds ~210 C at ambient 25 C

/**Heater fraction holding meltTempC at steady state (first-order channel). */
double heaterForTemp(double tempC, const Sim::ExtruderMeltZone& proto) {
    const double pmax = proto.getParameter("heaterPowerMaxW");
    const double eta = proto.getParameter("heaterEfficiency");
    const double h = proto.getParameter("heatLossCoeffWK");
    const double tamb = proto.getParameter("ambientTempC");
    return h * (tempC - tamb) / (pmax * eta);
}

// ============================================================================
// Discrete model identification (SysID path)
// ============================================================================

struct Arx1 {
    double a1 = 0.0;   // y[k] = a1*y[k-1] + b0*u[k]
    double b0 = 0.0;
    double sse = 0.0;
    int delay = 0;      // 0 -> b0 multiplies u[k], 1 -> u[k-1]
};

/**Identify a first-order ARX model y[k]=a1*y[k-1]+b0*u[k-d] around uOp
 * [mm/s] via PRBS perturbation on the simulated plant. */
Arx1 identifyArx1(const PlantFactory& factory, double uOp,
                  double heaterFrac, const Sim::StateVector& x0 = {},
                  double dt = 0.001, double totalTime = 4.0) {
    std::mt19937 rng(42);
    // PRBS-ish: toggle ±30% around uOp every ~6 ms (precomputed bits —
    // the controller lambda is invoked multiple times per step).
    std::vector<int> bits(static_cast<size_t>(totalTime / 0.006) + 2);
    for (auto& b : bits) b = static_cast<int>(rng() & 1);
    auto fn = [&](double t) -> Sim::StateVector {
        const size_t i = std::min<size_t>(
            static_cast<size_t>(t / 0.006), bits.size() - 1);
        return {uOp * (bits[i] ? 1.3 : 0.7), heaterFrac};
    };

    auto rec = runPlant(factory, fn, dt, totalTime, x0);
    EXPECT_GT(rec.size(), 100u);
    if (rec.size() <= 100) { Arx1 bad; bad.sse = 1e30; return bad; }

    // Fit both alignments y[k]=a*y[k-1]+b*u[k] and y[k]=a*y[k-1]+b*u[k-1]
    // on post-settling samples; keep the better one.
    auto fit = [&](int delay) -> Arx1 {
        // Normal equations for [a,b]: minimize sum (y[k]-a*y[k-1]-b*u[k-d])^2
        double syy = 0, syu = 0, suu = 0, sy = 0, su = 0;
        int n = 0;
        const size_t skip = static_cast<size_t>(0.6 / dt);
        for (size_t k = skip + 1; k < rec.outputs.size(); ++k) {
            const double yk = rec.outputs[k][1];
            const double ykm = rec.outputs[k - 1][1];
            const double uk = rec.appliedInputs[k][0];
            const double ukd = rec.appliedInputs[k - delay][0];
            syy += ykm * ykm; syu += ykm * ukd;
            suu += ukd * ukd; sy += ykm * yk; su += ukd * yk;
            ++n;
        }
        const double det = syy * suu - syu * syu;
        Arx1 m;
        m.delay = delay;
        if (std::abs(det) < 1e-18) { m.sse = 1e30; return m; }
        // Solve [syy syu; syu suu][a;b] = [sy; su]
        m.a1 = (sy * suu - su * syu) / det;
        m.b0 = (syy * su - syu * sy) / det;
        // SSE
        for (size_t k = skip + 1; k < rec.outputs.size(); ++k) {
            const double yk = rec.outputs[k][1];
            const double ykm = rec.outputs[k - 1][1];
            const double ukd = rec.appliedInputs[k - delay][0];
            const double r = yk - m.a1 * ykm - m.b0 * ukd;
            m.sse += r * r;
        }
        m.sse /= static_cast<double>(rec.outputs.size() - skip);
        return m;
    };

    Arx1 m0 = fit(0), m1 = fit(1);
    return (m1.sse < m0.sse) ? m1 : m0;
}

/**Synthesize an impulse response h[k] (u in mm/s -> y in mm^3/s) from an
 * identified first-order model for OverlapAddLPVDeconvolver. */
std::vector<double> impulseFromArx(const Arx1& m, double dt,
                                   double lengthSec = 1.5) {
    const int n = static_cast<int>(lengthSec / dt);
    std::vector<double> h(static_cast<size_t>(n), 0.0);
    const int d = m.delay;
    for (int k = d; k < n; ++k) {
        // y[k] = a*y[k-1] + b*u[k-d]; unit impulse u[0]=1 at k=d -> y[d]=b
        const int j = k - d;
        h[static_cast<size_t>(k)] = m.b0 * std::pow(m.a1, j);
    }
    return h;
}

// ============================================================================
// Trajectory helpers (same pipeline as the PA test)
// ============================================================================

std::string testGcode() {
    std::ostringstream os;
    os << "G21\nG90\nG92 E0\n";
    os << "G1 X0 Y0 E0 F6000\n";
    os << "G1 X40 Y0 E4 F6000\n";
    os << "G1 X40 Y30 E8 F6000\n";
    os << "G1 X0 Y30 E12 F6000\n";
    os << "G1 X0 Y0 E16 F6000\n";
    os << "G0 X80 Y0\n";
    os << "G1 X120 Y0 E18 F6000\n";
    os << "G1 X120 Y30 E22 F6000\n";
    os << "G1 X80 Y30 E26 F6000\n";
    os << "G1 X80 Y0 E30 F6000\n";
    return os.str();
}

struct Traj {
    bool ok = false;
    std::string failedAt;
    std::shared_ptr<mpa::WeightedSwitchingStructure<3, double>> wss;
    std::unique_ptr<mpx::ExtrusionTrajectory<3, double>> ext;
    double totalTime = 0.0;
    double filamentArea = 0.0;
};

Traj buildTrajectory(double filamentDiameterMm = 1.75) {
    Traj t;
    auto parsed = GCode::PlanningSegmentBuilder::fromText(testGcode());
    if (!parsed.error.ok() || parsed.segments.empty()) {
        t.failedAt = "parse"; return t;
    }
    auto nurbs = tether::motion::piecewiseNurbsFromSegments(parsed.segments);
    if (nurbs.path.numPieces() == 0 ||
        nurbs.sourceSegmentIndices.size() != nurbs.path.numPieces()) {
        t.failedAt = "path/provenance"; return t;
    }
    std::vector<double> ratios(nurbs.path.numPieces(), 0.0);
    for (size_t p = 0; p < ratios.size(); ++p) {
        const auto& seg = parsed.segments[nurbs.sourceSegmentIndices[p]];
        if (seg.segmentLength > 1e-9 && seg.extrusionDelta != 0.0)
            ratios[p] = seg.extrusionDelta / seg.segmentLength;
    }

    MotionPlanner::KinematicLimits<3, double> L{};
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

    MotionPlanner::PathAdapter<3, double> path(nurbs.path);
    if (!nurbs.feedRates.empty()) path.setSegmentVelocityLimits(nurbs.feedRates);
    path.computeCornerVelocities(0.05, L.path.maxCentripetalAcceleration);

    mpa::ParetoTimeEnergyOptimalVelocityPlanner<3, double> planner(L, {});
    auto profile = planner.computeProfile(path, 100.0, 0.0, 0.0, 4000);
    if (!profile || profile->totalTime() <= 0.0) {
        t.failedAt = std::string("profile: ") + planner.failureReason();
        return t;
    }
    t.wss = planner.weightedSource();
    t.ext = std::make_unique<mpx::ExtrusionTrajectory<3, double>>(*t.wss, ratios);
    t.totalTime = t.ext->totalTime();
    t.filamentArea = M_PI * filamentDiameterMm * filamentDiameterMm / 4.0;
    t.ok = true;
    return t;
}

/**Demanded flow q_dem(t) [mm^3/s] and filament velocity v_dem(t) [mm/s]. */
std::vector<double> demandedFlow(const Traj& tr, double dt) {
    const size_t n = static_cast<size_t>(tr.totalTime / dt) + 2;
    std::vector<double> q(n);
    for (size_t i = 0; i < n; ++i)
        q[i] = tr.ext->extruderVelocityAtTime(i * dt) * tr.filamentArea;
    return q;
}

// ============================================================================
// Closed-loop evaluation
// ============================================================================

struct FlowErr {
    double l1 = 0.0, under = 0.0, over = 0.0;
    double totalQOut = 0.0, totalQDem = 0.0;
};

FlowErr evalCommands(const PlantFactory& factory,
                     const std::vector<double>& vCmd,   // mm/s per sample
                     const Traj& tr, double dt,
                     double heaterFrac,
                     const Sim::StateVector& chargedState) {
    const double totalT = tr.totalTime + 0.4;
    auto fn = [&](double t) -> Sim::StateVector {
        const size_t i = std::min<size_t>(
            static_cast<size_t>(t / dt), vCmd.size() - 1);
        return {vCmd[i], heaterFrac};
    };
    auto rec = runPlant(factory, fn, dt, totalT, chargedState);

    FlowErr fe;
    for (size_t k = 0; k < rec.outputs.size(); ++k) {
        const double t = std::min(rec.times[k], tr.totalTime);
        const double qDem = tr.ext->extruderVelocityAtTime(t) * tr.filamentArea;
        const double qOut = rec.outputs[k][1];
        fe.l1 += std::abs(qOut - qDem) * dt;
        fe.totalQOut += qOut * dt;
        fe.totalQDem += qDem * dt;
        if (qDem > 1e-6) fe.under += std::max(0.0, qDem - qOut) * dt;
        else fe.over += std::max(0.0, qOut) * dt;
    }
    return fe;
}

/**Charge the pressure state by holding a mid-range flow for 2 s. */
Sim::StateVector chargedState(const PlantFactory& factory,
                              double vHoldMmS, double heaterFrac) {
    auto rec = runPlant(factory,
        [&](double) -> Sim::StateVector { return {vHoldMmS, heaterFrac}; },
        0.001, 2.0);
    return rec.states.empty() ? Sim::StateVector{} : rec.states.back();
}

// ============================================================================
// LUT builders
// ============================================================================

struct Lut {
    std::vector<double> opQ;      // scheduling values (mm^3/s)
    std::vector<Arx1> models;
};

/**Identify ARX models at flow operating points q_i [mm^3/s]. */
Lut identifyFlowLut(const PlantFactory& factory, double filamentAreaMm2,
                    const std::vector<double>& opQMm3S,
                    double heaterFrac) {
    Lut lut;
    lut.opQ = opQMm3S;
    for (double q : opQMm3S) {
        const double uOp = q / filamentAreaMm2;
        lut.models.push_back(identifyArx1(factory, uOp, heaterFrac));
    }
    return lut;
}

std::vector<double> arxDeconvolve(const Lut& lut, const Traj& tr, double dt,
                                  int na = 1) {
    xtr::ARXLPVInverseFilter filt(na, 0);
    for (size_t i = 0; i < lut.opQ.size(); ++i) {
        // ARX polynomial coefficient is MINUS the recursion gain:
        // y[k] = a1*y[k-1] + b0*u[k]  <=>  (1 - a1 z^-1) y = b0 u.
        filt.addModelPoint(lut.opQ[i], {-lut.models[i].a1},
                           {lut.models[i].b0}, lut.models[i].delay);
    }
    const auto qDem = demandedFlow(tr, dt);
    auto x = filt.process(qDem, qDem);   // schedule on demanded flow
    // Clamp to sane extruder velocity.
    for (auto& v : x) v = std::clamp(v, -2.0, 60.0);
    return x;
}

std::vector<double> overlapAddDeconvolve(const Lut& lut, const Traj& tr,
                                         double dt) {
    xtr::OverlapAddLPVParams params;
    params.blockSize = 1024;
    params.overlapRatio = 0.5;
    params.lambda = 1e-6;
    xtr::OverlapAddLPVDeconvolver lpv(params);
    for (size_t i = 0; i < lut.opQ.size(); ++i)
        lpv.addOperatingPoint(lut.opQ[i],
            impulseFromArx(lut.models[i], 0.001, 1.5));
    const auto qDem = demandedFlow(tr, dt);
    auto x = lpv.deconvolve(qDem, qDem);
    x.resize(qDem.size(), 0.0);
    for (auto& v : x) v = std::clamp(v, -2.0, 60.0);
    return x;
}

} // namespace

// ============================================================================
// Tests
// ============================================================================

TEST(LpvDeconvPlant, CrossWlfSteadyStateSanity) {
    CrossWlfMeltZone proto;
    auto fn = [&](double t) -> Sim::StateVector {
        return {t < 0.2 ? 0.0 : 10.0, kHeater210};
    };
    auto rec = runPlant([&] { return std::make_shared<CrossWlfMeltZone>(proto); },
                        fn, 0.001, 3.0);
    ASSERT_GT(rec.outputs.size(), 500u);
    const double qIn = 10.0 * proto.filamentAreaMm2();
    EXPECT_NEAR(rec.outputs.back()[1], qIn, qIn * 0.03)
        << "CrossWLF steady flow " << rec.outputs.back()[1];
    std::cout << "CrossWLF P_ss=" << rec.outputs.back()[0] << " MPa, T="
              << rec.outputs.back()[2] << " C\n";
}

TEST(LpvDeconvPlant, ArxLpvBeatsBaselineOnPowerLaw) {
    auto tr = buildTrajectory();
    ASSERT_TRUE(tr.ok) << tr.failedAt;
    const double dt = 0.001;
    const double A = tr.filamentArea;

    Sim::ExtruderMeltZone proto;
    proto.applyPreset(1);  // PowerLaw n=0.4
    PlantFactory factory = [&] {
        Sim::ExtruderMeltZone p; p.applyPreset(1);
        return std::make_shared<Sim::ExtruderMeltZone>(p);
    };

    // Operating points spanning the demanded flow range.
    const std::vector<double> opQ = {4.0, 12.0, 25.0, 50.0};
    auto lut = identifyFlowLut(factory, A, opQ, kHeater210);
    for (size_t i = 0; i < lut.models.size(); ++i)
        std::cout << "opQ=" << opQ[i] << " a1=" << lut.models[i].a1
                  << " b0=" << lut.models[i].b0 << " d=" << lut.models[i].delay
                  << " sse=" << lut.models[i].sse << "\n";

    const auto qDem = demandedFlow(tr, dt);
    std::vector<double> vBase(qDem.size());
    for (size_t i = 0; i < qDem.size(); ++i) vBase[i] = qDem[i] / A;

    auto state0 = chargedState(factory, 8.0, kHeater210);
    const auto feBase = evalCommands(factory, vBase, tr, dt, kHeater210, state0);
    const auto vComp = arxDeconvolve(lut, tr, dt);
    const auto feComp = evalCommands(factory, vComp, tr, dt, kHeater210, state0);

    std::cout << "baseline l1=" << feBase.l1 << " comp l1=" << feComp.l1 << "\n";
    EXPECT_LT(feComp.l1, 0.6 * feBase.l1)
        << "ARX-LPV l1 " << feComp.l1 << " vs baseline " << feBase.l1;
}

TEST(LpvDeconvPlant, ArxLpvBeatsBaselineOnCrossWlf) {
    auto tr = buildTrajectory();
    ASSERT_TRUE(tr.ok) << tr.failedAt;
    const double dt = 0.001;
    const double A = tr.filamentArea;

    CrossWlfMeltZone proto;
    PlantFactory factory = [&] {
        return std::make_shared<CrossWlfMeltZone>(proto);
    };

    const std::vector<double> opQ = {4.0, 12.0, 25.0, 50.0};
    auto lut = identifyFlowLut(factory, A, opQ, kHeater210);
    for (size_t i = 0; i < lut.models.size(); ++i)
        std::cout << "opQ=" << opQ[i] << " a1=" << lut.models[i].a1
                  << " b0=" << lut.models[i].b0 << " d=" << lut.models[i].delay
                  << " sse=" << lut.models[i].sse << "\n";

    const auto qDem = demandedFlow(tr, dt);
    std::vector<double> vBase(qDem.size());
    for (size_t i = 0; i < qDem.size(); ++i) vBase[i] = qDem[i] / A;

    auto state0 = chargedState(factory, 8.0, kHeater210);
    const auto feBase = evalCommands(factory, vBase, tr, dt, kHeater210, state0);
    const auto vComp = arxDeconvolve(lut, tr, dt);
    const auto feComp = evalCommands(factory, vComp, tr, dt, kHeater210, state0);

    std::cout << "baseline l1=" << feBase.l1 << " comp l1=" << feComp.l1 << "\n";
    EXPECT_LT(feComp.l1, 0.6 * feBase.l1)
        << "ARX-LPV(CrossWLF) l1 " << feComp.l1 << " vs " << feBase.l1;
}

TEST(LpvDeconvPlant, OverlapAddLpvBeatsBaselineOnCrossWlf) {
    auto tr = buildTrajectory();
    ASSERT_TRUE(tr.ok) << tr.failedAt;
    const double dt = 0.001;
    const double A = tr.filamentArea;

    CrossWlfMeltZone proto;
    PlantFactory factory = [&] {
        return std::make_shared<CrossWlfMeltZone>(proto);
    };

    const std::vector<double> opQ = {4.0, 12.0, 25.0, 50.0};
    auto lut = identifyFlowLut(factory, A, opQ, kHeater210);

    const auto qDem = demandedFlow(tr, dt);
    std::vector<double> vBase(qDem.size());
    for (size_t i = 0; i < qDem.size(); ++i) vBase[i] = qDem[i] / A;

    auto state0 = chargedState(factory, 8.0, kHeater210);
    const auto feBase = evalCommands(factory, vBase, tr, dt, kHeater210, state0);
    const auto vComp = overlapAddDeconvolve(lut, tr, dt);
    const auto feComp = evalCommands(factory, vComp, tr, dt, kHeater210, state0);

    std::cout << "OA baseline l1=" << feBase.l1 << " comp l1=" << feComp.l1 << "\n";
    EXPECT_LT(feComp.l1, 0.7 * feBase.l1)
        << "OverlapAdd l1 " << feComp.l1 << " vs " << feBase.l1;
}

TEST(LpvDeconvPlant, NewtonianTunedDegradesOnCrossWlf) {
    // Model-mismatch study: LUT identified on the Newtonian plant, applied
    // to the Cross-WLF plant. Must still beat raw baseline somewhat but be
    // measurably worse than the matched Cross-WLF LUT.
    auto tr = buildTrajectory();
    ASSERT_TRUE(tr.ok) << tr.failedAt;
    const double dt = 0.001;
    const double A = tr.filamentArea;

    Sim::ExtruderMeltZone newtonProto;
    newtonProto.applyPreset(0);
    PlantFactory newtonFactory = [&] {
        Sim::ExtruderMeltZone p; p.applyPreset(0);
        return std::make_shared<Sim::ExtruderMeltZone>(p);
    };
    CrossWlfMeltZone cwProto;
    PlantFactory cwFactory = [&] {
        return std::make_shared<CrossWlfMeltZone>(cwProto);
    };

    const std::vector<double> opQ = {4.0, 12.0, 25.0, 50.0};
    auto lutNewtonian = identifyFlowLut(newtonFactory, A, opQ, kHeater210);
    auto lutCrossWlf = identifyFlowLut(cwFactory, A, opQ, kHeater210);

    const auto qDem = demandedFlow(tr, dt);
    std::vector<double> vBase(qDem.size());
    for (size_t i = 0; i < qDem.size(); ++i) vBase[i] = qDem[i] / A;

    auto state0 = chargedState(cwFactory, 8.0, kHeater210);
    const auto feBase = evalCommands(cwFactory, vBase, tr, dt, kHeater210, state0);
    const auto vMis = arxDeconvolve(lutNewtonian, tr, dt);
    const auto feMis = evalCommands(cwFactory, vMis, tr, dt, kHeater210, state0);
    const auto vMat = arxDeconvolve(lutCrossWlf, tr, dt);
    const auto feMat = evalCommands(cwFactory, vMat, tr, dt, kHeater210, state0);

    std::cout << "crosswlf base=" << feBase.l1 << " mismatched=" << feMis.l1
              << " matched=" << feMat.l1 << "\n";
    EXPECT_LT(feMis.l1, feBase.l1)
        << "even mismatched tuning should help vs baseline";
    EXPECT_GT(feMis.l1, feMat.l1 * 1.5)
        << "matched LUT should be clearly better than mismatched";
}

TEST(LpvDeconvPlant, TemperatureTransientScheduling) {
    // Cross-WLF viscosity depends on melt temperature. Schedule the LPV
    // filter on the *predicted* melt-temperature trajectory while the
    // heater fraction steps mid-print.
    auto tr = buildTrajectory();
    ASSERT_TRUE(tr.ok) << tr.failedAt;
    const double dt = 0.001;
    const double A = tr.filamentArea;

    CrossWlfMeltZone proto;
    PlantFactory factory = [&] {
        return std::make_shared<CrossWlfMeltZone>(proto);
    };

    // LUT indexed by melt temperature at fixed mid-range flow.
    const double uMid = 10.0;  // mm/s ~ 24 mm^3/s
    const std::vector<double> opT = {205.0, 210.0, 215.0};
    Lut lut;
    lut.opQ = opT;  // reuse opQ slot as scheduling values (temperature)
    for (double T : opT) {
        const double hf = heaterForTemp(T, proto);
        // Initial state at (P=0, T=T_op); PRBS identification as usual.
        Sim::StateVector x0 = {0.0, T};
        lut.models.push_back(identifyArx1(factory, uMid, hf, x0));
    }
    for (size_t i = 0; i < lut.models.size(); ++i)
        std::cout << "T=" << opT[i] << " a1=" << lut.models[i].a1
                  << " b0=" << lut.models[i].b0 << " d=" << lut.models[i].delay
                  << " sse=" << lut.models[i].sse << "\n";

    // Heater profile: 210 C hold, drop to ~205 C hold halfway.
    const double tSwitch = tr.totalTime * 0.5;
    auto heaterFn = [&](double t) {
        return t < tSwitch ? kHeater210 : heaterForTemp(205.0, proto);
    };

    // Predicted melt temperature (thermal channel is decoupled first-order).
    const double pmax = proto.getParameter("heaterPowerMaxW");
    const double eta = proto.getParameter("heaterEfficiency");
    const double hLoss = proto.getParameter("heatLossCoeffWK");
    const double cTh = proto.getParameter("meltHeatCapacityJK");
    const double tAmb = proto.getParameter("ambientTempC");
    const size_t n = static_cast<size_t>(tr.totalTime / dt) + 2;
    std::vector<double> tPred(n), pSched(n), yTgt(n), vBase(n);
    {
        double T = 210.0;
        const auto qDem = demandedFlow(tr, dt);
        for (size_t i = 0; i < n; ++i) {
            const double t = i * dt;
            const double qHeat = heaterFn(t) * pmax * eta;
            const double qLoss = hLoss * (T - tAmb);
            T += (qHeat - qLoss) / cTh * dt;
            tPred[i] = T;
            pSched[i] = T;
            yTgt[i] = qDem[std::min(i, qDem.size() - 1)];
            vBase[i] = yTgt[i] / A;
        }
    }

    xtr::ARXLPVInverseFilter filt(1, 0);
    for (size_t i = 0; i < lut.opQ.size(); ++i)
        filt.addModelPoint(lut.opQ[i], {-lut.models[i].a1},
                           {lut.models[i].b0}, lut.models[i].delay);
    auto vComp = filt.process(yTgt, pSched);
    for (auto& v : vComp) v = std::clamp(v, -2.0, 60.0);

    // evalCommands uses constant heater — extend inline for the profile.
    auto evalHeater = [&](const std::vector<double>& vCmd) {
        const double totalT = tr.totalTime + 0.4;
        auto fn = [&](double t) -> Sim::StateVector {
            const size_t i = std::min<size_t>(
                static_cast<size_t>(t / dt), vCmd.size() - 1);
            return {vCmd[i], heaterFn(t)};
        };
        auto state0 = chargedState(factory, 8.0, kHeater210);
        auto rec = runPlant(factory, fn, dt, totalT, state0);
        FlowErr fe;
        for (size_t k = 0; k < rec.outputs.size(); ++k) {
            const double t = std::min(rec.times[k], tr.totalTime);
            const double qDem = tr.ext->extruderVelocityAtTime(t) * A;
            const double qOut = rec.outputs[k][1];
            fe.l1 += std::abs(qOut - qDem) * dt;
        }
        return fe;
    };

    const auto feBase = evalHeater(vBase);
    const auto feComp = evalHeater(vComp);
    std::cout << "temp-transient base l1=" << feBase.l1
              << " comp l1=" << feComp.l1 << "\n";
    EXPECT_LT(feComp.l1, 0.7 * feBase.l1)
        << "temp-scheduled LPV l1 " << feComp.l1 << " vs " << feBase.l1;
}
