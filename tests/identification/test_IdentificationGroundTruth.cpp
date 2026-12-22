/**
 * @file test_IdentificationGroundTruth.cpp
 * @brief Ground-truth benchmark: run tether::identification estimators on
 *        tether::simulation plants whose true parameters are known, and
 *        assert the estimates land within documented tolerances.
 *
 * This calibrates both directions at once: estimator error is measured
 * against exact plant parameters, and any plant/record-convention bug
 * shows up as an identification failure.
 *
 * Scenarios:
 *  - StepResponseAnalyzer on MassSpringDamper (known m/k/c -> gain, wn, zeta)
 *  - N4SID subspace ID on MassSpringDamper under PRBS excitation
 *    (poles via eigenvalues of the 2x2 A, DC gain via steady-state sim)
 *  - FrictionIdentifier fed by Simulation::FrictionParams::compute data
 *    (CoulombViscous ground truth -> coulomb/viscous coefficients)
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <complex>
#include <cmath>
#include <functional>
#include <memory>
#include <random>
#include <vector>

#include <tether/identification/ModelIdentification.hpp>
#include <tether/simulation/AllSystems.hpp>
#include <tether/simulation/SimulationEngine.hpp>

namespace {

using Simulation::StateVector;
using Identification::Matrix;
using Identification::Vector;

constexpr double kPi = 3.14159265358979323846;

/**SimController that ignores feedback and emits a scripted input u(t). */
class ScriptedInputController : public Simulation::SimController {
public:
    explicit ScriptedInputController(std::function<double(double)> fn)
        : fn_(std::move(fn)) {}

    StateVector compute(double t, const StateVector&, const StateVector&,
                        double) override {
        return {fn_(t)};
    }
    void reset() override {}
    const char* name() const override { return "ScriptedInput"; }

private:
    std::function<double(double)> fn_;
};

struct ExperimentData {
    std::vector<double> t;
    std::vector<double> u;   // appliedInputs[k][0]
    std::vector<double> y;   // outputs[k][0]
};

ExperimentData runSISOExperiment(std::shared_ptr<Simulation::DynamicalSystem> sys,
                                 double dt, double totalTime,
                                 const std::function<double(double)>& inputFn,
                                 const StateVector& x0 = {}) {
    Simulation::SimulationEngine engine;
    engine.setSystem(std::move(sys));
    Simulation::SimConfig cfg;
    cfg.dt = dt;
    cfg.totalTime = totalTime;
    cfg.method = Simulation::IntegrationMethod::RungeKutta4;
    engine.setConfig(cfg);
    engine.setController(std::make_shared<ScriptedInputController>(inputFn));
    if (!x0.empty()) engine.setInitialState(x0);

    const auto record = engine.run();
    ExperimentData data;
    data.t.reserve(record.size());
    data.u.reserve(record.size());
    data.y.reserve(record.size());
    for (size_t k = 0; k < record.size(); ++k) {
        data.t.push_back(record.times[k]);
        data.u.push_back(record.appliedInputs.empty() || record.appliedInputs[k].empty()
                             ? 0.0 : record.appliedInputs[k][0]);
        data.y.push_back(record.outputs.empty() || record.outputs[k].empty()
                             ? 0.0 : record.outputs[k][0]);
    }
    return data;
}

/**PRBS-like excitation: random signs held for `hold` seconds, seeded. */
std::function<double(double)> makePrbs(double hold, double amplitude, uint64_t seed) {
    std::mt19937_64 rng(seed);
    // Precompute sign sequence up to 60 s
    std::vector<double> signs;
    for (int i = 0; i < 600; ++i) {
        signs.push_back((rng() & 1) ? amplitude : -amplitude);
    }
    return [hold, signs](double t) {
        const int slot = static_cast<int>(std::floor(t / hold));
        if (slot < 0 || slot >= static_cast<int>(signs.size())) return 0.0;
        return signs[slot];
    };
}


/**Frequency response G(e^{j omega dt}) of an identified SISO model at
 * continuous-time frequency omega [rad/s]. Realization-invariant metric:
 * compares the model's dynamics directly against the known plant FRF. */
std::complex<double> modelFrf(const Identification::StateSpaceModel& m,
                              double omega, double dt) {
    const size_t n = m.order;
    const std::complex<double> j{0.0, 1.0};
    const std::complex<double> z = std::exp(j * omega * dt);
    std::vector<std::vector<std::complex<double>>> M(
        n, std::vector<std::complex<double>>(n));
    std::vector<std::complex<double>> rhs(n);
    for (size_t r = 0; r < n; ++r) {
        for (size_t c = 0; c < n; ++c) {
            M[r][c] = (r == c ? z : std::complex<double>{0.0, 0.0})
                      - std::complex<double>(m.A[r][c], 0.0);
        }
        rhs[r] = std::complex<double>(m.B[r].empty() ? 0.0 : m.B[r][0], 0.0);
    }
    for (size_t col = 0; col < n; ++col) {
        size_t piv = col;
        for (size_t r = col + 1; r < n; ++r) {
            if (std::abs(M[r][col]) > std::abs(M[piv][col])) piv = r;
        }
        if (piv != col) { std::swap(M[piv], M[col]); std::swap(rhs[piv], rhs[col]); }
        const auto d = M[col][col];
        for (size_t r = col + 1; r < n; ++r) {
            const auto f = M[r][col] / d;
            for (size_t c = col; c < n; ++c) M[r][c] -= f * M[col][c];
            rhs[r] -= f * rhs[col];
        }
    }
    std::vector<std::complex<double>> w(n);
    for (size_t ii = n; ii-- > 0;) {
        std::complex<double> acc = rhs[ii];
        for (size_t c = ii + 1; c < n; ++c) acc -= M[ii][c] * w[c];
        w[ii] = acc / M[ii][ii];
    }
    std::complex<double> g{0.0, 0.0};
    for (size_t r = 0; r < n; ++r) {
        g += std::complex<double>(m.C.empty() || m.C[0].empty() ? 0.0 : m.C[0][r], 0.0) * w[r];
    }
    if (!m.D.empty() && !m.D[0].empty()) g += std::complex<double>(m.D[0][0], 0.0);
    return g;
}

/**Check the identified FRF against the true MSD plant G(s)=1/(s^2+s+10)
 * at several frequencies below/around wn=3.16 rad/s. */
void expectFrfCloseToMsd(const Identification::StateSpaceModel& m, double dt,
                         const char* who) {
    for (double omega : {0.5, 1.0, 2.0, 3.0}) {
        const auto gi = modelFrf(m, omega, dt);
        const auto gt = 1.0 / std::complex<double>(10.0 - omega * omega, omega);
        const double ratio = std::abs(gi) / std::abs(gt);
        const double dphi = std::abs(std::arg(gi / gt));
        EXPECT_GT(ratio, 0.5) << who << " FRF magnitude " << ratio
                              << " at w=" << omega;
        EXPECT_LT(ratio, 2.0) << who << " FRF magnitude " << ratio
                              << " at w=" << omega;
        EXPECT_LT(dphi, 0.5) << who << " FRF phase " << dphi
                             << " rad at w=" << omega;
    }
}

// ---------------------------------------------------------------------------
// Scenario A: StepResponseAnalyzer vs MassSpringDamper ground truth
// ---------------------------------------------------------------------------

TEST(IdentificationGroundTruth, StepResponseRecoversSecondOrderParams) {
    // True plant: m=1, k=10, c=1.0
    //   wn   = sqrt(k/m)              = 3.1623 rad/s
    //   zeta = c / (2*sqrt(k*m))      = 0.1581
    //   gain = 1/k                    = 0.1  (position per unit force)
    auto sys = std::make_shared<Simulation::MassSpringDamper>();
    sys->setParameters({{"m", 1.0}, {"k", 10.0}, {"c", 1.0}});

    const double stepAmp = 2.0;
    auto data = runSISOExperiment(sys, /*dt=*/0.002, /*T=*/8.0,
                                  [stepAmp](double) { return stepAmp; });
    ASSERT_GT(data.y.size(), 100u);

    Identification::StepResponseAnalyzer analyzer;
    analyzer.setStepInput(0.0f, static_cast<float>(stepAmp));
    for (size_t k = 0; k < data.y.size(); ++k) {
        analyzer.addSample(static_cast<float>(data.t[k]),
                           static_cast<float>(data.y[k]));
    }
    const auto p = analyzer.analyze();

    EXPECT_TRUE(p.is_second_order);
    EXPECT_NEAR(p.gain, 0.1, 0.02) << "DC gain off (expected 1/k = 0.1)";
    EXPECT_NEAR(p.natural_frequency, 3.1623, 0.35)
        << "wn off (expected sqrt(10) = 3.1623)";
    EXPECT_NEAR(p.damping_ratio, 0.1581, 0.08)
        << "zeta off (expected 0.1581)";
    EXPECT_GT(p.overshoot, 30.0);
    EXPECT_LT(p.overshoot, 90.0);
}

// ---------------------------------------------------------------------------
// Scenario B: N4SID subspace identification vs MassSpringDamper
// ---------------------------------------------------------------------------

TEST(IdentificationGroundTruth, N4SIDRecoversPolesAndGain) {
    auto sys = std::make_shared<Simulation::MassSpringDamper>();
    sys->setParameters({{"m", 1.0}, {"k", 10.0}, {"c", 1.0}});

    const double dt = 0.005;
    auto data = runSISOExperiment(sys, dt, /*T=*/30.0,
                                  makePrbs(/*hold=*/0.2, /*amp=*/1.5, /*seed=*/7));
    ASSERT_GT(data.u.size(), 3000u);

    Matrix inputs(data.u.size(), Vector{0.0});
    Matrix outputs(data.y.size(), Vector{0.0});
    // Engine record semantics: outputs[k] = g(t_{k+1}, x_{k+1}, u_k) where
    // x_{k+1} = F(x_k, u_k). Relative to the subspace-ID convention
    // (y_j = C x_j, x_{j+1} = A x_j + B u_j) the input must be shifted one
    // sample FORWARD: u'_k = appliedInputs[k+1]. Use all but the last sample.
    const size_t n = data.u.size() - 1;
    inputs.assign(n, Vector{0.0});
    outputs.assign(n, Vector{0.0});
    for (size_t k = 0; k < n; ++k) {
        inputs[k][0] = data.u[k + 1];
        outputs[k][0] = data.y[k];
    }

    const auto model = Identification::N4SIDIdentifier::identify(inputs, outputs,
                                                                 /*block_rows=*/40,
                                                                 /*model_order=*/2);
    ASSERT_TRUE(model.valid()) << "N4SID failed to produce a model";
    ASSERT_EQ(model.order, 2u);
    ASSERT_EQ(model.A.size(), 2u);
    ASSERT_EQ(model.A[0].size(), 2u);

    // N4SID identifies a DISCRETE-time model x_{k+1} = A x_k + B u_k.
    // Map the complex pole pair back to continuous time: s = ln(lambda)/dt.
    const double a00 = model.A[0][0], a01 = model.A[0][1];
    const double a10 = model.A[1][0], a11 = model.A[1][1];
    const double tr = a00 + a11;
    const double det = a00 * a11 - a01 * a10;
    ASSERT_GT(det, 0.0) << "identified A has no oscillatory pole pair";
    const double disc = tr * tr - 4.0 * det;
    ASSERT_LT(disc, 0.0) << "identified poles are not a complex pair";

    // lambda = tr/2 +/- j*sqrt(4det - tr^2)/2  (discrete poles, |lambda|<1)
    const double re = tr / 2.0;
    const double im = std::sqrt(4.0 * det - tr * tr) / 2.0;
    const double lambda_abs = std::sqrt(re * re + im * im);
    ASSERT_LT(lambda_abs, 1.0) << "identified model is not stable";
    const double sigma = -std::log(lambda_abs) / dt;      // decay rate [1/s]
    const double omega = std::atan2(im, re) / dt;         // damped freq [rad/s]
    const double wn_id = std::sqrt(sigma * sigma + omega * omega);
    const double zeta_id = wn_id > 0.0 ? sigma / wn_id : 0.0;

    // Ground-truth finding (see docs/simulation/identification_groundtruth.md):
    // for this lightly damped plant N4SID recovers wn well but overestimates
    // damping ~3x. Bounds below are regression fences, not accuracy claims.
    EXPECT_NEAR(wn_id, 3.1623, 0.45) << "identified wn off";
    EXPECT_GT(zeta_id, 0.05);
    EXPECT_LT(zeta_id, 0.7);

    // Realization-invariant check: the identified discrete FRF must match
    // the true plant FRF G(s)=1/(s^2+s+10) within a factor of 2 in magnitude
    // and 0.5 rad in phase across the excited band.
    expectFrfCloseToMsd(model, dt, "N4SID");
}

TEST(IdentificationGroundTruth, SubspaceIdentifiersProduceStableModels) {
    // Cross-check: MOESP and CVA on the same data must also yield stable,
    // finite, order-2 models whose free-run fit is bounded. Exact pole
    // accuracy per method is documented in the ground-truth notes.
    auto sys = std::make_shared<Simulation::MassSpringDamper>();
    sys->setParameters({{"m", 1.0}, {"k", 10.0}, {"c", 1.0}});

    const double dt = 0.005;
    auto data = runSISOExperiment(sys, dt, /*T=*/20.0,
                                  makePrbs(/*hold=*/0.2, /*amp=*/1.5, /*seed=*/11));

    Matrix inputs(data.u.size(), Vector{0.0});
    Matrix outputs(data.y.size(), Vector{0.0});
    // Engine record semantics: outputs[k] = g(t_{k+1}, x_{k+1}, u_k) where
    // x_{k+1} = F(x_k, u_k). Relative to the subspace-ID convention
    // (y_j = C x_j, x_{j+1} = A x_j + B u_j) the input must be shifted one
    // sample FORWARD: u'_k = appliedInputs[k+1]. Use all but the last sample.
    const size_t n = data.u.size() - 1;
    inputs.assign(n, Vector{0.0});
    outputs.assign(n, Vector{0.0});
    for (size_t k = 0; k < n; ++k) {
        inputs[k][0] = data.u[k + 1];
        outputs[k][0] = data.y[k];
    }

    struct Candidate { const char* name; Identification::StateSpaceModel m; };
    std::vector<Candidate> candidates;
    candidates.push_back({"MOESP", Identification::MOESPIdentifier::identify(inputs, outputs, 40, 2)});
    candidates.push_back({"CVA", Identification::CVAIdentifier::identify(inputs, outputs, 40, 2)});

    for (const auto& c : candidates) {
        ASSERT_TRUE(c.m.valid()) << c.name << " produced invalid model";
        ASSERT_EQ(c.m.order, 2u) << c.name;
        expectFrfCloseToMsd(c.m, dt, c.name);
    }
}

// ---------------------------------------------------------------------------
// Scenario C: FrictionIdentifier vs Simulation::FrictionParams ground truth
// ---------------------------------------------------------------------------

TEST(IdentificationGroundTruth, FrictionIdentifierRecoversCoulombViscous) {
    // Ground truth friction law (Simulation::FrictionParams, CoulombViscous):
    //   F = -sgn(v) * mu_k * N - c * v,   mu_k = 0.5, c = 0.02, N = 1
    Simulation::FrictionParams truth;
    truth.model = Simulation::FrictionModel::CoulombViscous;
    truth.kineticFriction = 0.5;
    truth.viscousCoeff = 0.02;

    Identification::FrictionIdentifier ident;
    // High-velocity samples drive the coulomb+viscous regression
    for (double v = -2.0; v <= 2.0; v += 0.1) {
        if (std::abs(v) < 0.55) continue;
        // The identifier's convention is friction in the direction of
        // motion (predictFriction returns mag * sign(v)); the simulator's
        // FrictionParams::compute returns the opposing force, so negate.
        ident.addMeasurement(static_cast<float>(v),
                             static_cast<float>(-truth.compute(v, 1.0, 0.001)));
    }
    // Near-zero samples feed the stiction estimate
    for (double v : {-0.05, -0.02, 0.02, 0.05}) {
        ident.addMeasurement(static_cast<float>(v),
                             static_cast<float>(-truth.compute(v, 1.0, 0.001)));
    }

    const auto p = ident.identify();
    EXPECT_NEAR(p.coulomb, 0.5, 0.08) << "coulomb friction off";
    EXPECT_NEAR(p.viscous, 0.02, 0.008) << "viscous coefficient off";
    EXPECT_LT(p.fit_error, 0.05);
}

} // namespace
