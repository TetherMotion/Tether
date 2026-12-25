#include "tether/simulation/systems/mechanical/ExtruderMeltZone.hpp"

#include <algorithm>
#include <cmath>

namespace Simulation {

namespace {
constexpr double kNominalPressurePa = 30.0e6;  // 30 MPa reference pressure
} // namespace

ExtruderMeltZone::ExtruderMeltZone() {
    // Filament / nozzle
    initParam("filamentDiameterMm", 1.75);
    initParam("meltComplianceMm3PerPa", 8.0e-8);  // beta * V_m
    initParam("nozzleConductance", 8.0e-7);       // mm^3/(s*Pa) at n=1
    initParam("flowIndex", 1.0);                  // power-law index n
    // Thermal channel
    initParam("meltHeatCapacityJK", 25.0);
    initParam("heaterPowerMaxW", 60.0);
    initParam("heaterEfficiency", 0.9);
    initParam("heatLossCoeffWK", 0.15);
    initParam("ambientTempC", 25.0);
    initParam("nominalMeltTempC", 210.0);
}

double ExtruderMeltZone::filamentAreaMm2() const {
    const double d = getParameter("filamentDiameterMm");
    return M_PI * d * d / 4.0;
}

double ExtruderMeltZone::nozzleOutflow(double pressurePa) const {
    return nozzleOutflow(pressurePa, getParameter("nominalMeltTempC"));
}

double ExtruderMeltZone::nozzleOutflow(double pressurePa,
                                       double) const {
    if (pressurePa <= 0.0) return 0.0;
    const double n = std::max(0.05, getParameter("flowIndex"));
    const double kq = getParameter("nozzleConductance");
    const double pref = kNominalPressurePa;
    // Normalized power-law nozzle law: Q = K_q * P_ref * (P/P_ref)^(1/n).
    // At P = P_ref the outflow is K_q*P_ref independent of n, so K_q keeps
    // its Newtonian meaning (mm^3/(s*Pa)) and n only reshapes the curve.
    return kq * pref * std::pow(pressurePa / pref, 1.0 / n);
}

double ExtruderMeltZone::meltZoneTimeConstant(double pressurePa) const {
    const double p = std::max(pressurePa, 1.0);
    const double n = std::max(0.05, getParameter("flowIndex"));
    const double kq = getParameter("nozzleConductance");
    const double c = getParameter("meltComplianceMm3PerPa");
    // dQ/dP = K_q * (P/P_ref)^(1/n - 1); tau = C / (dQ/dP).
    const double dqdp = kq * std::pow(p / kNominalPressurePa, 1.0 / n - 1.0);
    return dqdp > 0.0 ? c / dqdp : 0.0;
}

Simulation::StateVector ExtruderMeltZone::dynamics(
    double, const StateVector& state, const StateVector& input) const {
    const double p = state[0];
    const double t = state[1];
    const double vE = input.size() > 0 ? input[0] : 0.0;
    const double heater = input.size() > 1 ? std::clamp(input[1], 0.0, 1.0) : 0.0;

    const double qIn = vE * filamentAreaMm2();
    const double qOut = nozzleOutflow(p, t);
    double dp = (qIn - qOut) / getParameter("meltComplianceMm3PerPa");
    // Pressure is a one-sided state: it cannot go below zero (the nozzle
    // cannot suck melt back). Retraction (v_e < 0) simply vents pressure.
    if (p <= 0.0 && dp < 0.0) dp = 0.0;

    const double qHeat = heater * getParameter("heaterPowerMaxW") *
                         getParameter("heaterEfficiency");
    const double qLoss = getParameter("heatLossCoeffWK") *
                         (t - getParameter("ambientTempC"));
    const double cTh = getParameter("meltHeatCapacityJK");
    const double dt_ = (qHeat - qLoss) / cTh;

    return {dp, dt_};
}

Simulation::StateVector ExtruderMeltZone::output(
    double, const StateVector& state, const StateVector&) const {
    const double p = state[0];
    return {p / 1.0e6, nozzleOutflow(p, state[1]), state[1]};
}

Simulation::StateVector ExtruderMeltZone::defaultInitialState() const {
    return {0.0, getParameter("nominalMeltTempC")};
}

std::vector<ParamDescriptor> ExtruderMeltZone::parameterDescriptors() const {
    return {
        {"filamentDiameterMm", "mm", "Filament diameter", 1.75, 0.5, 5.0, 0.05},
        {"meltComplianceMm3PerPa", "mm3/Pa", "Melt-zone compressibility volume (beta*V_m)", 8.0e-8, 1e-9, 1e-5, 0, true},
        {"nozzleConductance", "mm3/(s*Pa)", "Nozzle conductance K_q at n=1", 8.0e-7, 1e-8, 1e-4, 0, true},
        {"flowIndex", "-", "Power-law flow index n (1 = Newtonian)", 1.0, 0.1, 2.0, 0.05},
        {"meltHeatCapacityJK", "J/K", "Melt-zone thermal capacity", 25.0, 1.0, 200.0, 1.0},
        {"heaterPowerMaxW", "W", "Heater power at fraction 1.0", 60.0, 1.0, 300.0, 1.0},
        {"heaterEfficiency", "-", "Heater electrical->thermal efficiency", 0.9, 0.1, 1.0, 0.05},
        {"heatLossCoeffWK", "W/K", "Linear heat loss to ambient", 0.15, 0.0, 2.0, 0.01},
        {"ambientTempC", "degC", "Ambient temperature", 25.0, 0.0, 60.0, 1.0},
        {"nominalMeltTempC", "degC", "Initial/default melt temperature", 210.0, 150.0, 400.0, 1.0},
    };
}

std::vector<Preset> ExtruderMeltZone::presets() const {
    return {
        {"Newtonian-PLA", "n=1, tau~0.1 s at 30 MPa",
         {{"flowIndex", 1.0}, {"nozzleConductance", 8.0e-7},
          {"meltComplianceMm3PerPa", 8.0e-8}}},
        {"PowerLaw-PLA", "shear-thinning n=0.4",
         {{"flowIndex", 0.4}, {"nozzleConductance", 8.0e-7},
          {"meltComplianceMm3PerPa", 8.0e-8}}},
        {"Stiff-Bowden", "slow melt zone, tau~0.3 s",
         {{"flowIndex", 1.0}, {"nozzleConductance", 8.0e-7},
          {"meltComplianceMm3PerPa", 2.4e-7}}},
    };
}

void ExtruderMeltZone::applyPreset(int index) {
    const auto& ps = presets();
    if (index < 0 || index >= static_cast<int>(ps.size())) return;
    for (const auto& [k, v] : ps[static_cast<size_t>(index)].params)
        setParameter(k, v);
}

} // namespace Simulation
