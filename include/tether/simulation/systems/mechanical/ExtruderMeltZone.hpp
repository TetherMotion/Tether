#pragma once

/**
 * @file ExtruderMeltZone.hpp
 * @brief FDM extruder melt-zone plant: filament feed -> nozzle pressure,
 *        volumetric flow and melt temperature.
 *
 * Model (hydraulic-capacitance + power-law nozzle):
 *
 *   Q_in(t)  = v_e(t) · A_filament                     [mm^3/s]
 *   Q_out(t) = K_q · P(t)^(1/n)                        [mm^3/s]
 *   dP/dt    = (Q_in - Q_out) / C_melt                 [Pa/s]
 *   dT/dt    = (u_heater·P_max·eta - h_loss·(T - T_amb)) / C_th   [K/s]
 *
 * where C_melt = beta·V_m is the melt compressibility volume, K_q the
 * nozzle conductance, n the power-law flow index (n = 1 -> Newtonian,
 * Q_out = K_q·P), and the thermal channel is a first-order heater with
 * linear losses. Viscous (shear) heating is neglected — documented
 * limitation; Cross-WLF temperature/shear dependence is added on top of
 * this plant in issue #50.
 *
 * States:  [P (Pa), T_melt (degC)]
 * Inputs:  [v_e (filament velocity mm/s), heaterPower (0..1 fraction)]
 * Outputs: [P_MPa, Q_out (mm^3/s), T_melt (degC)]
 *
 * Pressure-advance relation: for the Newtonian case the small-signal
 * melt-zone time constant is tau = C_melt / K_q, which equals the
 * pressure-advance time the feedforward must supply.
 */

#include "../../DynamicalSystem.hpp"

namespace Simulation {

class ExtruderMeltZone : public ParametricSystem {
public:
    ExtruderMeltZone();

    const char* name() const override { return "ExtruderMeltZone"; }
    const char* description() const override {
        return "FDM melt zone: pressure compliance + power-law nozzle + "
               "first-order heater (filament velocity -> pressure/flow/temp)";
    }
    SystemCategory category() const override {
        return SystemCategory::FluidHydraulic;
    }
    int systemId() const override { return 71; }
    int stateDim() const override { return 2; }   // [P Pa, T degC]
    int inputDim() const override { return 2; }   // [v_e mm/s, heater 0..1]
    int outputDim() const override { return 3; }  // [P MPa, Q_out, T]

    StateVector dynamics(double t, const StateVector& state,
                         const StateVector& input) const override;
    StateVector output(double t, const StateVector& state,
                       const StateVector& input) const override;
    StateVector defaultInitialState() const override;

    std::vector<ParamDescriptor> parameterDescriptors() const override;
    std::vector<Preset> presets() const override;
    void applyPreset(int index) override;

    std::vector<std::string> stateNames() const override {
        return {"pressure_Pa", "meltTemp_C"};
    }
    std::vector<std::string> outputNames() const override {
        return {"pressure_MPa", "flowOut_mm3_per_s", "meltTemp_C"};
    }
    std::vector<std::string> inputNames() const override {
        return {"extruderVelocity_mm_per_s", "heaterPower_fraction"};
    }

    /**Filament cross-sectional area [mm^2] from filamentDiameterMm. */
    double filamentAreaMm2() const;

    /**Nozzle outflow law Q_out = K_q · P^(1/n) at pressure P [Pa]. */
    double nozzleOutflow(double pressurePa) const;

    /**
     * Temperature-aware nozzle outflow [mm^3/s]. The base implementation
     * ignores melt temperature; subclasses may override to inject
     * temperature/shear-dependent rheology (e.g. Cross-WLF pipe flow).
     * @param pressurePa Melt-zone pressure [Pa].
     * @param meltTempC  Melt temperature [degC] (state[1]).
     */
    virtual double nozzleOutflow(double pressurePa, double meltTempC) const;

    /**Small-signal melt-zone time constant tau = C_melt / (dQ/dP) [s],
     *  evaluated at the current operating pressure estimate. */
    double meltZoneTimeConstant(double pressurePa) const;
};

} // namespace Simulation
