/**
 * @file AnalyticTrajectories.hpp
 * @brief Analytic (tau-parametrized) trajectory evaluators for machine tests.
 *
 * Servo Magician (see ServoMagigianPlan.md §2.0) needs trajectories that can
 * be evaluated at an arbitrary normalized parameter tau in [0,1] instead of
 * pre-baked sample vectors, so that a tether::motion::TrajectoryClock can
 * scale time (speed override / stall freeze) without touching geometry.
 *
 * The math is ported from MachineTesterTrajectory.cpp so results match the
 * offline LiveTune MachineTester within sampling tolerance; MachineTester
 * itself is expected to migrate onto these evaluators (parity tests pin the
 * equivalence until then).
 *
 * Positions/velocities are in machine space (mm, mm/s), indexed by axis
 * (0..8, same convention as PositionSample). Only axes in axisMask() are
 * driven; all other slots are written as zero.
 */
#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include "tether/livetune/MachineTester.hpp"

namespace LiveTune {

/// Peak velocity/acceleration estimates over the whole trajectory,
/// computed by dense tau-sampling at validation/arm time (not per tick).
/// Indexed by machine axis (0..8), matching evaluate() output.
struct TrajectoryPeaks {
    std::array<double, 9> peakVelMmPerSec{};
    std::array<double, 9> peakAccelMmPerSec2{};
};

class AnalyticTrajectory {
public:
    virtual ~AnalyticTrajectory() = default;

    /// Total duration of one full trajectory in seconds (tau: 0 -> 1).
    virtual double durationSec() const = 0;

    /// Bitmask of driven axes: bit i set <=> axis i receives a target.
    virtual uint16_t axisMask() const = 0;

    /**
     * @brief Evaluate the trajectory at normalized parameter tau.
     * @param tau    Normalized parameter, clamped to [0,1].
     * @param posMm  Output: machine-space positions (mm), size >= 9.
     * @param velMmPerSec Output: machine-space velocities (mm/s), size >= 9.
     */
    virtual void evaluate(double tau,
                          std::array<double, 9>& posMm,
                          std::array<double, 9>& velMmPerSec) const = 0;

    /**
     * @brief Estimate peak velocity and acceleration per axis by sampling.
     * Acceleration is a centered finite difference of the analytic velocity.
     * Call once at validation/arm time — O(samples) evaluations.
     */
    TrajectoryPeaks estimatePeaks(int samples = 4096) const;
};

/**
 * @brief Build an analytic trajectory from a single-axis test config.
 * Returns nullptr for unknown/degenerate configs (e.g. zero amplitude with
 * zero velocity). Never throws.
 */
std::unique_ptr<AnalyticTrajectory> makeAnalyticTrajectory(
    const SingleAxisTestConfig& config);

/**
 * @brief Build an analytic trajectory from a multi-axis test config.
 * Returns nullptr for unknown types (e.g. DiagonalBox is analytic-only; see
 * .cpp) or degenerate geometry. Never throws.
 */
std::unique_ptr<AnalyticTrajectory> makeAnalyticTrajectory(
    const MultiAxisTestConfig& config);

} // namespace LiveTune
