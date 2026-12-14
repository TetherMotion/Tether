/**
 * @file TrajectoryClock.hpp
 * @brief Trajectory clock — the single point through which all time-driven
 *        motion advance flows.
 *
 * Reusable by any profile-following controller: speed override scales the
 * rate at which trajectory time τ advances, freeze holds τ (and therefore
 * all position targets derived from it) constant while the controller may
 * keep applying torque. The clock itself is policy-free — freeze/resume
 * decisions (stall detection, user pause) belong to the caller.
 */

#pragma once

namespace tether::motion {

class TrajectoryClock {
public:
    /**
     * @brief Reset the clock to τ = 0 with override 1.0, unfrozen.
     */
    void reset();

    /**
     * @brief Advance the clock by dt × override unless frozen.
     * @param dtSeconds Wall-clock interval since the previous advance [s].
     * @return The new τ value.
     */
    double advance(double dtSeconds);

    /**
     * @brief Set the live speed-override factor.
     * @param factor Trajectory-time rate multiplier (e.g. 0.05 = 5 %).
     *        Negative values are rejected (kept at previous value); the
     *        caller is responsible for clamping to machine velocity limits.
     */
    void setOverride(double factor);
    double override() const { return override_; }

    /**
     * @brief Freeze (true) or resume (false) the clock.
     *
     * While frozen, advance() returns the current τ unchanged. Resuming
     * continues from the frozen τ — the clock never moves backwards.
     * @param frozen Whether the clock should hold τ.
     */
    void freeze(bool frozen) { frozen_ = frozen; }
    bool frozen() const { return frozen_; }

    /** @brief Current trajectory time τ [s]. */
    double tau() const { return tau_; }

    /** @brief Total time spent frozen, accumulated across all freeze episodes [s]. */
    double cumulativeFrozenSec() const { return cumulativeFrozenSec_; }

private:
    double tau_ = 0.0;
    double override_ = 1.0;
    bool frozen_ = false;
    double cumulativeFrozenSec_ = 0.0;
};

} // namespace tether::motion
