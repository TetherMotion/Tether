/**
 * @file CascadedServoDriveEmulator.hpp
 * @brief Vendor-neutral parameterized multi-rate cascaded servo-drive emulation.
 *
 * This is a system-level control-loop model, not a vendor-specific power-stage
 * model.  It exists to expose the timing and information-flow effects that a
 * motion master actually sees: a fast torque loop, a slower cascaded
 * position/velocity loop, encoder filtering/quantization, command smoothing,
 * torque authority limits, feedforward inputs, saturation, and clamping
 * anti-windup.  All rates, gains, delays, filters, and quantization settings
 * are parameters; application repositories supply vendor- or machine-specific
 * values.
 *
 * The torque-loop closed-loop response is represented by a tunable discrete
 * second-order model with an input-delay pipeline.  This is intentionally
 * parameterized rather than claimed to reproduce any particular motor-drive
 * implementation exactly.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <random>
#include <stdexcept>

namespace tether::simulation::drive {

constexpr double kServoDriveTorqueLoopHz = 16000.0;
constexpr double kServoDriveCascadeLoopHz = 4000.0;

/// CiA-402 cyclic operation modes relevant to this work.
enum class ServoDriveOperationMode {
    Torque,  ///< +10, target torque 0x6071
    Position ///< +8, target position 0x607A
};

/// Cascade structure used by the drive-side position controller.
/// P-PI is outer-position P + inner-velocity PI.  PI-P is outer PI + inner P.
enum class ServoDriveCascadeStructure { P_PI, PI_P };

/**
 * EtherCAT receive PDO abstraction in SI units.
 *
 * torqueOffset and maxTorque correspond to objects whose wire units
 * are per mille of rated torque; here they are already converted to N·m.
 * velocityOffset is rad/s on the controlled shaft.  The optional PDO
 * quantization below can be used when a conversion-specific experiment needs
 * wire-resolution fidelity.
 */
struct ServoDriveCommand {
    ServoDriveOperationMode mode{ServoDriveOperationMode::Position};
    double targetPosition{0.0}; ///< rad
    double velocityOffset{0.0}; ///< rad/s
    double torqueOffset{0.0};   ///< N·m
    double targetTorque{0.0};   ///< N·m
    double maxTorque{10.0};     ///< absolute symmetric torque ceiling, N·m
};

/// EtherCAT transmit PDO / status abstraction in SI units.
struct ServoDriveFeedback {
    double positionActual{0.0}; ///< filtered/quantized encoder position, rad
    double velocityActual{0.0}; ///< filtered finite-difference velocity, rad/s
    double torqueActual{0.0};   ///< estimated motor torque, N·m
    double torqueDemand{0.0};   ///< input to torque loop after clamps, N·m
    double followingError{0.0}; ///< CSP only, rad
    bool internalLimitActive{false};
    bool targetReached{false};
    bool targetNotIgnored{true};
};

struct ServoDriveTorqueLoopConfig {
    double sampleHz{kServoDriveTorqueLoopHz};
    /// Documentation default: 1000 µs.  This is the closed-loop settling-time
    /// tuning abstraction of the model-predictive deadbeat controller, not a
    /// claim that torque changes instantaneously in one PWM period.
    double settlingTimeSec{0.001};
    /// Documentation default is 2000 per mille, hence zeta=2.
    double dampingRatio{2.0};
    /// PWM/control-input pipeline delay in 16 kHz cycles.  One cycle is the
    /// minimum meaningful discrete-time actuation delay.
    unsigned inputDelayCycles{1};
    /// Physical power-stage/peak-torque constraint.  The PDO max torque may be
    /// lower but cannot remove this hardware ceiling.
    double absolutePeakTorque{12.0};
    /// Multiplicative error of the deadbeat torque-loop model.  1 is nominal;
    /// values below/above one make the realized response slower/faster.
    double modelAccuracy{1.0};
};

struct ServoDriveCascadeConfig {
    double sampleHz{kServoDriveCascadeLoopHz};
    ServoDriveCascadeStructure structure{ServoDriveCascadeStructure::P_PI};

    // Outer position loop.  SI gains: position Kp is (rad/s)/rad = 1/s.
    double positionKp{25.0};
    /// Optional continuous quasi-static gain reduction.  At zero target
    /// velocity the proportional position gain is scaled toward
    /// positionRestGainScale as the following error enters
    /// positionRestError.  Unlike a hard deadzone the loop never gives up
    /// stiffness entirely; it merely stops amplifying encoder/stiction-scale
    /// error into a stick-slip limit cycle while preserving full gain for
    /// larger tracking or contact errors.  1 disables the scheduling.
    double positionRestGainScale{1.0};
    double positionRestError{0.005}; ///< rad
    double positionRestVelocity{0.02}; ///< rad/s target-velocity threshold
    double positionKi{0.0};
    double positionKd{0.0};
    double positionIntegratorLimit{5.0}; ///< velocity units, rad/s
    double velocityDemandLimit{12.0};    ///< rad/s

    // Inner velocity loop.  SI gains: Kp is N·m/(rad/s), Ki N·m/rad.
    double velocityKp{6.0};
    double velocityKi{80.0};
    double velocityKd{0.0};
    double velocityIntegratorLimit{8.0}; ///< torque units, N·m
    /// Quasi-static velocity-integrator deadzone.  When both commanded and
    /// measured velocity are inside this window the velocity integral is
    /// frozen (its state is retained, not zeroed).  The proportional position
    /// and velocity paths remain active, so small disturbances still see
    /// stiffness/damping, but stiction or encoder quantization cannot keep
    /// winding the integral into a stick-slip limit cycle.  Larger following
    /// errors create a velocity demand outside the window and integrate
    /// normally.  Zero preserves the legacy unconditional integrator.
    double velocityIntegratorRestDeadband{0.0}; ///< rad/s

    /// Encoder velocity-estimation low-pass in the drive.
    double velocityFilterHz{140.0};

    /// FIR input smoothing (object 0x2027).  order=3 is documented for a
    /// 1 kHz master with a 4 kHz slave controller.  For a 4 kHz master the
    /// linearly interpolating order is normally zero.
    bool inputFirEnabled{true};
    unsigned inputFirOrder{3};

    /// Drive-internal differentiation of the position target.  This is kept
    /// available for fidelity but is disabled by default because the master
    /// sends 0x60B1 velocity offset explicitly.
    double velocityFeedforwardGain{0.0}; ///< 1 is ideal feedforward
    double velocityFeedforwardCutoffHz{20.0};
};

struct ServoDriveEncoderConfig {
    /// Zero disables quantization.  For example 2*pi/2^20 for a 20-bit encoder.
    double quantizationRad{0.0};
    double noiseStdRad{0.0};
    uint64_t noiseSeed{1};
};

struct ServoDriveCommandQuantizationConfig {
    bool enabled{false};
    double ratedTorque{10.0};
    double positionRadPerIncrement{0.0};
    /// Velocity object resolution in rad/s per integer digit.  The object-
    /// dictionary default is rpm; robot applications normally configure a
    /// finer user unit, so that conversion is deliberately parameterized.
    double velocityRadPerSecPerDigit{0.0};
};

struct ServoDriveEmulatorConfig {
    ServoDriveTorqueLoopConfig torqueLoop;
    ServoDriveCascadeConfig cascade;
    ServoDriveEncoderConfig encoder;
    ServoDriveCommandQuantizationConfig commandQuantization;
};

namespace detail {

inline double clampSymmetric(double x, double limit) {
    const double l = std::abs(limit);
    return std::clamp(x, -l, l);
}

/**
 * One integration step with clamping anti-windup.
 *
 * The candidate integral is first formed.  Integration is rejected when the
 * total output is outside [outputLow,outputHigh] and the error has the sign
 * that would increase that saturation.  Opposing errors are integrated because
 * they discharge the integrator and help leave saturation.  The state is also
 * hard-bounded by integratorLimit, matching the documented integrator boundary
 * objects.
 */
inline double clampingIntegratorStep(double integral,
                                     double error,
                                     double ki,
                                     double dt,
                                     double integratorLimit,
                                     double outputWithoutIntegral,
                                     double outputLow,
                                     double outputHigh,
                                     bool* integrationFrozen) {
    if (ki == 0.0) {
        if (integrationFrozen) *integrationFrozen = false;
        return 0.0;
    }

    double trial = integral + ki * error * dt;
    if (integratorLimit > 0.0)
        trial = clampSymmetric(trial, integratorLimit);

    const double trialOutput = outputWithoutIntegral + trial;
    const bool freeze =
        (trialOutput > outputHigh && error > 0.0) ||
        (trialOutput < outputLow && error < 0.0);
    if (freeze)
        trial = integral;

    if (integratorLimit > 0.0)
        trial = clampSymmetric(trial, integratorLimit);
    if (integrationFrozen) *integrationFrozen = freeze;
    return trial;
}

} // namespace detail

/**
 * Single-axis servo drive-inspired drive emulator.  Call step() exactly once per
 * 16 kHz torque-loop tick.  Commands are asynchronous: applyRxPdo() may occur
 * on any torque tick, emulating packet arrival independently of loop updates.
 */
class CascadedServoDriveEmulator {
public:
    explicit CascadedServoDriveEmulator(ServoDriveEmulatorConfig cfg = {})
        : m_cfg(cfg), m_rng(cfg.encoder.noiseSeed),
          // std::normal_distribution asserts stddev > 0; the sampler is
          // only invoked when noiseStdRad > 0 (see measurePosition()).
          m_noise(0.0, cfg.encoder.noiseStdRad > 0.0
                            ? cfg.encoder.noiseStdRad : 1.0) {
        validate();
        resetDelayLine();
    }

    const ServoDriveEmulatorConfig& config() const { return m_cfg; }

    void validate() const {
        if (m_cfg.torqueLoop.sampleHz <= 0.0)
            throw std::invalid_argument("CascadedServoDriveEmulator: torque-loop frequency must be positive");
        if (m_cfg.cascade.sampleHz <= 0.0)
            throw std::invalid_argument("CascadedServoDriveEmulator: cascade frequency must be positive");
        const double ratio = m_cfg.torqueLoop.sampleHz / m_cfg.cascade.sampleHz;
        if (std::abs(ratio - std::round(ratio)) > 1e-9 || ratio < 1.0)
            throw std::invalid_argument("CascadedServoDriveEmulator: torque/cascade frequency ratio must be an integer");
        if (m_cfg.torqueLoop.settlingTimeSec <= 0.0)
            throw std::invalid_argument("CascadedServoDriveEmulator: settling time must be positive");
        if (m_cfg.torqueLoop.dampingRatio <= 0.0)
            throw std::invalid_argument("CascadedServoDriveEmulator: damping ratio must be positive");
        if (m_cfg.torqueLoop.absolutePeakTorque <= 0.0)
            throw std::invalid_argument("CascadedServoDriveEmulator: peak torque must be positive");
    }

    void reset(double initialPosition) {
        m_positionMeasured = quantizeAndNoise(initialPosition);
        m_previousPositionMeasured = m_positionMeasured;
        m_velocityMeasured = 0.0;
        m_haveVelocityMeasurement = false;
        m_torqueActual = 0.0;
        m_torqueRate = 0.0;
        m_torqueDemand = 0.0;
        m_unclampedTorqueDemand = 0.0;
        m_positionIntegral = 0.0;
        m_velocityIntegral = 0.0;
        m_positionDerivative = 0.0;
        m_velocityDerivative = 0.0;
        m_previousPositionError = 0.0;
        m_previousVelocityError = 0.0;
        m_havePositionDerivative = false;
        m_haveVelocityDerivative = false;
        m_filteredTargetPosition = m_rx.targetPosition;
        m_previousFilteredTargetPosition = m_filteredTargetPosition;
        m_internalVelocityFeedforward = 0.0;
        m_followingError = 0.0;
        m_internalLimitActive = false;
        m_targetReached = false;
        m_torqueTickCount = 0;
        m_cascadeTickCount = 0;
        m_ticksUntilCascade = 0;
        m_firBuffer.clear();
        resetDelayLine();
    }

    /// Apply one newly arrived EtherCAT output frame.  The frame remains active
    /// until another frame arrives; packet loss therefore means command hold.
    void applyRxPdo(ServoDriveCommand rx) {
        if (rx.maxTorque < 0.0)
            rx.maxTorque = -rx.maxTorque;
        if (m_cfg.commandQuantization.enabled)
            quantizeRxPdo(&rx);
        m_rx = rx;
    }

    const ServoDriveCommand& rxPdo() const { return m_rx; }

    /// Advance exactly one torque-loop tick.  `encoderPosition` is the raw
    /// motor-side encoder angle at the beginning of that tick.  The returned
    /// torque is the torque applied by the motor during the tick.
    double stepTorqueTick(double encoderPosition) {
        const double dt = 1.0 / m_cfg.torqueLoop.sampleHz;
        ++m_torqueTickCount;

        if (m_ticksUntilCascade == 0) {
            stepCascadeTick(encoderPosition);
            m_ticksUntilCascade = cascadeDivider() - 1;
        } else {
            --m_ticksUntilCascade;
            // Even in CST the drive telemetry velocity estimator runs on the
            // 4 kHz feedback path, not at the torque-loop rate.
            updateMeasurementsOnlyIfPositionModeInactive(encoderPosition);
        }

        const double reference = delayedTorqueReference(m_torqueDemand);

        // Normalized second-order closed-loop abstraction of the documented
        // model-predictive deadbeat current controller.  The tuning relation
        // uses the standard 2% settling-time approximation ts ~= 4/(zeta*wn).
        // modelAccuracy scales the realized bandwidth without changing the
        // discrete 16 kHz execution or input delay.
        const double zeta = m_cfg.torqueLoop.dampingRatio;
        const double wn = 4.0 /
            (zeta * m_cfg.torqueLoop.settlingTimeSec *
             std::max(1e-6, m_cfg.torqueLoop.modelAccuracy));
        const double acceleration =
            wn * wn * (reference - m_torqueActual) -
            2.0 * zeta * wn * m_torqueRate;
        m_torqueRate += acceleration * dt;
        m_torqueActual += m_torqueRate * dt;
        m_torqueActual = detail::clampSymmetric(
            m_torqueActual, m_cfg.torqueLoop.absolutePeakTorque);

        return m_torqueActual;
    }

    ServoDriveFeedback txPdo() const {
        ServoDriveFeedback tx;
        tx.positionActual = m_positionMeasured;
        tx.velocityActual = m_velocityMeasured;
        tx.torqueActual = m_torqueActual;
        tx.torqueDemand = m_torqueDemand;
        tx.followingError = m_followingError;
        tx.internalLimitActive = m_internalLimitActive;
        tx.targetReached = m_targetReached;
        tx.targetNotIgnored =
            std::abs(m_unclampedTorqueDemand - m_torqueDemand) < 1e-12;
        return tx;
    }

    uint64_t torqueTickCount() const { return m_torqueTickCount; }
    uint64_t cascadeTickCount() const { return m_cascadeTickCount; }
    double torqueActual() const { return m_torqueActual; }
    double torqueDemand() const { return m_torqueDemand; }
    double velocityIntegral() const { return m_velocityIntegral; }
    double positionIntegral() const { return m_positionIntegral; }
    double filteredTargetPosition() const { return m_filteredTargetPosition; }
    double measuredVelocity() const { return m_velocityMeasured; }
    bool lastVelocityIntegrationFrozen() const { return m_velocityIntegrationFrozen; }
    bool lastPositionIntegrationFrozen() const { return m_positionIntegrationFrozen; }

private:
    unsigned cascadeDivider() const {
        return static_cast<unsigned>(std::llround(
            m_cfg.torqueLoop.sampleHz / m_cfg.cascade.sampleHz));
    }

    void resetDelayLine() {
        m_torqueReferenceDelay.assign(
            m_cfg.torqueLoop.inputDelayCycles, 0.0);
    }

    double delayedTorqueReference(double reference) {
        if (m_cfg.torqueLoop.inputDelayCycles == 0)
            return reference;
        m_torqueReferenceDelay.push_front(reference);
        const double out = m_torqueReferenceDelay.back();
        m_torqueReferenceDelay.pop_back();
        return out;
    }

    double quantizeAndNoise(double q) {
        double x = q;
        if (m_cfg.encoder.quantizationRad > 0.0) {
            const double u = m_cfg.encoder.quantizationRad;
            x = u * std::floor(x / u + 0.5);
        }
        if (m_cfg.encoder.noiseStdRad > 0.0)
            x += m_noise(m_rng);
        return x;
    }

    void quantizeRxPdo(ServoDriveCommand* rx) {
        const auto& q = m_cfg.commandQuantization;
        if (q.ratedTorque > 0.0) {
            const double unit = q.ratedTorque / 1000.0;
            const auto quantTorque = [unit](double tau) {
                return unit * std::floor(tau / unit + 0.5);
            };
            rx->targetTorque = quantTorque(rx->targetTorque);
            rx->torqueOffset = quantTorque(rx->torqueOffset);
            rx->maxTorque = std::max(0.0, quantTorque(rx->maxTorque));
        }
        if (q.positionRadPerIncrement > 0.0) {
            const double u = q.positionRadPerIncrement;
            rx->targetPosition = u * std::floor(rx->targetPosition / u + 0.5);
        }
        if (q.velocityRadPerSecPerDigit > 0.0) {
            const double u = q.velocityRadPerSecPerDigit;
            rx->velocityOffset = u * std::floor(rx->velocityOffset / u + 0.5);
        }
    }

    void updateMeasurements(double encoderPosition) {
        const double dt = 1.0 / m_cfg.cascade.sampleHz;
        const double qMeas = quantizeAndNoise(encoderPosition);
        if (!m_haveVelocityMeasurement) {
            m_previousPositionMeasured = qMeas;
            m_haveVelocityMeasurement = true;
            m_velocityMeasured = 0.0;
        } else {
            const double rawVelocity =
                (qMeas - m_previousPositionMeasured) / dt;
            const double fc = std::max(1e-6, m_cfg.cascade.velocityFilterHz);
            const double alpha = 1.0 - std::exp(-2.0 * M_PI * fc * dt);
            m_velocityMeasured += alpha * (rawVelocity - m_velocityMeasured);
            m_previousPositionMeasured = qMeas;
        }
        m_positionMeasured = qMeas;
    }

    void updateMeasurementsOnlyIfPositionModeInactive(double encoderPosition) {
        if (m_rx.mode == ServoDriveOperationMode::Torque &&
            m_ticksUntilCascade == cascadeDivider() - 1) {
            // This branch is unreachable for the standard 4:1 divider because
            // cascade updates are already complete; it exists only to make the
            // measurement ownership explicit if the ratio is changed.
            (void)encoderPosition;
        }
    }

    double filteredCommandTarget() {
        if (!m_cfg.cascade.inputFirEnabled ||
            m_cfg.cascade.inputFirOrder == 0) {
            m_filteredTargetPosition = m_rx.targetPosition;
            return m_filteredTargetPosition;
        }
        const size_t length = size_t(m_cfg.cascade.inputFirOrder) + 1u;
        if (m_firBuffer.size() != length) {
            m_firBuffer.assign(length, m_rx.targetPosition);
        }
        m_firBuffer.push_front(m_rx.targetPosition);
        m_firBuffer.pop_back();
        double sum = 0.0;
        for (double x : m_firBuffer) sum += x;
        m_filteredTargetPosition = sum / static_cast<double>(length);
        return m_filteredTargetPosition;
    }

    double derivativeStep(double error, double* previousError,
                          bool* initialized, double* state,
                          double cutoffHz, double dt) {
        if (!*initialized) {
            *previousError = error;
            *initialized = true;
            *state = 0.0;
            return 0.0;
        }
        const double raw = (error - *previousError) / dt;
        *previousError = error;
        const double fc = std::max(1e-6, cutoffHz);
        const double alpha = 1.0 - std::exp(-2.0 * M_PI * fc * dt);
        *state += alpha * (raw - *state);
        return *state;
    }

    void stepCascadeTick(double encoderPosition) {
        ++m_cascadeTickCount;
        updateMeasurements(encoderPosition);

        if (m_rx.mode == ServoDriveOperationMode::Torque) {
            const double torqueLimit = std::min(
                std::abs(m_rx.maxTorque),
                m_cfg.torqueLoop.absolutePeakTorque);
            m_unclampedTorqueDemand =
                m_rx.targetTorque + m_rx.torqueOffset;
            m_torqueDemand = detail::clampSymmetric(
                m_unclampedTorqueDemand, torqueLimit);
            m_internalLimitActive =
                std::abs(m_unclampedTorqueDemand) > torqueLimit + 1e-12;
            m_followingError = 0.0;
            m_targetReached =
                std::abs(m_torqueActual - m_torqueDemand) < 0.02;
            return;
        }

        const double dt = 1.0 / m_cfg.cascade.sampleHz;
        const double target = filteredCommandTarget();

        // Optional drive-internal target differentiation.  Master-generated
        // 0x60B1 is separate and is always added below.
        const double rawTargetVelocity =
            (target - m_previousFilteredTargetPosition) / dt;
        m_previousFilteredTargetPosition = target;
        const double fcFf = std::max(
            1e-6, m_cfg.cascade.velocityFeedforwardCutoffHz);
        const double alphaFf = 1.0 - std::exp(-2.0 * M_PI * fcFf * dt);
        m_internalVelocityFeedforward +=
            alphaFf * (rawTargetVelocity - m_internalVelocityFeedforward);

        const double positionError = target - m_positionMeasured;
        m_followingError = positionError;
        const double positionErrorControlled = positionError;

        const double positionDerivative = derivativeStep(
            positionErrorControlled, &m_previousPositionError,
            &m_havePositionDerivative, &m_positionDerivative,
            4.0 * m_cfg.cascade.velocityFilterHz, dt);

        const double velocityDemandLimit = m_cfg.cascade.velocityDemandLimit;
        // The documented cascade is normally used as PI-P or P-PI, not with
        // both integrators simultaneously.  The structure selector therefore
        // determines which integrator input is live; explicitly configured
        // derivative gains remain available for controlled experiments.
        const bool outerIntegralEnabled =
            m_cfg.cascade.structure == ServoDriveCascadeStructure::PI_P;
        const bool innerIntegralEnabled =
            m_cfg.cascade.structure == ServoDriveCascadeStructure::P_PI;
        const double positionKiEffective =
            outerIntegralEnabled ? m_cfg.cascade.positionKi : 0.0;
        const double velocityKiEffective =
            innerIntegralEnabled ? m_cfg.cascade.velocityKi : 0.0;

        double positionKpEffective = m_cfg.cascade.positionKp;
        const double restError = std::abs(m_cfg.cascade.positionRestError);
        const double restScale = std::clamp(
            m_cfg.cascade.positionRestGainScale, 0.0, 1.0);
        if (restError > 0.0 && restScale < 1.0 &&
            std::abs(m_rx.velocityOffset) < m_cfg.cascade.positionRestVelocity &&
            std::abs(rawTargetVelocity) < m_cfg.cascade.positionRestVelocity) {
            const double x = std::clamp(
                std::abs(positionErrorControlled) / restError, 0.0, 1.0);
            positionKpEffective *= restScale + (1.0 - restScale) * x;
        }
        const double positionWithoutIntegral =
            positionKpEffective * positionErrorControlled +
            m_cfg.cascade.positionKd * positionDerivative;
        m_positionIntegral = detail::clampingIntegratorStep(
            m_positionIntegral, positionErrorControlled, positionKiEffective, dt,
            m_cfg.cascade.positionIntegratorLimit,
            positionWithoutIntegral,
            -velocityDemandLimit, velocityDemandLimit,
            &m_positionIntegrationFrozen);

        double velocityDemand = positionWithoutIntegral + m_positionIntegral;
        if (velocityDemandLimit > 0.0)
            velocityDemand = detail::clampSymmetric(
                velocityDemand, velocityDemandLimit);
        velocityDemand += m_rx.velocityOffset +
            m_cfg.cascade.velocityFeedforwardGain *
                m_internalVelocityFeedforward;

        const double velocityError = velocityDemand - m_velocityMeasured;
        const double restIntegratorDeadband =
            std::abs(m_cfg.cascade.velocityIntegratorRestDeadband);
        const double velocityErrorForIntegral =
            (restIntegratorDeadband > 0.0 &&
             std::abs(velocityDemand) < restIntegratorDeadband &&
             std::abs(m_velocityMeasured) < restIntegratorDeadband)
                ? 0.0
                : velocityError;
        const double velocityDerivative = derivativeStep(
            velocityError, &m_previousVelocityError,
            &m_haveVelocityDerivative, &m_velocityDerivative,
            4.0 * m_cfg.cascade.velocityFilterHz, dt);

        const double torqueLimit = std::min(
            std::abs(m_rx.maxTorque),
            m_cfg.torqueLoop.absolutePeakTorque);
        // The velocity PI output is summed with torque offset before the
        // shared max-torque clamp.  Consequently the torque range available
        // to the PI feedback is shifted by the feedforward offset.
        const double feedbackLow = -torqueLimit - m_rx.torqueOffset;
        const double feedbackHigh = torqueLimit - m_rx.torqueOffset;
        const double velocityWithoutIntegral =
            m_cfg.cascade.velocityKp * velocityError +
            m_cfg.cascade.velocityKd * velocityDerivative;
        m_velocityIntegral = detail::clampingIntegratorStep(
            m_velocityIntegral, velocityErrorForIntegral, velocityKiEffective, dt,
            m_cfg.cascade.velocityIntegratorLimit,
            velocityWithoutIntegral,
            feedbackLow, feedbackHigh,
            &m_velocityIntegrationFrozen);

        const double feedbackTorque =
            velocityWithoutIntegral + m_velocityIntegral;
        m_unclampedTorqueDemand = feedbackTorque + m_rx.torqueOffset;
        m_torqueDemand = detail::clampSymmetric(
            m_unclampedTorqueDemand, torqueLimit);
        m_internalLimitActive =
            std::abs(m_unclampedTorqueDemand) > torqueLimit + 1e-12 ||
            std::abs(positionWithoutIntegral + m_positionIntegral) >
                velocityDemandLimit + 1e-12;
        m_targetReached = std::abs(m_followingError) < 1e-3 &&
                          std::abs(m_velocityMeasured) < 1e-2;
    }

    ServoDriveEmulatorConfig m_cfg;
    ServoDriveCommand m_rx;

    std::mt19937_64 m_rng;
    std::normal_distribution<double> m_noise;

    // Measurement state, updated strictly at cascade frequency.
    double m_positionMeasured{0.0};
    double m_previousPositionMeasured{0.0};
    double m_velocityMeasured{0.0};
    bool m_haveVelocityMeasurement{false};

    // Cascade state.
    double m_positionIntegral{0.0};
    double m_velocityIntegral{0.0};
    double m_positionDerivative{0.0};
    double m_velocityDerivative{0.0};
    double m_previousPositionError{0.0};
    double m_previousVelocityError{0.0};
    bool m_havePositionDerivative{false};
    bool m_haveVelocityDerivative{false};
    bool m_positionIntegrationFrozen{false};
    bool m_velocityIntegrationFrozen{false};
    double m_filteredTargetPosition{0.0};
    double m_previousFilteredTargetPosition{0.0};
    double m_internalVelocityFeedforward{0.0};
    double m_followingError{0.0};
    bool m_internalLimitActive{false};
    bool m_targetReached{false};
    std::deque<double> m_firBuffer;

    // Torque-loop state.
    double m_unclampedTorqueDemand{0.0};
    double m_torqueDemand{0.0};
    double m_torqueActual{0.0};
    double m_torqueRate{0.0};
    std::deque<double> m_torqueReferenceDelay;

    uint64_t m_torqueTickCount{0};
    uint64_t m_cascadeTickCount{0};
    unsigned m_ticksUntilCascade{0};
};

} // namespace tether::simulation::drive
