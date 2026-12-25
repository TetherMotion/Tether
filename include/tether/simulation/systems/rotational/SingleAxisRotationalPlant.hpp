/**
 * @file SingleAxisRotationalPlant.hpp
 * @brief Vendor-neutral hostile single-axis rotational mechanical plant.
 *
 * The model supports a rigid axis or a two-inertia series-elastic drivetrain,
 * velocity-dependent and static friction, gravity torque, external disturbance
 * torque, compliant unilateral stops, and projected rigid/bouncing stops.  It
 * is basic mechanical simulation functionality intended to be parameterized
 * by application code.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace tether::simulation::rotation {

struct RotationalFrictionConfig {
    double coulomb{0.0};       ///< N·m kinetic friction magnitude
    double viscous{0.0};       ///< N·m·s/rad
    double stiction{0.0};      ///< additional N·m static breakaway torque
    double stickVelocity{0.0}; ///< |v| below which static capture is possible
};

struct RotationalContactConfig {
    bool enabled{false};
    /// +1 is an upper stop active for q > position and pushing negative;
    /// -1 is a lower stop active for q < position and pushing positive.
    int direction{1};
    double position{0.0};

    /// Penalty contact.  A physically rigid stop is instead handled by
    /// position/velocity projection below.
    bool rigid{false};
    double stiffness{0.0};   ///< N·m/rad^exponent
    double damping{0.0};     ///< N·m·s/rad in penetration direction
    double exponent{1.0};

    /// Projected rigid-stop restitution.  0 is perfectly plastic, values near
    /// 1 are strongly bouncing.  Small rebound velocities are captured.
    double restitution{0.0};
    double captureVelocity{0.02};
};

struct SingleAxisRotationalPlantConfig {
    double motorInertia{0.01};   ///< kg·m²
    double linkInertia{0.05};    ///< kg·m²

    /// Nonpositive means a rigid transmission and one aggregate inertia.
    /// Positive values enable a two-inertia series-elastic plant.
    double seriesStiffness{0.0}; ///< N·m/rad
    double seriesDamping{0.0};   ///< N·m·s/rad

    RotationalFrictionConfig motorFriction;
    RotationalFrictionConfig linkFriction;

    /// Torque required to compensate gravity.  The physical plant subtracts
    /// this torque in the equations of motion.
    std::function<double(double)> gravityCompensationTorque =
        [](double) { return 0.0; };

    RotationalContactConfig contact;
};

namespace detail {

inline double signNonzero(double x) {
    return x < 0.0 ? -1.0 : 1.0;
}

/**
 * Karnopp-style friction.  `netWithoutFriction` is the sum of all torques
 * acting on the inertia except friction.  If static friction can balance it,
 * the friction torque exactly cancels it and the stick flag is set.
 */
inline double frictionTorque(const RotationalFrictionConfig& cfg,
                             double velocity,
                             double netWithoutFriction,
                             bool* sticking) {
    const double hold = cfg.coulomb + cfg.stiction;
    if (cfg.stickVelocity > 0.0 &&
        std::abs(velocity) <= cfg.stickVelocity) {
        if (std::abs(netWithoutFriction) <= hold && hold > 0.0) {
            *sticking = true;
            return -netWithoutFriction;
        }
        *sticking = false;
        if (hold > 0.0)
            return -signNonzero(netWithoutFriction) * hold;
        return 0.0;
    }

    *sticking = false;
    double tau = 0.0;
    if (cfg.coulomb > 0.0 && velocity != 0.0)
        tau -= cfg.coulomb * signNonzero(velocity);
    tau -= cfg.viscous * velocity;
    return tau;
}

} // namespace detail

class SingleAxisRotationalPlant {
public:
    explicit SingleAxisRotationalPlant(SingleAxisRotationalPlantConfig cfg = {})
        : m_cfg(std::move(cfg)) {
        validate();
    }

    const SingleAxisRotationalPlantConfig& config() const { return m_cfg; }

    void validate() const {
        if (m_cfg.motorInertia <= 0.0 || m_cfg.linkInertia <= 0.0)
            throw std::invalid_argument("SingleAxisRotationalPlant: inertias must be positive");
        if (m_cfg.contact.direction != 1 && m_cfg.contact.direction != -1)
            throw std::invalid_argument("SingleAxisRotationalPlant: contact direction must be ±1");
        if (m_cfg.seriesStiffness > 0.0 && m_cfg.seriesDamping < 0.0)
            throw std::invalid_argument("SingleAxisRotationalPlant: series damping must be nonnegative");
    }

    bool rigidTransmission() const { return m_cfg.seriesStiffness <= 0.0; }
    double aggregateInertia() const {
        return m_cfg.motorInertia + m_cfg.linkInertia;
    }

    void reset(double position = 0.0, double velocity = 0.0) {
        m_motorPosition = position;
        m_motorVelocity = velocity;
        m_linkPosition = position;
        m_linkVelocity = velocity;
        m_motorSticking = false;
        m_linkSticking = false;
        m_disturbanceTorque = 0.0;
        m_lastContactTorque = 0.0;
        m_lastTransmissionTorque = 0.0;
    }

    void setState(double motorPosition, double motorVelocity,
                  double linkPosition, double linkVelocity) {
        m_motorPosition = motorPosition;
        m_motorVelocity = motorVelocity;
        m_linkPosition = linkPosition;
        m_linkVelocity = linkVelocity;
    }

    double motorPosition() const { return m_motorPosition; }
    double motorVelocity() const { return m_motorVelocity; }
    double linkPosition() const { return m_linkPosition; }
    double linkVelocity() const { return m_linkVelocity; }
    double encoderPosition() const { return m_motorPosition; }
    double outputPosition() const { return m_linkPosition; }
    double outputVelocity() const { return m_linkVelocity; }

    double lastContactTorque() const { return m_lastContactTorque; }
    double lastTransmissionTorque() const { return m_lastTransmissionTorque; }
    bool motorSticking() const { return m_motorSticking; }
    bool linkSticking() const { return m_linkSticking; }

    /// Additive disturbance torque on the link for the next steps.
    void setDisturbanceTorque(double tau) { m_disturbanceTorque = tau; }

    /// Payload/model-changing events used by hostile scenarios.  The gravity
    /// function is intentionally separate because a payload shift can change
    /// both inertia and gravitational torque independently.
    void setLinkInertia(double inertia) {
        if (inertia <= 0.0)
            throw std::invalid_argument("SingleAxisRotationalPlant: payload inertia must be positive");
        m_cfg.linkInertia = inertia;
    }
    void setGravityCompensationTorque(
        std::function<double(double)> gravityCompensationTorque) {
        m_cfg.gravityCompensationTorque = std::move(gravityCompensationTorque);
    }
    void setContact(const RotationalContactConfig& contact) {
        if (contact.direction != 1 && contact.direction != -1)
            throw std::invalid_argument("SingleAxisRotationalPlant: contact direction must be ±1");
        m_cfg.contact = contact;
    }

    /// Advance with motor torque held constant over dt.  `substeps` refines
    /// only the mechanical integration; it does not alter the strict 16/4 kHz
    /// drive/master scheduling in the surrounding bench.
    void step(double motorTorque, double dt, unsigned substeps = 1) {
        if (!(dt > 0.0) || substeps == 0)
            throw std::invalid_argument("SingleAxisRotationalPlant::step: positive dt/substeps required");
        const double h = dt / static_cast<double>(substeps);
        m_lastContactTorque = 0.0;
        for (unsigned i = 0; i < substeps; ++i)
            integrateOneSubstep(motorTorque, h);
    }

private:
    double gravityLoad(double q) const {
        return m_cfg.gravityCompensationTorque ?
                   m_cfg.gravityCompensationTorque(q) : 0.0;
    }

    double springContactTorque(double q, double qd) const {
        const auto& c = m_cfg.contact;
        if (!c.enabled || c.rigid)
            return 0.0;
        const double penetration = c.direction * (q - c.position);
        if (penetration <= 0.0)
            return 0.0;
        const double penetrationVelocity = c.direction * qd;
        double magnitude =
            c.stiffness * std::pow(penetration, c.exponent) +
            c.damping * penetrationVelocity;
        // Unilateral contact cannot pull the link back into the wall.
        magnitude = std::max(0.0, magnitude);
        return -c.direction * magnitude;
    }

    void enforceRigidContact(double dt) {
        const auto& c = m_cfg.contact;
        if (!c.enabled || !c.rigid)
            return;
        const double penetration = c.direction * (m_linkPosition - c.position);
        if (penetration <= 0.0)
            return;

        m_linkPosition = c.position;
        const double inwardVelocity = c.direction * m_linkVelocity;
        if (inwardVelocity <= 0.0)
            return;

        double outwardSpeed = c.restitution * inwardVelocity;
        if (outwardSpeed < c.captureVelocity)
            outwardSpeed = 0.0;
        const double newVelocity = -c.direction * outwardSpeed;
        const double deltaV = newVelocity - m_linkVelocity;
        m_linkVelocity = newVelocity;
        // Impulse-equivalent average torque over this integration substep.
        // It is used for diagnostics/metrics; the exact impact is discrete.
        m_lastContactTorque += m_cfg.linkInertia * deltaV / dt;
    }

    void integrateRigidTransmission(double motorTorque, double h) {
        // A rigid transmission means motor and link coordinates coincide.
        if (m_motorPosition != m_linkPosition ||
            m_motorVelocity != m_linkVelocity) {
            m_motorPosition = m_linkPosition;
            m_motorVelocity = m_linkVelocity;
        }

        const double q = m_linkPosition;
        const double v = m_linkVelocity;
        const double tauContact = springContactTorque(q, v);
        const double netWithoutFriction =
            motorTorque - gravityLoad(q) + tauContact + m_disturbanceTorque;
        const double tauFriction = detail::frictionTorque(
            m_cfg.linkFriction, v, netWithoutFriction, &m_linkSticking);
        m_motorSticking = m_linkSticking;

        const double acceleration =
            (netWithoutFriction + tauFriction) / aggregateInertia();
        double vNew = v + acceleration * h;
        if (m_linkSticking && std::abs(netWithoutFriction) <=
            (m_cfg.linkFriction.coulomb + m_cfg.linkFriction.stiction))
            vNew = 0.0;
        const double qNew = q + vNew * h;

        m_linkVelocity = vNew;
        m_linkPosition = qNew;
        m_lastContactTorque += tauContact;
        enforceRigidContact(h);

        m_motorVelocity = m_linkVelocity;
        m_motorPosition = m_linkPosition;
        m_lastTransmissionTorque = motorTorque;
    }

    void integrateTwoInertia(double motorTorque, double h) {
        const double transmission =
            m_cfg.seriesStiffness * (m_motorPosition - m_linkPosition) +
            m_cfg.seriesDamping * (m_motorVelocity - m_linkVelocity);
        m_lastTransmissionTorque = transmission;

        const double motorNetWithoutFriction = motorTorque - transmission;
        const double tauContact =
            springContactTorque(m_linkPosition, m_linkVelocity);
        const double linkNetWithoutFriction =
            transmission - gravityLoad(m_linkPosition) + tauContact +
            m_disturbanceTorque;

        const double tauMotorFriction = detail::frictionTorque(
            m_cfg.motorFriction, m_motorVelocity,
            motorNetWithoutFriction, &m_motorSticking);
        const double tauLinkFriction = detail::frictionTorque(
            m_cfg.linkFriction, m_linkVelocity,
            linkNetWithoutFriction, &m_linkSticking);

        const double motorAcceleration =
            (motorNetWithoutFriction + tauMotorFriction) / m_cfg.motorInertia;
        const double linkAcceleration =
            (linkNetWithoutFriction + tauLinkFriction) / m_cfg.linkInertia;

        double motorVelocityNew = m_motorVelocity + motorAcceleration * h;
        double linkVelocityNew = m_linkVelocity + linkAcceleration * h;
        if (m_motorSticking) motorVelocityNew = 0.0;
        if (m_linkSticking) linkVelocityNew = 0.0;

        m_motorVelocity = motorVelocityNew;
        m_linkVelocity = linkVelocityNew;
        m_motorPosition += m_motorVelocity * h;
        m_linkPosition += m_linkVelocity * h;

        m_lastContactTorque += tauContact;
        enforceRigidContact(h);
    }

    void integrateOneSubstep(double motorTorque, double h) {
        if (rigidTransmission())
            integrateRigidTransmission(motorTorque, h);
        else
            integrateTwoInertia(motorTorque, h);
    }

    SingleAxisRotationalPlantConfig m_cfg;
    double m_motorPosition{0.0};
    double m_motorVelocity{0.0};
    double m_linkPosition{0.0};
    double m_linkVelocity{0.0};
    bool m_motorSticking{false};
    bool m_linkSticking{false};
    double m_disturbanceTorque{0.0};
    double m_lastContactTorque{0.0};
    double m_lastTransmissionTorque{0.0};
};

} // namespace tether::simulation::rotation
