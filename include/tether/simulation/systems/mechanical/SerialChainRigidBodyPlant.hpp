/**
 * @file SerialChainRigidBodyPlant.hpp
 * @brief Vendor-neutral rigid serial-chain mechanical plant with joint friction
 *        and unilateral point contacts.
 *
 * This is reusable simulation machinery, not a robot-specific controller or
 * application scenario.  The rigid-body dynamics are delegated to the generic
 * SerialChain/RNEA implementation.  Actuator torques are joint generalized
 * forces.  Optional reflected rotor inertia is added diagonally to the mass
 * matrix, while joints themselves are rigid (series-elastic multilink
 * transmissions are a separate modelling problem).
 *
 * Contacts are penalty regularizations of unilateral plane or sphere
 * obstacles.  They are deliberately simple and local: application code chooses
 * representative contact points on links/tool and supplies stiffness, damping,
 * friction, and geometry parameters.  A very stiff, well-damped surface is a
 * hard contact; a stiff, lightly damped surface is bouncy.  This is not a
 * constraint-stabilized rigid-contact simulator and does not claim impulse-
 * exact impact mechanics.
 */
#pragma once

#include "tether/kinematics/RNEA.hpp"
#include "tether/kinematics/SerialChain.hpp"

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace tether::simulation::mechanical {

using tether::kinematics::LinkInertia;
using tether::kinematics::RNEA;
using tether::kinematics::SerialChain;

struct SerialChainJointFrictionConfig {
    double coulomb{0.0};       ///< N·m kinetic friction magnitude
    double viscous{0.0};       ///< N·m·s/rad
    double stiction{0.0};      ///< additional N·m static breakaway torque
    double stickVelocity{0.0}; ///< |qd| below which static capture is possible
};

enum class RigidBodyContactSurfaceType {
    Plane, ///< unilateral half-space boundary; planeNormal points into free space
    Sphere ///< impenetrable spherical obstacle; free space is outside it
};

struct RigidBodyContactSurfaceConfig {
    bool enabled{false};
    RigidBodyContactSurfaceType type{RigidBodyContactSurfaceType::Plane};

    /// Plane: signed free distance is planeNormal·(p-planePoint), with a unit
    /// normal after validation.  Sphere: center/radius define the obstacle.
    Eigen::Vector3d planePoint{0.0, 0.0, 0.0};
    Eigen::Vector3d planeNormal{1.0, 0.0, 0.0};
    Eigen::Vector3d center{0.0, 0.0, 0.0};
    double radius{0.0};

    double stiffness{0.0};       ///< N/m^exponent normal penalty stiffness
    double damping{0.0};         ///< N·s/m inward normal damping
    double exponent{1.0};
    double frictionCoefficient{0.0};       ///< Coulomb friction ratio mu
    double frictionVelocityWidth{0.01};    ///< m/s smoothing width
};

/**
 * Contact representative fixed in a link frame.  `linkIndex == dof` selects
 * the tool frame.  Points on intermediate links use the link frame after the
 * chain body placement F_i.  Several points should be used when approximating
 * an elongated link; the plant deliberately does not infer a CAD geometry.
 */
struct SerialChainContactPointConfig {
    size_t linkIndex{0};
    Eigen::Vector3d offset{0.0, 0.0, 0.0};
    double radius{0.0};
};

struct SerialChainRigidBodyPlantConfig {
    SerialChain chain;
    std::vector<LinkInertia> inertias;
    Eigen::Vector3d gravity{0.0, -9.81, 0.0};

    /// Reflected actuator/rotor inertia per joint, added diagonally to M(q).
    Eigen::VectorXd reflectedRotorInertia;
    std::vector<SerialChainJointFrictionConfig> jointFriction;

    std::vector<RigidBodyContactSurfaceConfig> contactSurfaces;
    std::vector<SerialChainContactPointConfig> contactPoints;
};

struct SerialChainContactDiagnostics {
    Eigen::Vector3d totalForceWorld{0.0, 0.0, 0.0};
    Eigen::VectorXd generalizedTorque;
    double totalNormalForce{0.0};
    double maxPenetration{0.0};
    unsigned activePointCount{0};
};

namespace detail {

inline double signNonzero(double x) {
    return x < 0.0 ? -1.0 : 1.0;
}

/**
 * Per-joint Karnopp-style friction approximation.  Exact static friction in a
 * coupled multibody system is a constrained quadratic complementarity problem;
 * this componentwise model is only a local approximation.  It is nevertheless
 * useful for low-level drive tests because it reproduces breakaway, stick
 * capture, kinetic Coulomb friction, and viscous drag without adding solver
 * complexity to the mechanical plant.
 */
inline double jointFrictionTorque(const SerialChainJointFrictionConfig& cfg,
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

inline Eigen::Vector3d normalizedOrThrow(const Eigen::Vector3d& v,
                                         const char* what) {
    const double n = v.norm();
    if (!(n > 0.0) || !std::isfinite(n))
        throw std::invalid_argument(what);
    return v / n;
}

} // namespace detail

class SerialChainRigidBodyPlant {
public:
    explicit SerialChainRigidBodyPlant(SerialChainRigidBodyPlantConfig cfg = {})
        : m_cfg(std::move(cfg)) {
        validateAndNormalize();
        rebuildDynamics();
        const size_t n = dof();
        m_q = Eigen::VectorXd::Zero(n);
        m_qd = Eigen::VectorXd::Zero(n);
        m_disturbanceTorque = Eigen::VectorXd::Zero(n);
        m_lastContact.generalizedTorque = Eigen::VectorXd::Zero(n);
        m_sticking.assign(n, false);
    }

    const SerialChainRigidBodyPlantConfig& config() const { return m_cfg; }
    size_t dof() const { return m_cfg.chain.dof(); }

    void validateAndNormalize() {
        const size_t n = m_cfg.chain.dof();
        if (n == 0)
            throw std::invalid_argument("SerialChainRigidBodyPlant: chain must have nonzero dof");
        if (m_cfg.inertias.size() != n)
            throw std::invalid_argument("SerialChainRigidBodyPlant: inertia count must equal dof");
        for (const auto& inertia : m_cfg.inertias) {
            if (!std::isfinite(inertia.mass) || inertia.mass < 0.0 ||
                !inertia.com.allFinite() || !inertia.inertia.allFinite())
                throw std::invalid_argument("SerialChainRigidBodyPlant: non-finite or negative link inertia");
        }

        if (m_cfg.reflectedRotorInertia.size() == 0)
            m_cfg.reflectedRotorInertia = Eigen::VectorXd::Zero(n);
        if (m_cfg.reflectedRotorInertia.size() != static_cast<Eigen::Index>(n) ||
            !m_cfg.reflectedRotorInertia.allFinite() ||
            (m_cfg.reflectedRotorInertia.array() < 0.0).any())
            throw std::invalid_argument("SerialChainRigidBodyPlant: reflected rotor inertia must be nonnegative and sized to dof");

        if (m_cfg.jointFriction.empty())
            m_cfg.jointFriction.assign(n, SerialChainJointFrictionConfig{});
        if (m_cfg.jointFriction.size() != n)
            throw std::invalid_argument("SerialChainRigidBodyPlant: joint friction count must equal dof");
        for (const auto& friction : m_cfg.jointFriction) {
            if (friction.coulomb < 0.0 || friction.viscous < 0.0 ||
                friction.stiction < 0.0 || friction.stickVelocity < 0.0)
                throw std::invalid_argument("SerialChainRigidBodyPlant: friction coefficients must be nonnegative");
        }

        for (const auto& surface : m_cfg.contactSurfaces) {
            if (!surface.enabled)
                continue;
            if (surface.type == RigidBodyContactSurfaceType::Plane)
                (void)detail::normalizedOrThrow(
                    surface.planeNormal,
                    "SerialChainRigidBodyPlant: plane normal must be nonzero");
            if (surface.type == RigidBodyContactSurfaceType::Sphere &&
                surface.radius < 0.0)
                throw std::invalid_argument("SerialChainRigidBodyPlant: sphere radius must be nonnegative");
            if (surface.stiffness < 0.0 || surface.damping < 0.0 ||
                surface.exponent <= 0.0 || surface.frictionCoefficient < 0.0 ||
                surface.frictionVelocityWidth <= 0.0)
                throw std::invalid_argument("SerialChainRigidBodyPlant: invalid contact-surface parameters");
        }
        for (const auto& point : m_cfg.contactPoints) {
            if (point.linkIndex > n)
                throw std::invalid_argument("SerialChainRigidBodyPlant: contact-point link index out of range");
            if (!point.offset.allFinite() || point.radius < 0.0)
                throw std::invalid_argument("SerialChainRigidBodyPlant: invalid contact-point parameters");
        }
    }

    void rebuildDynamics() {
        m_dynamics = RNEA(m_cfg.chain, m_cfg.inertias, m_cfg.gravity);
    }

    void reset() {
        m_q.setZero();
        m_qd.setZero();
        clearTransientState();
    }

    void reset(const Eigen::VectorXd& position,
               const Eigen::VectorXd& velocity) {
        checkVectorSize(position, "position");
        checkVectorSize(velocity, "velocity");
        m_q = position;
        m_qd = velocity;
        clearTransientState();
    }

    void setState(const Eigen::VectorXd& position,
                  const Eigen::VectorXd& velocity) {
        reset(position, velocity);
    }

    const Eigen::VectorXd& position() const { return m_q; }
    const Eigen::VectorXd& velocity() const { return m_qd; }
    /// Rigid-transmission actuator encoders measure the same joint coordinates.
    const Eigen::VectorXd& encoderPosition() const { return m_q; }
    const Eigen::VectorXd& outputPosition() const { return m_q; }
    const Eigen::VectorXd& outputVelocity() const { return m_qd; }

    Eigen::Isometry3d toolTransform() const {
        return m_cfg.chain.forwardKinematics(m_q);
    }
    Eigen::Isometry3d linkTransform(size_t linkIndex) const {
        if (linkIndex >= dof())
            throw std::invalid_argument("SerialChainRigidBodyPlant::linkTransform: index out of range");
        return m_cfg.chain.linkTransform(m_q.data(), linkIndex);
    }
    Eigen::Vector3d toolPosition() const { return toolTransform().translation(); }

    Eigen::Vector3d toolVelocity() const {
        const Eigen::Vector3d p = toolPosition();
        return m_cfg.chain.jacobian(m_q.data(), p).topRows(3) * m_qd;
    }

    const SerialChainContactDiagnostics& lastContact() const { return m_lastContact; }
    double lastContactNormalForce() const { return m_lastContact.totalNormalForce; }
    Eigen::Vector3d lastContactForceWorld() const { return m_lastContact.totalForceWorld; }
    Eigen::VectorXd lastContactGeneralizedTorque() const {
        return m_lastContact.generalizedTorque;
    }
    const std::vector<bool>& jointSticking() const { return m_sticking; }

    /// Additive generalized disturbance torque for subsequent steps.
    void setDisturbanceTorque(const Eigen::VectorXd& tau) {
        checkVectorSize(tau, "disturbance torque");
        m_disturbanceTorque = tau;
    }
    /// Additive world-frame force applied at the tool origin.
    void setToolDisturbanceForce(const Eigen::Vector3d& force) {
        if (!force.allFinite())
            throw std::invalid_argument("SerialChainRigidBodyPlant: non-finite tool force");
        m_toolDisturbanceForce = force;
    }

    /// Hostile payload/model event hook: replace one link inertia and rebuild
    /// the dynamics.  Gravity is represented consistently because the mass and
    /// COM are part of the inertia parameter itself.
    void setLinkInertia(size_t index, const LinkInertia& inertia) {
        if (index >= dof())
            throw std::invalid_argument("SerialChainRigidBodyPlant::setLinkInertia: index out of range");
        if (!std::isfinite(inertia.mass) || inertia.mass < 0.0 ||
            !inertia.com.allFinite() || !inertia.inertia.allFinite())
            throw std::invalid_argument("SerialChainRigidBodyPlant::setLinkInertia: invalid inertia");
        m_cfg.inertias[index] = inertia;
        rebuildDynamics();
    }

    void setContactSurfaces(
        std::vector<RigidBodyContactSurfaceConfig> surfaces) {
        m_cfg.contactSurfaces = std::move(surfaces);
        validateAndNormalize();
    }
    void setContactPoints(
        std::vector<SerialChainContactPointConfig> points) {
        m_cfg.contactPoints = std::move(points);
        validateAndNormalize();
    }

    Eigen::MatrixXd massMatrix() const {
        Eigen::MatrixXd M = m_dynamics.massMatrix(m_q);
        M.diagonal() += m_cfg.reflectedRotorInertia;
        return M;
    }
    Eigen::VectorXd gravityVector() const {
        return m_dynamics.gravityVector(m_q);
    }
    Eigen::VectorXd coriolisVector() const {
        return m_dynamics.coriolisVector(m_q, m_qd);
    }

    /// Advance with actuator torques held constant over dt.  The surrounding
    /// drive bench chooses dt as one torque-loop tick; substeps only refine
    /// mechanical integration and do not alter network/control scheduling.
    void step(const Eigen::VectorXd& actuatorTorque,
              double dt,
              unsigned substeps = 1) {
        checkVectorSize(actuatorTorque, "actuator torque");
        if (!(dt > 0.0) || substeps == 0)
            throw std::invalid_argument("SerialChainRigidBodyPlant::step: positive dt/substeps required");
        const double h = dt / static_cast<double>(substeps);
        m_lastContact = SerialChainContactDiagnostics{};
        m_lastContact.generalizedTorque = Eigen::VectorXd::Zero(dof());
        for (unsigned i = 0; i < substeps; ++i)
            integrateOneSubstep(actuatorTorque, h);
    }

private:
    void clearTransientState() {
        m_disturbanceTorque = Eigen::VectorXd::Zero(dof());
        m_toolDisturbanceForce.setZero();
        m_lastContact = SerialChainContactDiagnostics{};
        m_lastContact.generalizedTorque = Eigen::VectorXd::Zero(dof());
        m_sticking.assign(dof(), false);
    }

    void checkVectorSize(const Eigen::VectorXd& x, const char* what) const {
        if (x.size() != static_cast<Eigen::Index>(dof()) || !x.allFinite())
            throw std::invalid_argument(
                std::string("SerialChainRigidBodyPlant: invalid ") + what);
    }

    struct ContactEvaluation {
        Eigen::VectorXd generalizedTorque;
        Eigen::Vector3d totalForceWorld{0.0, 0.0, 0.0};
        double totalNormalForce{0.0};
        double maxPenetration{0.0};
        unsigned activePointCount{0};
    };

    Eigen::Matrix<double, 3, Eigen::Dynamic> pointJacobian(
        const Eigen::VectorXd& q,
        const Eigen::Vector3d& pointWorld,
        size_t linkIndex) const {
        Eigen::Matrix<double, 3, Eigen::Dynamic> J =
            m_cfg.chain.jacobian(q.data(), pointWorld).topRows(3);
        // A point fixed to link i is unaffected by distal joints i+1...n-1.
        if (linkIndex < dof()) {
            for (size_t j = linkIndex + 1; j < dof(); ++j)
                J.col(static_cast<Eigen::Index>(j)).setZero();
        }
        return J;
    }

    ContactEvaluation evaluateContacts(const Eigen::VectorXd& q,
                                       const Eigen::VectorXd& qd) const {
        ContactEvaluation out;
        const size_t n = dof();
        out.generalizedTorque = Eigen::VectorXd::Zero(n);
        if (m_cfg.contactSurfaces.empty() || m_cfg.contactPoints.empty())
            return out;

        const auto linkTransforms = m_cfg.chain.linkTransforms(q.data());
        const Eigen::Isometry3d toolTransform =
            linkTransforms.back() * m_cfg.chain.tool();

        for (const auto& point : m_cfg.contactPoints) {
            const bool toolPoint = point.linkIndex == n;
            const Eigen::Isometry3d frame = toolPoint ?
                toolTransform : linkTransforms[point.linkIndex];
            const Eigen::Vector3d p = frame * point.offset;
            const auto J = pointJacobian(q, p, point.linkIndex);
            const Eigen::Vector3d velocity = J * qd;

            for (const auto& surface : m_cfg.contactSurfaces) {
                if (!surface.enabled)
                    continue;

                Eigen::Vector3d normal;
                double penetration = 0.0;
                if (surface.type == RigidBodyContactSurfaceType::Plane) {
                    normal = detail::normalizedOrThrow(
                        surface.planeNormal,
                        "SerialChainRigidBodyPlant: plane normal must be nonzero");
                    const double freeDistance =
                        normal.dot(p - surface.planePoint);
                    penetration = point.radius - freeDistance;
                } else {
                    const Eigen::Vector3d delta = p - surface.center;
                    const double distance = delta.norm();
                    if (!(distance > 1e-12))
                        continue;
                    normal = delta / distance;
                    penetration = point.radius + surface.radius - distance;
                }
                if (penetration <= 0.0)
                    continue;

                const double normalVelocity = normal.dot(velocity);
                const double inwardVelocity = -normalVelocity;
                double normalMagnitude =
                    surface.stiffness * std::pow(penetration, surface.exponent) +
                    surface.damping * inwardVelocity;
                // Unilateral contact cannot pull the robot into the surface.
                normalMagnitude = std::max(0.0, normalMagnitude);

                Eigen::Vector3d force = normal * normalMagnitude;
                const Eigen::Vector3d tangentialVelocity =
                    velocity - normal * normalVelocity;
                const double tangentialSpeed = tangentialVelocity.norm();
                if (surface.frictionCoefficient > 0.0 &&
                    tangentialSpeed > 1e-12 && normalMagnitude > 0.0) {
                    const double width = std::max(
                        1e-9, surface.frictionVelocityWidth);
                    const double frictionMagnitude =
                        surface.frictionCoefficient * normalMagnitude *
                        std::tanh(tangentialSpeed / width);
                    force -= tangentialVelocity / tangentialSpeed *
                             frictionMagnitude;
                }

                out.generalizedTorque += J.transpose() * force;
                out.totalForceWorld += force;
                out.totalNormalForce += normalMagnitude;
                out.maxPenetration = std::max(out.maxPenetration, penetration);
                ++out.activePointCount;
            }
        }
        return out;
    }

    Eigen::VectorXd toolDisturbanceGeneralizedTorque(
        const Eigen::VectorXd& q) const {
        Eigen::VectorXd out = Eigen::VectorXd::Zero(dof());
        if (m_toolDisturbanceForce.isZero(0.0))
            return out;
        const Eigen::Isometry3d tool = m_cfg.chain.forwardKinematics(q);
        const auto J = m_cfg.chain.jacobian(
            q.data(), tool.translation()).topRows(3);
        out = J.transpose() * m_toolDisturbanceForce;
        return out;
    }

    void integrateOneSubstep(const Eigen::VectorXd& actuatorTorque, double h) {
        const size_t n = dof();
        const ContactEvaluation contact = evaluateContacts(m_q, m_qd);
        m_lastContact.generalizedTorque = contact.generalizedTorque;
        m_lastContact.totalForceWorld = contact.totalForceWorld;
        m_lastContact.totalNormalForce = contact.totalNormalForce;
        m_lastContact.maxPenetration = contact.maxPenetration;
        m_lastContact.activePointCount = contact.activePointCount;

        Eigen::MatrixXd M = m_dynamics.massMatrix(m_q);
        M.diagonal() += m_cfg.reflectedRotorInertia;
        const Eigen::VectorXd bias =
            m_dynamics.coriolisVector(m_q, m_qd) +
            m_dynamics.gravityVector(m_q);
        const Eigen::VectorXd netWithoutFriction =
            actuatorTorque + contact.generalizedTorque +
            m_disturbanceTorque + toolDisturbanceGeneralizedTorque(m_q) - bias;

        Eigen::VectorXd friction(n);
        for (size_t i = 0; i < n; ++i) {
            bool sticking = false;
            friction[static_cast<Eigen::Index>(i)] = detail::jointFrictionTorque(
                m_cfg.jointFriction[i], m_qd[static_cast<Eigen::Index>(i)],
                netWithoutFriction[static_cast<Eigen::Index>(i)], &sticking);
            m_sticking[i] = sticking;
        }

        const Eigen::VectorXd rhs = netWithoutFriction + friction;
        const Eigen::VectorXd acceleration = M.ldlt().solve(rhs);
        if (!acceleration.allFinite())
            throw std::runtime_error("SerialChainRigidBodyPlant: non-finite acceleration");

        Eigen::VectorXd newVelocity = m_qd + acceleration * h;
        for (size_t i = 0; i < n; ++i) {
            const auto idx = static_cast<Eigen::Index>(i);
            const double hold = m_cfg.jointFriction[i].coulomb +
                                m_cfg.jointFriction[i].stiction;
            if (m_sticking[i] &&
                std::abs(netWithoutFriction[idx]) <= hold)
                newVelocity[idx] = 0.0;
        }

        // Semi-implicit (symplectic) Euler is substantially better behaved for
        // stiff contact than explicit Euler at the same mechanical substep.
        m_qd = newVelocity;
        m_q += m_qd * h;
    }

    SerialChainRigidBodyPlantConfig m_cfg;
    RNEA m_dynamics;
    Eigen::VectorXd m_q;
    Eigen::VectorXd m_qd;
    Eigen::VectorXd m_disturbanceTorque;
    Eigen::Vector3d m_toolDisturbanceForce{0.0, 0.0, 0.0};
    SerialChainContactDiagnostics m_lastContact;
    std::vector<bool> m_sticking;
};

} // namespace tether::simulation::mechanical
