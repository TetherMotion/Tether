/**
 * @file GenericReNURBSProfile.hpp
 * @brief Generic data structures for ReNURBS — applicable to any sampled curve.
 *
 * @details
 * The original ReNURBS implementation was tightly coupled to velocity
 * profiles (v(s), a(s), j(s), t(s)) with KinematicLimits. This header
 * defines a *generic* layer that works with any sampled curve:
 *
 * - Velocity profiles (parameterized by arc length, constrained by v_lim/a_lim)
 * - Pressure advance offsets (parameterized by time, constrained by ±maxCompensation)
 * - Deconvolution controller outputs (parameterized by time, optionally constrained)
 * - Any other scalar sampled quantity with optional per-sample limits
 *
 * The generic layer sits between the mathematical core (ProfileSplineFitter,
 * which is already fully generic) and domain-specific adapters
 * (VelocityProfileAdapter, PressureAdvanceAdapter).
 *
 * ## Architecture
 *
 * ```
 *   Domain data                    Generic layer
 *   ────────────                   ─────────────
 *   VelocityProfile  ──▶ VelocityProfileAdapter ──┐
 *                                                   ├──▶ SampledCurve
 *   PA offset array ──▶ PressureAdvanceAdapter ──┘       │
 *                                                         ▼
 *                                                  GenericReNURBSBuilder
 *                                                         │
 *                                                         ▼
 *                                                  GenericReNURBSProfile
 *                                                         │
 *                                                         ▼
 *                                                  GenericReNURBSCertifier
 *                                                         │
 *                                                         ▼
 *                                                  ProfileConstraintCertificate
 * ```
 */

#pragma once

#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/SourceReference.hpp"
#include "tether/motion_planner/profile_renurbs/ReNURBSProfile.hpp"

#include <vector>
#include <optional>
#include <string>
#include <stdexcept>
#include <cstddef>
#include <limits>

namespace tether::motion::profile_renurbs {

/**
 * Base exception for ReNURBS certification failures.
 * Defined here (in the base data header) so both the velocity-specific
 * and generic builders can reference it without circular dependencies.
 */
class ReNURBSCertificationError : public std::runtime_error {
public:
    explicit ReNURBSCertificationError(const std::string& msg)
        : std::runtime_error(msg) {}
};

// ===========================================================================
// Generic Sample Representation
// ===========================================================================

/**
 * A single sample of one or more quantities at a parameter value.
 *
 * The parameter can be anything monotonic: arc length, time, or any
 * other independent variable. Each sample carries one or more quantity
 * values and optionally per-quantity upper limits (for constraint
 * preservation).
 */
struct GenericSample {
    /**The independent variable (arc length, time, etc.). */
    double parameter = 0.0;

    /**
     * Quantity values at this sample point. Index corresponds to the
     * quantity index in the QuantitySpec vector.
     */
    std::vector<double> quantities;

    /**
     * Per-quantity upper limit at this sample point. Use +inf for
     * "no limit". If empty, no per-sample limits are provided (the
     * builder will use uniform limits from QuantitySpec, or none).
     */
    std::vector<double> limits;
};

// ===========================================================================
// Generic Configuration
// ===========================================================================

/**How limits are interpreted for a quantity. */
enum class LimitType : uint8_t {
    /**No constraint — pure interpolation, no clamping. */
    None = 0,

    /**
     * Upper limit only: q(u) ≤ limit(u) − safetyMargin.
     * The limit comes from per-sample data (GenericSample::limits).
     */
    UpperPerSample = 1,

    /**
     * Upper limit only: q(u) ≤ uniformLimit − safetyMargin.
     * The limit is a single constant for the entire curve.
     */
    UpperUniform = 2,

    /**
     * Symmetric limit: |q(u)| ≤ uniformLimit − safetyMargin.
     * Used for pressure advance (±maxCompensation) and similar
     * bounded-offset quantities.
     */
    SymmetricUniform = 3,
};

/**Configuration for a single quantity in a generic ReNURBS profile. */
struct QuantitySpec {
    /**Human-readable name (e.g., "velocity", "pressure_offset"). */
    std::string name;

    /**Interpolation tolerance: |B(u_i) − q_i| ≤ epsilon. */
    double epsilon = 1e-4;

    /**Safety margin below the limit envelope. */
    double safetyMargin = 1e-4;

    /**B-spline degree (continuity = degree − 1 inside a segment). */
    int degree = 5;

    /**
     * Optional lower bound (e.g., 0.0 for velocity, or nullopt for
     * quantities that can go negative).
     */
    std::optional<double> lowerBound;

    /**How limits are interpreted for this quantity. */
    LimitType limitType = LimitType::None;

    /**
     * Uniform limit value (used when limitType is UpperUniform or
     * SymmetricUniform). Ignored for None and UpperPerSample.
     */
    double uniformLimit = std::numeric_limits<double>::infinity();
};

/**Generic ReNURBS configuration. */
struct GenericReNURBSConfig {
    /**Master switch. */
    bool enabled = false;

    /**
     * Per-quantity configuration. The order defines the quantity index
     * in GenericSample::quantities and GenericSegmentProfile::quantities.
     */
    std::vector<QuantitySpec> quantities;

    /**Adaptive refinement cap: max control points per segment per quantity. */
    std::size_t maxControlPointsPerSegment = 64;

    /**Refinement grid multiplier (test grid = multiplier × samples). */
    std::size_t refinementGridMultiplier = 10;

    /**Run the certifier after building. */
    bool certify = true;

    /**Lipschitz certificate width goal. */
    double certificationEpsilon = 1e-5;

    /**
     * If true, throw on certification failure; if false, return the
     * profile with the certificate attached (for debugging).
     */
    bool certifyThrowOnFailure = true;
};

// ===========================================================================
// Generic Segment / Profile Representation
// ===========================================================================

/**Segment boundary info (decoupled from PathAdapter). */
struct SegmentInfo {
    /**Parameter range [paramStart, paramEnd] covered by this segment. */
    double paramStart = 0.0;
    double paramEnd = 0.0;

    /**Source reference (G-code traceability, or empty). */
    MotionPlanner::SourceReference sourceRef;

    /**
     * Indices into GenericReNURBSConfig::quantities that must be fit
     * piecewise-linearly through the samples (exact interpolation of the
     * sample values as a degree-1 B-spline) instead of the adaptive
     * smoothing spline. For quantities whose sampled shape is genuinely
     * linear but has slopes far beyond spline reach — e.g. t(s) across a
     * zero-velocity dwell, where dt/ds = 1/v diverges and a high-degree
     * spline would ring or overshoot; or v(s) on the dwell itself, where
     * a smoothing spline rings above the zero samples. The degree-1 fit
     * interpolates the samples exactly and, because both the curve and
     * per-sample limits are piecewise-linear through the same nodes,
     * sample-satisfying limits (q_i ≤ lim_i) are preserved pointwise.
     * Empty = every quantity gets the adaptive spline fit.
     */
    std::vector<std::size_t> piecewiseLinearQuantities;
};

/**
 * NURBS curve result for one quantity in one segment (reuses the
 * existing ReNURBSQuantityCurves struct since it's already generic
 * in its fields — only the naming is velocity-specific, but the
 * data is just "a NURBS curve + fit metadata").
 */
using GenericQuantityCurve = ReNURBSQuantityCurves;

/**All quantity curves for one segment. */
struct GenericSegmentProfile {
    /**Segment index (matches SegmentInfo order). */
    std::size_t segmentIndex = 0;

    /**Parameter range [paramStart, paramEnd]. */
    double paramStart = 0.0;
    double paramEnd = 0.0;

    /**Source reference. */
    MotionPlanner::SourceReference sourceRef;

    /**Per-quantity NURBS curves. Index matches QuantitySpec order. */
    std::vector<GenericQuantityCurve> quantities;

    /**
     * Per-quantity boundary continuity (between this segment and the
     * next). Index matches QuantitySpec order.
     */
    std::vector<ContinuityClass> boundaryContinuity;
};

/**
 * A generic constraint violation (reuses SegmentViolation but with
 * a quantity index instead of a fixed enum).
 */
struct GenericViolation {
    std::size_t segmentIndex = 0;
    std::size_t quantityIndex = 0; /**< Index into QuantitySpec vector */
    std::string quantityName; /**< Human-readable name */
    double parameter = 0.0; /**< Where the violation was detected */
    double value = 0.0; /**< The offending NURBS value */
    double limit = 0.0; /**< The limit at that parameter */
    double overshoot = 0.0; /**< value − limit */
};

/**Generic continuity report for one segment boundary. */
struct GenericContinuityReport {
    std::size_t segmentIndex = 0;
    std::vector<ContinuityClass> perQuantity; /**< Index matches QuantitySpec */
};

/**Certificate produced by the generic certifier. */
struct GenericCertificate {
    bool compliant = true;
    std::vector<GenericViolation> violations;
    double lipschitzWidth = 0.0;
    bool residualBudgetExhausted = false;
    std::vector<GenericContinuityReport> continuity;

    /**
     * Largest |B(u_i) − q_i| observed over all samples and quantities
     * (the interpolation certificate residual).
     */
    double maxInterpolationError = 0.0;

    /**True when every sample is interpolated within its QuantitySpec::epsilon. */
    bool interpolationCompliant = true;
};

/**The complete generic ReNURBS profile. */
struct GenericReNURBSProfile {
    /**Per-segment curves. */
    std::vector<GenericSegmentProfile> perSegment;

    /**Optional certificate. */
    std::optional<GenericCertificate> certificate;

    /**Quantity names (mirrors QuantitySpec::name for convenience). */
    std::vector<std::string> quantityNames;

    /**
     * @brief True if the profile is empty.
     * @return true when no segments have been added.
     */
    bool empty() const noexcept { return perSegment.empty(); }

    /**
     * @brief Number of segments.
     * @return per-segment curve count.
     */
    std::size_t numSegments() const noexcept { return perSegment.size(); }

    /**
     * @brief Number of quantities.
     * @return per-segment quantity count (all segments share the list).
     */
    std::size_t numQuantities() const noexcept { return quantityNames.size(); }
};

// ===========================================================================
// Convenience: convert between generic and velocity-specific structures
// ===========================================================================

/**
 * Convert a GenericReNURBSProfile to a velocity-specific ReNURBSProfile.
 *
 * This is used by the velocity adapter to maintain backward compatibility.
 * The generic profile must have exactly 4 quantities named (in order)
 * "velocity", "acceleration", "jerk", "time".
 *
 * @param generic  Generic profile to convert.
 * @return velocity-specific profile; behavior is undefined when the
 *         required quantity names/order do not match.
 */
ReNURBSProfile toVelocityProfile(const GenericReNURBSProfile& generic);

/**
 * @brief Convert a velocity-specific ReNURBSProfile to a generic one.
 * @param velocity  Velocity profile to convert.
 * @return generic profile with velocity/acceleration/jerk/time quantities.
 */
GenericReNURBSProfile fromVelocityProfile(const ReNURBSProfile& velocity);

/**
 * Convert a GenericCertificate to a velocity-specific
 * ProfileConstraintCertificate.
 *
 * @param generic  Generic certificate to convert.
 * @return velocity-specific certificate.
 */
ProfileConstraintCertificate toVelocityCertificate(
    const GenericCertificate& generic);

} // namespace tether::motion::profile_renurbs
