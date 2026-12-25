/**
 * @file VelocityProfile.hpp
 * @brief Velocity profile abstract base and sampled concrete type.
 *
 * @details
 * This file defines the velocity profile hierarchy used by the motion planner.
 * The base class `VelocityProfile` is a non-template abstract interface that
 * exposes the kinematic quantities along a path as functions of either arc
 * length or time. The concrete `SampledVelocityProfile` stores tabulated
 * points and linearly interpolates between them.
 *
 * Kinematic limit structures (`KinematicLimits`, `AxisLimits`, `PathLimits`)
 * remain in this header because they are consumed throughout the planner.
 *
 * @see VelocityProfiler.hpp for the abstract profiler interface.
 * @see SampledVelocityProfile for the tabulated concrete type.
 */

#pragma once

#include "MathTypes.hpp"
#include "FeedforwardLaw.hpp"
#include <vector>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

namespace MotionPlanner {

/**
 * @brief Highest path derivative represented by a velocity profile.
 *
 * Lower-order profilers must not be interpreted as providing finite jerk or
 * snap at switching points. Consumers that need those derivatives must
 * inspect this value before querying them.
 */
enum class ProfileDerivativeOrder : uint8_t {
    Velocity,
    Acceleration,
    Jerk,
    Snap,
};

// ============================================================================
// Kinematic Limits Configuration
// ============================================================================

/**
 * @brief Per-axis kinematic limits
 */
template<size_t NumAxes, typename T = double>
struct AxisLimits {
    /**Maximum velocity per axis (units/second) */
    std::array<T, NumAxes> maxVelocity;
    
    /**Maximum acceleration per axis (units/second²) */
    std::array<T, NumAxes> maxAcceleration;
    
    /**Maximum jerk per axis (units/second³) - optional */
    std::array<T, NumAxes> maxJerk;

    /**Maximum snap (jerk derivative) per axis (units/second⁴) - optional */
    std::array<T, NumAxes> maxSnap;

    /**
     * @brief Per-axis velocity-feedforward coupling coefficient [seconds].
     *
     * Models a feedforward position offset applied downstream of the
     * velocity planner — pressure advance being the canonical example:
     * the physical axis position is `p_phys(t) = p(t) + c·v(t)` where
     * `c` is this coefficient and `v(t)` the nominal axis velocity.
     *
     * Differentiating the offset chain gives the physical demand the
     * hardware actually executes:
     *
     *   v_phys = v + c·a      (velocity demand)
     *   a_phys = a + c·j      (acceleration demand)
     *   j_phys = j + c·s      (jerk demand)
     *
     * When the coefficient is non-zero the planner tightens this axis's
     * constraint evaluation so that the *physical* quantities — not the
     * nominal ones — stay within maxVelocity/maxAcceleration/maxJerk.
     * Zero (the default) reproduces the classical uncoupled behaviour.
     *
     * Any axis may carry a coupling: multiple extruders in a multi-tool
     * machine each get their own coefficient, and non-extruder auxiliary
     * axes (A/B/C, syringe pumps, ...) couple identically. Axes that are
     * stationary on a piece (tangent/curvature/jounce ≈ 0) contribute no
     * coupling terms there, so inactive tools self-exempt.
     */
    std::array<T, NumAxes> velocityFeedforward;

    /**
     * @brief Per-axis flag: coupling applies only when other axes move.
     *
     * When true, the feedforward coupling for this axis is only
     * enforced at path points where at least one *other* axis has a
     * significant tangent component. This reproduces the classic
     * pressure-advance gate (PA applies to printing moves with X/Y
     * motion, not to extrusion-only retractions) and avoids the
     * near-infeasibility the coupling would otherwise impose on
     * single-axis moves of the coupled axis itself.
     */
    std::array<bool, NumAxes> feedforwardRequiresOtherAxes;

    /**
     * @brief Per-axis nonlinear feedforward compensation laws.
     *
     * Generalization of `velocityFeedforward` to velocity-dependent
     * compensation laws — power-law and Cross-WLF pressure advance being
     * the canonical examples. The physical axis position is
     * `p_phys(t) = p(t) + f(v_axis(t))` with `f` the law stored here;
     * the planner folds the law's exact derivatives into the coupled
     * constraint algebra (see `FeedforwardLaw` for the demand chain).
     *
     * Resolution per axis: a non-null entry here takes precedence over
     * the scalar `velocityFeedforward` coefficient of the same axis
     * (which is the degenerate linear law). Both may be zero/null —
     * the axis then behaves classically. The
     * `feedforwardRequiresOtherAxes` gate applies identically to
     * scalar and nonlinear coupling.
     *
     * Laws are immutable and shared by const-pointer: copying axis
     * limits copies the handle, not the law.
     */
    std::array<FeedforwardLawPtr, NumAxes> feedforwardLaws;

    /**Whether jerk limits are enabled */
    bool jerkLimitEnabled = false;

    /**Whether snap limits are enabled */
    bool snapLimitEnabled = false;

    /**
     * @brief Default constructor with typical machine limits
     */
    AxisLimits() {
        maxVelocity.fill(T(100));      // 100 units/sec
        maxAcceleration.fill(T(500));   // 500 units/sec²
        maxJerk.fill(T(5000));          // 5000 units/sec³
        maxSnap.fill(T(50000));         // 50000 units/sec⁴
        velocityFeedforward.fill(T(0));
        feedforwardRequiresOtherAxes.fill(false);
    }

    /**
     * @brief Constructor with uniform limits
     * @param vel Per-axis velocity limit [units/s].
     * @param accel Per-axis acceleration limit [units/s^2].
     * @param jerk Per-axis jerk limit; 0 disables jerk limiting.
     * @param snap Per-axis snap limit; 0 disables snap limiting.
     */
    AxisLimits(T vel, T accel, T jerk = T(0), T snap = T(0)) {
        maxVelocity.fill(vel);
        maxAcceleration.fill(accel);
        maxJerk.fill(jerk);
        maxSnap.fill(snap);
        velocityFeedforward.fill(T(0));
        feedforwardRequiresOtherAxes.fill(false);
        jerkLimitEnabled = (jerk > T(0));
        snapLimitEnabled = (snap > T(0));
    }

    /**True when any axis carries a non-zero feedforward coupling. */
    bool hasFeedforwardCoupling() const {
        for (size_t i = 0; i < NumAxes; ++i) {
            if (velocityFeedforward[i] != T(0)) return true;
            if (feedforwardLaws[i]) return true;
        }
        return false;
    }
};

/**
 * @brief Path-level kinematic limits
 */
template<typename T = double>
struct PathLimits {
    /**Maximum tangential velocity along path */
    T maxPathVelocity = T(100);
    
    /**Maximum tangential acceleration along path */
    T maxPathAcceleration = T(500);
    
    /**Maximum tangential jerk along path */
    T maxPathJerk = T(5000);

    /**Maximum tangential snap (jerk derivative) along path */
    T maxPathSnap = T(50000);

    /**Maximum centripetal acceleration (limits velocity on curves) */
    T maxCentripetalAcceleration = T(500);

    /**Whether jerk limits are enabled */
    bool jerkLimitEnabled = false;

    /**Whether snap limits are enabled */
    bool snapLimitEnabled = false;
};

/**
 * @brief Combined kinematic limits
 */
template<size_t NumAxes, typename T = double>
struct KinematicLimits {
    AxisLimits<NumAxes, T> axis;
    PathLimits<T> path;

    /**
     * Optional Euclidean norm limits over a subset of axes. This models
     * machine-tool/Cartesian limits correctly when additional synchronized
     * process axes (notably extrusion) are represented in the path
     * coordinate vector: bit i selects axis i, and the corresponding
     * velocity/acceleration caps apply to the Euclidean norm of the
     * selected components rather than to the full path coordinate norm.
     * Zero mask or non-positive limits disable the subspace constraint.
     */
    uint32_t subspaceAxisMask = 0;
    T maxSubspaceVelocity = T(0);
    T maxSubspaceAcceleration = T(0);

    /** Euclidean norm of the tangent components selected by
        subspaceAxisMask. */
    T subspaceTangentNorm(const Vec<NumAxes, T>& tangent) const {
        if (!subspaceAxisMask)
            return T(0);
        T sumSq = T(0);
        for (size_t i = 0; i < NumAxes && i < 32; ++i) {
            if (subspaceAxisMask & (uint32_t(1) << i))
                sumSq += tangent[i] * tangent[i];
        }
        return std::sqrt(sumSq);
    }

    /** Scalar-path velocity cap implied by the configured subspace
        Euclidean velocity limit. Returns infinity when disabled or when
        the path has no component in the limited subspace. */
    T maxSubspaceVelocityForDirection(
        const Vec<NumAxes, T>& tangent) const {
        const T n = subspaceTangentNorm(tangent);
        if (n <= MathConstants::EPSILON || maxSubspaceVelocity <= T(0))
            return std::numeric_limits<T>::infinity();
        return maxSubspaceVelocity / n;
    }

    /** Scalar-path tangential-acceleration cap implied by the configured
        subspace Euclidean acceleration limit. Returns infinity when
        disabled or when the path has no component in the subspace. */
    T maxSubspaceAccelerationForDirection(
        const Vec<NumAxes, T>& tangent) const {
        const T n = subspaceTangentNorm(tangent);
        if (n <= MathConstants::EPSILON || maxSubspaceAcceleration <= T(0))
            return std::numeric_limits<T>::infinity();
        return maxSubspaceAcceleration / n;
    }

    /**
     * Exact scalar-acceleration interval imposed by the Euclidean
     * subspace acceleration limit.
     *
     * For arc-length speed v and scalar tangential acceleration a, the
     * axis-space acceleration is qddot = T·a + K·v², where K is the
     * curvature vector d²p/ds². Restricting the Euclidean norm of the
     * components selected by subspaceAxisMask gives the quadratic
     * inequality
     *
     *   (T·T) a² + 2v²(T·K)a + v⁴(K·K) ≤ Amax²
     *
     * over the selected subspace. Unlike a direction-only cap, this
     * accounts for curvature consuming acceleration authority and for
     * the selected-subspace tangential/curvature cross term that appears
     * when synchronized non-spatial axes participate in the path
     * parameterization. Returns lo > hi when the velocity itself is
     * infeasible at this point.
     */
    std::pair<T, T> subspaceAccelerationBounds(
        const Vec<NumAxes, T>& tangent,
        const Vec<NumAxes, T>& curvature,
        T velocity) const {
        constexpr T inf = std::numeric_limits<T>::infinity();
        if (!subspaceAxisMask || maxSubspaceAcceleration <= T(0))
            return {-inf, inf};

        T tt = T(0), tk = T(0), kk = T(0);
        for (size_t i = 0; i < NumAxes && i < 32; ++i) {
            if (!(subspaceAxisMask & (uint32_t(1) << i)))
                continue;
            tt += tangent[i] * tangent[i];
            tk += tangent[i] * curvature[i];
            kk += curvature[i] * curvature[i];
        }

        const T v2 = velocity * velocity;
        const T v4 = v2 * v2;
        const T limit2 =
            maxSubspaceAcceleration * maxSubspaceAcceleration;
        if (tt <= MathConstants::EPSILON) {
            if (v4 * kk > limit2)
                return {T(1), T(-1)};
            return {-inf, inf};
        }

        // discriminant of tt·a² + 2v²tk·a + (v⁴kk − Amax²) = 0
        const T disc = v4 * (tk * tk - tt * kk) + tt * limit2;
        if (disc < T(0))
            return {T(1), T(-1)};
        const T root = std::sqrt(std::max(T(0), disc));
        const T center = -v2 * tk;
        return {(center - root) / tt, (center + root) / tt};
    }
    
    /**
     * @brief Compute maximum velocity at a path point given direction
     *
     * The velocity is limited by per-axis constraints transformed to
     * the path tangent direction.
     *
     * @param tangent Unit path tangent in axis space.
     * @return Largest tangential velocity allowed by axis and path limits.
     */
    T maxVelocityForDirection(const Vec<NumAxes, T>& tangent) const {
        T minVel = path.maxPathVelocity;
        minVel = std::min(minVel, maxSubspaceVelocityForDirection(tangent));
        
        for (size_t i = 0; i < NumAxes; ++i) {
            if (std::abs(tangent[i]) > MathConstants::EPSILON) {
                T axisVel = axis.maxVelocity[i] / std::abs(tangent[i]);
                minVel = std::min(minVel, axisVel);
            }
        }
        
        return minVel;
    }
    
    /**
     * @brief Compute maximum tangential acceleration for a direction and
     *        velocity, accounting for the centripetal load.
     *
     * WI-P2: If maxPathAcceleration is a magnitude limit, the available
     * tangential part is sqrt(a_path² − (v²κ)²). The centripetal load
     * v²κ is subtracted from the total acceleration budget before
     * computing the tangential limit. The dead `return 0` branch (which
     * was unreachable because v_lim already enforces v²κ ≤ a_cent) has
     * been removed.
     *
     * @param tangent Unit tangent vector at the path point.
     * @param curvature Curvature at the path point (≥ 0).
     * @param velocity Current velocity (for centripetal load computation).
     * @return Maximum tangential acceleration (≥ 0).
     */
    T maxAccelerationForDirection(const Vec<NumAxes, T>& tangent,
                                   T curvature,
                                   T velocity) const {
        if (path.maxPathAcceleration <= T(0)) return T(0);
        // WI-P2: Centripetal load v²κ consumes part of the total
        // acceleration budget. The available tangential acceleration is
        // sqrt(a_path² − (v²κ)²) when maxPathAcceleration is a magnitude
        // limit. If the centripetal load exceeds the budget, tangential
        // acceleration is zero (all budget consumed by centripetal).
        T centripetalAccel = velocity * velocity * curvature;
        T aPath = path.maxPathAcceleration;

        T availableTangential;
        if (centripetalAccel >= aPath) {
            // Centripetal load consumes the entire budget.
            availableTangential = T(0);
        } else {
            availableTangential = std::sqrt(aPath * aPath
                                            - centripetalAccel * centripetalAccel);
        }

        availableTangential = std::min(
            availableTangential,
            maxSubspaceAccelerationForDirection(tangent));

        // Per-axis acceleration limits (tangential projection).
        for (size_t i = 0; i < NumAxes; ++i) {
            if (std::abs(tangent[i]) > MathConstants::EPSILON) {
                T axisAccel = axis.maxAcceleration[i] / std::abs(tangent[i]);
                availableTangential = std::min(availableTangential, axisAccel);
            }
        }

        return availableTangential;
    }
};

// Backwards-compatible aliases used in tests
using KinematicLimits2D = KinematicLimits<2, double>;


// ============================================================================
// Velocity Profile Point
// ============================================================================

/**
 * @brief A point on the velocity profile
 */
struct VelocityProfilePoint {
    /**Arc length position along path */
    double arcLength = 0.0;
    
    /**Velocity at this point */
    double velocity = 0.0;
    
    /**
     * Acceleration at this point (interval-average finite-difference
     * approximation for BasicTOPPRA; analytic from carried state for
     * JerkConstrainedTOPPRA after WI-8).
     */
    double acceleration = 0.0;

    /**
     * Jerk at this point (units/second³), when the producer represents it.
     * A default zero is only storage compatibility for lower-order sampled
     * profiles; callers must use `VelocityProfile::hasJerk()` before
     * interpreting it as a physical jerk value.
     */
    double jerk = 0.0;
    
    /**Time to reach this point from path start */
    double time = 0.0;

    /**
     * Velocity limit at this point (the v_lim(s) used by the profiler).
     * Populated by the profiler so downstream consumers (e.g. ReNURBS)
     * can check constraint preservation against the *exact* limits the
     * profiler used, without reconstructing them. Default +infinity so
     * hand-built profiles (e.g. in tests) remain unconstrained.
     */
    double velocityLimit = std::numeric_limits<double>::infinity();

    /**
     * Tangential acceleration limit at this point (the a_max(s) used by
     * the profiler). Default +infinity for backward compatibility.
     */
    double accelerationLimit = std::numeric_limits<double>::infinity();

    /**Limiting factor (for debugging) */
    enum class LimitType : uint8_t {
        None,
        ForwardAccel,
        BackwardDecel,
        Curvature,
        AxisVelocity,
        AxisAcceleration,
        FeedRate,
        Jerk
    } limitedBy = LimitType::None;
};

// ============================================================================
// Velocity Profile Abstract Base
// ============================================================================

/**
 * @brief Abstract base class for a velocity profile along a path.
 *
 * All queries are in double precision and clamped to the valid domain by
 * concrete derived classes.
 */
class VelocityProfile {
public:
    virtual ~VelocityProfile() = default;

    /**
     * Velocity at the given arc length.
     * @param arcLength Position along the path [units]; clamped to the domain.
     * @return Tangential velocity [units/s].
     */
    virtual double velocityAt(double arcLength) const = 0;

    /**
     * Acceleration at the given arc length.
     * @param arcLength Position along the path [units]; clamped to the domain.
     * @return Tangential acceleration [units/s^2].
     */
    virtual double accelerationAt(double arcLength) const = 0;

    /**
     * Jerk at the given arc length.
     * @param arcLength Position along the path [units]; clamped to the domain.
     * @return Tangential jerk [units/s^3]; 0 when not modeled.
     */
    virtual double jerkAt(double arcLength) const = 0;

    /**
     * Time at the given arc length.
     * @param arcLength Position along the path [units]; clamped to the domain.
     * @return Elapsed time [s] when the path point is reached.
     */
    virtual double timeAt(double arcLength) const = 0;

    /**
     * Arc length at the given time.
     * @param time Elapsed time [s]; clamped to [0, totalTime()].
     * @return Path position [units] at that time.
     */
    virtual double arcLengthAt(double time) const = 0;

    /**
     * Time immediately before crossing `arcLength`, before any
     * zero-progress dwell at that position.
     *
     * Default: same as `timeAt()`. Profiles that can represent a dwell
     * discontinuity override this.
     */
    virtual double timeAtLeft(double arcLength) const { return timeAt(arcLength); }

    /**
     * Time immediately after all contiguous zero-progress dwells at
     * `arcLength`.
     *
     * Default: same as `timeAt()`.
     */
    virtual double timeAtRight(double arcLength) const { return timeAt(arcLength); }

    /**
     * Whether side-aware time queries are exact at this position. False
     * means the default one-sided fallback is in use.
     */
    virtual bool hasSideAwareTimeAt(double arcLength) const {
        (void)arcLength;
        return false;
    }

    /**
     * True only when `points()` is the exact piecewise-linear representation
     * of the profile, not merely a diagnostic sampling.
     */
    virtual bool hasExactRepresentedPoints() const { return false; }

    /**
     * Total traversal time.
     * @return Duration of the whole profile [s].
     */
    virtual double totalTime() const = 0;

    /**
     * Total path length.
     * @return Arc length of the whole profile [units].
     */
    virtual double totalLength() const = 0;

    /**
     * Highest path derivative represented by this profile.
     * @return Derivative order the profile models (acceleration or higher).
     */
    virtual ProfileDerivativeOrder derivativeOrder() const {
        return ProfileDerivativeOrder::Acceleration;
    }

    /**
     * Whether `jerkAt()` has a physically meaningful value.
     * @return true when the profile models jerk or a higher derivative.
     */
    bool hasJerk() const {
        return derivativeOrder() >= ProfileDerivativeOrder::Jerk;
    }

    /**
     * Whether the profile is generated by a snap-limited trajectory.
     * @return true when the profile models snap or a higher derivative.
     */
    bool hasSnap() const {
        return derivativeOrder() >= ProfileDerivativeOrder::Snap;
    }

    /**
     * Tabulated points, if available. The default implementation returns
     * an empty vector; SampledVelocityProfile and AnalyticalSSRVelocityProfile
     * override it with their actual tabulated representation.
     * @return Read-only view of the tabulated profile points.
     */
    virtual const std::vector<VelocityProfilePoint>& points() const {
        static const std::vector<VelocityProfilePoint> empty;
        return empty;
    }
};

// ============================================================================
// Sampled Velocity Profile
// ============================================================================

/**
 * @brief Tabulated velocity profile with linear interpolation.
 *
 * This is the concrete profile type produced by the discrete TOPPRA and
 * S-curve profilers. It stores points sampled along arc length and
 * interpolates velocity, acceleration, jerk, and time as functions of
 * arc length; arc length is recovered as a function of time by linear
 * interpolation over the time coordinate.
 */
class SampledVelocityProfile : public VelocityProfile {
public:
    using Point = VelocityProfilePoint;

    SampledVelocityProfile() = default;

    /**
     * @brief Get velocity at arc length position
     * @param arcLength Position along the path [units]; clamped to the samples.
     * @return Interpolated tangential velocity [units/s].
     */
    double velocityAt(double arcLength) const override {
        return interpolate(&Point::velocity, arcLength);
    }

    /**
     * @brief Get acceleration at arc length position
     * @param arcLength Position along the path [units]; clamped to the samples.
     * @return Interpolated tangential acceleration [units/s^2].
     */
    double accelerationAt(double arcLength) const override {
        return interpolate(&Point::acceleration, arcLength);
    }

    /**
     * @brief Get jerk at arc length position
     * @param arcLength Position along the path [units]; clamped to the samples.
     * @return Interpolated tangential jerk [units/s^3].
     */
    double jerkAt(double arcLength) const override {
        return interpolate(&Point::jerk, arcLength);
    }

    /**
     * @brief Get time at arc length position
     * @param arcLength Position along the path [units]; clamped to the samples.
     * @return Interpolated elapsed time [s].
     */
    double timeAt(double arcLength) const override {
        return interpolate(&Point::time, arcLength);
    }

    /**
     * @brief Get arc length at time
     * @param time Elapsed time [s]; clamped to [0, totalTime()].
     * @return Interpolated path position [units].
     */
    double arcLengthAt(double time) const override {
        if (points_.empty()) return 0.0;

        // Right-continuous convention: at a repeated timestamp, select the
        // last sample at that time. This preserves the state after an
        // instantaneous representation boundary without a zero denominator.
        auto it = std::upper_bound(points_.begin(), points_.end(), time,
            [](double t, const Point& p) { return t < p.time; });

        if (it == points_.begin()) {
            return points_.front().arcLength;
        }
        if (it == points_.end()) {
            return points_.back().arcLength;
        }

        auto prev = it - 1;
        const double dt = it->time - prev->time;
        if (dt <= std::numeric_limits<double>::epsilon()) {
            return prev->arcLength;
        }
        double alpha = (time - prev->time) / dt;
        return prev->arcLength * (1.0 - alpha) + it->arcLength * alpha;
    }

    /**
     * @brief Total time to traverse the path
     * @return Timestamp of the last sample [s].
     */
    double totalTime() const override {
        return points_.empty() ? 0.0 : points_.back().time;
    }

    /**
     * @brief Total path length
     * @return Arc length of the last sample [units].
     */
    double totalLength() const override {
        return points_.empty() ? 0.0 : points_.back().arcLength;
    }

    /**
     * @brief Access profile points
     * @return Mutable view of the tabulated profile points.
     */
    const std::vector<Point>& points() const override { return points_; }
    std::vector<Point>& points() { return points_; }

    /**
     * @brief Add a profile point
     * @param point Sample appended to the end of the table.
     */
    void addPoint(Point point) {
        points_.push_back(std::move(point));
    }

    /**
     * @brief Reserve space for points
     * @param n Number of samples to preallocate.
     */
    void reserve(size_t n) { points_.reserve(n); }

    /**
     * @brief Clear all points
     */
    void clear() { points_.clear(); }

    ProfileDerivativeOrder derivativeOrder() const override {
        return ProfileDerivativeOrder::Acceleration;
    }

    /**
     * `points_` is the exact piecewise-linear representation.
     */
    bool hasExactRepresentedPoints() const override { return true; }

    /**
     * A sampled profile can represent a dwell time discontinuity only if
     * duplicate boundary samples were actually inserted.
     */
    bool hasSideAwareTimeAt(double arcLength) const override {
        return repeatedRange(arcLength).second > repeatedRange(arcLength).first + 1;
    }

    double timeAtLeft(double arcLength) const override {
        const auto [lo, hi] = repeatedRange(arcLength);
        if (hi > lo + 1) return points_[lo].time;
        return interpolate(&Point::time, arcLength);
    }

    double timeAtRight(double arcLength) const override {
        const auto [lo, hi] = repeatedRange(arcLength);
        if (hi > lo + 1) return points_[hi - 1].time;
        return interpolate(&Point::time, arcLength);
    }

private:
    std::vector<Point> points_;

    /**
     * Half-open index range [lo,hi) of samples whose arc length is within
     * the repeated-position epsilon of `arcLength`.
     */
    std::pair<std::size_t, std::size_t> repeatedRange(double arcLength) const {
        if (points_.empty()) return {0, 0};
        const double eps = std::max(1e-12, totalLength() * 1e-12);
        const double loS = arcLength - eps;
        const double hiS = arcLength + eps;
        auto lo = std::lower_bound(points_.begin(), points_.end(), loS,
                                   [](const Point& p, double v) {
                                       return p.arcLength < v;
                                   });
        auto hi = std::upper_bound(points_.begin(), points_.end(), hiS,
                                   [](double v, const Point& p) {
                                       return v < p.arcLength;
                                   });
        return {static_cast<std::size_t>(lo - points_.begin()),
                static_cast<std::size_t>(hi - points_.begin())};
    }

    using Field = double Point::*;

    double interpolate(Field field, double arcLength) const {
        if (points_.empty()) return 0.0;

        // Use the right-most equal sample. In particular, `timeAt()` at a
        // dwell position returns the end of that dwell rather than its start.
        auto it = std::upper_bound(points_.begin(), points_.end(), arcLength,
            [](double s, const Point& p) { return s < p.arcLength; });

        if (it == points_.begin()) {
            return points_.front().*field;
        }
        if (it == points_.end()) {
            return points_.back().*field;
        }

        auto prev = it - 1;
        const double ds = it->arcLength - prev->arcLength;
        if (std::abs(ds) <= std::numeric_limits<double>::epsilon()) {
            return (*prev).*field;
        }
        double alpha = (arcLength - prev->arcLength) / ds;
        return (*prev).*field * (1.0 - alpha) + (*it).*field * alpha;
    }
};

// ============================================================================
// Type Aliases
// ============================================================================

template<size_t N>
using AxisLimitsN = AxisLimits<N, double>;
using AxisLimits3D = AxisLimits<3, double>;

using PathLimitsD = PathLimits<double>;

template<size_t N>
using KinematicLimitsN = KinematicLimits<N, double>;
using KinematicLimits3D = KinematicLimits<3, double>;

/**Backward-compatible alias for the old concrete sampled profile type. */
using VelocityProfileD = SampledVelocityProfile;

}  // namespace MotionPlanner
