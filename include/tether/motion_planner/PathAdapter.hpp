/**
 * @file PathAdapter.hpp
 * @brief Adapter bridging the new `tether::motion` geometry core to the
 *        old `MotionPlanner` template API used by MotionPlan/VelocityProfile.
 *
 * @details
 * The new geometry core (`tether::motion::PiecewiseNurbsPath`) uses
 * runtime dimension (`RVec`) and has no source-reference tracking. The
 * old `MotionPlanner::PiecewiseNURBSPath<Dim, T>` was templated and
 * carried `SourceReference` per segment.
 *
 * This adapter wraps the new type and provides the old API so that
 * `MotionPlan` and `VelocityProfile` can use the new geometry core
 * with minimal changes. Source references are stored alongside the
 * pieces.
 *
 * The adapter also provides a `PathBuilderAdapter` that replaces the
 * old `PathBuilder<Dim, T>`, using `SegmentConverter` + `PathBlender`
 * to build the path.
 */
#pragma once

#include "tether/motion_planner/MathTypes.hpp"
#include "tether/motion_planner/MotionSegment.hpp"
#include "tether/motion_planner/SourceReference.hpp"
#include "tether/motion_planner/blend/BlendSpec.hpp"
#include "tether/motion_planner/blend/PathBlender.hpp"
#include "tether/motion_planner/blend/PHQuinticBlendBuilder.hpp"
#include "tether/motion_planner/blend/SegmentConverter.hpp"
#include "tether/motion_planner/geometry/CertifiedCurvatureSampler.hpp"
#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

namespace MotionPlanner {

/**Evaluation result matching the old `NURBSPathEvaluation<Dim, T>`. */
template <size_t Dim, typename T = double>
struct PathAdapterEvaluation {
    Vec<Dim, T> position;
    Vec<Dim, T> tangent;
    Vec<Dim, T> velocity;
    Vec<Dim, T> acceleration;
    Vec<Dim, T> normal;
    Vec<Dim, T> jerk;
    T arcLength = T(0);
    T globalParameter = T(0);
    T localParameter = T(0);
    T curvature = T(0);
    size_t segmentIndex = 0;
    SourceReference sourceRef;
};

/**A segment in the adapter path, matching the old `NURBSPathSegmentInfo`. */
template <size_t Dim, typename T = double>
struct PathAdapterSegment {
    SourceReference sourceRef;
    T cumulativeArcLength = T(0);
    T arcLength = T(0);
    // The underlying NURBS piece (reference into the PiecewiseNurbsPath).
    // We don't expose the curve directly; callers use the path API.

    /**
     * Per-segment maximum velocity (from G-code F-value, mm/s).
     * Default +infinity means "not set" — the global feedRate is used.
     */
    T maxVelocity = std::numeric_limits<T>::infinity();

    /**
     * Corner velocity at the segment start (junction with previous segment).
     * Default +infinity means "no corner limit".
     */
    T entryCornerVelocity = std::numeric_limits<T>::infinity();

    /**
     * Corner velocity at the segment end (junction with next segment).
     * Default +infinity means "no corner limit".
     */
    T exitCornerVelocity = std::numeric_limits<T>::infinity();
};

/**
 * Adapter wrapping `tether::motion::PiecewiseNurbsPath` with the old
 * `PiecewiseNURBSPath<Dim, T>` API.
 */
/** Corner-velocity stamping policy for exact/unblended junctions. */
enum class CornerVelocityMode {
    /// Do not infer a junction speed constraint (legacy behavior).
    LegacyUnconstrained,
    /// Stop at tangent-discontinuous corners; physically valid exact path.
    ExactStop,
    /// Geometric/Klipper junction-deviation speed heuristic.
    JunctionDeviation,
    /// Legacy Tether inverse-angle heuristic retained for existing callers.
    LegacyJunctionDeviation,
};

template <size_t Dim, typename T = double>
class PathAdapter {
public:
    using Point = Vec<Dim, T>;
    using Evaluation = PathAdapterEvaluation<Dim, T>;
    using SegmentInfo = PathAdapterSegment<Dim, T>;

    PathAdapter() = default; // empty adapter; path_ is nullopt.

    /**
     * Construct from a `tether::motion::PiecewiseNurbsPath` and a list
     * of source references (one per piece).
     * @param path        Source path (moved in).
     * @param sourceRefs  Per-piece source references.
     */
    explicit PathAdapter(tether::motion::PiecewiseNurbsPath path,
                         std::vector<SourceReference> sourceRefs = {})
        : path_(std::move(path))
        , sourceRefs_(std::move(sourceRefs)) {
        if (sourceRefs_.size() < path_->numPieces()) {
            sourceRefs_.resize(path_->numPieces());
        }
        phData_.resize(path_->numPieces()); // all empty by default
        rebuildSegmentInfo();
    }

    /**
     * Construct with PHData sidecar (Phase 5.4 fast path).
     * @param path Piecewise-NURBS path to wrap
     * @param sourceRefs G-code source reference per piece
     * @param phData PH-quintic sidecar data per piece (empty optional = none)
     */
    explicit PathAdapter(tether::motion::PiecewiseNurbsPath path,
                         std::vector<SourceReference> sourceRefs,
                         std::vector<std::optional<tether::motion::PHData>> phData)
        : path_(std::move(path))
        , sourceRefs_(std::move(sourceRefs))
        , phData_(std::move(phData)) {
        if (sourceRefs_.size() < path_->numPieces()) {
            sourceRefs_.resize(path_->numPieces());
        }
        if (phData_.size() < path_->numPieces()) {
            phData_.resize(path_->numPieces());
        }
        rebuildSegmentInfo();
    }

    // ========================================================================
    // Segment Management (old API)
    // ========================================================================

    size_t numSegments() const noexcept {
        return path_ ? path_->numPieces() : 0;
    }
    bool empty() const noexcept { return numSegments() == 0; }

    const SegmentInfo& getSegment(size_t index) const {
        return segments_.at(index);
    }

    const std::vector<SegmentInfo>& segments() const noexcept {
        return segments_;
    }

    /**
     * Access the underlying new-type path.
     * @return Wrapped PiecewiseNurbsPath
     */
    const tether::motion::PiecewiseNurbsPath& inner() const {
        return *path_;
    }

    /**
     * True if the adapter holds a real path (not default-constructed).
     * @return `true` when a path is present
     */
    bool hasInner() const noexcept { return path_.has_value(); }

    /**
     * Access the lazy certified curvature sampler for this path.
     * The sampler is constructed on first call and memoized; it is
     * bound to the underlying PiecewiseNurbsPath and samples per span
     * on demand. See CertifiedCurvatureSampler.hpp for the algorithm.
     * @throws std::runtime_error if the adapter is empty (no path).
     * @return Memoized curvature sampler bound to this path
     */
    const tether::motion::CertifiedCurvatureSampler& curvatureSampler() const {
        if (!path_) {
            throw std::runtime_error(
                "PathAdapter::curvatureSampler: adapter is empty");
        }
        if (!curvatureSampler_) {
            curvatureSampler_ =
                std::make_shared<tether::motion::CertifiedCurvatureSampler>(
                    *path_);
        }
        return *curvatureSampler_;
    }

    /**
     * PHData sidecar per piece: phData(i) is populated iff piece i is a
     * PH quintic blend curve. When present, enables closed-form arc
     * length / curvature (M16–M19, Phase 5.4 fast path).
     * Returns an empty optional if the adapter is empty or the piece
     * has no PHData.
     * @param pieceIndex Piece index
     * @return PHData for the piece, or empty optional
     */
    const std::optional<tether::motion::PHData>& phData(
        std::size_t pieceIndex) const {
        if (pieceIndex < phData_.size()) return phData_[pieceIndex];
        static const std::optional<tether::motion::PHData> empty;
        return empty;
    }

    /**
     * True if any piece has PHData (i.e. PH fast path is available).
     * @return `true` when at least one piece carries PHData
     */
    bool hasPHData() const noexcept {
        for (const auto& ph : phData_) if (ph) return true;
        return false;
    }

    // ========================================================================
    // Arc Length (old API)
    // ========================================================================

    T totalLength() const noexcept {
        return path_ ? static_cast<T>(path_->totalLength()) : T(0);
    }

    T totalArcLength() const noexcept {
        return totalLength();
    }

    // ========================================================================
    // Evaluation (old API)
    // ========================================================================

    Evaluation evaluateAtArcLength(T s) const {
        return evaluateFullAtArcLength(s);
    }

    T curvatureAtArcLength(T s) const {
        return evaluateFullAtArcLength(s).curvature;
    }

    Evaluation evaluateFullAtArcLength(T s) const {
        Evaluation result;
        result.arcLength = s;

        if (!path_ || path_->numPieces() == 0) return result;

        // Clamp s to [0, totalLength].
        const T total = totalLength();
        if (s < T(0)) s = T(0);
        if (s > total) s = total;

        // Locate the piece.
        auto loc = path_->locate(static_cast<double>(s));
        const size_t segIndex = loc.piece;
        const double localS = loc.localS;

        result.segmentIndex = segIndex;
        result.localParameter = static_cast<T>(localS);
        if (segIndex < sourceRefs_.size()) {
            result.sourceRef = sourceRefs_[segIndex];
        }

        // Evaluate using the new geometry core.
        // Order 2 gives position, tangent, curvature.
        //
        // Phase 5.4 PH fast path: when this piece carries PHData, use the
        // (M19) polynomial Newton inversion (s → ξ) instead of the
        // NurbsCurve quadrature-based invertLength. The position/tangent/
        // curvature are then evaluated on the NurbsCurve at the
        // corresponding parameter u — same curve, faster inversion.
        tether::motion::ArcDerivatives derivs;
        if (segIndex < phData_.size() && phData_[segIndex]) {
            const auto& ph = *phData_[segIndex];
            const double xi = tether::motion::PHQuinticBlendBuilder::invertArcLength(ph, localS);
            const auto& piece = path_->piece(segIndex);
            const double uMin = piece.knotMin();
            const double uMax = piece.knotMax();
            const double u = uMin + xi * (uMax - uMin);
            derivs = piece.arcDerivatives(u, 2);
        } else {
            derivs = path_->evaluate(static_cast<double>(s), 2);
        }
        result.position = toVec<Dim, T>(derivs.position);
        result.tangent = toVec<Dim, T>(derivs.tangent);
        result.velocity = result.tangent;
        result.curvature = static_cast<T>(derivs.curvature.norm());
        // normal = curvature direction (if nonzero).
        const double kappaNorm = derivs.curvature.norm();
        if (kappaNorm > 1e-12) {
            tether::motion::RVec n = derivs.curvature * (1.0 / kappaNorm);
            result.normal = toVec<Dim, T>(n);
        }

        if (total > T(0)) {
            result.globalParameter = s / total;
        }

        return result;
    }

    Point evaluatePositionAtArcLength(T s) const {
        return evaluateFullAtArcLength(s).position;
    }

    /**
     * Position-only evaluation at arc length. Uses order-0 geometry
     * (no tangent/curvature), which never throws on degenerate
     * junctions — unlike evaluateAtArcLength, which evaluates order 2
     * and can raise domain_error where |C'| ~ 0.
     */
    Point evaluatePositionOnlyAtArcLength(T s) const {
        if (!path_ || path_->numPieces() == 0)
            return Point{};
        const T total = totalLength();
        if (s < T(0))
            s = T(0);
        if (s > total)
            s = total;
        return toVec<Dim, T>(
            path_->evaluatePosition(static_cast<double>(s)));
    }

    struct PositionSegmentEvaluation {
        Point position{};
        size_t segmentIndex = 0;
        T segmentProgress = T(0); ///< local arc length / piece length
    };

    /** Position-only evaluation plus piece-local execution metadata.
     * This is the same order-0/non-throwing path as
     * evaluatePositionOnlyAtArcLength(), but avoids a second piece lookup
     * for consumers that attach per-piece synchronization metadata. */
    PositionSegmentEvaluation evaluatePositionAndSegmentAtArcLength(T s) const {
        if (!path_ || path_->numPieces() == 0)
            return {};
        const T total = totalLength();
        if (s < T(0))
            s = T(0);
        if (s > total)
            s = total;
        const auto loc = path_->locate(static_cast<double>(s));
        const auto& piece = path_->piece(loc.piece);
        const double u = piece.invertLength(loc.localS);
        const double len = piece.length();
        PositionSegmentEvaluation out;
        out.position = toVec<Dim, T>(piece.evaluate(u));
        out.segmentIndex = loc.piece;
        out.segmentProgress = len > 0.0
            ? static_cast<T>(loc.localS / len) : T(0);
        return out;
    }

    SourceReference sourceRefAtArcLength(T s) const {
        return evaluateFullAtArcLength(s).sourceRef;
    }

    /**
     * Find arc length position for a given G-code line number.
     * @param lineNumber Source line number to locate
     * @return Cumulative arc length at that line, or nullopt when absent
     */
    std::optional<T> findArcLengthForLine(size_t lineNumber) const {
        for (const auto& seg : segments_) {
            if (seg.sourceRef.type() == SourceReference::Type::Single &&
                seg.sourceRef.lineNumber() == lineNumber) {
                return static_cast<T>(seg.cumulativeArcLength);
            }
        }
        return std::nullopt;
    }

    // ========================================================================
    // Iterators (old API)
    // ========================================================================

    class ForwardIterator {
    public:
        ForwardIterator(const PathAdapter* path, T arcLength)
            : path_(path), currentArcLength_(arcLength) {}
        void advance(T distance) {
            currentArcLength_ = std::clamp(currentArcLength_ + distance,
                                           T(0), path_->totalArcLength());
        }
        Point position() const {
            return path_->evaluateAtArcLength(currentArcLength_).position;
        }
        T arcLength() const { return currentArcLength_; }
        bool atEnd() const {
            return currentArcLength_ >= path_->totalArcLength();
        }
    private:
        const PathAdapter* path_;
        T currentArcLength_;
    };

    ForwardIterator forwardIterator(T startArcLength = T(0)) const {
        return ForwardIterator(this, startArcLength);
    }

    // ========================================================================
    // Per-Segment Velocity Limits (opt-in)
    // ========================================================================

    /**
     * True if per-segment velocity limits (feed rates and/or corner
     * velocities) have been set via setSegmentVelocityLimits() or
     * computeCornerVelocities().
     * @return `true` when per-segment limits are active
     */
    bool hasPerSegmentVelocityLimits() const noexcept {
        return hasPerSegmentLimits_;
    }

    /**
     * Set per-segment maximum velocities (from G-code F-values).
     * @param feedRates One entry per segment, in mm/s. The vector size
     *        must match numSegments(). Values <= 0 are treated as
     *        "no limit" (infinity).
     */
    void setSegmentVelocityLimits(const std::vector<double>& feedRates) {
        if (!path_ || feedRates.empty()) return;
        segmentMaxVelocities_.assign(path_->numPieces(),
                                     std::numeric_limits<double>::infinity());
        const size_t n = std::min(feedRates.size(), segmentMaxVelocities_.size());
        for (size_t i = 0; i < n; ++i) {
            if (feedRates[i] > 0.0) {
                segmentMaxVelocities_[i] = feedRates[i];
            }
        }
        hasPerSegmentLimits_ = true;
        updateSegmentVelocityFields();
    }

    /**
     * Compute legacy corner velocities using Tether's historical
     * inverse-angle heuristic v = sqrt(a delta / sin(theta/2)). This
     * method is retained for compatibility with existing planner callers;
     * it is not the geometric/Klipper junction-deviation model and does
     * not round the path. New CNC code should use ExactStop, certified
     * blending, or computeGeometricCornerVelocities().
     *
     * @param junctionDeviation Allowed junction deviation (mm). Typical
     *        values: 0.01–0.1 mm. 0 disables cornering.
     * @param maxCentripetalAccel Maximum centripetal acceleration (mm/s²).
     */
    void computeCornerVelocities(double junctionDeviation,
                                 double maxCentripetalAccel) {
        if (!path_ || path_->numPieces() == 0) return;
        if (junctionDeviation <= 0.0 || maxCentripetalAccel <= 0.0) return;
        junctionDeviation_ = junctionDeviation;
        cornerVelocityMode_ = CornerVelocityMode::LegacyJunctionDeviation;

        const size_t N = path_->numPieces();
        cornerVelocities_.assign(N + 1,
                                 std::numeric_limits<double>::infinity());
        const auto sinHalfTheta = computeJunctionSinHalfTheta();
        const double kMinSinHalfTheta = 1e-12;
        for (size_t i = 1; i < N; ++i) {
            const double sht = sinHalfTheta[i];
            if (sht < kMinSinHalfTheta) {
                cornerVelocities_[i] = std::numeric_limits<double>::infinity();
            } else {
                cornerVelocities_[i] = std::sqrt(
                    maxCentripetalAccel * junctionDeviation / sht);
            }
        }

        hasPerSegmentLimits_ = true;
        updateSegmentVelocityFields();
    }

    /** Compute corner velocities with the geometric junction-deviation
     * model also used by Klipper:
     *
     *   delta = R (1/sin(theta/2) - 1),  v² = a R
     *   v_corner = sqrt(a delta sin(theta/2) / (1 - sin(theta/2)))
     *
     * where theta is the INTERIOR angle of the junction: pi for a straight
     * continuation, pi/2 for a quarter turn, 0 for a full reversal. In
     * terms of the direction-vector dot product (cos of the turn angle)
     * the half-angle sine is sqrt((1 + dot)/2). Consequences, matching
     * upstream klippy/toolhead semantics:
     *  - Straight continuation: sin(theta/2) = 1, the blend radius is
     *    unbounded — no junction constraint at all.
     *  - Shallow corners admit large-radius blends within the same
     *    deviation, so micro-corners (e.g. bed-mesh slope breaks of a
     *    few milliradians) pass at essentially unrestricted speed; the
     *    velocity-vector change is genuinely tiny there.
     *  - At theta=pi/2 this is sqrt(a delta/(sqrt(2)-1)), matching the
     *    square_corner_velocity/junction_deviation relationship.
     *  - A reversal has no finite tangent circular blend: sin(theta/2)=0
     *    gives exactly zero crossing speed.
     * This remains an unrounded-path compatibility heuristic; exact CNC
     * corner handling is ExactStop or certified geometric blending.
     */
    void computeGeometricCornerVelocities(double junctionDeviation,
                                          double maxCentripetalAccel) {
        if (!path_ || path_->numPieces() == 0) return;
        if (junctionDeviation <= 0.0 || maxCentripetalAccel <= 0.0) return;
        junctionDeviation_ = junctionDeviation;
        cornerVelocityMode_ = CornerVelocityMode::JunctionDeviation;

        const size_t N = path_->numPieces();
        cornerVelocities_.assign(N + 1,
                                 std::numeric_limits<double>::infinity());
        const auto tangents = computeJunctionTangents();
        for (size_t i = 1; i < N; ++i) {
            // Interior half-angle sine = cos(half the turn angle) = half
            // the chord |tEnd + tStart| for unit tangents — again
            // cancellation-free, resolving micro-corners and reversals
            // exactly where the dot-product form degenerates.
            const auto sum = tangents[i - 1].second + tangents[i].first;
            const double st = std::min(1.0, 0.5 * sum.norm());
            if (1.0 - st <= 1e-12) {
                // Straight or nearly straight: unbounded blend radius.
                cornerVelocities_[i] = std::numeric_limits<double>::infinity();
            } else {
                cornerVelocities_[i] = std::sqrt(
                    maxCentripetalAccel * junctionDeviation * st /
                    (1.0 - st));
            }
        }
        hasPerSegmentLimits_ = true;
        updateSegmentVelocityFields();
    }

    /** Stamp zero velocity at every tangent-discontinuous interior
     * junction. This is the physically valid ExactPath/ExactStop corner
     * contract: sharp corners cannot be traversed at nonzero vector
     * velocity without an infinite acceleration impulse. Tangent-
     * continuous joints remain unconstrained here; curvature limits are
     * enforced separately by the velocity planner. */
    void computeExactStopCornerVelocities() {
        if (!path_ || path_->numPieces() == 0) return;
        const size_t N = path_->numPieces();
        cornerVelocities_.assign(N + 1,
                                 std::numeric_limits<double>::infinity());
        const auto sinHalfTheta = computeJunctionSinHalfTheta();
        constexpr double kMinSinHalfTheta = 1e-10;
        for (size_t i = 1; i < N; ++i) {
            if (sinHalfTheta[i] >= kMinSinHalfTheta)
                cornerVelocities_[i] = 0.0;
        }
        junctionDeviation_ = 0.0;
        cornerVelocityMode_ = CornerVelocityMode::ExactStop;
        hasPerSegmentLimits_ = true;
        updateSegmentVelocityFields();
    }

    /**
     * Get the per-segment velocity limit at arc length s.
     * Combines the segment feed rate and the corner velocity at the
     * nearest junction. Returns +infinity if per-segment limits are
     * not set.
     * @param s Arc-length coordinate
     * @return Velocity limit at s [mm/s]
     */
    double maxVelocityAtArcLength(T s) const {
        if (!hasPerSegmentLimits_) return std::numeric_limits<double>::infinity();
        const size_t N = segments_.size();
        if (N == 0) return std::numeric_limits<double>::infinity();

        // Clamp s to [0, totalLength].
        const T total = totalLength();
        if (s < T(0)) s = T(0);
        if (s > total) s = total;

        // Binary search for the segment containing s.
        size_t segIdx = segmentIndexAtArcLength(s);

        // Get the segment feed rate.
        double vSeg = std::numeric_limits<double>::infinity();
        if (segIdx < segmentMaxVelocities_.size()) {
            vSeg = segmentMaxVelocities_[segIdx];
        }

        // Get corner velocities at the segment boundaries.
        double vEntry = std::numeric_limits<double>::infinity();
        double vExit = std::numeric_limits<double>::infinity();
        if (!cornerVelocities_.empty()) {
            if (segIdx < cornerVelocities_.size()) {
                vEntry = cornerVelocities_[segIdx];
            }
            if (segIdx + 1 < cornerVelocities_.size()) {
                vExit = cornerVelocities_[segIdx + 1];
            }
        }

        // The velocity limit is the segment feed rate in the interior.
        // Corner velocities only apply at the exact junction between
        // segments — they are stamped onto the fine grid separately by
        // the solver's buildFineVelocityGrid() with backward/forward
        // propagation to create smooth deceleration/acceleration profiles.
        //
        // Do NOT linearly interpolate between entry and exit corner
        // velocities — that would give the corner velocity for the entire
        // segment when both corners have the same velocity, preventing
        // the solver from ever accelerating to the feed rate.
        return vSeg;
    }

    /**
     * Get the segment index containing arc length s (binary search).
     * @param s Arc-length coordinate
     * @return Index of the segment containing s
     */
    size_t segmentIndexAtArcLength(T s) const {
        const size_t N = segments_.size();
        if (N == 0) return 0;
        if (s <= segments_[0].cumulativeArcLength) return 0;
        if (s >= segments_[N - 1].cumulativeArcLength + segments_[N - 1].arcLength)
            return N - 1;

        // Binary search.
        size_t lo = 0, hi = N - 1;
        while (lo < hi) {
            size_t mid = lo + (hi - lo) / 2;
            T segEnd = segments_[mid].cumulativeArcLength + segments_[mid].arcLength;
            if (s < segEnd) {
                hi = mid;
            } else {
                lo = mid + 1;
            }
        }
        return lo;
    }

    /**
     * Direct access to per-segment max velocities vector (empty if not set).
     * @return Per-segment velocity limits
     */
    const std::vector<double>& segmentMaxVelocities() const noexcept {
        return segmentMaxVelocities_;
    }

    /**
     * Direct access to corner velocities vector (empty if not set).
     * Size = numSegments + 1 (one per junction, including path start/end).
     * @return Corner velocity limits
     */
    const std::vector<double>& cornerVelocities() const noexcept {
        return cornerVelocities_;
    }

    /** Junction deviation used for the current corner-velocity stamps,
     * or 0 when computeCornerVelocities() has not run. Split/sub-path
     * builders use this to avoid silently reverting to a global default. */
    double junctionDeviation() const noexcept { return junctionDeviation_; }

    /** Active corner stamping policy (None before stamping). */
    CornerVelocityMode cornerVelocityMode() const noexcept {
        return cornerVelocityMode_;
    }

    /**
     * Per-piece input-segment provenance span [lo, hi] (inclusive), or
     * an empty vector when provenance was not recorded. Trimmed pieces
     * span one segment; blend pieces span the two joined segments.
     */
    const std::vector<std::pair<int, int>>& pieceSegmentSpans() const noexcept {
        return pieceSegmentSpans_;
    }

    /** Record per-piece provenance spans (called by PathBuilderAdapter). */
    void setPieceSegmentSpans(std::vector<std::pair<int, int>> spans) {
        pieceSegmentSpans_ = std::move(spans);
    }

    /**
     * Extract the geometric prefix covering pieces [0, k] as a new
     * adapter with consistently sliced sidecar state: per-piece source
     * refs, PH sidecar data, per-piece velocity caps, provenance spans,
     * and the junction-velocity stamps through the end of piece k.
     *
     * The pieces themselves are shared-immutable copies (refcounted
     * backing), so the extraction is cheap and bit-identical to the
     * parent path — rolling-cut candidate replans rely on that identity
     * for boundary-state consistency with the full lookahead plan.
     *
     * Dwell points beyond the prefix end are dropped; dwells inside
     * are kept at their arc length.
     */
    PathAdapter prefixThroughPiece(std::size_t k) const {
        if (!path_ || k + 1 > path_->numPieces())
            throw std::out_of_range(
                "PathAdapter::prefixThroughPiece: piece index out of range");
        std::vector<tether::motion::NurbsCurve> pieces(
            path_->pieces().begin(), path_->pieces().begin() + k + 1);
        std::vector<SourceReference> refs;
        if (sourceRefs_.size() >= k + 1) {
            refs.assign(sourceRefs_.begin(), sourceRefs_.begin() + k + 1);
        }
        std::vector<std::optional<tether::motion::PHData>> ph;
        if (phData_.size() >= k + 1) {
            ph.assign(phData_.begin(), phData_.begin() + k + 1);
        }
        PathAdapter out(tether::motion::PiecewiseNurbsPath(std::move(pieces)),
                        std::move(refs), std::move(ph));
        if (hasPerSegmentLimits_ && segmentMaxVelocities_.size() >= k + 1) {
            out.setSegmentVelocityLimits(std::vector<double>(
                segmentMaxVelocities_.begin(),
                segmentMaxVelocities_.begin() + k + 1));
        }
        if (!cornerVelocities_.empty()) {
            const std::size_t nj = std::min(cornerVelocities_.size(), k + 2);
            out.cornerVelocities_.assign(cornerVelocities_.begin(),
                                         cornerVelocities_.begin() + nj);
            out.cornerVelocityMode_ = cornerVelocityMode_;
            out.junctionDeviation_ = junctionDeviation_;
            out.hasPerSegmentLimits_ = true;
            out.updateSegmentVelocityFields();
        }
        if (pieceSegmentSpans_.size() >= k + 1) {
            out.pieceSegmentSpans_.assign(pieceSegmentSpans_.begin(),
                                          pieceSegmentSpans_.begin() + k + 1);
        }
        if (!dwellPoints_.empty()) {
            double end = 0.0;
            for (std::size_t i = 0; i <= k; ++i)
                end += path_->piece(i).length();
            std::vector<std::pair<double, double>> pts;
            for (const auto& dp : dwellPoints_) {
                if (dp.first <= end) pts.push_back(dp);
            }
            out.setDwellPoints(std::move(pts));
        }
        return out;
    }

    /**
     * Extract the geometric prefix covering arc lengths [0, s] as a new
     * adapter — the mid-piece generalization of prefixThroughPiece for
     * rolling cuts at dynamically quiet positions inside a piece. The
     * boundary piece is trimmed exactly (PiecewiseNurbsPath::trim), all
     * sidecar state slices consistently, and the terminal junction stamp
     * is reset to unconstrained so the endVelocity boundary condition
     * alone governs the cut.
     *
     * @param s        Cut arc length (clamped to the path length).
     * @param pieceEnd If non-null, receives whether s lands exactly at
     *                 a piece end (within 1e-12 mm) — exact-end cuts
     *                 keep the whole piece unmodified.
     */
    PathAdapter prefixThroughArcLength(double s, bool* pieceEnd = nullptr) const {
        if (!path_)
            throw std::runtime_error(
                "PathAdapter::prefixThroughArcLength: empty adapter");
        const double total = path_->totalLength();
        s = std::clamp(s, 0.0, total);
        // Locate the containing piece and decide whole-piece slicing vs
        // exact trim.
        double cum = 0.0;
        std::size_t k = path_->numPieces() - 1;
        bool exactEnd = true;
        for (std::size_t i = 0; i < path_->numPieces(); ++i) {
            const double len = path_->piece(i).length();
            if (s <= cum + len + 1e-12) {
                k = i;
                exactEnd = (s >= cum + len - 1e-12) || i + 1 == path_->numPieces();
                break;
            }
            cum += len;
        }
        if (pieceEnd) *pieceEnd = exactEnd;
        if (exactEnd) {
            return prefixThroughPiece(k);
        }

        // Partial-piece cut: trim the path exactly and slice sidecars
        // through piece k inclusive (the trimmed piece keeps its own
        // provenance/feed/ref — it is the same geometry, shortened).
        auto trimmedPath = path_->trim(0.0, s);
        const std::size_t nOut = trimmedPath.numPieces();
        std::vector<SourceReference> refs;
        if (sourceRefs_.size() >= nOut) {
            refs.assign(sourceRefs_.begin(), sourceRefs_.begin() + nOut);
        }
        std::vector<std::optional<tether::motion::PHData>> ph;
        if (phData_.size() >= nOut) {
            ph.assign(phData_.begin(), phData_.begin() + nOut);
        }
        PathAdapter out(std::move(trimmedPath), std::move(refs), std::move(ph));
        if (hasPerSegmentLimits_ && segmentMaxVelocities_.size() >= nOut) {
            out.setSegmentVelocityLimits(std::vector<double>(
                segmentMaxVelocities_.begin(),
                segmentMaxVelocities_.begin() + nOut));
        }
        if (!cornerVelocities_.empty()) {
            // Interior junctions keep the parent's stamps; the terminal
            // junction (path end = the cut) is reset to unconstrained so
            // only the endVelocity boundary condition applies there.
            const std::size_t nj = nOut + 1;
            out.cornerVelocities_.assign(
                cornerVelocities_.begin(),
                cornerVelocities_.begin() +
                    std::min(cornerVelocities_.size(), nj));
            while (out.cornerVelocities_.size() < nj) {
                out.cornerVelocities_.push_back(
                    std::numeric_limits<double>::infinity());
            }
            out.cornerVelocities_.back() =
                std::numeric_limits<double>::infinity();
            out.cornerVelocityMode_ = cornerVelocityMode_;
            out.junctionDeviation_ = junctionDeviation_;
            out.hasPerSegmentLimits_ = true;
            out.updateSegmentVelocityFields();
        }
        if (pieceSegmentSpans_.size() >= nOut) {
            out.pieceSegmentSpans_.assign(pieceSegmentSpans_.begin(),
                                          pieceSegmentSpans_.begin() + nOut);
        }
        if (!dwellPoints_.empty()) {
            std::vector<std::pair<double, double>> pts;
            for (const auto& dp : dwellPoints_) {
                if (dp.first <= s) pts.push_back(dp);
            }
            out.setDwellPoints(pts);
        }
        return out;
    }


    // ========================================================================
    // Dwell Points (G4 dwell commands)
    // ========================================================================

    /**
     * Set dwell points on the path. Each dwell point forces velocity to 0
     * at the given arc length (the planner will decelerate to a stop,
     * pause for the dwell duration, then accelerate from 0).
 *
     * This method:
     * 1. Stores the dwell points for the planner to insert dwell arcs.
     * 2. Sets the corner velocity at the nearest segment boundary to 0
     *    (or creates a corner velocity vector if not already set).
 *
     * @param dwellPoints Vector of (arcLength, duration) pairs, in
     *                   arc-length order. Duration is in seconds.
     */
    void setDwellPoints(const std::vector<std::pair<double, double>>& dwellPoints) {
        dwellPoints_.clear();
        dwellPoints_.reserve(dwellPoints.size());
        for (const auto& [arcLen, dur] : dwellPoints) {
            dwellPoints_.push_back({arcLen, dur});
        }

        // Ensure corner velocities are initialized (needed to force v=0
        // at dwell positions).
        if (cornerVelocities_.empty() && path_ && path_->numPieces() > 0) {
            cornerVelocities_.assign(path_->numPieces() + 1,
                                     std::numeric_limits<double>::infinity());
            hasPerSegmentLimits_ = true;
        }

        // Set corner velocity to 0 at the segment boundary nearest to
        // each dwell arc length. This forces the planner to stop.
        //
        // Corner velocity indices: cornerVelocities_[j] is at the boundary
        // between segment j-1 and segment j, i.e., at arc length =
        // segments_[j-1].cumulativeArcLength + segments_[j-1].arcLength.
        // We find the nearest boundary to the dwell arc length.
        const size_t N = segments_.size();
        if (N == 0 || cornerVelocities_.empty()) return;

        for (const auto& [arcLen, dur] : dwellPoints) {
            T s = static_cast<T>(arcLen);
            // Find the nearest segment boundary.
            // Boundaries are at: 0, end(seg0), end(seg1), ..., end(segN-1).
            // cornerVelocities_[j] corresponds to the j-th boundary.
            size_t bestJ = 0;
            double bestDist = std::abs(static_cast<double>(s));
            for (size_t j = 1; j <= N; ++j) {
                T boundary = segments_[j-1].cumulativeArcLength +
                             segments_[j-1].arcLength;
                double dist = std::abs(static_cast<double>(s - boundary));
                if (dist < bestDist) {
                    bestDist = dist;
                    bestJ = j;
                }
            }
            // Set the corner velocity at the nearest boundary to 0.
            if (bestJ < cornerVelocities_.size()) {
                cornerVelocities_[bestJ] = 0.0;
            }
        }
        updateSegmentVelocityFields();
    }

    /**
     * Get the dwell points set on this path.
     * @return Vector of (arcLength, duration) pairs. Empty if no dwells.
     */
    const std::vector<std::pair<double, double>>& dwellPoints() const noexcept {
        return dwellPoints_;
    }

private:
    /** Sine of half the tangent discontinuity angle at every junction.
     * Interior entries use endpoint tangents (not midpoint tangents) so
     * curved pieces neither hide nor invent corners. Boundary entries
     * are zero/unused. */
    std::vector<double> computeJunctionSinHalfTheta() const {
        const size_t N = path_ ? path_->numPieces() : 0;
        std::vector<double> out(N + 1, 0.0);
        if (N == 0)
            return out;
        const auto tangents = computeJunctionTangents();
        for (size_t i = 0; i + 1 < N; ++i) {
            // sin(half the turn angle) = half the chord |tEnd - tStart|
            // for unit tangents — cancellation-free down to machine
            // scale, unlike the dot-product form sqrt((1-cos)/2) which
            // rounds to zero below ~1e-8 rad.
            const auto diff =
                tangents[i].second - tangents[i + 1].first;
            out[i + 1] = 0.5 * diff.norm();
        }
        return out;
    }

    /** Normalized (start, end) endpoint tangents per piece, with the
     * historical x-unit fallback for degenerate derivatives. */
    std::vector<std::pair<tether::motion::RVec, tether::motion::RVec>>
    computeJunctionTangents() const {
        const size_t N = path_ ? path_->numPieces() : 0;
        std::vector<std::pair<tether::motion::RVec, tether::motion::RVec>>
            out(N);
        for (size_t i = 0; i < N; ++i) {
            const auto& piece = path_->piece(i);
            const auto fallback = [&]() {
                tether::motion::RVec t =
                    tether::motion::RVec::zero(piece.dim());
                t[0] = 1.0;
                return t;
            };
            tether::motion::RVec dIn, dOut;
            if (piece.isPolyline() && piece.numControlPoints() >= 2) {
                const auto& cps = piece.controlPoints();
                dIn = cps[1] - cps.front();
                dOut = cps.back() - cps[cps.size() - 2];
            } else {
                try {
                    dIn = piece.derivative(piece.knotMin(), 1);
                    dOut = piece.derivative(piece.knotMax(), 1);
                } catch (...) {
                    dIn = dOut = fallback();
                }
            }
            out[i].first = dIn.norm() > 1e-12 ? dIn.normalized() : fallback();
            out[i].second = dOut.norm() > 1e-12
                ? dOut.normalized() : fallback();
        }
        return out;
    }

    std::optional<tether::motion::PiecewiseNurbsPath> path_;
    std::vector<SourceReference> sourceRefs_;
    std::vector<SegmentInfo> segments_;
    std::vector<std::optional<tether::motion::PHData>> phData_;
    mutable std::shared_ptr<tether::motion::CertifiedCurvatureSampler>
        curvatureSampler_; /**< Lazy, memoized. */

    /**
     * Per-segment maximum velocity (from G-code F-values, mm/s).
     * Empty = not set (use global feedRate only).
     */
    std::vector<double> segmentMaxVelocities_;

    /**
     * Per-junction corner velocity (size = numSegments + 1).
     * Entry 0 = start of path, entry N = end of path.
     * Empty = not set.
     */
    std::vector<double> cornerVelocities_;
    double junctionDeviation_ = 0.0;
    CornerVelocityMode cornerVelocityMode_ =
        CornerVelocityMode::LegacyUnconstrained;

    /**Dwell points: (arcLength, duration) pairs from G4 commands. */
    std::vector<std::pair<double, double>> dwellPoints_;

    /**
     * Per-piece provenance: the inclusive [lo, hi] range of input
     * segment indices whose geometry the piece covers. Trimmed original
     * pieces span exactly one segment; blend pieces span the two
     * segments they join. Empty when provenance was not recorded
     * (legacy constructions) — callers must treat that as unknown.
     */
    std::vector<std::pair<int, int>> pieceSegmentSpans_;

    /**True if per-segment velocity limits have been set. */
    bool hasPerSegmentLimits_ = false;

    void rebuildSegmentInfo() {
        segments_.clear();
        if (!path_) return;
        segments_.reserve(path_->numPieces());
        double cumLen = 0.0;
        for (size_t i = 0; i < path_->numPieces(); ++i) {
            SegmentInfo info;
            info.cumulativeArcLength = static_cast<T>(cumLen);
            const double pieceLen = path_->piece(i).length();
            info.arcLength = static_cast<T>(pieceLen);
            if (i < sourceRefs_.size()) {
                info.sourceRef = sourceRefs_[i];
            }
            segments_.push_back(info);
            cumLen += pieceLen;
        }
        updateSegmentVelocityFields();
    }

    /**
     * Sync the maxVelocity/entryCornerVelocity/exitCornerVelocity fields
     * on each SegmentInfo from the internal vectors.
     */
    void updateSegmentVelocityFields() {
        if (segments_.empty()) return;
        for (size_t i = 0; i < segments_.size(); ++i) {
            if (i < segmentMaxVelocities_.size()) {
                segments_[i].maxVelocity =
                    static_cast<T>(segmentMaxVelocities_[i]);
            }
            if (!cornerVelocities_.empty()) {
                if (i < cornerVelocities_.size()) {
                    segments_[i].entryCornerVelocity =
                        static_cast<T>(cornerVelocities_[i]);
                }
                if (i + 1 < cornerVelocities_.size()) {
                    segments_[i].exitCornerVelocity =
                        static_cast<T>(cornerVelocities_[i + 1]);
                }
            }
        }
    }

    /**
     * Convert `RVec` to `Vec<Dim, T>`, zero-padding if the RVec has
     * fewer dimensions than Dim.
     */
    template <size_t D, typename U>
    static Vec<D, U> toVec(const tether::motion::RVec& rv) {
        Vec<D, U> result;
        const std::size_t n = std::min<std::size_t>(rv.dim(), D);
        for (std::size_t i = 0; i < n; ++i) {
            result[i] = static_cast<U>(rv[i]);
        }
        return result;
    }
};

/**Result of building a path from segments. */
template <size_t Dim, typename T = double>
struct PathAdapterBuildResult {
    bool success = false;
    PathAdapter<Dim, T> path;
    std::string errorMessage;
};

/**
 * Embed a low-dimensional NURBS curve into the full Dim-dimensional axis
 * space, placing the active-axis components at their correct positions
 * and filling the inactive axes with zeros. This is needed because
 * SegmentConverter extracts only the active axes, producing minimal-dim
 * curves.
 * @param c          Low-dimensional curve.
 * @param seg        Segment carrying the active-axis mapping.
 * @param targetDim  Target axis-space dimension.
 * @return embedded curve in full axis space.
 * curves whose component indices don't correspond to the global axis
 * indices.
 */
inline tether::motion::NurbsCurve embedCurveInFullSpace(
    const tether::motion::NurbsCurve& c,
    const MotionPlanner::MotionSegment& seg,
    std::size_t targetDim) {
    // Collect the active axis indices in order.
    std::vector<std::size_t> activeIdx;
    for (std::size_t i = 0; i < MotionPlanner::MAX_MOTION_AXES; ++i) {
        if (seg.activeAxes[i]) activeIdx.push_back(i);
    }
    // The curve's components correspond to the active axes in order.
    // If the curve dim doesn't match the number of active axes, something
    // is wrong — return the curve unchanged (let the caller handle it).
    if (activeIdx.size() != c.dim()) {
        return c;
    }

    // Rebuild the control points in the full target dimension.
    // Inactive axes are filled with the segment's start position value
    // for that axis (the axis is constant throughout the segment).
    const auto& cps = c.controlPoints();
    const auto& wts = c.weights();
    const auto& knots = c.knots();
    std::vector<tether::motion::RVec> newCps(cps.size());
    for (std::size_t i = 0; i < cps.size(); ++i) {
        tether::motion::RVec p = tether::motion::RVec::zero(targetDim);
        // Fill inactive axes with the segment's start position.
        for (std::size_t a = 0; a < targetDim && a < MotionPlanner::MAX_MOTION_AXES; ++a) {
            if (!seg.activeAxes[a]) {
                p[a] = seg.startPosition[a];
            }
        }
        // Fill active axes with the curve's components.
        for (std::size_t j = 0; j < activeIdx.size() && j < cps[i].dim(); ++j) {
            if (activeIdx[j] < targetDim) {
                p[activeIdx[j]] = cps[i][j];
            }
        }
        newCps[i] = p;
    }
    return tether::motion::NurbsCurve(newCps, wts, knots, c.degree());
}

/**
 * Adapter replacing `PathBuilder<Dim, T>`. Uses `SegmentConverter` +
 * `PathBlender` to build the path from `MotionSegmentList`.
 */
template <size_t Dim, typename T = double>
class PathBuilderAdapter {
public:
    using BuildResult = PathAdapterBuildResult<Dim, T>;

    /**
     * Build a path from a list of motion segments.
     * @param segments The motion segments (from G-code parser).
     * @param blendSpec The blend specification (tolerance, etc.).
     *   If tolerance is 0, no blending is applied (ExactPath mode).
     * @return The build result with the path and source references.
     */
    BuildResult build(const MotionSegmentList& segments,
                      const tether::motion::BlendSpec& blendSpec = {},
                      std::size_t axisSpaceDim = Dim) {
        axisSpaceDim = std::min(axisSpaceDim, Dim);
        if (segments.empty()) {
            return {false, {}, "no segments"};
        }

        // Step 1: Convert segments to NURBS curves.
        // `curveFeeds` stays parallel to `curves`: the producing
        // segment's feedrate (mm/s; <= 0 means "no per-segment cap").
        // `dwells` records (cornerIndex, duration) for G4 segments —
        // cornerIndex is the index of the preceding curve (-1 when the
        // dwell precedes all motion) so its arc-length position can be
        // resolved after blending.
        std::vector<tether::motion::NurbsCurve> curves;
        std::vector<SourceReference> sourceRefs;
        std::vector<double> curveFeeds;
        // Input-segment index (position in `segments`) that produced each
        // curve — rolling-cut provenance needs move-granular indices, and
        // dropped/unconvertible segments must not shift the mapping.
        std::vector<int> curveSegIdx;
        std::vector<std::pair<int, double>> dwells;
        try {
            for (size_t i = 0; i < segments.size(); ++i) {
                const auto& seg = segments.at(i);
                auto curve = tether::motion::SegmentConverter::convert(seg);
                if (curve) {
                    curves.push_back(std::move(*curve));
                    sourceRefs.push_back(seg.sourceRef);
                    curveFeeds.push_back(seg.feedrate);
                    curveSegIdx.push_back(static_cast<int>(i));
                } else if (seg.type ==
                           MotionPlanner::MotionSegmentType::Dwell) {
                    // No geometry, but keep the dwell: the planner must
                    // still stop and wait dwellTime seconds here.
                    dwells.emplace_back(
                        static_cast<int>(curves.size()) - 1,
                        seg.dwellTime);
                }
            }
        } catch (const std::exception& e) {
            return {false, {}, std::string("SegmentConverter: ") + e.what()};
        }

        if (curves.empty()) {
            return {false, {}, "no geometry (all dwell?)"};
        }

        // Step 1b: Embed all curves in a common axis space.
        // The SegmentConverter extracts only the active axes, so different
        // segments may produce curves of different dimensions and in
        // different axis subspaces (e.g. a pure-X move gives a 1D curve
        // whose component 0 is X, while a pure-Y move gives a 1D curve
        // whose component 0 is Y). PiecewiseNurbsPath requires all pieces
        // to have the same dimension, and the components must correspond
        // to the same axes.
        //
        // Fix: embed each curve into the full Dim-dimensional axis space,
        // placing the active-axis components at their correct positions
        // and filling the inactive axes with the constant start-position
        // value.
        // NOTE: this embedding is required for single-piece paths too, not
        // just multi-segment ones. Without it, a move with a stationary
        // intermediate axis (e.g. an XYE print move with constant Z)
        // produces a compressed-dimension curve whose components then land
        // in the WRONG axis slots when the plan is evaluated in Dim space
        // (extrusion would drive Z). The zero-fill in toVec() cannot know
        // which axis each compressed component belongs to.
        {
            std::size_t curveIdx = 0;
            for (size_t i = 0; i < segments.size() && curveIdx < curves.size(); ++i) {
                const auto& seg = segments.at(i);
                // Skip dwell segments (no curve produced).
                if (seg.type == MotionPlanner::MotionSegmentType::Dwell) continue;
                if (curves[curveIdx].dim() < axisSpaceDim) {
                    curves[curveIdx] = embedCurveInFullSpace(
                        curves[curveIdx], seg, axisSpaceDim);
                }
                ++curveIdx;
            }
        }

        // Step 1c: Canonical hard-corner split. Multi-span input curves
        // (native transform-compiled NURBS, G5.2 splines) can carry interior
        // full-multiplicity knots where the path is position-continuous but
        // tangent-discontinuous. Corner-velocity contracts apply at piece
        // junctions only, so a discontinuity hidden inside one piece would
        // be traversed as if the path were smooth — an instantaneous
        // velocity-vector jump the scalar profile cannot even represent.
        // Split every curve at its interior tangent discontinuities into
        // separate pieces (exact Bézier control-net surgery, no fitting);
        // junction detection, stamping, blending, and the planner's hard
        // crossing-velocity splits then apply uniformly. Smooth multi-span
        // curves (circular arcs, C1 spline input) pass through bitwise
        // unchanged.
        //
        // Sub-pieces replicate the producing segment's source ref and feed.
        // Dwell corner indices (pre-split curve ordinals) are remapped to
        // the junction after the producing curve's LAST sub-piece.
        {
            std::vector<tether::motion::NurbsCurve> splitCurves;
            std::vector<SourceReference> splitRefs;
            std::vector<double> splitFeeds;
            std::vector<int> splitSegIdx;
            // For each pre-split curve: the post-split index of the junction
            // AFTER it (= first sub-piece index of the next curve).
            std::vector<int> endJunction(curves.size() + 1, 0);
            for (size_t i = 0; i < curves.size(); ++i) {
                auto pieces = curves[i].splitAtTangentDiscontinuities();
                for (auto& piece : pieces) {
                    splitCurves.push_back(std::move(piece));
                    splitRefs.push_back(sourceRefs[i]);
                    splitFeeds.push_back(curveFeeds[i]);
                    splitSegIdx.push_back(curveSegIdx[i]);
                }
                endJunction[i + 1] =
                    static_cast<int>(splitCurves.size());
            }
            if (splitCurves.size() != curves.size()) {
                for (auto& [corner, dur] : dwells) {
                    // corner is the pre-split index of the curve the dwell
                    // follows (-1 = before all motion); the post-split
                    // junction after curve c is endJunction[c + 1] - 1 in
                    // curve-ordinal terms (the last sub-piece of c).
                    corner = corner < 0 ? -1 : endJunction[corner + 1] - 1;
                }
                curves = std::move(splitCurves);
                sourceRefs = std::move(splitRefs);
                curveFeeds = std::move(splitFeeds);
                curveSegIdx = std::move(splitSegIdx);
            }
        }

        if (curves.size() < 2) {
            // Single piece — no blending needed. Per-segment feed and
            // dwell positions still apply (dwell corner -1 -> s=0,
            // corner >= 0 -> s=L).
            tether::motion::PiecewiseNurbsPath path(std::move(curves));
            PathAdapter<Dim, T> adapter(std::move(path),
                                        std::move(sourceRefs));
            adapter.setSegmentVelocityLimits(curveFeeds);
            adapter.setPieceSegmentSpans(
                {{curveSegIdx.front(), curveSegIdx.front()}});
            if (!dwells.empty()) {
                std::vector<std::pair<double, double>> pts;
                const double L = static_cast<double>(adapter.totalLength());
                for (const auto& [corner, dur] : dwells) {
                    pts.emplace_back(corner < 0 ? 0.0 : L, dur);
                }
                adapter.setDwellPoints(pts);
            }
            return {true, std::move(adapter), ""};
        }

        // Step 2: Build a PiecewiseNurbsPath and blend.
        // Copy curves (we need them for source ref mapping below if
        // the blend fails; the blend itself takes a const reference).
        tether::motion::PiecewiseNurbsPath rawPath(
            std::vector<tether::motion::NurbsCurve>(curves.begin(),
                                                    curves.end()));

        tether::motion::PathBlender blender;
        tether::motion::BlendedPath blended = blender.blend(rawPath,
                                                            blendSpec);

        // Step 3: Build the source reference list for the blended path.
        // The blended path has more pieces than the original (blends
        // inserted). We need to map each blended piece to a source ref.
        // Strategy: walk the audit trail and assign source refs.
        // Trimmed original pieces keep their original source ref.
        // Blend curves get a synthetic source ref combining the two
        // adjacent segments.
        // `blendedFeeds` maps per-piece velocity limits the same way:
        // trimmed pieces keep their segment's feed, blend pieces get
        // the tighter of the two neighbors' feeds.
        // `junctionPieceIdx[c]` records, for original corner c, the
        // index in the blended piece sequence of the piece that starts
        // right after the junction (the blend curve when the corner is
        // blended, otherwise the next trimmed piece) — used to place
        // dwell points at their junction arc length.
        std::vector<SourceReference> blendedRefs;
        std::vector<double> blendedFeeds;
        std::vector<std::pair<int, int>> blendedSpans;
        const auto segIdxOf = [&](size_t curveIdx) -> int {
            return curveIdx < curveSegIdx.size()
                       ? curveSegIdx[curveIdx]
                       : -1;
        };
        std::vector<size_t> junctionPieceIdx(
            curves.size(), std::numeric_limits<size_t>::max());
        const auto feedOf = [&](size_t i) {
            return (i < curveFeeds.size()) ? curveFeeds[i] : 0.0;
        };
        size_t origIdx = 0;
        for (const auto& entry : blended.audit) {
            // The original piece `entry.cornerIndex` is trimmed.
            // Assign its source ref to the trimmed piece.
            if (entry.cornerIndex < sourceRefs.size()) {
                blendedRefs.push_back(sourceRefs[entry.cornerIndex]);
            } else {
                blendedRefs.push_back(SourceReference::synthetic("trimmed"));
            }
            blendedFeeds.push_back(feedOf(entry.cornerIndex));
            blendedSpans.emplace_back(segIdxOf(entry.cornerIndex),
                                      segIdxOf(entry.cornerIndex));
            // The piece that follows is where the junction sits.
            junctionPieceIdx[entry.cornerIndex] = blendedRefs.size();
            // If the corner was blended, the blend curve gets a
            // combined source ref.
            if (entry.geometry.outcome ==
                tether::motion::BlendOutcome::Blended) {
                std::vector<SourceReference> refs;
                if (entry.cornerIndex < sourceRefs.size()) {
                    refs.push_back(sourceRefs[entry.cornerIndex]);
                }
                if (entry.cornerIndex + 1 < sourceRefs.size()) {
                    refs.push_back(sourceRefs[entry.cornerIndex + 1]);
                }
                blendedRefs.push_back(
                    SourceReference::multiple(refs));
                blendedSpans.emplace_back(segIdxOf(entry.cornerIndex),
                                          segIdxOf(entry.cornerIndex + 1));
                // Blend limit: the tighter of the two neighbors (a
                // non-positive feed means "uncapped" here).
                const double fL = feedOf(entry.cornerIndex);
                const double fR = feedOf(entry.cornerIndex + 1);
                const double effL = (fL > 0.0) ? fL
                    : std::numeric_limits<double>::infinity();
                const double effR = (fR > 0.0) ? fR
                    : std::numeric_limits<double>::infinity();
                blendedFeeds.push_back(std::min(effL, effR));
            }
        }
        // Last original piece (if not consumed).
        if (!blended.audit.empty()) {
            size_t lastIdx = blended.audit.back().cornerIndex + 1;
            if (lastIdx < sourceRefs.size()) {
                blendedRefs.push_back(sourceRefs[lastIdx]);
            }
            if (lastIdx < curves.size()) {
                blendedFeeds.push_back(feedOf(lastIdx));
                blendedSpans.emplace_back(segIdxOf(lastIdx),
                                          segIdxOf(lastIdx));
            }
        }

        // Fallback: if the source ref mapping didn't produce enough
        // entries, pad with synthetic refs.
        while (blendedRefs.size() < blended.pieces.size()) {
            blendedRefs.push_back(
                SourceReference::synthetic("blend"));
        }
        while (blendedSpans.size() < blended.pieces.size()) {
            blendedSpans.emplace_back(-1, -1);
        }
        while (blendedFeeds.size() < blended.pieces.size()) {
            blendedFeeds.push_back(0.0);  // uncapped
        }

        // Ensure the PHData sidecar matches the piece count.
        while (blended.phData.size() < blended.pieces.size()) {
            blended.phData.emplace_back(); // empty optional
        }

        tether::motion::PiecewiseNurbsPath blendedPath(
            std::move(blended.pieces));

        PathAdapter<Dim, T> adapter(std::move(blendedPath),
                                    std::move(blendedRefs),
                                    std::move(blended.phData));
        adapter.setSegmentVelocityLimits(blendedFeeds);
        adapter.setPieceSegmentSpans(std::move(blendedSpans));

        // Resolve each recorded dwell to the arc length of its
        // junction: corner -1 sits at s=0, a corner past the last
        // piece at s=L, otherwise at the start of the piece that
        // junctionPieceIdx points at (the blend curve for blended
        // corners, the next trimmed piece for exact-stop ones).
        if (!dwells.empty()) {
            std::vector<std::pair<double, double>> pts;
            const auto& segs = adapter.segments();
            const double L = static_cast<double>(adapter.totalLength());
            for (const auto& [corner, dur] : dwells) {
                double s;
                if (corner < 0) {
                    s = 0.0;
                } else if (static_cast<size_t>(corner) >=
                           junctionPieceIdx.size() ||
                           junctionPieceIdx[corner] >= segs.size()) {
                    s = L;
                } else {
                    s = static_cast<double>(
                        segs[junctionPieceIdx[corner]]
                            .cumulativeArcLength);
                }
                pts.emplace_back(s, dur);
            }
            adapter.setDwellPoints(pts);
        }

        return {true, std::move(adapter), ""};
    }
};

} // namespace MotionPlanner
