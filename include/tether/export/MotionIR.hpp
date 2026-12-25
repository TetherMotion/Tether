/**
 * @file MotionIR.hpp
 * @brief Tether Motion Intermediate Representation (TMIR) — core types.
 *
 * @details
 * TMIR is the timed-motion intermediate representation produced by the
 * Tether motion compiler and consumed by lightweight motion executors
 * (e.g. a Klipper host-side plugin). Unlike G-code — a purely geometric
 * format that every firmware re-plans, discarding all constraint
 * resolution — TMIR carries the *finished* timing: every axis position
 * is an exact function of time, with extruder acceleration limits,
 * pressure-advance coupling, jerk and snap limits already resolved into
 * the shape of the motion. The executor never plans; it only evaluates.
 *
 * ## Mathematical model
 *
 * Each channel (one per machine axis: cartesian X/Y/Z, one per extruder
 * E0..En, optionally aux axes) is a piecewise cubic Hermite spline in
 * time. A channel stream is a series of knots:
 *
 *   knot i:  { dt_i, pos_i, vel_i }
 *
 * where dt_i is the time elapsed since the previous knot (dt_0 = 0) and
 * pos/vel are the exact position and velocity of the channel at that
 * time. Inside interval i→i+1 of local duration h = dt_{i+1} the
 * position at normalized time u = (t - t_i)/h ∈ [0,1] is the standard
 * cubic Hermite interpolant:
 *
 *   H(u) = (2u³-3u²+1)·p0 + (u³-2u²+u)·h·v0
 *        + (-2u³+3u²)·p1 + (u³-u²)·h·v1
 *
 * Because consecutive knots share exact endpoint positions and
 * velocities, both position and velocity are C⁰/C¹ continuous across the
 * whole stream by construction — the property every downstream step
 * generator (secant root finding, setpoint interpolation) relies on.
 *
 * Knot spacing is adaptive: the compiler places knots sparsely wherever
 * the cubic interpolant reproduces the true analytic motion within the
 * configured tolerance (cruise phases are nearly exact even at ~100 ms
 * spacing) and densely during acceleration/jerk transients. Every block
 * is certified after compilation by dense numerical comparison against
 * the source trajectory; the per-channel maxima are stored in the file.
 *
 * ## Blocks
 *
 * Motion is grouped into blocks. A block is one continuous motion chunk
 * that an executor can schedule atomically at a start time of its
 * choosing (block-local time starts at 0). Blocks correspond to
 * toolchain-level references (e.g. `TEXEC ID=N` in annotated G-code):
 * non-motion commands (heaters, fans, macros) are *not* part of TMIR —
 * they live in the annotated G-code stream and interleave with block
 * execution in original order. A block only carries the channels that
 * actually move during it (channel mask); a channel absent from the
 * mask is stationary for the block's duration.
 *
 * Positions are absolute in the compiler's task-space frame. The
 * executor is responsible for aligning frames at block start (its own
 * commanded position vs. the IR start position) — in practice the
 * compiler is run on the same coordinate frame the machine uses, so the
 * offset is zero modulo homing.
 *
 * ## Binary wire format (little-endian)
 *
 * Header:
 *   char  magic[4]     = "TMIR"
 *   u32   version      = 2
 *   u32   flags        (bit0: extrusion_compensated, bit1: has_certification)
 *   u32   channel_count
 *   u32   block_count
 *   u32   channel records × channel_count:
 *         char name[8]  (zero-padded: "X", "Y", "Z", "E0", "E1", ...)
 *         u8   kind      (0=cartesian, 1=extruder, 2=aux)
 *         u8   reserved[7]
 *   if has_certification, per channel in order:
 *         f64  max_position_deviation
 *         f64  max_velocity_deviation
 *         u32  knot_count_total
 *         u32  hit_min_step (0/1 — tolerance unachievable warning)
 *
 * Per block × block_count:
 *   u32   block_id
 *   u32   channel_mask   (bit i set ⇔ channel i moves in this block)
 *   f64   duration       [s]
 *   for each set bit i in channel_mask, in ascending order:
 *     u32 knot_count (≥ 2)
 *     f64 start_pos      (absolute position of the first knot [mm])
 *     knot_count × { f32 dt; f32 dpos; f32 vel }
 *
 * Knot records are IEEE-754 single precision (12 bytes per knot).
 * `dpos` is the position delta against the previous knot in the same
 * stream — delta coding is required because absolute f32 positions
 * quantize badly at large magnitudes (extruder axes accumulate
 * hundreds of metres of filament over a print, where f32 resolution
 * exceeds 10 µm and would inject extrusion-velocity noise; delta
 * magnitudes stay in the millimetre range where f32 resolution is
 * nanometres). The encoder uses feedback reconstruction (each delta
 * is computed against the quantized running position, not the exact
 * one), so positional error is bounded by one step's quantization
 * instead of accumulating as a random walk. The first knot of a
 * stream carries dt = 0, dpos = 0; its absolute position is the
 * stream header's start_pos. Version-1 files (f64 dt/pos/vel knot
 * records, no start_pos) remain decodable.
 *
 * All integers u32, little-endian; header/certification floats f64.
 *
 * A JSON debug encoding carries the identical structure for inspection
 * and test golden files; it is a fidelity encoding, not a wire format.
 *
 * ## Correctness contract
 *
 * 1. Position and velocity at every knot are exact samples of the source
 *    trajectory (no rounding to a grid).
 * 2. The certified deviation numbers are numerical upper bounds of
 *    |H(t) − x_true(t)| sampled far denser than knot spacing; they are
 *    evidence-grade, not analytic proofs.
 * 3. Extruder channels may carry *compensated* filament position
 *    (pressure advance baked in) or raw volumetric position, selected
 *    per export; flag bit0 records which. An executor must not apply
 *    additional pressure advance to compensated channels.
 * 4. Blocks are independently schedulable: chaining is the executor's
 *    business. The compiler guarantees velocity continuity *within* a
 *    block; across blocks the toolchain must only chain at points where
 *    the boundary states are compatible (rest or matched velocity).
 *
 * This header is planner-independent by design: the compiled
 * `tether_export` library must stay usable without the motion planner
 * (same constraint as the G-code export pipeline). Planner bridging
 * lives in header-only adapters downstream.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace GCodeExport {

// ============================================================================
// Format constants
// ============================================================================

/** @brief Binary magic, ASCII "TMIR". */
inline constexpr char kIrMagic[4] = {'T', 'M', 'I', 'R'};

/** @brief Current binary format version. */
inline constexpr std::uint32_t kIrVersion = 2;

/** @brief Legacy format version with f64 knot records (decoding only). */
inline constexpr std::uint32_t kIrVersionLegacyF64 = 1;

/** @brief Header flag: extruder channels carry compensated (PA-baked) positions. */
inline constexpr std::uint32_t kIrFlagExtrusionCompensated = 1u << 0;

/** @brief Header flag: per-channel certification block is present. */
inline constexpr std::uint32_t kIrFlagHasCertification = 1u << 1;

/** @brief Maximum channels in one document (channel_mask is u32). */
inline constexpr std::size_t kIrMaxChannels = 32;

// ============================================================================
// Core types
// ============================================================================

/** @brief Channel semantic kind. */
enum class IrChannelKind : std::uint8_t {
    Cartesian = 0, /**< Spatial axis (X/Y/Z); executor applies kinematic inverse. */
    Extruder  = 1, /**< Filament axis (E0..En); cumulative filament position. */
    Aux       = 2, /**< Auxiliary continuous axis (e.g. independent Z tilt). */
};

/** @brief Static description of one channel. */
struct IrChannelInfo {
    std::string name;            /**< Short axis name ("X", "E0", ...), max 7 chars. */
    IrChannelKind kind = IrChannelKind::Cartesian;
};

/**
 * @brief One Hermite knot.
 *
 * `dt` is seconds since the previous knot (0 for the first knot of a
 * channel stream). `pos`/`vel` are exact source-trajectory samples in
 * the compiler's frame (mm, mm/s).
 */
struct IrKnot {
    double dt = 0.0;
    double pos = 0.0;
    double vel = 0.0;
};

/** @brief The knot stream of one channel within one block. */
struct IrChannelStream {
    std::uint32_t channelIndex = 0;
    std::vector<IrKnot> knots;   /**< ≥ 2 knots; first has dt = 0. */
};

/**
 * @brief One independently schedulable motion block.
 *
 * Block-local time starts at 0 and runs for `duration` seconds.
 * Channels not present in `streams` are stationary for the duration.
 */
struct IrBlock {
    std::uint32_t id = 0;
    double duration = 0.0;
    std::vector<IrChannelStream> streams;  /**< Ascending channel index, none empty. */
};

/** @brief Per-channel certification result (numerical, post-compile). */
struct IrChannelCertification {
    double maxPositionDeviation = 0.0;  /**< max |H(t) − x_true(t)| [mm] */
    double maxVelocityDeviation = 0.0;  /**< max |H′(t) − v_true(t)| [mm/s] */
    std::uint32_t knotCount = 0;        /**< knots across all blocks */
    bool hitMinStep = false;            /**< tolerance unachievable at minStep somewhere */
};

/** @brief A complete TMIR document: header plus all blocks. */
struct IrDocument {
    std::vector<IrChannelInfo> channels;
    std::vector<IrBlock> blocks;
    bool extrusionCompensated = false;
    /** @brief Per-channel certification (empty when not computed). */
    std::vector<IrChannelCertification> certification;

    /** @brief Channel mask bits actually used by a block. */
    std::uint32_t blockChannelMask(const IrBlock& b) const {
        std::uint32_t mask = 0;
        for (const auto& s : b.streams)
            if (s.channelIndex < 32)
                mask |= (1u << s.channelIndex);
        return mask;
    }
};

// ============================================================================
// Compiler input model (planner-independent)
// ============================================================================

/**
 * @brief Scalar time-series source for one channel within one block.
 *
 * Both functions take block-local time in seconds and must be exact
 * evaluations of the underlying analytic trajectory. `velocity` is the
 * time derivative of `position`; it is required because the Hermite
 * knots carry exact velocities — supplying finite differences here
 * would silently break C¹ continuity fidelity, so callers must provide
 * the analytic derivative.
 */
struct IrChannelSource {
    std::function<double(double)> position;  /**< x(t) [mm] */
    std::function<double(double)> velocity;  /**< v(t) [mm/s] */
    /** @brief Per-channel velocity discontinuities, unioned with the
     *  block-level `IrBlockInput::breakTimes` during compilation.
     *
     *  Breaks are only needed where *this channel's* velocity steps:
     *  at a pure X→Y corner, a stationary Z channel has no discontinuity
     *  and must not pay re-anchor knots. Channels whose motion is
     *  continuous through a block-level break ignore it. */
    std::vector<double> breakTimes;
};

/**
 * @brief Input for compiling one block.
 *
 * `channels` is indexed by document channel index; a nullopt entry means
 * the channel is stationary throughout the block (it is omitted from the
 * channel mask). `duration` must exactly cover the motion; sources are
 * only sampled within [0, duration].
 */
struct IrBlockInput {
    std::uint32_t id = 0;
    double duration = 0.0;
    std::vector<std::optional<IrChannelSource>> channels;
    /**
     * @brief Sorted block-local times of velocity discontinuities [s].
     *
     * Klipper-style junction velocity makes the task-space velocity
     * genuinely discontinuous at every unblended corner with nonzero
     * junction speed: the direction changes instantaneously while the
     * speed does not pass through zero. No Hermite interval can
     * interpolate across such a step, so the compiler must end one
     * interval exactly at the break and re-anchor a fresh interval
     * after it. The discontinuity is represented in the stream as two
     * knots at the same time instant — the first carrying the
     * left-side velocity, the second (dt = 0) the right-side velocity.
     *
     * Position stays continuous across breaks; executors evaluating
     * position are unaffected. Times outside (0, duration) are ignored.
     * The list must be sorted ascending; duplicates within 1 ns are
     * merged by the compiler.
     */
    std::vector<double> breakTimes;
};

/** @brief Compiler tuning parameters. */
struct IrCompilerOptions {
    /** @brief Certified position tolerance per knot interval [mm]. */
    double toleranceMm = 1e-3;
    /** @brief Velocity tolerance per knot interval [mm/s]; intervals
     *  whose interior velocity deviation exceeds this are bisected as
     *  well. Matters for executors that use exact knot velocities as
     *  feedforward: interior deviation scales roughly with
     *  position-error / interval-length. */
    double velocityToleranceMmS = 0.1;
    /** @brief First (sparsest) trial step [s]. */
    double initialStep = 0.1;
    /** @brief Smallest allowed knot spacing [s]; below this the interval
     *  is accepted even if out of tolerance (recorded as hitMinStep). */
    double minStep = 5e-4;
    /** @brief Interior samples per interval during knot placement. */
    int placementSamples = 4;
    /** @brief Safety margin applied during placement: an interval is only
     *  accepted when its sampled deviation is below tolerance × margin.
     *  Placement samples fewer interior points than the certification
     *  pass, so the true interior maximum can exceed the sampled one;
     *  the margin absorbs that gap in practice. This is a heuristic
     *  evidence-grade margin, not an analytic bound. */
    double placementMargin = 0.5;
    /** @brief Interior samples per interval during the denser
     *  post-compile certification pass (must exceed placementSamples
     *  for the certificate to mean anything). */
    int certificationSamples = 33;
    /** @brief Extruder channels carry compensated positions. */
    bool compensatedExtrusion = false;
};

// ============================================================================
// Compiler statistics
// ============================================================================

/** @brief Per-channel compile statistics. */
struct IrChannelCompileStats {
    std::uint32_t knotCount = 0;
    bool hitMinStep = false;
};

} // namespace GCodeExport
