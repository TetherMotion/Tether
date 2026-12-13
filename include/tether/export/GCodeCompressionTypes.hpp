/**
 * @file GCodeCompressionTypes.hpp
 * @brief Public option/error/statistics types for certified G-code export.
 *
 * @details
 * These types are the front door of the G-code export/compression pipeline.
 * They intentionally have no dependency on the motion-planner component: the
 * compiled `tether_export` library must stay independent of
 * `tether_motion_planner` (see GCODE-EXPORT-PLAN.md §3.2).
 */
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace GCodeExport {

/** @brief Backend-neutral primitive kind. */
enum class PrimitiveKind : std::uint8_t {
    Line,
    ArcCW,
    ArcCCW,
};

/** @brief Canonical cyclic coordinate-plane identifier. */
enum class ExportArcPlane : std::uint8_t {
    XY,
    XZ,
    YZ,
};

/** @brief Requested output primitive family. */
enum class PrimitiveSet : std::uint8_t {
    LinesOnly,
    LinesAndArcs,
};

/**
 * @brief Optimization mode.
 *
 * `PieceVertexOptimal` runs the full per-group dynamic program and is
 * count-optimal within the declared candidate model. `FastGreedyContinuous`
 * (historical name) is a greedy farthest-reach solver: exponential probing
 * plus bisection per step, lines preferred over arcs. It is certified per
 * emitted primitive but not count-optimal in general; on recompressed input
 * it matches the strict result on the fixtures in the test-suite. The
 * strict solve still runs as a fallback for groups the greedy walk cannot
 * complete.
 */
enum class OptimalityMode : std::uint8_t {
    PieceVertexOptimal,
    FastGreedyContinuous,
};

/** @brief Motion role of an output primitive. */
enum class MotionRole : std::uint8_t {
    Feed,
    Rapid,
};

/** @brief Feed assignment policy. */
enum class FeedPolicy : std::uint8_t {
    TimeAverage,
    ConservativeMinimum,
    Endcap,
};

/** @brief Error code for every export-stage failure. */
enum class ExportErrorCode : std::uint8_t {
    None,
    EmptyPath,
    DimensionUnsupported,
    DiscontinuousPath,
    InvalidTolerance,
    InvalidOptions,
    InvalidGeometry,
    NoFeasiblePrimitive,
    ProfileMissing,
    ProfileMismatch,
    MetadataMismatch,
    EmitterRejectedPrimitive,
    ResourceLimitExceeded,
    NotImplemented,
};

/** @brief Error code plus human-readable diagnostic. */
struct ExportError {
    ExportErrorCode code = ExportErrorCode::None;
    std::string message;
};

/** @brief Klipper square-corner-velocity machine configuration. */
struct KlipperScvConfig {
    double squareCornerVelocityMmPerSec = 5.0;
    double maxAccelMmPerSec2 = 3000.0;
    double maxVelocityMmPerSec = 200.0;
    /**
     * @brief Klipper's minimum cruise ratio. Accepted for configuration
     * compatibility but intentionally NOT modeled: the pairwise
     * trapezoidal estimate does not simulate Klipper's look-ahead queue
     * or minimum-cruise-ratio propagation, so junction speeds near full
     * cruise may be optimistic. Reports must state this via
     * `min_cruise_ratio_modeled: false`.
     */
    double minCruiseRatio = 0.5;
    double arcResolutionMm = 1.0;
};

/** @brief Complete compression configuration. */
struct CompressionOptions {
    // Final end-to-end spatial tolerance. The certifier reserves
    // textEmissionMarginMm for fixed-precision G-code quantization.
    double toleranceMm = 0.02;
    double textEmissionMarginMm = 5e-9;
    PrimitiveSet primitiveSet = PrimitiveSet::LinesAndArcs;
    OptimalityMode optimalityMode = OptimalityMode::PieceVertexOptimal;

    // Only X/Y/Z participate by default. If the path dimension is less than 3,
    // missing axes are ignored.
    std::array<bool, 3> errorAxes{true, true, true};

    // Initial implementation: planar coordinate-plane arcs only.
    double maxArcSweepRad = 6.28318530717958647692; // 2*pi
    bool allowFullCircle = true;
    double maxArcRadiusMm = 1e6;       // bounded fixed-end arc family
    double perpendicularConstantTolMm = 1e-9; // v1 planar-arc constancy test
    double exactCircularInputTolMm = 5e-9;    // exact-input circle recognition

    // Root-isolation and numerical certification controls.
    double rootIsolationTol = 1e-9;
    double certificateSafetyMarginMm = 1e-9;

    // Defensive resource limits. maxNodes caps the normalized strict/input
    // node set; continuousMaxInsertedNodes separately caps additional interior
    // nodes in fast mode. Hitting these is an error in strict mode,
    // not silent truncation.
    std::size_t maxNodes = 100000;
    std::size_t maxCandidateEvaluations = 20'000'000;

    // Continuous/greedy mode.
    int continuousMaxIterations = 8;
    double continuousEndpointToleranceMm = 1e-4;
    std::size_t continuousMaxInsertedNodes = 4096;

    // Tie-breaking. The compressor's optional Stage-B execution tie-break
    // uses executionConfig as a shape-only Klipper SCV approximation. It does
    // not depend on final FeedMapper output, avoiding a compression/feed
    // circular dependency.
    bool useExecutionTieBreak = false;
    KlipperScvConfig executionConfig;
    bool preferLineOnEqualCost = true;

    // Debug/testing only: disable the conservative FW/BW reach-bound
    // pruning arrays. Pruning may only skip provably infeasible candidates,
    // so results must be identical either way; this toggle exists so tests
    // can verify that invariant directly.
    bool disableReachPruning = false;

    /// Disable the junction-bridgeability group splitting (A/B comparison
    /// only). The split is sound: when no primitive type can certify the
    /// minimal two-interval candidate spanning a junction, no longer
    /// candidate can span it either, so the DP decomposition is exact.
    bool disableBridgeabilitySplit = false;

    // Re-enable the fixed-end arc existence branch-and-bound in fast mode.
    // The gate is the dominant compression cost on geometry that is not
    // arc-shaped (its search runs per candidate, per plane, per
    // orientation). Fast mode targets recompressed input whose arc pieces
    // are already exact — the direct three-point fit certifies them
    // without any search — so the gate only burns time there. Strict mode
    // always runs the complete gate; its exactness claims are unaffected.
    bool enableArcSecondChanceInFastMode = false;

    // Hard cap on primitive span measured in nodes: candidates (i,k) with
    // k - i > maxPrimitiveSpanNodes are never evaluated, bounding the
    // per-group dynamic program to O(M * maxPrimitiveSpanNodes) candidate
    // pairs instead of O(M^2). This is what makes large inputs tractable:
    // without it a few hundred nodes per semantic group cost tens of
    // minutes in certified fits. The default is generous — measured in
    // nodes, not millimetres, so dense tessellation still merges usefully
    // — and optimal primitives in curved/zigzag regions are 1-2 nodes
    // long anyway, while long collinear runs are single pieces after
    // recompression. 0 disables the cap (exact within the declared model
    // but potentially quadratic). When the cap binds, strict mode's
    // exact-optimality claim is retracted in the statistics.
    std::size_t maxPrimitiveSpanNodes = 32;
};

/** @brief Compression statistics, populated on success. */
struct CompressionStats {
    std::size_t inputPieces = 0;
    std::size_t inputNodes = 0;             // normalized strict/input boundary nodes
    std::size_t continuousInsertedNodes = 0; // vestigial: the former continuous-enrichment fast mode was replaced by direct greedy solving; always 0
    std::size_t coverabilitySplitPieces = 0; // pieces needing interior subdivision
    std::size_t coverabilityInsertedNodes = 0; // interior nodes inserted for coverability
    std::size_t semanticGroups = 0;
    std::size_t candidateEvaluations = 0;
    std::size_t lineCandidateEvaluations = 0;
    std::size_t arcCandidateEvaluations = 0;
    std::size_t certificateCacheHits = 0;
    std::size_t outputLines = 0;
    std::size_t outputArcs = 0;
    std::size_t outputMotionBlocks = 0;      // spatial compressed primitives only
    std::size_t outputAuxEvents = 0;         // zero-length auxiliary moves preserved verbatim
    std::size_t outputCommands = 0;          // verbatim non-motion lines preserved
    double maxCertifiedDeviationMm = 0.0;
    double compressionRatio = 0.0;
    double optimizationTimeSeconds = 0.0;
    std::size_t feedClampCount = 0;
    bool exactOptimalWithinDeclaredModel = false;
    std::string optimalityExplanation;
};

/**
 * @brief Validate a compression options structure.
 * @param options Options to validate.
 * @return `None` when valid, otherwise a precise validation error.
 */
ExportError validateCompressionOptions(const CompressionOptions& options);

} // namespace GCodeExport
