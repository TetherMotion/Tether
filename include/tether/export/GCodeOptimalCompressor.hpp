/**
 * @file GCodeOptimalCompressor.hpp
 * @brief Certified count-optimal G-code compressor.
 */
#pragma once

#include "GCodeCompressionTypes.hpp"
#include "GCodePrimitive.hpp"
#include "GCodePrimitiveFitter.hpp"

#include <string>

namespace GCodeExport {

/** @brief Result of a compression run. */
struct CompressionResult {
    ExportProgram program;
    ExportError error;
};

/** @brief Result of a farthest-reach probe over one group span. */
struct FarthestReach {
    double endS = 0.0; ///< Farthest certified-feasible endpoint (> startS).
    bool found = false; ///< True when `endS > startS`.
};

/**
 * @brief Farthest certified-feasible primitive endpoint from `startS`.
 *
 * Probes every candidate type allowed for `role` over `[startS, groupEndS]`
 * and returns the farthest endpoint a single certified line or arc can
 * reach. This is the pure reach probe used by fast greedy-continuous
 * compression; it performs no node insertion or bookkeeping.
 */
FarthestReach farthestReachFrom(
    const tether::motion::PiecewiseNurbsPath& path, double startS,
    double groupEndS, MotionRole role, const CompressionOptions& options,
    const PrimitiveFitter& fitter);

/**
 * @brief Count-optimal (strict) or greedy-continuous G-code compressor.
 *
 * The compressor never performs fitting itself; it delegates to a
 * `PrimitiveFitter` and only optimizes over certified feasible edges.
 */
class GCodeOptimalCompressor {
public:
    /**
     * @brief Construct from options.
     * @param options Compression options (validated inside `compress`).
     */
    explicit GCodeOptimalCompressor(CompressionOptions options);

    /**
     * @brief Compress a path into a backend-neutral export program.
     * @param path Source geometry.
     * @param metadata Optional input semantics.
     * @return Result with error; `program` is complete only on success.
     */
    CompressionResult compress(
        const tether::motion::PiecewiseNurbsPath& path,
        const ExportInputMetadata& metadata = {}) const;

private:
    CompressionOptions options_;
    PrimitiveFitter fitter_;
};

} // namespace GCodeExport
