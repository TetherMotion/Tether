/**
 * @file MotionIRCompiler.hpp
 * @brief Adaptive Hermite-knot compiler: analytic trajectory → TMIR blocks.
 *
 * @details
 * The compiler converts exact scalar time-series sources (position and
 * velocity as functions of block-local time) into the adaptive knot
 * streams of the TMIR format. Knot placement is a greedy refinement
 * loop: starting from the sparsest trial step, each candidate interval
 * is certified numerically — the cubic Hermite interpolant through the
 * exact endpoint states is compared against the true position at
 * interior sample points — and bisected until the deviation falls below
 * `toleranceMm` (or `minStep` is reached, which is recorded as a
 * hitMinStep warning rather than silently accepted).
 *
 * After all blocks are compiled, an independent denser certification
 * pass re-measures the maximum deviation over every interval and stores
 * the results in the document — evidence-grade numerical certificates
 * of what the file actually contains.
 *
 * The implementation is planner-independent: sources are opaque
 * `std::function` pairs. See `MotionIR.hpp` for the format contract.
 */
#pragma once

#include "MotionIR.hpp"

#include <ostream>
#include <vector>

namespace GCodeExport {

/**
 * @brief Evaluate the cubic Hermite interpolant of a knot pair.
 *
 * Reference implementation of the TMIR evaluation semantics — the same
 * math an executor must implement (in C, Python, or MCU firmware).
 *
 * @param k0   Knot at interval start.
 * @param k1   Knot at interval end (`k1.dt` is the interval length h).
 * @param tau  Local time within the interval [s], clamped to [0, h].
 * @return Interpolated position [mm].
 */
double irHermitePosition(const IrKnot& k0, const IrKnot& k1, double tau);

/** @brief Derivative (velocity) of the cubic Hermite interpolant [mm/s]. */
double irHermiteVelocity(const IrKnot& k0, const IrKnot& k1, double tau);

/**
 * @brief Evaluate a compiled channel stream at block-local time t.
 * @param knots Knot stream (≥ 2 knots, first dt = 0).
 * @param t     Block-local time [s], clamped to the stream domain.
 * @return Interpolated position [mm].
 */
double irEvaluatePosition(const std::vector<IrKnot>& knots, double t);

/** @brief Interpolated velocity of a compiled channel stream [mm/s]. */
double irEvaluateVelocity(const std::vector<IrKnot>& knots, double t);

/**
 * @brief Compile one channel source into an adaptive knot stream.
 *
 * The stream always starts with a knot at t = 0 and ends with a knot at
 * exactly t = duration, so block boundary states are exact.
 *
 * @param source   Exact position/velocity functions of block-local time.
 * @param duration Block duration [s] (must be > 0).
 * @param options  Tolerance and spacing parameters.
 * @param stats    Optional out statistics (knot count, min-step hits).
 * @return Knot stream (without channel index assignment).
 */
std::vector<IrKnot> irCompileChannel(
    const IrChannelSource& source,
    double duration,
    const IrCompilerOptions& options,
    IrChannelCompileStats* stats = nullptr,
    const std::vector<double>* breakTimes = nullptr);

/**
 * @brief Certify a compiled stream against its source, densely.
 *
 * Samples every interval at `samples` interior points (uniformly) and
 * reports the maximum absolute position/velocity deviation. For the
 * certificate to be meaningful this must be denser than the sampling
 * used during placement.
 *
 * @param knots   Compiled stream.
 * @param source  The original exact source.
 * @param samples Interior samples per interval (≥ 3).
 * @return Certification numbers for this stream.
 */
IrChannelCertification irCertifyChannel(
    const std::vector<IrKnot>& knots,
    const IrChannelSource& source,
    int samples);

/**
 * @brief Compile a whole document.
 *
 * @param channels Channel table (becomes the document header).
 * @param blocks   Block inputs; each block is compiled independently.
 * @param options  Compiler parameters; `compensatedExtrusion` is copied
 *                 into the document flag (it describes how the caller
 *                 produced the extruder sources — the compiler itself
 *                 is agnostic).
 * @param compileStats Optional per-channel aggregate statistics.
 * @return Document with certification populated.
 */
IrDocument irCompileDocument(
    const std::vector<IrChannelInfo>& channels,
    const std::vector<IrBlockInput>& blocks,
    const IrCompilerOptions& options,
    std::vector<IrChannelCompileStats>* compileStats = nullptr);

} // namespace GCodeExport
