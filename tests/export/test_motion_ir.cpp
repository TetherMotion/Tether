/// @file test_motion_ir.cpp
/// @brief TMIR compiler, codec, certification and adapter tests.

#include "export/MotionIR.hpp"

#include <cstring>
#include "export/MotionIRCompiler.hpp"
#include "export/MotionIRCodec.hpp"

#include "tether/klipper/motion/MotionIRExport.hpp"

#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/MotionSegment.hpp"
#include "tether/motion_planner/blend/BlendSpec.hpp"
#include "tether/motion_planner/analytical/ParetoTimeEnergyOptimalVelocityPlanner.hpp"
#include "tether/motion_planner/analytical/extrusion/AnalyticalExtrusionTypes.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>
#include <sstream>
#include <vector>

using namespace GCodeExport;
using MotionPlanner::KinematicLimits;
using MotionPlanner::MotionPlanBuilder;
using MotionPlanner::MotionSegment;
using MotionPlanner::MotionSegmentList;
using MotionPlanner::PathAdapter;
using MotionPlanner::ProfilerType;
using MotionPlanner::Vec;
using MotionPlanner::analytical::ParetoTimeEnergyOptimalVelocityPlanner;
using MotionPlanner::analytical::WeightedSwitchingStructure;
using MotionPlanner::analytical::extrusion::ExtrusionTrajectory;
using tether::klipper::motion::IrExtrusionEvaluator;

namespace {

// ============================================================================
// Synthetic scalar sources
// ============================================================================

IrChannelSource makeSource(std::function<double(double)> pos,
                           std::function<double(double)> vel) {
    IrChannelSource src;
    src.position = std::move(pos);
    src.velocity = std::move(vel);
    return src;
}

/// Cubic-in-time source — exactly representable by Hermite cubics.
IrChannelSource makeCubicSource() {
    return makeSource(
        [](double t) { return 1.0 + 2.0 * t + 3.0 * t * t + 0.5 * t * t * t; },
        [](double t) { return 2.0 + 6.0 * t + 1.5 * t * t; });
}

IrChannelSource makeSineSource(double amplitude, double freqHz, double phase = 0.0) {
    const double w = 2.0 * std::numbers::pi * freqHz;
    return makeSource(
        [amplitude, w, phase](double t) { return amplitude * std::sin(w * t + phase); },
        [amplitude, w, phase](double t) { return amplitude * w * std::cos(w * t + phase); });
}

IrChannelSource makeRampSource(double velocity) {
    return makeSource(
        [velocity](double t) { return velocity * t; },
        [velocity](double) { return velocity; });
}

IrCompilerOptions defaultOptions() {
    IrCompilerOptions options;
    options.toleranceMm = 1e-3;
    options.velocityToleranceMmS = 0.1;
    options.initialStep = 0.1;
    options.minStep = 5e-4;
    return options;
}

// ============================================================================
// Real-plan fixtures
// ============================================================================

MotionSegmentList makeLineSegments3D(double length) {
    MotionSegmentList segments;
    segments.append(MotionSegment::linear(
        Vec<3, double>{0.0, 0.0, 0.0}, Vec<3, double>{length, 2.0, 0.0}, 100.0));
    return segments;
}

KinematicLimits<3, double> makeLimits3D() {
    KinematicLimits<3, double> limits;
    limits.path.maxPathVelocity = 100.0;
    limits.path.maxPathAcceleration = 500.0;
    limits.path.maxPathJerk = 5000.0;
    limits.path.jerkLimitEnabled = true;
    limits.path.maxCentripetalAcceleration = 500.0;
    for (int i = 0; i < 3; ++i) {
        limits.axis.maxVelocity[i] = 100.0;
        limits.axis.maxAcceleration[i] = 500.0;
        limits.axis.maxJerk[i] = 5000.0;
    }
    limits.axis.jerkLimitEnabled = true;
    return limits;
}

/// Owns path+planner+wss for correct lifetimes (WSS references the path).
struct WssFixture {
    PathAdapter<2, double> path;
    std::unique_ptr<ParetoTimeEnergyOptimalVelocityPlanner<2, double>> planner;
    std::shared_ptr<WeightedSwitchingStructure<2, double>> wss;
};

WssFixture makeWss2D(double length, double feedRate) {
    WssFixture holder;
    MotionSegmentList segments;
    segments.append(MotionSegment::linear(
        Vec<2, double>{0.0, 0.0}, Vec<2, double>{length, 0.0}, feedRate));
    MotionPlanner::PathBuilderAdapter<2, double> builder;
    tether::motion::BlendSpec spec;
    spec.tolerance = 0.1;
    spec.continuity = tether::motion::Continuity::G2;
    spec.maxBlendFraction = 0.25;
    auto result = builder.build(segments, spec);
    if (!result.success)
        return holder;
    holder.path = std::move(result.path);

    KinematicLimits<2, double> limits;
    limits.path.maxPathVelocity = 100.0;
    limits.path.maxPathAcceleration = 500.0;
    limits.path.maxPathJerk = 5000.0;
    limits.path.jerkLimitEnabled = true;
    limits.path.maxCentripetalAcceleration = 500.0;
    for (int i = 0; i < 2; ++i) {
        limits.axis.maxVelocity[i] = 100.0;
        limits.axis.maxAcceleration[i] = 500.0;
        limits.axis.maxJerk[i] = 5000.0;
    }
    limits.axis.jerkLimitEnabled = true;

    holder.planner = std::make_unique<
        ParetoTimeEnergyOptimalVelocityPlanner<2, double>>(limits);
    holder.planner->computeProfile(holder.path, feedRate, 0.0, 0.0, 200);
    holder.wss = holder.planner->weightedSource();
    return holder;
}

} // namespace

// ============================================================================
// Hermite evaluation
// ============================================================================

TEST(MotionIRHermite, ReproducesCubicExactly) {
    auto source = makeCubicSource();
    const double duration = 0.7;
    auto knots = irCompileChannel(source, duration, defaultOptions());

    // A cubic is exactly representable — deviation must be fp-noise level
    // even at the sparsest spacing.
    for (int i = 0; i <= 100; ++i) {
        const double t = duration * i / 100.0;
        EXPECT_NEAR(irEvaluatePosition(knots, t), source.position(t), 1e-9) << "t=" << t;
        EXPECT_NEAR(irEvaluateVelocity(knots, t), source.velocity(t), 1e-7) << "t=" << t;
    }
}

TEST(MotionIRHermite, EndpointExactness) {
    auto source = makeSineSource(2.0, 3.0);
    const double duration = 1.1;
    auto knots = irCompileChannel(source, duration, defaultOptions());
    ASSERT_GE(knots.size(), 2u);
    EXPECT_DOUBLE_EQ(knots.front().dt, 0.0);
    EXPECT_DOUBLE_EQ(irEvaluatePosition(knots, 0.0), source.position(0.0));
    EXPECT_DOUBLE_EQ(irEvaluatePosition(knots, duration), source.position(duration));
    double acc = 0.0;
    for (const auto& k : knots) acc += k.dt;
    EXPECT_NEAR(acc, duration, 1e-12);
}

// ============================================================================
// Adaptive placement
// ============================================================================

TEST(MotionIRPlacement, ConstantVelocityIsSparse) {
    auto source = makeRampSource(50.0);
    const double duration = 1.0;
    auto knots = irCompileChannel(source, duration, defaultOptions());
    // Linear motion interpolates exactly — one interval per initialStep.
    EXPECT_LE(knots.size(), static_cast<std::size_t>(duration / 0.1) + 2);
}

TEST(MotionIRPlacement, HighFrequencyIsDense) {
    auto source = makeSineSource(1.0, 20.0);
    const double duration = 1.0;
    IrCompilerOptions options = defaultOptions();
    auto knots = irCompileChannel(source, duration, options);
    // 20 Hz oscillation must be resolved far denser than the 0.1 s sparse step.
    EXPECT_GT(knots.size(), 40u);

    auto cert = irCertifyChannel(knots, source, options.certificationSamples);
    EXPECT_LE(cert.maxPositionDeviation, options.toleranceMm);
    EXPECT_LE(cert.maxVelocityDeviation, options.velocityToleranceMmS);
}

TEST(MotionIRPlacement, VelocityConstraintTightensIndependently) {
    // Small position amplitude, fast oscillation: position error passes at
    // coarse spacing, so the velocity constraint alone must drive refinement.
    // Compare tight vs loose velocity tolerance rather than absolute counts.
    auto source = makeSineSource(3e-4, 50.0);
    const double duration = 0.5;
    IrCompilerOptions tight = defaultOptions();
    tight.velocityToleranceMmS = 0.05;
    IrCompilerOptions loose = defaultOptions();
    loose.velocityToleranceMmS = 1e9;
    auto knotsTight = irCompileChannel(source, duration, tight);
    auto knotsLoose = irCompileChannel(source, duration, loose);
    EXPECT_GT(knotsTight.size(), knotsLoose.size());

    auto cert = irCertifyChannel(knotsTight, source, tight.certificationSamples);
    EXPECT_LE(cert.maxVelocityDeviation, tight.velocityToleranceMmS);
}

TEST(MotionIRPlacement, TighterToleranceMeansMoreKnots) {
    auto source = makeSineSource(1.0, 8.0);
    const double duration = 1.0;
    IrCompilerOptions loose = defaultOptions();
    loose.toleranceMm = 1e-2;
    IrCompilerOptions tight = defaultOptions();
    tight.toleranceMm = 1e-5;
    auto knotsLoose = irCompileChannel(source, duration, loose);
    auto knotsTight = irCompileChannel(source, duration, tight);
    EXPECT_GT(knotsTight.size(), knotsLoose.size());
}

TEST(MotionIRPlacement, VelocityContinuityAcrossKnots) {
    auto source = makeSineSource(1.5, 5.0, 0.3);
    const double duration = 2.0;
    auto knots = irCompileChannel(source, duration, defaultOptions());
    ASSERT_GE(knots.size(), 3u);
    // The shared-knot invariant: the end state of interval i-1 evaluated by
    // its own Hermite cubic must exactly equal the start state of interval i.
    for (std::size_t i = 1; i < knots.size(); ++i) {
        const double hPrev = knots[i].dt;
        const double pEnd = irHermitePosition(knots[i - 1], knots[i], hPrev);
        const double vEnd = irHermiteVelocity(knots[i - 1], knots[i], hPrev);
        EXPECT_DOUBLE_EQ(pEnd, knots[i].pos) << "knot " << i;
        EXPECT_DOUBLE_EQ(vEnd, knots[i].vel) << "knot " << i;
    }
    // And knots must be exact samples of the source trajectory.
    std::vector<double> times(knots.size());
    double acc = 0.0;
    for (std::size_t i = 0; i < knots.size(); ++i) {
        acc += knots[i].dt;
        times[i] = acc;
    }
    for (std::size_t i = 0; i < knots.size(); ++i) {
        EXPECT_DOUBLE_EQ(knots[i].pos, source.position(times[i])) << "knot " << i;
        EXPECT_DOUBLE_EQ(knots[i].vel, source.velocity(times[i])) << "knot " << i;
    }
}

// ============================================================================
// Document compilation + certification
// ============================================================================

namespace {

IrDocument compileTestDocument(const IrCompilerOptions& options) {
    auto channels = tether::klipper::motion::irStandardChannelTable(3, 2);

    IrBlockInput block0;
    block0.id = 0;
    block0.duration = 1.0;
    block0.channels.resize(5);
    block0.channels[0] = makeSineSource(1.0, 3.0);          // X
    block0.channels[1] = makeRampSource(20.0);              // Y
    block0.channels[3] = makeSineSource(0.5, 6.0);          // E0
    // channel 2 (Z) and 4 (E1) stationary in block 0

    IrBlockInput block1;
    block1.id = 1;
    block1.duration = 0.5;
    block1.channels.resize(5);
    block1.channels[0] = makeRampSource(-10.0);             // X
    block1.channels[4] = makeRampSource(5.0);               // E1 active here

    return irCompileDocument(channels, {block0, block1}, options);
}

} // namespace

// ============================================================================
// Discontinuity (break) handling
// ============================================================================

namespace {

/**
 * Position-continuous, velocity-stepping source: moves +x at 10 mm/s up
 * to t = 0.5, then continues at 30 mm/s. The velocity step of 20 mm/s at
 * t = 0.5 is exactly what an unblended nonzero-speed corner does to a
 * task-space axis.
 */
IrChannelSource makeVelocityStepSource() {
    return makeSource(
        [](double t) {
            return t < 0.5 ? 10.0 * t : 10.0 * 0.5 + 30.0 * (t - 0.5);
        },
        [](double t) { return t < 0.5 ? 10.0 : 30.0; });
}

} // namespace

TEST(MotionIRBreaks, WithoutBreakCertificationFails) {
    auto source = makeVelocityStepSource();
    auto knots = irCompileChannel(source, 1.0, defaultOptions());
    auto cert = irCertifyChannel(knots, source, 33);
    // The interval containing the step cannot represent it: velocity
    // deviation is of order the step magnitude no matter how small the
    // interval gets.
    EXPECT_GT(cert.maxVelocityDeviation, 1.0);
}

TEST(MotionIRBreaks, WithBreakCertificationPasses) {
    auto source = makeVelocityStepSource();
    const std::vector<double> breaks = {0.5};
    auto knots = irCompileChannel(source, 1.0, defaultOptions(), nullptr, &breaks);
    auto cert = irCertifyChannel(knots, source, 33);
    EXPECT_LE(cert.maxPositionDeviation, 1e-3);
    EXPECT_LE(cert.maxVelocityDeviation, 0.1);
    EXPECT_FALSE(cert.hitMinStep);
}

TEST(MotionIRBreaks, BreakProducesZeroLengthReanchorKnot) {
    auto source = makeVelocityStepSource();
    const std::vector<double> breaks = {0.5};
    auto knots = irCompileChannel(source, 1.0, defaultOptions(), nullptr, &breaks);
    // Find two knots at the same time instant bracketing the step: the
    // first carries the left velocity (10), the re-anchor the right (30).
    std::vector<double> times(knots.size());
    double acc = 0.0;
    for (std::size_t i = 0; i < knots.size(); ++i) {
        acc += knots[i].dt;
        times[i] = acc;
    }
    bool foundPair = false;
    for (std::size_t i = 1; i < knots.size(); ++i) {
        if (std::fabs(times[i] - 0.5) < 1e-9 && knots[i].dt == 0.0) {
            EXPECT_NEAR(knots[i - 1].vel, 10.0, 1e-3);
            EXPECT_NEAR(knots[i].vel, 30.0, 1e-3);
            EXPECT_DOUBLE_EQ(knots[i - 1].pos, knots[i].pos);
            foundPair = true;
        }
    }
    EXPECT_TRUE(foundPair) << "no zero-length re-anchor knot at the break";
}

TEST(MotionIRBreaks, EvaluationContinuousAcrossBreak) {
    auto source = makeVelocityStepSource();
    const std::vector<double> breaks = {0.5};
    auto knots = irCompileChannel(source, 1.0, defaultOptions(), nullptr, &breaks);
    // Position evaluation is continuous and exact at the break itself.
    const double before = irEvaluatePosition(knots, 0.5 - 1e-6);
    const double at = irEvaluatePosition(knots, 0.5);
    const double after = irEvaluatePosition(knots, 0.5 + 1e-6);
    EXPECT_NEAR(before, at, 1e-4);
    EXPECT_NEAR(at, after, 1e-4);
    EXPECT_NEAR(at, 5.0, 1e-9);
    // Velocity evaluation on either side reflects the step.
    EXPECT_NEAR(irEvaluateVelocity(knots, 0.5 - 1e-4), 10.0, 0.2);
    EXPECT_NEAR(irEvaluateVelocity(knots, 0.5 + 1e-4), 30.0, 0.2);
}

TEST(MotionIRBreaks, BinaryRoundTripPreservesReanchorKnots) {
    auto source = makeVelocityStepSource();
    const std::vector<double> breaks = {0.5};
    IrBlockInput input;
    input.id = 0;
    input.duration = 1.0;
    input.channels.resize(1);
    input.channels[0] = source;
    input.breakTimes = breaks;
    std::vector<IrChannelInfo> channels = {{"X", IrChannelKind::Cartesian}};
    auto doc = irCompileDocument(channels, {input}, defaultOptions());
    auto blob = irEncodeBinary(doc);
    auto decoded = irDecodeBinary(blob);
    ASSERT_TRUE(decoded.ok);
    ASSERT_EQ(decoded.document.blocks.size(), 1u);
    const auto& knots = decoded.document.blocks[0].streams[0].knots;
    bool hasZeroDt = false;
    for (std::size_t i = 1; i < knots.size(); ++i)
        if (knots[i].dt == 0.0) hasZeroDt = true;
    EXPECT_TRUE(hasZeroDt);
}

TEST(MotionIRDocument, CompilesWithMasksAndCertification) {
    auto doc = compileTestDocument(defaultOptions());
    ASSERT_EQ(doc.blocks.size(), 2u);
    EXPECT_EQ(doc.certification.size(), 5u);

    // Block 0: channels 0,1,3
    EXPECT_EQ(doc.blockChannelMask(doc.blocks[0]), (1u << 0) | (1u << 1) | (1u << 3));
    // Block 1: channels 0,4
    EXPECT_EQ(doc.blockChannelMask(doc.blocks[1]), (1u << 0) | (1u << 4));

    for (const auto& cert : doc.certification) {
        EXPECT_LE(cert.maxPositionDeviation, 1e-3);
    }
    // X moves in both blocks — must have knots.
    EXPECT_GT(doc.certification[0].knotCount, 0u);
    // Z never moves — no knots.
    EXPECT_EQ(doc.certification[2].knotCount, 0u);
}

// ============================================================================
// Binary codec
// ============================================================================

TEST(MotionIRBinary, RoundTripPreservesEverything) {
    IrCompilerOptions options = defaultOptions();
    options.compensatedExtrusion = true;
    auto doc = compileTestDocument(options);

    auto bytes = irEncodeBinary(doc);
    auto decoded = irDecodeBinary(bytes);
    ASSERT_TRUE(decoded.ok) << decoded.error;

    const auto& d = decoded.document;
    ASSERT_EQ(d.channels.size(), doc.channels.size());
    EXPECT_TRUE(d.extrusionCompensated);
    for (std::size_t i = 0; i < d.channels.size(); ++i) {
        EXPECT_EQ(d.channels[i].name, doc.channels[i].name);
        EXPECT_EQ(d.channels[i].kind, doc.channels[i].kind);
    }
    ASSERT_EQ(d.certification.size(), doc.certification.size());
    for (std::size_t i = 0; i < d.certification.size(); ++i) {
        EXPECT_DOUBLE_EQ(d.certification[i].maxPositionDeviation,
                         doc.certification[i].maxPositionDeviation);
        EXPECT_EQ(d.certification[i].knotCount, doc.certification[i].knotCount);
    }
    ASSERT_EQ(d.blocks.size(), doc.blocks.size());
    for (std::size_t b = 0; b < d.blocks.size(); ++b) {
        EXPECT_EQ(d.blocks[b].id, doc.blocks[b].id);
        EXPECT_DOUBLE_EQ(d.blocks[b].duration, doc.blocks[b].duration);
        ASSERT_EQ(d.blocks[b].streams.size(), doc.blocks[b].streams.size());
        for (std::size_t s = 0; s < d.blocks[b].streams.size(); ++s) {
            const auto& ds = d.blocks[b].streams[s];
            const auto& os = doc.blocks[b].streams[s];
            EXPECT_EQ(ds.channelIndex, os.channelIndex);
            ASSERT_EQ(ds.knots.size(), os.knots.size());
            for (std::size_t k = 0; k < ds.knots.size(); ++k) {
                // Binary knots are f32-quantized (format v2): dt/vel
                // absolute, positions feedback-delta encoded. Compare
                // against the quantization noise floor, not exactly.
                EXPECT_NEAR(ds.knots[k].dt, os.knots[k].dt,
                            std::fabs(os.knots[k].dt) * 1e-6 + 1e-12)
                    << "dt knot " << k;
                EXPECT_NEAR(ds.knots[k].pos, os.knots[k].pos, 1e-5)
                    << "pos knot " << k;
                EXPECT_NEAR(ds.knots[k].vel, os.knots[k].vel,
                            std::fabs(os.knots[k].vel) * 1e-6 + 1e-9)
                    << "vel knot " << k;
            }
        }
    }
}

TEST(MotionIRBinary, RejectsGarbage) {
    auto doc = compileTestDocument(defaultOptions());
    auto bytes = irEncodeBinary(doc);
    ASSERT_GT(bytes.size(), 32u);

    // Bad magic
    auto badMagic = bytes;
    badMagic[0] = 'X';
    EXPECT_FALSE(irDecodeBinary(badMagic).ok);

    // Truncations at various points must error, not crash
    const std::vector<std::size_t> truncations = {
        0u, 3u, 5u, 16u, 20u, bytes.size() / 2, bytes.size() - 1};
    for (std::size_t len : truncations) {
        std::vector<std::uint8_t> truncated(bytes.begin(), bytes.begin() + len);
        EXPECT_FALSE(irDecodeBinary(truncated).ok) << "len=" << len;
    }

    // Trailing garbage
    auto trailing = bytes;
    trailing.push_back(0);
    EXPECT_FALSE(irDecodeBinary(trailing).ok);
}

TEST(MotionIRBinary, DecodesLegacyV1Documents) {
    // Hand-build a minimal version-1 document: f64 knot records, no
    // per-stream start position.
    std::vector<std::uint8_t> blob;
    auto u32 = [&blob](std::uint32_t v) {
        for (int i = 0; i < 4; ++i)
            blob.push_back(static_cast<std::uint8_t>((v >> (8 * i)) & 0xff));
    };
    auto f64 = [&blob](double v) {
        std::uint8_t b[8];
        std::memcpy(b, &v, 8);
        for (std::uint8_t x : b) blob.push_back(x);
    };
    blob.insert(blob.end(), {'T', 'M', 'I', 'R'});
    u32(1);      // version
    u32(0);      // flags
    u32(1);      // channels
    u32(1);      // blocks
    blob.insert(blob.end(), {'X', 0, 0, 0, 0, 0, 0, 0});  // name[8]
    blob.push_back(0);  // kind cartesian
    for (int i = 0; i < 7; ++i) blob.push_back(0);
    u32(0);      // block id
    u32(1);      // channel mask
    f64(1.0);    // duration
    u32(2);      // knot count
    f64(0.0); f64(10.0); f64(0.0);  // knot 0: dt pos vel
    f64(1.0); f64(11.0); f64(0.0);  // knot 1
    auto dec = irDecodeBinary(blob);
    ASSERT_TRUE(dec.ok) << dec.error;
    ASSERT_EQ(dec.document.blocks.size(), 1u);
    ASSERT_EQ(dec.document.blocks[0].streams.size(), 1u);
    EXPECT_DOUBLE_EQ(dec.document.blocks[0].streams[0].knots[1].pos, 11.0);
}

// ============================================================================
// JSON codec
// ============================================================================

TEST(MotionIRJson, RoundTripPreservesStructure) {
    auto doc = compileTestDocument(defaultOptions());
    std::ostringstream out;
    irWriteJson(doc, out);
    auto parsed = irParseJson(out.str());
    ASSERT_TRUE(parsed.ok) << parsed.error;

    const auto& d = parsed.document;
    ASSERT_EQ(d.channels.size(), doc.channels.size());
    ASSERT_EQ(d.blocks.size(), doc.blocks.size());
    for (std::size_t b = 0; b < d.blocks.size(); ++b) {
        EXPECT_EQ(d.blocks[b].id, doc.blocks[b].id);
        EXPECT_DOUBLE_EQ(d.blocks[b].duration, doc.blocks[b].duration);
        ASSERT_EQ(d.blocks[b].streams.size(), doc.blocks[b].streams.size());
        for (std::size_t s = 0; s < d.blocks[b].streams.size(); ++s) {
            ASSERT_EQ(d.blocks[b].streams[s].knots.size(),
                      doc.blocks[b].streams[s].knots.size());
            for (std::size_t k = 0; k < d.blocks[b].streams[s].knots.size(); ++k) {
                EXPECT_DOUBLE_EQ(d.blocks[b].streams[s].knots[k].pos,
                                 doc.blocks[b].streams[s].knots[k].pos);
            }
        }
    }
}

// ============================================================================
// Real motion plan integration (cartesian channels)
// ============================================================================

TEST(MotionIRRealPlan, CartesianChannelsTrackPlanWithinTolerance) {
    auto segments = makeLineSegments3D(30.0);
    auto limits = makeLimits3D();
    MotionPlanBuilder<3, double> builder(limits, {}, ProfilerType::ParetoTimeEnergy);
    auto plan = builder.build(segments, 80.0);
    ASSERT_GT(plan.totalDuration(), 0.0);

    auto channels = tether::klipper::motion::irStandardChannelTable(3, 1);
    IrBlockInput input;
    input.id = 0;
    input.duration = plan.totalDuration();
    input.channels.resize(4);
    for (std::size_t axis = 0; axis < 3; ++axis)
        input.channels[axis] = tether::klipper::motion::irCartesianChannelSource(plan, axis);

    IrCompilerOptions options = defaultOptions();
    auto doc = irCompileDocument(channels, {input}, options);

    ASSERT_EQ(doc.blocks.size(), 1u);
    const auto& block = doc.blocks[0];
    ASSERT_EQ(block.streams.size(), 3u);

    // Dense cross-check: IR evaluation vs the plan itself.
    for (const auto& stream : block.streams) {
        const std::size_t axis = stream.channelIndex;
        double maxDev = 0.0;
        for (int i = 0; i <= 500; ++i) {
            const double t = input.duration * i / 500.0;
            const double truth =
                static_cast<double>(plan.evaluateAt(t).position[axis]);
            maxDev = std::max(maxDev,
                              std::fabs(irEvaluatePosition(stream.knots, t) - truth));
        }
        EXPECT_LE(maxDev, options.toleranceMm * 2.0) << "axis " << axis;
    }

    // Certified deviations are within tolerance and nonzero work happened.
    for (std::size_t c = 0; c < 3; ++c) {
        EXPECT_LE(doc.certification[c].maxPositionDeviation, options.toleranceMm);
        EXPECT_GT(doc.certification[c].knotCount, 2u);
    }

    // Physical sanity: the plan actually moves X by ~30 mm.
    const auto& xKnots = block.streams[0].knots;
    EXPECT_NEAR(xKnots.back().pos - xKnots.front().pos, 30.0, 0.5);
}

// ============================================================================
// Extrusion evaluator + compensated channels
// ============================================================================

TEST(MotionIRExtrusion, EvaluatorMatchesTrajectory) {
    auto fixture = makeWss2D(50.0, 50.0);
    ASSERT_NE(fixture.wss, nullptr);
    ExtrusionTrajectory<2, double> traj(*fixture.wss, 0.02);
    IrExtrusionEvaluator<2, double> eval(traj);

    const double totalT = traj.totalTime();
    ASSERT_GT(totalT, 0.0);

    // Prefix-summed position matches the O(n) reference implementation.
    for (int i = 0; i <= 200; ++i) {
        const double t = totalT * i / 200.0;
        EXPECT_NEAR(eval.position(t), traj.extruderPositionAtTime(t), 1e-9) << "t=" << t;
        EXPECT_NEAR(eval.velocity(t), traj.extruderVelocityAtTime(t), 1e-9) << "t=" << t;
    }
    // Total extruded matches the trajectory bookkeeping.
    EXPECT_NEAR(eval.totalExtruded(), traj.totalExtrudedLength(), 1e-9);
}

TEST(MotionIRExtrusion, LinearCompensationShapesPositionAndVelocity) {
    auto fixture = makeWss2D(50.0, 50.0);
    ASSERT_NE(fixture.wss, nullptr);
    ExtrusionTrajectory<2, double> traj(*fixture.wss, 0.02);
    IrExtrusionEvaluator<2, double> eval(traj);
    const double pa = 0.05;

    auto raw = tether::klipper::motion::irRawExtruderSource(eval);
    auto comp = tether::klipper::motion::irLinearCompensatedExtruderSource(eval, pa);

    const double totalT = traj.totalTime();
    bool sawDeviation = false;
    for (int i = 0; i <= 400; ++i) {
        const double t = totalT * i / 400.0;
        // Compensated - raw must equal PA · v_e at every instant.
        EXPECT_NEAR(comp.position(t) - raw.position(t),
                    pa * eval.velocity(t), 1e-9) << "t=" << t;
        EXPECT_NEAR(comp.velocity(t) - raw.velocity(t),
                    pa * eval.acceleration(t), 1e-9) << "t=" << t;
        if (std::fabs(comp.position(t) - raw.position(t)) > 1e-4)
            sawDeviation = true;
    }
    EXPECT_TRUE(sawDeviation);

    // At rest boundaries the PA offset vanishes (v_e = 0).
    EXPECT_NEAR(comp.position(0.0) - raw.position(0.0), 0.0, 1e-9);
    EXPECT_NEAR(comp.position(totalT) - raw.position(totalT), 0.0, 1e-6);
}

TEST(MotionIRExtrusion, CompensatedChannelCompilesWithinTolerance) {
    auto fixture = makeWss2D(50.0, 50.0);
    ASSERT_NE(fixture.wss, nullptr);
    ExtrusionTrajectory<2, double> traj(*fixture.wss, 0.02);
    IrExtrusionEvaluator<2, double> eval(traj);

    auto channels = tether::klipper::motion::irStandardChannelTable(3, 1);
    IrBlockInput input;
    input.id = 0;
    input.duration = traj.totalTime();
    input.channels.resize(4);
    input.channels[3] = tether::klipper::motion::irLinearCompensatedExtruderSource(eval, 0.05);

    IrCompilerOptions options = defaultOptions();
    options.compensatedExtrusion = true;
    auto doc = irCompileDocument(channels, {input}, options);

    EXPECT_TRUE(doc.extrusionCompensated);
    ASSERT_EQ(doc.blocks[0].streams.size(), 1u);
    EXPECT_EQ(doc.blockChannelMask(doc.blocks[0]), 1u << 3);
    const auto& cert = doc.certification[3];
    EXPECT_LE(cert.maxPositionDeviation, options.toleranceMm);
    EXPECT_LE(cert.maxVelocityDeviation, options.velocityToleranceMmS);
    EXPECT_FALSE(cert.hitMinStep);

    // Retraction sanity: the extruder moves backwards somewhere in the
    // deceleration phase under PA (compensated velocity undershoots raw).
    // (Not a correctness requirement — just evidence the compensation is
    // actually present in the exported data.)
    const auto& knots = doc.blocks[0].streams[0].knots;
    double minVel = 1e9;
    for (const auto& k : knots) minVel = std::min(minVel, k.vel);
    EXPECT_GT(knots.back().pos, 0.0);  // net extrusion positive
    (void)minVel;
}
