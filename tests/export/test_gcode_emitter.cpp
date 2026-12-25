/// @file test_gcode_emitter.cpp
/// @brief G-code emitter tests.

#include "GCodeTestHelpers.hpp"

#include "export/GCodeEmitter.hpp"
#include "export/GCodePrimitive.hpp"

#include "tether/gcode/PlanningSegmentBuilder.hpp"

#include <gtest/gtest.h>

#include <cctype>
#include <cmath>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using namespace GCodeExport;
using gcode_export_test::v3;

namespace {

ExportedPrimitive linePrim(const tether::motion::RVec& a,
                           const tether::motion::RVec& b, double feed,
                           MotionRole role = MotionRole::Feed,
                           double s0 = 0.0, double s1 = 10.0) {
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.role = role;
    p.begin = a;
    p.end = b;
    p.feedMmPerMin = feed;
    p.sourceS0 = s0;
    p.sourceS1 = s1;
    return p;
}

ExportedPrimitive arcPrim(ExportArcPlane plane, const tether::motion::RVec& begin,
                          const tether::motion::RVec& end,
                          const tether::motion::RVec& center, double radius,
                          double sweep, double feed, double s0, double s1) {
    ExportedPrimitive p;
    p.kind = sweep > 0.0 ? PrimitiveKind::ArcCCW : PrimitiveKind::ArcCW;
    p.role = MotionRole::Feed;
    p.begin = begin;
    p.end = end;
    p.plane = plane;
    p.center = center;
    p.radiusMm = radius;
    p.sweepRad = sweep;
    p.feedMmPerMin = feed;
    p.sourceS0 = s0;
    p.sourceS1 = s1;
    return p;
}

EmitterOptions quietOptions() {
    EmitterOptions options;
    options.emitInitialPositioning = false;
    return options;
}

ExportProgram twoLineProgram() {
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(0, 0, 0), v3(10, 0, 0), 6000.0, MotionRole::Feed, 0.0, 10.0));
    program.primitives.push_back(
        linePrim(v3(10, 0, 0), v3(10, 10, 0), 6000.0, MotionRole::Feed, 10.0,
                 20.0));
    return program;
}

} // namespace

TEST(GCodeEmitterTest, LineUsesG1AndAbsoluteCoordinates) {
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(0, 0, 0), v3(1, 2, 3), 6000.0, MotionRole::Feed, 0.0, 5.0));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_NE(result.text.find("G1 X1 Y2 Z3"), std::string::npos);
    EXPECT_NE(result.text.find("G90"), std::string::npos);
    EXPECT_NE(result.text.find("G21"), std::string::npos);
}

TEST(GCodeEmitterTest, RapidUsesG0) {
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(0, 0, 0), v3(5, 0, 0), 6000.0, MotionRole::Rapid, 0.0, 5.0));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_NE(result.text.find("G0 X5"), std::string::npos);
}

TEST(GCodeEmitterTest, ArcUsesCorrectIJKOffsets) {
    ExportProgram program;
    program.primitives.push_back(
        arcPrim(ExportArcPlane::XY, v3(10, 0, 0), v3(0, 10, 0), v3(0, 0, 0),
                10.0, std::numbers::pi / 2.0, 6000.0, 0.0, 15.707963));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_NE(result.text.find("I-10"), std::string::npos);
    EXPECT_NE(result.text.find("J0"), std::string::npos);
}

TEST(GCodeEmitterTest, XZOrientationConversionMatchesKlipperConvention) {
    EXPECT_EQ(arcOrientationConversion(GCodeDialect::Klipper,
                                       ExportArcPlane::XZ),
              -1);
    EXPECT_EQ(arcOrientationConversion(GCodeDialect::Klipper,
                                       ExportArcPlane::XY),
              1);
    EXPECT_EQ(arcOrientationConversion(GCodeDialect::Klipper,
                                       ExportArcPlane::YZ),
              1);
}

TEST(GCodeEmitterTest, XZOrientationRoundTripMatchesTetherConvention) {
    EXPECT_EQ(arcOrientationConversion(GCodeDialect::RS274Tether,
                                       ExportArcPlane::XZ),
              1);
}

TEST(GCodeEmitterTest, KlipperXZRoundTripUsesDialectNormalization) {
    ExportProgram program;
    program.primitives.push_back(
        arcPrim(ExportArcPlane::XZ, v3(0, 0, 10), v3(10, 0, 0), v3(0, 0, 0),
                10.0, std::numbers::pi / 2.0, 6000.0, 0.0, 15.707963));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_NE(result.text.find("G18"), std::string::npos);
    // Canonical CCW in (Z,X) becomes CW in Klipper's (X,Z) order.
    EXPECT_NE(result.text.find("G2"), std::string::npos);
}

TEST(GCodeEmitterTest, PlaneChangesAreEmitted) {
    ExportProgram program;
    program.primitives.push_back(
        arcPrim(ExportArcPlane::XY, v3(10, 0, 0), v3(0, 10, 0), v3(0, 0, 0),
                10.0, std::numbers::pi / 2.0, 6000.0, 0.0, 15.707963));
    // YZ arc starting exactly where the XY arc ended: (0,10,0).
    program.primitives.push_back(
        arcPrim(ExportArcPlane::YZ, v3(0, 10, 0), v3(0, 0, 10), v3(0, 0, 0),
                10.0, std::numbers::pi / 2.0, 6000.0, 15.707963, 31.415926));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_NE(result.text.find("G17"), std::string::npos);
    EXPECT_NE(result.text.find("G19"), std::string::npos);
}

TEST(GCodeEmitterTest, ModalWordsAreOmittedSafely) {
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(twoLineProgram());
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    // Second line only changes Y (X/Z/F unchanged).
    const auto pos = result.text.find("G1 Y10");
    ASSERT_NE(pos, std::string::npos);
    const auto secondLineStart = result.text.find('\n', pos);
    const auto secondLineEnd = result.text.find('\n', secondLineStart + 1);
    const std::string second =
        result.text.substr(secondLineStart + 1, secondLineEnd - secondLineStart);
    EXPECT_EQ(second.find("X"), std::string::npos);
    EXPECT_EQ(second.find("F"), std::string::npos);
}

TEST(GCodeEmitterTest, RepeatedLineMotionWordOmittedOnlyForRS274) {
    // Klipper dispatches one command per line and rejects bare
    // coordinate lines, so the motion word must always be emitted.
    {
        GCodeEmitter emitter(quietOptions());
        const auto result = emitter.emit(twoLineProgram());
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        EXPECT_NE(result.text.find("\nG1 Y10"), std::string::npos);
    }
    // RS274 keeps the modal motion mode: a repeated G1 may be omitted,
    // but the first block and any mode change must still state it.
    {
        EmitterOptions options = quietOptions();
        options.dialect = GCodeDialect::RS274Tether;
        GCodeEmitter emitter(options);
        const auto result = emitter.emit(twoLineProgram());
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        EXPECT_NE(result.text.find("\nG1 X10"), std::string::npos);
        EXPECT_NE(result.text.find("\nY10"), std::string::npos);
        EXPECT_EQ(result.text.find("\nG1 Y10"), std::string::npos);
    }
    // A rapid after a feed move changes the modal mode and must emit.
    {
        ExportProgram program;
        program.primitives.push_back(linePrim(
            v3(0, 0, 0), v3(10, 0, 0), 6000.0, MotionRole::Feed, 0.0, 10.0));
        program.primitives.push_back(linePrim(
            v3(10, 0, 0), v3(20, 0, 0), 6000.0, MotionRole::Rapid, 10.0, 20.0));
        program.primitives.push_back(linePrim(
            v3(20, 0, 0), v3(20, 10, 0), 6000.0, MotionRole::Rapid, 20.0, 30.0));
        EmitterOptions options = quietOptions();
        options.dialect = GCodeDialect::RS274Tether;
        GCodeEmitter emitter(options);
        const auto result = emitter.emit(program);
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        EXPECT_NE(result.text.find("\nG0 X20"), std::string::npos);
        // Third block repeats G0 -> motion word omitted.
        EXPECT_NE(result.text.find("\nY10"), std::string::npos);
        EXPECT_EQ(result.text.find("\nG0 Y10"), std::string::npos);
    }
    // With minimization disabled the motion word is never omitted.
    {
        EmitterOptions options = quietOptions();
        options.dialect = GCodeDialect::RS274Tether;
        options.minimizeModalWords = false;
        GCodeEmitter emitter(options);
        const auto result = emitter.emit(twoLineProgram());
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        // Every word is repeated and the motion word is never omitted.
        EXPECT_NE(result.text.find("\nG1 X10 Y10 Z0 F6000"), std::string::npos);
    }
}

TEST(GCodeEmitterTest, EmitsAbsoluteOrRelativeE) {
    ExportProgram program;
    auto p = linePrim(v3(0, 0, 0), v3(10, 0, 0), 6000.0);
    p.auxBegin = {0.0};
    p.auxEnd = {0.5};
    program.primitives.push_back(p);
    program.auxChannelNames = {"E"};

    {
        EmitterOptions options = quietOptions();
        GCodeEmitter emitter(options);
        const auto result = emitter.emit(program);
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        EXPECT_NE(result.text.find("M83"), std::string::npos);
        EXPECT_NE(result.text.find("E0.5"), std::string::npos);
    }
    {
        EmitterOptions options = quietOptions();
        options.absoluteExtrusion = true;
        GCodeEmitter emitter(options);
        const auto result = emitter.emit(program);
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        EXPECT_NE(result.text.find("M82"), std::string::npos);
        EXPECT_NE(result.text.find("G92 E0"), std::string::npos);
        EXPECT_NE(result.text.find("E0.5"), std::string::npos);
    }
}

TEST(GCodeEmitterTest, RelativeENonzeroDeltaIsNeverModallyOmitted) {
    ExportProgram program;
    for (int i = 0; i < 2; ++i) {
        auto p = linePrim(v3(static_cast<double>(i), 0, 0),
                          v3(static_cast<double>(i + 1), 0, 0), 6000.0,
                          MotionRole::Feed, i * 1.0, (i + 1) * 1.0);
        p.auxBegin = {static_cast<double>(i) * 0.5};
        p.auxEnd = {static_cast<double>(i + 1) * 0.5};
        program.primitives.push_back(p);
    }
    program.auxChannelNames = {"E"};
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    std::size_t count = 0;
    std::size_t pos = 0;
    while ((pos = result.text.find("E0.5", pos)) != std::string::npos) {
        ++count;
        pos += 4;
    }
    EXPECT_EQ(count, 2u);
}

TEST(GCodeEmitterTest, RejectsOversizedArcSweep) {
    ExportProgram program;
    program.primitives.push_back(
        arcPrim(ExportArcPlane::XY, v3(10, 0, 0), v3(0, 10, 0), v3(0, 0, 0),
                10.0, std::numbers::pi / 2.0, 6000.0, 0.0, 15.707963));
    EmitterOptions options = quietOptions();
    options.maxArcSweepRad = std::numbers::pi / 4.0;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::EmitterRejectedPrimitive);
}

TEST(GCodeEmitterTest, RejectsInconsistentArcEndpointAndSweep) {
    ExportProgram program;
    program.primitives.push_back(
        arcPrim(ExportArcPlane::XY, v3(10, 0, 0), v3(10, 0, 0), v3(0, 0, 0),
                10.0, std::numbers::pi / 2.0, 6000.0, 0.0, 15.707963));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::InvalidGeometry);
}

TEST(GCodeEmitterTest, RejectsRapidArcPrimitive) {
    ExportProgram program;
    auto arc = arcPrim(ExportArcPlane::XY, v3(10, 0, 0), v3(0, 10, 0),
                       v3(0, 0, 0), 10.0, std::numbers::pi / 2.0, 6000.0, 0.0,
                       15.707963);
    arc.role = MotionRole::Rapid;
    program.primitives.push_back(arc);
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::InvalidOptions);
}

TEST(GCodeEmitterTest, OutputParsesWithPlanningSegmentBuilder) {
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(twoLineProgram());
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    auto parsed = GCode::PlanningSegmentBuilder::fromText(result.text);
    EXPECT_GE(parsed.segments.size(), 2u);
}

TEST(GCodeEmitterTest, InitialPositioningMovePrecedesFirstPrimitive) {
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(1, 2, 3), v3(4, 5, 6), 6000.0, MotionRole::Feed, 0.0, 5.0));
    EmitterOptions options;
    options.emitInitialPositioning = true;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    const auto marker = result.text.find("; tether-export-setup-positioning");
    ASSERT_NE(marker, std::string::npos);
    const auto g0 = result.text.find("G0 X1 Y2 Z3", marker);
    ASSERT_NE(g0, std::string::npos);
    const auto motion = result.text.find("G1 X4", marker);
    EXPECT_LT(g0, motion);
}

TEST(GCodeEmitterTest, DwellOrderingPreserved) {
    ExportProgram program = twoLineProgram();
    ExportedDwell dwell;
    dwell.sourceS = 10.0;
    dwell.durationSeconds = 0.5;
    dwell.position = v3(10, 0, 0);
    dwell.inputOrder = 0;
    program.dwells.push_back(dwell);
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    const auto first = result.text.find("G1 X10");
    const auto dwellPos = result.text.find("G4 P500");
    const auto second = result.text.find("G1 Y10");
    ASSERT_NE(first, std::string::npos);
    ASSERT_NE(dwellPos, std::string::npos);
    ASSERT_NE(second, std::string::npos);
    EXPECT_LT(first, dwellPos);
    EXPECT_LT(dwellPos, second);
}

TEST(GCodeEmitterTest, AuxEventEmittedAsZeroXyzEMove) {
    ExportProgram program = twoLineProgram();
    program.auxChannelNames = {"E"};
    ExportedAuxEvent ev;
    ev.sourceS = 10.0;
    ev.position = v3(10, 0, 0);
    ev.auxDelta = {0.5};
    ev.feedMmPerMin = 600.0;
    ev.inputOrder = 0;
    program.auxEvents.push_back(ev);
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    // The event repeats its position so interpreters that require an XYZ
    // word still produce a (zero-length) motion segment for it.
    EXPECT_NE(result.text.find("G1 X10 Y0 Z0 E0.5 F600"), std::string::npos);
}

TEST(GCodeEmitterTest, AbsoluteERejectedWhenAuxEventsPresent) {
    ExportProgram program = twoLineProgram();
    program.auxChannelNames = {"E"};
    ExportedAuxEvent ev;
    ev.sourceS = 10.0;
    ev.position = v3(10, 0, 0);
    ev.auxDelta = {0.5};
    ev.feedMmPerMin = 600.0;
    ev.inputOrder = 0;
    program.auxEvents.push_back(ev);
    EmitterOptions options = quietOptions();
    options.absoluteExtrusion = true;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::NotImplemented);
}

TEST(GCodeEmitterTest, AuxEventsRemainEmittableWithoutContinuousProvider) {
    ExportProgram program = twoLineProgram();
    program.auxChannelNames = {"E"};
    ExportedAuxEvent ev;
    ev.sourceS = 10.0;
    ev.position = v3(10, 0, 0);
    ev.auxDelta = {0.25};
    ev.feedMmPerMin = 600.0;
    ev.inputOrder = 0;
    program.auxEvents.push_back(ev);
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_NE(result.text.find("E0.25"), std::string::npos);
}

TEST(GCodeEmitterTest, AuxEventFeedDoesNotDesynchronizeMotionFeed) {
    // Regression: an aux line's F word sets the machine feedrate, so the
    // modal tracker must adopt it. Otherwise a later block whose feed
    // equals the STALE pre-aux value gets F omitted and executes at the
    // auxiliary event's feedrate (e.g. a 3000 mm/min retraction).
    const auto programWithFeeds = [](double feed2) {
        ExportProgram program;
        program.auxChannelNames = {"E"};
        auto p1 = linePrim(v3(0, 0, 0), v3(10, 0, 0), 800.0,
                           MotionRole::Feed, 0.0, 10.0);
        p1.auxBegin = {0.0};
        p1.auxEnd = {0.5};
        program.primitives.push_back(p1);
        ExportedAuxEvent ev;
        ev.sourceS = 10.0;
        ev.position = v3(10, 0, 0);
        ev.auxDelta = {-0.8};
        ev.feedMmPerMin = 3000.0;
        ev.inputOrder = 0;
        program.auxEvents.push_back(ev);
        auto p2 = linePrim(v3(10, 0, 0), v3(30, 0, 0), feed2,
                           MotionRole::Feed, 10.0, 30.0);
        p2.auxBegin = {-0.3};
        p2.auxEnd = {0.7};
        program.primitives.push_back(p2);
        return program;
    };
    const auto secondMotionLine = [](const std::string& text) {
        const auto x30 = text.find("X30");
        EXPECT_NE(x30, std::string::npos);
        if (x30 == std::string::npos) return std::string();
        const auto eol = text.find('\n', x30);
        return text.substr(x30, eol == std::string::npos
                                       ? std::string::npos
                                       : eol - x30);
    };

    // Variant 1: block 2 feed equals the stale pre-aux feed (F800). The
    // machine is at F3000 after the aux line, so F800 must be re-emitted.
    {
        GCodeEmitter emitter(quietOptions());
        const auto result = emitter.emit(programWithFeeds(800.0));
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        const std::string line = secondMotionLine(result.text);
        ASSERT_FALSE(line.empty());
        EXPECT_NE(line.find("F800"), std::string::npos)
            << "aux event changed machine feedrate but F was modal-omitted";
    }
    // Variant 2: block 2 feed differs from both stale values (F900) —
    // must still be emitted.
    {
        GCodeEmitter emitter(quietOptions());
        const auto result = emitter.emit(programWithFeeds(900.0));
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        const std::string line = secondMotionLine(result.text);
        ASSERT_FALSE(line.empty());
        EXPECT_NE(line.find("F900"), std::string::npos);
    }
    // Variant 3: minimization disabled — every word emitted regardless.
    {
        EmitterOptions options = quietOptions();
        options.minimizeModalWords = false;
        GCodeEmitter emitter(options);
        const auto result = emitter.emit(programWithFeeds(800.0));
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        const std::string line = secondMotionLine(result.text);
        ASSERT_FALSE(line.empty());
        EXPECT_NE(line.find("F800"), std::string::npos);
    }
}

TEST(GCodeEmitterTest, Rs274RejectsAuxiliaryChannels) {
    ExportProgram program;
    auto p = linePrim(v3(0, 0, 0), v3(10, 0, 0), 6000.0);
    p.auxBegin = {0.0};
    p.auxEnd = {1.0};
    program.primitives.push_back(p);
    program.auxChannelNames = {"E"};
    EmitterOptions options = quietOptions();
    options.dialect = GCodeDialect::RS274Tether;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::NotImplemented);
}

TEST(GCodeEmitterTest, RejectsCoordinatePrecisionBelowNine) {
    ExportProgram program = twoLineProgram();
    EmitterOptions options = quietOptions();
    options.coordinatePrecision = 6;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::InvalidOptions);
}

TEST(GCodeEmitterTest, RejectsPositiveFeedThatRoundsToZero) {
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(0, 0, 0), v3(1, 0, 0), 1e-9, MotionRole::Feed, 0.0, 1.0));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::EmitterRejectedPrimitive);
}

TEST(GCodeEmitterTest, RejectsNonzeroEDeltaThatRoundsToZero) {
    ExportProgram program;
    auto p = linePrim(v3(0, 0, 0), v3(1, 0, 0), 6000.0);
    p.auxBegin = {0.0};
    p.auxEnd = {1e-9};
    program.primitives.push_back(p);
    program.auxChannelNames = {"E"};
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::EmitterRejectedPrimitive);
}

TEST(GCodeEmitterTest, RoundTripRemovesOnlyMarkedSetupPositioningMove) {
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(1, 2, 3), v3(4, 5, 6), 6000.0, MotionRole::Feed, 0.0, 5.0));
    EmitterOptions options;
    options.emitInitialPositioning = true;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    auto parsed = GCode::PlanningSegmentBuilder::fromText(result.text);
    // One setup rapid + one compressed motion.
    ASSERT_GE(parsed.segments.size(), 2u);
    EXPECT_TRUE(parsed.segments.front().isRapid);
    EXPECT_FALSE(parsed.segments.back().isRapid);
}

TEST(GCodeEmitterTest, XZArcCenterOffsetsAreNotSwapped) {
    // Asymmetric XZ arc in canonical (u,v)=(Z,X): begin (5,0,5),
    // center (5,0,10), end (0,0,10), radius 5, sweep +pi/2 (CCW in (Z,X)).
    // Verified: begin-center=(-5,0) angle pi, end-center=(0,-5) angle 3pi/2.
    // Correct emission: I = X offset = 5-5 = 0, K = Z offset = 10-5 = 5.
    // The swapped bug emitted I5 K0.
    ExportProgram program;
    program.primitives.push_back(
        arcPrim(ExportArcPlane::XZ, v3(5, 0, 5), v3(0, 0, 10), v3(5, 0, 10),
                5.0, std::numbers::pi / 2.0, 6000.0, 0.0, 7.8539816));
    EmitterOptions rs274;
    rs274.emitInitialPositioning = true;
    rs274.dialect = GCodeDialect::RS274Tether;
    EmitterOptions klipper;
    klipper.emitInitialPositioning = true;
    klipper.dialect = GCodeDialect::Klipper;
    const auto rs274Result = GCodeEmitter(rs274).emit(program);
    const auto klipperResult = GCodeEmitter(klipper).emit(program);
    ASSERT_EQ(rs274Result.error.code, ExportErrorCode::None);
    ASSERT_EQ(klipperResult.error.code, ExportErrorCode::None);
    for (const auto* text : {&rs274Result.text, &klipperResult.text}) {
        EXPECT_NE(text->find("I0"), std::string::npos);
        EXPECT_NE(text->find("K5"), std::string::npos);
        EXPECT_EQ(text->find("I5 K0"), std::string::npos);
        EXPECT_EQ(text->find("K0"), std::string::npos);
    }
    // The parsed-back center must be the true center, not a mirrored one.
    EXPECT_TRUE(gcode_export_test::emittedProgramParsesBackWithinTolerance(
        rs274Result.text, program, GCodeDialect::RS274Tether, 1e-6, &rs274));
    EXPECT_TRUE(gcode_export_test::emittedProgramParsesBackWithinTolerance(
        klipperResult.text, program, GCodeDialect::Klipper, 1e-6, &klipper));
}

TEST(GCodeEmitterTest, PlaneWordOnOwnLineBeforeArc) {
    ExportProgram program;
    program.primitives.push_back(
        arcPrim(ExportArcPlane::XY, v3(10, 0, 0), v3(0, 10, 0), v3(0, 0, 0),
                10.0, std::numbers::pi / 2.0, 6000.0, 0.0, 15.707963));
    program.primitives.push_back(
        arcPrim(ExportArcPlane::XZ, v3(0, 10, 0), v3(-5, 10, 5), v3(0, 10, 5),
                5.0, std::numbers::pi / 2.0, 6000.0, 15.707963, 23.5619));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    // The XZ arc must be preceded by a standalone G18 command line: Klipper
    // dispatches one command per line and would silently drop an inline
    // plane word.
    const auto g18 = result.text.find("\nG18\n");
    ASSERT_NE(g18, std::string::npos);
    const auto arcLine = result.text.find("G2 ", g18);
    ASSERT_NE(arcLine, std::string::npos);
    // No arc line may contain a plane word inline.
    std::istringstream lines(result.text);
    std::string line;
    while (std::getline(lines, line)) {
        if (!line.empty() && (line[0] == 'G') &&
            (line.rfind("G2 ", 0) == 0 || line.rfind("G3 ", 0) == 0)) {
            EXPECT_EQ(line.find("G17"), std::string::npos);
            EXPECT_EQ(line.find("G18"), std::string::npos);
            EXPECT_EQ(line.find("G19"), std::string::npos);
        }
    }
}

TEST(GCodeEmitterTest, AbsoluteEReturnToZeroIsEmitted) {
    // Cumulative absolute E: 0 -> 0.5 -> 0. The return to exactly 0 must
    // still emit E0 or the machine keeps a stale nonzero E position.
    ExportProgram program;
    auto p1 = linePrim(v3(0, 0, 0), v3(10, 0, 0), 6000.0, MotionRole::Feed,
                       0.0, 10.0);
    p1.auxBegin = {0.0};
    p1.auxEnd = {0.5};
    auto p2 = linePrim(v3(10, 0, 0), v3(20, 0, 0), 6000.0, MotionRole::Feed,
                       10.0, 20.0);
    p2.auxBegin = {0.5};
    p2.auxEnd = {0.0};
    program.primitives.push_back(p1);
    program.primitives.push_back(p2);
    program.auxChannelNames = {"E"};
    EmitterOptions options = quietOptions();
    options.absoluteExtrusion = true;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    // The last emitted line (second primitive) must carry a bare E0 word:
    // the return to exactly 0 is a real absolute-E change.
    const auto lastG1 = result.text.rfind("G1 ");
    ASSERT_NE(lastG1, std::string::npos);
    const auto eol = result.text.find('\n', lastG1);
    const std::string lastLine =
        result.text.substr(lastG1, eol - lastG1);
    EXPECT_NE(lastLine.find("E0"), std::string::npos);
    EXPECT_EQ(lastLine.find("E0."), std::string::npos);
    EXPECT_TRUE(gcode_export_test::emittedProgramParsesBackWithinTolerance(
        result.text, program, GCodeDialect::Klipper, 1e-6, &options));
}

TEST(GCodeEmitterTest, RejectsSourceCoverageGap) {
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(0, 0, 0), v3(10, 0, 0), 6000.0, MotionRole::Feed, 0.0, 10.0));
    // Gap: next primitive starts at sourceS 12, not 10.
    program.primitives.push_back(
        linePrim(v3(10, 0, 0), v3(10, 10, 0), 6000.0, MotionRole::Feed, 12.0,
                 22.0));
    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::InvalidGeometry);
}

TEST(GCodeEmitterTest, AllPlanesRoundTripWithDwellAndAuxEvent) {
    // Three asymmetric arcs, one per plane, chained endpoint-to-endpoint,
    // plus a dwell and an auxiliary event between them. Exercises the full
    // §13.9 round-trip: plane, center, radius, signed sweep, feed, dwell
    // duration, aux delta/feed/position, and ordering — in both dialects.
    ExportProgram program;
    program.auxChannelNames = {"E"};

    // XY arc: center (0,0,0) r=10, begin (10,0,0) -> end (0,10,0), +90 deg.
    auto xy = arcPrim(ExportArcPlane::XY, v3(10, 0, 0), v3(0, 10, 0),
                      v3(0, 0, 0), 10.0, std::numbers::pi / 2.0, 6000.0,
                      0.0, 15.707963);
    xy.auxBegin = {0.0};
    xy.auxEnd = {0.4};
    program.primitives.push_back(xy);

    // Dwell + aux event at the XY->XZ junction (0,10,0).
    ExportedDwell dwell;
    dwell.sourceS = 15.707963;
    dwell.durationSeconds = 0.25;
    dwell.position = v3(0, 10, 0);
    dwell.inputOrder = 0;
    program.dwells.push_back(dwell);
    ExportedAuxEvent ev;
    ev.sourceS = 15.707963;
    ev.position = v3(0, 10, 0);
    ev.auxDelta = {0.3};
    ev.feedMmPerMin = 300.0;
    ev.inputOrder = 1;
    program.auxEvents.push_back(ev);

    // XZ arc from (0,10,0): center (0,10,5) r=5 (center must share the
    // arc's constant-Y plane), canonical (Z,X) +90 deg -> end (-5,10,5)
    // (verified: begin angle pi, end angle 3pi/2).
    auto xz = arcPrim(ExportArcPlane::XZ, v3(0, 10, 0), v3(-5, 10, 5),
                      v3(0, 10, 5), 5.0, std::numbers::pi / 2.0, 5400.0,
                      15.707963, 23.561946);
    xz.auxBegin = {0.4};
    xz.auxEnd = {0.9};
    program.primitives.push_back(xz);

    // YZ arc from (-5,10,5): center (-5,5,5) r=5, canonical (u,v)=(Y,Z).
    // begin uv=(10,5) rel center=(5,0) angle 0; sweep -pi/2 -> end uv=(5,0)
    // rel=(0,-5) -> machine (-5,5,0). Verified consistent.
    auto yz = arcPrim(ExportArcPlane::YZ, v3(-5, 10, 5), v3(-5, 5, 0),
                      v3(-5, 5, 5), 5.0, -std::numbers::pi / 2.0, 4800.0,
                      23.561946, 31.415927);
    yz.auxBegin = {0.9};
    yz.auxEnd = {1.4};
    program.primitives.push_back(yz);

    // Klipper: full program with auxiliary channel.
    {
        EmitterOptions options;
        options.dialect = GCodeDialect::Klipper;
        options.emitInitialPositioning = true;
        const auto result = GCodeEmitter(options).emit(program);
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        EXPECT_TRUE(
            gcode_export_test::emittedProgramParsesBackWithinTolerance(
                result.text, program, GCodeDialect::Klipper, 1e-6, &options))
            << result.text;
    }

    // RS274Tether is geometry-only: same primitives and dwell, no aux.
    {
        ExportProgram geo = program;
        geo.auxChannelNames.clear();
        geo.auxEvents.clear();
        for (auto& p : geo.primitives) {
            p.auxBegin.clear();
            p.auxEnd.clear();
        }
        EmitterOptions options;
        options.dialect = GCodeDialect::RS274Tether;
        options.emitInitialPositioning = true;
        const auto result = GCodeEmitter(options).emit(geo);
        ASSERT_EQ(result.error.code, ExportErrorCode::None);
        EXPECT_TRUE(
            gcode_export_test::emittedProgramParsesBackWithinTolerance(
                result.text, geo, GCodeDialect::RS274Tether, 1e-6, &options))
            << result.text;
    }
}

TEST(GCodeEmitterTest, RoundTripHelperValidatesProgram) {
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(0, 0, 0), v3(10, 0, 0), 6000.0, MotionRole::Feed, 0.0, 10.0));
    program.primitives.push_back(
        linePrim(v3(10, 0, 0), v3(10, 10, 0), 6000.0, MotionRole::Feed, 10.0,
                 20.0));

    EmitterOptions options;
    options.emitInitialPositioning = true;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);
    EXPECT_TRUE(gcode_export_test::emittedProgramParsesBackWithinTolerance(
        result.text, program, GCodeDialect::Klipper, 1e-6));

    // A mismatched program must be rejected by the helper.
    ExportProgram other = program;
    other.primitives.back().end = v3(10, 99, 0);
    EXPECT_FALSE(gcode_export_test::emittedProgramParsesBackWithinTolerance(
        result.text, other, GCodeDialect::Klipper, 1e-6));
}

// ---------------------------------------------------------------------------
// Passthrough command emission
// ---------------------------------------------------------------------------

TEST(GCodeEmitterTest, CommandEmittedVerbatimBetweenBlocks) {
    ExportProgram program = twoLineProgram();
    ExportedCommand cmd;
    cmd.sourceS = 10.0;
    cmd.text = "M106 S255 ; fan on";
    cmd.inputOrder = 42;
    program.commands.push_back(cmd);

    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);

    const auto firstMove = result.text.find("G1 X10");
    const auto cmdPos = result.text.find("M106 S255 ; fan on\n");
    // Second block re-states all modal words after the command, so it
    // starts with G1 X10 — locate it by its Y word instead.
    const auto secondMove = result.text.find("Y10", cmdPos);
    ASSERT_NE(firstMove, std::string::npos);
    ASSERT_NE(cmdPos, std::string::npos);
    ASSERT_NE(secondMove, std::string::npos);
    EXPECT_LT(firstMove, cmdPos);
    EXPECT_LT(cmdPos, secondMove);
}

TEST(GCodeEmitterTest, CommandAtPathStartAndEnd) {
    ExportProgram program = twoLineProgram();
    ExportedCommand head;
    head.sourceS = 0.0;
    head.text = "; file header comment";
    head.inputOrder = 1;
    ExportedCommand tail;
    tail.sourceS = 20.0;
    tail.text = "M84";
    tail.inputOrder = 99;
    program.commands.push_back(head);
    program.commands.push_back(tail);

    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);

    const auto headerPos = result.text.find("; file header comment\n");
    const auto firstMove = result.text.find("G1 X10");
    const auto tailPos = result.text.find("M84\n");
    ASSERT_NE(headerPos, std::string::npos);
    ASSERT_NE(firstMove, std::string::npos);
    ASSERT_NE(tailPos, std::string::npos);
    EXPECT_LT(headerPos, firstMove);
    EXPECT_LT(firstMove, tailPos);
}

TEST(GCodeEmitterTest, CommandInvalidatesModalState) {
    // After a passthrough command the machine state is unknown (G28 may
    // have homed, SET_* may have moved axes): the next block must
    // re-state absolute XYZ, F and its motion mode even when nothing
    // "changed" from the emitter's point of view.
    ExportProgram program;
    program.primitives.push_back(
        linePrim(v3(0, 0, 0), v3(10, 0, 0), 6000.0, MotionRole::Feed, 0.0,
                 10.0));
    program.primitives.push_back(
        linePrim(v3(10, 0, 0), v3(10, 10, 0), 6000.0, MotionRole::Feed, 10.0,
                 20.0));
    ExportedCommand cmd;
    cmd.sourceS = 10.0;
    cmd.text = "G28";
    cmd.inputOrder = 7;
    program.commands.push_back(cmd);

    EmitterOptions options = quietOptions();
    options.minimizeModalWords = true;
    GCodeEmitter emitter(options);
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);

    const auto cmdPos = result.text.find("G28\n");
    ASSERT_NE(cmdPos, std::string::npos);
    const std::string after = result.text.substr(cmdPos + 4);
    // The block after G28 must carry explicit XYZ AND F words — modal
    // omission would execute at stale/wrong state.
    EXPECT_NE(after.find("X10"), std::string::npos) << after;
    EXPECT_NE(after.find("Y10"), std::string::npos) << after;
    EXPECT_NE(after.find("Z0"), std::string::npos) << after;
    EXPECT_NE(after.find("F6000"), std::string::npos) << after;
}

TEST(GCodeEmitterTest, CommandOrdersWithDwellAndAuxAtSameS) {
    // All three zero-length event kinds anchored at the same source
    // position must emit in inputOrder.
    ExportProgram program = twoLineProgram();
    program.auxChannelNames = {"E"};

    ExportedCommand cmd;
    cmd.sourceS = 10.0;
    cmd.text = "M106 S100";
    cmd.inputOrder = 1;

    ExportedDwell dwell;
    dwell.sourceS = 10.0;
    dwell.durationSeconds = 0.25;
    dwell.position = v3(10, 0, 0);
    dwell.inputOrder = 2;

    ExportedAuxEvent ev;
    ev.sourceS = 10.0;
    ev.position = v3(10, 0, 0);
    ev.auxDelta = {0.5};
    ev.feedMmPerMin = 600.0;
    ev.inputOrder = 3;

    program.commands.push_back(cmd);
    program.dwells.push_back(dwell);
    program.auxEvents.push_back(ev);

    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    ASSERT_EQ(result.error.code, ExportErrorCode::None);

    const auto cmdPos = result.text.find("M106 S100\n");
    const auto dwellPos = result.text.find("G4 P250\n");
    const auto auxPos = result.text.find("E0.5");
    ASSERT_NE(cmdPos, std::string::npos);
    ASSERT_NE(dwellPos, std::string::npos);
    ASSERT_NE(auxPos, std::string::npos);
    EXPECT_LT(cmdPos, dwellPos);
    EXPECT_LT(dwellPos, auxPos);
}

TEST(GCodeEmitterTest, RejectsCommandWithNewline) {
    ExportProgram program = twoLineProgram();
    ExportedCommand cmd;
    cmd.sourceS = 5.0;
    cmd.text = "M106 S255\nG91";
    cmd.inputOrder = 1;
    program.commands.push_back(cmd);

    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::MetadataMismatch);
}

TEST(GCodeEmitterTest, RejectsEmptyCommandText) {
    ExportProgram program = twoLineProgram();
    ExportedCommand cmd;
    cmd.sourceS = 5.0;
    cmd.text = "";
    cmd.inputOrder = 1;
    program.commands.push_back(cmd);

    GCodeEmitter emitter(quietOptions());
    const auto result = emitter.emit(program);
    EXPECT_EQ(result.error.code, ExportErrorCode::MetadataMismatch);
}
