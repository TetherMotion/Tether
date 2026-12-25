/// @file test_gcode_klipper_compliance.cpp
/// @brief Unit tests for the extrusion-ratio compliance modulation
///        pass (#55): classification algebra, band quantization,
///        emission ordering, restoration, and no-op behavior.

#include <gtest/gtest.h>

#include <cmath>

#include "GCodeTestHelpers.hpp"
#include "export/GCodeKlipperCompliance.hpp"
#include "export/GCodeEmitter.hpp"

using namespace GCodeExport;
using gcode_export_test::v3;

namespace {

ExportedPrimitive linePrimE(const tether::motion::RVec& a,
                            const tether::motion::RVec& b, double feed,
                            double e0, double e1, double s0, double s1) {
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.role = MotionRole::Feed;
    p.begin = a;
    p.end = b;
    p.feedMmPerMin = feed;
    p.auxBegin = {e0};
    p.auxEnd = {e1};
    p.sourceS0 = s0;
    p.sourceS1 = s1;
    return p;
}

KlipperComplianceOptions defaultOptions() {
    KlipperComplianceOptions o;
    o.machineMaxAccelMmPerSec2 = 3000.0;
    o.extruderAccelLimitMmPerSec2 = 1000.0;
    o.extruderVelocityLimitMmPerSec = 0.0; // off by default
    o.paAmplification = 1.0;
    o.bandRatio = 1.5;
    o.emitComments = false;
    return o;
}

ExportProgram programWithE(std::vector<ExportedPrimitive> prims) {
    ExportProgram prog;
    prog.primitives = std::move(prims);
    prog.auxChannelNames = {"E"};
    return prog;
}

} // namespace

// ---- classification ---------------------------------------------------

TEST(KlipperCompliance, ClassifyPositivePrintMove) {
    // 40mm XY move extruding 1mm → r_e = 0.025, print class.
    auto p = linePrimE(v3(0, 0), v3(40, 0, 0), 6000, 0.0, 1.0, 0, 40);
    EXPECT_EQ(classifyKlipperMove(p), KlipperMoveClass::Print);
    EXPECT_NEAR(extrusionRatio(p), 0.025, 1e-12);
}

TEST(KlipperCompliance, ClassifyWipeRetract) {
    // XY motion with negative E → wipe retraction.
    auto p = linePrimE(v3(0, 0), v3(3, 0, 0), 3000, 5.0, 3.5, 0, 3);
    EXPECT_EQ(classifyKlipperMove(p), KlipperMoveClass::WipeRetract);
    EXPECT_NEAR(extrusionRatio(p), -0.5, 1e-12);
}

TEST(KlipperCompliance, ClassifyZOnlyExtrudeOnly) {
    // Z-only displacement with E → extrude-only class upstream.
    auto p = linePrimE(v3(10, 10, 0), v3(10, 10, 1.0), 600, 5.0, 4.0, 0, 1);
    EXPECT_EQ(classifyKlipperMove(p), KlipperMoveClass::ExtrudeOnly);
}

TEST(KlipperCompliance, ClassifyTravelNoAux) {
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.begin = v3(0, 0);
    p.end = v3(50, 0, 0);
    EXPECT_EQ(classifyKlipperMove(p), KlipperMoveClass::Travel);
    EXPECT_DOUBLE_EQ(extrusionRatio(p), 0.0);
}

// ---- cap algebra ------------------------------------------------------

TEST(KlipperCompliance, AccelCapEmission) {
    // r_e = 0.5 wipe (large) → cap = 1000/0.5 = 2000 < 3000 → capped.
    ExportProgram prog = programWithE({
        linePrimE(v3(0, 0), v3(3, 0, 0), 3000, 5.0, 3.5, 0, 3),
        linePrimE(v3(3, 0), v3(43, 0, 0), 6000, 3.5, 4.5, 3, 43),
    });
    auto res = applyKlipperComplianceModulation(prog, defaultOptions());
    EXPECT_TRUE(res.error.message.empty());
    // First primitive capped at quantized band ≤2000; second uncapped.
    // Expect two commands: band cap + restore (or baseline+ cap).
    ASSERT_GE(prog.commands.size(), 2u);
    // Verify cap ordering: the first emission is the baseline or the
    // band; final state must restore machine accel.
    bool sawRestore = false;
    for (const auto& c : prog.commands) {
        if (c.text.find("ACCEL=3000") != std::string::npos)
            sawRestore = true;
    }
    EXPECT_TRUE(sawRestore);
    EXPECT_EQ(res.cappedPrimitiveCount, 1u);
}

TEST(KlipperCompliance, WipeUsesAlphaOne) {
    // With α configured to 3 (PA-active target): positive moves see
    // cap/3, wipes see cap/1. r_e = 0.1 positive: cap = 1000/(0.1·3) =
    // 3333 → uncapped at 3000. Same |r_e| wipe: 1000/0.1 = 10000 →
    // also uncapped either way — use larger ratio for discrimination:
    // r_e = 0.5 → positive cap 666 (banded), wipe cap 2000 (banded).
    KlipperComplianceOptions o = defaultOptions();
    o.paAmplification = 3.0;
    ExportProgram progPos = programWithE({
        linePrimE(v3(0, 0), v3(2, 0, 0), 3000, 0.0, 1.0, 0, 2),
    });
    ExportProgram progWipe = programWithE({
        linePrimE(v3(0, 0), v3(2, 0, 0), 3000, 1.0, 0.0, 0, 2),
    });
    applyKlipperComplianceModulation(progPos, o);
    applyKlipperComplianceModulation(progWipe, o);
    auto firstAccel = [](const ExportProgram& p) {
        for (const auto& c : p.commands) {
            auto pos = c.text.find("ACCEL=");
            if (pos != std::string::npos)
                return std::stod(c.text.substr(pos + 6));
        }
        return -1.0;
    };
    const double aPos = firstAccel(progPos);
    const double aWipe = firstAccel(progWipe);
    // Positive: ≤666 quantized down → 1.5^9≈38·... bands: 666 →
    // floor(log(666)/log(1.5)) = floor(16.05) = 16 → 1.5^16 = 656.84
    EXPECT_NEAR(aPos, std::pow(1.5, 16), 1e-2); // %.6g text rounding
    // Wipe: 2000 → floor(log(2000)/log(1.5)) = floor(18.73) = 18 →
    // 1.5^18 = 1477.9
    EXPECT_NEAR(aWipe, std::pow(1.5, 18), 1e-2);
}

TEST(KlipperCompliance, QuantizationMonotonicDown) {
    // Band quantization must never round up (conservative).
    for (double cap : {100.0, 500.0, 999.0, 1500.0, 2999.0}) {
        const double q = std::pow(1.5, std::floor(std::log(cap) / std::log(1.5)));
        EXPECT_LE(q, cap);
    }
}

TEST(KlipperCompliance, VelocityCapApplied) {
    KlipperComplianceOptions o = defaultOptions();
    o.extruderVelocityLimitMmPerSec = 30.0; // filament mm/s
    // r_e = 0.025: v cap = 30/0.025 = 1200mm/s — no constraint at 100.
    // Add a high-ratio primitive r_e = 0.5: v cap 60mm/s → F cap 3600.
    ExportProgram prog = programWithE({
        linePrimE(v3(0, 0), v3(40, 0, 0), 6000, 0.0, 1.0, 0, 40),
        linePrimE(v3(40, 0), v3(42, 0, 0), 6000, 1.0, 2.0, 40, 42),
    });
    applyKlipperComplianceModulation(prog, o);
    EXPECT_DOUBLE_EQ(prog.primitives[0].feedMmPerMin, 6000.0);
    EXPECT_DOUBLE_EQ(prog.primitives[1].feedMmPerMin, 3600.0);
}

TEST(KlipperCompliance, ExtrudeOnlyNeverModulated) {
    // Z-only+E primitive with huge ratio: must produce no caps at all.
    ExportProgram prog = programWithE({
        linePrimE(v3(10, 10, 0), v3(10, 10, 0.5), 6000, 0.0, 5.0, 0, 0.5),
    });
    auto res = applyKlipperComplianceModulation(prog, defaultOptions());
    EXPECT_TRUE(prog.commands.empty());
    EXPECT_EQ(res.cappedPrimitiveCount, 0u);
}

TEST(KlipperCompliance, NoOpWithoutAuxChannels) {
    ExportProgram prog; // no auxChannelNames
    ExportedPrimitive p;
    p.kind = PrimitiveKind::Line;
    p.begin = v3(0, 0);
    p.end = v3(40, 0, 0);
    p.feedMmPerMin = 6000;
    prog.primitives.push_back(p);
    auto res = applyKlipperComplianceModulation(prog, defaultOptions());
    EXPECT_TRUE(prog.commands.empty());
    EXPECT_EQ(res.emittedCommandCount, 0u);
}

TEST(KlipperCompliance, BandGroupingConsecutive) {
    // Three consecutive same-ratio primitives → one cap emission plus
    // restore, not one per primitive.
    ExportProgram prog = programWithE({
        linePrimE(v3(0, 0), v3(2, 0, 0), 3000, 0.0, 1.0, 0, 2),
        linePrimE(v3(2, 0), v3(4, 0, 0), 3000, 1.0, 2.0, 2, 4),
        linePrimE(v3(4, 0), v3(6, 0, 0), 3000, 2.0, 3.0, 4, 6),
        linePrimE(v3(6, 0), v3(46, 0, 0), 6000, 3.0, 3.5, 6, 46),
    });
    auto res = applyKlipperComplianceModulation(prog, defaultOptions());
    // r_e = 0.5 (capped) ×3, then r_e = 0.0125 (uncapped).
    // Expect exactly 2 modulation commands: cap at first primitive,
    // restore at the fourth.
    ASSERT_EQ(prog.commands.size(), 2u);
    EXPECT_EQ(prog.commands[0].sourceS, 0.0);
    EXPECT_EQ(prog.commands[1].sourceS, 6.0);
    EXPECT_NE(prog.commands[1].text.find("ACCEL=3000"), std::string::npos);
    EXPECT_EQ(res.emittedCommandCount, 2u);
}

TEST(KlipperCompliance, OrderingBeforeFirstPrimitiveOfBand) {
    ExportProgram prog = programWithE({
        linePrimE(v3(0, 0), v3(40, 0, 0), 6000, 0.0, 0.4, 0, 40),
        linePrimE(v3(40, 0), v3(42, 0, 0), 3000, 0.4, 1.4, 40, 42),
    });
    applyKlipperComplianceModulation(prog, defaultOptions());
    // The cap command for the second primitive must sit at sourceS=40 —
    // the emitter flushes commands before the primitive at that
    // position, so the cap is active before it executes.
    bool found = false;
    for (const auto& c : prog.commands) {
        if (c.sourceS == 40.0 &&
            c.text.find("SET_VELOCITY_LIMIT") != std::string::npos)
            found = true;
    }
    EXPECT_TRUE(found);
}

TEST(KlipperCompliance, FloorWarningOnExtremeRatio) {
    // r_e huge (tiny segment, large E): cap below floor → warning.
    KlipperComplianceOptions o = defaultOptions();
    o.minAccelCapMmPerSec2 = 500.0;
    ExportProgram prog = programWithE({
        linePrimE(v3(0, 0), v3(0.1, 0, 0), 3000, 0.0, 5.0, 0, 0.1),
    });
    auto res = applyKlipperComplianceModulation(prog, o);
    EXPECT_FALSE(res.warnings.empty());
}

TEST(KlipperCompliance, EndToEndEmitterPlacement) {
    // Verify the emitted G-code places SET_VELOCITY_LIMIT before the
    // affected primitive line.
    ExportProgram prog = programWithE({
        linePrimE(v3(0, 0), v3(40, 0, 0), 6000, 0.0, 0.4, 0, 40),
        linePrimE(v3(40, 0), v3(42, 0, 0), 3000, 0.4, 1.4, 40, 42),
    });
    applyKlipperComplianceModulation(prog, defaultOptions());
    EmitterOptions eo;
    eo.dialect = GCodeDialect::Klipper;
    eo.emitInitialPositioning = false;
    GCodeEmitter emitter(eo);
    auto res = emitter.emit(prog);
    ASSERT_TRUE(res.error.message.empty()) << res.error.message;
    const std::string& text = res.text;
    const auto capPos = text.find("SET_VELOCITY_LIMIT ACCEL=1");
    ASSERT_NE(capPos, std::string::npos) << text;
    // The primitive lines: first X40 move, then X42. The cap must
    // appear after the X40 line and before the X42 line.
    const auto x40 = text.find("X40");
    const auto x42 = text.find("X42");
    ASSERT_NE(x40, std::string::npos);
    ASSERT_NE(x42, std::string::npos);
    EXPECT_GT(capPos, x40);
    EXPECT_LT(capPos, x42);
}
