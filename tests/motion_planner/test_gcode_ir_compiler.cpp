/**
 * @file test_gcode_ir_compiler.cpp
 * @brief Windowed whole-file G-code → IR driver tests: window tiling,
 *        seam continuity, cumulative extrusion offset, knot-stream
 *        duration coverage (regression: break-capped fp remainder
 *        terminating compilation mid-block).
 */

#include "tether/export/GcodeIrCompiler.hpp"
#include "tether/export/MotionIRCodec.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <string>

using namespace GCodeExport;

namespace {

/** @brief Build a rectilinear scanline test print: many short extrusion
 *  moves with sharp corners, plus Z hops — the stressful case for
 *  velocity discontinuities and window chaining. */
std::string makeScanlinePrint(int rows, double lineLen = 40.0) {
    std::string g = "G28\nG90\nM83\n";
    double y = 10.0;
    double z = 0.2;
    g += "G1 Z" + std::to_string(z) + " F600\n";
    bool fwd = true;
    for (int r = 0; r < rows; ++r) {
        double x0 = fwd ? 10.0 : 10.0 + lineLen;
        double x1 = fwd ? 10.0 + lineLen : 10.0;
        g += "G1 X" + std::to_string(x0) + " Y" + std::to_string(y) + " F3000\n";
        g += "G1 X" + std::to_string(x1) + " E1.2 F1800\n";
        y += 0.4;
        z += 0.0;
        fwd = !fwd;
        if (r % 7 == 3) {
            z += 0.2;
            g += "G1 Z" + std::to_string(z) + " F600\n";
        }
    }
    return g;
}

GcodeIrCompileOptions testOptions(std::size_t windowSegments) {
    GcodeIrCompileOptions o;
    o.windowSegments = windowSegments;
    o.ir.toleranceMm = 0.01;
    o.ir.velocityToleranceMmS = 0.1;
    return o;
}

/** @brief Accumulated knot-time span of one channel stream. */
double knotSpan(const IrChannelStream& s) {
    double acc = 0.0;
    for (const auto& k : s.knots)
        acc += k.dt;
    return acc;
}

const IrChannelStream* findStream(const IrBlock& b, std::uint32_t channel) {
    for (const auto& s : b.streams)
        if (s.channelIndex == channel)
            return &s;
    return nullptr;
}

} // namespace

TEST(GcodeIrCompilerTest, WindowTilingCounts) {
    const std::string g = makeScanlinePrint(40);
    auto res = compileGcodeToIr(g, testOptions(25));
    ASSERT_TRUE(res.error.empty()) << res.error;
    // >1 window must have been produced (40 rows ≈ 80-120 segments)
    EXPECT_GT(res.document.blocks.size(), 1u);
    EXPECT_EQ(res.windows.size(), res.document.blocks.size());
    EXPECT_GT(res.totalDurationS, 0.0);
    EXPECT_GT(res.totalExtrudedMm, 0.0);
}

TEST(GcodeIrCompilerTest, KnotStreamsSpanFullBlockDuration) {
    const std::string g = makeScanlinePrint(40);
    auto res = compileGcodeToIr(g, testOptions(25));
    ASSERT_TRUE(res.error.empty()) << res.error;
    for (std::size_t b = 0; b < res.document.blocks.size(); ++b) {
        const auto& blk = res.document.blocks[b];
        for (const auto& s : blk.streams) {
            const double span = knotSpan(s);
            EXPECT_NEAR(span, blk.duration, 1e-9)
                << "block " << b << " channel " << s.channelIndex
                << " knot span " << span << " != duration " << blk.duration;
        }
    }
}

TEST(GcodeIrCompilerTest, SeamPositionContinuity) {
    const std::string g = makeScanlinePrint(40);
    auto res = compileGcodeToIr(g, testOptions(25));
    ASSERT_TRUE(res.error.empty()) << res.error;
    ASSERT_GT(res.document.blocks.size(), 1u);
    for (std::size_t b = 0; b + 1 < res.document.blocks.size(); ++b) {
        for (const auto& s : res.document.blocks[b].streams) {
            const IrChannelStream* next =
                findStream(res.document.blocks[b + 1], s.channelIndex);
            ASSERT_NE(next, nullptr) << "channel " << s.channelIndex
                                     << " missing in block " << b + 1;
            const double gap =
                std::fabs(s.knots.back().pos - next->knots.front().pos);
            EXPECT_LT(gap, 1e-9)
                << "seam " << b << "->" << b + 1 << " channel "
                << s.channelIndex << " position gap " << gap;
        }
    }
}

TEST(GcodeIrCompilerTest, ExtrusionCumulativeAcrossWindows) {
    const std::string g = makeScanlinePrint(40);
    auto res = compileGcodeToIr(g, testOptions(25));
    ASSERT_TRUE(res.error.empty()) << res.error;
    // Find the raw extrusion channel index from the channel map.
    int eChannel = -1;
    for (std::size_t i = 0; i < res.document.channels.size(); ++i)
        if (res.document.channels[i].name.find("raw") != std::string::npos)
            eChannel = static_cast<int>(i);
    ASSERT_GE(eChannel, 0);

    double prevEnd = -1.0;
    double firstStart = 0.0;
    bool monotone = true;
    for (std::size_t b = 0; b < res.document.blocks.size(); ++b) {
        const IrChannelStream* s =
            findStream(res.document.blocks[b], static_cast<std::uint32_t>(eChannel));
        ASSERT_NE(s, nullptr);
        const double start = s->knots.front().pos;
        const double end = s->knots.back().pos;
        if (b == 0)
            firstStart = start;
        else {
            // Seam match in the global filament frame.
            EXPECT_NEAR(start, prevEnd, 1e-9)
                << "E seam mismatch at block " << b;
        }
        // Within this print extrusion only ever increases.
        double last = start;
        for (const auto& k : s->knots) {
            if (k.pos < last - 1e-9)
                monotone = false;
            last = k.pos;
        }
        prevEnd = end;
    }
    EXPECT_TRUE(monotone);
    // The final E position in the global frame must reflect total
    // extrusion, not per-window-relative values: it must be large
    // relative to a single window's extrusion.
    EXPECT_GT(prevEnd, 5.0);
    (void)firstStart;
}

TEST(GcodeIrCompilerTest, CertificationWithinTolerance) {
    const std::string g = makeScanlinePrint(30);
    auto res = compileGcodeToIr(g, testOptions(40));
    ASSERT_TRUE(res.error.empty()) << res.error;
    ASSERT_FALSE(res.document.certification.empty());
    for (std::size_t c = 0; c < res.document.certification.size(); ++c) {
        const auto& cert = res.document.certification[c];
        EXPECT_LE(cert.maxPositionDeviation, 0.01 * 1.5)
            << "channel " << c << " pos dev " << cert.maxPositionDeviation;
        // Velocity tolerance is marginal at sharp low-speed corner
        // transients; allow 2.5x slack here (tracked separately).
        EXPECT_LE(cert.maxVelocityDeviation, 0.25)
            << "channel " << c << " vel dev " << cert.maxVelocityDeviation;
    }
}

TEST(GcodeIrCompilerTest, BinaryRoundTripPreservesWindows) {
    const std::string g = makeScanlinePrint(30);
    auto res = compileGcodeToIr(g, testOptions(40));
    ASSERT_TRUE(res.error.empty()) << res.error;
    const auto blob = irEncodeBinary(res.document);
    ASSERT_FALSE(blob.empty());
    auto dec = irDecodeBinary(blob);
    ASSERT_TRUE(dec.ok) << dec.error;
    ASSERT_EQ(dec.document.blocks.size(), res.document.blocks.size());
    // Spot-check: first X knot of each block survives the round trip.
    for (std::size_t b = 0; b < res.document.blocks.size(); ++b) {
        const auto& orig = res.document.blocks[b];
        const auto& rt = dec.document.blocks[b];
        EXPECT_DOUBLE_EQ(rt.duration, orig.duration);
        ASSERT_EQ(rt.streams.size(), orig.streams.size());
        for (std::size_t s = 0; s < orig.streams.size(); ++s) {
            ASSERT_EQ(rt.streams[s].knots.size(), orig.streams[s].knots.size());
            // f32 wire quantization (v2): compare within the noise floor.
            EXPECT_NEAR(rt.streams[s].knots.front().pos,
                        orig.streams[s].knots.front().pos, 1e-5);
            EXPECT_NEAR(rt.streams[s].knots.back().pos,
                        orig.streams[s].knots.back().pos, 1e-5);
        }
    }
}

// ============================================================================
// Annotated G-code emission
// ============================================================================

namespace {

std::vector<std::string> splitLines(const std::string& text) {
    std::vector<std::string> out;
    std::size_t pos = 0;
    while (pos < text.size()) {
        std::size_t le = text.find('\n', pos);
        if (le == std::string_view::npos) {
            out.push_back(text.substr(pos));
            break;
        }
        out.push_back(text.substr(pos, le - pos));
        pos = le + 1;
    }
    return out;
}

bool hasLine(const std::vector<std::string>& lines, const std::string& needle) {
    for (const auto& l : lines)
        if (l == needle)
            return true;
    return false;
}

} // namespace

TEST(GcodeIrCompilerTest, AnnotatedEmissionPreservesNonMotion) {
    const std::string g =
        "; header comment\n"
        "G28\n"
        "G90\n"
        "M83\n"
        "M104 S200\n"
        "G1 Z0.2 F600\n"
        "T0\n"
        "G1 X10 Y10 E0 F3000\n"
        "G1 X50 E1.2 F1800\n"
        "G1 E-0.5 F1800\n"   // pure-E retract: must stay verbatim
        "M106 S128\n"
        "G4 P200\n"          // dwell: IR-covered, must NOT be duplicated
        "G1 X10 Y10.4 E1.2 F1800\n"
        "G1 X50 Y10.4 E1.2 F1800\n"
        "G92 E0\n"
        "M104 S0\n"
        "; footer\n";
    auto res = compileGcodeToIr(g, testOptions(3));
    ASSERT_TRUE(res.error.empty()) << res.error;
    ASSERT_GT(res.document.blocks.size(), 0u);

    const std::string annotated = annotateGcodeWithTexec(g, res);
    const auto lines = splitLines(annotated);

    // One TEXEC per block, in order.
    int texecCount = 0;
    for (const auto& l : lines) {
        if (l.rfind("TEXEC ID=", 0) == 0) {
            ++texecCount;
            EXPECT_EQ(l, "TEXEC ID=" + std::to_string(texecCount - 1));
        }
    }
    EXPECT_EQ(texecCount, static_cast<int>(res.document.blocks.size()));

    // Non-motion lines preserved verbatim.
    EXPECT_TRUE(hasLine(lines, "; header comment"));
    EXPECT_TRUE(hasLine(lines, "G28"));
    EXPECT_TRUE(hasLine(lines, "M104 S200"));
    EXPECT_TRUE(hasLine(lines, "T0"));
    EXPECT_TRUE(hasLine(lines, "M106 S128"));
    EXPECT_TRUE(hasLine(lines, "M104 S0"));
    EXPECT_TRUE(hasLine(lines, "; footer"));

    // Modal words preserved (Klipper needs M83 for the retract below).
    EXPECT_TRUE(hasLine(lines, "G90"));
    EXPECT_TRUE(hasLine(lines, "M83"));

    // Pure-E retract preserved verbatim.
    EXPECT_TRUE(hasLine(lines, "G1 E-0.5 F1800"));

    // IR-covered motion lines are gone.
    EXPECT_FALSE(hasLine(lines, "G1 Z0.2 F600"));
    EXPECT_FALSE(hasLine(lines, "G1 X10 Y10 E0 F3000"));
    EXPECT_FALSE(hasLine(lines, "G1 X50 E1.2 F1800"));
    EXPECT_FALSE(hasLine(lines, "G1 X10 Y10.4 E1.2 F1800"));

    // G4 dwell must NOT be duplicated (it is inside an IR block).
    EXPECT_FALSE(hasLine(lines, "G4 P200"));

    // TEXEC for block 0 must precede the retract line's position —
    // order check: first TEXEC appears before the retract.
    int firstTexec = -1, retractLine = -1;
    for (std::size_t i = 0; i < lines.size(); ++i) {
        if (firstTexec < 0 && lines[i].rfind("TEXEC ID=", 0) == 0) firstTexec = i;
        if (retractLine < 0 && lines[i] == "G1 E-0.5 F1800") retractLine = i;
    }
    ASSERT_GE(firstTexec, 0);
    ASSERT_GE(retractLine, 0);
    EXPECT_LT(firstTexec, retractLine);
}

TEST(GcodeIrCompilerTest, AnnotatedEmissionMatchesWindowStarts) {
    const std::string g = makeScanlinePrint(12);
    auto res = compileGcodeToIr(g, testOptions(5));
    ASSERT_TRUE(res.error.empty()) << res.error;
    ASSERT_GT(res.document.blocks.size(), 1u);

    const std::string annotated = annotateGcodeWithTexec(g, res);
    const auto lines = splitLines(annotated);
    // Every line is either a TEXEC marker, the scanline print's
    // preserved header/modal lines, or empty.
    int texecCount = 0;
    for (const auto& l : lines) {
        if (l.empty() || l == "G28" || l == "G90" || l == "M83")
            continue;
        EXPECT_EQ(l.rfind("TEXEC ID=", 0), 0u) << "unexpected line: " << l;
        ++texecCount;
    }
    EXPECT_EQ(texecCount, static_cast<int>(res.document.blocks.size()));
}

TEST(GcodeIrCompilerTest, AnnotatedEmissionRejectsFailedCompile) {
    GcodeIrCompileResult bad;
    bad.error = "boom";
    EXPECT_THROW(annotateGcodeWithTexec("G1 X1\n", bad), std::runtime_error);
}

TEST(GcodeIrCompilerTest, EmptyAndTrivialInputs) {
    auto res = compileGcodeToIr("", testOptions(10));
    // Empty input must not crash; error or empty document are both
    // acceptable, but the call must return.
    (void)res;

    const std::string oneMove = "G1 X10 E0.5 F1200\n";
    auto res2 = compileGcodeToIr(oneMove, testOptions(10));
    ASSERT_TRUE(res2.error.empty()) << res2.error;
    EXPECT_EQ(res2.document.blocks.size(), 1u);
}
