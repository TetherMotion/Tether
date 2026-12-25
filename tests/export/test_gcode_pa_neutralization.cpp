/// @file test_gcode_pa_neutralization.cpp
/// @brief Policy × position matrix tests for pressure-advance
///        neutralization (#58).

#include <gtest/gtest.h>

#include "export/GCodePaNeutralization.hpp"

using namespace GCodeExport;

namespace {

ExportedCommand cmd(double s, const std::string& text, std::size_t order) {
    ExportedCommand c;
    c.sourceS = s;
    c.text = text;
    c.inputOrder = order;
    return c;
}

ExportProgram programWithCommands(std::vector<ExportedCommand> cmds) {
    ExportProgram p;
    p.commands = std::move(cmds);
    return p;
}

bool hasPaCommand(const ExportProgram& p) {
    for (const auto& c : p.commands)
        if (isPressureAdvanceCommand(c))
            return true;
    return false;
}

} // namespace

TEST(PaNeutralization, DetectsSetPressureAdvance) {
    EXPECT_TRUE(isPressureAdvanceCommand(
        cmd(0, "SET_PRESSURE_ADVANCE ADVANCE=0.05", 0)));
    EXPECT_TRUE(isPressureAdvanceCommand(
        cmd(0, "set_pressure_advance advance=0.05", 0)));
    EXPECT_TRUE(isPressureAdvanceCommand(
        cmd(0, "SET_PRESSURE_ADVANCE EXTRUDER=extruder ADVANCE=0.05", 0)));
    EXPECT_TRUE(isPressureAdvanceCommand(cmd(0, "M900 K0.08", 0)));
    EXPECT_TRUE(isPressureAdvanceCommand(
        cmd(0, "SET_PRESSURE_ADVANCE ADVANCE=0.05 ; set pa", 0)));
}

TEST(PaNeutralization, IgnoresUnrelatedCommands) {
    EXPECT_FALSE(isPressureAdvanceCommand(cmd(0, "M104 S200", 0)));
    EXPECT_FALSE(isPressureAdvanceCommand(cmd(0, "SET_VELOCITY_LIMIT ACCEL=3000", 0)));
    EXPECT_FALSE(isPressureAdvanceCommand(cmd(0, "; SET_PRESSURE_ADVANCE in comment", 0)));
    EXPECT_FALSE(isPressureAdvanceCommand(cmd(0, "G28", 0)));
}

TEST(PaNeutralization, StructuredParsePreferred) {
    ExportedCommand c = cmd(0, "SET_PRESSURE_ADVANCE ADVANCE=0.05", 0);
    GCode::ParsedCommandLine parsed;
    parsed.code = "SET_PRESSURE_ADVANCE";
    c.parsed = parsed;
    EXPECT_TRUE(isPressureAdvanceCommand(c));
    // Structured parse saying otherwise wins over misleading text.
    c.parsed->code = "M104";
    EXPECT_FALSE(isPressureAdvanceCommand(c));
}

TEST(PaNeutralization, StripRemovesHeaderAndMidStream) {
    ExportProgram p = programWithCommands({
        cmd(0.0, "M104 S200", 0),
        cmd(0.0, "SET_PRESSURE_ADVANCE ADVANCE=0.05", 1),
        cmd(120.0, "SET_PRESSURE_ADVANCE ADVANCE=0.08 ; per-feature", 2),
        cmd(120.0, "M107", 3),
    });
    PaNeutralizationOptions o;
    o.policy = PressureAdvancePassthrough::Strip;
    auto res = neutralizePressureAdvanceCommands(p, o);
    EXPECT_TRUE(res.error.message.empty());
    EXPECT_EQ(res.neutralizedCount, 2u);
    ASSERT_EQ(res.neutralizedCommands.size(), 2u);
    EXPECT_FALSE(hasPaCommand(p));
    // Unrelated commands untouched.
    bool sawM104 = false, sawM107 = false;
    for (const auto& c : p.commands) {
        if (c.text == "M104 S200") sawM104 = true;
        if (c.text == "M107") sawM107 = true;
    }
    EXPECT_TRUE(sawM104);
    EXPECT_TRUE(sawM107);
    // Audit comment present.
    bool sawAudit = false;
    for (const auto& c : p.commands)
        if (c.text.find("baked into E coordinates") != std::string::npos)
            sawAudit = true;
    EXPECT_TRUE(sawAudit);
}

TEST(PaNeutralization, RewriteToZeroInPlace) {
    ExportProgram p = programWithCommands({
        cmd(0.0, "SET_PRESSURE_ADVANCE ADVANCE=0.05", 0),
        cmd(50.0, "M900 K0.1", 1),
    });
    PaNeutralizationOptions o;
    o.policy = PressureAdvancePassthrough::RewriteToZero;
    auto res = neutralizePressureAdvanceCommands(p, o);
    EXPECT_TRUE(res.error.message.empty());
    // Head reset prepended.
    ASSERT_FALSE(p.commands.empty());
    EXPECT_EQ(p.commands.front().text, "SET_PRESSURE_ADVANCE ADVANCE=0");
    // Occurrences rewritten in place at their positions.
    int zeros = 0;
    for (const auto& c : p.commands)
        if (c.text.find("SET_PRESSURE_ADVANCE ADVANCE=0") == 0)
            ++zeros;
    EXPECT_GE(zeros, 3); // head + two rewritten
    // No detectable PA command remains (they now set zero — but the
    // detector still matches them as PA commands; verify content
    // instead).
    for (const auto& c : p.commands) {
        if (isPressureAdvanceCommand(c))
            EXPECT_NE(c.text.find("ADVANCE=0"), std::string::npos);
    }
    EXPECT_EQ(res.neutralizedCount, 2u);
}

TEST(PaNeutralization, PassThroughIsNoOp) {
    ExportProgram p = programWithCommands({
        cmd(0.0, "SET_PRESSURE_ADVANCE ADVANCE=0.05", 0),
    });
    const std::size_t n = p.commands.size();
    PaNeutralizationOptions o;
    o.policy = PressureAdvancePassthrough::PassThrough;
    auto res = neutralizePressureAdvanceCommands(p, o);
    EXPECT_EQ(p.commands.size(), n);
    EXPECT_EQ(res.neutralizedCount, 0u);
    EXPECT_TRUE(hasPaCommand(p));
}

TEST(PaNeutralization, RejectProducesError) {
    ExportProgram p = programWithCommands({
        cmd(30.0, "SET_PRESSURE_ADVANCE ADVANCE=0.05", 0),
    });
    PaNeutralizationOptions o;
    o.policy = PressureAdvancePassthrough::Reject;
    auto res = neutralizePressureAdvanceCommands(p, o);
    EXPECT_FALSE(res.error.message.empty());
    EXPECT_NE(res.error.message.find("30"), std::string::npos);
    // Stream unmodified on reject.
    EXPECT_TRUE(hasPaCommand(p));
}

TEST(PaNeutralization, NoPaCommandsNoNoise) {
    ExportProgram p = programWithCommands({
        cmd(0.0, "M104 S200", 0),
    });
    PaNeutralizationOptions o;
    o.policy = PressureAdvancePassthrough::Strip;
    auto res = neutralizePressureAdvanceCommands(p, o);
    EXPECT_EQ(res.neutralizedCount, 0u);
    // No audit comment when nothing was neutralized.
    EXPECT_EQ(p.commands.size(), 1u);
}

TEST(PaNeutralization, StripAuditCommentOrdersFirst) {
    ExportProgram p = programWithCommands({
        cmd(0.0, "SET_PRESSURE_ADVANCE ADVANCE=0.05", 5),
        cmd(0.0, "M104 S200", 6),
    });
    PaNeutralizationOptions o;
    o.policy = PressureAdvancePassthrough::Strip;
    neutralizePressureAdvanceCommands(p, o);
    // Audit comment sourceS=0 and inputOrder ≤ pre-existing minimum.
    for (const auto& c : p.commands) {
        if (c.text.find("baked into E coordinates") != std::string::npos) {
            EXPECT_EQ(c.sourceS, 0.0);
            EXPECT_LE(c.inputOrder, 6u);
        }
    }
}
