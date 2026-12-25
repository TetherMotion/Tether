/**
 * @file GCodePaNeutralization.cpp
 * @brief Pressure-advance neutralization of passthrough streams (#58).
 */

#include "tether/export/GCodePaNeutralization.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>

namespace GCodeExport {

namespace {

/// Extract the command word from raw line text: first whitespace token
/// before any comment, uppercased. Mirrors what a dialect parser would
/// produce in `parsed.code`, robust for lines carried verbatim.
std::string commandWord(const std::string& text)
{
    std::string out;
    for (char ch : text) {
        if (ch == ';')
            break;
        if (std::isspace(static_cast<unsigned char>(ch))) {
            if (!out.empty())
                break;
            continue;
        }
        out += static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return out;
}

constexpr const char* kAuditText =
    "; tether-export: extrusion compensation is baked into E coordinates "
    "— target-side pressure advance was neutralized; requires "
    "pressure_advance = 0 in the target printer.cfg [extruder] section";

} // namespace

bool isPressureAdvanceCommand(const ExportedCommand& cmd)
{
    std::string code;
    if (cmd.parsed && !cmd.parsed->code.empty())
        code = cmd.parsed->code;
    else
        code = commandWord(cmd.text);
    return code == "SET_PRESSURE_ADVANCE" || code == "M900";
}

PaNeutralizationResult neutralizePressureAdvanceCommands(
    ExportProgram& program, const PaNeutralizationOptions& options)
{
    PaNeutralizationResult result;
    if (options.policy == PressureAdvancePassthrough::PassThrough)
        return result;

    // Position-ordered scan over the full stream.
    std::vector<std::size_t> hits;
    for (std::size_t i = 0; i < program.commands.size(); ++i) {
        if (isPressureAdvanceCommand(program.commands[i]))
            hits.push_back(i);
    }
    if (hits.empty())
        return result;

    result.neutralizedCount = hits.size();
    for (std::size_t i : hits)
        result.neutralizedCommands.push_back(program.commands[i].text);

    if (options.policy == PressureAdvancePassthrough::Reject) {
        std::ostringstream oss;
        oss << "pressure-advance commands present in passthrough stream "
            << "at" << (hits.size() == 1 ? " sourceS " : " positions ");
        for (std::size_t k = 0; k < hits.size() && k < 5; ++k) {
            if (k)
                oss << ", ";
            oss << program.commands[hits[k]].sourceS;
        }
        if (hits.size() > 5)
            oss << ", ...";
        oss << " — baked compensation would double-apply";
        result.error = {ExportErrorCode::InvalidOptions, oss.str()};
        return result;
    }

    // Ordering for injected commands: before every pre-existing event
    // at the same positions, so a head rewrite precedes anything else.
    std::size_t minOrder = 0;
    bool haveOrder = false;
    const auto track = [&](std::size_t o) {
        if (!haveOrder || o < minOrder) {
            minOrder = o;
            haveOrder = true;
        }
    };
    for (const auto& c : program.commands)
        track(c.inputOrder);
    for (const auto& e : program.auxEvents)
        track(e.inputOrder);
    for (const auto& d : program.dwells)
        track(d.inputOrder);
    // inputOrder is unsigned; the head command must sort first, so use
    // the minimum existing order and rely on stable sort ordering for
    // ties (commands are flushed in (s, order) order; equal orders keep
    // insertion sequence among the zero items of equal kind priority —
    // the audit/rewrite lines carry no machine state dependency, so a
    // tie is harmless).
    const std::size_t headOrder = minOrder;

    if (options.policy == PressureAdvancePassthrough::Strip) {
        // Drop in reverse index order to keep positions valid.
        for (auto it = hits.rbegin(); it != hits.rend(); ++it)
            program.commands.erase(program.commands.begin() +
                                   static_cast<std::ptrdiff_t>(*it));
        if (options.emitAuditComment) {
            ExportedCommand audit;
            audit.sourceS = 0.0;
            audit.inputOrder = headOrder;
            audit.text = kAuditText;
            program.commands.insert(program.commands.begin(),
                                    std::move(audit));
        }
        return result;
    }

    // RewriteToZero: replace every occurrence in place (continuous
    // defense against mid-stream re-enabling) and prepend a head reset.
    for (std::size_t i : hits) {
        program.commands[i].text =
            "SET_PRESSURE_ADVANCE ADVANCE=0 ; tether-export: "
            "neutralized (baked compensation)";
        program.commands[i].parsed.reset();
    }
    ExportedCommand head;
    head.sourceS = 0.0;
    head.inputOrder = headOrder;
    head.text = "SET_PRESSURE_ADVANCE ADVANCE=0";
    program.commands.insert(program.commands.begin(), head);
    if (options.emitAuditComment) {
        ExportedCommand audit;
        audit.sourceS = 0.0;
        audit.inputOrder = headOrder;
        audit.text = kAuditText;
        program.commands.insert(program.commands.begin() + 1,
                                std::move(audit));
    }
    return result;
}

} // namespace GCodeExport
