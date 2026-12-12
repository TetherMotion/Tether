#pragma once

/**
 * @file ParsedCommandLine.hpp
 * @brief Pipeline-neutral structured representation of one parsed
 * non-motion command line.
 *
 * @details
 * Mirrors the metadata surface of the Klipper klippy G-code parser
 * (`tether::klipper::klippy::GcodeLine`) so that command lines preserved
 * by the export pipeline carry their full parse result — command word,
 * comment, trailing text, single-letter parameters and KEY=VALUE named
 * parameters — as an object instead of opaque text only. The verbatim
 * source line remains authoritative for re-emission (`PlanningCommand::
 * text` / `ExportedCommand::text`); this object is metadata for
 * consumers that need to inspect or dispatch the command.
 *
 * The type lives in tether_gcode so every pipeline layer (gcode →
 * motion_geometry → export → klipper) can carry it without introducing
 * a dependency cycle: only tether_klipper may populate it, via the
 * bridge in `tether/klipper/klippy/GCodeExportBridge.hpp`.
 */

#include <cctype>
#include <map>
#include <string>
#include <utility>

namespace GCode {

/**@brief A parsed non-motion command line with all parser metadata. */
struct ParsedCommandLine {
    std::string code;                          ///< e.g. "G1", "M104", "SET_PRESSURE_ADVANCE"
    std::string comment;                       ///< comment text after ';'
    std::string text;                          ///< remaining text after the command word
    std::map<char, double> params;             ///< letter params: X, Y, Z, E, F, S, T, ...
    std::map<std::string, std::string> namedParams; ///< KEY=VALUE params (keys uppercased)

    /**@brief True for multi-letter Klipper command names (SET_SERVO, ...). */
    bool isExtendedCommand() const {
        if (code.empty()) return false;
        if (!std::isupper(static_cast<unsigned char>(code[0]))) return false;
        return code.find('_') != std::string::npos;
    }

    /**@brief Check if a single-letter parameter exists. */
    bool has(char key) const { return params.count(key) > 0; }

    /**@brief Get a single-letter parameter value. */
    double get(char key, double defaultVal = 0.0) const {
        auto it = params.find(key);
        return it == params.end() ? defaultVal : it->second;
    }

    /**@brief Check if a named parameter exists (case-insensitive). */
    bool hasNamed(const std::string& key) const {
        return namedParams.find(toUpperKey(key)) != namedParams.end();
    }

    /**@brief Get a named parameter as string (case-insensitive). */
    std::string getNamed(const std::string& key,
                         const std::string& defaultVal = "") const {
        auto it = namedParams.find(toUpperKey(key));
        return it == namedParams.end() ? defaultVal : it->second;
    }

    /**@brief Get a named parameter as double (case-insensitive). */
    double getNamedDouble(const std::string& key,
                          double defaultVal = 0.0) const {
        auto it = namedParams.find(toUpperKey(key));
        if (it == namedParams.end()) return defaultVal;
        try { return std::stod(it->second); } catch (...) { return defaultVal; }
    }

    /**@brief Get a named parameter as int (case-insensitive). */
    int getNamedInt(const std::string& key, int defaultVal = 0) const {
        auto it = namedParams.find(toUpperKey(key));
        if (it == namedParams.end()) return defaultVal;
        try { return std::stoi(it->second); } catch (...) { return defaultVal; }
    }

private:
    static std::string toUpperKey(const std::string& s) {
        std::string r = s;
        for (char& c : r)
            c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        return r;
    }
};

} // namespace GCode
