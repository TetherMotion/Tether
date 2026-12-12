/**
 * @file GCodePrimitive.cpp
 * @brief Exported-primitive helpers and input-metadata validation.
 */

#include "tether/export/GCodePrimitive.hpp"

#include <cmath>
#include <set>
#include <string>

namespace GCodeExport {

namespace {

bool finiteVector(const tether::motion::RVec& v) {
    for (std::size_t i = 0; i < v.dim(); ++i) {
        if (!std::isfinite(v.unchecked(i))) return false;
    }
    return true;
}

bool inRange(double v, double lo, double hi) {
    return std::isfinite(v) && v >= lo && v <= hi;
}

} // namespace

double ExportedPrimitive::lengthMm() const {
    if (kind == PrimitiveKind::Line) {
        double sum = 0.0;
        const std::size_t dim = std::min<std::size_t>(begin.dim(), 3);
        for (std::size_t i = 0; i < dim; ++i) {
            const double d = end.unchecked(i) - begin.unchecked(i);
            sum += d * d;
        }
        return std::sqrt(sum);
    }
    return std::abs(radiusMm * sweepRad);
}

ExportError validateExportInputMetadata(
    const tether::motion::PiecewiseNurbsPath& path,
    const ExportInputMetadata& metadata) {
    const double total = path.totalLength();
    const std::size_t dim = path.dim();

    if (!metadata.pieceRoles.empty() &&
        metadata.pieceRoles.size() != path.numPieces()) {
        return ExportError{
            ExportErrorCode::MetadataMismatch,
            "pieceRoles size (" + std::to_string(metadata.pieceRoles.size()) +
                ") does not match path.numPieces() (" +
                std::to_string(path.numPieces()) + ")"};
    }

    for (double s : metadata.hardBreakS) {
        if (!inRange(s, 0.0, total)) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "hard break position outside [0,totalLength]"};
        }
    }

    for (const auto& dwell : metadata.dwells) {
        if (!inRange(dwell.sourceS, 0.0, total)) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "dwell position outside [0,totalLength]"};
        }
        if (!std::isfinite(dwell.durationSeconds) ||
            dwell.durationSeconds < 0.0) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "dwell duration must be finite and >= 0"};
        }
        if (dwell.position.dim() != dim || !finiteVector(dwell.position)) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "dwell position must have path dimension and "
                               "finite coordinates"};
        }
    }

    for (const auto& ev : metadata.auxEvents) {
        if (!inRange(ev.sourceS, 0.0, total)) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "auxiliary event position outside "
                               "[0,totalLength]"};
        }
        if (!std::isfinite(ev.feedMmPerMin) || ev.feedMmPerMin <= 0.0) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "auxiliary event feed must be finite and "
                               "positive"};
        }
        if (ev.position.dim() != dim || !finiteVector(ev.position)) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "auxiliary event position must have path "
                               "dimension and finite coordinates"};
        }
        if (ev.auxDelta.size() != 1) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "v1 auxiliary events must have exactly one "
                               "channel"};
        }
        if (!std::isfinite(ev.auxDelta[0]) || ev.auxDelta[0] == 0.0) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "auxiliary event delta must be finite and "
                               "nonzero"};
        }
    }

    for (const auto& cmd : metadata.commands) {
        if (!inRange(cmd.sourceS, 0.0, total)) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "command position outside [0,totalLength]"};
        }
        if (cmd.text.empty()) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "command text must not be empty"};
        }
        if (cmd.text.find('\n') != std::string::npos ||
            cmd.text.find('\r') != std::string::npos) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "command text must not contain newlines"};
        }
    }

    // inputOrder must be unique across the combined zero-length event list.
    std::set<std::size_t> orders;
    for (const auto& dwell : metadata.dwells) {
        if (!orders.insert(dwell.inputOrder).second) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "duplicate inputOrder among zero-length "
                               "events"};
        }
    }
    for (const auto& ev : metadata.auxEvents) {
        if (!orders.insert(ev.inputOrder).second) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "duplicate inputOrder among zero-length "
                               "events"};
        }
    }
    for (const auto& cmd : metadata.commands) {
        if (!orders.insert(cmd.inputOrder).second) {
            return ExportError{ExportErrorCode::MetadataMismatch,
                               "duplicate inputOrder among zero-length "
                               "events"};
        }
    }

    return ExportError{};
}

} // namespace GCodeExport
