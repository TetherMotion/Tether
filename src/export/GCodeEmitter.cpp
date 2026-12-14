/**
 * @file GCodeEmitter.cpp
 * @brief G-code text emission.
 */

#include "tether/export/GCodeEmitter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

namespace GCodeExport {

namespace {

using tether::motion::RVec;

constexpr double kTwoPi = 2.0 * std::numbers::pi;

struct PlaneAxes {
    std::size_t u = 0;
    std::size_t v = 1;
    std::size_t w = 2;
};

PlaneAxes planeAxes(ExportArcPlane plane) {
    switch (plane) {
        case ExportArcPlane::XY: return {0, 1, 2};
        case ExportArcPlane::XZ: return {2, 0, 1};
        case ExportArcPlane::YZ: return {1, 2, 0};
    }
    return {0, 1, 2};
}

std::string planeWord(ExportArcPlane plane) {
    switch (plane) {
        case ExportArcPlane::XY: return "G17";
        case ExportArcPlane::XZ: return "G18";
        case ExportArcPlane::YZ: return "G19";
    }
    return "G17";
}

double quantize(double v, int precision) {
    const double p = std::pow(10.0, precision);
    return std::round(v * p) / p;
}

std::string formatFixed(double v, int precision) {
    if (!std::isfinite(v)) v = 0.0;
    char buf[512];
    std::snprintf(buf, sizeof(buf), "%.*f", precision, v);
    std::string s(buf);
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') s.pop_back();
        if (!s.empty() && s.back() == '.') s.pop_back();
    }
    if (s == "-0") s = "0";
    return s;
}

bool validPrecision(int p) { return p >= 0; }

} // namespace

int arcOrientationConversion(GCodeDialect dialect, ExportArcPlane plane) {
    if (dialect == GCodeDialect::Klipper && plane == ExportArcPlane::XZ) {
        return -1;
    }
    return 1;
}

GCodeEmitter::GCodeEmitter(EmitterOptions options)
    : options_(std::move(options)) {}

EmitResult GCodeEmitter::emit(const ExportProgram& program) const {
    EmitResult result;

    // ---- Option validation -------------------------------------------
    if (!validPrecision(options_.coordinatePrecision) ||
        !validPrecision(options_.feedPrecision) ||
        !validPrecision(options_.extrusionPrecision) ||
        !validPrecision(options_.dwellMillisecondsPrecision) ||
        !validPrecision(options_.dwellSecondsPrecision)) {
        result.error = {ExportErrorCode::InvalidOptions,
                        "emitter precision fields must be nonnegative"};
        return result;
    }
    if (options_.coordinatePrecision < 9) {
        result.error = {ExportErrorCode::InvalidOptions,
                        "coordinatePrecision below 9 is not supported until "
                        "the quantization allowance algebra exists"};
        return result;
    }
    if (!std::isfinite(options_.maxArcSweepRad) ||
        options_.maxArcSweepRad <= 0.0 || options_.maxArcSweepRad > kTwoPi) {
        result.error = {ExportErrorCode::InvalidOptions,
                        "maxArcSweepRad must be in (0, 2*pi]"};
        return result;
    }
    if (options_.emitInitialPositioning &&
        !(std::isfinite(options_.initialPositioningFeedMmPerMin) &&
          options_.initialPositioningFeedMmPerMin > 0.0)) {
        result.error = {ExportErrorCode::InvalidOptions,
                        "initialPositioningFeedMmPerMin must be positive and "
                        "finite"};
        return result;
    }

    // ---- Auxiliary channel support ------------------------------------
    bool hasAnyAux = !program.auxEvents.empty();
    bool anyAuxValues = false;
    for (const auto& p : program.primitives) {
        if (!p.auxBegin.empty() || !p.auxEnd.empty()) anyAuxValues = true;
    }
    hasAnyAux = hasAnyAux || anyAuxValues;

    if (hasAnyAux) {
        if (program.auxChannelNames.size() != 1 ||
            program.auxChannelNames[0] != "E") {
            result.error = {ExportErrorCode::NotImplemented,
                            "v1 emitter supports exactly one auxiliary channel "
                            "named E"};
            return result;
        }
    }
    if (options_.dialect == GCodeDialect::RS274Tether && hasAnyAux) {
        result.error = {ExportErrorCode::NotImplemented,
                        "RS274Tether geometry-only output; auxiliary channels "
                        "are not portable"};
        return result;
    }
    if (options_.absoluteExtrusion && !program.auxEvents.empty()) {
        result.error = {ExportErrorCode::NotImplemented,
                        "absolute-E output with zero-length auxiliary events is "
                        "not supported in v1"};
        return result;
    }

    // ---- Program validation -------------------------------------------
    double prevEndS = -std::numeric_limits<double>::infinity();
    bool haveAuxPresence = false;
    bool auxPresence = false;
    RVec prevEndPoint;
    for (std::size_t i = 0; i < program.primitives.size(); ++i) {
        const ExportedPrimitive& p = program.primitives[i];
        if (p.begin.dim() != 2 && p.begin.dim() != 3) {
            result.error = {ExportErrorCode::InvalidGeometry,
                            "primitive begin must be 2D or 3D"};
            return result;
        }
        if (p.end.dim() != p.begin.dim()) {
            result.error = {ExportErrorCode::InvalidGeometry,
                            "primitive begin/end dimension mismatch"};
            return result;
        }
        for (std::size_t d = 0; d < p.begin.dim(); ++d) {
            if (!std::isfinite(p.begin.unchecked(d)) ||
                !std::isfinite(p.end.unchecked(d))) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "non-finite primitive endpoint"};
                return result;
            }
        }
        if (!(p.lengthMm() > 0.0)) {
            result.error = {ExportErrorCode::InvalidGeometry,
                            "nonpositive primitive length"};
            return result;
        }
        if (!(std::isfinite(p.feedMmPerMin) && p.feedMmPerMin > 0.0)) {
            result.error = {ExportErrorCode::InvalidOptions,
                            "primitive feed must be positive and finite "
                            "(run FeedMapper first)"};
            return result;
        }
        if (!(p.sourceS1 > p.sourceS0) ||
            (i > 0 && std::abs(p.sourceS0 - prevEndS) > 1e-9)) {
            result.error = {ExportErrorCode::InvalidGeometry,
                            "primitives must be sorted with strictly "
                            "increasing contiguous source intervals"};
            return result;
        }
        if (i > 0) {
            const std::size_t n = std::min<std::size_t>(p.begin.dim(), 3);
            double gap2 = 0.0;
            for (std::size_t d = 0; d < n; ++d) {
                const double diff =
                    p.begin.unchecked(d) - prevEndPoint.unchecked(d);
                gap2 += diff * diff;
            }
            if (std::sqrt(gap2) > 1e-9) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "non-continuous primitive endpoints"};
                return result;
            }
        }
        prevEndPoint = p.end;
        prevEndS = p.sourceS1;

        const bool thisAux = !p.auxBegin.empty();
        if (!haveAuxPresence) {
            auxPresence = thisAux;
            haveAuxPresence = true;
        } else if (auxPresence != thisAux) {
            result.error = {ExportErrorCode::MetadataMismatch,
                            "mixed auxiliary-value presence across primitives"};
            return result;
        }

        if (p.kind != PrimitiveKind::Line) {
            if (p.role != MotionRole::Feed) {
                result.error = {ExportErrorCode::InvalidOptions,
                                "rapid arc primitives are not supported"};
                return result;
            }
            if (!(std::isfinite(p.radiusMm) && p.radiusMm > 0.0)) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "arc radius must be positive and finite"};
                return result;
            }
            if (p.center.dim() != p.begin.dim()) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "arc center dimension mismatch"};
                return result;
            }
            if (p.begin.dim() == 2 && p.plane != ExportArcPlane::XY) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "2D arcs must use the XY plane"};
                return result;
            }
            const PlaneAxes ax = planeAxes(p.plane);
            // G-code arcs are planar: the center's perpendicular coordinate
            // is implicit (the move's constant perpendicular axis). An
            // off-plane center cannot be expressed and would silently emit
            // different geometry than certified.
            if (p.begin.dim() == 3) {
                const double tolW = std::max(1e-8, 1e-7 * p.radiusMm);
                if (std::abs(p.center.unchecked(ax.w) -
                             p.begin.unchecked(ax.w)) > tolW ||
                    std::abs(p.end.unchecked(ax.w) -
                             p.begin.unchecked(ax.w)) > tolW) {
                    result.error = {ExportErrorCode::InvalidGeometry,
                                    "arc center/end is off the arc plane"};
                    return result;
                }
            }
            const double beginR = std::hypot(
                p.begin.unchecked(ax.u) - p.center.unchecked(ax.u),
                p.begin.unchecked(ax.v) - p.center.unchecked(ax.v));
            const double endR = std::hypot(
                p.end.unchecked(ax.u) - p.center.unchecked(ax.u),
                p.end.unchecked(ax.v) - p.center.unchecked(ax.v));
            const double tol = std::max(1e-8, 1e-7 * p.radiusMm);
            if (std::abs(beginR - p.radiusMm) > tol ||
                std::abs(endR - p.radiusMm) > tol) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "arc endpoints are not on the stated circle"};
                return result;
            }
            const double thetaBegin = std::atan2(
                p.begin.unchecked(ax.v) - p.center.unchecked(ax.v),
                p.begin.unchecked(ax.u) - p.center.unchecked(ax.u));
            const double thetaEnd = thetaBegin + p.sweepRad;
            const double cu =
                p.center.unchecked(ax.u) + p.radiusMm * std::cos(thetaEnd);
            const double cv =
                p.center.unchecked(ax.v) + p.radiusMm * std::sin(thetaEnd);
            if (std::hypot(cu - p.end.unchecked(ax.u),
                           cv - p.end.unchecked(ax.v)) > tol) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "arc endpoint is inconsistent with the "
                                "signed sweep"};
                return result;
            }
            if (std::abs(p.sweepRad) > options_.maxArcSweepRad) {
                result.error = {ExportErrorCode::EmitterRejectedPrimitive,
                                "arc sweep exceeds the configured maximum"};
                return result;
            }
            if (!options_.allowFullCircle) {
                if (std::abs(std::abs(p.sweepRad) - kTwoPi) <= 1e-9) {
                    result.error = {ExportErrorCode::EmitterRejectedPrimitive,
                                    "full circles are disallowed"};
                    return result;
                }
                const double chord =
                    std::hypot(p.end.unchecked(ax.u) - p.begin.unchecked(ax.u),
                               p.end.unchecked(ax.v) - p.begin.unchecked(ax.v));
                if (chord <= 1e-12) {
                    result.error = {ExportErrorCode::EmitterRejectedPrimitive,
                                    "coincident arc endpoints are disallowed"};
                    return result;
                }
            }
            if ((p.sweepRad > 0.0) != (p.kind == PrimitiveKind::ArcCCW)) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "arc sweep sign does not match primitive kind"};
                return result;
            }
        }

        // Auxiliary metadata consistency.
        if (p.auxBegin.size() != p.auxEnd.size()) {
            result.error = {ExportErrorCode::MetadataMismatch,
                            "auxBegin/auxEnd size mismatch"};
            return result;
        }
        if (!p.auxBegin.empty() &&
            p.auxBegin.size() != program.auxChannelNames.size()) {
            result.error = {ExportErrorCode::MetadataMismatch,
                            "primitive auxiliary value size does not match "
                            "channel count"};
            return result;
        }
        for (double v : p.auxBegin) {
            if (!std::isfinite(v)) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "non-finite auxiliary value"};
                return result;
            }
        }
        for (double v : p.auxEnd) {
            if (!std::isfinite(v)) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "non-finite auxiliary value"};
                return result;
            }
        }
    }

    for (const auto& ev : program.auxEvents) {
        for (double v : ev.auxDelta) {
            if (!std::isfinite(v)) {
                result.error = {ExportErrorCode::InvalidGeometry,
                                "non-finite auxiliary event delta"};
                return result;
            }
        }
        if (!(std::isfinite(ev.feedMmPerMin) && ev.feedMmPerMin > 0.0)) {
            result.error = {ExportErrorCode::InvalidOptions,
                            "auxiliary event feed must be positive and finite"};
            return result;
        }
        if (!ev.auxDelta.empty() &&
            ev.auxDelta.size() != program.auxChannelNames.size()) {
            result.error = {ExportErrorCode::MetadataMismatch,
                            "auxiliary event delta size does not match channel "
                            "count"};
            return result;
        }
    }

    for (const auto& cmd : program.commands) {
        if (cmd.text.empty()) {
            result.error = {ExportErrorCode::MetadataMismatch,
                            "command text must not be empty"};
            return result;
        }
        if (cmd.text.find('\n') != std::string::npos ||
            cmd.text.find('\r') != std::string::npos) {
            result.error = {ExportErrorCode::MetadataMismatch,
                            "command text must not contain newlines"};
            return result;
        }
        if (!std::isfinite(cmd.sourceS)) {
            result.error = {ExportErrorCode::MetadataMismatch,
                            "command position must be finite"};
            return result;
        }
    }

    // ---- Header -------------------------------------------------------
    std::ostringstream out;
    if (options_.emitComments) {
        out << "; tether certified g-code export\n";
    }
    out << "G21\nG90\n";
    if (options_.dialect == GCodeDialect::Klipper) {
        out << (options_.absoluteExtrusion ? "M82" : "M83") << "\n";
        if (options_.absoluteExtrusion && anyAuxValues) {
            out << "G92 E0\n";
        }
    } else {
        out << "G94\n";
    }
    out << "G17\n";

    const int dim = program.primitives.empty()
                        ? 3
                        : static_cast<int>(program.primitives.front().begin.dim());

    // ---- Initial positioning -----------------------------------------
    if (options_.emitInitialPositioning && !program.primitives.empty()) {
        const ExportedPrimitive& first = program.primitives.front();
        out << "; tether-export-setup-positioning\n";
        out << "G0";
        const int axesToEmit = std::min<int>(dim, 3);
        const char* names = "XYZ";
        for (int a = 0; a < axesToEmit; ++a) {
            const double q =
                quantize(first.begin.unchecked(static_cast<std::size_t>(a)),
                         options_.coordinatePrecision);
            out << " " << names[a] << formatFixed(q, options_.coordinatePrecision);
        }
        out << " F"
            << formatFixed(quantize(options_.initialPositioningFeedMmPerMin,
                                    options_.feedPrecision),
                           options_.feedPrecision)
            << "\n";
    }

    // ---- Modal state --------------------------------------------------
    std::string activeMotion;
    ExportArcPlane activePlane = ExportArcPlane::XY;
    double lastX = std::numeric_limits<double>::quiet_NaN();
    double lastY = std::numeric_limits<double>::quiet_NaN();
    double lastZ = std::numeric_limits<double>::quiet_NaN();
    double lastE = std::numeric_limits<double>::quiet_NaN();
    double lastF = std::numeric_limits<double>::quiet_NaN();
    // Effective modal motion mode of the emitted program. Only motion
    // blocks set it; plane words and bare E/F aux lines do not. It is
    // invalidated after dwell lines because some interpreters (including
    // Tether's own) leave the dwell mode latched in the motion group.
    // Klipper dispatches exactly one command per line and rejects bare
    // coordinate lines, so omission is RS274-only regardless.
    std::string modalMotion;

    // ---- Zero-length item list ---------------------------------------
    // kind: 0 = dwell, 1 = auxiliary move, 2 = verbatim command.
    struct ZeroItem {
        double s = 0.0;
        std::size_t order = 0;
        int kind = 0;
        std::size_t index = 0;
    };
    std::vector<ZeroItem> zeroItems;
    zeroItems.reserve(program.dwells.size() + program.auxEvents.size() +
                      program.commands.size());
    for (std::size_t i = 0; i < program.dwells.size(); ++i) {
        zeroItems.push_back({program.dwells[i].sourceS,
                             program.dwells[i].inputOrder, 0, i});
    }
    for (std::size_t i = 0; i < program.auxEvents.size(); ++i) {
        zeroItems.push_back({program.auxEvents[i].sourceS,
                             program.auxEvents[i].inputOrder, 1, i});
    }
    for (std::size_t i = 0; i < program.commands.size(); ++i) {
        zeroItems.push_back({program.commands[i].sourceS,
                             program.commands[i].inputOrder, 2, i});
    }
    std::sort(zeroItems.begin(), zeroItems.end(),
              [](const ZeroItem& a, const ZeroItem& b) {
                  if (a.s != b.s) return a.s < b.s;
                  return a.order < b.order;
              });

    std::size_t nextZero = 0;

    // A verbatim passthrough command may move the machine or change
    // controller state in ways the emitter cannot model (G28 homing,
    // Klipper SET_* commands, probes). Invalidate every tracked modal
    // word so the next motion block re-states absolute XYZ, F and its
    // motion mode instead of wrongly omitting unchanged values.
    // activePlane is kept: consumed G17/G18/G19 never reach passthrough,
    // and aux-event lines re-state XYZ explicitly anyway.
    const auto invalidateModalState = [&]() {
        lastX = std::numeric_limits<double>::quiet_NaN();
        lastY = std::numeric_limits<double>::quiet_NaN();
        lastZ = std::numeric_limits<double>::quiet_NaN();
        lastF = std::numeric_limits<double>::quiet_NaN();
        modalMotion.clear();
    };

    const auto emitZerosUpTo = [&](double boundary) {
        while (nextZero < zeroItems.size() &&
               zeroItems[nextZero].s <= boundary + 1e-12) {
            const ZeroItem& zi = zeroItems[nextZero];
            if (zi.kind == 0) {
                const auto& dwell = program.dwells[zi.index];
                if (options_.dialect == GCodeDialect::Klipper) {
                    out << "G4 P"
                        << formatFixed(
                               quantize(dwell.durationSeconds * 1000.0,
                                        options_.dwellMillisecondsPrecision),
                               options_.dwellMillisecondsPrecision)
                        << "\n";
                } else {
                    out << "G4 S"
                        << formatFixed(quantize(dwell.durationSeconds,
                                                options_.dwellSecondsPrecision),
                                       options_.dwellSecondsPrecision)
                        << "\n";
                }
                // G4 may latch the dwell mode in the motion group on some
                // interpreters; force the next block to re-state its mode.
                modalMotion.clear();
            } else if (zi.kind == 2) {
                // Verbatim non-motion command: write the source line
                // exactly as captured, then drop every modal assumption —
                // the command may have moved the machine (G28, probes)
                // or changed controller state the emitter cannot model.
                out << program.commands[zi.index].text << "\n";
                invalidateModalState();
            } else {
                const auto& ev = program.auxEvents[zi.index];
                const double delta =
                    ev.auxDelta.empty() ? 0.0 : ev.auxDelta[0];
                const double qDelta =
                    quantize(delta, options_.extrusionPrecision);
                if (qDelta == 0.0) {
                    result.error = {
                        ExportErrorCode::EmitterRejectedPrimitive,
                        "nonzero auxiliary event delta rounds to zero"};
                    return false;
                }
                // Emit the event position explicitly: a bare `G1 E..` line
                // carries no XYZ word and is dropped by interpreters that
                // only produce motion segments for spatial moves. With the
                // position repeated, the event parses back as a zero-length
                // move and remains verifiable.
                out << "G1";
                const int evAxes =
                    std::min<int>(static_cast<int>(ev.position.dim()), 3);
                const char* evNames = "XYZ";
                for (int a = 0; a < evAxes; ++a) {
                    const double q = quantize(
                        ev.position.unchecked(static_cast<std::size_t>(a)),
                        options_.coordinatePrecision);
                    out << " " << evNames[a]
                        << formatFixed(q, options_.coordinatePrecision);
                    double* last =
                        a == 0 ? &lastX : (a == 1 ? &lastY : &lastZ);
                    *last = q;
                }
                const double qFeed =
                    quantize(ev.feedMmPerMin, options_.feedPrecision);
                out << " E" << formatFixed(qDelta, options_.extrusionPrecision)
                    << " F" << formatFixed(qFeed, options_.feedPrecision)
                    << "\n";
                // Invariant: every line the emitter writes that changes
                // machine modal state must update the corresponding
                // tracker (lastX/Y/Z above; modalMotion/lastF here). The
                // explicit G1 latches the motion mode and the F word the
                // feedrate — omitting the updates would make later blocks
                // wrongly modal-omit words they need (F800 executing at a
                // retraction feed of 3000).
                modalMotion = "G1";
                lastF = qFeed;
                activeMotion = "G1";
            }
            ++nextZero;
        }
        return true;
    };

    const auto emitBlock = [&](const std::string& motion, bool isArc,
                               const std::vector<std::string>& words) {
        bool first = true;
        if (!motion.empty()) {
            out << motion;
            first = false;
        }
        for (const auto& w : words) {
            out << (first ? "" : " ") << w;
            first = false;
        }
        out << "\n";
    };

    for (std::size_t i = 0; i < program.primitives.size(); ++i) {
        const ExportedPrimitive& p = program.primitives[i];
        if (!emitZerosUpTo(p.sourceS0)) {
            return result;
        }

        const int axesToEmit = std::min<int>(static_cast<int>(p.begin.dim()), 3);
        const char* names = "XYZ";

        std::string motion;
        bool isArc = p.kind != PrimitiveKind::Line;
        ExportArcPlane plane = p.plane;
        if (!isArc) {
            motion = (p.role == MotionRole::Rapid) ? "G0" : "G1";
        } else {
            const int conv = arcOrientationConversion(options_.dialect, p.plane);
            const double targetSweep = p.sweepRad * conv;
            motion = (targetSweep > 0.0) ? "G3" : "G2";
        }

        // Plane selection must be its own command line: Klipper-style
        // firmware dispatches exactly one command per line, so an inline
        // plane word would be parsed as an unused parameter and silently
        // dropped, executing the arc in the wrong plane.
        if (isArc && (plane != activePlane || activeMotion.empty())) {
            out << planeWord(plane) << "\n";
            activePlane = plane;
        }

        std::vector<std::string> words;

        // Coordinate words.
        std::vector<double> qcoords(3, std::numeric_limits<double>::quiet_NaN());
        for (int a = 0; a < axesToEmit; ++a) {
            const double q = quantize(
                p.end.unchecked(static_cast<std::size_t>(a)),
                options_.coordinatePrecision);
            qcoords[static_cast<std::size_t>(a)] = q;
            double* last = a == 0 ? &lastX : (a == 1 ? &lastY : &lastZ);
            const bool changed = !options_.minimizeModalWords ||
                                 !(std::isfinite(*last)) || *last != q;
            if (changed) {
                words.push_back(std::string(1, names[a]) +
                                formatFixed(q, options_.coordinatePrecision));
            }
            *last = q;
        }

        // Arc center offsets from the quantized start position.
        if (isArc) {
            const PlaneAxes ax = planeAxes(plane);
            const double sqU = quantize(p.begin.unchecked(ax.u),
                                        options_.coordinatePrecision);
            const double sqV = quantize(p.begin.unchecked(ax.v),
                                        options_.coordinatePrecision);
            const double sqW = axesToEmit > 2
                                   ? quantize(p.begin.unchecked(ax.w),
                                              options_.coordinatePrecision)
                                   : 0.0;
            const double iu = quantize(p.center.unchecked(ax.u),
                                       options_.coordinatePrecision) - sqU;
            const double iv = quantize(p.center.unchecked(ax.v),
                                       options_.coordinatePrecision) - sqV;
            std::string iWord, jWord, kWord;
            if (plane == ExportArcPlane::XY) {
                iWord = "I" + formatFixed(iu, options_.coordinatePrecision);
                jWord = "J" + formatFixed(iv, options_.coordinatePrecision);
            } else if (plane == ExportArcPlane::XZ) {
                // Firmware letters are bound to machine axes: I is always the
                // X-center offset and K the Z-center offset. Canonical
                // (u,v) = (Z,X), so the X offset is iv and the Z offset iu.
                iWord = "I" + formatFixed(iv, options_.coordinatePrecision);
                kWord = "K" + formatFixed(iu, options_.coordinatePrecision);
            } else {
                jWord = "J" + formatFixed(iu, options_.coordinatePrecision);
                kWord = "K" + formatFixed(iv, options_.coordinatePrecision);
            }
            (void)sqW;
            words.push_back(iWord);
            if (!jWord.empty()) words.push_back(jWord);
            if (!kWord.empty()) words.push_back(kWord);
        }

        // Extrusion.
        if (!p.auxBegin.empty()) {
            if (options_.absoluteExtrusion) {
                const double qe =
                    quantize(p.auxEnd[0], options_.extrusionPrecision);
                // The header G92 E0 puts the machine at E0 before the first
                // word, so a first absolute value of exactly 0 needs no
                // word; every later change — including back to 0 — must
                // emit. With minimization disabled, emit unconditionally.
                const bool unchanged =
                    std::isfinite(lastE) ? (lastE == qe) : (qe == 0.0);
                if (!unchanged || !options_.minimizeModalWords) {
                    words.push_back(
                        "E" + formatFixed(qe, options_.extrusionPrecision));
                }
                lastE = qe;
            } else {
                const double delta = p.auxEnd[0] - p.auxBegin[0];
                const double qd = quantize(delta, options_.extrusionPrecision);
                if (delta != 0.0 && qd == 0.0) {
                    result.error = {
                        ExportErrorCode::EmitterRejectedPrimitive,
                        "nonzero extrusion delta rounds to zero"};
                    return result;
                }
                if (qd != 0.0) {
                    words.push_back(
                        "E" + formatFixed(qd, options_.extrusionPrecision));
                }
            }
        }

        // Feed.
        const double qf =
            quantize(p.feedMmPerMin, options_.feedPrecision);
        if (qf == 0.0) {
            result.error = {ExportErrorCode::EmitterRejectedPrimitive,
                            "positive feed rounds to zero"};
            return result;
        }
        if (!std::isfinite(lastF) || lastF != qf ||
            !options_.minimizeModalWords) {
            words.push_back("F" +
                            formatFixed(qf, options_.feedPrecision));
            lastF = qf;
        }

        // Omit a repeated line-motion word only for RS274 output: the
        // controller keeps the last motion mode, while Klipper would
        // reject a bare coordinate line. Arcs always keep their explicit
        // G2/G3 word, and a block that would emit no words at all keeps
        // its motion word so the line is never empty.
        const bool omitMotion =
            options_.dialect == GCodeDialect::RS274Tether &&
            options_.minimizeModalWords && !isArc &&
            modalMotion == motion && !words.empty();
        emitBlock(omitMotion ? "" : motion, isArc, words);
        modalMotion = motion;
        activeMotion = motion;
    }

    if (!emitZerosUpTo(std::numeric_limits<double>::infinity())) {
        return result;
    }

    result.text = out.str();
    result.error = ExportError{};
    return result;
}

} // namespace GCodeExport
