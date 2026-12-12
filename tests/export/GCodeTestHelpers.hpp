/// @file GCodeTestHelpers.hpp
/// @brief Shared helpers for the certified G-code export tests.
#pragma once

#include "export/GCodeEmitter.hpp"
#include "export/GCodePrimitive.hpp"

#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/motion_planner/geometry/NurbsCurve.hpp"
#include "tether/motion_planner/geometry/PiecewiseNurbsPath.hpp"
#include "tether/motion_planner/geometry/Vector.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <numbers>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace gcode_export_test {

using tether::motion::NurbsCurve;
using tether::motion::PiecewiseNurbsPath;
using tether::motion::RVec;

inline RVec v3(double x, double y, double z = 0.0) { return RVec{x, y, z}; }

/// Build a path from a polyline of 3D points.
inline PiecewiseNurbsPath makePolylinePath(
    const std::vector<std::array<double, 3>>& pts) {
    std::vector<NurbsCurve> pieces;
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        pieces.push_back(NurbsCurve::fromLine(
            RVec{pts[i][0], pts[i][1], pts[i][2]},
            RVec{pts[i + 1][0], pts[i + 1][1], pts[i + 1][2]}));
    }
    return PiecewiseNurbsPath(std::move(pieces));
}

/// Single exact circular arc in the XY plane at z = 0.
inline PiecewiseNurbsPath makeArcPath(const RVec& center, double radius,
                                      double startAngle, double sweep) {
    RVec axis1 = RVec::zero(3);
    RVec axis2 = RVec::zero(3);
    axis1[0] = 1.0;
    axis2[1] = 1.0;
    std::vector<NurbsCurve> pieces;
    pieces.push_back(
        NurbsCurve::fromArc(center, radius, axis1, axis2, startAngle, sweep));
    return PiecewiseNurbsPath(std::move(pieces));
}

/// Tessellated open circular arc as a polyline (chords).
inline PiecewiseNurbsPath makeTessellatedArc(const RVec& center, double radius,
                                             double startAngle, double sweep,
                                             int segments) {
    std::vector<std::array<double, 3>> pts;
    pts.reserve(static_cast<std::size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i) {
        const double a =
            startAngle + sweep * static_cast<double>(i) / segments;
        pts.push_back({center.unchecked(0) + radius * std::cos(a),
                       center.unchecked(1) + radius * std::sin(a),
                       center.unchecked(2)});
    }
    return makePolylinePath(pts);
}

inline double arcSagitta(double radius, double sweep) {
    return radius * (1.0 - std::cos(std::abs(sweep) / 2.0));
}

/// Test-only Klipper XZ canonicalization: swap G2/G3 while G18 is active.
inline std::string canonicalizeForTetherParser(std::string_view gcode) {
    std::istringstream in{std::string(gcode)};
    std::ostringstream out;
    std::string line;
    std::string plane = "G17";
    while (std::getline(in, line)) {
        std::string code = line;
        const auto semi = code.find(';');
        if (semi != std::string::npos) code = code.substr(0, semi);
        std::istringstream ls(code);
        std::string word;
        while (ls >> word) {
            if (word == "G17" || word == "G18" || word == "G19") plane = word;
        }
        if (plane == "G18") {
            std::string outLine;
            for (std::size_t i = 0; i < line.size();) {
                if (line[i] == 'G' && i + 1 < line.size() &&
                    (line[i + 1] == '2' || line[i + 1] == '3') &&
                    (i == 0 || !std::isalnum(
                                   static_cast<unsigned char>(line[i - 1]))) &&
                    (i + 2 >= line.size() ||
                     !std::isalnum(static_cast<unsigned char>(line[i + 2])))) {
                    outLine += line[i + 1] == '2' ? "G3" : "G2";
                    i += 2;
                    continue;
                }
                outLine += line[i++];
            }
            out << outLine << "\n";
        } else {
            out << line << "\n";
        }
    }
    return out.str();
}

/**
 * @brief Verify emitted text parses back to the backend-neutral program.
 *
 * Structural round-trip check (§13.9). This is a test helper, not production
 * API: it validates text emission/parsing, not the analytical source
 * certificate (which was already computed before emission).
 *
 * Compares, in order: spatial primitive count, endpoints, rapid/feed role,
 * line-vs-arc kind, arc plane/center/radius/signed canonical sweep, feed
 * values, extrusion (per-segment deltas in relative mode, reconstructed
 * cumulative absolutes in absolute mode), and the complete zero-length
 * partition (dwell durations, auxiliary event deltas/feeds/positions and
 * their (sourceS, inputOrder) ordering). Unexpected extra zero-length
 * segments fail the comparison rather than being ignored.
 *
 * @param emitterOptions Optional emitter options used for the emission;
 *        when null the default precisions are assumed for feed/extrusion/
 *        dwell tolerances.
 */
inline bool emittedProgramParsesBackWithinTolerance(
    std::string_view gcode, const GCodeExport::ExportProgram& expected,
    GCodeExport::GCodeDialect dialect, double endpointTol,
    const GCodeExport::EmitterOptions* emitterOptions = nullptr) {
    using namespace GCodeExport;

    GCodeExport::EmitterOptions opts;
    if (emitterOptions) opts = *emitterOptions;
    const double feedTol =
        std::max(1e-6, 0.5 * std::pow(10.0, -opts.feedPrecision));
    const double extTol = 0.5 * std::pow(10.0, -opts.extrusionPrecision);
    const double dwellTol =
        dialect == GCodeDialect::Klipper
            ? 0.5 * std::pow(10.0, -opts.dwellMillisecondsPrecision) / 1000.0
            : 0.5 * std::pow(10.0, -opts.dwellSecondsPrecision);

    std::string text(gcode);
    if (dialect == GCodeDialect::Klipper) {
        text = canonicalizeForTetherParser(text);
    }
    auto parsed = GCode::PlanningSegmentBuilder::fromText(text);
    if (parsed.segments.empty()) return false;

    std::vector<GCode::PlanningSegment> segments = parsed.segments;
    if (text.find("; tether-export-setup-positioning") != std::string::npos &&
        !segments.empty()) {
        segments.erase(segments.begin());
    }

    // Partition into spatial moves; dwells and zero-length auxiliary moves
    // are re-collected below in parse order.
    std::vector<const GCode::PlanningSegment*> spatial;
    for (const auto& seg : segments) {
        if (seg.motionType == GCode::SegmentMotionType::Dwell) continue;
        const double len = std::hypot(
            std::hypot(seg.end[0] - seg.start[0], seg.end[1] - seg.start[1]),
            seg.end[2] - seg.start[2]);
        if (len <= 1e-9) {
            if (seg.extrusionDelta == 0.0) {
                // A zero-length non-dwell segment without extrusion is
                // never produced by the emitter: reject rather than ignore.
                return false;
            }
        } else {
            spatial.push_back(&seg);
        }
    }

    if (spatial.size() != expected.primitives.size()) return false;

    const bool hasAuxChannel = !expected.auxChannelNames.empty();
    double cumulativeE = 0.0;

    for (std::size_t i = 0; i < spatial.size(); ++i) {
        const auto& got = *spatial[i];
        const auto& want = expected.primitives[i];
        for (std::size_t d = 0; d < 3; ++d) {
            if (std::abs(got.start[d] - want.begin.unchecked(d)) >
                endpointTol) {
                return false;
            }
            if (std::abs(got.end[d] - want.end.unchecked(d)) > endpointTol) {
                return false;
            }
        }
        if (got.isRapid != (want.role == MotionRole::Rapid)) return false;
        if ((want.kind == PrimitiveKind::Line) == got.isArc()) return false;

        if (want.kind != PrimitiveKind::Line) {
            const auto wantPlane = want.plane;
            const GCode::InterpolationPlane gotPlane = got.plane;
            const bool planeOk =
                (wantPlane == ExportArcPlane::XY &&
                 gotPlane == GCode::InterpolationPlane::XY) ||
                (wantPlane == ExportArcPlane::XZ &&
                 gotPlane == GCode::InterpolationPlane::XZ) ||
                (wantPlane == ExportArcPlane::YZ &&
                 gotPlane == GCode::InterpolationPlane::YZ);
            if (!planeOk) return false;
            for (std::size_t d = 0; d < 3; ++d) {
                if (std::abs(got.center[d] - want.center.unchecked(d)) >
                    endpointTol) {
                    return false;
                }
            }
            if (std::abs(got.arcRadius - want.radiusMm) > endpointTol) {
                return false;
            }
            // The parser reports the signed canonical sweep (positive = CCW
            // in canonical (u,v) order), matching sweepRad. Full-turn
            // ambiguity cannot occur: emitted |sweep| <= 2*pi with a fixed
            // direction word.
            if (std::abs(got.arcSweep - want.sweepRad) > 1e-8) return false;
        }

        if (std::abs(got.feedRate - want.feedMmPerMin) > feedTol) return false;

        // Extrusion: relative mode compares the per-segment delta; absolute
        // mode reconstructs the cumulative commanded value.
        if (hasAuxChannel) {
            if (opts.absoluteExtrusion) {
                cumulativeE += got.extrusionDelta;
                if (want.auxEnd.size() != 1) return false;
                if (std::abs(cumulativeE - want.auxEnd[0]) > extTol) {
                    return false;
                }
            } else {
                if (want.auxBegin.size() != 1 || want.auxEnd.size() != 1) {
                    return false;
                }
                const double wantDelta = want.auxEnd[0] - want.auxBegin[0];
                if (std::abs(got.extrusionDelta - wantDelta) > extTol) {
                    return false;
                }
            }
        } else if (got.extrusionDelta != 0.0) {
            return false;
        }
    }

    // Zero-length partition: dwells and auxiliary events must match the
    // expected lists exactly, in (sourceS, inputOrder) order.
    struct ExpectedZero {
        double s = 0.0;
        std::size_t order = 0;
        bool isDwell = false;
        std::size_t index = 0;
    };
    std::vector<ExpectedZero> expectedZeros;
    expectedZeros.reserve(expected.dwells.size() + expected.auxEvents.size());
    for (std::size_t i = 0; i < expected.dwells.size(); ++i) {
        expectedZeros.push_back({expected.dwells[i].sourceS,
                                 expected.dwells[i].inputOrder, true, i});
    }
    for (std::size_t i = 0; i < expected.auxEvents.size(); ++i) {
        expectedZeros.push_back({expected.auxEvents[i].sourceS,
                                 expected.auxEvents[i].inputOrder, false, i});
    }
    std::sort(expectedZeros.begin(), expectedZeros.end(),
              [](const ExpectedZero& a, const ExpectedZero& b) {
                  if (a.s != b.s) return a.s < b.s;
                  return a.order < b.order;
              });

    // Merge parsed dwells and zero-length moves into parse order.
    struct ParsedZero {
        const GCode::PlanningSegment* seg = nullptr;
        bool isDwell = false;
    };
    std::vector<ParsedZero> parsedZeros;
    // Re-walk the segment list to preserve interleaved order.
    for (const auto& seg : segments) {
        if (seg.motionType == GCode::SegmentMotionType::Dwell) {
            parsedZeros.push_back({&seg, true});
        } else {
            const double len = std::hypot(
                std::hypot(seg.end[0] - seg.start[0], seg.end[1] - seg.start[1]),
                seg.end[2] - seg.start[2]);
            if (len <= 1e-9 && seg.extrusionDelta != 0.0) {
                parsedZeros.push_back({&seg, false});
            }
        }
    }

    if (parsedZeros.size() != expectedZeros.size()) return false;
    for (std::size_t i = 0; i < parsedZeros.size(); ++i) {
        const auto& got = *parsedZeros[i].seg;
        const auto& want = expectedZeros[i];
        if (parsedZeros[i].isDwell != want.isDwell) return false;
        if (want.isDwell) {
            const auto& dwell = expected.dwells[want.index];
            if (std::abs(got.segmentTime - dwell.durationSeconds) > dwellTol) {
                return false;
            }
            for (std::size_t d = 0; d < 3; ++d) {
                if (std::abs(got.start[d] - dwell.position.unchecked(d)) >
                    endpointTol) {
                    return false;
                }
            }
        } else {
            const auto& ev = expected.auxEvents[want.index];
            if (ev.auxDelta.size() != 1) return false;
            for (std::size_t d = 0; d < 3; ++d) {
                if (std::abs(got.end[d] - ev.position.unchecked(d)) >
                    endpointTol) {
                    return false;
                }
            }
            if (std::abs(got.extrusionDelta - ev.auxDelta[0]) > extTol) {
                return false;
            }
            if (std::abs(got.feedRate - ev.feedMmPerMin) > feedTol) return false;
        }
    }

    return true;
}

} // namespace gcode_export_test
