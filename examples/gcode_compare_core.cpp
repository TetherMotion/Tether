/**
 * @file gcode_compare_core.cpp
 * @brief Geometry/velocity comparison core (see header for the design)
 */

#include "gcode_compare_core.hpp"

#include "tether/gcode/GCodeInterpreter.hpp"
#include "tether/gcode/PlanningSegmentBuilder.hpp"
#include "tether/gcode/motion/InterpolationStrategy.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <sstream>

namespace gcode_compare {

namespace {

using GCode::PlanningSegment;

constexpr double kPi = M_PI;

/**One element of the traversal model: an exact line or arc. */
struct Elem {
    double start[3] = {0.0, 0.0, 0.0};
    double end[3] = {0.0, 0.0, 0.0};
    double center[3] = {0.0, 0.0, 0.0};
    double length = 0.0;
    double feedMmPerMin = 0.0;
    bool extruding = false;
    bool rapid = false;
    std::size_t sourceLine = 0;

    bool isArc = false;
    double radius = 0.0;
    double startAngle = 0.0;
    double sweep = 0.0;
    int u = 0, v = 1, w = 2;
};

struct TraversalModel {
    std::vector<Elem> elems;
    std::vector<double> prefix;  ///< prefix[i] = arc length before elem i
    double total = 0.0;
    double extrusionTotal = 0.0;
};

/**Position at fraction `f` ∈ [0,1] along one element. */
void evalElem(const Elem& e, double f, double out[3]) {
    f = std::clamp(f, 0.0, 1.0);
    if (e.isArc) {
        const double a = e.startAngle + e.sweep * f;
        out[e.u] = e.center[e.u] + e.radius * std::cos(a);
        out[e.v] = e.center[e.v] + e.radius * std::sin(a);
        out[e.w] = e.start[e.w] + (e.end[e.w] - e.start[e.w]) * f;
        return;
    }
    for (int k = 0; k < 3; ++k)
        out[k] = e.start[k] + (e.end[k] - e.start[k]) * f;
}

/**Position at global arc length s (clamped). */
void positionAt(const TraversalModel& m, double s, double out[3]) {
    if (m.elems.empty()) {
        out[0] = out[1] = out[2] = 0.0;
        return;
    }
    s = std::clamp(s, 0.0, m.total);
    const auto it = std::upper_bound(m.prefix.begin(), m.prefix.end(), s);
    std::size_t idx = it == m.prefix.begin()
                          ? 0
                          : static_cast<std::size_t>(it - m.prefix.begin()) - 1;
    idx = std::min(idx, m.elems.size() - 1);
    const Elem& e = m.elems[idx];
    const double local = s - m.prefix[idx];
    const double f = e.length > 1e-12 ? local / e.length : 0.0;
    evalElem(e, f, out);
}

/**Element containing global arc length s. */
const Elem& elemAt(const TraversalModel& m, double s) {
    const auto it = std::upper_bound(m.prefix.begin(), m.prefix.end(), s);
    std::size_t idx = it == m.prefix.begin()
                          ? 0
                          : static_cast<std::size_t>(it - m.prefix.begin()) - 1;
    return m.elems[std::min(idx, m.elems.size() - 1)];
}

double distanceTo(const double a[3], const double b[3], bool xyOnly) {
    const double dx = a[0] - b[0];
    const double dy = a[1] - b[1];
    if (xyOnly) return std::hypot(dx, dy);
    const double dz = a[2] - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

/**Build the traversal model from parsed segments. */
TraversalModel buildModel(const std::vector<PlanningSegment>& segments) {
    TraversalModel m;
    m.elems.reserve(segments.size());
    m.prefix.reserve(segments.size() + 1);
    double cum = 0.0;
    for (const auto& seg : segments) {
        Elem e;
        for (int k = 0; k < 3; ++k) {
            e.start[k] = seg.start[k];
            e.end[k] = seg.end[k];
            e.center[k] = seg.center[k];
        }
        e.feedMmPerMin = seg.feedRate;
        e.extruding = seg.extrusionDelta > 0.0;
        e.rapid = seg.isRapid;
        e.sourceLine = seg.sourceLineNumber > 0
                           ? static_cast<std::size_t>(seg.sourceLineNumber)
                           : 0;
        m.extrusionTotal += seg.extrusionDelta;

        const bool validArc =
            seg.isArc() && seg.arcRadius > 1e-9 && std::abs(seg.arcSweep) > 1e-9;
        if (validArc) {
            e.isArc = true;
            e.radius = seg.arcRadius;
            e.sweep = seg.arcSweep;
            GCode::InterpolationStrategy::getPlaneAxes(seg.plane, e.u, e.v, e.w);
            e.startAngle = std::atan2(seg.start[e.v] - seg.center[e.v],
                                      seg.start[e.u] - seg.center[e.u]);
            e.length = std::abs(e.sweep) * e.radius;
        } else {
            const double dx = e.end[0] - e.start[0];
            const double dy = e.end[1] - e.start[1];
            const double dz = e.end[2] - e.start[2];
            e.length = std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        m.prefix.push_back(cum);
        cum += e.length;
        m.elems.push_back(e);
    }
    m.prefix.push_back(cum);
    m.total = cum;
    return m;
}

bool parseFile(const std::string& text, std::vector<PlanningSegment>& out,
               std::string* errorOut) {
    auto result = GCode::PlanningSegmentBuilder::fromText(text);
    if (!result.error.ok() || result.segments.empty()) {
        GCode::InterpreterConfig retryConfig;
        retryConfig.stopOnError = false;
        auto retry = GCode::PlanningSegmentBuilder::fromText(text, retryConfig);
        if (!retry.segments.empty()) result = std::move(retry);
    }
    if (result.segments.empty()) {
        if (errorOut) *errorOut = "no motion segments parsed";
        return false;
    }
    out = std::move(result.segments);
    return true;
}

std::size_t countLines(const std::string& text) {
    return static_cast<std::size_t>(std::count(text.begin(), text.end(), '\n')) +
           (text.empty() ? 0u : 1u);
}

double percentile(std::vector<double> v, double q) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const double pos = q * static_cast<double>(v.size() - 1);
    const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
    const std::size_t hi = std::min(lo + 1, v.size() - 1);
    const double frac = pos - static_cast<double>(lo);
    return v[lo] * (1.0 - frac) + v[hi] * frac;
}

/**Golden-section minimization of a 1-D function on [a,b]. */
template <typename Fn>
double goldenMin(const Fn& f, double a, double b, int iters = 40) {
    constexpr double kPhi = 0.6180339887498949;
    if (!(b > a)) return a;
    double c = b - kPhi * (b - a);
    double d = a + kPhi * (b - a);
    double fc = f(c), fd = f(d);
    for (int i = 0; i < iters; ++i) {
        if (fc < fd) {
            b = d; d = c; fd = fc;
            c = b - kPhi * (b - a);
            fc = f(c);
        } else {
            a = c; c = d; fc = fd;
            d = a + kPhi * (b - a);
            fd = f(d);
        }
    }
    return 0.5 * (a + b);
}

} // namespace

CompareResult compare(const std::string& refText, const std::string& candText,
                      const CompareOptions& opts, std::string* errorOut) {
    CompareResult result;
    result.linesRef = countLines(refText);
    result.linesCand = countLines(candText);

    std::vector<PlanningSegment> refSegs, candSegs;
    std::string err;
    if (!parseFile(refText, refSegs, &err)) {
        if (errorOut) *errorOut = "reference: " + err;
        return result;
    }
    if (!parseFile(candText, candSegs, &err)) {
        if (errorOut) *errorOut = "candidate: " + err;
        return result;
    }

    const TraversalModel ref = buildModel(refSegs);
    const TraversalModel cand = buildModel(candSegs);
    result.elemsRef = ref.elems.size();
    result.elemsCand = cand.elems.size();
    result.pathLengthRef = ref.total;
    result.pathLengthCand = cand.total;
    result.lengthRatio = ref.total > 1e-12 ? cand.total / ref.total : 0.0;
    result.extrusionRef = ref.extrusionTotal;
    result.extrusionCand = cand.extrusionTotal;
    result.extrusionDiff = cand.extrusionTotal - ref.extrusionTotal;

    const double step = std::max(opts.sampleStepMm, 1e-6);
    const double totalRef = ref.total;
    if (totalRef <= 1e-12) {
        if (errorOut) *errorOut = "reference path has zero length";
        return result;
    }

    // ── Monotone two-cursor matching ─────────────────────────────────────
    std::vector<double> distances;
    distances.reserve(static_cast<std::size_t>(totalRef / step) + 2);
    double cursorB = 0.0;

    const std::size_t nSamples =
        static_cast<std::size_t>(std::floor(totalRef / step)) + 1;
    result.samples.reserve(nSamples);

    for (std::size_t i = 0; i < nSamples; ++i) {
        const double s = std::min(totalRef, step * static_cast<double>(i));
        double p[3];
        positionAt(ref, s, p);

        // Advance the candidate cursor while the distance keeps improving,
        // bounded by the lookahead guard.
        double best[3];
        positionAt(cand, cursorB, best);
        double bestDist = distanceTo(p, best, opts.xyOnly);
        double advanced = 0.0;
        while (advanced < opts.maxLookaheadMm) {
            const double next = cursorB + step;
            if (next > cand.total) break;
            double q[3];
            positionAt(cand, next, q);
            const double d = distanceTo(p, q, opts.xyOnly);
            if (d < bestDist) {
                bestDist = d;
                cursorB = next;
                advanced += step;
            } else {
                break;
            }
        }
        if (advanced >= opts.maxLookaheadMm) ++result.lookaheadTriggered;

        // Local golden-section refinement around the cursor.
        const double lo = std::max(0.0, cursorB - step);
        const double hi = std::min(cand.total, cursorB + step);
        const double sStar = goldenMin(
            [&](double x) {
                double q[3];
                positionAt(cand, x, q);
                return distanceTo(p, q, opts.xyOnly);
            },
            lo, hi);
        double q[3];
        positionAt(cand, sStar, q);
        const double dStar = distanceTo(p, q, opts.xyOnly);
        if (dStar < bestDist) {
            bestDist = dStar;
            cursorB = sStar;
            best[0] = q[0];
            best[1] = q[1];
            best[2] = q[2];
        }

        const Elem& refElem = elemAt(ref, s);
        const Elem& candElem = elemAt(cand, cursorB);
        if (opts.skipTravel && !refElem.extruding) continue;

        Sample smp;
        smp.sRef = s;
        smp.sCand = cursorB;
        smp.xRef = p[0]; smp.yRef = p[1]; smp.zRef = p[2];
        smp.xCand = best[0]; smp.yCand = best[1]; smp.zCand = best[2];
        smp.distMm = bestDist;
        smp.feedRef = refElem.feedMmPerMin;
        smp.feedCand = candElem.feedMmPerMin;
        smp.extruding = refElem.extruding && candElem.extruding;
        smp.refLine = refElem.sourceLine;
        smp.candLine = candElem.sourceLine;
        const double hiFeed = std::max(smp.feedRef, smp.feedCand);
        smp.relDiff = hiFeed > 0.0
                          ? std::abs(smp.feedRef - smp.feedCand) / hiFeed
                          : 0.0;
        result.samples.push_back(smp);
        distances.push_back(bestDist);
    }

    // ── Geometry statistics ──────────────────────────────────────────────
    GeometryStats& g = result.geometry;
    g.samples = distances.size();
    if (g.samples > 0) {
        double sum = 0.0, sumSq = 0.0;
        for (const Sample& smp : result.samples) {
            sum += smp.distMm;
            sumSq += smp.distMm * smp.distMm;
            if (smp.distMm > g.max) {
                g.max = smp.distMm;
                g.maxAtS = smp.sRef;
                g.maxX = smp.xRef;
                g.maxY = smp.yRef;
                g.maxZ = smp.zRef;
                g.maxRefLine = smp.refLine;
                g.maxCandLine = smp.candLine;
            }
        }
        g.mean = sum / static_cast<double>(g.samples);
        g.rms = std::sqrt(sumSq / static_cast<double>(g.samples));
        g.p95 = percentile(distances, 0.95);
        g.p99 = percentile(distances, 0.99);
    }

    // ── Velocity statistics ──────────────────────────────────────────────
    VelocityStats& v = result.velocity;
    std::vector<Mismatch> allMismatches;
    for (const Sample& smp : result.samples) {
        if (!smp.extruding) continue;
        ++v.compared;
        if (smp.relDiff > v.maxRelDiff) {
            v.maxRelDiff = smp.relDiff;
            v.maxRelDiffAtS = smp.sRef;
            v.feedRefAtMax = smp.feedRef;
            v.feedCandAtMax = smp.feedCand;
            v.maxRefLine = smp.refLine;
            v.maxCandLine = smp.candLine;
        }
        if (smp.relDiff > opts.feedRelTol) {
            ++v.mismatches;
            Mismatch mm;
            mm.sRef = smp.sRef;
            mm.feedRef = smp.feedRef;
            mm.feedCand = smp.feedCand;
            mm.relDiff = smp.relDiff;
            mm.refLine = smp.refLine;
            mm.candLine = smp.candLine;
            allMismatches.push_back(mm);
        }
    }
    v.mismatchFrac = v.compared > 0
                         ? static_cast<double>(v.mismatches) /
                               static_cast<double>(v.compared)
                         : 0.0;
    std::sort(allMismatches.begin(), allMismatches.end(),
              [](const Mismatch& a, const Mismatch& b) {
                  return a.relDiff > b.relDiff;
              });
    for (std::size_t i = 0; i < std::min<std::size_t>(5, allMismatches.size());
         ++i)
        result.topMismatches.push_back(allMismatches[i]);

    // ── Verdict ──────────────────────────────────────────────────────────
    result.geometryOk = g.samples > 0 && g.max <= opts.geomTolMm;
    result.feedOk = v.mismatchFrac <= opts.maxFeedMismatchFrac;
    result.pass = result.geometryOk && result.feedOk;
    return result;
}

std::string formatReport(const CompareResult& r, const CompareOptions& opts) {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(4);

    os << "gcode_compare report\n";
    os << "====================\n";
    os << "reference: " << r.referencePath << "  (" << r.linesRef
       << " lines, " << r.elemsRef << " elements)\n";
    os << "candidate: " << r.candidatePath << "  (" << r.linesCand
       << " lines, " << r.elemsCand << " elements)\n\n";

    os << "[geometry]\n";
    os << "samples: " << r.geometry.samples << "  step: " << opts.sampleStepMm
       << "mm\n";
    os << "max:  " << r.geometry.max << " mm   at s=" << r.geometry.maxAtS
       << " mm, pos=(" << r.geometry.maxX << "," << r.geometry.maxY << ","
       << r.geometry.maxZ << "), ref line " << r.geometry.maxRefLine
       << "\n";
    os << "mean: " << r.geometry.mean << " mm   rms: " << r.geometry.rms
       << " mm   p95: " << r.geometry.p95 << " mm   p99: " << r.geometry.p99
       << " mm\n\n";

    os << "[velocities]\n";
    os << "extrusion samples compared: " << r.velocity.compared << "\n";
    os.precision(3);
    os << "max relDiff: " << (r.velocity.maxRelDiff * 100.0) << "%   at s="
       << r.velocity.maxRelDiffAtS << ", ref feed " << r.velocity.feedRefAtMax
       << " mm/min (line " << r.velocity.maxRefLine << "), cand feed "
       << r.velocity.feedCandAtMax << " mm/min\n";
    os.precision(4);
    os << "mismatches above " << opts.feedRelTol << ": "
       << r.velocity.mismatches << " (" << (r.velocity.mismatchFrac * 100.0)
       << "%)\n";
    os << "top mismatches:\n";
    for (const auto& m : r.topMismatches) {
        os.precision(3);
        os << "  s=" << m.sRef << " ref=" << m.feedRef << " cand="
           << m.feedCand << " relDiff=" << (m.relDiff * 100.0)
           << "% refline=" << m.refLine << " candline=" << m.candLine << "\n";
        os.precision(4);
    }
    os << "\n";

    os << "[totals]\n";
    os << "path length: ref " << r.pathLengthRef << " mm, cand "
       << r.pathLengthCand << " mm, ratio " << r.lengthRatio << "\n";
    os.precision(4);
    const double extPct = r.extrusionRef > 1e-12
                              ? 100.0 * r.extrusionDiff / r.extrusionRef
                              : 0.0;
    os << "extrusion total: ref " << r.extrusionRef << " mm, cand "
       << r.extrusionCand << " mm, diff " << r.extrusionDiff << " mm ("
       << extPct << "%)\n\n";

    os << "verdict: " << (r.pass ? "PASS" : "FAIL") << "\n";
    os << "  geometry: max " << r.geometry.max << " <= tol " << opts.geomTolMm
       << " : " << (r.geometryOk ? "ok" : "FAIL") << "\n";
    os.precision(3);
    os << "  feed mismatches: " << (r.velocity.mismatchFrac * 100.0)
       << "% <= " << (opts.maxFeedMismatchFrac * 100.0) << "% : "
       << (r.feedOk ? "ok" : "FAIL") << "\n";
    return os.str();
}

bool writeCsv(const CompareResult& r, const std::string& path) {
    std::ofstream out(path);
    if (!out) return false;
    out << "s_ref_mm,x_ref,y_ref,z_ref,x_cand,y_cand,z_cand,dist_mm,"
           "feed_ref,feed_cand,rel_diff,extruding\n";
    for (const auto& s : r.samples) {
        out << s.sRef << ',' << s.xRef << ',' << s.yRef << ',' << s.zRef << ','
            << s.xCand << ',' << s.yCand << ',' << s.zCand << ',' << s.distMm
            << ',' << s.feedRef << ',' << s.feedCand << ',' << s.relDiff << ','
            << (s.extruding ? 1 : 0) << '\n';
    }
    return static_cast<bool>(out);
}

bool writeSvg(const CompareResult& r, const std::string& path) {
    if (r.samples.empty()) return false;

    double minX = std::numeric_limits<double>::infinity();
    double minY = minX, maxX = -minX, maxY = -minX;
    for (const auto& s : r.samples) {
        minX = std::min({minX, s.xRef, s.xCand});
        minY = std::min({minY, s.yRef, s.yCand});
        maxX = std::max({maxX, s.xRef, s.xCand});
        maxY = std::max({maxY, s.yRef, s.yCand});
    }
    const double w = std::max(maxX - minX, 1e-6);
    const double h = std::max(maxY - minY, 1e-6);
    const double scale = 1000.0 / std::max(w, h);
    const double maxDist = std::max(r.geometry.max, 1e-9);

    std::ofstream out(path);
    if (!out) return false;
    out << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"1020\" "
           "height=\"1020\" viewBox=\"-10 -10 1020 1020\">\n";
    out << "<rect x=\"-10\" y=\"-10\" width=\"1020\" height=\"1020\" "
           "fill=\"white\"/>\n";
    out << "<g transform=\"translate(0,1010) scale(" << scale << ","
        << -scale << ")\">\n";

    // Reference polyline (gray).
    out << "<polyline fill=\"none\" stroke=\"#bbbbbb\" stroke-width=\""
        << (0.6 / scale) << "\" points=\"";
    for (const auto& s : r.samples)
        out << (s.xRef - minX) << ',' << (s.yRef - minY) << ' ';
    out << "\"/>\n";

    // Candidate deviation heat map: green → red.
    for (const auto& s : r.samples) {
        const double t = std::clamp(s.distMm / maxDist, 0.0, 1.0);
        const int rr = static_cast<int>(255.0 * t);
        const int gg = static_cast<int>(200.0 * (1.0 - t));
        out << "<circle cx=\"" << (s.xCand - minX) << "\" cy=\""
            << (s.yCand - minY) << "\" r=\"" << (0.4 / scale)
            << "\" fill=\"rgb(" << rr << ',' << gg << ",0)\"/>\n";
    }
    out << "</g>\n</svg>\n";
    return static_cast<bool>(out);
}

} // namespace gcode_compare
