/**
 * @file GCodeOptimalCompressor.cpp
 * @brief Certified count-optimal / greedy-continuous G-code compressor.
 */

#include "tether/export/GCodeOptimalCompressor.hpp"

#include "tether/export/GCodeExecutionModel.hpp"
#include "tether/export/GCodePathInterval.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace GCodeExport {

namespace {

using tether::motion::PiecewiseNurbsPath;
using tether::motion::RVec;

constexpr double kSnapToleranceMm = 1e-9;

struct Node {
    double s = 0.0;
    std::size_t id = 0;
    bool pieceBoundary = false;
    bool roleBreak = false;
    bool dwell = false;
    bool aux = false;
    bool hard = false;

    bool forcedBreak() const { return roleBreak || dwell || aux || hard; }
};

struct Group {
    std::size_t start = 0; // node index (sorted order)
    std::size_t end = 0;
};

struct Cost {
    bool valid = false;
    std::uint64_t blocks = 0;
    double executionCost = 0.0;
    double geometricCost = 0.0;
};

bool betterCost(const Cost& a, const Cost& b, bool useExecutionTieBreak) {
    if (a.valid != b.valid) return a.valid;
    if (a.blocks != b.blocks) return a.blocks < b.blocks;
    if (useExecutionTieBreak &&
        std::abs(a.executionCost - b.executionCost) > 1e-12) {
        return a.executionCost < b.executionCost;
    }
    if (std::abs(a.geometricCost - b.geometricCost) > 1e-12) {
        return a.geometricCost < b.geometricCost;
    }
    return false;
}

Cost addCost(const Cost& a, const Cost& b) {
    Cost c;
    c.valid = a.valid && b.valid;
    c.blocks = a.blocks + b.blocks;
    c.executionCost = a.executionCost + b.executionCost;
    c.geometricCost = a.geometricCost + b.geometricCost;
    return c;
}

struct CandType {
    PrimitiveKind kind = PrimitiveKind::Line;
    ExportArcPlane plane = ExportArcPlane::XY;
    bool ccw = true;

    int code() const {
        if (kind == PrimitiveKind::Line) return 0;
        int planeIdx = plane == ExportArcPlane::XY
                           ? 0
                           : (plane == ExportArcPlane::XZ ? 1 : 2);
        return 1 + planeIdx * 2 + (ccw ? 0 : 1);
    }
};

struct Context {
    const PiecewiseNurbsPath* path = nullptr;
    const CompressionOptions* options = nullptr;
    const PrimitiveFitter* fitter = nullptr;
    std::size_t dim = 0;

    // Positions of the current group's nodes in arc-length order. Enables
    // the cheap exact interior-node prune in getFit: every node position
    // lies on the source path, so a node farther than tolerance from the
    // candidate shape proves the candidate infeasible — most of the
    // O(M^2) candidate pairs in the DP are rejected by scanning a few
    // node positions instead of paying a full certification.
    const std::vector<RVec>* groupPos = nullptr;

    std::map<std::tuple<std::size_t, std::size_t, int>, FitResult> cache;
    CompressionStats* stats = nullptr;
    bool exceeded = false;
    std::size_t interiorNodePrunes = 0;
    std::vector<RVec> pruneScratch;  // reused interior-position buffer
};

std::vector<CandType> candidateTypes(const CompressionOptions& options,
                                     MotionRole role, std::size_t dim) {
    std::vector<CandType> types;
    std::vector<CandType> arcTypes;
    if (options.primitiveSet == PrimitiveSet::LinesAndArcs &&
        role == MotionRole::Feed) {
        std::vector<ExportArcPlane> planes;
        planes.push_back(ExportArcPlane::XY);
        if (dim == 3) {
            planes.push_back(ExportArcPlane::XZ);
            planes.push_back(ExportArcPlane::YZ);
        }
        for (ExportArcPlane plane : planes) {
            arcTypes.push_back({PrimitiveKind::ArcCCW, plane, true});
            arcTypes.push_back({PrimitiveKind::ArcCW, plane, false});
        }
    }
    const CandType line{PrimitiveKind::Line, ExportArcPlane::XY, true};
    if (options.preferLineOnEqualCost) {
        types.push_back(line);
        for (const auto& t : arcTypes) types.push_back(t);
    } else {
        for (const auto& t : arcTypes) types.push_back(t);
        types.push_back(line);
    }
    return types;
}

struct PlaneAxesForPrune {
    std::size_t u;
    std::size_t v;
};

PlaneAxesForPrune prunePlaneAxes(ExportArcPlane plane) {
    switch (plane) {
        case ExportArcPlane::XY: return {0, 1};
        case ExportArcPlane::XZ: return {2, 0};
        case ExportArcPlane::YZ: return {1, 2};
    }
    return {0, 1};
}

// Conservative, provably-impossible prune: a fixed-end circle through two
// points has radius >= |chord|/2, so any chord longer than twice the radius
// cap cannot be represented by an arc in the declared family.
bool arcChordWithinRadiusCap(const PiecewiseNurbsPath& path, double s0,
                             double s1, ExportArcPlane plane,
                             double maxRadiusMm) {
    const auto ax = prunePlaneAxes(plane);
    const auto a = path.evaluatePosition(s0);
    const auto b = path.evaluatePosition(s1);
    const double chord = std::hypot(b.unchecked(ax.u) - a.unchecked(ax.u),
                                    b.unchecked(ax.v) - a.unchecked(ax.v));
    return chord <= 2.0 * maxRadiusMm * (1.0 + 1e-12);
}

// ---------------------------------------------------------------------------
// Gribov-style FW/BW reach bounds (arXiv:1811.05659, performance only).
//
// For each node i, fwSeg[i] is a certified UPPER bound on the farthest node
// index reachable by a line, and bwSeg[k] a certified LOWER bound on feasible
// start indices for endpoint k; fwArc/bwArc are the same per arc plane.
// The bounds are computed from necessary conditions only (a subset of the
// interior vertices must lie within tolerance), so they may overestimate
// reach but must never exclude a feasible candidate. When in doubt the bound
// is left open (no pruning).
// ---------------------------------------------------------------------------

struct ReachBounds {
    bool active = false;
    std::vector<int> fwSeg;
    std::vector<int> bwSeg;
    // Indexed by arc-plane slot 0=XY,1=XZ,2=YZ; empty when no arc candidates.
    std::vector<std::vector<int>> fwArc;
    std::vector<std::vector<int>> bwArc;
};

int arcPlaneSlot(ExportArcPlane plane) {
    switch (plane) {
        case ExportArcPlane::XY: return 0;
        case ExportArcPlane::XZ: return 1;
        case ExportArcPlane::YZ: return 2;
    }
    return 0;
}

ExportArcPlane slotPlane(int slot) {
    switch (slot) {
        case 1: return ExportArcPlane::XZ;
        case 2: return ExportArcPlane::YZ;
        default: return ExportArcPlane::XY;
    }
}

// Collect up to maxKeep interior node indices of (i,k), always including the
// nodes adjacent to the endpoints and spreading the rest evenly. Fewer than
// maxKeep are returned when the interval is short. Output is sorted unique.
void interiorSubsetIndices(int i, int k, std::size_t maxKeep,
                           std::vector<int>& out) {
    out.clear();
    const int v = k - i - 1;
    if (v <= 0) return;
    if (static_cast<std::size_t>(v) <= maxKeep) {
        for (int j = i + 1; j < k; ++j) out.push_back(j);
        return;
    }
    out.push_back(i + 1);
    out.push_back(k - 1);
    // Evenly spaced interior checkpoints between the adjacent nodes.
    const std::size_t extra = maxKeep > 2 ? maxKeep - 2 : 0;
    for (std::size_t t = 0; t < extra; ++t) {
        const double f = static_cast<double>(t + 1) /
                         static_cast<double>(extra + 1);
        int j = i + 1 + static_cast<int>(f * (v - 1));
        j = std::clamp(j, i + 2, k - 2);
        if (out.empty() || j != out.back()) out.push_back(j);
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
}

ReachBounds computeReachBounds(
    const PiecewiseNurbsPath& path, const std::vector<Node>& nds,
    const Group& g, std::size_t M, const std::vector<CandType>& types,
    const CompressionOptions& options, const PrimitiveFitter& fitter,
    std::size_t dim) {
    ReachBounds rb;

    std::vector<std::size_t> meas;
    for (std::size_t d = 0; d < 3 && d < dim; ++d) {
        if (options.errorAxes[d]) meas.push_back(d);
    }
    if (meas.empty() || M < 2) return rb;

    const double geoTol = options.toleranceMm - options.textEmissionMarginMm;
    // Slightly inflated probe tolerance: pruning must only fire when
    // infeasibility is certain, so cover last-ulp discrepancies between the
    // probe distance and the certificate's internal bounds.
    const double eps =
        (geoTol - options.certificateSafetyMarginMm) / (1.0 + 1e-12);
    if (!(eps > 0.0)) return rb;
    const double epsProbe = eps * (1.0 + 1e-9) + 1e-12;

    bool needArc[3] = {false, false, false};
    bool needLine = false;
    for (const CandType& t : types) {
        if (t.kind == PrimitiveKind::Line) {
            needLine = true;
        } else {
            needArc[arcPlaneSlot(t.plane)] = true;
        }
    }

    std::vector<RVec> pos(M);
    for (std::size_t j = 0; j < M; ++j) {
        pos[j] = path.evaluatePosition(nds[g.start + j].s);
    }

    rb.active = true;
    rb.fwSeg.assign(M, -1);
    rb.bwSeg.assign(M, static_cast<int>(M));
    rb.fwArc.resize(3);
    rb.bwArc.resize(3);
    for (int p = 0; p < 3; ++p) {
        if (needArc[p]) {
            rb.fwArc[p].assign(M, -1);
            rb.bwArc[p].assign(M, static_cast<int>(M));
        }
    }

    // Unit direction + length of segment (i,k) in the measured subspace.
    auto segFrame = [&](int i, int k, double& L, std::vector<double>& e) {
        L = 0.0;
        for (std::size_t d : meas) {
            const double dd = pos[static_cast<std::size_t>(k)].unchecked(d) -
                              pos[static_cast<std::size_t>(i)].unchecked(d);
            L += dd * dd;
        }
        L = std::sqrt(L);
        e.assign(meas.size(), 0.0);
        if (L > 0.0) {
            for (std::size_t t = 0; t < meas.size(); ++t) {
                e[t] = (pos[static_cast<std::size_t>(k)].unchecked(meas[t]) -
                        pos[static_cast<std::size_t>(i)].unchecked(meas[t])) /
                       L;
            }
        }
    };

    // Clamped point-to-segment distance in the measured subspace; mirrors
    // the certifier's finiteSegmentDistance.
    auto segDist = [&](const RVec& C, const RVec& P0, const RVec& P1,
                       const std::vector<double>& e, double L) {
        if (!(L > 0.0)) {
            double s = 0.0;
            for (std::size_t d : meas) {
                const double x = C.unchecked(d) - P0.unchecked(d);
                s += x * x;
            }
            return std::sqrt(std::max(0.0, s));
        }
        double q = 0.0;
        for (std::size_t t = 0; t < meas.size(); ++t) {
            q += e[t] * (C.unchecked(meas[t]) - P0.unchecked(meas[t]));
        }
        if (q <= 0.0) {
            double s = 0.0;
            for (std::size_t d : meas) {
                const double x = C.unchecked(d) - P0.unchecked(d);
                s += x * x;
            }
            return std::sqrt(std::max(0.0, s));
        }
        if (q >= L) {
            double s = 0.0;
            for (std::size_t d : meas) {
                const double x = C.unchecked(d) - P1.unchecked(d);
                s += x * x;
            }
            return std::sqrt(std::max(0.0, s));
        }
        double g0 = 0.0;
        for (std::size_t d : meas) {
            const double x = C.unchecked(d) - P0.unchecked(d);
            g0 += x * x;
        }
        return std::sqrt(std::max(0.0, g0 - q * q));
    };

    std::vector<int> subset;
    std::vector<double> edir;
    std::vector<RVec> subsetPos;
    constexpr std::size_t kSegSubset = 24;
    constexpr std::size_t kArcSubset = 6;

    for (std::size_t i = 0; i + 1 < M; ++i) {
        for (std::size_t k = i + 1; k < M; ++k) {
            const int ii = static_cast<int>(i);
            const int kk = static_cast<int>(k);

            if (needLine) {
                double L = 0.0;
                segFrame(ii, kk, L, edir);
                bool ok = true;
                if (L > 0.0) {
                    interiorSubsetIndices(ii, kk, kSegSubset, subset);
                    for (int j : subset) {
                        if (segDist(pos[static_cast<std::size_t>(j)],
                                    pos[i], pos[k], edir, L) > epsProbe) {
                            ok = false;
                            break;
                        }
                    }
                }
                if (ok) {
                    rb.fwSeg[i] = std::max(rb.fwSeg[i], static_cast<int>(k));
                    rb.bwSeg[k] = std::min(rb.bwSeg[k], ii);
                }
            }

            if (needArc[0] || needArc[1] || needArc[2]) {
                interiorSubsetIndices(ii, kk, kArcSubset, subset);
                subsetPos.clear();
                for (int j : subset) subsetPos.push_back(pos[static_cast<std::size_t>(j)]);
                for (int p = 0; p < 3; ++p) {
                    if (!needArc[p]) continue;
                    if (fitter.arcVertexAnnulusFeasible(
                            pos[i], pos[k], slotPlane(p), subsetPos)) {
                        rb.fwArc[p][i] =
                            std::max(rb.fwArc[p][i], static_cast<int>(k));
                        rb.bwArc[p][k] =
                            std::min(rb.bwArc[p][k], ii);
                    }
                }
            }
        }
    }
    return rb;
}

// Cheap exact prune shared by all candidate types: every interior node
// position lies on the source path, so any node farther than the
// (inflated) tolerance from the candidate shape proves infeasibility.
// This never rejects a feasible candidate; it only avoids paying a full
// certification for the vast majority of DP pairs.
FitResult provenInfeasible(const char* reason) {
    FitResult pruned;
    pruned.failureReason = reason;
    return pruned;
}

FitResult getFit(Context& ctx, const Node& a, const Node& b,
                 const CandType& type, int iLocal = -1, int kLocal = -1) {
    const auto key = std::make_tuple(a.id, b.id, type.code());
    auto it = ctx.cache.find(key);
    if (it != ctx.cache.end()) {
        ++ctx.stats->certificateCacheHits;
        return it->second;
    }

    if (type.kind != PrimitiveKind::Line &&
        !arcChordWithinRadiusCap(*ctx.path, a.s, b.s, type.plane,
                                 ctx.options->maxArcRadiusMm)) {
        FitResult pruned = provenInfeasible("ArcChordExceedsRadiusCap");
        ctx.cache.emplace(key, pruned);
        return pruned;
    }

    // Interior-node prune. For line candidates the check is direct
    // point-to-chord distance. Arc candidates go through the fitter's
    // vertex-annulus feasibility test, the same necessary condition the
    // reach bounds use — but evaluated over all interior nodes rather
    // than a subset, so most arc candidates die here too.
    if (ctx.groupPos != nullptr && iLocal >= 0 && kLocal > iLocal + 1) {
        const std::vector<RVec>& pos = *ctx.groupPos;
        const double geoTol =
            ctx.options->toleranceMm - ctx.options->textEmissionMarginMm;
        const double eps =
            (geoTol - ctx.options->certificateSafetyMarginMm) / (1.0 + 1e-12);
        if (eps > 0.0) {
            const double epsProbe = eps * (1.0 + 1e-9) + 1e-12;
            const RVec& p0 = pos[static_cast<std::size_t>(iLocal)];
            const RVec& p1 = pos[static_cast<std::size_t>(kLocal)];
            if (type.kind == PrimitiveKind::Line) {
                // Chord frame in the measured subspace.
                double len2 = 0.0;
                std::size_t axes = 0;
                for (std::size_t d = 0; d < 3 && d < ctx.dim; ++d) {
                    if (!ctx.options->errorAxes[d]) continue;
                    ++axes;
                    const double dd = p1.unchecked(d) - p0.unchecked(d);
                    len2 += dd * dd;
                }
                bool violated = false;
                if (axes > 0) {
                    for (int j = iLocal + 1; j < kLocal && !violated; ++j) {
                        const RVec& pj = pos[static_cast<std::size_t>(j)];
                        double dist2 = 0.0;
                        if (len2 > 0.0) {
                            double t = 0.0;
                            for (std::size_t d = 0; d < 3 && d < ctx.dim; ++d) {
                                if (!ctx.options->errorAxes[d]) continue;
                                t += (pj.unchecked(d) - p0.unchecked(d)) *
                                     (p1.unchecked(d) - p0.unchecked(d));
                            }
                            t = std::clamp(t / len2, 0.0, 1.0);
                            for (std::size_t d = 0; d < 3 && d < ctx.dim; ++d) {
                                if (!ctx.options->errorAxes[d]) continue;
                                const double proj =
                                    p0.unchecked(d) +
                                    t * (p1.unchecked(d) - p0.unchecked(d));
                                const double diff = pj.unchecked(d) - proj;
                                dist2 += diff * diff;
                            }
                        } else {
                            for (std::size_t d = 0; d < 3 && d < ctx.dim; ++d) {
                                if (!ctx.options->errorAxes[d]) continue;
                                const double diff =
                                    pj.unchecked(d) - p0.unchecked(d);
                                dist2 += diff * diff;
                            }
                        }
                        if (dist2 > epsProbe * epsProbe) violated = true;
                    }
                }
                if (violated) {
                    ++ctx.interiorNodePrunes;
                    FitResult pruned =
                        provenInfeasible("InteriorNodeBeyondTolerance");
                    ctx.cache.emplace(key, pruned);
                    return pruned;
                }
            } else {
                // Arc candidate: vertex-annulus feasibility over all
                // interior node positions. Same necessary condition the
                // reach bounds use, but not restricted to a subset.
                ctx.pruneScratch.clear();
                ctx.pruneScratch.reserve(
                    static_cast<std::size_t>(kLocal - iLocal - 1));
                for (int j = iLocal + 1; j < kLocal; ++j) {
                    ctx.pruneScratch.push_back(
                        pos[static_cast<std::size_t>(j)]);
                }
                if (!ctx.fitter->arcVertexAnnulusFeasible(
                        p0, p1, type.plane, ctx.pruneScratch)) {
                    ++ctx.interiorNodePrunes;
                    FitResult pruned =
                        provenInfeasible("ArcInteriorNodeAnnulusInfeasible");
                    ctx.cache.emplace(key, pruned);
                    return pruned;
                }
            }
        }
    }

    // Conservative forward-reach prune for lines: a real source point
    // (the interval midpoint) farther than the emission-reserved tolerance
    // from the candidate segment proves the candidate infeasible. Only
    // provably impossible candidates are skipped.
    if (type.kind == PrimitiveKind::Line) {
        const double geoTol =
            ctx.options->toleranceMm - ctx.options->textEmissionMarginMm;
        const auto p0 = ctx.path->evaluatePosition(a.s);
        const auto p1 = ctx.path->evaluatePosition(b.s);
        const auto pm = ctx.path->evaluatePosition(0.5 * (a.s + b.s));
        std::size_t axes = 0;
        double len2 = 0.0;
        for (std::size_t d = 0; d < 3 && d < ctx.dim; ++d) {
            if (!ctx.options->errorAxes[d]) continue;
            ++axes;
            const double dd = p1.unchecked(d) - p0.unchecked(d);
            len2 += dd * dd;
        }
        if (axes > 0 && len2 > 0.0) {
            double t = 0.0;
            for (std::size_t d = 0; d < 3 && d < ctx.dim; ++d) {
                if (!ctx.options->errorAxes[d]) continue;
                t += (pm.unchecked(d) - p0.unchecked(d)) *
                     (p1.unchecked(d) - p0.unchecked(d));
            }
            t = std::clamp(t / len2, 0.0, 1.0);
            double dist2 = 0.0;
            for (std::size_t d = 0; d < 3 && d < ctx.dim; ++d) {
                if (!ctx.options->errorAxes[d]) continue;
                const double proj =
                    p0.unchecked(d) + t * (p1.unchecked(d) - p0.unchecked(d));
                const double diff = pm.unchecked(d) - proj;
                dist2 += diff * diff;
            }
            if (std::sqrt(dist2) > geoTol) {
                FitResult pruned;
                pruned.failureReason = "LineMidpointNecessaryCondition";
                ctx.cache.emplace(key, pruned);
                return pruned;
            }
        }
    }

    if (ctx.stats->candidateEvaluations >= ctx.options->maxCandidateEvaluations) {
        ctx.exceeded = true;
        return FitResult{};
    }

    FitResult result;
    try {
        PathIntervalView interval(*ctx.path, a.s, b.s);
        if (type.kind == PrimitiveKind::Line) {
            ++ctx.stats->candidateEvaluations;
            ++ctx.stats->lineCandidateEvaluations;
            result = ctx.fitter->fitLine(interval);
        } else {
            ++ctx.stats->candidateEvaluations;
            ++ctx.stats->arcCandidateEvaluations;
            result = ctx.fitter->fitArc(interval, type.plane, type.ccw);
        }
    } catch (const std::exception& e) {
        result = FitResult{};
        result.failureReason = e.what();
    }

    if (result.success) {
        result.primitive.geometricCost =
            result.primitive.certificate.upperMm *
            result.primitive.certificate.upperMm *
            result.primitive.lengthMm();
    }

    ctx.cache.emplace(key, result);
    return result;
}

MotionRole roleOfPiece(const PiecewiseNurbsPath& path,
                       const ExportInputMetadata& metadata, std::size_t piece) {
    if (metadata.pieceRoles.empty()) return MotionRole::Feed;
    return metadata.pieceRoles[piece];
}

std::size_t measuredAxisCount(std::size_t dim,
                              const std::array<bool, 3>& axes) {
    std::size_t n = 0;
    for (std::size_t i = 0; i < 3 && i < dim; ++i) {
        if (axes[i]) ++n;
    }
    return n;
}

bool pieceGeometryValid(const tether::motion::NurbsCurve& piece) {
    for (const auto& cp : piece.controlPoints()) {
        for (std::size_t i = 0; i < cp.dim(); ++i) {
            if (!std::isfinite(cp.unchecked(i))) return false;
        }
    }
    for (double w : piece.weights()) {
        if (!std::isfinite(w) || w <= 0.0) return false;
    }
    return std::isfinite(piece.length()) && piece.length() > 0.0;
}

} // namespace

FarthestReach farthestReachFrom(
    const PiecewiseNurbsPath& path, double startS, double groupEndS,
    MotionRole role, const CompressionOptions& options,
    const PrimitiveFitter& fitter) {
    FarthestReach result;
    const std::size_t dim = path.dim();
    const std::vector<CandType> types =
        candidateTypes(options, role, dim);

    double bestEnd = startS;
    const double firstStep = startS + std::min(
        options.continuousEndpointToleranceMm,
        (groupEndS - startS) / 2.0);

    auto tryFit = [&](const CandType& type, double end) {
        FitResult r;
        try {
            PathIntervalView iv(path, startS, end);
            r = (type.kind == PrimitiveKind::Line)
                    ? fitter.fitLine(iv)
                    : fitter.fitArc(iv, type.plane, type.ccw);
        } catch (...) {
            r = FitResult{};
        }
        return r.success;
    };

    for (const CandType& type : types) {
        if (tryFit(type, groupEndS)) {
            if (groupEndS > bestEnd) bestEnd = groupEndS;
            continue;
        }
        // Shrink until a feasible endpoint is bracketed, then bisect the
        // feasibility boundary down to the endpoint tolerance.
        double probe = firstStep;
        double lo = 0.0;
        bool loSet = false;
        for (int t = 0; t < 32; ++t) {
            if (tryFit(type, probe)) {
                lo = probe;
                loSet = true;
                break;
            }
            probe = startS + (probe - startS) * 0.5;
            if (!(probe > startS)) break;
        }
        if (!loSet) continue;
        double hi = groupEndS;
        for (int it = 0; it < 50 &&
                        (hi - lo) > options.continuousEndpointToleranceMm;
             ++it) {
            const double mid = 0.5 * (lo + hi);
            if (tryFit(type, mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        if (lo > bestEnd) bestEnd = lo;
    }

    result.endS = bestEnd;
    result.found = bestEnd > startS;
    return result;
}

GCodeOptimalCompressor::GCodeOptimalCompressor(CompressionOptions options)
    : options_(std::move(options)), fitter_(options_) {}

CompressionResult GCodeOptimalCompressor::compress(
    const PiecewiseNurbsPath& path,
    const ExportInputMetadata& metadata) const {
    CompressionResult result;

    ExportError optErr = validateCompressionOptions(options_);
    if (optErr.code != ExportErrorCode::None) {
        result.error = optErr;
        return result;
    }
    ExportError metaErr = validateExportInputMetadata(path, metadata);
    if (metaErr.code != ExportErrorCode::None) {
        result.error = metaErr;
        return result;
    }

    const std::size_t dim = path.dim();
    if (dim != 2 && dim != 3) {
        result.error = {ExportErrorCode::DimensionUnsupported,
                        "G-code export supports path dimensions 2 and 3 only"};
        return result;
    }
    if (measuredAxisCount(dim, options_.errorAxes) == 0) {
        result.error = {ExportErrorCode::InvalidOptions,
                        "no measured error axis is enabled for this path"};
        return result;
    }
    bool allPiecesLinear = true;
    for (std::size_t i = 0; i < path.numPieces(); ++i) {
        if (!pieceGeometryValid(path.piece(i))) {
            result.error = {ExportErrorCode::InvalidGeometry,
                            "invalid or zero-length input piece " +
                                std::to_string(i)};
            return result;
        }
        if (path.piece(i).degree() != 1) allPiecesLinear = false;
    }
    if (path.numPieces() == 0) {
        result.error = {ExportErrorCode::EmptyPath, "empty path"};
        return result;
    }

    const auto startTime = std::chrono::steady_clock::now();

    // ------------------------------------------------------------------
    // Discontinuity check (§9.3).
    // ------------------------------------------------------------------
    const double continuityTol =
        std::min(1e-12, options_.certificateSafetyMarginMm);
    for (std::size_t i = 0; i + 1 < path.numPieces(); ++i) {
        const RVec a = path.piece(i).endPoint();
        const RVec b = path.piece(i + 1).startPoint();
        const std::size_t n = std::min<std::size_t>(dim, 3);
        double d2 = 0.0;
        for (std::size_t k = 0; k < n; ++k) {
            const double d = b.unchecked(k) - a.unchecked(k);
            d2 += d * d;
        }
        if (std::sqrt(d2) > continuityTol) {
            result.error = {ExportErrorCode::DiscontinuousPath,
                            "path discontinuity between pieces " +
                                std::to_string(i) + " and " +
                                std::to_string(i + 1)};
            return result;
        }
    }

    // ------------------------------------------------------------------
    // Node normalization (§9.1).
    // ------------------------------------------------------------------
    std::vector<Node> nodes;
    std::size_t nextId = 0;
    std::vector<double> boundaries;
    boundaries.reserve(path.numPieces() + 1);
    {
        double cum = 0.0;
        boundaries.push_back(0.0);
        nodes.push_back(Node{0.0, nextId++, true, false, false, false, false});
        for (std::size_t i = 0; i < path.numPieces(); ++i) {
            cum += path.piece(i).length();
            boundaries.push_back(cum);
            nodes.push_back(
                Node{cum, nextId++, true, false, false, false, false});
        }
        // Role-change boundaries are forced.
        if (!metadata.pieceRoles.empty()) {
            for (std::size_t i = 0; i + 1 < path.numPieces(); ++i) {
                if (metadata.pieceRoles[i] != metadata.pieceRoles[i + 1]) {
                    const double s = boundaries[i + 1];
                    for (auto& nd : nodes) {
                        if (nd.s == s && nd.pieceBoundary) nd.roleBreak = true;
                    }
                }
            }
        }
    }

    const auto boundaryIndex = [&](double s) -> std::size_t {
        const auto it = std::lower_bound(boundaries.begin(), boundaries.end(), s);
        if (it == boundaries.end()) return boundaries.size();
        const std::size_t idx =
            static_cast<std::size_t>(it - boundaries.begin());
        if (std::abs(*it - s) <= kSnapToleranceMm) return idx;
        if (idx > 0 &&
            std::abs(boundaries[idx - 1] - s) <= kSnapToleranceMm) {
            return idx - 1;
        }
        return boundaries.size();
    };

    // Normalized metadata copies.
    std::vector<ExportedDwell> normalizedDwells = metadata.dwells;
    std::vector<ExportedAuxEvent> normalizedAux = metadata.auxEvents;
    std::vector<ExportedCommand> normalizedCommands = metadata.commands;

    const auto attachMetadataNode = [&](double s, int flag) -> double {
        const std::size_t bi = boundaryIndex(s);
        double snapped = s;
        if (bi < boundaries.size()) {
            snapped = boundaries[bi];
            for (auto& nd : nodes) {
                if (nd.s == snapped && nd.pieceBoundary) {
                    if (flag == 0) nd.hard = true;
                    if (flag == 1) nd.dwell = true;
                    if (flag == 2) nd.aux = true;
                }
            }
        } else {
            Node nd;
            nd.s = s;
            nd.id = nextId++;
            if (flag == 0) nd.hard = true;
            if (flag == 1) nd.dwell = true;
            if (flag == 2) nd.aux = true;
            nodes.push_back(nd);
        }
        return snapped;
    };

    for (double s : metadata.hardBreakS) {
        attachMetadataNode(s, 0);
    }
    for (auto& dwell : normalizedDwells) {
        dwell.sourceS = attachMetadataNode(dwell.sourceS, 1);
    }
    for (auto& ev : normalizedAux) {
        ev.sourceS = attachMetadataNode(ev.sourceS, 2);
    }
    // Verbatim commands are hard semantic boundaries: they force a node
    // (flag 0 = hard) so no primitive can be fitted across them.
    for (auto& cmd : normalizedCommands) {
        cmd.sourceS = attachMetadataNode(cmd.sourceS, 0);
    }

    // ------------------------------------------------------------------
    // Coverability subdivision.
    //
    // The solver fits primitives between nodes, and nodes exist only at
    // piece boundaries (plus semantic positions). That can only be
    // feasible when every individual piece is itself coverable by one
    // primitive within tolerance. Piecewise-linear input is trivially
    // coverable, but curved pieces (e.g. recompressed B-splines that are
    // neither line- nor arc-shaped) are not — and without interior
    // vertices the solver has no way to represent them at all, which is
    // exactly the "no feasible primitive chain" failure. Uncoverable
    // pieces are subdivided here by recursive bisection until every
    // fragment is coverable. Smooth pieces have bounded curvature, so
    // chord deviation shrinks quadratically with fragment length and the
    // recursion terminates within a few levels; the depth cap only
    // guards truly pathological geometry (curvature radius in the
    // nanometre range), which is reported as invalid input instead of
    // silently emitting wrong output.
    // ------------------------------------------------------------------
    std::size_t coverabilitySplitPieces = 0;
    std::size_t coverabilityInsertedCount = 0;
    {
        constexpr int kMaxCoverabilityDepth = 12;
        std::vector<double> splitPositions;
        std::vector<std::size_t> uncoverablePieces;
        for (std::size_t pi = 0; pi < path.numPieces(); ++pi) {
            // Degree-1 pieces are straight line segments by construction
            // and always exactly line-coverable.
            if (path.piece(pi).degree() == 1) continue;
            const MotionRole pieceRole = roleOfPiece(path, metadata, pi);
            const std::vector<CandType> pieceTypes =
                candidateTypes(options_, pieceRole, dim);
            const double ps0 = boundaries[pi];
            const double ps1 = boundaries[pi + 1];

            const auto coverable = [&](double a, double b) {
                for (const CandType& type : pieceTypes) {
                    FitResult r;
                    try {
                        PathIntervalView iv(path, a, b);
                        r = (type.kind == PrimitiveKind::Line)
                                ? fitter_.fitLine(iv)
                                : fitter_.fitArc(iv, type.plane, type.ccw);
                    } catch (...) {
                        r = FitResult{};
                    }
                    if (r.success) return true;
                }
                return false;
            };

            // Recursive bisection; the midpoint of a split interval is
            // only committed after both halves prove coverable, so a
            // branch that hits the depth cap leaves no orphan nodes.
            if (!coverable(ps0, ps1)) {
                std::vector<double> committed;
                const std::function<bool(double, double, int)> splitRec =
                    [&](double a, double b, int depth) -> bool {
                    if (coverable(a, b)) return true;
                    if (depth >= kMaxCoverabilityDepth) return false;
                    const double mid = 0.5 * (a + b);
                    if (!(mid > a && mid < b)) return false;
                    if (!splitRec(a, mid, depth + 1)) return false;
                    if (!splitRec(mid, b, depth + 1)) return false;
                    committed.push_back(mid);
                    return true;
                };
                if (!splitRec(ps0, ps1, 0)) {
                    uncoverablePieces.push_back(pi);
                } else {
                    for (double sp : committed) splitPositions.push_back(sp);
                    if (!committed.empty()) ++coverabilitySplitPieces;
                }
            }
        }
        if (!uncoverablePieces.empty()) {
            result.error = {
                ExportErrorCode::InvalidGeometry,
                "piece " + std::to_string(uncoverablePieces.front()) +
                    " is not coverable by line/arc primitives even after "
                    "bisection depth " +
                    std::to_string(kMaxCoverabilityDepth) +
                    " (pathological curvature); " +
                    std::to_string(uncoverablePieces.size()) +
                    " piece(s) affected"};
            return result;
        }
        for (double sp : splitPositions) {
            Node nd;
            nd.s = sp;
            nd.id = nextId++;
            nodes.push_back(nd);
        }
        coverabilityInsertedCount = splitPositions.size();
    }

    std::sort(nodes.begin(), nodes.end(), [](const Node& a, const Node& b) {
        if (a.s != b.s) return a.s < b.s;
        return a.id < b.id;
    });
    // Merge exactly-coincident nodes.
    {
        std::vector<Node> merged;
        for (const auto& nd : nodes) {
            if (!merged.empty() && merged.back().s == nd.s) {
                merged.back().roleBreak = merged.back().roleBreak || nd.roleBreak;
                merged.back().dwell = merged.back().dwell || nd.dwell;
                merged.back().aux = merged.back().aux || nd.aux;
                merged.back().hard = merged.back().hard || nd.hard;
                merged.back().pieceBoundary =
                    merged.back().pieceBoundary || nd.pieceBoundary;
            } else {
                merged.push_back(nd);
            }
        }
        nodes = std::move(merged);
    }

    // Re-evaluate stored positions at final normalized nodes.
    for (auto& dwell : normalizedDwells) {
        dwell.position = path.evaluatePosition(dwell.sourceS);
    }
    for (auto& ev : normalizedAux) {
        ev.position = path.evaluatePosition(ev.sourceS);
    }

    if (nodes.size() > options_.maxNodes) {
        result.error = {ExportErrorCode::ResourceLimitExceeded,
                        "normalized node count exceeds maxNodes"};
        return result;
    }

    const std::size_t strictNodeCount = nodes.size();

    // ------------------------------------------------------------------
    // Semantic groups (§9.2).
    // ------------------------------------------------------------------
    const auto intervalRole = [&](const std::vector<Node>& nds, std::size_t j) {
        const double mid = 0.5 * (nds[j].s + nds[j + 1].s);
        const std::size_t piece = path.locate(mid).piece;
        return roleOfPiece(path, metadata, piece);
    };

    Context ctx;
    ctx.path = &path;
    ctx.options = &options_;
    ctx.fitter = &fitter_;
    ctx.dim = dim;
    ctx.stats = &result.program.stats;

    // Semantic groups are split at role changes, forced (metadata) breaks,
    // and — optionally — at geometrically unbridgeable junctions. The
    // bridgeability test fits the minimal junction-spanning candidate
    // (the two node intervals adjacent to the junction) with every type;
    // when no type can certify that pair, no longer candidate can span the
    // junction either: any primitive covering a longer interval would also
    // certify the contained pair within the same tolerance. Splitting is
    // therefore sound for correctness — and can only affect compression
    // ratio in the rare case the pair fit fails for numerical rather than
    // geometric reasons. It collapses the quadratic DP cost on long
    // scanline/connector groups where adjacent pieces meet at sharp
    // corners and nothing can ever merge.
    const auto buildGroups = [&](const std::vector<Node>& nds) {
        std::vector<Group> groups;
        if (nds.size() < 2) return groups;
        std::size_t start = 0;
        MotionRole currentRole = intervalRole(nds, 0);
        std::vector<CandType> types =
            candidateTypes(options_, currentRole, dim);
        for (std::size_t j = 0; j + 1 < nds.size(); ++j) {
            if (j > start) {
                const MotionRole role = intervalRole(nds, j);
                bool boundary = role != currentRole || nds[j].forcedBreak();
                if (!boundary && !options_.disableBridgeabilitySplit &&
                    j > start && j + 1 < nds.size()) {
                    // Junction at node j inside the group: test the minimal
                    // spanning candidate. The getFit cache makes the DP's
                    // later evaluation of the same candidate free.
                    bool anyType = false;
                    for (const CandType& type : types) {
                        FitResult r;
                        try {
                            r = getFit(ctx, nds[j - 1], nds[j + 1], type);
                        } catch (...) {
                            r = FitResult{};
                        }
                        if (r.success) {
                            anyType = true;
                            break;
                        }
                    }
                    if (!anyType) boundary = true;
                }
                if (boundary) {
                    groups.push_back({start, j});
                    start = j;
                    currentRole = role;
                    types = candidateTypes(options_, currentRole, dim);
                }
            }
        }
        groups.push_back({start, nds.size() - 1});
        return groups;
    };

    std::vector<Group> groups = buildGroups(nodes);

    result.program.stats.inputPieces = path.numPieces();
    result.program.stats.inputNodes = strictNodeCount;
    result.program.stats.coverabilitySplitPieces = coverabilitySplitPieces;
    result.program.stats.coverabilityInsertedNodes = coverabilityInsertedCount;
    result.program.stats.semanticGroups = groups.size();

    // ------------------------------------------------------------------
    // Strict / reference solve.
    // ------------------------------------------------------------------
    const auto solveStrict = [&](const std::vector<Node>& nds,
                                 const std::vector<Group>& grps,
                                 std::vector<ExportedPrimitive>& out,
                                 std::string& failMsg) {
        out.clear();
        for (const Group& g : grps) {
            const MotionRole role = intervalRole(nds, g.start);
            // Validate no role mixing inside the group.
            for (std::size_t j = g.start; j < g.end; ++j) {
                if (intervalRole(nds, j) != role) {
                    failMsg = "semantic group mixes motion roles";
                    return false;
                }
            }

            const std::size_t M = g.end - g.start + 1;
            const std::vector<CandType> types =
                candidateTypes(options_, role, dim);

            // Node positions of this group, powering the cheap exact
            // interior-node prune in getFit.
            std::vector<RVec> groupPos(M);
            for (std::size_t j = 0; j < M; ++j) {
                groupPos[j] = path.evaluatePosition(nds[g.start + j].s);
            }
            ctx.groupPos = &groupPos;

            // Gribov-style FW/BW reach bounds: conservative certified
            // superset of feasible (start,end) pairs. Only provably
            // infeasible candidates are skipped; identical results are
            // guaranteed with or without pruning.
            ReachBounds reach;
            if (!options_.disableReachPruning) {
                reach = computeReachBounds(path, nds, g, M, types, options_,
                                           fitter_, dim);
            }
            const auto reachAllows = [&](std::size_t i, std::size_t k,
                                         const CandType& type) {
                if (!reach.active) return true;
                if (type.kind == PrimitiveKind::Line) {
                    return static_cast<int>(k) <= reach.fwSeg[i] &&
                           static_cast<int>(i) >= reach.bwSeg[k];
                }
                const int p = arcPlaneSlot(type.plane);
                if (p < 0 || p >= 3 || reach.fwArc[p].empty()) return true;
                return static_cast<int>(k) <= reach.fwArc[p][i] &&
                       static_cast<int>(i) >= reach.bwArc[p][k];
            };

            if (options_.useExecutionTieBreak) {
                // Stage B: state-expanded DAG over primitive edges. The
                // transition cost is a shape-only Klipper SCV approximation
                // (configured machine cruise velocity, not final feeds).
                struct Edge {
                    std::size_t i = 0;
                    std::size_t k = 0;
                    ExportedPrimitive prim;
                };
                std::vector<Edge> edges;
                std::vector<std::vector<std::size_t>> edgesEndingAt(M);
                for (std::size_t k = 1; k < M; ++k) {
                    const std::size_t iMin =
                        (options_.maxPrimitiveSpanNodes > 0 &&
                         k > options_.maxPrimitiveSpanNodes)
                            ? k - options_.maxPrimitiveSpanNodes
                            : 0;
                    for (std::size_t i = iMin; i < k; ++i) {
                        for (const CandType& type : types) {
                            if (!reachAllows(i, k, type)) continue;
                            const FitResult fit =
                                getFit(ctx, nds[g.start + i],
                                       nds[g.start + k], type,
                                       static_cast<int>(i),
                                       static_cast<int>(k));
                            if (ctx.exceeded) {
                                failMsg = "candidate evaluation limit exceeded";
                                return false;
                            }
                            if (!fit.success) continue;
                            Edge e;
                            e.i = i;
                            e.k = k;
                            e.prim = fit.primitive;
                            edges.push_back(std::move(e));
                            edgesEndingAt[k].push_back(edges.size() - 1);
                        }
                    }
                }

                const double vc = options_.executionConfig.maxVelocityMmPerSec;
                const double accel = options_.executionConfig.maxAccelMmPerSec2;
                std::vector<Cost> state(edges.size());
                std::vector<long> prev(edges.size(), -1);
                for (std::size_t ei = 0; ei < edges.size(); ++ei) {
                    const Edge& e = edges[ei];
                    const Cost primCost{true, 1, 0.0, e.prim.geometricCost};
                    if (e.i == 0) {
                        state[ei] = primCost;
                        continue;
                    }
                    for (std::size_t pi : edgesEndingAt[e.i]) {
                        if (!state[pi].valid) continue;
                        double vj2 = 0.0;
                        try {
                            vj2 = klipperJunctionVelocitySquaredAtCruise(
                                edges[pi].prim, e.prim, vc,
                                options_.executionConfig);
                        } catch (...) {
                            vj2 = 0.0;
                        }
                        const double vj = std::sqrt(std::max(0.0, vj2));
                        const double transition =
                            2.0 * std::max(0.0, vc - vj) / accel;
                        Cost cand = state[pi];
                        cand.blocks += 1;
                        cand.executionCost += transition;
                        cand.geometricCost += e.prim.geometricCost;
                        if (betterCost(cand, state[ei], true)) {
                            state[ei] = cand;
                            prev[ei] = static_cast<long>(pi);
                        }
                    }
                }

                long best = -1;
                Cost bestCost;
                for (std::size_t ei = 0; ei < edges.size(); ++ei) {
                    if (edges[ei].k != M - 1) continue;
                    if (!state[ei].valid) continue;
                    if (best < 0 ||
                        betterCost(state[ei], bestCost, true)) {
                        best = static_cast<long>(ei);
                        bestCost = state[ei];
                    }
                }
                if (best < 0) {
                    failMsg = "no feasible primitive chain in group [" +
                              std::to_string(nds[g.start].s) + ", " +
                              std::to_string(nds[g.end].s) + "]";
                    return false;
                }

                std::vector<ExportedPrimitive> reversed;
                long cur = best;
                while (cur >= 0) {
                    ExportedPrimitive prim = edges[static_cast<std::size_t>(cur)].prim;
                    prim.role = role;
                    const long p = prev[static_cast<std::size_t>(cur)];
                    prim.executionCost =
                        p >= 0 ? state[static_cast<std::size_t>(cur)].executionCost -
                                     state[static_cast<std::size_t>(p)].executionCost
                               : 0.0;
                    reversed.push_back(std::move(prim));
                    cur = p;
                }
                for (auto it = reversed.rbegin(); it != reversed.rend(); ++it) {
                    out.push_back(std::move(*it));
                }
                continue;
            }

            std::vector<Cost> dp(M);
            std::vector<long> parentNode(M, -1);
            std::vector<ExportedPrimitive> parentPrim(M);
            dp[0] = Cost{true, 0, 0.0, 0.0};

            for (std::size_t k = 1; k < M; ++k) {
                const std::size_t iMin =
                    (options_.maxPrimitiveSpanNodes > 0 &&
                     k > options_.maxPrimitiveSpanNodes)
                        ? k - options_.maxPrimitiveSpanNodes
                        : 0;
                for (std::size_t i = iMin; i < k; ++i) {
                    if (!dp[i].valid) continue;
                    for (const CandType& type : types) {
                        if (!reachAllows(i, k, type)) continue;
                        const FitResult fit =
                            getFit(ctx, nds[g.start + i], nds[g.start + k],
                                   type, static_cast<int>(i),
                                   static_cast<int>(k));
                        if (ctx.exceeded) {
                            failMsg = "candidate evaluation limit exceeded";
                            return false;
                        }
                        if (!fit.success) continue;
                        Cost cand = addCost(dp[i], Cost{true, 1, 0.0,
                                                        fit.primitive
                                                            .geometricCost});
                        if (betterCost(cand, dp[k], false)) {
                            dp[k] = cand;
                            parentNode[k] = static_cast<long>(i);
                            parentPrim[k] = fit.primitive;
                        }
                    }
                }
                if (!dp[k].valid) {
                    failMsg = "no feasible primitive chain in group [" +
                              std::to_string(nds[g.start].s) + ", " +
                              std::to_string(nds[g.end].s) + "]";
                    return false;
                }
            }

            std::vector<ExportedPrimitive> reversed;
            long k = static_cast<long>(M) - 1;
            while (k > 0) {
                ExportedPrimitive prim = parentPrim[static_cast<std::size_t>(k)];
                prim.role = role;
                reversed.push_back(std::move(prim));
                k = parentNode[static_cast<std::size_t>(k)];
            }
            for (auto it = reversed.rbegin(); it != reversed.rend(); ++it) {
                out.push_back(std::move(*it));
            }
        }
        return true;
    };

    // ------------------------------------------------------------------
    // Greedy farthest-reach solve (fast mode).
    //
    // Per group: from the current node i, probe exponentially increasing
    // end nodes k and bisect the feasibility boundary, then emit the
    // farthest feasible primitive and continue at k. Candidate count is
    // O(M log M) per group instead of the strict DP's O(M^2) — for
    // scanline-dominated geometry (reach 1) it degenerates to a linear
    // scan. Not count-optimal in general — that is what the strict mode
    // is for — but every emitted primitive carries the same exact
    // certificate; only the block count may exceed the optimum slightly.
    // Feasibility is treated as monotone in k, matching the semantics of
    // the former continuous farthest-reach walk.
    // ------------------------------------------------------------------
    const auto solveGreedy = [&](const std::vector<Node>& nds,
                                 const std::vector<Group>& grps,
                                 std::vector<ExportedPrimitive>& out,
                                 std::string& failMsg) {
        out.clear();
        for (const Group& g : grps) {
            const MotionRole role = intervalRole(nds, g.start);
            const std::size_t M = g.end - g.start + 1;
            const std::vector<CandType> types =
                candidateTypes(options_, role, dim);

            std::vector<RVec> groupPos(M);
            for (std::size_t j = 0; j < M; ++j)
                groupPos[j] = path.evaluatePosition(nds[g.start + j].s);
            ctx.groupPos = &groupPos;

            // Reach pruning bounds identical to the strict solve.
            ReachBounds reach;
            if (!options_.disableReachPruning) {
                reach = computeReachBounds(path, nds, g, M, types, options_,
                                           fitter_, dim);
            }
            const auto reachAllows = [&](std::size_t i, std::size_t k,
                                         const CandType& type) {
                if (!reach.active) return true;
                if (type.kind == PrimitiveKind::Line) {
                    return static_cast<int>(k) <= reach.fwSeg[i] &&
                           static_cast<int>(i) >= reach.bwSeg[k];
                }
                const int p = arcPlaneSlot(type.plane);
                if (p < 0 || p >= 3 || reach.fwArc[p].empty()) return true;
                return static_cast<int>(k) <= reach.fwArc[p][i] &&
                       static_cast<int>(i) >= reach.bwArc[p][k];
            };

            const auto fitsAt = [&](std::size_t i, std::size_t k,
                                    FitResult& fitOut) -> int {
                // returns 1 feasible, 0 not feasible, -1 evaluation limit
                for (const CandType& type : types) {
                    if (!reachAllows(i, k, type)) continue;
                    const FitResult fit =
                        getFit(ctx, nds[g.start + i], nds[g.start + k],
                               type, static_cast<int>(i),
                               static_cast<int>(k));
                    if (ctx.exceeded) return -1;
                    if (fit.success) {
                        fitOut = fit;
                        return 1;
                    }
                }
                return 0;
            };

            std::size_t i = 0;
            while (i + 1 < M) {
                FitResult stepFit;
                const int first = fitsAt(i, i + 1, stepFit);
                if (first < 0) {
                    failMsg = "candidate evaluation limit exceeded";
                    return false;
                }
                if (first == 0) {
                    failMsg = "greedy stall: no feasible single-interval "
                              "primitive in group";
                    return false;
                }

                // Exponential probe for the farthest feasible end node.
                std::size_t lastOk = i + 1;
                FitResult bestFit = stepFit;
                std::size_t step = 1;
                std::size_t probeLimit = M - 1;
                std::size_t firstFail = 0;  // 0 = none yet
                while (true) {
                    if (lastOk + step > probeLimit) step = probeLimit - lastOk;
                    if (step == 0) break;
                    const std::size_t k = lastOk + step;
                    FitResult probeFit;
                    const int r = fitsAt(i, k, probeFit);
                    if (r < 0) {
                        failMsg = "candidate evaluation limit exceeded";
                        return false;
                    }
                    if (r == 1) {
                        lastOk = k;
                        bestFit = probeFit;
                        step *= 2;
                        if (lastOk >= probeLimit) break;
                    } else {
                        firstFail = k;
                        break;
                    }
                }
                // Bisect between lastOk (feasible) and firstFail (infeasible).
                while (firstFail > lastOk + 1) {
                    const std::size_t mid = (lastOk + firstFail) / 2;
                    FitResult midFit;
                    const int r = fitsAt(i, mid, midFit);
                    if (r < 0) {
                        failMsg = "candidate evaluation limit exceeded";
                        return false;
                    }
                    if (r == 1) {
                        lastOk = mid;
                        bestFit = midFit;
                    } else {
                        firstFail = mid;
                    }
                }

                ExportedPrimitive prim = bestFit.primitive;
                prim.role = role;
                out.push_back(std::move(prim));
                i = lastOk;
            }
        }
        return true;
    };

    std::vector<ExportedPrimitive> primitives;
    std::string failMsg;
    bool usedFallback = false;

    if (options_.optimalityMode == OptimalityMode::FastGreedyContinuous) {
        // Fast mode: greedy farthest-reach compression over the piece and
        // semantic nodes — O(M log M) candidate evaluations per group. The
        // strict solve remains as the fallback for groups the greedy walk
        // cannot complete (which coverability should make impossible, but
        // the fallback keeps the failure path total). The former
        // continuous-endpoint enrichment was removed: its bisection walk
        // cost more than the strict DP it was meant to avoid, and with
        // recompressed input — whose pieces already are primitives —
        // node-aligned endpoints lose essentially nothing.
        const bool greedyOk =
            solveGreedy(nodes, groups, primitives, failMsg);
        if (ctx.exceeded) {
            result.error = {ExportErrorCode::ResourceLimitExceeded,
                            "candidate evaluation limit exceeded"};
            return result;
        }
        if (!greedyOk) {
            if (!solveStrict(nodes, groups, primitives, failMsg)) {
                if (ctx.exceeded) {
                    result.error = {ExportErrorCode::ResourceLimitExceeded,
                                    "candidate evaluation limit exceeded"};
                    return result;
                }
                result.error = {ExportErrorCode::NoFeasiblePrimitive, failMsg};
                return result;
            }
            usedFallback = true;
        }
    } else {
        const bool strictOk = solveStrict(nodes, groups, primitives, failMsg);
        if (ctx.exceeded) {
            result.error = {ExportErrorCode::ResourceLimitExceeded,
                            "candidate evaluation limit exceeded"};
            return result;
        }
        if (!strictOk) {
            result.error = {ExportErrorCode::NoFeasiblePrimitive, failMsg};
            return result;
        }
    }

    // ------------------------------------------------------------------
    // Assemble program.
    // ------------------------------------------------------------------
    result.program.primitives = std::move(primitives);
    result.program.dwells = std::move(normalizedDwells);
    result.program.auxEvents = std::move(normalizedAux);
    result.program.commands = std::move(normalizedCommands);
    std::sort(result.program.dwells.begin(), result.program.dwells.end(),
              [](const ExportedDwell& a, const ExportedDwell& b) {
                  return a.sourceS < b.sourceS;
              });
    std::sort(result.program.commands.begin(),
              result.program.commands.end(),
              [](const ExportedCommand& a, const ExportedCommand& b) {
                  if (a.sourceS != b.sourceS) return a.sourceS < b.sourceS;
                  return a.inputOrder < b.inputOrder;
              });

    if (!result.program.auxEvents.empty()) {
        result.program.auxChannelNames = {"E"};
        for (auto& p : result.program.primitives) {
            p.auxBegin.assign(1, 0.0);
            p.auxEnd.assign(1, 0.0);
        }
    }

    // Statistics.
    CompressionStats& stats = result.program.stats;
    stats.outputLines = 0;
    stats.outputArcs = 0;
    stats.maxCertifiedDeviationMm = 0.0;
    for (const auto& p : result.program.primitives) {
        if (p.kind == PrimitiveKind::Line) {
            ++stats.outputLines;
        } else {
            ++stats.outputArcs;
        }
        stats.maxCertifiedDeviationMm =
            std::max(stats.maxCertifiedDeviationMm, p.certificate.upperMm);
    }
    stats.outputMotionBlocks = stats.outputLines + stats.outputArcs;
    stats.outputAuxEvents = result.program.auxEvents.size();
    stats.outputCommands = result.program.commands.size();
    stats.compressionRatio =
        stats.outputMotionBlocks == 0
            ? 0.0
            : static_cast<double>(stats.inputPieces) /
                  static_cast<double>(stats.outputMotionBlocks);

    const auto endTime = std::chrono::steady_clock::now();
    stats.optimizationTimeSeconds =
        std::chrono::duration<double>(endTime - startTime).count();

    // The span window retracts exactness whenever it actually bound a
    // candidate: group sizes are measured in the final node set.
    bool spanWindowBound = false;
    if (options_.maxPrimitiveSpanNodes > 0) {
        for (const Group& g : groups) {
            if (g.end - g.start > options_.maxPrimitiveSpanNodes) {
                spanWindowBound = true;
                break;
            }
        }
    }

    // Optimality reporting (§10.5 / §10.6 / §15.3).
    if (options_.optimalityMode == OptimalityMode::PieceVertexOptimal) {
        if (spanWindowBound) {
            stats.exactOptimalWithinDeclaredModel = false;
            stats.optimalityExplanation =
                "span window maxPrimitiveSpanNodes=" +
                std::to_string(options_.maxPrimitiveSpanNodes) +
                " bound at least one semantic group; result is optimal "
                "only within windowed candidates";
        } else if (options_.primitiveSet == PrimitiveSet::LinesOnly) {
            stats.exactOptimalWithinDeclaredModel = true;
            stats.optimalityExplanation =
                "exact minimum among line primitives whose joints are input "
                "piece boundaries";
        } else if (allPiecesLinear) {
            // §8.4.3 gate complete: on piecewise-linear input the fixed-end
            // arc existence test is a certified branch-and-bound, so the
            // strict DP is exact over the declared candidate family.
            stats.exactOptimalWithinDeclaredModel = true;
            stats.optimalityExplanation =
                "exact minimum within the bounded radius/sweep/plane/"
                "measured-axis family and mandatory semantic breaks; "
                "generic full-circle invention for closed tessellated "
                "input remains disabled (exact circles only through "
                "strict recognition); rapid-role groups permit lines "
                "only";
        } else {
            stats.exactOptimalWithinDeclaredModel = false;
            stats.optimalityExplanation =
                "lines+arcs result is count-optimal only over arcs discovered "
                "by the implemented constructive fit; the complete "
                "fixed-end arc existence proof covers piecewise-linear "
                "input only. Generic full-circle invention for closed "
                "tessellated input is disabled; full circles are "
                "candidates only through strict exact-circle recognition. "
                "Rapid-role groups permit lines only.";
        }
    } else {
        stats.exactOptimalWithinDeclaredModel = false;
        stats.optimalityExplanation =
            usedFallback
                ? "strict piece/semantic-node result returned because the "
                  "greedy farthest-reach solve stalled; no optimality claim"
                : "greedy farthest-reach compression; certified per primitive "
                  "but not count-optimal in general";
    }

    result.error = ExportError{};
    return result;
}

} // namespace GCodeExport
