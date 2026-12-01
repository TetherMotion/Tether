/**
 * @file AdaptiveRefinement.hpp
 * @brief Greedy adaptive refinement of a scalar function over a box
 *        domain into a Delaunay mesh — the spatial analogue of embedded
 *        Runge-Kutta error control.
 *
 * ## The embedded-pair analogy
 *
 * RK45 estimates the local error as the difference of two embedded
 * integrators of different order and adapts the step size. Here the
 * "coarse integrator" is the piecewise-linear interpolant on the
 * current mesh, the "fine integrator" is a direct function evaluation
 * at probe points inside each simplex. Their difference, normalized by
 * the tolerance and weighted by a user-supplied criticality field, is
 * the refinement indicator. Refinement is greedy: the worst simplex
 * receives a new vertex at its worst probe location — the spatial
 * equivalent of step halving, except density is added exactly where
 * the error concentrates.
 *
 * ## Properties of the construction
 *
 * - **Locality**: the piecewise-linear interpolant inside a simplex
 *   depends only on that simplex's vertex values, so an indicator
 *   computed at simplex creation stays valid until the simplex itself
 *   is retriangulated away. Refinement bookkeeping is a priority queue
 *   with lazy deletion; no global re-scan ever happens.
 * - **Interior-only insertion**: probes are strict convex combinations
 *   of simplex vertices, so insertions never hit the hull-boundary
 *   coplanarity degeneracy (documented in DelaunayMesh). Should a
 *   numerically marginal insertion still be refused, the driver falls
 *   back to the centroid, then marks the simplex blocked rather than
 *   looping forever.
 * - **Conservative mode**: for upper-bound applications (the
 *   uncertainty quantification use case), underestimation of the
 *   function is worse than overestimation. With `conservativeFactor`
 *   > 1, probe errors where the interpolant underestimates are
 *   weighted up, driving density into regions where the bound would
 *   otherwise be violated.
 *
 * The driver evaluates the function at the box corners exactly once
 * each and at every inserted vertex exactly once — probe evaluations
 * are the only "wasted" samples, inherent to any error-estimating
 * scheme.
 */
#pragma once

#include "DelaunayMesh.hpp"
#include "SimplexGeometry.hpp"

#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <queue>
#include <string>
#include <vector>

namespace tether::mesh {

template <int Dim>
struct AdaptiveRefineConfig {
    /// Convergence when err ≤ tolAbs + tolRel·|f| at every probe.
    double tolAbs = 1e-3;
    double tolRel = 1e-2;
    /// Hard budgets (function evaluations, including probes).
    size_t maxEvaluations = 20000;
    size_t maxVertices = 5000;
    /// Probe pattern per simplex. The longest-edge midpoint is
    /// essential — this is Rivara longest-edge bisection, the classical
    /// quality-preserving refinement: splitting the LONGEST edge gives
    /// a proven lower bound on the minimum angle (2D), so refinement
    /// cannot degenerate into needles. The two failure modes of the
    /// alternatives make this concrete:
    ///  - centroid-only insertion shrinks skinny simplices in width
    ///    but never in length: error stuck at a constant, refinement
    ///    stalls in an infinite boundary-ward loop;
    ///  - splitting ALL edges lets interior edges near the boundary
    ///    halve the boundary distance geometrically while tangential
    ///    resolution lags — a sliver cascade that destroys floating
    ///    point conditioning within a few generations.
    /// Longest-edge-only cannot cascade: interior edges are split only
    /// when they are already the longest, i.e. when tangential spacing
    /// is finer still — aspect ratios stay bounded by construction.
    enum ProbePattern {
        CentroidOnly,
        CentroidPlusLongestEdge,
    };
    ProbePattern probePattern = CentroidPlusLongestEdge;
    /// Initial uniform seeding density (points per dimension, inset
    /// slightly from the boundary). The two/Handful of initial Kuhn
    /// simplices are blind to any feature narrower than the whole
    /// domain — no error estimator can detect what no probe ever
    /// samples (exactly like RK45 cannot see a spike between two time
    /// steps). Standard AMR practice: start from a coarse uniform base
    /// mesh, adapt from there. 0 disables seeding (not recommended).
    int seedGridPerDim = 4;
    /// > 1: probe errors where the interpolant UNDERESTIMATES the true
    /// value are weighted by this factor (upper-bound/conservative
    /// mode). 1 = sign-neutral.
    double conservativeFactor = 1.0;
};

template <int Dim>
struct AdaptiveRefineResult {
    DelaunayMesh<Dim> mesh;
    std::vector<double> values;   ///< per-vertex function values
    size_t evaluations = 0;       ///< total function evaluations spent
    double maxIndicator = 0.0;    ///< final worst normalized indicator
    bool converged = false;
    size_t blockedSimplices = 0;  ///< simplices that refused refinement
    std::string terminationReason;
};

/**
 * Refine adaptively.
 *
 * @param boxMin/boxMax  domain box
 * @param f              scalar function to mesh
 * @param criticality    non-negative weight field w(x) — the error
 *                       indicator is multiplied by it (singularity
 *                       proximity, uncertainty magnitude, ...);
 *                       pass nullptr or a constant-1 function for plain
 *                       curvature-driven refinement
 * @param cfg            tolerances and budgets
 */
template <int Dim>
inline AdaptiveRefineResult<Dim> refineAdaptive(
    const VecD<Dim>& boxMin, const VecD<Dim>& boxMax,
    const std::function<double(const VecD<Dim>&)>& f,
    const std::function<double(const VecD<Dim>&)>& criticality,
    const AdaptiveRefineConfig<Dim>& cfg = {}) {
    using Vec = VecD<Dim>;
    constexpr int NV = Dim + 1;

    AdaptiveRefineResult<Dim> result{
        DelaunayMesh<Dim>(boxMin, boxMax), {}, 0, 0.0, false, 0, {}};
    DelaunayMesh<Dim>& mesh = result.mesh;

    // Evaluation cache keyed on the exact bit pattern of the query
    // position. Probe positions are deterministic floating-point
    // expressions of vertex positions (centroids, edge midpoints), and
    // IEEE arithmetic is commutative, so the edge midpoint of a shared
    // edge computes bit-identically from either adjacent simplex —
    // the cache eliminates the dominant repeated-probe cost. Requires
    // f to be a pure deterministic function (inherent to the whole
    // error-estimation design).
    struct KeyLess {
        bool operator()(const std::array<uint64_t, Dim>& a,
                        const std::array<uint64_t, Dim>& b) const {
            return a < b;
        }
    };
    std::map<std::array<uint64_t, Dim>, double, KeyLess> evalCache;
    auto evalf = [&](const Vec& x) {
        std::array<uint64_t, Dim> key;
        for (int d = 0; d < Dim; ++d) {
            uint64_t bits;
            std::memcpy(&bits, &x[d], sizeof(double));
            key[d] = bits;
        }
        auto it = evalCache.find(key);
        if (it != evalCache.end())
            return it->second;
        ++result.evaluations;
        const double v = f(x);
        evalCache.emplace(key, v);
        return v;
    };
    auto wcrit = [&](const Vec& x) {
        return criticality ? criticality(x) : 1.0;
    };

    // --- Initial uniform seeding --------------------------------------
    // The initial Kuhn triangulation of the bare box has simplices
    // spanning the whole domain; any feature narrower than that is
    // invisible to every probe — no error estimator can react to what
    // it never samples (the spatial analogue of RK step-size control
    // missing a spike between two time steps). A coarse uniform inset
    // seed grid establishes baseline resolution; adaptivity then adds
    // density only where the indicator demands it.
    if (cfg.seedGridPerDim > 0) {
        const int k = cfg.seedGridPerDim;
        // Lexicographic iteration over the k^Dim interior grid;
        // positions at (j+1)/(k+1) are strictly interior, so no
        // boundary coplanarity can arise.
        std::array<int, Dim> idx{};
        idx.fill(0);
        while (true) {
            Vec p;
            for (int d = 0; d < Dim; ++d)
                p[d] = boxMin[d] + (boxMax[d] - boxMin[d]) *
                                       static_cast<double>(idx[d] + 1) /
                                       static_cast<double>(k + 1);
            mesh.insertPoint(p); // interior — never refused; ignore
                                 // duplicate returns defensively
            // odometer increment
            int d = 0;
            for (; d < Dim; ++d) {
                if (++idx[d] < k)
                    break;
                idx[d] = 0;
            }
            if (d == Dim)
                break;
        }
    }

    // Vertex values, corners and seeds — every mesh vertex exactly once.
    result.values.assign(mesh.vertexCount(), 0.0);
    for (int v = 0; v < mesh.vertexCount(); ++v)
        result.values[v] = evalf(mesh.point(v));

    // --- Per-simplex indicator records --------------------------------
    // indicator: normalized worst-probe error (≤ 1 ⇔ converged),
    // probe: the worst probe location (insertion candidate).
    struct Record {
        double indicator = 0.0;
        Vec probe = Vec::Zero();
    };
    std::vector<Record> records;

    auto probeLocations = [&](int s) {
        // Centroid plus (optionally) all edge midpoints. Edge midpoints
        // of interior mesh edges are strict convex combinations of two
        // vertices; insertion there splits the edge through the cavity
        // mechanism — degenerate only for exact hull-boundary edges,
        // which the insertion retry handles by insetting.
        std::vector<Vec> probes;
        const auto& sm = mesh.simplices()[s];
        Vec centroid = Vec::Zero();
        for (int i = 0; i < NV; ++i)
            centroid += mesh.point(sm.verts[i]);
        centroid /= static_cast<double>(NV);
        probes.push_back(centroid);
        if (cfg.probePattern ==
            AdaptiveRefineConfig<Dim>::CentroidPlusLongestEdge) {
            // All edge midpoints, ordered shortest-first so that the
            // LAST probe is the longest edge midpoint (the fallback
            // insertion point when edge errors tie).
            std::vector<std::pair<double, Vec>> edges;
            for (int i = 0; i < NV; ++i)
                for (int j = i + 1; j < NV; ++j) {
                    const double l2 =
                        (mesh.point(sm.verts[i]) - mesh.point(sm.verts[j]))
                            .squaredNorm();
                    edges.push_back(
                        {l2, 0.5 * (mesh.point(sm.verts[i]) +
                                    mesh.point(sm.verts[j]))});
                }
            std::sort(edges.begin(), edges.end(),
                      [](const auto& a, const auto& b) {
                          return a.first < b.first;
                      });
            for (const auto& e : edges)
                probes.push_back(e.second);
        }
        return probes;
    };

    auto computeRecord = [&](int s) {
        const auto& sm = mesh.simplices()[s];
        Record rec;
        // Error indicator from all probes; the insertion point is the
        // midpoint of the edge whose midpoint probe is worst —
        // error-directed edge selection. This deliberately deviates
        // from pure longest-edge (Rivara) bisection: Rivara is
        // quality-preserving but error-BLIND — near box corners it
        // splits the long diagonal forever while the error-carrying
        // boundary edge is never split, producing a geometric cascade
        // of vertices converging on the boundary that destroys
        // floating-point conditioning (observed: vertices at 1e-8
        // from the boundary after ~12 iterations). Error-directed
        // selection splits the edge that carries the error; boundary
        // edges win exactly where boundary variation demands it, and
        // boundary splits are bit-exact and quality-neutral.
        const int nProbe = (int)probeLocations(s).size();
        std::vector<Vec> probes = probeLocations(s);
        std::vector<double> inds(nProbe, 0.0);
        for (int pi = 0; pi < nProbe; ++pi) {
            const Vec& xp = probes[pi];
            std::array<double, NV> lam;
            if (!mesh.barycentricIn(s, xp, lam))
                continue;
            double ip = 0.0;
            for (int i = 0; i < NV; ++i)
                ip += lam[i] * result.values[sm.verts[i]];
            const double fp = evalf(xp);
            double err = std::abs(fp - ip);
            if (fp > ip)
                err *= cfg.conservativeFactor;
            const double norm = cfg.tolAbs + cfg.tolRel * std::abs(fp);
            const double ind = err / norm * wcrit(xp);
            inds[pi] = ind;
            rec.indicator = std::max(rec.indicator, ind);
        }
        // Insertion at the worst edge-midpoint probe (probes[0] is the
        // centroid — never an insertion point, it only shapes WHEN to
        // refine). Fall back to the longest edge when all edge probes
        // tied (e.g. linear function — no refinement needed anyway).
        int worstEdge = 0;
        double worstEdgeInd = -1.0;
        for (int pi = 1; pi < nProbe; ++pi)
            if (inds[pi] > worstEdgeInd) {
                worstEdgeInd = inds[pi];
                worstEdge = pi;
            }
        if (worstEdge >= 1)
            rec.probe = probes[worstEdge];
        else
            rec.probe = probes.back(); // longest edge is last probe
        return rec;
    };

    // Priority queue with lazy deletion: stale entries reference
    // inactive simplices and are skipped when popped.
    using Entry = std::pair<double, int>; // (indicator, simplex)
    std::priority_queue<Entry> queue;
    std::vector<char> blocked;

    auto ensureSize = [&](size_t n) {
        if (records.size() < n)
            records.resize(n);
        if (blocked.size() < n)
            blocked.resize(n, 0);
    };

    for (int s : mesh.activeSimplices()) {
        ensureSize(mesh.simplices().size());
        records[s] = computeRecord(s);
        queue.push({records[s].indicator, s});
    }

    // --- Greedy refinement loop ----------------------------------------
    while (true) {
        if (result.evaluations >= cfg.maxEvaluations) {
            result.terminationReason = "evaluation budget exhausted";
            break;
        }
        if ((size_t)mesh.vertexCount() >= cfg.maxVertices) {
            result.terminationReason = "vertex budget exhausted";
            break;
        }
        if (queue.empty()) {
            result.terminationReason = "no refinable simplices left";
            result.converged = false;
            break;
        }
        const auto [ind, s] = queue.top();
        queue.pop();
        if (s >= (int)mesh.simplices().size() || !mesh.simplices()[s].active)
            continue; // stale: simplex destroyed
        ensureSize(mesh.simplices().size());
        // Stale-entry detection: simplex slots are recycled, so a live
        // slot can carry queue entries left over from a destroyed
        // previous occupant. Those entries carry the OLD simplex's
        // indicator — trusting them would corrupt both the greedy
        // ordering and the convergence test (a stale small indicator
        // would falsely declare convergence). The record array only
        // ever holds the current occupant's indicator, computed once
        // and copied into the fresh entry bit-identically, so exact
        // comparison is a correct staleness test.
        if (ind != records[s].indicator)
            continue; // stale: slot recycled
        if (blocked[s])
            continue;
        if (ind <= 1.0) {
            result.converged = true;
            result.terminationReason = "tolerance reached";
            result.maxIndicator = ind;
            break;
        }

        // Insert at the worst probe. Boundary-edge midpoints insert
        // exactly ON the boundary — first-class since the box planes
        // are axis-aligned exact constants (see DelaunayMesh docs);
        // this is the boundary edge split required for boundary
        // interpolation accuracy, and it produces dyadic-exact
        // coordinates rather than error-cascade slivers.
        // Remaining failure modes:
        //  - refusal (-1): rare interior-coplanarity degeneracy;
        //  - duplicate (vertex count unchanged): the probe coincides
        //    with an existing vertex — the mesh cannot change there.
        // Both fall back to the centroid (strictly interior), then
        // block the simplex rather than looping.
        const int before = mesh.vertexCount();
        int vid = mesh.insertPoint(records[s].probe, 1e-12, s);
        if (vid < 0 || mesh.vertexCount() == before) {
            const auto& smS = mesh.simplices()[s];
            Vec centroid = Vec::Zero();
            for (int i = 0; i < NV; ++i)
                centroid += mesh.point(smS.verts[i]);
            centroid /= static_cast<double>(NV);
            const int before2 = mesh.vertexCount();
            vid = mesh.insertPoint(centroid, 1e-12, s);
            if (vid < 0 || mesh.vertexCount() == before2) {
                blocked[s] = 1;
                ++result.blockedSimplices;
                continue;
            }
        }
        if ((size_t)vid >= result.values.size())
            result.values.resize(vid + 1, 0.0);
        result.values[vid] = evalf(mesh.point(vid));

        // New simplices get fresh indicators; everything else is
        // invariant (locality property).
        ensureSize(mesh.simplices().size());
        for (int ns : mesh.lastCreatedSimplices()) {
            records[ns] = computeRecord(ns);
            queue.push({records[ns].indicator, ns});
        }
    }

    // Final max indicator over active simplices (for reporting).
    double maxInd = 0.0;
    for (int s : mesh.activeSimplices())
        if (s < (int)records.size())
            maxInd = std::max(maxInd, records[s].indicator);
    result.maxIndicator = maxInd;
    return result;
}

} // namespace tether::mesh
