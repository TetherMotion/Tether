/**
 * @file OctreeRefinement.hpp
 * @brief Greedy adaptive refinement driver for OctreeGrid — the
 *        RK45-analogous embedded error estimator: compare the exact
 *        function value at cell probe points against the interpolant
 *        of the current grid, split cells whose error exceeds the
 *        tolerance, repeat. Optional criticality weighting w(x)
 *        concentrates resolution at user-critical regions (e.g.
 *        singularity-adjacent configurations).
 *
 * Unlike the Delaunay path there are no geometric predicates here at
 * all: probes are exact lattice positions, insertion is integer
 * arithmetic, and quality is inherent (graded boxes). Termination is
 * guaranteed by the vertex/cell budget and the refinement-depth cap.
 */
#pragma once

#include "OctreeGrid.hpp"

#include <functional>
#include <map>
#include <queue>
#include <string>
#include <vector>

namespace tether::mesh {

template <int Dim>
struct OctreeRefineConfig {
    double tolAbs = 1e-3;    ///< absolute interpolation-error tolerance
    double tolRel = 1e-2;    ///< relative tolerance (fraction of value range)
    int maxVertices = 3000;  ///< vertex budget
    int seedDepth = 2;       ///< uniform seeding depth before adaptivity
    int maxDepth = 16;       ///< refinement depth cap (tree levels)
    /// Probe points per cell: center + face centers — RK45-style
    /// embedded comparison of exact vs interpolated values.
    /// Criticality weight w(x) — multiplies the error indicator.
    std::function<double(const VecD<Dim>&)> weight;
};

template <int Dim>
struct OctreeRefineResult {
    OctreeGrid<Dim> grid;
    bool converged = false;
    std::string terminationReason;
    int evaluations = 0;
    double worstError = 0.0;
    int worstCell = -1;
};

/**
 * Adaptively refine an OctreeGrid for function f over the box.
 * `assignValues` — when true (default), non-hanging vertex values are
 * assigned f(position) after each refinement round.
 */
template <int Dim>
OctreeRefineResult<Dim>
refineOctreeAdaptive(const VecD<Dim>& boxMin, const VecD<Dim>& boxMax,
                     const std::function<double(const VecD<Dim>&)>& f,
                     const OctreeRefineConfig<Dim>& cfg = {}) {
    OctreeRefineResult<Dim> res{OctreeGrid<Dim>(boxMin, boxMax), false, "", 0, 0.0, -1};
    auto& grid = res.grid;

    auto evalF = [&](const VecD<Dim>& x) {
        ++res.evaluations;
        return f(x);
    };

    // Uniform seeding: refine all leaves to seedDepth. Features
    // narrower than the initial single cell are invisible to ANY
    // error estimator — the RK45 step-size analogue.
    for (int depth = 0; depth < cfg.seedDepth; ++depth) {
        auto ls = grid.leaves();
        for (int c : ls)
            grid.refine(c);
    }
    // Assign initial vertex values.
    for (auto& v : grid.vertices()) {
        v.value = evalF(grid.position(v.coord));
        v.assigned = true;
    }

    const int NC = OctreeGrid<Dim>::NC;

    // Error indicator per leaf cell: max over probe points (center +
    // face centers) of |f - interp|, times the criticality weight.
    auto probePositions = [&](int cell) {
        const auto& c = grid.cells()[cell];
        std::vector<VecD<Dim>> out;
        using Coord = typename OctreeGrid<Dim>::Coord;
        // center
        {
            Coord cc = c.min;
            for (int d = 0; d < Dim; ++d)
                cc[d] += c.size / 2;
            out.push_back(grid.position(cc));
        }
        // face centers
        for (int d = 0; d < Dim; ++d)
            for (int side = 0; side < 2; ++side) {
                Coord cc = c.min;
                for (int dd = 0; dd < Dim; ++dd)
                    cc[dd] += c.size / 2;
                cc[d] = c.min[d] + (side ? c.size : 0);
                out.push_back(grid.position(cc));
            }
        return out;
    };

    double valueRange = 1.0;
    {
        double mn = 1e300, mx = -1e300;
        for (const auto& v : grid.vertices()) {
            mn = std::min(mn, v.value);
            mx = std::max(mx, v.value);
        }
        valueRange = std::max(mx - mn, 1e-300);
    }

    auto indicator = [&](int cell) {
        double worst = 0.0;
        for (const auto& p : probePositions(cell)) {
            const double exact = evalF(p);
            const double interp = grid.evalInLeaf(cell, p);
            double err = std::abs(exact - interp);
            if (cfg.weight)
                err *= cfg.weight(p);
            worst = std::max(worst, err);
        }
        return worst;
    };

    const double tol =
        std::max(cfg.tolAbs, cfg.tolRel * valueRange);

    // Greedy loop with per-leaf cached indicators. Key insight: the
    // interpolant inside an unrefined cell is refinement-invariant
    // (values at fixed lattice positions never move), so an indicator
    // computed at leaf birth stays valid for the leaf's lifetime —
    // no staleness, no rescans. Probe positions are exact lattice
    // points, so f evaluations memoize exactly across shared faces.
    {
        // f-evaluation memo keyed by lattice coords.
        std::map<typename OctreeGrid<Dim>::Coord, double> fmemo;
        auto evalFm = [&](const VecD<Dim>& x) {
            const auto key = grid.latticeOf(x);
            auto it = fmemo.find(key);
            if (it != fmemo.end())
                return it->second;
            const double val = evalF(x);
            fmemo[key] = val;
            return val;
        };
        auto indicatorM = [&](int cell) {
            double worst = 0.0;
            for (const auto& p : probePositions(cell)) {
                const double exact = evalFm(p);
                const double interp = grid.evalInLeaf(cell, p);
                double err = std::abs(exact - interp);
                if (cfg.weight)
                    err *= cfg.weight(p);
                worst = std::max(worst, err);
            }
            return worst;
        };

        using Entry = std::pair<double, int>; // (indicator, cell)
        std::priority_queue<Entry> pq;
        std::map<int, double> ind; // cell -> cached indicator
        for (int c : grid.leaves()) {
            const double e = indicatorM(c);
            ind[c] = e;
            pq.emplace(e, c);
        }

        for (int round = 0; round < 200000; ++round) {
            if (grid.vertexCount() >= cfg.maxVertices) {
                res.terminationReason = "vertex budget exhausted";
                break;
            }
            if (pq.empty()) {
                res.converged = true;
                res.terminationReason = "no refinable cells";
                break;
            }
            auto [err, cell] = pq.top();
            pq.pop();
            // Skip entries for cells since refined or superseded.
            if (cell >= (int)grid.cells().size() || !grid.cells()[cell].leaf)
                continue;
            auto it = ind.find(cell);
            if (it == ind.end() || it->second != err)
                continue;
            if (grid.cells()[cell].level >= cfg.maxDepth)
                continue; // unrefinable — drop, keep scanning the queue
            res.worstError = err;
            res.worstCell = cell;
            if (err <= tol) {
                // The queue is ordered — everything else is smaller.
                res.converged = true;
                res.terminationReason = "tolerance met";
                break;
            }
            const auto before = grid.cells().size();
            grid.refine(cell);
            ind.erase(cell);
            // Values FIRST: indicators probe the interpolant, which is
            // meaningless until new vertex values are assigned.
            for (auto& v : grid.vertices())
                if (!v.assigned) {
                    v.value = evalFm(grid.position(v.coord));
                    v.assigned = true;
                }
            // New leaves: children of the split cell plus any cells
            // born through the grading cascade. (Grading-split
            // pre-existing leaves stop being leaves; their stale queue
            // entries die on pop.)
            for (size_t nc = before; nc < grid.cells().size(); ++nc) {
                if (!grid.cells()[nc].leaf)
                    continue;
                const double e = indicatorM((int)nc);
                ind[(int)nc] = e;
                pq.emplace(e, (int)nc);
            }
        }
        if (res.terminationReason.empty())
            res.terminationReason = "round cap reached";
    }
    if (res.terminationReason.empty())
        res.terminationReason = "round cap reached";
    return res;
}

} // namespace tether::mesh
