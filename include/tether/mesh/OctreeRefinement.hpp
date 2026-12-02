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
 *
 * Expensive objectives can optionally supply a BatchScalarFunction in
 * OctreeRefineConfig. The refinement decisions are unchanged; batching is
 * used only for groups of independent lattice/probe evaluations.
 */
#pragma once

#include "BatchScalarFunction.hpp"
#include "OctreeGrid.hpp"

#include <algorithm>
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
    /// Optional vectorized objective. When present it must implement the
    /// same mathematical function as the scalar argument of
    /// refineOctreeAdaptive; it is used only for independent evaluations.
    BatchScalarFunction<Dim> batch;
    /// Axis-selective (anisotropic) refinement: split each cell along the
    /// axis its interpolation error is attributed to, instead of the
    /// longest axis. In dimensions where the objective is smooth the mesh
    /// stays coarse, concentrating the vertex budget where curvature
    /// actually is — in high dimensions the vertex cost per split drops
    /// from the full 2^Dim fanout toward a single split plane.
    bool axisSelective = true;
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

namespace detail {

/**
 * Lattice-coordinate memoizer with batch priming.
 *
 * Probe and vertex positions in OctreeRefinement are exact lattice
 * positions. Adjacent cells therefore share many probes bit-exactly, and
 * the memo key is the integer lattice coordinate rather than a floating
 * point tolerance. prime() collects all not-yet-known positions first so
 * a backend can evaluate one large independent batch; value() then has
 * the scalar lookup semantics the refinement algorithm needs.
 */
template <int Dim>
class LatticeMemoBatchEvaluator {
public:
    using Vec = VecD<Dim>;
    using Coord = typename OctreeGrid<Dim>::Coord;

    LatticeMemoBatchEvaluator(
        const OctreeGrid<Dim>& grid,
        const std::function<double(const Vec&)>& scalar,
        const BatchScalarFunction<Dim>& batch,
        int& evaluations)
        : m_grid(grid), m_scalar(scalar), m_batch(batch),
          m_evaluations(evaluations) {}

    void prime(const std::vector<Vec>& points) {
        std::vector<Vec> missingPoints;
        std::vector<Coord> missingKeys;
        std::map<Coord, char> pending;
        for (const Vec& x : points) {
            const Coord key = m_grid.latticeOf(x);
            if (m_memo.find(key) != m_memo.end() ||
                pending.find(key) != pending.end())
                continue;
            pending[key] = 1;
            missingKeys.push_back(key);
            missingPoints.push_back(x);
        }
        if (missingPoints.empty())
            return;

        std::vector<double> values;
        if (m_batch) {
            evaluateScalarBatch<Dim>(m_scalar, m_batch, missingPoints, values);
            m_evaluations += static_cast<int>(missingPoints.size());
        } else {
            values.resize(missingPoints.size());
            for (size_t i = 0; i < missingPoints.size(); ++i) {
                ++m_evaluations;
                values[i] = m_scalar(missingPoints[i]);
            }
        }
        for (size_t i = 0; i < missingPoints.size(); ++i)
            m_memo[missingKeys[i]] = values[i];
    }

    double value(const Vec& x) {
        prime(std::vector<Vec>{x});
        return m_memo.at(m_grid.latticeOf(x));
    }

private:
    const OctreeGrid<Dim>& m_grid;
    std::function<double(const Vec&)> m_scalar;
    BatchScalarFunction<Dim> m_batch;
    int& m_evaluations;
    std::map<Coord, double> m_memo;
};

} // namespace detail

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

    // Uniform seeding: refine all leaves to seedDepth. Features
    // narrower than the initial single cell are invisible to ANY
    // error estimator — the RK45 step-size analogue.
    for (int depth = 0; depth < cfg.seedDepth; ++depth) {
        auto ls = grid.leaves();
        for (int c : ls)
            grid.refine(c);
    }

    detail::LatticeMemoBatchEvaluator<Dim> evalFm(
        grid, f, cfg.batch, res.evaluations);

    // Assign initial vertex values. Batching all independent positions at
    // once is a pure evaluation-order change, not a semantic one.
    {
        std::vector<VecD<Dim>> positions;
        positions.reserve(grid.vertices().size());
        for (const auto& v : grid.vertices())
            positions.push_back(grid.position(v.coord));
        evalFm.prime(positions);
        for (auto& v : grid.vertices()) {
            v.value = evalFm.value(grid.position(v.coord));
            v.assigned = true;
        }
    }

    const int NC = OctreeGrid<Dim>::NC;

    // Error indicator per leaf cell: max over probe points (center +
    // face centers) of |f - interp|, times the criticality weight.
    // Probe ordering is fixed: index 0 is the center, indices 1+2d and
    // 2+2d are the face centers perpendicular to axis d — the per-axis
    // grouping is what axis-selective refinement attributes error with.
    auto probePositions = [&](int cell) {
        const auto& c = grid.cells()[cell];
        std::vector<VecD<Dim>> out;
        using Coord = typename OctreeGrid<Dim>::Coord;
        // center
        {
            Coord cc = c.min;
            for (int d = 0; d < Dim; ++d)
                cc[d] += c.size[static_cast<size_t>(d)] / 2;
            out.push_back(grid.position(cc));
        }
        // face centers
        for (int d = 0; d < Dim; ++d)
            for (int side = 0; side < 2; ++side) {
                Coord cc = c.min;
                for (int dd = 0; dd < Dim; ++dd)
                    cc[dd] += c.size[static_cast<size_t>(dd)] / 2;
                cc[d] = c.min[d] + (side ? c.size[static_cast<size_t>(d)] : 0);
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

    // Indicator plus per-axis attribution. Face probes perpendicular to
    // axis d lie exactly on grid planes of axis d (xi_d ∈ {0,1}), so
    // their interpolation error carries no axis-d component — the center
    // probe carries all axes. score[d] = centerErr − maxFaceErr[d] is
    // therefore a signed measure of how much of the cell's error is
    // attributable to axis d: positive means the axis dominates and
    /// should be split. Heuristic, deterministic, and validated
    /// end-to-end by the conservativeness scans — refinement quality
    /// affects sharpness and vertex economy, never correctness.
    auto indicatorMAxes = [&](int cell, std::array<double, Dim>* axisScore) {
        const auto probes = probePositions(cell);
        evalFm.prime(probes);
        std::array<double, Dim> faceErr{};
        double centerErr = 0.0;
        double worst = 0.0;
        for (size_t pi = 0; pi < probes.size(); ++pi) {
            const auto& p = probes[pi];
            const double exact = evalFm.value(p);
            const double interp = grid.evalInLeaf(cell, p);
            double err = std::abs(exact - interp);
            if (cfg.weight)
                err *= cfg.weight(p);
            worst = std::max(worst, err);
            if (pi == 0) {
                centerErr = err;
            } else {
                const int d = static_cast<int>((pi - 1) / 2);
                faceErr[static_cast<size_t>(d)] =
                    std::max(faceErr[static_cast<size_t>(d)], err);
            }
        }
        if (axisScore)
            for (int d = 0; d < Dim; ++d)
                (*axisScore)[static_cast<size_t>(d)] =
                    centerErr - faceErr[static_cast<size_t>(d)];
        return worst;
    };
    auto indicatorM = [&](int cell) {
        return indicatorMAxes(cell, nullptr);
    };

    auto primeIndicators = [&](const std::vector<int>& cells) {
        std::vector<VecD<Dim>> all;
        for (int cell : cells) {
            const auto probes = probePositions(cell);
            all.insert(all.end(), probes.begin(), probes.end());
        }
        evalFm.prime(all);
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
        using Entry = std::pair<double, int>; // (indicator, cell)
        std::priority_queue<Entry> pq;
        std::map<int, double> ind; // cell -> cached indicator
        const auto initialLeaves = grid.leaves();
        primeIndicators(initialLeaves);
        for (int c : initialLeaves) {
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
            int splitAxis = -1;
            if (cfg.axisSelective) {
                std::array<double, Dim> score{};
                indicatorMAxes(cell, &score);
                // Attribute the split to the dominant-error axis; fall
                // back to the longest axis when no axis dominates (e.g.
                // balanced curvature) or the winning axis is already at
                // maximum dyadic depth.
                int bestAxis = -1;
                double bestScore = 0.0;
                for (int d = 0; d < Dim; ++d) {
                    if (score[static_cast<size_t>(d)] > bestScore &&
                        grid.cells()[cell].size[static_cast<size_t>(d)] >= 2) {
                        bestScore = score[static_cast<size_t>(d)];
                        bestAxis = d;
                    }
                }
                splitAxis = bestAxis; // -1 -> longest-axis fallback in refine()
            }
            const auto before = grid.cells().size();
            // New vertices are appended contiguously by splitRaw (grading
            // cascades included), and previously assigned vertices never
            // revert — scanning the whole vertex vector per split is an
            // unnecessary O(vertices) pass on top of refine() itself.
            const size_t vBefore = grid.vertices().size();
            grid.refine(cell, splitAxis);
            ind.erase(cell);

            std::vector<int> newLeaves;
            for (size_t nc = before; nc < grid.cells().size(); ++nc)
                if (grid.cells()[nc].leaf)
                    newLeaves.push_back(static_cast<int>(nc));

            // Values FIRST: indicators probe the interpolant, which is
            // meaningless until new vertex values are assigned. All
            // unassigned vertices are independent lattice positions and
            // can be evaluated in one batch.
            std::vector<VecD<Dim>> newPositions;
            for (size_t vi = vBefore; vi < grid.vertices().size(); ++vi)
                if (!grid.vertices()[vi].assigned)
                    newPositions.push_back(grid.position(grid.vertices()[vi].coord));
            evalFm.prime(newPositions);
            for (size_t vi = vBefore; vi < grid.vertices().size(); ++vi) {
                auto& v = grid.vertices()[vi];
                if (!v.assigned) {
                    v.value = evalFm.value(grid.position(v.coord));
                    v.assigned = true;
                }
            }

            // Prime all child-probe positions in a single batch before
            // computing the per-cell indicators. This preserves the exact
            // indicator arithmetic while avoiding many small backend
            // dispatches in high dimensions.
            primeIndicators(newLeaves);
            for (int nc : newLeaves) {
                const double e = indicatorM(nc);
                ind[nc] = e;
                pq.emplace(e, nc);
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
