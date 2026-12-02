/**
 * @file OctreeInflation.hpp
 * @brief Conservative vertex-value inflation for OctreeGrid and the
 *        a-posteriori validation scan — the conservative upper-bound
 *        machinery for the octree path.
 *
 * Construction (see project discussion): every vertex value is raised
 * to the maximum function value over every leaf cell touching it
 * (ring dilation). Then every corner of every cell individually
 * dominates the function on the whole cell, and since multilinear
 * interpolation is a convex combination — positive weights summing
 * to one — the interpolant inherits the upper-bound property
 * automatically, hanging-node constraints included (they are convex
 * combinations of coarser corners, which dominate their own cells —
 * a superset region argument applies).
 *
 * Per-cell maxima of a smooth function are found by lattice sampling
 * plus Nelder-Mead polishing — pure sampling systematically misses
 * oscillatory extrema (the lattice whack-a-mole failure mode).
 *
 * Expensive objectives can optionally be evaluated through a
 * BatchScalarFunction. The batched Nelder-Mead driver advances every
 * leaf-cell simplex independently but evaluates the independent points
 * of all cells together. Each cell follows the same branch decisions as
 * the scalar implementation, so batching changes evaluation scheduling,
 * not the mathematical construction.
 */
#pragma once

#include "BatchScalarFunction.hpp"
#include "OctreeGrid.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <span>
#include <thread>
#include <unordered_map>
#include <vector>
#include <algorithm>

namespace tether::mesh {

namespace detail {

/**
 * Bit-exact memoizer for deterministic scalar functions on VecD<Dim>.
 *
 * Keys are the raw bit patterns of the coordinate doubles, compared
 * lexicographically. This is exact — never approximate: identical bit
 * patterns are guaranteed to produce identical results from a
 * deterministic function, and distinct bit patterns simply miss the
 * cache and evaluate again. Bit comparison (rather than operator< on
 * doubles) keeps +0.0/-0.0 distinct and is immune to NaN oddities.
 *
 * The lattice seeds of per-cell maximization coincide bit-exactly
 * across adjacent cells wherever a lattice point is shared, because
 * those positions derive from the same integer lattice coordinates
 * through identical arithmetic. Inflation therefore amortizes the
 * shared seed evaluations — in dimension D the naive cost is
 * (ns+1)^D seeds per cell times 2^D-ish cells touching each vertex,
 * which is prohibitive in 6D/7D without memoization.
 */
template <int Dim>
class BitExactMemo {
public:
    using Key = std::array<uint64_t, Dim>;

    static Key keyOf(const VecD<Dim>& x) {
        Key key;
        for (int d = 0; d < Dim; ++d) {
            uint64_t bits = 0;
            const double v = x[d];
            static_assert(sizeof(bits) == sizeof(v));
            std::memcpy(&bits, &v, sizeof(bits));
            key[static_cast<size_t>(d)] = bits;
        }
        return key;
    }

    explicit BitExactMemo(std::function<double(const VecD<Dim>&)> f)
        : m_f(std::move(f)) {}

    double operator()(const VecD<Dim>& x) {
        const Key key = keyOf(x);
        const auto it = m_cache.find(key);
        if (it != m_cache.end()) {
            ++m_hits;
            return it->second;
        }
        const double value = m_f(x);
        m_cache.emplace(key, value);
        ++m_misses;
        return value;
    }

    /// Lookup without evaluating. Intended for batch frontends that
    /// deduplicate misses before sending them to a vectorized backend.
    bool lookup(const VecD<Dim>& x, double& value) const {
        const auto it = m_cache.find(keyOf(x));
        if (it == m_cache.end())
            return false;
        value = it->second;
        return true;
    }

    /// Insert a value already evaluated externally. This is counted as a
    /// miss because it represents one real objective evaluation, even
    /// though the evaluation did not enter through operator().
    void insertEvaluated(const VecD<Dim>& x, double value) {
        m_cache[keyOf(x)] = value;
        ++m_misses;
    }

    uint64_t hits() const { return m_hits; }
    uint64_t misses() const { return m_misses; }
    size_t size() const { return m_cache.size(); }

private:
    std::function<double(const VecD<Dim>&)> m_f;
    struct KeyHash {
        size_t operator()(const Key& k) const {
            uint64_t h = 14695981039346656037ULL;
            for (int d = 0; d < Dim; ++d) {
                uint64_t bits = k[static_cast<size_t>(d)];
                for (int b = 0; b < 8; ++b) {
                    h ^= (bits & 0xff);
                    h *= 1099511628211ULL;
                    bits >>= 8;
                }
            }
            return static_cast<size_t>(h);
        }
    };
    /// Point lookups only — ordering is never observed, so a hash table
    /// replaces the red-black tree purely as a constant-factor host
    /// optimization. Keys remain exact bit patterns; hashing is exact.
    std::unordered_map<Key, double, KeyHash> m_cache;
    uint64_t m_hits = 0;
    uint64_t m_misses = 0;
};

} // namespace detail

template <int Dim>
struct OctreeInflationConfig {
    int latticeSamples = 3;    ///< samples per axis inside each cell
    bool nelderMead = true;    ///< polish cell maxima
    int nelderMeadIters = 60;
    double marginRel = 0.0;    ///< additional relative safety margin
    double marginAbs = 0.0;    ///< additional absolute safety margin
    /// Optional vectorized objective. It must implement the same
    /// mathematical function as the scalar argument of inflateOctree.
    BatchScalarFunction<Dim> batch;
    /// Worker threads for the shard-parallel batched Nelder-Mead driver.
    /// 1 = serial (default), >1 or 0 (hardware concurrency) shards cells
    /// across workers. Sharding is exact — per-cell results are
    /// independent of shard composition — but measured end-to-end it is
    /// a pessimization on evaluation-bound backends: shard-smaller
    /// batches lose vectorization efficiency and dispatch serialization
    /// through the backend mutex costs more than the parallelized
    /// bookkeeping saves. Retained as an opt-in because the trade may
    /// invert for very cheap evaluators on many-core hosts.
    int nelderMeadThreads = 1;
};

namespace detail {

/// Nelder-Mead maximization of f over the box [lo,hi], starting from
/// the best of the given seed points. Compact offline-purpose
/// implementation — box constraints by clipping.
/// Overload accepting pre-evaluated seeds — the caller memoizes seed
/// evaluations across cells (they coincide bit-exactly at shared lattice
/// points), while the Nelder-Mead iterations below evaluate continuous,
/// non-shared positions and are not worth caching.
template <int Dim>
double maximizeOnBox(const std::function<double(const VecD<Dim>&)>& f,
                     const VecD<Dim>& lo, const VecD<Dim>& hi,
                     const std::vector<std::pair<VecD<Dim>, double>>& seeds,
                     int iters) {
    auto clip = [&](VecD<Dim> x) {
        for (int d = 0; d < Dim; ++d)
            x[d] = std::min(hi[d], std::max(lo[d], x[d]));
        return x;
    };
    // Find best seed.
    VecD<Dim> best;
    double bestV = -1e300;
    for (const auto& s : seeds) {
        if (s.second > bestV) {
            bestV = s.second;
            best = s.first;
        }
    }
    // Simplex around best seed.
    constexpr int NV = Dim + 1;
    std::array<VecD<Dim>, NV> sx;
    std::array<double, NV> sv;
    sx[0] = best;
    for (int d = 0; d < Dim; ++d) {
        sx[d + 1] = best;
        sx[d + 1][d] += 0.05 * (hi[d] - lo[d]);
        sx[d + 1] = clip(sx[d + 1]);
    }
    for (int i = 0; i < NV; ++i)
        sv[i] = f(sx[i]);
    for (int it = 0; it < iters; ++it) {
        // Sort ascending by value — worst first.
        std::vector<int> ord(NV);
        for (int i = 0; i < NV; ++i)
            ord[i] = i;
        std::sort(ord.begin(), ord.end(),
                  [&](int a, int b) { return sv[a] < sv[b]; });
        const int worst = ord[0], best2 = ord[NV - 1];
        // Centroid of all but worst.
        VecD<Dim> cen = VecD<Dim>::Zero();
        for (int i = 1; i < NV; ++i)
            cen += sx[ord[i]];
        cen /= Dim;
        // Reflection (maximization: reflect worst away).
        VecD<Dim> refl = clip(cen + (cen - sx[worst]));
        const double vr = f(refl);
        if (vr > sv[best2]) {
            // Expansion.
            VecD<Dim> exp2 = clip(cen + 2.0 * (refl - cen));
            const double ve = f(exp2);
            if (ve > vr) {
                sx[worst] = exp2;
                sv[worst] = ve;
            } else {
                sx[worst] = refl;
                sv[worst] = vr;
            }
        } else if (vr > sv[ord[NV - 2]]) {
            sx[worst] = refl;
            sv[worst] = vr;
        } else {
            // Contraction.
            VecD<Dim> con = clip(cen + 0.5 * (sx[worst] - cen));
            const double vc = f(con);
            if (vc > sv[worst]) {
                sx[worst] = con;
                sv[worst] = vc;
            } else {
                // Shrink toward best.
                for (int i = 0; i < NV; ++i)
                    if (ord[i] != best2) {
                        sx[ord[i]] = clip(sx[best2] + 0.5 * (sx[ord[i]] - sx[best2]));
                        sv[ord[i]] = f(sx[ord[i]]);
                    }
            }
        }
    }
    double out = -1e300;
    for (int i = 0; i < NV; ++i)
        out = std::max(out, sv[i]);
    return out;
}

/**
 * Batched counterpart of maximizeOnBox for a vector of independent boxes.
 * Every box owns one simplex. All reflection points (and then all
 * expansion/contraction/shrink points) are evaluated together, but each
 * simplex applies exactly the same branch conditions as the scalar
 * implementation above. There is deliberately no cross-cell adaptation:
 * the result for cell i must be independent of which other cells are in
 * the batch.
 */
template <int Dim>
std::vector<double> maximizeOnBoxesBatchedSerial(
    const BatchScalarFunction<Dim>& batch,
    std::span<const VecD<Dim>> lo,
    std::span<const VecD<Dim>> hi,
    std::span<const std::vector<std::pair<VecD<Dim>, double>>> seeds,
    int iters) {
    if (!batch)
        throw std::invalid_argument("maximizeOnBoxesBatched: empty batch objective");
    const size_t n = lo.size();
    if (hi.size() != n || seeds.size() != n)
        throw std::invalid_argument("maximizeOnBoxesBatched: input size mismatch");
    constexpr int NV = Dim + 1;

    auto evaluate = [&](const std::vector<VecD<Dim>>& points,
                        std::vector<double>& values) {
        if (points.empty()) {
            values.clear();
            return;
        }
        batch(points, values);
        if (values.size() != points.size())
            throw std::runtime_error(
                "maximizeOnBoxesBatched: batch implementation returned wrong result size");
    };

    struct State {
        std::array<VecD<Dim>, NV> sx;
        std::array<double, NV> sv;
    };
    std::vector<State> states(n);

    // Initial simplex around the best pre-evaluated seed for every cell.
    std::vector<VecD<Dim>> initialPoints;
    initialPoints.reserve(n * NV);
    for (size_t cell = 0; cell < n; ++cell) {
        if (seeds[cell].empty())
            throw std::invalid_argument("maximizeOnBoxesBatched: empty seed set");
        auto clip = [&](VecD<Dim> x) {
            for (int d = 0; d < Dim; ++d)
                x[d] = std::min(hi[cell][d], std::max(lo[cell][d], x[d]));
            return x;
        };
        VecD<Dim> best;
        double bestV = -1e300;
        for (const auto& s : seeds[cell]) {
            if (s.second > bestV) {
                bestV = s.second;
                best = s.first;
            }
        }
        State& st = states[cell];
        st.sx[0] = best;
        for (int d = 0; d < Dim; ++d) {
            st.sx[d + 1] = best;
            st.sx[d + 1][d] += 0.05 * (hi[cell][d] - lo[cell][d]);
            st.sx[d + 1] = clip(st.sx[d + 1]);
        }
        for (int i = 0; i < NV; ++i)
            initialPoints.push_back(st.sx[i]);
    }
    std::vector<double> initialValues;
    evaluate(initialPoints, initialValues);
    for (size_t cell = 0; cell < n; ++cell)
        for (int i = 0; i < NV; ++i)
            states[cell].sv[i] = initialValues[cell * NV + static_cast<size_t>(i)];

    struct StepInfo {
        std::array<int, NV> ord{};
        int worst = 0;
        int secondWorst = 0;
        int best = 0;
        VecD<Dim> centroid = VecD<Dim>::Zero();
        VecD<Dim> reflected = VecD<Dim>::Zero();
    };

    for (int iter = 0; iter < iters; ++iter) {
        std::vector<StepInfo> steps(n);
        std::vector<VecD<Dim>> reflectionPoints;
        reflectionPoints.reserve(n);

        for (size_t cell = 0; cell < n; ++cell) {
            State& st = states[cell];
            StepInfo& step = steps[cell];
            for (int i = 0; i < NV; ++i)
                step.ord[static_cast<size_t>(i)] = i;
            std::sort(step.ord.begin(), step.ord.end(),
                      [&](int a, int b) { return st.sv[a] < st.sv[b]; });
            step.worst = step.ord[0];
            step.secondWorst = step.ord[NV - 2];
            step.best = step.ord[NV - 1];

            step.centroid = VecD<Dim>::Zero();
            for (int i = 1; i < NV; ++i)
                step.centroid += st.sx[step.ord[static_cast<size_t>(i)]];
            step.centroid /= Dim;

            auto clip = [&](VecD<Dim> x) {
                for (int d = 0; d < Dim; ++d)
                    x[d] = std::min(hi[cell][d], std::max(lo[cell][d], x[d]));
                return x;
            };
            step.reflected = clip(step.centroid + (step.centroid - st.sx[step.worst]));
            reflectionPoints.push_back(step.reflected);
        }

        std::vector<double> reflectionValues;
        evaluate(reflectionPoints, reflectionValues);

        struct SecondaryEval {
            int cell;
            bool expansion;
            VecD<Dim> point;
            VecD<Dim> reflected;
            double reflectionValue;
        };
        std::vector<SecondaryEval> secondary;
        secondary.reserve(n);

        for (size_t cell = 0; cell < n; ++cell) {
            State& st = states[cell];
            const StepInfo& step = steps[cell];
            const double vr = reflectionValues[cell];
            auto clip = [&](VecD<Dim> x) {
                for (int d = 0; d < Dim; ++d)
                    x[d] = std::min(hi[cell][d], std::max(lo[cell][d], x[d]));
                return x;
            };
            if (vr > st.sv[step.best]) {
                const VecD<Dim> expanded = clip(
                    step.centroid + 2.0 * (step.reflected - step.centroid));
                secondary.push_back({static_cast<int>(cell), true, expanded,
                                     step.reflected, vr});
            } else if (vr > st.sv[step.secondWorst]) {
                st.sx[step.worst] = step.reflected;
                st.sv[step.worst] = vr;
            } else {
                const VecD<Dim> contracted = clip(
                    step.centroid + 0.5 * (st.sx[step.worst] - step.centroid));
                secondary.push_back({static_cast<int>(cell), false, contracted,
                                     step.reflected, vr});
            }
        }

        std::vector<VecD<Dim>> secondaryPoints;
        secondaryPoints.reserve(secondary.size());
        for (const auto& s : secondary)
            secondaryPoints.push_back(s.point);
        std::vector<double> secondaryValues;
        evaluate(secondaryPoints, secondaryValues);

        std::vector<int> shrinkCells;
        for (size_t k = 0; k < secondary.size(); ++k) {
            const auto& se = secondary[k];
            State& st = states[static_cast<size_t>(se.cell)];
            const StepInfo& step = steps[static_cast<size_t>(se.cell)];
            const double value = secondaryValues[k];
            if (se.expansion) {
                if (value > se.reflectionValue) {
                    st.sx[step.worst] = se.point;
                    st.sv[step.worst] = value;
                } else {
                    st.sx[step.worst] = se.reflected;
                    st.sv[step.worst] = se.reflectionValue;
                }
            } else {
                if (value > st.sv[step.worst]) {
                    st.sx[step.worst] = se.point;
                    st.sv[step.worst] = value;
                } else {
                    shrinkCells.push_back(se.cell);
                }
            }
        }

        if (!shrinkCells.empty()) {
            struct Rewrite {
                int cell;
                int vertex;
            };
            std::vector<Rewrite> rewrites;
            std::vector<VecD<Dim>> shrinkPoints;
            for (int cellIndex : shrinkCells) {
                const size_t cell = static_cast<size_t>(cellIndex);
                State& st = states[cell];
                const StepInfo& step = steps[cell];
                auto clip = [&](VecD<Dim> x) {
                    for (int d = 0; d < Dim; ++d)
                        x[d] = std::min(hi[cell][d], std::max(lo[cell][d], x[d]));
                    return x;
                };
                for (int i = 0; i < NV; ++i) {
                    const int idx = step.ord[static_cast<size_t>(i)];
                    if (idx == step.best)
                        continue;
                    const VecD<Dim> p = clip(
                        st.sx[step.best] + 0.5 * (st.sx[idx] - st.sx[step.best]));
                    shrinkPoints.push_back(p);
                    rewrites.push_back({cellIndex, idx});
                }
            }
            std::vector<double> shrinkValues;
            evaluate(shrinkPoints, shrinkValues);
            for (size_t k = 0; k < rewrites.size(); ++k) {
                states[static_cast<size_t>(rewrites[k].cell)].sx[rewrites[k].vertex] =
                    shrinkPoints[k];
                states[static_cast<size_t>(rewrites[k].cell)].sv[rewrites[k].vertex] =
                    shrinkValues[k];
            }
        }
    }

    std::vector<double> out(n, -1e300);
    for (size_t cell = 0; cell < n; ++cell)
        for (int i = 0; i < NV; ++i)
            out[cell] = std::max(out[cell], states[cell].sv[i]);
    return out;
}

/**
 * Shard-parallel counterpart driver. The per-cell maximization result is
 * documented to be independent of batch composition — every simplex
 * follows the same branch decisions and the batch contract is exact
 * per-point evaluation — so partitioning cells across threads produces
 * bit-identical results while the serial host bookkeeping (sorting,
 * centroids, clipping per cell per iteration) parallelizes near-linearly.
 *
 * The shared batch objective is serialized through a mutex: accelerated
 * backends are not required to be thread-safe (the Vulkan evaluator is
 * explicitly not), and evaluation is typically fast compared with the
 * host-side simplex bookkeeping this parallelizes. While one shard is
 * inside its dispatch the others overlap their bookkeeping phases.
 *
 * threads: 0 = hardware concurrency, 1 = serial, capped so every shard
 * holds enough cells to amortize dispatch synchronization.
 */
template <int Dim>
std::vector<double> maximizeOnBoxesBatched(
    const BatchScalarFunction<Dim>& batch,
    std::span<const VecD<Dim>> lo,
    std::span<const VecD<Dim>> hi,
    std::span<const std::vector<std::pair<VecD<Dim>, double>>> seeds,
    int iters, int threads = 0) {
    const size_t n = lo.size();
    if (threads == 0)
        threads = static_cast<int>(std::thread::hardware_concurrency());
    if (threads < 1)
        threads = 1;
    // At least ~64 cells per shard — below that the synchronization
    // overhead exceeds the bookkeeping being parallelized.
    const size_t maxUseful = std::max<size_t>(1, n / 64);
    const int t = static_cast<int>(
        std::min<size_t>(static_cast<size_t>(threads), maxUseful));
    if (t <= 1)
        return maximizeOnBoxesBatchedSerial<Dim>(batch, lo, hi, seeds, iters);

    // Contiguous shards: costs per cell are uniform, and contiguity
    // keeps shard-local vectors cache-friendly.
    std::mutex batchMutex;
    auto guardedBatch = [&](const std::vector<VecD<Dim>>& points,
                            std::vector<double>& values) {
        std::lock_guard<std::mutex> lock(batchMutex);
        batch(points, values);
    };

    std::vector<std::vector<double>> shardResults(static_cast<size_t>(t));
    std::vector<std::thread> workers;
    workers.reserve(static_cast<size_t>(t));
    for (int shard = 0; shard < t; ++shard) {
        const size_t begin = n * static_cast<size_t>(shard) / static_cast<size_t>(t);
        const size_t end = n * static_cast<size_t>(shard + 1) / static_cast<size_t>(t);
        workers.emplace_back([&, begin, end, shard] {
            shardResults[static_cast<size_t>(shard)] =
                maximizeOnBoxesBatchedSerial<Dim>(
                    guardedBatch,
                    std::span<const VecD<Dim>>(lo).subspan(begin, end - begin),
                    std::span<const VecD<Dim>>(hi).subspan(begin, end - begin),
                    std::span<const std::vector<std::pair<VecD<Dim>, double>>>(
                        seeds).subspan(begin, end - begin),
                    iters);
        });
    }
    for (auto& w : workers)
        w.join();

    std::vector<double> out;
    out.reserve(n);
    for (const auto& sr : shardResults)
        out.insert(out.end(), sr.begin(), sr.end());
    return out;
}

} // namespace detail

namespace detail {

template <int Dim>
void inflateOctreeBatched(OctreeGrid<Dim>& grid,
                          const BatchScalarFunction<Dim>& batch,
                          const OctreeInflationConfig<Dim>& cfg) {
    using Coord = typename OctreeGrid<Dim>::Coord;
    constexpr int NC = OctreeGrid<Dim>::NC;
    const std::vector<int> leaves = grid.leaves();
    const size_t leafCount = leaves.size();

    // First pass: enumerate every lattice seed and deduplicate bit-exactly
    // across cells before evaluating anything. Positions are regenerated
    // in the identical arithmetic order in the second pass, so the same
    // bit keys are produced without storing one copy per cell.
    std::vector<VecD<Dim>> uniqueSeedPoints;
    struct SeedKeyHash {
        size_t operator()(const typename BitExactMemo<Dim>::Key& k) const {
            uint64_t h = 14695981039346656037ULL;
            for (int d = 0; d < Dim; ++d) {
                uint64_t bits = k[static_cast<size_t>(d)];
                for (int b = 0; b < 8; ++b) {
                    h ^= (bits & 0xff);
                    h *= 1099511628211ULL;
                    bits >>= 8;
                }
            }
            return static_cast<size_t>(h);
        }
    };
    std::unordered_map<typename BitExactMemo<Dim>::Key, size_t, SeedKeyHash> uniqueSeedIndex;
    uniqueSeedIndex.reserve(leafCount * 4);
    uniqueSeedPoints.reserve(leafCount * 4);
    const int ns = cfg.latticeSamples;
    if (ns < 1)
        throw std::invalid_argument("inflateOctree: latticeSamples must be >= 1");
    const int seedsPerCell = [&] {
        int t = 1;
        for (int d = 0; d < Dim; ++d)
            t *= (ns + 1);
        return t;
    }();

    auto cellBox = [&](int cell, VecD<Dim>& lo, VecD<Dim>& hi) {
        const auto& c = grid.cells()[cell];
        lo = grid.position(c.min);
        Coord cornerMax = c.min;
        for (int d = 0; d < Dim; ++d)
            cornerMax[d] += c.size[static_cast<size_t>(d)];
        hi = grid.position(cornerMax);
    };

    // Single enumeration pass: per-cell seed indices into the
    // deduplicated point list are stored as they are built, so the
    // gather below needs no second lattice reconstruction and no second
    // round of hash lookups — historically the largest serial host cost
    // of inflation in high dimensions ((ns+1)^Dim positions per cell,
    // twice). Positions are regenerated in the identical arithmetic
    // order, so per-cell seed ordering is unchanged.
    std::vector<std::vector<size_t>> cellSeedIndex(leafCount);
    for (size_t li = 0; li < leafCount; ++li) {
        VecD<Dim> lo, hi;
        cellBox(leaves[li], lo, hi);
        auto& indices = cellSeedIndex[li];
        indices.reserve(static_cast<size_t>(seedsPerCell));
        for (int t = 0; t < seedsPerCell; ++t) {
            int rem = t;
            VecD<Dim> p;
            for (int d = 0; d < Dim; ++d) {
                const int k = rem % (ns + 1);
                rem /= (ns + 1);
                p[d] = lo[d] + (hi[d] - lo[d]) * double(k) / double(ns);
            }
            const auto key = BitExactMemo<Dim>::keyOf(p);
            const auto [it, inserted] =
                uniqueSeedIndex.emplace(key, uniqueSeedPoints.size());
            if (inserted)
                uniqueSeedPoints.push_back(p);
            indices.push_back(it->second);
        }
    }

    std::vector<double> uniqueSeedValues;
    if (!uniqueSeedPoints.empty()) {
        batch(uniqueSeedPoints, uniqueSeedValues);
        if (uniqueSeedValues.size() != uniqueSeedPoints.size())
            throw std::runtime_error(
                "inflateOctreeBatched: batch implementation returned wrong result size");
    }

    std::vector<VecD<Dim>> lo(leafCount), hi(leafCount);
    std::vector<std::vector<std::pair<VecD<Dim>, double>>> seeds(leafCount);
    std::vector<double> seedMax(leafCount, -1e300);
    for (size_t li = 0; li < leafCount; ++li) {
        cellBox(leaves[li], lo[li], hi[li]);
        seeds[li].reserve(static_cast<size_t>(seedsPerCell));
        // Rebuild positions in enumeration order — identical arithmetic
        // to the first pass, but now without any hash lookups: seed
        // values come straight from the stored dedup indices.
        for (int t = 0; t < seedsPerCell; ++t) {
            int rem = t;
            VecD<Dim> p;
            for (int d = 0; d < Dim; ++d) {
                const int k = rem % (ns + 1);
                rem /= (ns + 1);
                p[d] = lo[li][d] + (hi[li][d] - lo[li][d]) * double(k) / double(ns);
            }
            const double value = uniqueSeedValues[cellSeedIndex[li][static_cast<size_t>(t)]];
            seeds[li].emplace_back(p, value);
            seedMax[li] = std::max(seedMax[li], value);
        }
    }

    std::vector<double> cellMax(grid.cells().size(), -1e300);
    if (cfg.nelderMead) {
        const std::vector<double> polished = maximizeOnBoxesBatched<Dim>(
            batch, lo, hi, seeds, cfg.nelderMeadIters, cfg.nelderMeadThreads);
        for (size_t li = 0; li < leafCount; ++li)
            cellMax[leaves[li]] = std::max(seedMax[li], polished[li]);
    } else {
        for (size_t li = 0; li < leafCount; ++li)
            cellMax[leaves[li]] = seedMax[li];
    }

    // Ring dilation: every vertex adopts the max over touching cells.
    // The writes below change vertex values without any structural
    // refinement — invalidate memoized constrained-value resolutions or
    // subsequent interpolant evaluations would reuse pre-inflation
    // hanging-node constraints.
    grid.invalidateCornerCache();
    // Ring dilation: every vertex adopts the max over touching cells.
    // Vertices are independent — reads are shared/immutable and writes
    // are disjoint per vertex, so results are bit-identical under
    // parallel chunking. The per-vertex cost is 2^Dim tree descents,
    // the second-largest serial host cost of inflation.
    {
        auto& verts = grid.vertices();
        const size_t nv = verts.size();
        unsigned nthreads = std::thread::hardware_concurrency();
        if (nthreads < 1)
            nthreads = 1;
        const size_t maxUseful = std::max<size_t>(1, nv / 256);
        const int t = static_cast<int>(std::min<size_t>(nthreads, maxUseful));
        const int64_t root = int64_t{1} << OctreeGrid<Dim>::maxDepth;
        auto dilate = [&](size_t begin, size_t end) {
            for (size_t vi = begin; vi < end; ++vi) {
                auto& v = verts[vi];
                double mx = v.value; // never below its own exact value
                for (int bits = 0; bits < NC; ++bits) {
                    Coord probe = v.coord;
                    for (int d = 0; d < Dim; ++d)
                        probe[d] += (bits & (1 << d)) ? 1 : -1;
                    bool inside = true;
                    for (int d = 0; d < Dim; ++d)
                        if (probe[d] < 0 || probe[d] > root)
                            inside = false;
                    if (!inside)
                        continue;
                    const int leaf = grid.leafAt(probe);
                    mx = std::max(mx, cellMax[leaf]);
                }
                mx += cfg.marginAbs + cfg.marginRel * std::abs(mx);
                v.value = std::max(v.value, mx);
            }
        };
        if (t <= 1) {
            dilate(0, nv);
        } else {
            std::vector<std::thread> pool;
            pool.reserve(static_cast<size_t>(t));
            for (int shard = 0; shard < t; ++shard) {
                const size_t begin = nv * static_cast<size_t>(shard) / static_cast<size_t>(t);
                const size_t end = nv * static_cast<size_t>(shard + 1) / static_cast<size_t>(t);
                pool.emplace_back(dilate, begin, end);
            }
            for (auto& th : pool)
                th.join();
        }
    }
}

} // namespace detail

/**
 * Inflate vertex values of the grid so the interpolant
 * conservatively dominates f everywhere. Vertex values must already
 * equal f at their positions (the driver does this); inflation only
 * ever raises values.
 */
template <int Dim>
void inflateOctree(OctreeGrid<Dim>& grid,
                   const std::function<double(const VecD<Dim>&)>& f,
                   const OctreeInflationConfig<Dim>& cfg = {}) {
    if (cfg.batch) {
        detail::inflateOctreeBatched<Dim>(grid, cfg.batch, cfg);
        return;
    }

    using Coord = typename OctreeGrid<Dim>::Coord;
    constexpr int NC = OctreeGrid<Dim>::NC;
    // Lattice seed evaluations are memoized bit-exactly across cells:
    // seeds at shared lattice points have bit-identical coordinates, and
    // in high dimensions (ns+1)^Dim seeds per cell is otherwise
    // prohibitive — e.g. 4^6 = 4096 per cell at the default latticeSamples.
    detail::BitExactMemo<Dim> memo(f);
    // Per-leaf cell maxima.
    std::vector<double> cellMax(grid.cells().size(), -1e300);
    for (int cell : grid.leaves()) {
        const auto& c = grid.cells()[cell];
        const VecD<Dim> lo = grid.position(c.min);
        Coord cornerMax = c.min;
        for (int d = 0; d < Dim; ++d)
            cornerMax[d] += c.size[static_cast<size_t>(d)];
        const VecD<Dim> hi = grid.position(cornerMax);
        // Lattice seeds, pre-evaluated through the memo.
        std::vector<std::pair<VecD<Dim>, double>> seeds;
        const int ns = cfg.latticeSamples;
        const int total = [&] {
            int t = 1;
            for (int d = 0; d < Dim; ++d)
                t *= (ns + 1);
            return t;
        }();
        for (int t = 0; t < total; ++t) {
            int rem = t;
            VecD<Dim> p;
            for (int d = 0; d < Dim; ++d) {
                const int k = rem % (ns + 1);
                rem /= (ns + 1);
                p[d] = lo[d] + (hi[d] - lo[d]) * double(k) / double(ns);
            }
            seeds.emplace_back(p, memo(p));
        }
        double mx = -1e300;
        if (cfg.nelderMead) {
            mx = detail::maximizeOnBox<Dim>(f, lo, hi, seeds, cfg.nelderMeadIters);
        } else {
            for (const auto& s : seeds)
                mx = std::max(mx, s.second);
        }
        // Nelder-Mead polishes from the best seed but never evaluates
        // below the seed maximum — keep the seed maximum as the floor
        // even when the polish is disabled or degenerate.
        for (const auto& s : seeds)
            mx = std::max(mx, s.second);
        // Vertices themselves are exact samples — never below f.
        cellMax[cell] = mx;
    }
    // Ring dilation: every vertex adopts the max over touching cells.
    grid.invalidateCornerCache(); // values change without structural refinement
    for (auto& v : grid.vertices()) {
        double mx = v.value; // never below its own exact value
        const int64_t root = int64_t{1} << OctreeGrid<Dim>::maxDepth;
        for (int bits = 0; bits < NC; ++bits) {
            Coord probe = v.coord;
            for (int d = 0; d < Dim; ++d)
                probe[d] += (bits & (1 << d)) ? 1 : -1;
            bool inside = true;
            for (int d = 0; d < Dim; ++d)
                if (probe[d] < 0 || probe[d] > root)
                    inside = false;
            if (!inside)
                continue;
            const int leaf = grid.leafAt(probe);
            mx = std::max(mx, cellMax[leaf]);
        }
        mx += cfg.marginAbs + cfg.marginRel * std::abs(mx);
        v.value = std::max(v.value, mx);
    }
}

/// Result of a conservativeness scan.
template <int Dim>
struct OctreeScanResult {
    int samples = 0;
    int violations = 0;
    double worstViolation = 0.0; ///< max(f - interp) over samples
    double maxOverestimate = 0.0;
    /// Worst violation locations, most severe first, deduplicated to one
    /// per leaf cell — refinement feedback for scan-repair loops. Empty
    /// unless maxFeedback > 0 was requested.
    std::vector<VecD<Dim>> feedback;
};

/**
 * Monte-Carlo conservativeness scan: verify interp(x) ≥ f(x) at
 * random interior points. Empirically closes the conservativeness
 * loop — the certificate that inflation did its job.
 *
 * With maxFeedback > 0 the scan additionally collects the worst
 * violation locations, most severe first, at most one per leaf cell —
 * one insertion/refinement fixes the cell-scale defect, so several
 * points in the same defective cell waste refinement budget.
 *
 * When batch is non-empty all independent exact-function evaluations
 * are computed in one batch after the deterministic RNG stream has been
 * generated; sample coordinates are identical to the scalar path.
 */
template <int Dim>
OctreeScanResult<Dim> scanConservativeness(
    const OctreeGrid<Dim>& grid,
    const std::function<double(const VecD<Dim>&)>& f, int samples = 20000,
    uint64_t seed = 12345, int maxFeedback = 0,
    const BatchScalarFunction<Dim>& batch = {}) {
    OctreeScanResult<Dim> res;
    uint64_t state = seed;
    auto nextf = [&]() {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return double(state >> 11) / double(1ULL << 53);
    };
    struct Cand {
        double severity;
        VecD<Dim> x;
        int leaf;
    };
    std::vector<Cand> cands;

    std::vector<VecD<Dim>> points;
    points.reserve(static_cast<size_t>(std::max(0, samples)));
    for (int i = 0; i < samples; ++i) {
        VecD<Dim> x;
        for (int d = 0; d < Dim; ++d) {
            const double t = nextf();
            x[d] = grid.boxMin()[d] + t * (grid.boxMax()[d] - grid.boxMin()[d]);
        }
        points.push_back(x);
    }

    std::vector<double> exactValues;
    evaluateScalarBatch<Dim>(f, batch, points, exactValues);

    for (int i = 0; i < samples; ++i) {
        const VecD<Dim>& x = points[static_cast<size_t>(i)];
        const double exact = exactValues[static_cast<size_t>(i)];
        int leaf = -1;
        const double interp = (maxFeedback > 0)
            ? grid.eval(x, &leaf)
            : grid.eval(x);
        ++res.samples;
        const double viol = exact - interp;
        if (viol > 0.0) {
            ++res.violations;
            res.worstViolation = std::max(res.worstViolation, viol);
            if (maxFeedback > 0)
                cands.push_back({viol, x, leaf});
        }
        res.maxOverestimate = std::max(res.maxOverestimate, interp - exact);
    }
    if (maxFeedback > 0 && !cands.empty()) {
        std::sort(cands.begin(), cands.end(),
                  [](const Cand& a, const Cand& b) { return a.severity > b.severity; });
        // Worst-first, one per leaf cell.
        std::vector<char> used(grid.cells().size(), 0);
        for (const Cand& c : cands) {
            if ((int)res.feedback.size() >= maxFeedback)
                break;
            if (c.leaf >= 0 && c.leaf < (int)used.size()) {
                if (used[static_cast<size_t>(c.leaf)])
                    continue;
                used[static_cast<size_t>(c.leaf)] = 1;
            }
            res.feedback.push_back(c.x);
        }
    }
    return res;
}

} // namespace tether::mesh
