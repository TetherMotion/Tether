/**
 * @file BoxMaximizer.hpp
 * @brief Deterministic black-box maximization of a scalar function over a
 *        dynamically-dimensional axis-aligned box.
 *
 * This utility exists for offline uncertainty-grid generation, where a
 * reduced coordinate must store the worst case over omitted dimensions:
 *
 *     F(x) = sup_z f(x, z),   z ∈ Z.
 *
 * No finite black-box algorithm can certify the supremum of an arbitrary
 * nonlinear function. The construction here is therefore deliberately
 * empirical and conservative in spirit, not a formal certificate: a tensor
 * lattice supplies global seeds, then Nelder-Mead polishing converges to a
 * local maximum from the best seed(s). In the mesh pipeline the remaining
 * gap is closed by the full-dimensional Monte-Carlo validation scan, which
 * treats every detected underestimate as a refinement defect. This split —
 * optimization for efficiency, scan for empirical verification — is the
 * same architecture used for cell-wise inflation.
 *
 * Complexity warning: the tensor lattice has
 * `(latticeIntervals + 1)^n` points. The default is intended for a small
 * number of marginalized dimensions (typically 1–3). The function throws
 * rather than silently biasing the search when the configured lattice
 * exceeds `maxLatticePoints`.
 */
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace tether::mesh {

struct BoxMaximizeConfig {
    /// Lattice intervals per dimension; lattice points per dimension are
    /// intervals+1 including both endpoints. Default 2 => {lo, mid, hi}.
    int latticeIntervals = 2;
    /// Hard cap on the tensor-lattice size. Exceeding it is an error, not
    /// a silent approximation, because randomly thinning a lattice would
    /// destroy reproducibility.
    int maxLatticePoints = 4096;
    /// Whether to polish the best lattice seed(s) with Nelder-Mead.
    bool nelderMead = true;
    /// Nelder-Mead iteration budget per start.
    int nelderMeadIters = 120;
    /// Number of best lattice seeds used as Nelder-Mead starts.
    int polishSeeds = 1;
    /// Initial simplex edge length as a fraction of each box width.
    double initialSimplexFraction = 0.05;
    /// Relative simplex-diameter convergence tolerance.
    double xTolerance = 1e-12;
    /// Relative value-spread convergence tolerance.
    double fTolerance = 1e-12;
};

struct BoxMaximizeResult {
    double value = -std::numeric_limits<double>::infinity();
    Eigen::VectorXd point;
    int evaluations = 0;       ///< total objective evaluations
    int latticeEvaluations = 0;
    int polishStarts = 0;
    bool usedNelderMead = false;
};

/**
 * Deterministically maximize `f` over `[lo, hi]`.
 *
 * @throws std::invalid_argument for malformed bounds/configuration.
 * @throws std::runtime_error if the requested tensor lattice exceeds
 *         `maxLatticePoints`.
 */
inline BoxMaximizeResult maximizeBox(
    const std::function<double(const Eigen::VectorXd&)>& f,
    const Eigen::VectorXd& lo, const Eigen::VectorXd& hi,
    const BoxMaximizeConfig& cfg = {}) {
    if (!f)
        throw std::invalid_argument("maximizeBox: empty objective");
    if (lo.size() != hi.size())
        throw std::invalid_argument("maximizeBox: bounds size mismatch");
    const int n = static_cast<int>(lo.size());
    if (n < 0)
        throw std::invalid_argument("maximizeBox: invalid dimension");
    if (!lo.allFinite() || !hi.allFinite())
        throw std::invalid_argument("maximizeBox: non-finite bounds");
    for (int d = 0; d < n; ++d)
        if (!(lo[d] < hi[d]))
            throw std::invalid_argument("maximizeBox: lower bound must be < upper bound");
    if (cfg.latticeIntervals < 1)
        throw std::invalid_argument("maximizeBox: latticeIntervals must be >= 1");
    if (cfg.maxLatticePoints < 1)
        throw std::invalid_argument("maximizeBox: maxLatticePoints must be >= 1");
    if (cfg.polishSeeds < 1)
        throw std::invalid_argument("maximizeBox: polishSeeds must be >= 1");
    if (!(cfg.initialSimplexFraction > 0.0) || cfg.initialSimplexFraction >= 1.0)
        throw std::invalid_argument("maximizeBox: initialSimplexFraction must be in (0,1)");

    BoxMaximizeResult out;
    if (n == 0) {
        out.point.resize(0);
        out.value = f(out.point);
        out.evaluations = 1;
        return out;
    }

    int evaluations = 0;
    auto eval = [&](const Eigen::VectorXd& x) {
        ++evaluations;
        return f(x);
    };

    auto clip = [&](Eigen::VectorXd x) {
        for (int d = 0; d < n; ++d)
            x[d] = std::min(hi[d], std::max(lo[d], x[d]));
        return x;
    };

    // Tensor-lattice seed sweep, mixed-radix enumeration.
    const int perDim = cfg.latticeIntervals + 1;
    uint64_t total = 1;
    for (int d = 0; d < n; ++d) {
        total *= static_cast<uint64_t>(perDim);
        if (total > static_cast<uint64_t>(cfg.maxLatticePoints))
            throw std::runtime_error("maximizeBox: tensor lattice exceeds maxLatticePoints");
    }

    struct Seed {
        double value;
        Eigen::VectorXd point;
    };
    std::vector<Seed> seeds;
    seeds.reserve(static_cast<size_t>(total));
    for (uint64_t t = 0; t < total; ++t) {
        uint64_t rem = t;
        Eigen::VectorXd x(n);
        for (int d = 0; d < n; ++d) {
            const int k = static_cast<int>(rem % static_cast<uint64_t>(perDim));
            rem /= static_cast<uint64_t>(perDim);
            x[d] = lo[d] + (hi[d] - lo[d]) * static_cast<double>(k) /
                               static_cast<double>(cfg.latticeIntervals);
        }
        seeds.push_back({eval(x), x});
    }
    out.latticeEvaluations = static_cast<int>(total);
    std::sort(seeds.begin(), seeds.end(),
              [](const Seed& a, const Seed& b) { return a.value > b.value; });

    auto nelderMead = [&](const Eigen::VectorXd& seed) {
        const int m = n + 1;
        std::vector<Eigen::VectorXd> x(m, Eigen::VectorXd(n));
        std::vector<double> v(m, 0.0);

        x[0] = clip(seed);
        v[0] = eval(x[0]);
        for (int d = 0; d < n; ++d) {
            x[d + 1] = x[0];
            const double step = cfg.initialSimplexFraction * (hi[d] - lo[d]);
            const double plus = x[0][d] + step;
            const double minus = x[0][d] - step;
            // Step inward at a boundary so the initial simplex is never
            // collapsed by clipping.
            if (plus <= hi[d])
                x[d + 1][d] = plus;
            else
                x[d + 1][d] = minus;
            v[d + 1] = eval(x[d + 1]);
        }

        std::vector<int> ord(m);
        for (int iter = 0; iter < cfg.nelderMeadIters; ++iter) {
            std::iota(ord.begin(), ord.end(), 0);
            std::sort(ord.begin(), ord.end(),
                      [&](int a, int b) { return v[a] < v[b]; });
            const int worst = ord[0];
            const int secondWorst = ord[m - 2];
            const int best = ord[m - 1];

            // Convergence: normalized diameter and relative value spread.
            double diameter = 0.0;
            for (int i = 0; i < m; ++i) {
                if (i == best)
                    continue;
                for (int d = 0; d < n; ++d)
                    diameter = std::max(diameter,
                                        std::abs(x[i][d] - x[best][d]) /
                                            (hi[d] - lo[d]));
            }
            const double valueScale = std::max(1.0, std::abs(v[best]));
            if (diameter < cfg.xTolerance &&
                (v[best] - v[worst]) <= cfg.fTolerance * valueScale)
                break;

            Eigen::VectorXd centroid = Eigen::VectorXd::Zero(n);
            for (int k = 1; k < m; ++k)
                centroid += x[ord[k]];
            centroid /= static_cast<double>(n);

            const Eigen::VectorXd reflected = clip(centroid + (centroid - x[worst]));
            const double vr = eval(reflected);
            if (vr > v[best]) {
                const Eigen::VectorXd expanded = clip(centroid + 2.0 * (reflected - centroid));
                const double ve = eval(expanded);
                if (ve > vr) {
                    x[worst] = expanded;
                    v[worst] = ve;
                } else {
                    x[worst] = reflected;
                    v[worst] = vr;
                }
            } else if (vr > v[secondWorst]) {
                x[worst] = reflected;
                v[worst] = vr;
            } else {
                const Eigen::VectorXd contracted =
                    clip(centroid + 0.5 * (x[worst] - centroid));
                const double vc = eval(contracted);
                if (vc > v[worst]) {
                    x[worst] = contracted;
                    v[worst] = vc;
                } else {
                    // Shrink all non-best vertices toward the best one.
                    for (int k = 0; k < m; ++k) {
                        const int idx = ord[k];
                        if (idx == best)
                            continue;
                        x[idx] = clip(x[best] + 0.5 * (x[idx] - x[best]));
                        v[idx] = eval(x[idx]);
                    }
                }
            }
        }

        int bestIdx = 0;
        for (int i = 1; i < m; ++i)
            if (v[i] > v[bestIdx])
                bestIdx = i;
        return Seed{v[bestIdx], x[bestIdx]};
    };

    Seed best = seeds.front();
    if (cfg.nelderMead) {
        out.usedNelderMead = true;
        const int starts = std::min<int>(cfg.polishSeeds, static_cast<int>(seeds.size()));
        out.polishStarts = starts;
        for (int s = 0; s < starts; ++s) {
            const Seed polished = nelderMead(seeds[s].point);
            if (polished.value > best.value)
                best = polished;
        }
    }

    out.value = best.value;
    out.point = best.point;
    out.evaluations = evaluations;
    return out;
}

} // namespace tether::mesh
