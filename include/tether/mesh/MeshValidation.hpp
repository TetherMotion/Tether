/**
 * @file MeshValidation.hpp
 * @brief Monte-Carlo conservativeness validation with refinement
 *        feedback — the empirical closure of the upper-bound loop.
 *
 * The inflation construction (MeshInflation.hpp) guarantees domination
 * of the lattice samples only. This module provides the empirical
 * closure over the whole domain: Monte-Carlo probe the gap
 * (f − interpolant); every violation is direct evidence of a missing
 * sample and becomes a refinement point. Because inflation is monotone
 * in the vertex values, insertion plus re-inflation strictly improves
 * the bound — the loop terminates in practice within a few rounds.
 *
 * The scan is not a certificate in the strict mathematical sense (no
 * finite sample can be), and it is honest about it: it is the
 * statistically-strictest practical verification, and every violation
 * it finds is a genuine, actionable defect — zero false positives.
 */
#pragma once

#include "AdaptiveRefinement.hpp"
#include "DelaunayMesh.hpp"
#include "MeshInflation.hpp"
#include "MeshInterpolation.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <random>
#include <vector>

namespace tether::mesh {

template <int Dim>
struct ValidationConfig {
    /// Monte-Carlo sample count per scan round.
    size_t samples = 100000;
    /// Violations up to this magnitude are tolerated (numerical noise
    /// floor and deliberate slack — default 0: any underestimation is
    /// a violation).
    double tolerance = 0.0;
    /// RNG seed (reproducible scans).
    unsigned seed = 42;
    /// How many of the worst violation locations to return for
    /// refinement feedback (sorted by severity, deduplicated by
    /// simplex — one per simplex, since one insertion fixes the
    /// simplex-scale defect).
    size_t maxFeedbackPoints = 64;
};

template <int Dim>
struct ValidationResult {
    size_t samplesTested = 0;
    size_t violations = 0;           ///< samples violating beyond tolerance
    double worstViolation = 0.0;     ///< max(f − interpolant)
    double worstOverestimate = 0.0;  ///< max(interpolant − f), cost diagnostic
    std::vector<VecD<Dim>> feedback; ///< worst violation locations
};

/**
 * Monte-Carlo scan of the conservativeness gap.
 *
 * @param mesh/values  mesh and (inflated) vertex values
 * @param f            true function
 * @param scheme       interpolation scheme to validate
 */
template <int Dim>
inline ValidationResult<Dim> validateConservativeness(
    const DelaunayMesh<Dim>& mesh, const std::vector<double>& values,
    const std::function<double(const VecD<Dim>&)>& f,
    MeshInterpScheme scheme, const ValidationConfig<Dim>& cfg = {}) {
    using Vec = VecD<Dim>;
    MeshInterpolator<Dim> interp(mesh, values);
    ValidationResult<Dim> res;
    std::mt19937 rng(cfg.seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);

    // Worst violation per simplex (one feedback point each — inserting
    // several points inside the same defective simplex wastes budget).
    struct Cand {
        double severity;
        Vec x;
        int simplex;
    };
    std::vector<Cand> cands;

    for (size_t i = 0; i < cfg.samples; ++i) {
        Vec q;
        for (int d = 0; d < Dim; ++d)
            q[d] = mesh.boxMin()[d] +
                   u01(rng) * (mesh.boxMax()[d] - mesh.boxMin()[d]);
        int hint = -1;
        const double got = interp.eval(q, scheme, hint);
        const double fv = f(q);
        ++res.samplesTested;
        const double under = fv - got;
        res.worstViolation = std::max(res.worstViolation, under);
        res.worstOverestimate = std::max(res.worstOverestimate, got - fv);
        if (under > cfg.tolerance) {
            ++res.violations;
            cands.push_back({under, q, hint});
        }
    }
    // Worst-first, one per simplex.
    std::sort(cands.begin(), cands.end(),
              [](const Cand& a, const Cand& b) { return a.severity > b.severity; });
    std::vector<char> used(mesh.simplices().size(), 0);
    for (const Cand& c : cands) {
        if (res.feedback.size() >= cfg.maxFeedbackPoints)
            break;
        const int s = c.simplex;
        if (s >= 0 && s < (int)used.size() && used[s])
            continue;
        if (s >= 0 && s < (int)used.size())
            used[s] = 1;
        res.feedback.push_back(c.x);
    }
    return res;
}

template <int Dim>
struct ConservativeGenConfig {
    AdaptiveRefineConfig<Dim> refine;
    InflationConfig<Dim> inflation;
    ValidationConfig<Dim> validation;
    /// Scan–repair rounds. Each round re-inflates (cheap) but only
    /// inserts while the vertex budget lasts.
    int maxRounds = 8;
    MeshInterpScheme scheme = MeshInterpScheme::SimplexLinear;
};

template <int Dim>
struct ConservativeGenResult {
    DelaunayMesh<Dim> mesh;
    std::vector<double> values;    ///< final inflated values
    ValidationResult<Dim> scan;    ///< final validation scan
    int rounds = 0;
    bool conservative = false;     ///< final scan clean within tolerance
};

/**
 * Full offline generation pipeline: adaptive refinement, inflation,
 * then scan–repair rounds inserting violation locations until the
 * Monte-Carlo scan is clean (or rounds/budgets run out).
 *
 * Inflation makes vertex values monotone in the loop, so repairs
 * strictly improve the bound; termination within a few rounds is the
 * observed behavior for functions whose interior extrema are wider
 * than the refinement resolution.
 */
template <int Dim>
inline ConservativeGenResult<Dim> generateConservative(
    const VecD<Dim>& boxMin, const VecD<Dim>& boxMax,
    const std::function<double(const VecD<Dim>&)>& f,
    const std::function<double(const VecD<Dim>&)>& criticality,
    const ConservativeGenConfig<Dim>& cfg = {}) {
    using Vec = VecD<Dim>;
    auto ref = refineAdaptive<Dim>(boxMin, boxMax, f, criticality, cfg.refine);
    ConservativeGenResult<Dim> out{
        std::move(ref.mesh), std::move(ref.values), {}, 0, false};

    for (int round = 0; round < cfg.maxRounds; ++round) {
        inflateConservative<Dim>(out.mesh, out.values, f, cfg.inflation);
        out.scan = validateConservativeness<Dim>(out.mesh, out.values, f,
                                                 cfg.scheme, cfg.validation);
        out.rounds = round + 1;
        if (out.scan.violations == 0) {
            out.conservative = true;
            return out;
        }
        // Insert feedback points (worst first); evaluate; the next
        // round's inflation re-establishes domination. Insertions may
        // land exactly on the boundary — first-class since the box is
        // axis-aligned.
        for (const Vec& x : out.scan.feedback) {
            const int before = out.mesh.vertexCount();
            const int vid = out.mesh.insertPoint(x);
            if (vid >= 0 && out.mesh.vertexCount() > before) {
                if ((size_t)vid >= out.values.size())
                    out.values.resize(vid + 1, 0.0);
                out.values[vid] = f(out.mesh.point(vid));
            }
        }
    }
    out.conservative = false;
    return out;
}

} // namespace tether::mesh
