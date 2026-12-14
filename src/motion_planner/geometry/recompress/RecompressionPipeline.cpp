/**
 * @file RecompressionPipeline.cpp
 * @brief Multipass orchestration with provenance composition (see header)
 */

#include "tether/motion_planner/geometry/recompress/RecompressionPipeline.hpp"
#include "tether/motion_planner/geometry/recompress/CircularArcFitter.hpp"
#include "tether/motion_planner/geometry/recompress/CollinearCollapseFitter.hpp"
#include "tether/motion_planner/geometry/recompress/LeastSquaresBSplineFitter.hpp"
#include "tether/motion_planner/geometry/recompress/ParallelSpanExecutor.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>

namespace tether::motion::recompress {

namespace {

/**Validated degree of the B-spline fitter in a chain, if present. */
void validateChain(const std::vector<std::shared_ptr<const ISpanFitter>>& chain,
                   const std::string& passName) {
    if (chain.empty())
        throw std::invalid_argument("RecompressionPipeline: pass '" + passName +
                                    "' has an empty fitter chain");
    for (const auto& f : chain) {
        if (!f)
            throw std::invalid_argument("RecompressionPipeline: pass '" +
                                        passName + "' has a null fitter");
        if (const auto* b = dynamic_cast<const LeastSquaresBSplineFitter*>(
                f.get())) {
            const int deg = b->config().degree;
            if (deg < 1 || deg > 6)
                throw std::invalid_argument(
                    "RecompressionPipeline: pass '" + passName +
                    "' B-spline degree " + std::to_string(deg) +
                    " outside 1..6");
        }
    }
}

/**Phase-0 work item for one span (fully value-based). */
struct SpanJob {
    SpanInput input;
    std::vector<NurbsCurve> verbatimPieces;
    bool fittable = true;
};

} // namespace

PipelineResult RecompressionPipeline::run(const PiecewiseNurbsPath& src,
                                          const PipelineConfig& cfg) const {
    if (src.numPieces() == 0)
        throw std::invalid_argument("RecompressionPipeline: empty path");
    if (cfg.passes.empty())
        throw std::invalid_argument("RecompressionPipeline: no passes");
    for (const auto& p : cfg.passes) {
        if (!(p.tolerance > 0.0))
            throw std::invalid_argument("RecompressionPipeline: pass '" +
                                        p.name + "' tolerance <= 0");
        validateChain(p.fitterChain, p.name);
    }

    const HausdorffCertifier certifier;
    const SpanRefiner refiner;
    const SpanPartitioner partitioner;

    // Original-index hard breaks, as a lookup table.
    std::vector<char> originalBreak(src.numPieces(), 0);
    for (const std::size_t k : cfg.hardBreakPieces)
        if (k < originalBreak.size()) originalBreak[k] = 1;

    std::vector<PassStats> passStats;
    double maxDeviation = 0.0;

    // Per-piece provenance of the current path, in ORIGINAL piece indices.
    std::vector<std::pair<std::size_t, std::size_t>> cur;
    cur.reserve(src.numPieces());
    for (std::size_t i = 0; i < src.numPieces(); ++i) cur.emplace_back(i, i + 1);

    std::vector<NurbsCurve> currentPieces = src.pieces();

    for (const PassConfig& pass : cfg.passes) {
        const auto t0 = std::chrono::steady_clock::now();
        const PiecewiseNurbsPath passInput(currentPieces);

        // Map the original hard breaks into THIS pass's piece-index space: a
        // pass-input piece must start a span when its provenance range starts
        // at a broken original index.
        std::vector<std::shared_ptr<const ISpanBoundary>> boundaryParts =
            cfg.boundaries;
        if (!cfg.hardBreakPieces.empty()) {
            std::vector<std::size_t> passBreaks;
            for (std::size_t j = 0; j < cur.size(); ++j)
                if (cur[j].first < originalBreak.size() &&
                    originalBreak[cur[j].first])
                    passBreaks.push_back(j);
            boundaryParts.push_back(
                std::make_shared<ExplicitIndexBoundary>(std::move(passBreaks)));
        }
        const AnyBoundary boundary(std::move(boundaryParts));

        const Partition part = partitioner.partition(passInput, boundary);

        // ── Phase 0: extract value-semantic work items (calling thread) ──
        std::vector<SpanJob> jobs;
        jobs.reserve(part.spans.size());
        for (const Span& s : part.spans) {
            SpanJob job;
            job.fittable = s.fittable;
            job.verbatimPieces.assign(passInput.pieces().begin() + s.begin,
                                      passInput.pieces().begin() + s.end);
            if (s.fittable) job.input = makeSpanInput(passInput, s.begin, s.end);
            else {
                job.input.sourcePieceBegin = s.begin;
                job.input.sourcePieceEnd = s.end;
            }
            jobs.push_back(std::move(job));
        }

        const FitterChain chain(pass.fitterChain);

        // ── Phase 1: refine every span (parallel, deterministic order) ──
        ParallelSpanExecutor executor(ExecutorConfig{cfg.maxThreads});
        const std::vector<RefinedSpan> refined = executor.run(
            jobs.size(), [&](std::size_t i) -> RefinedSpan {
                const SpanJob& job = jobs[i];
                const Span& s = part.spans[i];
                if (!job.fittable) {
                    RefinedSpan v;
                    v.pieces = job.verbatimPieces;
                    v.pieceRanges.reserve(v.pieces.size());
                    for (std::size_t k = 0; k < v.pieces.size(); ++k)
                        v.pieceRanges.emplace_back(s.begin + k, s.begin + k + 1);
                    v.verbatimPieces = v.pieces.size();
                    return v;
                }
                return refiner.refine(job.input, job.verbatimPieces, chain,
                                      pass.tolerance, certifier, pass.refine);
            });

        // ── Phase 2: concatenate in span order + compose provenance ──
        PassStats stats;
        stats.name = pass.name;
        stats.inputPieces = passInput.numPieces();
        stats.spansTotal = part.spans.size();

        std::vector<NurbsCurve> outPieces;
        outPieces.reserve(passInput.numPieces());
        std::vector<std::pair<std::size_t, std::size_t>> next;
        next.reserve(passInput.numPieces());

        for (std::size_t i = 0; i < refined.size(); ++i) {
            const RefinedSpan& r = refined[i];
            if (r.anyFitted) ++stats.spansFitted;
            else ++stats.spansVerbatim;
            stats.splits += r.splits;
            stats.fits += r.fits;
            stats.piecesVerbatim += r.verbatimPieces;
            stats.maxCertifiedDeviation =
                std::max(stats.maxCertifiedDeviation, r.maxDeviation);
            for (std::size_t k = 0; k < r.pieces.size(); ++k) {
                std::pair<std::size_t, std::size_t> range =
                    k < r.pieceRanges.size()
                        ? r.pieceRanges[k]
                        : std::make_pair(part.spans[i].begin,
                                         part.spans[i].end);
                // Defensive: a misbehaving (custom) fitter must not be able to
                // index out of the provenance map.
                if (range.first >= cur.size()) range.first = cur.size() - 1;
                if (range.second <= range.first) range.second = range.first + 1;
                if (range.second > cur.size()) range.second = cur.size();
                outPieces.push_back(r.pieces[k]);
                // Compose: pass-input range → original-piece range.
                next.emplace_back(cur[range.first].first,
                                  cur[range.second - 1].second);
            }
        }

        stats.outputPieces = outPieces.size();
        stats.wallSeconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0)
                .count();
        passStats.push_back(stats);

        currentPieces = std::move(outPieces);
        cur = std::move(next);
    }

    for (const auto& s : passStats)
        maxDeviation = std::max(maxDeviation, s.maxCertifiedDeviation);

    PipelineResult result(PiecewiseNurbsPath(std::move(currentPieces)));
    result.sourceMap = std::move(cur);
    result.maxCertifiedDeviation = maxDeviation;
    result.passStats = std::move(passStats);
    return result;
}

PipelineResult recompressSlicerPath(
    const PiecewiseNurbsPath& src, double toleranceMm,
    const std::vector<std::size_t>& hardBreakPieces, std::size_t maxThreads) {
    PipelineConfig cfg;
    cfg.maxThreads = maxThreads;
    // Geometric boundaries only: degree changes and real discontinuities.
    // Corner-angle breaking was dropped deliberately — a fixed angle
    // threshold is geometrically wrong in both directions: it shatters
    // tessellated small-radius arcs (10-30 deg per segment) before the arc
    // fitter can see them, while sharp corners on short legs can be merged
    // legally within tolerance. Both fitters are self-segmenting now, so
    // the certified fit — not a heuristic pre-filter — decides what merges.
    cfg.boundaries = {
        std::make_shared<DegreeBoundary>(),
        std::make_shared<DiscontinuityBoundary>(toleranceMm * 0.1),
    };
    cfg.hardBreakPieces = hardBreakPieces;

    // Arcs first: circular geometry is the more specific primitive. The
    // self-segmenting arc fitter emits exact degree-1 lines wherever the
    // geometry is not circular; the collinear pass afterwards collapses the
    // straight runs. B-splines are deliberately absent from the default
    // chain: no downstream consumer (Klipper) can execute them — they remain
    // available as an opt-in pass configuration.
    PassConfig arcs;
    arcs.name = "arcs";
    arcs.tolerance = toleranceMm;
    arcs.fitterChain = {std::make_shared<CircularArcFitter>()};
    arcs.refine = {4, 3};

    PassConfig collinear;
    collinear.name = "collinear";
    collinear.tolerance = toleranceMm;
    collinear.fitterChain = {std::make_shared<CollinearCollapseFitter>()};
    collinear.refine = {2, 4};

    cfg.passes = {arcs, collinear};

    RecompressionPipeline pipeline;
    return pipeline.run(src, cfg);
}

} // namespace tether::motion::recompress
