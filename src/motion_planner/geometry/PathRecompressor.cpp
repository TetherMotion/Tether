/**
 * @file PathRecompressor.cpp
 * @brief Backward-compatible facade over the recompression pipeline
 *
 * @details
 * The former monolithic implementation has been split into the classes under
 * `tether/motion_planner/geometry/recompress/` (see
 * `RecompressionPipeline.hpp`). This translation unit only maps the legacy
 * `RecompressConfig` onto a single-pass pipeline configuration:
 *
 * - boundaries: degree + discontinuity (0.1·tolerance) + corner angle +
 *   the caller's hard-break indices,
 * - one pass whose fitter chain is `[CollinearCollapse, LeastSquaresBSpline]`
 *   (the collinear shortcut runs first, exactly as before),
 * - sequential execution (`maxThreads = 1`) — the legacy path must stay
 *   bit-exact.
 *
 * The public header is unchanged.
 */

#include "tether/motion_planner/geometry/PathRecompressor.hpp"
#include "tether/motion_planner/geometry/recompress/CollinearCollapseFitter.hpp"
#include "tether/motion_planner/geometry/recompress/LeastSquaresBSplineFitter.hpp"
#include "tether/motion_planner/geometry/recompress/RecompressionPipeline.hpp"

#include <memory>
#include <utility>
#include <vector>

namespace tether::motion {

RecompressResult recompressPiecewiseNurbs(
    const PiecewiseNurbsPath& src, const RecompressConfig& cfg,
    const std::vector<std::size_t>& hardBreakPieces) {
    using namespace tether::motion::recompress;

    PipelineConfig pc;
    pc.maxThreads = 1;  // legacy path stays sequential — bit-exact regression
    pc.boundaries = {
        std::make_shared<DegreeBoundary>(),
        std::make_shared<DiscontinuityBoundary>(cfg.tolerance * 0.1),
        std::make_shared<CornerAngleBoundary>(cfg.cornerAngleDeg),
    };
    pc.hardBreakPieces = hardBreakPieces;

    PassConfig pass;
    pass.name = "bspline-legacy";
    pass.tolerance = cfg.tolerance;
    pass.fitterChain = {
        std::make_shared<CollinearCollapseFitter>(),
        std::make_shared<LeastSquaresBSplineFitter>(
            BSplineFitConfig{cfg.degree, cfg.maxControlPoints, 0}),
    };
    pass.refine = RefinePolicy{cfg.maxSplitDepth, cfg.minRunPieces};
    pc.passes = {pass};

    RecompressionPipeline pipeline;
    PipelineResult pr = pipeline.run(src, pc);

    RecompressResult result(std::move(pr.path));
    result.sourceMap.reserve(pr.sourceMap.size());
    for (const auto& [b, e] : pr.sourceMap)
        result.sourceMap.push_back({b, e});
    result.maxCertifiedDeviation = pr.maxCertifiedDeviation;
    if (!pr.passStats.empty()) {
        const PassStats& st = pr.passStats.front();
        result.runsFitted = st.fits;
        result.runsSplit = st.splits;
        result.piecesKeptVerbatim = st.piecesVerbatim;
    }
    return result;
}

} // namespace tether::motion
