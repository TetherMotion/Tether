/**
 * @file MotionPlanGCodeExport.hpp
 * @brief Header-only adapter from a full `MotionPlan` to the export pipeline.
 *
 * @details
 * This is the only export header allowed to include planner headers. It is
 * instantiated only in downstream targets that link both `tether_export` and
 * `tether_motion_planner`, so the compiled `tether_export` library stays
 * planner-independent.
 */
#pragma once

#include "GCodeCompressionTypes.hpp"
#include "GCodeFeedMapper.hpp"
#include "GCodeOptimalCompressor.hpp"
#include "GCodePrimitive.hpp"

#include "tether/motion_planner/MotionPlan.hpp"
#include "tether/motion_planner/VelocityProfile.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <vector>

namespace GCodeExport {

/** @brief Options for the high-level MotionPlan export adapter. */
struct MotionPlanExportOptions {
    CompressionOptions compression;
    FeedMappingOptions feed;
    bool includeNominalExtrusion = true;

    // Non-owning. Must outlive exportMotionPlanGeometry. Null means no
    // continuous auxiliary endpoint coordinates are emitted. When
    // includeNominalExtrusion is false, the adapter treats this as a
    // geometry-only export request.
    const AuxChannelProvider* auxProvider = nullptr;
};

namespace detail {

/** @brief Thin `ArcLengthProfileView` adapter over a planner profile. */
class VelocityProfileExportView final : public ArcLengthProfileView {
public:
    explicit VelocityProfileExportView(const MotionPlanner::VelocityProfile& p)
        : profile_(p) {}

    double velocityAt(double s) const override { return profile_.velocityAt(s); }
    double timeAt(double s) const override { return profile_.timeAt(s); }
    double totalLength() const override { return profile_.totalLength(); }

    std::vector<ArcLengthProfileSample> representedPoints() const override {
        if (!profile_.hasExactRepresentedPoints()) return {};
        std::vector<ArcLengthProfileSample> out;
        out.reserve(profile_.points().size());
        for (const auto& p : profile_.points()) {
            out.push_back({p.arcLength, p.time, p.velocity});
        }
        return out;
    }

    double timeAtLeft(double s) const override { return profile_.timeAtLeft(s); }
    double timeAtRight(double s) const override { return profile_.timeAtRight(s); }

    bool hasSideAwareTimeAt(double s) const override {
        return profile_.hasSideAwareTimeAt(s);
    }

private:
    const MotionPlanner::VelocityProfile& profile_;
};

} // namespace detail

/**
 * @brief Export a full motion plan as a backend-neutral program.
 * @param plan Source plan (geometry + nominal profile).
 * @param options Export options.
 * @param metadata Optional additional input semantics.
 * @return Compression result; `program` complete only on success.
 */
template <std::size_t Dim, typename T>
CompressionResult exportMotionPlanGeometry(
    const MotionPlanner::MotionPlan<Dim, T>& plan,
    const MotionPlanExportOptions& options,
    const ExportInputMetadata& metadata = {}) {
    CompressionResult result;

    if (!plan.path().hasInner()) {
        result.error = {ExportErrorCode::EmptyPath, "plan has no inner path"};
        return result;
    }
    if (!plan.profile()) {
        result.error = {ExportErrorCode::ProfileMissing,
                        "plan has no velocity profile"};
        return result;
    }

    const auto& geometry = plan.path().inner();
    const auto& profile = *plan.profile();

    const double total = geometry.totalLength();
    const double mismatchTol = std::max(1e-9, 1e-9 * total);
    if (std::abs(profile.totalLength() - total) > mismatchTol) {
        result.error = {ExportErrorCode::ProfileMismatch,
                        "profile total length does not match path length"};
        return result;
    }

    ExportInputMetadata mergedMetadata = metadata;
    if (!options.includeNominalExtrusion) {
        mergedMetadata.auxEvents.clear();
    }

    // Merge plan dwell points.
    std::size_t maxOrder = 0;
    bool anyOrder = false;
    for (const auto& d : mergedMetadata.dwells) {
        maxOrder = std::max(maxOrder, d.inputOrder);
        anyOrder = true;
    }
    for (const auto& e : mergedMetadata.auxEvents) {
        maxOrder = std::max(maxOrder, e.inputOrder);
        anyOrder = true;
    }
    for (const auto& c : mergedMetadata.commands) {
        maxOrder = std::max(maxOrder, c.inputOrder);
        anyOrder = true;
    }

    for (const auto& dp : plan.path().dwellPoints()) {
        const double s = dp.first;
        const double duration = dp.second;
        bool duplicate = false;
        for (const auto& existing : mergedMetadata.dwells) {
            if (std::abs(existing.sourceS - s) <= 1e-9 &&
                std::abs(existing.durationSeconds - duration) <= 1e-9) {
                duplicate = true;
                break;
            }
        }
        if (duplicate) continue;

        ExportedDwell dwell;
        dwell.sourceS = s;
        dwell.durationSeconds = duration;
        dwell.position = geometry.evaluatePosition(s);
        dwell.inputOrder = anyOrder ? ++maxOrder : maxOrder++;
        mergedMetadata.dwells.push_back(std::move(dwell));
    }

    GCodeOptimalCompressor compressor(options.compression);
    result = compressor.compress(geometry, mergedMetadata);
    if (result.error.code != ExportErrorCode::None) {
        return result;
    }

    detail::VelocityProfileExportView profileView(profile);
    FeedMapper feedMapper(options.feed);
    ExportError feedErr = feedMapper.assignFeeds(result.program, profileView);
    if (feedErr.code != ExportErrorCode::None) {
        result.error = feedErr;
        return result;
    }

    if (options.auxProvider != nullptr && options.includeNominalExtrusion) {
        ExportError auxErr =
            assignAuxiliaryValues(result.program, *options.auxProvider);
        if (auxErr.code != ExportErrorCode::None) {
            result.error = auxErr;
            return result;
        }
    }

    return result;
}

} // namespace GCodeExport
