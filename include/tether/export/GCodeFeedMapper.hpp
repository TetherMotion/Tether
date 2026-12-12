/**
 * @file GCodeFeedMapper.hpp
 * @brief Export-owned feed and auxiliary-channel mapping.
 *
 * @details
 * The compiled `tether_export` library must stay independent of
 * `tether_motion_planner`, so feed mapping consumes a small export-owned
 * `ArcLengthProfileView` abstraction rather than `MotionPlanner::VelocityProfile`.
 */
#pragma once

#include "GCodeCompressionTypes.hpp"
#include "GCodePrimitive.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace GCodeExport {

/** @brief One tabulated profile sample. */
struct ArcLengthProfileSample {
    double arcLengthMm = 0.0;
    double timeSeconds = 0.0;
    double velocityMmPerSec = 0.0;
};

/** @brief Export-owned view over a nominal velocity profile. */
class ArcLengthProfileView {
public:
    virtual ~ArcLengthProfileView() = default;

    virtual double velocityAt(double arcLength) const = 0;   // mm/s
    virtual double timeAt(double arcLength) const = 0;       // seconds
    virtual double totalLength() const = 0;                  // mm

    // Side-aware time queries at repeated arc-length positions (dwells and
    // instantaneous representation boundaries). Defaulting both to timeAt is
    // acceptable only for profiles with no repeated positions.
    virtual double timeAtLeft(double arcLength) const { return timeAt(arcLength); }
    virtual double timeAtRight(double arcLength) const { return timeAt(arcLength); }

    // False means the default one-sided fallback is in use at this position.
    virtual bool hasSideAwareTimeAt(double arcLength) const { return false; }

    // Tabulated representation when available. The default empty result
    // means opaque/custom profile.
    virtual std::vector<ArcLengthProfileSample> representedPoints() const {
        return {};
    }
};

/** @brief Feed mapping configuration. */
struct FeedMappingOptions {
    FeedPolicy policy = FeedPolicy::TimeAverage;
    double minimumFeedMmPerMin = 1.0;
    double maximumFeedMmPerMin = 1000000.0;
};

/** @brief Assigns per-primitive feeds from a nominal profile. */
class FeedMapper {
public:
    explicit FeedMapper(FeedMappingOptions options = {});

    /**
     * @brief Assign feeds to every spatial primitive.
     * @param program Program to modify.
     * @param profile Nominal profile view.
     * @return `None` on success.
     */
    ExportError assignFeeds(ExportProgram& program,
                            const ArcLengthProfileView& profile) const;

private:
    FeedMappingOptions options_;
};

/**
 * @brief Export-owned auxiliary channel provider (cumulative coordinates).
 */
class AuxChannelProvider {
public:
    virtual ~AuxChannelProvider() = default;
    virtual std::size_t channelCount() const = 0;

    // Cumulative absolute channel coordinate at source arc length, even if
    // the original G-code used relative E. This normalization is mandatory:
    // compression needs one continuous coordinate per channel.
    virtual double valueAt(double sourceS, std::size_t channel) const = 0;
    virtual const std::string& channelName(std::size_t channel) const = 0;
};

/**
 * @brief Populate primitive auxiliary endpoints from a provider.
 * @param program Program to modify.
 * @param provider Auxiliary channel provider.
 * @return `None` on success.
 */
ExportError assignAuxiliaryValues(ExportProgram& program,
                                  const AuxChannelProvider& provider);

/**
 * @brief One linear extrusion channel tabulated over spatial pieces.
 *
 * Cumulative E is interpolated linearly in spatial arc length. This is exact
 * for straight lines and circular arcs; for general higher-degree spline
 * pieces it is the documented v1 arc-length-linear approximation.
 */
class PiecewiseLinearAuxProvider final : public AuxChannelProvider {
public:
    struct PieceSpanE {
        double s0 = 0.0;
        double s1 = 0.0;
        double e0 = 0.0;
        double e1 = 0.0;
    };

    /**
     * @brief Construct from contiguous, increasing, nonzero-length spans.
     * @throws std::invalid_argument on inconsistent spans.
     */
    explicit PiecewiseLinearAuxProvider(std::vector<PieceSpanE> spans);

    std::size_t channelCount() const override { return 1; }
    const std::string& channelName(std::size_t channel) const override;
    double valueAt(double sourceS, std::size_t channel) const override;

private:
    std::vector<PieceSpanE> spans_;
};

} // namespace GCodeExport
