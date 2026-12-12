/**
 * @file GCodeFeedMapper.cpp
 * @brief Feed and auxiliary-channel mapping implementation.
 */

#include "tether/export/GCodeFeedMapper.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace GCodeExport {

namespace {

bool validBounds(const FeedMappingOptions& o) {
    return std::isfinite(o.minimumFeedMmPerMin) &&
           std::isfinite(o.maximumFeedMmPerMin) &&
           o.minimumFeedMmPerMin > 0.0 &&
           o.minimumFeedMmPerMin <= o.maximumFeedMmPerMin;
}

} // namespace

FeedMapper::FeedMapper(FeedMappingOptions options)
    : options_(std::move(options)) {}

ExportError FeedMapper::assignFeeds(ExportProgram& program,
                                    const ArcLengthProfileView& profile) const {
    if (!validBounds(options_)) {
        return {ExportErrorCode::InvalidOptions,
                "invalid feed bounds (require 0 < min <= max, finite)"};
    }

    // Side-aware time is mandatory at every positive-duration dwell.
    for (const auto& dwell : program.dwells) {
        if (dwell.durationSeconds > 0.0 &&
            !profile.hasSideAwareTimeAt(dwell.sourceS)) {
            return {ExportErrorCode::NotImplemented,
                    "profile does not expose side-aware time at a dwell "
                    "position; feed pricing would be lossy"};
        }
    }

    std::vector<ArcLengthProfileSample> represented;
    if (options_.policy == FeedPolicy::ConservativeMinimum) {
        represented = profile.representedPoints();
        if (represented.empty()) {
            return {ExportErrorCode::NotImplemented,
                    "ConservativeMinimum feed policy requires a tabulated "
                    "profile representation"};
        }
        std::sort(represented.begin(), represented.end(),
                  [](const ArcLengthProfileSample& a,
                     const ArcLengthProfileSample& b) {
                      return a.arcLengthMm < b.arcLengthMm;
                  });
    }

    program.stats.feedClampCount = 0;

    for (auto& prim : program.primitives) {
        const double s0 = prim.sourceS0;
        const double s1 = prim.sourceS1;
        double feed = 0.0;

        switch (options_.policy) {
            case FeedPolicy::TimeAverage: {
                const double dt =
                    profile.timeAtLeft(s1) - profile.timeAtRight(s0);
                const double L = prim.lengthMm();
                if (!(std::isfinite(dt) && dt > 0.0)) {
                    return {ExportErrorCode::ProfileMismatch,
                            "nonpositive or nonfinite time interval for a "
                            "motion primitive"};
                }
                if (!(std::isfinite(L) && L > 0.0)) {
                    return {ExportErrorCode::InvalidGeometry,
                            "nonpositive primitive length"};
                }
                feed = 60.0 * L / dt;
                break;
            }
            case FeedPolicy::ConservativeMinimum: {
                double vmin = std::min(profile.velocityAt(s0),
                                       profile.velocityAt(s1));
                for (const auto& pt : represented) {
                    if (pt.arcLengthMm < s0) continue;
                    if (pt.arcLengthMm > s1) break;
                    vmin = std::min(vmin, profile.velocityAt(pt.arcLengthMm));
                }
                feed = 60.0 * vmin;
                break;
            }
            case FeedPolicy::Endcap: {
                const double v = std::min(profile.velocityAt(s0),
                                          profile.velocityAt(s1));
                feed = 60.0 * v;
                break;
            }
        }

        if (!std::isfinite(feed) || feed <= 0.0) {
            return {ExportErrorCode::ProfileMismatch,
                    "computed feed is not positive and finite"};
        }
        if (feed < options_.minimumFeedMmPerMin) {
            feed = options_.minimumFeedMmPerMin;
            ++program.stats.feedClampCount;
        } else if (feed > options_.maximumFeedMmPerMin) {
            feed = options_.maximumFeedMmPerMin;
            ++program.stats.feedClampCount;
        }
        prim.feedMmPerMin = feed;
    }

    return ExportError{};
}

ExportError assignAuxiliaryValues(ExportProgram& program,
                                  const AuxChannelProvider& provider) {
    const std::size_t channels = provider.channelCount();
    if (channels == 0) {
        return {ExportErrorCode::InvalidOptions,
                "auxiliary provider exposes no channels"};
    }

    if (program.auxChannelNames.empty()) {
        program.auxChannelNames.reserve(channels);
        for (std::size_t c = 0; c < channels; ++c) {
            program.auxChannelNames.push_back(provider.channelName(c));
        }
    } else {
        if (program.auxChannelNames.size() != channels) {
            return {ExportErrorCode::MetadataMismatch,
                    "auxiliary channel count mismatch between program and "
                    "provider"};
        }
        for (std::size_t c = 0; c < channels; ++c) {
            if (program.auxChannelNames[c] != provider.channelName(c)) {
                return {ExportErrorCode::MetadataMismatch,
                        "auxiliary channel name mismatch between program and "
                        "provider"};
            }
        }
    }

    for (const auto& ev : program.auxEvents) {
        if (ev.auxDelta.size() != channels) {
            return {ExportErrorCode::MetadataMismatch,
                    "auxiliary event delta size does not match channel count"};
        }
    }

    for (auto& prim : program.primitives) {
        prim.auxBegin.resize(channels);
        prim.auxEnd.resize(channels);
        for (std::size_t c = 0; c < channels; ++c) {
            const double b = provider.valueAt(prim.sourceS0, c);
            const double e = provider.valueAt(prim.sourceS1, c);
            if (!std::isfinite(b) || !std::isfinite(e)) {
                return {ExportErrorCode::InvalidGeometry,
                        "auxiliary provider returned a non-finite value"};
            }
            prim.auxBegin[c] = b;
            prim.auxEnd[c] = e;
        }
    }

    return ExportError{};
}

PiecewiseLinearAuxProvider::PiecewiseLinearAuxProvider(
    std::vector<PieceSpanE> spans)
    : spans_(std::move(spans)) {
    double prevEnd = -1.0;
    double prevE = -1.0;
    for (const auto& sp : spans_) {
        if (!(std::isfinite(sp.s0) && std::isfinite(sp.s1) &&
              std::isfinite(sp.e0) && std::isfinite(sp.e1))) {
            throw std::invalid_argument(
                "PiecewiseLinearAuxProvider: non-finite span");
        }
        if (!(sp.s1 > sp.s0)) {
            throw std::invalid_argument(
                "PiecewiseLinearAuxProvider: non-positive span");
        }
        if (prevEnd >= 0.0 &&
            std::abs(sp.s0 - prevEnd) > 1e-9 * (1.0 + std::abs(prevEnd))) {
            throw std::invalid_argument(
                "PiecewiseLinearAuxProvider: non-contiguous spans");
        }
        if (prevE >= 0.0 && std::abs(sp.e0 - prevE) > 1e-9) {
            throw std::invalid_argument(
                "PiecewiseLinearAuxProvider: discontinuous E");
        }
        prevEnd = sp.s1;
        prevE = sp.e1;
    }
}

const std::string& PiecewiseLinearAuxProvider::channelName(
    std::size_t channel) const {
    if (channel != 0) throw std::out_of_range("channel");
    static const std::string name = "E";
    return name;
}

double PiecewiseLinearAuxProvider::valueAt(double sourceS,
                                           std::size_t channel) const {
    if (channel != 0) throw std::out_of_range("channel");
    if (spans_.empty()) return 0.0;
    if (sourceS <= spans_.front().s0) return spans_.front().e0;
    if (sourceS >= spans_.back().s1) return spans_.back().e1;
    std::size_t lo = 0, hi = spans_.size();
    while (lo < hi) {
        const std::size_t mid = (lo + hi) / 2;
        if (spans_[mid].s1 < sourceS) {
            lo = mid + 1;
        } else {
            hi = mid;
        }
    }
    const auto& sp = spans_[lo];
    return sp.e0 + (sp.e1 - sp.e0) * (sourceS - sp.s0) / (sp.s1 - sp.s0);
}

} // namespace GCodeExport
