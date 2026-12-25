/**
 * @file RunMetrics.cpp — see RunMetrics.hpp.
 */

#include "tether/servo/RunMetrics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "tether/livetune/RunMetrics.hpp"

namespace servo = tether::servo;
namespace livetune = LiveTune;

namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

bool isFinite(double v) { return std::isfinite(v); }

void put(servo::MetricsResult& m, const std::string& k, double v) {
    if (std::isfinite(v)) m.scalars[k] = v;
}

} // namespace

namespace tether::servo {

MetricsResult computeRunMetrics(const RunRecord& record) {
    MetricsResult m;
    const auto& h = record.header;
    const auto& samples = record.samples;
    m.partial = h.partial || record.metrics.partial;

    put(m, "run.samples", double(samples.size()));
    if (!samples.empty()) {
        put(m, "run.durationSec",
            double(samples.back().timestampUs - samples.front().timestampUs) /
                1e6);
        put(m, "run.tauSec", samples.back().tauSec);
    }

    // ---- Per-axis lag/torque statistics ----
    std::vector<std::vector<double>> lagSeries(kMaxServoAxes);
    std::vector<std::vector<double>> torqueSeries(kMaxServoAxes);
    for (const auto& s : samples) {
        for (size_t a = 0; a < kMaxServoAxes; ++a) {
            if (isFinite(s.lagMm[a])) lagSeries[a].push_back(s.lagMm[a]);
            if (isFinite(s.torquePercent[a]))
                torqueSeries[a].push_back(s.torquePercent[a]);
        }
    }

    const auto& axes = h.config.axes;
    for (size_t ai = 0; ai < axes.size() && ai < kMaxServoAxes; ++ai) {
        const size_t a = axes[ai];
        if (a >= kMaxServoAxes) continue;
        const std::string p = "axis" + std::to_string(a) + ".";
        if (!lagSeries[a].empty()) {
            auto st = livetune::computeErrorStatistics(lagSeries[a]);
            put(m, p + "lagRmsMm", st.rmsError);
            put(m, p + "lagMaxMm", st.maxError);
            put(m, p + "lagP95Mm", st.p95Error);
            put(m, p + "lagMeanMm", st.meanError);
        }
        if (!torqueSeries[a].empty()) {
            auto st = livetune::computeErrorStatistics(torqueSeries[a]);
            put(m, p + "torqueRmsPct", st.rmsError);
            put(m, p + "torqueMaxPct", st.maxError);
        }
    }

    // ---- Lag/contour decomposition (multi-axis participants) ----
    if (axes.size() >= 2) {
        std::vector<std::array<double, 3>> ideal, actual;
        ideal.reserve(samples.size());
        actual.reserve(samples.size());
        for (const auto& s : samples) {
            bool complete = true;
            std::array<double, 3> ip{}, ap{};
            for (size_t ai = 0; ai < axes.size() && ai < kMaxServoAxes;
                 ++ai) {
                const size_t a = axes[ai];
                if (a >= kMaxServoAxes || !isFinite(s.idealPosMm[a]) ||
                    !isFinite(s.actualPosMm[a])) {
                    complete = false;
                    break;
                }
                ip[a] = s.idealPosMm[a];
                ap[a] = s.actualPosMm[a];
            }
            if (complete) {
                ideal.push_back(ip);
                actual.push_back(ap);
            }
        }
        auto dev = livetune::decomposeTrackingError(ideal, actual);
        if (!dev.empty()) {
            std::vector<double> lags, contours;
            lags.reserve(dev.size());
            contours.reserve(dev.size());
            for (const auto& d : dev) {
                lags.push_back(d.lagMm);
                contours.push_back(d.contourMm);
            }
            auto ls = livetune::computeErrorStatistics(lags);
            auto cs = livetune::computeErrorStatistics(contours);
            put(m, "lag.rmsMm", ls.rmsError);
            put(m, "lag.maxMm", ls.maxError);
            put(m, "lag.p95Mm", ls.p95Error);
            put(m, "contour.rmsMm", cs.rmsError);
            put(m, "contour.maxMm", cs.maxError);
            put(m, "contour.p95Mm", cs.p95Error);
        }

        // ---- Circle fit for Circle-kind 2-axis tests ----
        if (h.config.kind == LiveTune::TestKind::Circle && axes.size() >= 2 &&
            axes[0] < kMaxServoAxes && axes[1] < kMaxServoAxes) {
            std::vector<std::pair<double, double>> pts;
            pts.reserve(samples.size());
            const size_t a0 = axes[0], a1 = axes[1];
            for (const auto& s : samples)
                if (isFinite(s.actualPosMm[a0]) && isFinite(s.actualPosMm[a1]))
                    pts.emplace_back(s.actualPosMm[a0], s.actualPosMm[a1]);
            auto fit = livetune::fitCircleXY(pts);
            if (fit.ok) {
                put(m, "circle.cxMm", fit.cx);
                put(m, "circle.cyMm", fit.cy);
                put(m, "circle.radiusMm", fit.meanRadiusMm);
                put(m, "circle.radialRmsMm", fit.radialRmsMm);
                put(m, "circle.radialMaxMm", fit.radialMaxMm);
                put(m, "circle.circularityMm", fit.circularityMm);
            }
        }
    }

    // ---- Stall / freeze statistics ----
    double stallSampleSec = 0.0, frozenSampleSec = 0.0;
    size_t stallSamples = 0, frozenSamples = 0;
    for (size_t i = 0; i < samples.size(); ++i) {
        const auto& s = samples[i];
        if (i > 0) {
            double dt = double(s.timestampUs - samples[i - 1].timestampUs) /
                        1e6;
            if (s.stallMask) { stallSampleSec += dt; ++stallSamples; }
            if (s.freezeMask) { frozenSampleSec += dt; ++frozenSamples; }
        }
    }
    put(m, "stall.totalSec", stallSampleSec);
    put(m, "stall.frozenSec", frozenSampleSec);
    put(m, "stall.sampleCount", double(stallSamples));

    return m;
}

std::map<std::string, double> compareMetricMaps(const MetricsResult& a,
                                                const MetricsResult& b) {
    std::map<std::string, double> out;
    for (const auto& [k, vb] : b.scalars) {
        auto ia = a.scalars.find(k);
        if (ia == a.scalars.end()) continue;
        if (!std::isfinite(ia->second) || !std::isfinite(vb)) continue;
        out[k] = vb - ia->second;
    }
    return out;
}

} // namespace tether::servo
