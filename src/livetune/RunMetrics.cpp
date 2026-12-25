/**
 * @file RunMetrics.cpp — see RunMetrics.hpp.
 */

#include "tether/livetune/RunMetrics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace LiveTune {

ErrorStatistics computeErrorStatistics(const std::vector<double>& values) {
    ErrorStatistics stats;
    stats.sampleCount = values.size();
    if (values.empty()) return stats;

    double sum = 0.0, sumSq = 0.0, sumLog = 0.0;
    double minVal = std::numeric_limits<double>::max();
    double maxVal = std::numeric_limits<double>::lowest();
    size_t posCount = 0;
    for (double v : values) {
        double a = std::abs(v);
        sum += a;
        sumSq += a * a;
        if (a > 0) { sumLog += std::log(a); ++posCount; }
        minVal = std::min(minVal, a);
        maxVal = std::max(maxVal, a);
    }
    const double n = double(values.size());
    stats.minError = minVal;
    stats.maxError = maxVal;
    stats.meanError = sum / n;
    stats.rmsError = std::sqrt(sumSq / n);
    stats.geometricMean =
        posCount ? std::exp(sumLog / double(posCount)) : 0.0;

    double var = 0.0;
    for (double v : values) {
        double d = std::abs(v) - stats.meanError;
        var += d * d;
    }
    stats.stdDev = std::sqrt(var / n);

    std::vector<double> sorted(values.size());
    std::transform(values.begin(), values.end(), sorted.begin(),
                   [](double v) { return std::abs(v); });
    std::sort(sorted.begin(), sorted.end());
    auto pct = [&](double p) {
        double idx = p * (sorted.size() - 1.0);
        size_t lo = size_t(std::floor(idx)), hi = size_t(std::ceil(idx));
        lo = std::min(lo, sorted.size() - 1);
        hi = std::min(hi, sorted.size() - 1);
        return sorted[lo] + (sorted[hi] - sorted[lo]) * (idx - lo);
    };
    stats.p95Error = pct(0.95);
    stats.p99Error = pct(0.99);
    return stats;
}

std::vector<TrackingDeviation> decomposeTrackingError(
    const std::vector<std::array<double, 3>>& ideal,
    const std::vector<std::array<double, 3>>& actual) {
    if (ideal.size() != actual.size()) return {};
    std::vector<TrackingDeviation> out(ideal.size());
    const size_t n = ideal.size();
    for (size_t i = 0; i < n; ++i) {
        // Central-difference tangent on the ideal path.
        const size_t i0 = i == 0 ? 0 : i - 1;
        const size_t i1 = i + 1 >= n ? n - 1 : i + 1;
        std::array<double, 3> t{
            ideal[i1][0] - ideal[i0][0],
            ideal[i1][1] - ideal[i0][1],
            ideal[i1][2] - ideal[i0][2]};
        const double tn = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);

        std::array<double, 3> e{
            actual[i][0] - ideal[i][0],
            actual[i][1] - ideal[i][1],
            actual[i][2] - ideal[i][2]};
        const double en = std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);

        if (tn < 1e-12) {
            out[i].lagMm = 0.0;
            out[i].contourMm = en;
        } else {
            double lag = (e[0] * t[0] + e[1] * t[1] + e[2] * t[2]) / tn;
            double cx = e[0] - lag * t[0] / tn;
            double cy = e[1] - lag * t[1] / tn;
            double cz = e[2] - lag * t[2] / tn;
            out[i].lagMm = lag;
            out[i].contourMm =
                std::sqrt(cx * cx + cy * cy + cz * cz);
        }
    }
    return out;
}

CircleFit fitCircleXY(const std::vector<std::pair<double, double>>& points) {
    CircleFit r;
    r.pointCount = points.size();
    if (points.size() < 3) return r;

    // Kasa algebraic fit: x²+y² + D·x + E·y + F = 0.
    double sx = 0, sy = 0, sxz = 0, syz = 0, szz = 0, sxz2 = 0, syz2 = 0;
    // Normal equations for [D,E,F]:
    //   [Σx² Σxy Σx] [D]   [-Σx·z]
    //   [Σxy Σy² Σy] [E] = [-Σy·z]   with z = x²+y²
    //   [Σx  Σy  n ] [F]   [-Σz ]
    double sxx = 0, sxy = 0, syy = 0, sx_ = 0, sy_ = 0;
    double sxz_ = 0, syz_ = 0, sz_ = 0;
    for (auto& [x, y] : points) {
        double z = x * x + y * y;
        sxx += x * x; sxy += x * y; syy += y * y;
        sx_ += x; sy_ += y;
        sxz_ += x * z; syz_ += y * z; sz_ += z;
    }
    const double n = double(points.size());
    // Solve 3x3 via Cramer's rule.
    auto det3 = [](double a, double b, double c,
                   double d, double e, double f,
                   double g, double h, double i) {
        return a * (e * i - f * h) - b * (d * i - f * g) +
               c * (d * h - e * g);
    };
    double A[3][3] = {{sxx, sxy, sx_}, {sxy, syy, sy_}, {sx_, sy_, n}};
    double bx[3] = {-sxz_, -syz_, -sz_};
    double d0 = det3(A[0][0], A[0][1], A[0][2], A[1][0], A[1][1], A[1][2],
                    A[2][0], A[2][1], A[2][2]);
    if (std::abs(d0) < 1e-12) return r;
    double sol[3];
    for (int col = 0; col < 3; ++col) {
        double M[3][3];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) M[i][j] = (j == col) ? bx[i] : A[i][j];
        sol[col] = det3(M[0][0], M[0][1], M[0][2], M[1][0], M[1][1], M[1][2],
                        M[2][0], M[2][1], M[2][2]) / d0;
    }
    (void)sx; (void)sy; (void)sxz; (void)syz; (void)szz; (void)sxz2; (void)syz2;

    const double D = sol[0], E = sol[1], F = sol[2];
    const double radicand = (D * D + E * E) / 4.0 - F;
    if (radicand <= 0) return r;
    r.cx = -D / 2.0;
    r.cy = -E / 2.0;
    const double radius = std::sqrt(radicand);

    std::vector<double> radii;
    radii.reserve(points.size());
    double minR = std::numeric_limits<double>::max();
    double maxR = std::numeric_limits<double>::lowest();
    for (auto& [x, y] : points) {
        double rr = std::hypot(x - r.cx, y - r.cy);
        radii.push_back(rr);
        minR = std::min(minR, rr);
        maxR = std::max(maxR, rr);
    }
    r.meanRadiusMm = std::accumulate(radii.begin(), radii.end(), 0.0) / n;
    double ss = 0.0;
    for (double rr : radii) {
        double d = rr - r.meanRadiusMm;
        ss += d * d;
        r.radialMaxMm = std::max(r.radialMaxMm, std::abs(d));
    }
    r.radialRmsMm = std::sqrt(ss / n);
    r.circularityMm = maxR - minR;
    r.ok = true;
    return r;
}

} // namespace LiveTune
