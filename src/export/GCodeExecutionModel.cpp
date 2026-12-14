/**
 * @file GCodeExecutionModel.cpp
 * @brief Execution cornering/time models.
 */

#include "tether/export/GCodeExecutionModel.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace GCodeExport {

namespace {

using tether::motion::RVec;

constexpr double kSqrt2 = std::numbers::sqrt2;

std::size_t spatialDim(const RVec& v) {
    return std::min<std::size_t>(v.dim(), 3);
}

struct PlaneAxes3 {
    std::size_t u = 0;
    std::size_t v = 1;
    std::size_t w = 2;
};

PlaneAxes3 planeAxes3(ExportArcPlane plane) {
    switch (plane) {
        case ExportArcPlane::XY: return {0, 1, 2};
        case ExportArcPlane::XZ: return {2, 0, 1};
        case ExportArcPlane::YZ: return {1, 2, 0};
    }
    return {0, 1, 2};
}

RVec arcTangent(const ExportedPrimitive& p, const RVec& point) {
    const PlaneAxes3 ax = planeAxes3(p.plane);
    const std::size_t dim = point.dim();
    RVec t = RVec::zero(dim);
    const double x = point.unchecked(ax.u) - p.center.unchecked(ax.u);
    const double y = point.unchecked(ax.v) - p.center.unchecked(ax.v);
    if (p.sweepRad > 0.0) {
        t[ax.u] = -y;
        t[ax.v] = x;
    } else {
        t[ax.u] = y;
        t[ax.v] = -x;
    }
    return t;
}

double dotSpatial(const RVec& a, const RVec& b) {
    const std::size_t dim = std::min(spatialDim(a), spatialDim(b));
    double s = 0.0;
    for (std::size_t i = 0; i < dim; ++i) {
        s += a.unchecked(i) * b.unchecked(i);
    }
    return s;
}

double klipperJunctionV2(const RVec& prevDir, const RVec& nextDir,
                         double feedPrev, double feedNext, double lenPrev,
                         double lenNext, const KlipperScvConfig& config) {
    const double dot = dotSpatial(prevDir, nextDir);
    const double junctionCosTheta = -dot;

    if (dot <= -1.0 + 1e-12) return 0.0;

    const double sinThetaD2 = std::sqrt(std::max(0.5 * (1.0 - junctionCosTheta), 0.0));
    const double cosThetaD2 = std::sqrt(std::max(0.5 * (1.0 + junctionCosTheta), 0.0));

    double limit = std::min(feedPrev * feedPrev, feedNext * feedNext);

    if (1.0 - sinThetaD2 > 0.0 && cosThetaD2 > 0.0) {
        const double rJd = sinThetaD2 / (1.0 - sinThetaD2);
        const double scv = config.squareCornerVelocityMmPerSec;
        const double junctionDeviation =
            scv * scv * (kSqrt2 - 1.0) / config.maxAccelMmPerSec2;
        const double moveJdV2 = rJd * junctionDeviation * config.maxAccelMmPerSec2;
        const double quarterTanThetaD2 = 0.25 * sinThetaD2 / cosThetaD2;
        const double moveCentripetalV2 =
            (2.0 * lenNext * config.maxAccelMmPerSec2) * quarterTanThetaD2;
        const double prevCentripetalV2 =
            (2.0 * lenPrev * config.maxAccelMmPerSec2) * quarterTanThetaD2;
        limit = std::min({limit, moveJdV2, moveCentripetalV2,
                          prevCentripetalV2});
    }

    return std::max(0.0, limit);
}

double cruiseSpeed(const ExportedPrimitive& p, const KlipperScvConfig& config) {
    return std::min(p.feedMmPerMin / 60.0, config.maxVelocityMmPerSec);
}

void requireFeeds(const ExportProgram& program) {
    for (const auto& p : program.primitives) {
        if (!(std::isfinite(p.feedMmPerMin) && p.feedMmPerMin > 0.0)) {
            throw std::invalid_argument(
                "execution model requires positive finite primitive feeds "
                "(run FeedMapper first)");
        }
    }
}

ExecutionEstimate estimateSpatial(const ExportProgram& program,
                                  const KlipperScvConfig& config,
                                  bool klipperModel, double sourceProfileTime,
                                  double (*junctionFn)(
                                      const ExportedPrimitive&,
                                      const ExportedPrimitive&, void*),
                                  void* ctx) {
    requireFeeds(program);
    ExecutionEstimate est;
    est.sourceProfileTimeSeconds = sourceProfileTime;

    for (const auto& d : program.dwells) {
        est.estimatedTimeSeconds += d.durationSeconds;
    }
    for (const auto& ev : program.auxEvents) {
        double maxDelta = 0.0;
        for (double v : ev.auxDelta) maxDelta = std::max(maxDelta, std::abs(v));
        est.estimatedTimeSeconds += maxDelta / (ev.feedMmPerMin / 60.0);
    }

    const std::size_t n = program.primitives.size();
    if (n == 0) {
        est.timeMismatchSeconds =
            est.estimatedTimeSeconds - est.sourceProfileTimeSeconds;
        return est;
    }

    // Junction velocities: n+1 entries, start/end zero.
    std::vector<double> jv(n + 1, 0.0);
    for (std::size_t i = 1; i < n; ++i) {
        double v2 = junctionFn(program.primitives[i - 1], program.primitives[i],
                               ctx);
        const double capPrev = cruiseSpeed(program.primitives[i - 1], config);
        const double capNext = cruiseSpeed(program.primitives[i], config);
        v2 = std::min(v2, std::min(capPrev * capPrev, capNext * capNext));
        jv[i] = std::sqrt(std::max(0.0, v2));
    }
    est.junctionVelocitiesMmPerSec = jv;

    bool anyTessellation = false;
    const double a = config.maxAccelMmPerSec2;

    for (std::size_t i = 0; i < n; ++i) {
        const ExportedPrimitive& p = program.primitives[i];
        const double vc = cruiseSpeed(p, config);
        const double d = p.lengthMm();
        const double v0 = jv[i];
        const double vf = jv[i + 1];

        std::size_t segments = 1;
        if (klipperModel && p.kind != PrimitiveKind::Line) {
            segments = std::max<std::size_t>(
                1, static_cast<std::size_t>(
                       std::floor(d / config.arcResolutionMm)));
            if (segments > 1) anyTessellation = true;
        }

        const double pieceLen = d / static_cast<double>(segments);
        for (std::size_t s = 0; s < segments; ++s) {
            double s0v = (s == 0) ? v0 : vc;
            double s1v = (s + 1 == segments) ? vf : vc;

            const double dreq = (vc * vc - s0v * s0v) / (2.0 * a) +
                                (vc * vc - s1v * s1v) / (2.0 * a);
            if (pieceLen >= dreq && vc > 0.0) {
                const double accelD = (vc * vc - s0v * s0v) / (2.0 * a);
                const double decelD = (vc * vc - s1v * s1v) / (2.0 * a);
                const double cruiseD = std::max(0.0, pieceLen - accelD - decelD);
                const double tAccel = accelD / (0.5 * (s0v + vc));
                const double tDecel = decelD / (0.5 * (vc + s1v));
                est.estimatedTimeSeconds +=
                    tAccel + cruiseD / vc + tDecel;
            } else {
                // Boundary reachability repair.
                if (s0v > s1v && s0v * s0v > s1v * s1v + 2.0 * a * pieceLen) {
                    s0v = std::sqrt(s1v * s1v + 2.0 * a * pieceLen);
                    ++est.kinematicViolationCount;
                } else if (s1v > s0v &&
                           s1v * s1v > s0v * s0v + 2.0 * a * pieceLen) {
                    s1v = std::sqrt(s0v * s0v + 2.0 * a * pieceLen);
                    ++est.kinematicViolationCount;
                }
                const double vp =
                    std::sqrt(std::max(0.0, a * pieceLen +
                                               0.5 * (s0v * s0v + s1v * s1v)));
                est.estimatedTimeSeconds += (vp - s0v) / a + (vp - s1v) / a;
            }
        }
    }

    est.modelLabel = anyTessellation
                         ? "pairwise-trapezoidal-estimate-optimistic-arc-"
                           "internal-speeds"
                         : "pairwise-trapezoidal-estimate";
    if (est.kinematicViolationCount > 0) {
        est.modelLabel += "-with-kinematic-repair";
    }

    double minV = std::numeric_limits<double>::infinity();
    double maxV = 0.0;
    for (std::size_t i = 1; i + 1 < jv.size(); ++i) {
        minV = std::min(minV, jv[i]);
        maxV = std::max(maxV, jv[i]);
    }
    est.minJunctionVelocityMmPerSec = std::isfinite(minV) ? minV : 0.0;
    est.maxJunctionVelocityMmPerSec = maxV;

    est.timeMismatchSeconds =
        est.estimatedTimeSeconds - est.sourceProfileTimeSeconds;
    return est;
}

} // namespace

RVec unitTangentAtStart(const ExportedPrimitive& primitive) {
    if (primitive.kind == PrimitiveKind::Line) {
        const std::size_t dim = primitive.begin.dim();
        RVec t = RVec::zero(dim);
        const std::size_t n = spatialDim(primitive.begin);
        for (std::size_t i = 0; i < n; ++i) {
            t[i] = primitive.end.unchecked(i) - primitive.begin.unchecked(i);
        }
        const double norm = t.norm();
        if (!(norm > 0.0)) {
            throw std::domain_error("unitTangentAtStart: degenerate line");
        }
        return t / norm;
    }
    RVec t = arcTangent(primitive, primitive.begin);
    const double norm = t.norm();
    if (!(norm > 0.0)) {
        throw std::domain_error("unitTangentAtStart: degenerate arc");
    }
    return t / norm;
}

RVec unitTangentAtEnd(const ExportedPrimitive& primitive) {
    if (primitive.kind == PrimitiveKind::Line) {
        const std::size_t dim = primitive.begin.dim();
        RVec t = RVec::zero(dim);
        const std::size_t n = spatialDim(primitive.begin);
        for (std::size_t i = 0; i < n; ++i) {
            t[i] = primitive.end.unchecked(i) - primitive.begin.unchecked(i);
        }
        const double norm = t.norm();
        if (!(norm > 0.0)) {
            throw std::domain_error("unitTangentAtEnd: degenerate line");
        }
        return t / norm;
    }
    RVec t = arcTangent(primitive, primitive.end);
    const double norm = t.norm();
    if (!(norm > 0.0)) {
        throw std::domain_error("unitTangentAtEnd: degenerate arc");
    }
    return t / norm;
}

double klipperJunctionVelocitySquaredAtCruise(
    const ExportedPrimitive& previous, const ExportedPrimitive& next,
    double cruiseMmPerSec, const KlipperScvConfig& config) {
    if (!(std::isfinite(cruiseMmPerSec) && cruiseMmPerSec > 0.0)) {
        throw std::invalid_argument(
            "klipperJunctionVelocitySquaredAtCruise: cruise must be positive "
            "and finite");
    }
    const RVec prevDir = unitTangentAtEnd(previous);
    const RVec nextDir = unitTangentAtStart(next);
    return klipperJunctionV2(prevDir, nextDir, cruiseMmPerSec, cruiseMmPerSec,
                             previous.lengthMm(), next.lengthMm(), config);
}

ExactStopModel::ExactStopModel(KlipperScvConfig config)
    : config_(std::move(config)) {}

double ExactStopModel::junctionVelocitySquared(
    const ExportedPrimitive&, const ExportedPrimitive&) const {
    return 0.0;
}

ExecutionEstimate ExactStopModel::estimate(
    const ExportProgram& program, double sourceProfileTimeSeconds) const {
    return estimateSpatial(
        program, config_, false, sourceProfileTimeSeconds,
        [](const ExportedPrimitive&, const ExportedPrimitive&,
           void*) -> double { return 0.0; },
        nullptr);
}

KlipperSquareCornerVelocityModel::KlipperSquareCornerVelocityModel(
    KlipperScvConfig config)
    : config_(std::move(config)) {}

double KlipperSquareCornerVelocityModel::junctionVelocitySquared(
    const ExportedPrimitive& previous, const ExportedPrimitive& next) const {
    if (!(std::isfinite(previous.feedMmPerMin) && previous.feedMmPerMin > 0.0) ||
        !(std::isfinite(next.feedMmPerMin) && next.feedMmPerMin > 0.0)) {
        throw std::invalid_argument(
            "junctionVelocitySquared requires positive finite feeds");
    }
    const RVec prevDir = unitTangentAtEnd(previous);
    const RVec nextDir = unitTangentAtStart(next);
    return klipperJunctionV2(prevDir, nextDir, previous.feedMmPerMin / 60.0,
                             next.feedMmPerMin / 60.0, previous.lengthMm(),
                             next.lengthMm(), config_);
}

ExecutionEstimate KlipperSquareCornerVelocityModel::estimate(
    const ExportProgram& program, double sourceProfileTimeSeconds) const {
    return estimateSpatial(
        program, config_, true, sourceProfileTimeSeconds,
        [](const ExportedPrimitive& a, const ExportedPrimitive& b,
           void* ctx) -> double {
            const auto* self =
                static_cast<const KlipperSquareCornerVelocityModel*>(ctx);
            return self->junctionVelocitySquared(a, b);
        },
        const_cast<KlipperSquareCornerVelocityModel*>(this));
}

} // namespace GCodeExport
