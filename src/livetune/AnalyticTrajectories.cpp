/**
 * @file AnalyticTrajectories.cpp
 * @brief Analytic trajectory evaluators — see AnalyticTrajectories.hpp.
 *
 * Math is ported 1:1 from MachineTesterTrajectory.cpp so that evaluating at
 * tau = sampleTime / duration reproduces the offline generator output.
 * DiagonalBox has no MachineTester counterpart (it is a TODO there); the
 * analytic version implements a chamfered square and is the reference.
 */

#include "tether/livetune/AnalyticTrajectories.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

namespace LiveTune {
namespace {

constexpr double kPi = 3.14159265358979323846;

using PosArr = std::array<double, 9>;
using VelArr = std::array<double, 9>;
using EvalFn = std::function<void(double tSec, PosArr& pos, VelArr& vel)>;

/// Trajectory evaluated from seconds-since-start; tau maps linearly onto
/// [0, durationSec].
class FuncTrajectory final : public AnalyticTrajectory {
public:
    FuncTrajectory(double durationSec, uint16_t mask, EvalFn fn)
        : duration_(durationSec), mask_(mask), fn_(std::move(fn)) {}

    double durationSec() const override { return duration_; }
    uint16_t axisMask() const override { return mask_; }

    void evaluate(double tau, PosArr& pos, VelArr& vel) const override {
        pos.fill(0.0);
        vel.fill(0.0);
        const double t = std::clamp(tau, 0.0, 1.0) * duration_;
        fn_(t, pos, vel);
    }

private:
    double duration_;
    uint16_t mask_;
    EvalFn fn_;
};

inline bool validAxis(int axis) { return axis >= 0 && axis < 9; }

//-----------------------------------------------------------------------------
// Single-axis evaluators (t in seconds, position/velocity in mm / mm/s)
//-----------------------------------------------------------------------------

std::unique_ptr<AnalyticTrajectory> makeSinusoid(const SingleAxisTestConfig& c) {
    if (!validAxis(c.axis) || c.frequency <= 0.0 || c.cycles <= 0) return nullptr;
    const double duration = static_cast<double>(c.cycles) / c.frequency;
    if (duration <= 0.0) return nullptr;
    const double omega = 2.0 * kPi * c.frequency;
    const int a = c.axis;
    const double center = c.centerPosition, amp = c.amplitude;
    return std::make_unique<FuncTrajectory>(duration, uint16_t{1} << a,
        [a, center, amp, omega](double t, PosArr& p, VelArr& v) {
            p[a] = center + amp * std::sin(omega * t);
            v[a] = amp * omega * std::cos(omega * t);
        });
}

std::unique_ptr<AnalyticTrajectory> makeRamp(const SingleAxisTestConfig& c) {
    if (!validAxis(c.axis)) return nullptr;
    const double vel = c.velocity / 60.0;  // mm/min -> mm/s
    if (vel <= 0.0 || c.amplitude == 0.0) return nullptr;
    const double duration = std::abs(c.amplitude) / vel;
    const double dir = (c.amplitude >= 0.0) ? 1.0 : -1.0;
    const int a = c.axis;
    const double center = c.centerPosition;
    return std::make_unique<FuncTrajectory>(duration, uint16_t{1} << a,
        [a, center, vel, dir](double t, PosArr& p, VelArr& v) {
            p[a] = center + dir * vel * t;
            v[a] = dir * vel;
        });
}

std::unique_ptr<AnalyticTrajectory> makeSCurve(const SingleAxisTestConfig& c) {
    if (!validAxis(c.axis) || c.amplitude == 0.0) return nullptr;
    const double jerk = c.jerk;
    const double accel = c.acceleration;
    const double velMax = c.velocity / 60.0;
    if (jerk <= 0.0 || accel <= 0.0 || velMax <= 0.0) return nullptr;

    // Port of MachineTester::generateSCurve timing (simplified 3-phase model).
    const double ta = accel / jerk;
    const double va = 0.5 * jerk * ta * ta;
    double tcv = (velMax - 2.0 * va) / accel;
    if (tcv < 0.0) tcv = 0.0;
    const double totalTime = 4.0 * ta + 2.0 * tcv;
    const double distAccel =
        velMax * (2.0 * ta + tcv) - 0.5 * accel * (2.0 * ta + tcv) * (2.0 * ta + tcv);
    double tcruise = (c.amplitude - 2.0 * distAccel) / velMax;
    if (tcruise < 0.0) tcruise = 0.0;
    const double duration = 2.0 * totalTime + tcruise;
    if (duration <= 0.0 || !std::isfinite(duration)) return nullptr;

    const int a = c.axis;
    const double startPos = c.centerPosition - c.amplitude / 2.0;
    const double amp = c.amplitude;
    return std::make_unique<FuncTrajectory>(duration, uint16_t{1} << a,
        [a, startPos, amp, velMax, accel, totalTime, tcruise, distAccel](
            double t, PosArr& p, VelArr& v) {
            if (t < totalTime) {
                const double phase = t / totalTime;
                const double s = phase * phase * (3.0 - 2.0 * phase);
                p[a] = startPos + distAccel * s;
                v[a] = velMax * 6.0 * phase * (1.0 - phase) / totalTime;
            } else if (t < totalTime + tcruise) {
                p[a] = startPos + distAccel + velMax * (t - totalTime);
                v[a] = velMax;
            } else {
                const double td = t - totalTime - tcruise;
                const double phase = td / totalTime;
                const double s = phase * phase * (3.0 - 2.0 * phase);
                p[a] = startPos + amp - distAccel * (1.0 - s);
                v[a] = velMax * (1.0 - 6.0 * phase * (1.0 - phase) / totalTime);
            }
        });
}

std::unique_ptr<AnalyticTrajectory> makeStep(const SingleAxisTestConfig& c) {
    if (!validAxis(c.axis) || c.duration <= 0.0 || c.cycles <= 0) return nullptr;
    const double stepTime = c.duration / static_cast<double>(c.cycles) / 2.0;
    if (stepTime <= 0.0) return nullptr;
    const int a = c.axis;
    const double center = c.centerPosition, amp = c.amplitude;
    return std::make_unique<FuncTrajectory>(c.duration, uint16_t{1} << a,
        [a, center, amp, stepTime](double t, PosArr& p, VelArr& v) {
            const long stepNum = static_cast<long>(t / stepTime);
            p[a] = center + ((stepNum % 2 == 0) ? 0.0 : amp);
            v[a] = 0.0;
        });
}

std::unique_ptr<AnalyticTrajectory> makeTriangular(const SingleAxisTestConfig& c) {
    if (!validAxis(c.axis) || c.frequency <= 0.0 || c.duration <= 0.0) return nullptr;
    const double period = 1.0 / c.frequency;
    const int a = c.axis;
    const double center = c.centerPosition, amp = c.amplitude;
    const double freq = c.frequency;
    return std::make_unique<FuncTrajectory>(c.duration, uint16_t{1} << a,
        [a, center, amp, period, freq](double t, PosArr& p, VelArr& v) {
            const double phase = std::fmod(t, period) / period;
            const bool rising = phase < 0.5;
            const double value = rising ? (4.0 * phase - 1.0) : (3.0 - 4.0 * phase);
            p[a] = center + amp * value;
            v[a] = amp * 4.0 * freq * (rising ? 1.0 : -1.0);
        });
}

std::unique_ptr<AnalyticTrajectory> makeTrapezoidal(const SingleAxisTestConfig& c) {
    if (!validAxis(c.axis) || c.acceleration <= 0.0 || c.amplitude <= 0.0) {
        return nullptr;
    }
    double velMax = c.velocity / 60.0;
    if (velMax <= 0.0) return nullptr;
    const double accel = c.acceleration;

    // Port of MachineTester::generateTrapezoidal (incl. triangle fallback).
    double tAccel = velMax / accel;
    double distAccel = 0.5 * accel * tAccel * tAccel;
    double distCruise = c.amplitude - 2.0 * distAccel;
    double tCruise = distCruise / velMax;
    if (tCruise < 0.0) {
        tAccel = std::sqrt(c.amplitude / accel);
        tCruise = 0.0;
        velMax = accel * tAccel;
        distAccel = c.amplitude / 2.0;
    }
    const double duration = 2.0 * tAccel + tCruise;
    if (duration <= 0.0 || !std::isfinite(duration)) return nullptr;

    const int a = c.axis;
    const double center = c.centerPosition, amp = c.amplitude;
    return std::make_unique<FuncTrajectory>(duration, uint16_t{1} << a,
        [a, center, accel, velMax, tAccel, tCruise, distAccel, amp](
            double t, PosArr& p, VelArr& v) {
            if (t < tAccel) {
                p[a] = center + 0.5 * accel * t * t;
                v[a] = accel * t;
            } else if (t < tAccel + tCruise) {
                p[a] = center + distAccel + velMax * (t - tAccel);
                v[a] = velMax;
            } else {
                const double td = t - tAccel - tCruise;
                p[a] = center + distAccel + (amp - 2.0 * distAccel) +
                       velMax * td - 0.5 * accel * td * td;
                v[a] = velMax - accel * td;
            }
        });
}

//-----------------------------------------------------------------------------
// Multi-axis evaluators. u/v/w are machine axis indices; center[0..2] is the
// (u,v,w) coordinate frame, matching MachineTester conventions.
//-----------------------------------------------------------------------------

inline uint16_t multiMask(const MultiAxisTestConfig& c) {
    return uint16_t{(validAxis(c.uAxis) ? 1u : 0u) << c.uAxis |
                    (validAxis(c.vAxis) ? 1u : 0u) << c.vAxis |
                    (validAxis(c.wAxis) ? 1u : 0u) << c.wAxis};
}

inline bool multiAxesValid(const MultiAxisTestConfig& c) {
    return validAxis(c.uAxis) && validAxis(c.vAxis) && validAxis(c.wAxis);
}

std::unique_ptr<AnalyticTrajectory> makeCircle(const MultiAxisTestConfig& c) {
    if (!multiAxesValid(c)) return nullptr;
    const double feedVel = c.feedRate / 60.0;
    if (feedVel <= 0.0 || c.radiusU == 0.0 || c.revolutions <= 0) return nullptr;
    const double circumference = 2.0 * kPi * c.radiusU;
    const double duration = circumference * c.revolutions / feedVel;
    if (duration <= 0.0 || !std::isfinite(duration)) return nullptr;
    const double omega = feedVel / c.radiusU;

    const int u = c.uAxis, v = c.vAxis, w = c.wAxis;
    const double c0 = c.center[0], c1 = c.center[1], c2 = c.center[2];
    const double ru = c.radiusU, rv = c.radiusV;
    return std::make_unique<FuncTrajectory>(duration, multiMask(c),
        [u, v, w, c0, c1, c2, ru, rv, omega](double t, PosArr& p, VelArr& vel) {
            const double th = omega * t;
            const double s = std::sin(th), co = std::cos(th);
            p[u] = c0 + ru * co;
            p[v] = c1 + rv * s;
            p[w] = c2;
            vel[u] = -ru * omega * s;
            vel[v] = rv * omega * co;
            vel[w] = 0.0;
        });
}

std::unique_ptr<AnalyticTrajectory> makeEllipse(const MultiAxisTestConfig& c) {
    if (!multiAxesValid(c)) return nullptr;
    const double feedVel = c.feedRate / 60.0;
    if (feedVel <= 0.0 || c.revolutions <= 0) return nullptr;
    const double a = c.radiusU, b = c.radiusV;
    if (a == 0.0 && b == 0.0) return nullptr;
    // Ramanujan circumference approximation (same as MachineTester).
    const double circ = kPi * (3.0 * (a + b) -
                               std::sqrt((3.0 * a + b) * (a + 3.0 * b)));
    const double duration = circ * c.revolutions / feedVel;
    if (duration <= 0.0 || !std::isfinite(duration)) return nullptr;
    const double totalAngle = 2.0 * kPi * c.revolutions;
    const double omega = totalAngle / duration;
    const double rot = c.rotationAngle * kPi / 180.0;
    const double cosR = std::cos(rot), sinR = std::sin(rot);

    const int u = c.uAxis, v = c.vAxis, w = c.wAxis;
    const double c0 = c.center[0], c1 = c.center[1], c2 = c.center[2];
    return std::make_unique<FuncTrajectory>(duration, multiMask(c),
        [u, v, w, c0, c1, c2, a, b, omega, cosR, sinR](double t, PosArr& p,
                                                    VelArr& vel) {
            const double th = omega * t;
            const double s = std::sin(th), co = std::cos(th);
            const double lu = a * co, lv = b * s;
            const double dlu = -a * omega * s, dlv = b * omega * co;
            p[u] = c0 + lu * cosR - lv * sinR;
            p[v] = c1 + lu * sinR + lv * cosR;
            p[w] = c2;
            vel[u] = dlu * cosR - dlv * sinR;
            vel[v] = dlu * sinR + dlv * cosR;
            vel[w] = 0.0;
        });
}

std::unique_ptr<AnalyticTrajectory> makeHelix(const MultiAxisTestConfig& c) {
    // Helix = circle in (u,v) + linear ramp in w. Reuse circle timing.
    auto base = makeCircle(c);
    if (!base) return nullptr;
    const double duration = base->durationSec();
    const double totalHeight = c.pitchW * c.revolutions;
    const int u = c.uAxis, v = c.vAxis, w = c.wAxis;
    const double c2 = c.center[2];
    const double wVel = totalHeight / duration;

    // Wrap: evaluate circle math inline to keep one evaluator.
    const double feedVel = c.feedRate / 60.0;
    const double omega = feedVel / c.radiusU;
    const double c0 = c.center[0], c1 = c.center[1];
    const double ru = c.radiusU, rv = c.radiusV;
    return std::make_unique<FuncTrajectory>(duration, multiMask(c),
        [u, v, w, c0, c1, c2, ru, rv, omega, totalHeight, duration, wVel](
            double t, PosArr& p, VelArr& vel) {
            const double th = omega * t;
            const double s = std::sin(th), co = std::cos(th);
            p[u] = c0 + ru * co;
            p[v] = c1 + rv * s;
            p[w] = c2 + (t / duration) * totalHeight;
            vel[u] = -ru * omega * s;
            vel[v] = rv * omega * co;
            vel[w] = wVel;
        });
}

std::unique_ptr<AnalyticTrajectory> makeLissajous(const MultiAxisTestConfig& c) {
    if (!multiAxesValid(c) || c.duration <= 0.0 || c.revolutions <= 0) return nullptr;
    const double omegaU = 2.0 * kPi * c.lissajousRatioU / c.duration * c.revolutions;
    const double omegaV = 2.0 * kPi * c.lissajousRatioV / c.duration * c.revolutions;
    const double phase = c.lissajousPhase * kPi / 180.0;

    const int u = c.uAxis, v = c.vAxis, w = c.wAxis;
    const double c0 = c.center[0], c1 = c.center[1], c2 = c.center[2];
    const double ru = c.radiusU, rv = c.radiusV;
    return std::make_unique<FuncTrajectory>(c.duration, multiMask(c),
        [u, v, w, c0, c1, c2, ru, rv, omegaU, omegaV, phase](
            double t, PosArr& p, VelArr& vel) {
            const double tu = omegaU * t;
            const double tv = omegaV * t + phase;
            p[u] = c0 + ru * std::sin(tu);
            p[v] = c1 + rv * std::sin(tv);
            p[w] = c2;
            vel[u] = ru * omegaU * std::cos(tu);
            vel[v] = rv * omegaV * std::cos(tv);
            vel[w] = 0.0;
        });
}

std::unique_ptr<AnalyticTrajectory> makeSquare(const MultiAxisTestConfig& c) {
    if (!multiAxesValid(c)) return nullptr;
    const double feedVel = c.feedRate / 60.0;
    if (feedVel <= 0.0 || c.radiusU <= 0.0 || c.revolutions <= 0) return nullptr;
    const double side = 2.0 * c.radiusU;
    const double perimeter = 4.0 * side;
    const double duration = perimeter * c.revolutions / feedVel;
    if (duration <= 0.0 || !std::isfinite(duration)) return nullptr;

    const int u = c.uAxis, v = c.vAxis, w = c.wAxis;
    const double c0 = c.center[0], c1 = c.center[1], c2 = c.center[2];
    const double h = c.radiusU;
    // Same corner order as MachineTester::generateSquare.
    const std::array<std::array<double, 2>, 4> corners{{
        {h, h}, {-h, h}, {-h, -h}, {h, -h}
    }};
    const double timePerSide = side / feedVel;
    const double cycleTime = 4.0 * timePerSide;

    return std::make_unique<FuncTrajectory>(duration, multiMask(c),
        [u, v, w, c0, c1, c2, corners, timePerSide, cycleTime, feedVel](
            double t, PosArr& p, VelArr& vel) {
            const double tc = std::fmod(t, cycleTime);
            const int sideIdx = static_cast<int>(tc / timePerSide);
            const double prog = std::fmod(tc, timePerSide) / timePerSide;
            const int next = (sideIdx + 1) % 4;
            p[u] = c0 + corners[sideIdx][0] +
                   prog * (corners[next][0] - corners[sideIdx][0]);
            p[v] = c1 + corners[sideIdx][1] +
                   prog * (corners[next][1] - corners[sideIdx][1]);
            p[w] = c2;
            vel[u] = (corners[next][0] - corners[sideIdx][0]) / timePerSide;
            vel[v] = (corners[next][1] - corners[sideIdx][1]) / timePerSide;
            vel[w] = 0.0;
        });
}

std::unique_ptr<AnalyticTrajectory> makeRoundedSquare(const MultiAxisTestConfig& c) {
    if (!multiAxesValid(c) || c.cornerRadius <= 0.0) return nullptr;
    const double feedVel = c.feedRate / 60.0;
    const double sideLen = 2.0 * c.radiusU - 2.0 * c.cornerRadius;
    if (feedVel <= 0.0 || sideLen <= 0.0 || c.revolutions <= 0) return nullptr;
    const double arcLen = 0.5 * kPi * c.cornerRadius;
    const double perimeter = 4.0 * (sideLen + arcLen);
    const double duration = perimeter * c.revolutions / feedVel;
    if (duration <= 0.0 || !std::isfinite(duration)) return nullptr;

    const int u = c.uAxis, v = c.vAxis, w = c.wAxis;
    const double c0 = c.center[0], c1 = c.center[1], c2 = c.center[2];
    const double h = c.radiusU, r = c.cornerRadius;
    const double timePerSide = sideLen / feedVel;
    const double timePerArc = arcLen / feedVel;
    const double segmentTime = timePerSide + timePerArc;
    const double cycleTime = 4.0 * segmentTime;

    return std::make_unique<FuncTrajectory>(duration, multiMask(c),
        [u, v, w, c0, c1, c2, h, r, feedVel, timePerSide, timePerArc,
         segmentTime, cycleTime](double t, PosArr& p, VelArr& vel) {
            const double tc = std::fmod(t, cycleTime);
            const int segment = static_cast<int>(tc / segmentTime);
            const double segProgress = std::fmod(tc, segmentTime);
            const bool inArc = segProgress > timePerSide;
            const double localT = inArc ? (segProgress - timePerSide) / timePerArc
                                        : segProgress / timePerSide;
            const double angle = segment * kPi / 2.0;
            const double cosA = std::cos(angle), sinA = std::sin(angle);

            if (!inArc) {
                const double startU = (h - r) * cosA - h * sinA;
                const double startV = (h - r) * sinA + h * cosA;
                const double dirU = -sinA, dirV = cosA;
                p[u] = c0 + startU + localT * (2.0 * h - 2.0 * r) * dirU;
                p[v] = c1 + startV + localT * (2.0 * h - 2.0 * r) * dirV;
                vel[u] = feedVel * dirU;
                vel[v] = feedVel * dirV;
            } else {
                const double centerU = (h - r) * (-sinA) + (h - r) * (-cosA);
                const double centerV = (h - r) * cosA + (h - r) * (-sinA);
                const double startAngle = angle + kPi;
                const double arcAngle = startAngle + localT * kPi / 2.0;
                p[u] = c0 + centerU + r * std::cos(arcAngle);
                p[v] = c1 + centerV + r * std::sin(arcAngle);
                const double angularVel = feedVel / r;
                vel[u] = -r * angularVel * std::sin(arcAngle);
                vel[v] = r * angularVel * std::cos(arcAngle);
            }
            p[w] = c2;
            vel[w] = 0.0;
        });
}

/**
 * DiagonalBox (analytic-only; MachineTester leaves it as TODO).
 * Chamfered square: 4 straight sides + 4 straight diagonal corner cuts,
 * constant feed-rate arc-length parametrization. cornerRadius is the chamfer
 * leg length along each edge.
 */
std::unique_ptr<AnalyticTrajectory> makeDiagonalBox(const MultiAxisTestConfig& c) {
    if (!multiAxesValid(c) || c.cornerRadius <= 0.0) return nullptr;
    const double feedVel = c.feedRate / 60.0;
    if (feedVel <= 0.0 || c.radiusU <= 0.0 || c.revolutions <= 0) return nullptr;
    const double h = c.radiusU;
    const double chamfer = std::min(c.cornerRadius, 0.49 * h);
    const double side = 2.0 * h;
    const double straightLen = side - 2.0 * chamfer;
    if (straightLen <= 0.0) return nullptr;
    const double chamferLen = chamfer * std::sqrt(2.0);
    const double perimeter = 4.0 * (straightLen + chamferLen);
    const double duration = perimeter * c.revolutions / feedVel;
    if (duration <= 0.0 || !std::isfinite(duration)) return nullptr;

    const int u = c.uAxis, v = c.vAxis, w = c.wAxis;
    const double c0 = c.center[0], c1 = c.center[1], c2 = c.center[2];

    // Corner order and edge unit vectors matching generateSquare.
    const std::array<std::array<double, 2>, 4> corners{{
        {h, h}, {-h, h}, {-h, -h}, {h, -h}
    }};
    // e[i] = unit vector corner[i] -> corner[i+1]
    std::array<std::array<double, 2>, 4> edges{};
    for (int i = 0; i < 4; ++i) {
        const int n = (i + 1) % 4;
        const double dx = corners[n][0] - corners[i][0];
        const double dy = corners[n][1] - corners[i][1];
        const double len = std::hypot(dx, dy);
        edges[i] = {dx / len, dy / len};
    }

    // Build 8 waypoints + cumulative arc lengths.
    // For corner i: post = Ci + c*e[i] (leave along edge i),
    //               pre  = Ci - c*e[i-1] (arrive from edge i-1).
    // Sequence: post0, pre1, post1, pre2, post2, pre3, post3, pre0, (close to post0)
    std::array<std::array<double, 2>, 9> pts{};
    std::array<double, 9> cum{};
    int idx = 0;
    auto pushPt = [&](int cornerIdx, bool post) {
        const int eIdx = post ? cornerIdx : (cornerIdx + 3) % 4;
        const double sgn = post ? 1.0 : -1.0;
        pts[idx][0] = corners[cornerIdx][0] + sgn * chamfer * edges[eIdx][0];
        pts[idx][1] = corners[cornerIdx][1] + sgn * chamfer * edges[eIdx][1];
        ++idx;
    };
    for (int i = 0; i < 4; ++i) {
        pushPt(i, true);   // post-chamfer on outgoing edge
        pushPt((i + 1) % 4, false);  // pre-chamfer on incoming edge
    }
    pts[8] = pts[0];  // close the loop
    cum[0] = 0.0;
    for (int i = 1; i <= 8; ++i) {
        cum[i] = cum[i - 1] +
                 std::hypot(pts[i][0] - pts[i - 1][0],
                           pts[i][1] - pts[i - 1][1]);
    }

    return std::make_unique<FuncTrajectory>(duration, multiMask(c),
        [u, v, w, c0, c1, c2, pts, cum, perimeter, feedVel](
            double t, PosArr& p, VelArr& vel) {
            double dist = std::fmod(feedVel * t, perimeter);
            if (dist < 0.0) dist += perimeter;
            // Find segment: largest i with cum[i] <= dist.
            int seg = 0;
            for (int i = 1; i < 8; ++i) {
                if (cum[i] <= dist) seg = i; else break;
            }
            const double segLen = cum[seg + 1] - cum[seg];
            const double f = segLen > 0.0 ? (dist - cum[seg]) / segLen : 0.0;
            const double px = pts[seg][0] + f * (pts[seg + 1][0] - pts[seg][0]);
            const double py = pts[seg][1] + f * (pts[seg + 1][1] - pts[seg][1]);
            p[u] = c0 + px;
            p[v] = c1 + py;
            p[w] = c2;
            if (segLen > 0.0) {
                vel[u] = feedVel * (pts[seg + 1][0] - pts[seg][0]) / segLen;
                vel[v] = feedVel * (pts[seg + 1][1] - pts[seg][1]) / segLen;
            } else {
                vel[u] = vel[v] = 0.0;
            }
            vel[w] = 0.0;
        });
}

} // namespace

TrajectoryPeaks AnalyticTrajectory::estimatePeaks(int samples) const {
    TrajectoryPeaks peaks;
    if (samples < 8) samples = 8;
    const double duration = durationSec();
    if (duration <= 0.0) return peaks;

    std::array<double, 9> pos{}, vel{};
    std::array<std::array<double, 9>, 3> ring{};
    int ringIdx = 0, ringCount = 0;
    const double dtTau = 1.0 / static_cast<double>(samples);

    for (int i = 0; i <= samples; ++i) {
        evaluate(static_cast<double>(i) / samples, pos, vel);
        // Accel via centered difference needs prev/current/next; keep a
        // 3-sample ring of velocities.
        if (ringCount == 3) {
            const auto& vPrev = ring[(ringIdx + 2) % 3];
            const auto& vCur = ring[ringIdx];
            const auto& vNext = ring[(ringIdx + 1) % 3];
            const double dtSec = 2.0 * dtTau * duration;
            if (dtSec > 0.0) {
                for (int a = 0; a < 9; ++a) {
                    const double acc = (vNext[a] - vPrev[a]) / dtSec;
                    if (std::abs(acc) > peaks.peakAccelMmPerSec2[a])
                        peaks.peakAccelMmPerSec2[a] = std::abs(acc);
                }
            }
            for (int a = 0; a < 9; ++a) {
                if (std::abs(vCur[a]) > peaks.peakVelMmPerSec[a])
                    peaks.peakVelMmPerSec[a] = std::abs(vCur[a]);
            }
        }
        ring[ringIdx] = vel;
        ringIdx = (ringIdx + 1) % 3;
        if (ringCount < 3) ++ringCount;
    }
    return peaks;
}

std::unique_ptr<AnalyticTrajectory> makeAnalyticTrajectory(
    const SingleAxisTestConfig& config) {
    switch (config.type) {
        case SingleAxisTestType::Sinusoid:     return makeSinusoid(config);
        case SingleAxisTestType::Ramp:         return makeRamp(config);
        case SingleAxisTestType::SCurve:       return makeSCurve(config);
        case SingleAxisTestType::Step:         return makeStep(config);
        case SingleAxisTestType::Triangular:   return makeTriangular(config);
        case SingleAxisTestType::Trapezoidal:  return makeTrapezoidal(config);
    }
    return nullptr;
}

std::unique_ptr<AnalyticTrajectory> makeAnalyticTrajectory(
    const MultiAxisTestConfig& config) {
    switch (config.type) {
        case MultiAxisTestType::Circle:        return makeCircle(config);
        case MultiAxisTestType::Ellipse:       return makeEllipse(config);
        case MultiAxisTestType::Helix:         return makeHelix(config);
        case MultiAxisTestType::Lissajous:     return makeLissajous(config);
        case MultiAxisTestType::Square:        return makeSquare(config);
        case MultiAxisTestType::RoundedSquare: return makeRoundedSquare(config);
        case MultiAxisTestType::DiagonalBox:   return makeDiagonalBox(config);
    }
    return nullptr;
}

} // namespace LiveTune
