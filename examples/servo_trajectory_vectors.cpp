/**
 * @file servo_trajectory_vectors.cpp
 * @brief Export JSON trajectory test vectors for the TypeScript mirror.
 *
 * Servo Magician (ServoMagigianPlan.md M1.7): src/servo/trajectory.ts in
 * TetherWebUI deliberately mirrors the C++ AnalyticTrajectory evaluators so
 * the client can preview geometry without a round-trip. This tool emits a
 * JSON file of (config, tau, pos, vel) samples — one entry per TestKind —
 * which a vitest consumes to prove the two implementations agree.
 *
 * Usage: servo_trajectory_vectors <output.json> [samplesPerKind]
 */

#include "tether/livetune/ServoTestCatalog.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

using namespace LiveTune;

namespace {

std::string kindName(TestKind k) {
    const TestSpec* s = findTestSpec(k);
    return s ? s->name : "unknown";
}

std::string fmt(double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.17g", v);
    return buf;
}

void appendArray(std::string& out, const std::array<double, 9>& a) {
    out += '[';
    for (int i = 0; i < 9; ++i) {
        if (i) out += ',';
        out += fmt(a[i]);
    }
    out += ']';
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: %s <output.json> [samplesPerKind]\n", argv[0]);
        return 1;
    }
    const int samples = argc > 2 ? std::atoi(argv[2]) : 33;
    if (samples < 2) return 1;

    std::string json;
    json += "{\"samplesPerKind\":" + std::to_string(samples) + ",\"vectors\":[";

    bool firstKind = true;
    for (const auto& spec : servoTestCatalog()) {
        TestConfig cfg;
        cfg.kind = spec.kind;
        cfg.axes.resize(spec.minAxes);
        for (size_t i = 0; i < cfg.axes.size(); ++i) cfg.axes[i] = uint8_t(i);
        for (const auto& p : spec.params) cfg.params[p.key] = p.defaultValue;
        cfg.durationSec = 10.0;
        // Non-default center so translations are exercised.
        cfg.centerMm = {3.0, -2.0, 1.5};

        std::string error;
        auto traj = makeServoTrajectory(cfg, error);
        if (!traj) {
            std::fprintf(stderr, "skip %s: %s\n", spec.name.c_str(), error.c_str());
            continue;
        }

        if (!firstKind) json += ',';
        firstKind = false;
        json += "{\"kind\":\"" + kindName(spec.kind) + "\"";
        json += ",\"axes\":[";
        for (size_t i = 0; i < cfg.axes.size(); ++i) {
            if (i) json += ',';
            json += std::to_string(cfg.axes[i]);
        }
        json += "],\"centerMm\":[";
        for (int i = 0; i < 3; ++i) {
            if (i) json += ',';
            json += fmt(cfg.centerMm[i]);
        }
        json += "],\"durationSec\":" + fmt(traj->durationSec());
        json += ",\"params\":{";
        bool firstP = true;
        for (const auto& [k, v] : cfg.params) {
            if (!firstP) json += ',';
            firstP = false;
            json += "\"" + k + "\":" + fmt(v);
        }
        json += "},\"samples\":[";

        for (int i = 0; i < samples; ++i) {
            const double tau = double(i) / double(samples - 1);
            std::array<double, 9> pos{}, vel{};
            traj->evaluate(tau, pos, vel);
            if (i) json += ',';
            json += "{\"tau\":" + fmt(tau) + ",\"pos\":";
            appendArray(json, pos);
            json += ",\"vel\":";
            appendArray(json, vel);
            json += '}';
        }
        json += "]}";
    }
    json += "]}\n";

    std::ofstream out(argv[1]);
    if (!out) {
        std::fprintf(stderr, "cannot open %s\n", argv[1]);
        return 1;
    }
    out << json;
    std::fprintf(stderr, "wrote %zu bytes to %s\n", json.size(), argv[1]);
    return 0;
}
