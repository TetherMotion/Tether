/**MP-Bus frame codec helpers. SPDX-License-Identifier: Apache-2.0 OR MPL-2.0*/
#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace tether::automation::mpbus {

inline uint8_t xorChecksum(std::span<const uint8_t> bytes) {
    uint8_t c = 0;
    for (uint8_t b : bytes) c ^= b;
    return c;
}
inline std::optional<std::vector<uint8_t>> encodeFrame(
        uint8_t da, uint8_t cmd, std::span<const uint8_t> payload) {
    if (payload.size() > 255) return std::nullopt;
    std::vector<uint8_t> f{da, cmd, static_cast<uint8_t>(payload.size())};
    f.insert(f.end(), payload.begin(), payload.end());
    f.push_back(xorChecksum(f));
    return f;
}
struct Frame {
    uint8_t da = 0, cmd = 0;
    std::vector<uint8_t> payload;
    size_t consumed = 0;
};
inline std::optional<Frame> decodeBuffered(std::span<const uint8_t> buf) {
    for (size_t i = 0; i + 4 <= buf.size(); ++i) {
        const uint8_t len = buf[i + 2];
        const size_t need = i + 4 + size_t(len);
        if (need > buf.size()) return std::nullopt;
        if (xorChecksum(buf.subspan(i, 3 + len)) != buf[need - 1]) continue;
        Frame f; f.da = buf[i]; f.cmd = buf[i + 1]; f.consumed = need;
        f.payload.assign(buf.begin() + i + 3, buf.begin() + i + 3 + len);
        return f;
    }
    return std::nullopt;
}
} // namespace tether::automation::mpbus
