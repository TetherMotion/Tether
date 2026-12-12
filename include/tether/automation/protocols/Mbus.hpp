/**M-Bus (EN 13757) wire codec helpers. SPDX-License-Identifier: Apache-2.0 OR MPL-2.0*/
#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace tether::automation::mbus {

inline uint8_t checksum(std::span<const uint8_t> bytes) {
    uint32_t sum = 0;
    for (uint8_t b : bytes) sum += b;
    return static_cast<uint8_t>(sum & 0xFF);
}
inline std::vector<uint8_t> encodeShortFrame(uint8_t control, uint8_t address) {
    std::vector<uint8_t> f{0x10, control, address, 0, 0x16};
    f[3] = checksum(std::span<const uint8_t>(f.data() + 1, 2));
    return f;
}
inline std::optional<std::vector<uint8_t>> encodeLongFrame(
        uint8_t control, uint8_t address, uint8_t ci,
        std::span<const uint8_t> payload) {
    if (payload.size() > 252) return std::nullopt;
    const uint8_t len = static_cast<uint8_t>(3 + payload.size());
    std::vector<uint8_t> f{0x68, len, len, 0x68, control, address, ci};
    f.insert(f.end(), payload.begin(), payload.end());
    f.push_back(checksum(std::span<const uint8_t>(f.data() + 4, 3 + payload.size())));
    f.push_back(0x16);
    return f;
}

struct Frame {
    enum class Kind : uint8_t { Ack, Long } kind = Kind::Ack;
    std::vector<uint8_t> body; /**< C,A,CI,data for long frames. */
    size_t consumed = 0;
};

/**Find and decode the first complete frame in buffered bytes.
   Returns nullopt when no complete valid frame is present yet. */
inline std::optional<Frame> decodeBuffered(std::span<const uint8_t> buf) {
    for (size_t i = 0; i < buf.size(); ++i) {
        if (buf[i] == 0xE5) {
            Frame f; f.kind = Frame::Kind::Ack; f.consumed = i + 1;
            return f;
        }
        if (buf[i] != 0x68 || i + 4 >= buf.size() || buf[i + 3] != 0x68)
            continue;
        const uint8_t len = buf[i + 1];
        if (buf[i + 2] != len) continue;
        const size_t need = i + 4 + size_t(len) + 2;
        if (need > buf.size()) return std::nullopt;
        if (buf[need - 1] != 0x16) continue;
        const auto body = buf.subspan(i + 4, len);
        if (checksum(body) != buf[need - 2]) continue;
        Frame f; f.kind = Frame::Kind::Long; f.consumed = need;
        f.body.assign(body.begin(), body.end());
        return f;
    }
    return std::nullopt;
}

} // namespace tether::automation::mbus
