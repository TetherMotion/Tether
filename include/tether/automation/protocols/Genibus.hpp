/**GENIbus telegram codec helpers. SPDX-License-Identifier: Apache-2.0 OR MPL-2.0*/
#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace tether::automation::genibus {

inline uint16_t crc16ccitt(std::span<const uint8_t> bytes) {
    uint16_t crc = 0xFFFF;
    for (uint8_t b : bytes) {
        crc ^= static_cast<uint16_t>(b) << 8;
        for (int i = 0; i < 8; ++i)
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
    }
    return crc;
}

inline std::optional<std::vector<uint8_t>> encodeTelegram(
        uint8_t da, uint8_t sa, std::span<const uint8_t> apdu) {
    if (apdu.size() > 248) return std::nullopt;
    const uint8_t le = static_cast<uint8_t>(2 + apdu.size());
    std::vector<uint8_t> f{0x27, le, le, da, sa};
    f.insert(f.end(), apdu.begin(), apdu.end());
    const uint16_t crc = crc16ccitt(std::span<const uint8_t>(f.data() + 1, f.size() - 1));
    f.push_back(static_cast<uint8_t>(crc >> 8));
    f.push_back(static_cast<uint8_t>(crc));
    return f;
}

struct Telegram {
    uint8_t da = 0, sa = 0;
    std::vector<uint8_t> apdu;
    size_t consumed = 0;
};

inline std::optional<Telegram> decodeBuffered(std::span<const uint8_t> buf) {
    for (size_t i = 0; i + 5 <= buf.size(); ++i) {
        if (buf[i] != 0x27) continue;
        const uint8_t le = buf[i + 1];
        if (buf[i + 2] != le || le < 2 || le > 250) continue;
        const size_t need = i + 3 + size_t(le) + 2;
        if (need > buf.size()) return std::nullopt;
        const uint16_t got = static_cast<uint16_t>(buf[i + 3 + le]) << 8 |
                             buf[i + 4 + le];
        if (crc16ccitt(buf.subspan(i + 1, 2 + le)) != got) continue;
        Telegram t;
        t.da = buf[i + 3]; t.sa = buf[i + 4]; t.consumed = need;
        t.apdu.assign(buf.begin() + i + 5, buf.begin() + i + 3 + le);
        return t;
    }
    return std::nullopt;
}

} // namespace tether::automation::genibus
