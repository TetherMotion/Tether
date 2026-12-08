/**EnOcean Serial Protocol 3 codec helpers. SPDX-License-Identifier: Apache-2.0 OR MPL-2.0*/
#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace tether::automation::enocean {

inline uint8_t crc8(std::span<const uint8_t> bytes) {
    uint8_t crc = 0;
    for (uint8_t b : bytes) {
        crc ^= b;
        for (int i = 0; i < 8; ++i)
            crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x07)
                               : static_cast<uint8_t>(crc << 1);
    }
    return crc;
}

inline void appendU32be(std::vector<uint8_t>& out, uint32_t v) {
    for (int i = 3; i >= 0; --i) out.push_back(static_cast<uint8_t>(v >> (i * 8)));
}

inline std::vector<uint8_t> encodePacket(uint8_t packet_type,
        std::span<const uint8_t> data, std::span<const uint8_t> optional) {
    std::vector<uint8_t> f{0x55,
        static_cast<uint8_t>(data.size() >> 8), static_cast<uint8_t>(data.size()),
        static_cast<uint8_t>(optional.size()), packet_type, 0};
    f[5] = crc8(std::span<const uint8_t>(f.data() + 1, 4));
    f.insert(f.end(), data.begin(), data.end());
    f.insert(f.end(), optional.begin(), optional.end());
    f.push_back(crc8(std::span<const uint8_t>(f.data() + 6, data.size() + optional.size())));
    return f;
}

inline std::vector<uint8_t> encodeRadio(uint8_t org, uint32_t sender,
        uint32_t destination, std::span<const uint8_t> payload) {
    std::vector<uint8_t> data{org};
    data.insert(data.end(), payload.begin(), payload.end());
    appendU32be(data, sender);
    data.push_back(0x00);      // status
    std::vector<uint8_t> opt;
    appendU32be(opt, destination);
    opt.push_back(0x30);       // dBm
    opt.push_back(0x00);       // security
    return encodePacket(1, data, opt); // 1 = ERP1/radio in tplc's public surface
}

struct Packet {
    uint8_t packet_type = 0;
    std::vector<uint8_t> data;
    std::vector<uint8_t> optional;
    size_t consumed = 0;
};

inline std::optional<Packet> decodeBuffered(std::span<const uint8_t> buf) {
    for (size_t i = 0; i + 6 <= buf.size(); ++i) {
        if (buf[i] != 0x55) continue;
        const uint16_t dlen = static_cast<uint16_t>(buf[i + 1]) << 8 | buf[i + 2];
        const uint8_t olen = buf[i + 3];
        const size_t need = i + 6 + size_t(dlen) + size_t(olen) + 1;
        if (need > buf.size()) return std::nullopt;
        if (crc8(buf.subspan(i + 1, 4)) != buf[i + 5] ||
            crc8(buf.subspan(i + 6, dlen + olen)) != buf[i + 6 + dlen + olen])
            continue;
        Packet p;
        p.packet_type = buf[i + 4]; p.consumed = need;
        p.data.assign(buf.begin() + i + 6, buf.begin() + i + 6 + dlen);
        p.optional.assign(buf.begin() + i + 6 + dlen, buf.begin() + i + 6 + dlen + olen);
        return p;
    }
    return std::nullopt;
}

} // namespace tether::automation::enocean
