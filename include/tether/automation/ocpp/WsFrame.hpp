/* RFC 6455 WebSocket frame wire codec: header encode/parse with
 * 16/64-bit extended lengths, client mask application, and opcode
 * constants.  Pure codec — IO and fragmentation policy stay with
 * the caller.  SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>
#include <vector>

namespace tether::automation::ws {

inline constexpr uint8_t OP_CONT  = 0x0;
inline constexpr uint8_t OP_TEXT  = 0x1;
inline constexpr uint8_t OP_BIN   = 0x2;
inline constexpr uint8_t OP_CLOSE = 0x8;
inline constexpr uint8_t OP_PING  = 0x9;
inline constexpr uint8_t OP_PONG  = 0xA;

/** Encode a complete single frame.  `mask` non-null applies client
    masking with those four bytes. */
inline std::vector<uint8_t> encodeFrame(uint8_t opcode,
                                        const uint8_t* payload, size_t len,
                                        const uint8_t mask[4]) {
    std::vector<uint8_t> f;
    f.push_back(uint8_t(0x80 | opcode));        /* FIN + opcode */
    const uint8_t maskbit = mask ? 0x80 : 0x00;
    if (len < 126) {
        f.push_back(uint8_t(maskbit | uint8_t(len)));
    } else if (len < 65536) {
        f.push_back(uint8_t(maskbit | 126));
        f.push_back(uint8_t(len >> 8));
        f.push_back(uint8_t(len));
    } else {
        f.push_back(uint8_t(maskbit | 127));
        for (int i = 7; i >= 0; --i) f.push_back(uint8_t(len >> (i * 8)));
    }
    if (mask) f.insert(f.end(), mask, mask + 4);
    for (size_t i = 0; i < len; ++i) {
        const uint8_t b = payload[i];
        f.push_back(mask ? uint8_t(b ^ mask[i & 3]) : b);
    }
    return f;
}

inline std::vector<uint8_t> encodeTextFrame(const char* text, size_t len,
                                            const uint8_t mask[4]) {
    return encodeFrame(OP_TEXT, reinterpret_cast<const uint8_t*>(text),
                       len, mask);
}

/** Parsed frame header. */
struct FrameHeader {
    uint8_t opcode = 0;
    bool fin = false;
    bool masked = false;
    uint64_t payloadLen = 0;
    size_t headerLen = 0;    ///< bytes including extended length + mask key
};

/** Parse a frame header at the start of `n` bytes.  Returns false
    when the header is incomplete. */
inline bool parseFrameHeader(const uint8_t* p, size_t n, FrameHeader& out) {
    if (n < 2) return false;
    out.fin = (p[0] & 0x80) != 0;
    out.opcode = p[0] & 0x0F;
    out.masked = (p[1] & 0x80) != 0;
    uint64_t len = p[1] & 0x7F;
    size_t used = 2;
    if (len == 126) {
        if (n < 4) return false;
        len = uint64_t(p[2]) << 8 | p[3];
        used = 4;
    } else if (len == 127) {
        if (n < 10) return false;
        len = 0;
        for (int i = 0; i < 8; ++i) len = (len << 8) | p[2 + i];
        used = 10;
    }
    if (out.masked) {
        if (n < used + 4) return false;
        used += 4;
    }
    out.payloadLen = len;
    out.headerLen = used;
    return true;
}

/** Apply/remove a 4-byte masking key in place. */
inline void applyMask(uint8_t* data, size_t len, const uint8_t mask[4]) {
    for (size_t i = 0; i < len; ++i) data[i] ^= mask[i & 3];
}

} // namespace tether::automation::ws
