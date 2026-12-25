/* IEC 60870-5-104 wire codec: APCI frame construction (U/S/I),
 * 15-bit sequence numbers, frame header parsing/resynchronisation,
 * and the ASDU header codec with configurable COT/CA field sizes.
 * Pure codec — transport, windows, and session driving stay with
 * the caller.  SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>

namespace tether::automation::iec870 {

/* k = max unconfirmed I-frames we may send, w = I-frames we receive
   before sending an S-frame ack (IEC 60870-5-104 typical values) */
inline constexpr uint32_t K_WINDOW = 12;
inline constexpr uint32_t W_WINDOW = 8;
inline constexpr uint32_t SEQ_MOD = 32768;

/* U-format control octets */
inline constexpr uint8_t U_STARTDT_ACT = 0x07;
inline constexpr uint8_t U_STARTDT_CON = 0x0B;
inline constexpr uint8_t U_STOPDT_ACT  = 0x13;
inline constexpr uint8_t U_STOPDT_CON  = 0x23;
inline constexpr uint8_t U_TESTFR_ACT  = 0x43;
inline constexpr uint8_t U_TESTFR_CON  = 0x83;

inline constexpr uint8_t START_CHAR = 0x68;

/** fixed 6-byte U frame: 68 04 <cf1> 00 00 00 */
inline void buildUFrame(uint8_t* out, uint8_t func) {
    out[0] = 0x68; out[1] = 0x04; out[2] = func;
    out[3] = 0; out[4] = 0; out[5] = 0;
}

/** fixed 6-byte S frame: 68 04 01 00 <recv*2 LE16> */
inline void buildSFrame(uint8_t* out, uint16_t recv_count) {
    const uint32_t v = uint32_t(recv_count) * 2;
    out[0] = 0x68; out[1] = 0x04; out[2] = 0x01; out[3] = 0x00;
    out[4] = uint8_t(v & 0xFF);
    out[5] = uint8_t((v >> 8) & 0xFF);
}

/** decode a 15-bit sequence number from two control octets
    (stored shifted left 1, little-endian) */
inline uint32_t decodeSeq(const uint8_t* p) {
    return ((uint32_t(p[1]) << 8) | (uint32_t(p[0]) & 0xFE)) / 2;
}

inline void encodeSeq(uint8_t* p, uint16_t seq) {
    const uint32_t v = uint32_t(seq) * 2;
    p[0] = uint8_t(v & 0xFF);
    p[1] = uint8_t((v >> 8) & 0xFF);
}

/** ASDU header sizes: COT 1 or 2 bytes, CA 1 or 2 bytes. */
inline size_t asduHeaderLen(uint16_t cot_size, uint16_t ca_size) {
    return 2 + cot_size + ca_size;
}

/** Write an ASDU header + payload into `out`; returns ASDU length. */
inline size_t buildAsdu(uint8_t* out, uint8_t type_id, uint8_t vsq,
                        uint32_t cot, uint32_t ca,
                        uint16_t cot_size, uint16_t ca_size,
                        const uint8_t* payload, size_t plen) {
    size_t p = 0;
    out[p++] = type_id;
    out[p++] = vsq;
    out[p++] = uint8_t(cot & 0xFF);
    if (cot_size == 2) out[p++] = uint8_t((cot >> 8) & 0xFF);
    out[p++] = uint8_t(ca & 0xFF);
    if (ca_size == 2) out[p++] = uint8_t((ca >> 8) & 0xFF);
    if (plen) memcpy(out + p, payload, plen);
    return p + plen;
}

/** Build a complete I-frame in `out`.  Returns frame length,
    0 on overflow. */
inline size_t buildIFrame(uint8_t* out, size_t cap,
                          uint16_t send_count, uint16_t recv_count,
                          const uint8_t* asdu, size_t asdu_len) {
    if (6 + asdu_len > cap || asdu_len + 4 > 253) return 0;
    out[0] = 0x68;
    out[1] = uint8_t(4 + asdu_len);
    encodeSeq(out + 2, send_count);
    encodeSeq(out + 4, recv_count);
    memcpy(out + 6, asdu, asdu_len);
    return 6 + asdu_len;
}

/** Frame format classification from the first control octet. */
enum class ApciFormat { I, S, U, Invalid };

inline ApciFormat apciFormat(uint8_t cf1) {
    if ((cf1 & 1) == 0) return ApciFormat::I;
    if ((cf1 & 3) == 1) return ApciFormat::S;
    if ((cf1 & 3) == 3) return ApciFormat::U;
    return ApciFormat::Invalid;
}

/** Validate a frame header at the start of a stream buffer holding
    `avail` bytes.  Returns total frame length, 0 = need more bytes,
    -1 = malformed. */
inline int apciFrameLen(const uint8_t* buf, size_t avail) {
    if (avail < 2) return 0;
    if (buf[0] != 0x68) return -1;
    const size_t total = size_t(buf[1]) + 2;
    if (total < 6 || total > 255 + 2) return -1;
    if (avail < total) return 0;
    return int(total);
}

/** Parsed ASDU header (view into the frame). */
struct AsduHeader {
    uint8_t type_id = 0;
    uint8_t vsq = 0;
    uint32_t cot = 0;
    uint32_t ca = 0;
    const uint8_t* payload = nullptr;
    size_t payload_len = 0;
};

/** Parse an ASDU header with the given field sizes.  Returns false
    when the buffer is shorter than the header. */
inline bool parseAsdu(const uint8_t* asdu, size_t n,
                      uint16_t cot_size, uint16_t ca_size,
                      AsduHeader& out) {
    const size_t hlen = asduHeaderLen(cot_size, ca_size);
    if (n < hlen) return false;
    out.type_id = asdu[0];
    out.vsq = asdu[1];
    out.cot = asdu[2];
    size_t p = 3;
    if (cot_size == 2) { out.cot |= uint32_t(asdu[p]) << 8; p++; }
    out.ca = 0;
    for (uint16_t i = 0; i < ca_size; i++)
        out.ca |= uint32_t(asdu[p + i]) << (8 * i);
    p += ca_size;
    out.payload = asdu + p;
    out.payload_len = n - p;
    return true;
}

} // namespace tether::automation::iec870
