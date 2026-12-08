/* Siemens S5 RK512/3964 wire codec: 3964 frame wrapping with BCC
 * validation and the RK512 FETCH/SEND command telegram codec.
 * Pure codec — transport/session driving is the caller's concern.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>

namespace tether::automation::s5 {

inline constexpr uint8_t RK_STX = 0x02;
inline constexpr uint8_t RK_ETX = 0x03;
inline constexpr uint8_t RK_TYPE_FETCH = 'E';   /* 0x45 */
inline constexpr uint8_t RK_TYPE_SEND  = 'A';   /* 0x41 */
inline constexpr uint8_t RK_AREA_DB    = 'D';   /* 0x44 */
inline constexpr uint8_t RK_FLAG_NONE  = 0xFF;

/** Wrap an RK512 message in a 3964 frame: STX <msg> BCC ETX,
    BCC = XOR of msg bytes plus the ETX byte.  Returns total length,
    0 on overflow. */
inline size_t wrap3964(uint8_t* out, size_t cap, const uint8_t* msg,
                       size_t n) {
    if (n + 4 > cap) return 0;
    out[0] = RK_STX;
    memcpy(out + 1, msg, n);
    uint8_t bcc = RK_ETX;
    for (size_t i = 0; i < n; ++i) bcc ^= msg[i];
    out[1 + n] = bcc;
    out[2 + n] = RK_ETX;
    return n + 3;
}

/** Try to extract one complete 3964 frame's RK512 payload from a
    stream buffer.  Payload bytes may contain 0x03, so each ETX
    candidate is verified by its preceding BCC.  Returns the payload
    length and the consumed stream bytes in `consumed`; 0 = need more
    bytes, -1 = malformed/overflow. */
inline int parse3964(const uint8_t* rx, size_t rxLen, size_t cap,
                     size_t* frameLen) {
    if (rxLen < 1 || rx[0] != RK_STX) return -1;
    for (size_t i = 2; i < rxLen; ++i) {
        if (rx[i] != RK_ETX) continue;
        if (i < 3) return -1;   /* empty payload is not a valid telegram */
        uint8_t want = RK_ETX;
        for (size_t j = 1; j < i - 1; ++j) want ^= rx[j];
        if (rx[i - 1] != want) continue;   /* false ETX */
        const size_t payloadLen = i - 2;   /* bytes between STX and BCC */
        if (payloadLen > cap) return -1;
        *frameLen = i + 1;
        return int(payloadLen);
    }
    return 0;
}

/** RK512 address fields after wire-range validation. */
struct Rk512Addr {
    uint32_t byte_off = 0;   ///< must be even, within the 255-word window
    uint32_t len = 0;        ///< bytes; maps to ceil(len/2) words
    uint32_t db = 0;
};

/** RK512 FETCH/SEND command telegram (10-byte header + optional
    SEND payload).  Returns length, 0 on overflow. */
inline size_t buildRk512(uint8_t* out, size_t cap, bool is_write,
                         const Rk512Addr& a, const uint8_t* data,
                         uint32_t dlen) {
    const uint32_t woff = a.byte_off / 2;
    const uint32_t nwords = (a.len + 1) / 2;
    const size_t payload = is_write ? size_t(nwords * 2) : 0;
    if (10 + payload > cap) return 0;
    out[0] = 0x00; out[1] = 0x00;             /* telegram id     */
    out[2] = is_write ? RK_TYPE_SEND : RK_TYPE_FETCH;
    out[3] = RK_AREA_DB;
    out[4] = uint8_t(a.db);
    out[5] = uint8_t(woff);
    out[6] = uint8_t(nwords >> 8);
    out[7] = uint8_t(nwords);
    out[8] = RK_FLAG_NONE;
    out[9] = RK_FLAG_NONE;
    if (is_write) {
        /* payload = nwords*2 bytes; copy dlen, zero-pad the rest
           (an odd byte tail occupies the high byte of its word) */
        memset(out + 10, 0, payload);
        memcpy(out + 10, data, dlen);
    }
    return 10 + payload;
}

/** Parsed RK512 response header: id[2] type status. */
struct Rk512Response {
    uint8_t type = 0;
    uint8_t status = 0;
    const uint8_t* data = nullptr;  ///< payload after the 4-byte header
};

inline bool parseRk512Response(const uint8_t* f, size_t n,
                               Rk512Response& out) {
    if (n < 4) return false;
    out.type = f[2];
    out.status = f[3];
    out.data = f + 4;
    return true;
}

} // namespace tether::automation::s5
