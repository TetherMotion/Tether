/* Siemens S7comm (RFC1006) wire codec: TPKT framing, COTP
 * connection/data transport, and the S7 job/response PDU layer
 * including ANY-address spec items and read/write data sections.
 * Pure codec — transport and session driving are the caller's concern.
 * All multi-byte fields big-endian on the wire.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>

namespace tether::automation::s7 {

inline void put16(uint8_t* p, uint16_t v) { p[0] = uint8_t(v >> 8); p[1] = uint8_t(v); }
inline void put24(uint8_t* p, uint32_t v) { p[0] = uint8_t(v >> 16); p[1] = uint8_t(v >> 8); p[2] = uint8_t(v); }
inline uint16_t get16(const uint8_t* p) { return uint16_t(p[0]) << 8 | p[1]; }

/* S7comm function codes */
inline constexpr uint8_t S7_FUNC_READ  = 0x04;
inline constexpr uint8_t S7_FUNC_WRITE = 0x05;

/** Wrap payload in TPKT: `03 00 <len16>`.  Returns total length, 0 on overflow. */
inline size_t tpktWrap(uint8_t* out, size_t cap, const uint8_t* payload, size_t n) {
    if (n + 4 > cap) return 0;
    out[0] = 0x03; out[1] = 0x00;
    put16(out + 2, uint16_t(n + 4));
    memcpy(out + 4, payload, n);
    return n + 4;
}

/** Validate a TPKT header at the start of a buffer holding `avail`
    bytes; returns the total frame length, 0 = incomplete/invalid. */
inline size_t tpktFrameLen(const uint8_t* buf, size_t avail) {
    if (avail < 4 || buf[0] != 0x03) return 0;
    const size_t total = size_t(get16(buf + 2));
    if (total < 7) return 0;
    return total;
}

/** COTP Connection Request for S7 rack/slot.
    called TSAP = 0x0100 | (rack<<5) | slot  (snap7 convention).
    Returns length written, 0 on overflow. */
inline size_t cotpCr(uint8_t* out, size_t cap, uint16_t rack, uint16_t slot) {
    if (cap < 23) return 0;
    const uint16_t tsa = uint16_t(0x0100 | ((rack & 0x0F) << 5) | (slot & 0x1F));
    static const uint8_t pre[] = {
        0x06, 0xE0, 0x00, 0x00, 0x00, 0x01, 0x00,
        0xC1, 0x02, 0x01, 0x00,             /* calling TSAP 0x0100 */
        0xC2, 0x02, 0x00, 0x00,             /* called TSAP          */
        0xC0, 0x01, 0x0A};                  /* PDU size 2^10=1024   */
    memcpy(out, pre, sizeof(pre));
    out[13] = uint8_t(tsa >> 8);
    out[14] = uint8_t(tsa);
    return sizeof(pre);
}

/** COTP Data Transfer: `02 F0 80` + payload.  Returns length, 0 on overflow. */
inline size_t cotpDt(uint8_t* out, size_t cap, const uint8_t* payload, size_t n) {
    if (n + 3 > cap) return 0;
    out[0] = 0x02; out[1] = 0xF0; out[2] = 0x80;
    memcpy(out + 3, payload, n);
    return n + 3;
}

/** True when the COTP payload is a Data Transfer unit; payload view
    advanced past the 3-byte DT header. */
inline bool cotpIsDt(const uint8_t* f, size_t n) {
    return n >= 3 && f[0] == 0x02 && f[1] == 0xF0 && f[2] == 0x80;
}

/** True when the COTP payload is a Connection Confirm. */
inline bool cotpIsCc(const uint8_t* f, size_t n) {
    return n >= 2 && f[1] == 0xD0;
}

/** S7 Job PDU: 10-byte header `32 01 0000 ref plen dlen` +
    param + optional data section.  Returns length, 0 on overflow. */
inline size_t s7Job(uint8_t* out, size_t cap, uint16_t ref,
                    const uint8_t* param, size_t plen,
                    const uint8_t* data, size_t dlen) {
    if (plen + dlen + 10 > cap) return 0;
    out[0] = 0x32; out[1] = 0x01;
    out[2] = 0; out[3] = 0;
    put16(out + 4, ref);
    put16(out + 6, uint16_t(plen));
    put16(out + 8, uint16_t(dlen));
    memcpy(out + 10, param, plen);
    if (dlen) memcpy(out + 10 + plen, data, dlen);
    return 10 + plen + dlen;
}

/** Parsed S7 response header (Ack `32 02` / AckData `32 03`). */
struct S7Response {
    uint16_t ref = 0;
    uint16_t plen = 0;
    uint16_t dlen = 0;
    uint32_t errw = 0;       ///< error class+code word (AckData PDUs)
    const uint8_t* param = nullptr;  ///< view into the PDU
    const uint8_t* data = nullptr;
    size_t hlen = 0;         ///< header length consumed (10 or 12)
};

/** Parse an S7 response PDU header.  Returns false when the PDU is not
    a well-formed Ack/AckData response. */
inline bool s7ParseResponse(const uint8_t* pdu, size_t pn, S7Response& out) {
    if (pn < 10 || pdu[0] != 0x32) return false;
    const bool resp12 = pdu[1] == 0x02 || pdu[1] == 0x03;
    if (!resp12) return false;
    const size_t hlen = 12;
    if (pn < hlen) return false;
    out.ref = get16(pdu + 4);
    out.plen = get16(pdu + 6);
    out.dlen = get16(pdu + 8);
    out.errw = uint32_t(pdu[10]) << 8 | pdu[11];
    out.param = pdu + hlen;
    out.data = pdu + hlen + out.plen;
    out.hlen = hlen;
    return true;
}

/** S7-ANY address spec item: `12 0A 10 ts count16 db16 area addr3`
    (12 bytes).  bit access: ts=0x01 count=1 addr=byte*8+bit;
    byte access: ts=0x02 count=len addr=byte*8. */
struct S7AnyAddr {
    uint32_t byte_off = 0;
    uint32_t bit_off = 0xFFFFFFFFu;  ///< 0xFFFFFFFF = byte access
    uint32_t len = 0;
    uint32_t db = 0;
    uint32_t area = 0;
};

inline size_t s7AddrItem(uint8_t* out, const S7AnyAddr& a) {
    const bool bit = a.bit_off != 0xFFFFFFFFu;
    const uint8_t ts = bit ? 0x01 : 0x02;
    const uint16_t count = bit ? 1 : uint16_t(a.len);
    const uint32_t addr = a.byte_off * 8 + (bit ? a.bit_off : 0);
    out[0] = 0x12; out[1] = 0x0A; out[2] = 0x10;
    out[3] = ts;
    put16(out + 4, count);
    put16(out + 6, uint16_t(a.db));
    out[8] = uint8_t(a.area);
    put24(out + 9, addr & 0xFFFFFFu);
    return 12;
}

/** Build the parameter section of a single-item read/write job. */
inline size_t s7IoParam(uint8_t* out, bool is_write, const S7AnyAddr& a) {
    out[0] = is_write ? S7_FUNC_WRITE : S7_FUNC_READ;
    out[1] = 0x01;                  /* one item */
    return 2 + s7AddrItem(out + 2, a);
}

/** Build the data section of a write job: `00 ts len16 payload`.
    Bit access uses ts 0x03 with a bit count; byte access ts 0x04
    with count in bits.  Returns length, 0 when data is too large. */
inline size_t s7WriteDataSection(uint8_t* out, bool bit, const uint8_t* data,
                                 uint32_t dlen, uint32_t maxData) {
    if (dlen > maxData) return 0;
    const uint8_t ts = bit ? 0x03 : 0x04;
    const uint16_t dsize = bit ? uint16_t(dlen) : uint16_t(dlen * 8);
    out[0] = 0x00;
    out[1] = ts;
    put16(out + 2, dsize);
    memcpy(out + 4, data, dlen);
    return 4 + dlen;
}

/** Data-section item length decode: length is in bits for 0x04
    (byte/word/dword) and 0x05 (int/dint), in bytes otherwise
    (0x03 bit, 0x07 real, 0x09 octet string). */
inline size_t s7ItemBytes(uint8_t ts, uint16_t lenField) {
    if (ts == 0x04 || ts == 0x05) return (lenField + 7) / 8;
    return lenField;
}

} // namespace tether::automation::s7
