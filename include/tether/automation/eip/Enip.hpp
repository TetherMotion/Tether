/* EtherNet/IP encapsulation + CIP wire codec: the 24-byte
 * encapsulation header, CIP path segment encoding (class/instance/
 * attribute, 8-bit vs 16-bit forms), and the SendRRData CPF body
 * for unconnected get/set-attribute messaging.
 * Pure codec — transport and session driving stay with the caller.
 * All multi-byte fields little-endian on the wire.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>

namespace tether::automation::eip {

inline constexpr uint16_t CMD_LIST_IDENTITY   = 0x63;
inline constexpr uint16_t CMD_REGISTER_SESS   = 0x65;
inline constexpr uint16_t CMD_UNREGISTER_SESS = 0x66;
inline constexpr uint16_t CMD_SEND_RR_DATA    = 0x6F;

inline constexpr uint16_t ITEM_NULL_ADDR   = 0x0000;
inline constexpr uint16_t ITEM_UNCONNECTED = 0x00B2;

inline constexpr uint8_t SVC_GET_ATTR = 0x0E;
inline constexpr uint8_t SVC_SET_ATTR = 0x10;

inline constexpr size_t ENCAP_HDR_LEN = 24;

inline void put16le(uint8_t* p, uint16_t v) { p[0] = uint8_t(v); p[1] = uint8_t(v >> 8); }
inline void put32le(uint8_t* p, uint32_t v) { put16le(p, uint16_t(v)); put16le(p + 2, uint16_t(v >> 16)); }
inline uint16_t rd16le(const uint8_t* p) { return uint16_t(p[0] | (p[1] << 8)); }
inline uint32_t rd32le(const uint8_t* p) {
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

/** Encapsulation header fields. */
struct EncapHeader {
    uint16_t cmd = 0;
    uint16_t len = 0;
    uint32_t session = 0;
    uint32_t status = 0;
};

/** Write a 24-byte encapsulation header (context/options zeroed). */
inline void encapHeader(uint8_t* out, uint16_t cmd, uint16_t bodyLen,
                        uint32_t session) {
    put16le(out, cmd);
    put16le(out + 2, bodyLen);
    put32le(out + 4, session);
    put32le(out + 8, 0);          /* status: 0 in requests */
    memset(out + 12, 0, 8);       /* senderContext */
    put32le(out + 20, 0);         /* options */
}

inline bool parseEncapHeader(const uint8_t* hdr, EncapHeader& out) {
    out.cmd = rd16le(hdr);
    out.len = rd16le(hdr + 2);
    out.session = rd32le(hdr + 4);
    out.status = rd32le(hdr + 8);
    return true;
}

/** CIP path segment for class/instance/attribute — 8-bit (<256) or
    16-bit form.  tag: 0x20 class, 0x24 instance, 0x30 attribute.
    Returns bytes written (2 or 4), 0 on insufficient capacity. */
inline size_t cipSegment(uint8_t* out, size_t cap, uint8_t tag, uint16_t v) {
    if (v < 256) {
        if (cap < 2) return 0;
        out[0] = tag;
        out[1] = uint8_t(v);
        return 2;
    }
    if (cap < 4) return 0;
    out[0] = uint8_t(tag | 0x01);
    out[1] = 0;
    put16le(out + 2, v);
    return 4;
}

inline constexpr uint8_t SEG_CLASS = 0x20;
inline constexpr uint8_t SEG_INSTANCE = 0x24;
inline constexpr uint8_t SEG_ATTRIBUTE = 0x30;

/** Build a CIP request payload: service, path-word count, path,
    optional data.  Returns length, 0 on overflow. */
inline size_t cipRequest(uint8_t* out, size_t cap, uint8_t service,
                         uint16_t cls, uint16_t inst, uint16_t attr,
                         const uint8_t* data, size_t dlen) {
    uint8_t path[12];
    size_t pn = 0;
    pn += cipSegment(path + pn, sizeof path - pn, SEG_CLASS, cls);
    pn += cipSegment(path + pn, sizeof path - pn, SEG_INSTANCE, inst);
    pn += cipSegment(path + pn, sizeof path - pn, SEG_ATTRIBUTE, attr);
    if (2 + pn + dlen > cap) return 0;
    out[0] = service;
    out[1] = uint8_t(pn / 2);
    memcpy(out + 2, path, pn);
    if (dlen) memcpy(out + 2 + pn, data, dlen);
    return 2 + pn + dlen;
}

/** Build a SendRRData CPF body wrapping a CIP payload.
    Returns length, 0 on overflow. */
inline size_t sendRrDataBody(uint8_t* out, size_t cap,
                             const uint8_t* cip, size_t cipLen,
                             uint16_t timeoutTicks = 10) {
    const size_t need = 4 + 2 + 2 + 4 + 4 + cipLen;
    if (need > cap) return 0;
    size_t p = 0;
    put32le(out + p, 0); p += 4;              /* interfaceHandle */
    put16le(out + p, timeoutTicks); p += 2;
    put16le(out + p, 2); p += 2;              /* itemCount */
    put16le(out + p, ITEM_NULL_ADDR); p += 2;
    put16le(out + p, 0); p += 2;
    put16le(out + p, ITEM_UNCONNECTED); p += 2;
    put16le(out + p, uint16_t(cipLen)); p += 2;
    memcpy(out + p, cip, cipLen);
    return p + cipLen;
}

/** Walk a SendRRData response body to the CIP reply payload of the
    second (unconnected-data) item.  Returns false on malformed input.
    On success `cip`/`cipLen` view into the response. */
inline bool parseRrDataResponse(const uint8_t* resp, size_t n,
                                const uint8_t** cip, size_t* cipLen) {
    if (n < 8) return false;
    size_t off = 8;   /* interfaceHandle u32 + timeout u16 + count u16 */
    if (off + 4 > n) return false;
    const uint16_t l1 = rd16le(resp + off + 2);
    off += 4 + l1;
    if (off + 4 > n) return false;
    const uint16_t l2 = rd16le(resp + off + 2);
    off += 4;
    if (off + l2 > n || l2 < 4) return false;
    *cip = resp + off;
    *cipLen = l2;
    return true;
}

/** CIP reply layout: service echo, reserved, general status,
    extended-status size (in words) + optional ext status, then data. */
struct CipReply {
    uint8_t service = 0;
    uint8_t generalStatus = 0;
    const uint8_t* data = nullptr;
    size_t dataLen = 0;
};

inline bool parseCipReply(const uint8_t* cip, size_t n, CipReply& out) {
    if (n < 4) return false;
    out.service = cip[0];
    out.generalStatus = cip[2];
    const uint8_t asz = cip[3];
    if (4 + size_t(asz) * 2 > n) return false;
    out.data = cip + 4 + size_t(asz) * 2;
    out.dataLen = n - 4 - size_t(asz) * 2;
    return true;
}

} // namespace tether::automation::eip
