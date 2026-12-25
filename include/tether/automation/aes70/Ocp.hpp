/* AES70 (OCA) Open Control Protocol wire codec: the real OCP.1
 * frame format — sync 0x3B + protocolVersion(u16) + pduSize(u32) +
 * pduType(u8) + messageCount(u16) — and the OCA message layer
 * (command / response / notification PDUs with u32 message sizes,
 * u32 handles, and 4-byte method/event/property IDs made of a u16
 * definition level + u16 index).  Encode and decode.  Pure codec;
 * transport stays with the caller.  All multi-byte fields
 * big-endian on the wire.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>
#include <vector>

namespace tether::automation::aes70 {

/* OCP.1 PDU types (frame header pduType field). */
inline constexpr uint8_t PDU_CMD   = 0; /* OcaCmd — no response     */
inline constexpr uint8_t PDU_CMDRRQ = 1; /* OcaCmd — response req.   */
inline constexpr uint8_t PDU_NTF   = 2; /* OcaNotification          */
inline constexpr uint8_t PDU_RSP   = 3; /* OcaResponse              */
inline constexpr uint8_t PDU_KA    = 4; /* KeepAlive                */

inline constexpr uint8_t  OCP1_SYNC        = 0x3B;
inline constexpr uint16_t OCP1_PROTO_VER   = 1;
inline constexpr size_t   OCP1_HDR_LEN     = 10; /* sync+ver+pduSize+type+count */
inline constexpr size_t   OCA_MSG_MIN_LEN  = 16; /* size+handle+ono+level+index+count */

inline void be16(uint8_t* p, uint16_t v) { p[0] = uint8_t(v >> 8); p[1] = uint8_t(v); }
inline void be32(uint8_t* p, uint32_t v) {
    p[0] = uint8_t(v >> 24); p[1] = uint8_t(v >> 16);
    p[2] = uint8_t(v >> 8);  p[3] = uint8_t(v);
}
inline void be64(uint8_t* p, uint64_t v) {
    for (int i = 0; i < 8; ++i) p[i] = uint8_t(v >> (56 - 8 * i));
}
inline uint16_t rd16be(const uint8_t* p) { return uint16_t(p[0] << 8 | p[1]); }
inline uint32_t rd32be(const uint8_t* p) {
    return uint32_t(p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]);
}
inline uint64_t rd64be(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v = (v << 8) | p[i];
    return v;
}

/** Pack an OCA method/event/property ID (defLevel u16 + index u16)
    into the u32 form used on the PLC side: level in bits 31..16. */
inline uint32_t packId(uint16_t level, uint16_t index) {
    return (uint32_t(level) << 16) | index;
}
inline uint16_t idLevel(uint32_t id) { return uint16_t(id >> 16); }
inline uint16_t idIndex(uint32_t id) { return uint16_t(id); }

/** Append a parameter section to `out`: count byte + raw bytes.
    `params` must already be the concatenated parameter encodings;
    `count` is the number of parameters they encode. */
inline void appendParamSection(std::vector<uint8_t>& out, uint8_t count,
                               const uint8_t* params, size_t plen) {
    out.push_back(count);
    out.insert(out.end(), params, params + plen);
}

inline void appendU8(std::vector<uint8_t>& out, uint8_t v) { out.push_back(v); }
inline void appendU16(std::vector<uint8_t>& out, uint16_t v) {
    uint8_t b[2]; be16(b, v); out.insert(out.end(), b, b + 2);
}
inline void appendU32(std::vector<uint8_t>& out, uint32_t v) {
    uint8_t b[4]; be32(b, v); out.insert(out.end(), b, b + 4);
}
inline void appendI32(std::vector<uint8_t>& out, int32_t v) {
    appendU32(out, uint32_t(v));
}
inline void appendU64(std::vector<uint8_t>& out, uint64_t v) {
    uint8_t b[8]; be64(b, v); out.insert(out.end(), b, b + 8);
}
inline void appendF32(std::vector<uint8_t>& out, float v) {
    uint32_t u; std::memcpy(&u, &v, 4); appendU32(out, u);
}
inline void appendF64(std::vector<uint8_t>& out, double v) {
    uint64_t u; std::memcpy(&u, &v, 8); appendU64(out, u);
}
inline void appendBool(std::vector<uint8_t>& out, bool v) {
    out.push_back(v ? 1 : 0);
}
/** OcaString: u16 length in characters + UTF-8 bytes (ASCII-safe:
    length == byte count for 7-bit text). */
inline void appendString(std::vector<uint8_t>& out, const char* s,
                         size_t len) {
    appendU16(out, uint16_t(len));
    out.insert(out.end(), s, s + len);
}
/** OcaBlob: u16 length + bytes. */
inline void appendBlob(std::vector<uint8_t>& out, const uint8_t* d,
                       size_t len) {
    appendU16(out, uint16_t(len));
    out.insert(out.end(), d, d + len);
}
/** OcaMethod / OcaEvent: target ONo u32 + level u16 + index u16. */
inline void appendMethod(std::vector<uint8_t>& out, uint32_t ono,
                         uint32_t packed_id) {
    appendU32(out, ono);
    appendU16(out, idLevel(packed_id));
    appendU16(out, idIndex(packed_id));
}

/** Build a command message body (without frame header):
    msgSize u32 | handle u32 | targetONo u32 | level u16 | index u16 |
    paramCount u8 | params.  `paramSection` includes its own count
    byte as produced by appendParamSection (or a raw u8 count +
    bytes). */
inline std::vector<uint8_t> buildCommandMsg(uint32_t handle,
                                            uint32_t target_ono,
                                            uint32_t method_id,
                                            const uint8_t* param_section,
                                            size_t plen) {
    std::vector<uint8_t> m;
    const uint32_t msgSize = uint32_t(4 + 4 + 4 + 2 + 2 + plen);
    uint8_t b[4]; be32(b, msgSize); m.insert(m.end(), b, b + 4);
    be32(b, handle);          m.insert(m.end(), b, b + 4);
    be32(b, target_ono);      m.insert(m.end(), b, b + 4);
    uint8_t s[2]; be16(s, idLevel(method_id)); m.insert(m.end(), s, s + 2);
    be16(s, idIndex(method_id));               m.insert(m.end(), s, s + 2);
    m.insert(m.end(), param_section, param_section + plen);
    return m;
}

/** Wrap message bodies in an OCP.1 frame. */
inline std::vector<uint8_t> buildFrame(uint8_t pdu_type,
                                       const std::vector<uint8_t>& msgs) {
    std::vector<uint8_t> f;
    f.reserve(OCP1_HDR_LEN + msgs.size());
    f.push_back(OCP1_SYNC);
    uint8_t b[4];
    be16(b, OCP1_PROTO_VER); f.insert(f.end(), b, b + 2);
    be32(b, uint32_t(msgs.size())); f.insert(f.end(), b, b + 4);
    f.push_back(pdu_type);
    be16(b, msgs.empty() ? 0 : 1); f.insert(f.end(), b, b + 2);
    f.insert(f.end(), msgs.begin(), msgs.end());
    return f;
}

/** Command frame requesting a response (pduType OcaCmdRRQ). */
inline std::vector<uint8_t> buildCmdFrame(uint32_t handle,
                                          uint32_t target_ono,
                                          uint32_t method_id,
                                          const uint8_t* param_section,
                                          size_t plen) {
    return buildFrame(PDU_CMDRRQ,
                      buildCommandMsg(handle, target_ono, method_id,
                                      param_section, plen));
}

/** KeepAlive frame: pduType 4 + u32 heartbeat payload, no messages. */
inline std::vector<uint8_t> buildKeepaliveFrame(uint32_t heartbeat = 1) {
    std::vector<uint8_t> f;
    f.reserve(OCP1_HDR_LEN + 4);
    f.push_back(OCP1_SYNC);
    uint8_t b[4];
    be16(b, OCP1_PROTO_VER); f.insert(f.end(), b, b + 2);
    be32(b, 4);              f.insert(f.end(), b, b + 4);
    f.push_back(PDU_KA);
    be16(b, 0);              f.insert(f.end(), b, b + 2);
    be32(b, heartbeat);      f.insert(f.end(), b, b + 4);
    return f;
}

/** Parsed OCP.1 frame header. */
struct Ocp1Header {
    uint32_t pduSize = 0;   /* message bytes following the 10B header */
    uint8_t  pduType = 0;
    uint16_t msgCount = 0;
};

/** Validate the 10-byte OCP.1 sync header at `hdr`. */
inline bool parseOcp1Header(const uint8_t* hdr, Ocp1Header& out) {
    if (hdr[0] != OCP1_SYNC) return false;
    if (rd16be(hdr + 1) != OCP1_PROTO_VER) return false;
    out.pduSize = rd32be(hdr + 3);
    out.pduType = hdr[7];
    out.msgCount = rd16be(hdr + 8);
    return true;
}

/** Parsed OCA message.  `params`/`ctx` point into the caller's
    buffer; `msgSize` is the on-wire message size (incl. the u32
    size field). */
struct OcaMessage {
    uint32_t msgSize = 0;
    uint32_t handle = 0;      /* command/response correlation */
    uint8_t  status = 0;      /* response only */
    uint32_t ono = 0;         /* command target / notif subscriber */
    uint16_t level = 0;       /* method level  (command)      */
    uint16_t index = 0;       /* method index  (command)      */
    uint32_t event_ono = 0;   /* notification emitter         */
    uint16_t event_level = 0;
    uint16_t event_index = 0;
    const uint8_t* ctx = nullptr;   size_t ctxLen = 0;  /* notif1 */
    const uint8_t* params = nullptr; size_t paramsLen = 0;
    uint8_t  paramCount = 0;
};

/** Parse one message of `kind` (frame pduType) from `msg` of `len`
    bytes.  Returns false on truncation/size mismatch. */
inline bool parseOcaMessage(uint8_t kind, const uint8_t* msg,
                            size_t len, OcaMessage& out) {
    if (len < 4) return false;
    const uint32_t msize = rd32be(msg);
    if (msize < 4 || msize > len) return false;
    out.msgSize = msize;
    const uint8_t* p = msg + 4;
    const uint8_t* end = msg + msize;
    if (kind == PDU_CMD || kind == PDU_CMDRRQ) {
        if (msize < 4 + 4 + 4 + 2 + 2 + 1) return false;
        out.handle = rd32be(p); p += 4;
        out.ono = rd32be(p);   p += 4;
        out.level = rd16be(p); p += 2;
        out.index = rd16be(p); p += 2;
        out.paramCount = *p++;
        out.params = p; out.paramsLen = size_t(end - p);
        return true;
    }
    if (kind == PDU_RSP) {
        if (msize < 4 + 4 + 1 + 1) return false;
        out.handle = rd32be(p); p += 4;
        out.status = *p++;
        out.paramCount = *p++;
        out.params = p; out.paramsLen = size_t(end - p);
        return true;
    }
    if (kind == PDU_NTF) {
        /* Notification1: subscriber method(8) + count(1)=2 +
           context blob(u16+data) + event(8) + paramCount(1)+params */
        if (msize < 4 + 8 + 1 + 2 + 8 + 1) return false;
        out.ono = rd32be(p); p += 4;
        out.level = rd16be(p); p += 2;
        out.index = rd16be(p); p += 2;
        if (*p++ != 2) return false;
        const uint16_t clen = rd16be(p); p += 2;
        if (size_t(end - p) < clen + 8 + 1) return false;
        out.ctx = p; out.ctxLen = clen; p += clen;
        out.event_ono = rd32be(p); p += 4;
        out.event_level = rd16be(p); p += 2;
        out.event_index = rd16be(p); p += 2;
        out.paramCount = *p++;
        out.params = p; out.paramsLen = size_t(end - p);
        return true;
    }
    return false;
}

} // namespace tether::automation::aes70
