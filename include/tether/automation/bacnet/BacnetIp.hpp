/* BACnet/IP (ASHRAE 135) wire codec: BVLL headers, NPDU constants,
 * APDU type/service constants, and the BACnet application/context
 * tag encode/decode machinery used by read/write-property and
 * who-is/i-am traffic.  Pure codec — transport and transaction
 * driving stay with the caller.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>

namespace tether::automation::bacnet {

inline constexpr uint8_t BVLL_TYPE = 0x81;
inline constexpr uint8_t BVLL_UCAST = 0x0A;
inline constexpr uint8_t BVLL_BCAST = 0x0B;
inline constexpr uint8_t NPDU_VER = 1;
inline constexpr uint8_t NPDU_CTRL_REPLY = 0x04; /* expecting reply, prio 0 */
inline constexpr uint8_t APDU_CONF_REQ = 0x00;
inline constexpr uint8_t APDU_UNCONF_REQ = 0x10; /* type 1 << 4 */
inline constexpr uint8_t SVC_I_AM = 0;
inline constexpr uint8_t SVC_I_HAVE = 1;
inline constexpr uint8_t SVC_COV_NOTIFY = 2;
inline constexpr uint8_t SVC_SUBSCRIBE_COV = 5;
inline constexpr uint8_t SVC_WHO_IS = 8;
inline constexpr uint8_t SVC_WHO_HAS = 7;
inline constexpr uint8_t SVC_READ_PROP = 12;
inline constexpr uint8_t SVC_WRITE_PROP = 15;
inline constexpr uint32_t OBJ_INST_MAX = 4194303u; /* 0x3FFFFF */

/* app tag numbers (payload type selectors) */
inline constexpr uint32_t TAG_NULL = 0, TAG_BOOL = 1, TAG_UNSIGNED = 2,
                          TAG_INTEGER = 3, TAG_REAL = 4, TAG_DOUBLE = 5,
                          TAG_OCTET = 6, TAG_CHAR = 7, TAG_ENUM = 9,
                          TAG_OBJID = 12;

inline uint16_t rd16(const uint8_t* p) { return uint16_t(p[0]) << 8 | p[1]; }
inline uint32_t rd32(const uint8_t* p) {
    return (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
           (uint32_t(p[2]) << 8) | uint32_t(p[3]);
}

/** Forward cursor over a tag stream: each `tag()` step yields one
    TLV element (context-class flag, tag number, payload view). */
struct TagCursor {
    const uint8_t* p;
    size_t n, i;
    /* tag kinds for constructed/opening-close markers */
    enum TagKind : uint8_t { TAG_NORMAL = 0, TAG_OPEN = 1,
                             TAG_CLOSE = 2 };
    /** tag() extended: `kind` receives TAG_NORMAL for primitive
        tags, TAG_OPEN for a constructed opening marker (length 6)
        and TAG_CLOSE for the matching closing marker (length 7).
        tag() delegates with kind ignored. */
    bool tagx(bool* ctx, uint32_t* num, const uint8_t** d,
              uint32_t* len, uint8_t* kind) {
        if (i >= n) return false;
        uint8_t o = p[i++];
        *ctx = (o & 0x08) != 0;
        *num = o >> 4;
        if (*num == 0x0F) {
            if (i >= n) return false;
            *num = p[i++];
        }
        uint32_t l = o & 0x07;
        *kind = TAG_NORMAL;
        if (l == 6) { *kind = TAG_OPEN;  *d = p + i; *len = 0; return true; }
        if (l == 7) { *kind = TAG_CLOSE; *d = p + i; *len = 0; return true; }
        if (l == 5) {
            if (i >= n) return false;
            l = p[i++];
            if (l == 254) {
                if (i + 2 > n) return false;
                l = rd16(p + i);
                i += 2;
            } else if (l == 255) {
                if (i + 4 > n) return false;
                l = rd32(p + i);
                i += 4;
            }
        }
        if (i + l > n) return false;
        *d = p + i;
        *len = l;
        i += l;
        return true;
    }
    bool tag(bool* ctx, uint32_t* num, const uint8_t** d, uint32_t* len) {
        uint8_t k;
        return tagx(ctx, num, d, len, &k);
    }
    bool done() const { return i >= n; }
};

/** Encode one tag: ctx selects context (0x08) vs application (0x00)
    class; num is the tag number; d/len the payload.  Returns bytes
    written — the caller bounds the buffer. */
inline size_t putTag(uint8_t* b, bool ctx, uint32_t num, const uint8_t* d,
                     size_t len) {
    size_t n = 0;
    uint8_t o = (ctx ? 0x08 : 0x00);
    if (num < 15)
        o |= uint8_t(num << 4);
    else
        o |= 0xF0;
    /* encode length field: <5 inline, <=253 one ext byte,
       else 254 + u16 (payloads are bounded to 256) */
    uint8_t hdr[8];
    size_t hn = 0;
    if (len < 5) {
        o |= uint8_t(len);
    } else if (len <= 253) {
        o |= 5;
        hdr[hn++] = uint8_t(len);
    } else {
        o |= 5;
        hdr[hn++] = 254;
        hdr[hn++] = uint8_t(len >> 8);
        hdr[hn++] = uint8_t(len);
    }
    b[n++] = o;
    if (num >= 15) b[n++] = uint8_t(num);
    memcpy(b + n, hdr, hn);
    n += hn;
    memcpy(b + n, d, len);
    n += len;
    return n;
}

/** unsigned context param: minimal big-endian bytes */
inline size_t putCtagU32(uint8_t* b, uint32_t num, uint32_t v) {
    uint8_t t[4];
    int nb = 0;
    for (int s = 24; s >= 0; s -= 8) {
        uint8_t c = uint8_t(v >> s);
        if (nb || c || s == 0) t[nb++] = c;
    }
    return putTag(b, true, num, t, size_t(nb));
}

inline uint32_t u32FromMinBe(const uint8_t* d, uint32_t len) {
    uint32_t v = 0;
    for (uint32_t i = 0; i < len && i < 4; i++) v = (v << 8) | d[i];
    return v;
}

inline uint32_t objidBytes(uint32_t type, uint32_t inst) {
    return ((type & 0x3FF) << 22) | (inst & OBJ_INST_MAX);
}

/** Write a BVLC header (type/function/length).  Length includes the
    4-byte header itself. */
inline void putBvlc(uint8_t* b, uint8_t function, uint16_t totalLen) {
    b[0] = BVLL_TYPE;
    b[1] = function;
    b[2] = uint8_t(totalLen >> 8);
    b[3] = uint8_t(totalLen);
}

} // namespace tether::automation::bacnet
