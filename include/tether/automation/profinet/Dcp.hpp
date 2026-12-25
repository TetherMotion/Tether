/* PROFINET DCP (Discovery and Configuration Protocol) wire codec.
 *
 * Frame layout (PROFINET spec / scapy pnio_dcp):
 *   header: FrameID u16 BE | Service u8 | Type u8 |
 *           XID u32 BE | ResponseDelay u16 | DCPDataLength u16
 *   block:  Option u8 | Suboption u8 | DcpBlockLength u16 BE |
 *           info/status u16 | payload..., padded to even length
 *
 * Pure codec — transport (UDP tunnel vs raw EtherType 0x8892) is the
 * caller's concern.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>

namespace tether::automation::profinet {

/* service / type / frame-id constants */
inline constexpr uint8_t DCP_SVC_GET   = 0x03;
inline constexpr uint8_t DCP_SVC_SET   = 0x04;
inline constexpr uint8_t DCP_SVC_IDENT = 0x05;
inline constexpr uint8_t DCP_TYPE_REQ  = 0x00;
inline constexpr uint8_t DCP_TYPE_OK   = 0x01;
inline constexpr uint16_t DCP_FID_GETSET     = 0xFEFD;
inline constexpr uint16_t DCP_FID_IDENT_REQ  = 0xFEFE;
inline constexpr uint16_t DCP_FID_IDENT_RESP = 0xFEFF;

inline constexpr uint16_t dcpRd16(const uint8_t* p) {
    return uint16_t((p[0] << 8) | p[1]);
}
inline constexpr void dcpWr16(uint8_t* p, uint16_t v) {
    p[0] = uint8_t(v >> 8); p[1] = uint8_t(v);
}
inline constexpr void dcpWr32(uint8_t* p, uint32_t v) {
    p[0] = uint8_t(v >> 24); p[1] = uint8_t(v >> 16);
    p[2] = uint8_t(v >> 8); p[3] = uint8_t(v);
}

/** Encode a DCP header; returns the header length (12).  dataLen is
    the total length of the block section that follows. */
inline size_t dcpHeader(uint8_t* out, uint16_t fid, uint8_t svc,
                        uint8_t type, uint32_t xid, uint16_t dataLen) {
    dcpWr16(out, fid);
    out[2] = svc;
    out[3] = type;
    dcpWr32(out + 4, xid);
    dcpWr16(out + 8, 0);            /* response delay */
    dcpWr16(out + 10, dataLen);
    return 12;
}

/** Encode one request block: option,sub,len=2+dlen,info=0,data.
    Returns bytes written (6 + dlen). */
inline size_t dcpEncodeBlock(uint8_t* out, uint8_t opt, uint8_t sub,
                             const uint8_t* data, uint32_t dlen) {
    out[0] = opt;
    out[1] = sub;
    dcpWr16(out + 2, uint16_t(2 + dlen));
    dcpWr16(out + 4, 0);            /* request info = 0 */
    if (dlen) memcpy(out + 6, data, dlen);
    return 6 + dlen;
}

/** Encode a bare selector block (get/identify): option,sub,len=0.
    Returns bytes written (4). */
inline size_t dcpEncodeSelector(uint8_t* out, uint8_t opt, uint8_t sub) {
    out[0] = opt;
    out[1] = sub;
    dcpWr16(out + 2, 0);
    return 4;
}

/** Decoded view of one DCP block (payload points into the frame). */
struct DcpBlock {
    uint8_t option = 0;
    uint8_t sub = 0;
    const uint8_t* data = nullptr;  ///< payload after the info/status word
    uint32_t len = 0;               ///< payload length (blocklen - 2)
    uint16_t info = 0;              ///< block info/status word
};

/** Walk response blocks; cb returns true to stop early.  Returns false
    on malformed block structure.  Blocks pad to even length. */
template <typename F>
bool dcpWalkBlocks(const uint8_t* p, size_t n, F&& cb) {
    size_t off = 0;
    while (off + 4 <= n) {
        DcpBlock b;
        b.option = p[off];
        b.sub = p[off + 1];
        const uint16_t blen = dcpRd16(p + off + 2);
        if (blen < 2 || off + 4 + blen > n) return false;
        b.info = dcpRd16(p + off + 4);
        b.data = p + off + 6;
        b.len = blen - 2;
        if (cb(b)) return true;
        off += 4 + blen;
        if (blen & 1) ++off;      /* blocks pad to even */
    }
    return true;
}

} // namespace tether::automation::profinet
