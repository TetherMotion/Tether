/* AES70 (OCA) Open Control Protocol wire codec: the OCP1 frame
 * format — sync "OCP1" + version + dataLen + pduType + nrPdus —
 * and the OcaMessageHeader PDU layer (pduSize + headerLen + msgType
 * + handle + targetONo + methodID + parameters).  Encode and decode.
 * Pure codec; transport stays with the caller.  All multi-byte
 * fields big-endian on the wire.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>
#include <vector>

namespace tether::automation::aes70 {

inline constexpr uint8_t PDU_CMD   = 0;
inline constexpr uint8_t PDU_KA    = 1;
inline constexpr uint8_t PDU_NOTIF = 2;
inline constexpr uint8_t PDU_RESP  = 3;

inline constexpr size_t OCP1_HDR_LEN = 9;  /* sync(3)+ver(1)+dlen(2)+ptype(1)+npdus(2) */
inline constexpr size_t OCA_MSG_HDR_LEN = 9; /* hdrLen(1)+msgType(1)+handle(4)+targetONo(4)... see layout */

inline void be16(uint8_t* p, uint16_t v) { p[0] = uint8_t(v >> 8); p[1] = uint8_t(v); }
inline void be32(uint8_t* p, uint32_t v) {
    p[0] = uint8_t(v >> 24); p[1] = uint8_t(v >> 16);
    p[2] = uint8_t(v >> 8);  p[3] = uint8_t(v);
}
inline uint16_t rd16be(const uint8_t* p) { return uint16_t(p[0] << 8 | p[1]); }
inline uint32_t rd32be(const uint8_t* p) {
    return uint32_t(p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]);
}

/** Build a command frame: one PDU with msgType OcaCmdReq carrying
    targetONo/methodID/params. */
inline std::vector<uint8_t> buildCmdFrame(uint32_t handle,
                                          uint32_t target_ono,
                                          uint32_t method_id,
                                          const uint8_t* params,
                                          uint32_t plen) {
    std::vector<uint8_t> f;
    /* pdu: 2(pduSize) + 9(hdr) + plen */
    const uint16_t pduSize = uint16_t(2 + 9 + plen);
    const uint16_t dlen = pduSize;
    f.insert(f.end(), {'O','C','P'});
    f.push_back(1);
    uint8_t b2[2]; be16(b2, dlen); f.insert(f.end(), b2, b2 + 2);
    f.push_back(PDU_CMD);
    uint8_t n2[2]; be16(n2, 1);    f.insert(f.end(), n2, n2 + 2);
    /* OcaMessageHeader */
    uint8_t sz[2]; be16(sz, pduSize); f.insert(f.end(), sz, sz + 2);
    f.push_back(9);                  /* headerLen */
    f.push_back(0);                  /* msgType = OcaCmdReq */
    uint8_t h4[4]; be32(h4, handle);     f.insert(f.end(), h4, h4 + 4);
    uint8_t t4[4]; be32(t4, target_ono); f.insert(f.end(), t4, t4 + 4);
    uint8_t m2[2]; be16(m2, uint16_t(method_id)); f.insert(f.end(), m2, m2 + 2);
    f.insert(f.end(), params, params + plen);
    return f;
}

/** OCP1 keepalive frame: sync+ver+dlen(0)+ptype(ka)+npdus(0). */
inline std::vector<uint8_t> buildKeepaliveFrame() {
    return {'O','C','P',1,0,0,PDU_KA,0,0};
}

/** Parsed OCP1 frame header. */
struct Ocp1Header {
    uint16_t dataLen = 0;
    uint8_t pduType = 0;
    uint16_t nrPdus = 0;
};

/** Validate an OCP1 9-byte sync header. */
inline bool parseOcp1Header(const uint8_t* hdr, Ocp1Header& out) {
    if (hdr[0] != 'O' || hdr[1] != 'C' || hdr[2] != 'P' || hdr[3] != 1)
        return false;
    out.dataLen = rd16be(hdr + 4);
    out.pduType = hdr[6];
    out.nrPdus = rd16be(hdr + 7);
    return true;
}

/** Parsed OCA message PDU: pduSize(2) + hdrLen(1) + msgType(1) +
    handle(4) + targetONo(4) + methodID(2) [+ status(1) in responses]
    + params. */
struct OcaMessage {
    uint8_t msgType = 0;
    uint32_t handle = 0;
    uint8_t status = 0;        ///< last byte of the header (responses)
    const uint8_t* params = nullptr;
    size_t paramsLen = 0;
};

/** Parse a message PDU view of `dlen` bytes.  Returns false when the
    PDU is shorter than the minimum header. */
inline bool parseOcaMessage(const uint8_t* pdu, size_t dlen,
                            OcaMessage& out) {
    if (dlen < 14) return false;
    const uint16_t hdrLen = pdu[2];
    if (hdrLen > dlen) return false;
    out.msgType = pdu[3];
    out.handle = rd32be(pdu + 4);
    out.status = pdu[hdrLen - 1];   /* last byte of header = status */
    out.params = pdu + hdrLen;
    out.paramsLen = dlen > hdrLen ? dlen - hdrLen : 0;
    return true;
}

} // namespace tether::automation::aes70
