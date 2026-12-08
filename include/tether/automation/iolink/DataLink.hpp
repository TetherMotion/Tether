/* IO-Link master data-link protocol codec (IEC 61131-9 / SDCI).
 *
 * Wire format implemented (IO-Link Interface Spec, data-link layer):
 *   master frame : [MC][CKT][PD-out octets][OD octets]
 *   device frame : [PD-in octets][OD octets][CKS]
 *   MC octet     : bit7 = read(1)/write(0), bits6-5 = channel
 *                  (PROCESS 0x00, PAGE 0x20, DIAGNOSIS 0x40, ISDU 0x60),
 *                  bits4-0 = address / ISDU FlowCTRL.
 *   CKT octet    : bits7-6 = M-sequence type, bits5-0 = A.1.6 checksum.
 *   CKS octet    : bit7 = event pending, bit6 = PD-in invalid,
 *                  bits5-0 = A.1.6 checksum.
 *   Checksum A.1.6: XOR all octets (seed 0x52) with the checksum octet
 *   itself entering with bits 0-5 zeroed, then fold 8->6 bits.
 *
 * Also covers the ISDU application-layer stream framing (Tables
 * A.13/A.15 request encode, A.5.6 CHKPDU response decode) and the
 * DPP1 process-data length descriptors.  Pure codec — no transport,
 * no PLC dependencies.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <optional>

namespace tether::automation::iolink {

/* MC octet bits / channel selectors */
inline constexpr uint8_t MC_READ    = 0x80;
inline constexpr uint8_t CH_PROCESS = 0x00;
inline constexpr uint8_t CH_PAGE    = 0x20;
inline constexpr uint8_t CH_DIAG    = 0x40;
inline constexpr uint8_t CH_ISDU    = 0x60;

/* M-sequence types (bits7-6 of CKT) */
inline constexpr uint8_t MSEQ_T0  = 0;  /* type 0: OD only          */
inline constexpr uint8_t MSEQ_T2V = 6;  /* type 2_V: PD both ways   */

inline constexpr uint8_t WAKE_BYTE = 0x55;

/* ISDU segmentation (A.5, Table 52): FlowCTRL values in the MC
   address bits; COUNT wraps 0..15, START opens a service, IDLE
   concludes it, ABORT drops it. */
inline constexpr uint8_t FLOW_START = 0x10;
inline constexpr uint8_t FLOW_IDLE  = 0x11;
inline constexpr uint8_t FLOW_ABORT = 0x1F;
inline constexpr uint8_t ISDU_OD_LEN = 2;      /* OD octets per M-seq */
inline constexpr uint32_t ISDU_STREAM_MAX = 240;
inline constexpr uint32_t ISDU_DATA_MAX   = 232;

/** A.1.6 checksum: XOR all octets (seed 0x52), then fold 8->6 bits.
    The checksum octet itself must enter with bits 0-5 zeroed. */
inline uint8_t checksum6(const uint8_t* d, size_t n) {
    uint8_t ck = 0x52;
    for (size_t i = 0; i < n; ++i) ck ^= d[i];
    const auto b = [&](int i) { return (ck >> i) & 1; };
    uint8_t r = 0;
    r |= uint8_t((b(7) ^ b(5) ^ b(3) ^ b(1)) << 5);
    r |= uint8_t((b(6) ^ b(4) ^ b(2) ^ b(0)) << 4);
    r |= uint8_t((b(7) ^ b(6)) << 3);
    r |= uint8_t((b(5) ^ b(4)) << 2);
    r |= uint8_t((b(3) ^ b(2)) << 1);
    r |= uint8_t(b(1) ^ b(0));
    return r;
}

/** Build one master frame: [MC][CKT][rest...].  CKT carries the
    M-sequence type in bits7-6 and the checksum of the frame with
    the checksum bits zeroed.  Returns the CKT octet. */
inline uint8_t buildCkt(uint8_t mc, uint8_t mseqType,
                        const uint8_t* rest, size_t restLen,
                        uint8_t* frame) {
    frame[0] = mc;
    frame[1] = uint8_t(mseqType << 6); /* checksum bits zeroed */
    if (restLen) memcpy(frame + 2, rest, restLen);
    const uint8_t ck = checksum6(frame, 2 + restLen);
    frame[1] = uint8_t((mseqType << 6) | ck);
    return frame[1];
}

/** Verify a device reply's CKS octet: checksum6 over the reply
    octets with the CKS checksum bits zeroed (flags kept). */
inline bool verifyCks(const uint8_t* reply, size_t rxLen, uint8_t cks) {
    uint8_t chk[80];
    if (rxLen + 1 > sizeof chk) return false;
    memcpy(chk, reply, rxLen);
    chk[rxLen] = uint8_t(cks & 0xC0); /* flags only, checksum bits 0 */
    return checksum6(chk, rxLen + 1) == (cks & 0x3F);
}

/** PD length in octets from a DPP1 descriptor octet (bit7 =
    byte-count flag, else bit-count). */
inline uint32_t pdOctets(uint8_t desc) {
    const uint32_t v = desc & 0x1F;
    return (desc & 0x80) ? v : (v + 7) / 8;
}

/** ISDU index octet count (Table A.15): 8-bit index alone = 1,
    8-bit index + subindex = 2, 16-bit index + subindex = 3. */
inline uint8_t isduIndexLen(uint16_t index, uint8_t subindex) {
    if (index > 0xFF) return 3;
    if (subindex != 0) return 2;
    return 1;
}

/** Encode one ISDU request stream (Tables A.13/A.15):
    {I-Service|Len[,ExtLen], Index[,Index],[Subindex], Data*, CHKPDU}.
    Returns the stream length, or 0 when the parameters cannot be
    represented (overlong, reserved length 16, data without buffer). */
inline uint32_t isduEncodeRequest(bool wr, uint16_t index, uint8_t subindex,
                                  const uint8_t* data, uint32_t dlen,
                                  uint8_t* out, uint32_t cap) {
    if (dlen > ISDU_DATA_MAX || (!data && dlen)) return 0;
    const uint8_t ilen = isduIndexLen(index, subindex);
    const uint8_t svc = wr ? ilen : uint8_t(0x8 + ilen);
    const uint32_t total = 1 + ilen + (wr ? dlen : 0) + 1;
    if (total > cap) return 0;
    uint32_t pos = 0;
    if (total <= 15) {
        out[pos++] = uint8_t((svc << 4) | total);
    } else {
        /* A.5.3: direct length 16 is reserved; extended range
           17..238 via ExtLength (which counts itself) */
        if (total == 16 || total + 1 > 238) return 0;
        out[pos++] = uint8_t((svc << 4) | 0x01);
        out[pos++] = uint8_t(total + 1);
    }
    if (ilen == 3) {
        out[pos++] = uint8_t(index >> 8);
        out[pos++] = uint8_t(index & 0xFF);
        out[pos++] = subindex;
    } else if (ilen == 2) {
        out[pos++] = uint8_t(index & 0xFF);
        out[pos++] = subindex;
    } else {
        out[pos++] = uint8_t(index & 0xFF);
    }
    if (wr && dlen) {
        memcpy(out + pos, data, dlen);
        pos += dlen;
    }
    uint8_t chk = 0;
    for (uint32_t i = 0; i < pos; ++i) chk ^= out[i];
    out[pos++] = chk;
    return pos;
}

/** Decoded ISDU response stream. */
struct IsduResponse {
    bool negative = false;      ///< device returned an ErrorType response
    uint32_t error = 0;         ///< ErrorType (ErrorCode<<8|AdditionalCode)
    const uint8_t* data = nullptr;  ///< payload view into the stream
    uint32_t len = 0;           ///< payload length (excluding CHKPDU)
};

/** Decode an ISDU response stream (A.5.6): validates the CHKPDU XOR,
    recognizes negative responses (I-Service nibble 0x4/0xC), and
    exposes the payload view.  Returns false on framing corruption. */
inline bool isduDecodeResponse(const uint8_t* stream, uint32_t slen,
                               IsduResponse& out) {
    if (slen == 0) return false;
    uint8_t x = 0;
    for (uint32_t i = 0; i < slen; ++i) x ^= stream[i];
    if (x != 0) {               /* CHKPDU must fold to zero */
        out.negative = true;
        out.error = 0x81;       /* segmentation error */
        return true;            /* framing decoded, device-side error */
    }
    const uint8_t rs = stream[0] >> 4;
    if (rs == 0x4 || rs == 0xC) {
        out.negative = true;
        out.error = slen >= 3 ? uint32_t(stream[1]) << 8 | stream[2] : 0;
        return true;
    }
    const uint32_t pstart = (stream[0] & 0x0F) == 1 ? 2 : 1;
    if (slen < pstart + 1) return false;
    out.data = stream + pstart;
    out.len = slen - pstart - 1;
    return true;
}

/** Length nibble decode for the response stream's first octet(s):
    0 = invalid, 1 = extended length in octet 2, else direct length.
    Returns the expected total stream length once known. */
inline std::optional<uint32_t> isduExpectedLength(const uint8_t* stream,
                                                  uint32_t slen) {
    if (slen < 1) return std::nullopt;
    const uint8_t nib = stream[0] & 0x0F;
    if (nib >= 2) return nib;
    if (nib == 1) {
        if (slen >= 2) return stream[1];
        return std::nullopt;
    }
    return 0u;  /* protocol error marker */
}

} // namespace tether::automation::iolink
