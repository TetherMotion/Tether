/* sACN (ANSI E1.31) wire codec: ACN root layer, framing layer,
 * DMP data packets, synchronization packets, and universe discovery
 * — encode and decode.  Pure codec; transport, multicast membership,
 * and sequencing policy stay with the caller.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>
#include <vector>

namespace tether::automation::sacn {

inline constexpr size_t FLEN_ROOT = 16;   /* root flags+length offset      */
inline constexpr size_t FLEN_FRAME = 38;  /* framing flags+length offset   */
inline constexpr size_t DMP_OFF = 115;    /* data packet DMP layer         */
inline constexpr size_t UDL_OFF = 112;    /* discovery universe list       */
inline constexpr uint32_t VEC_DATA = 0x00000004;
inline constexpr uint32_t VEC_EXT  = 0x00000008;
inline constexpr uint32_t VEC_FRAME_DATA = 0x00000002;
inline constexpr uint32_t VEC_FRAME_SYNC = 0x00000001;
inline constexpr uint32_t VEC_FRAME_DISC = 0x00000002;
inline constexpr uint8_t  VEC_DMP_SET = 0x02;   /* single-byte DMP vector  */
inline constexpr uint32_t VEC_UDL_LIST = 0x00000001;
inline constexpr size_t MIN_PACKET = 38;  /* root layer end                */
inline constexpr size_t NAME_OFF = 44;    /* framing source name           */
inline constexpr size_t NAME_LEN = 64;
inline constexpr uint8_t  OPT_FORCE_SYNC = 0x20;
inline constexpr uint8_t  OPT_STREAM_TERM = 0x40;
inline constexpr uint8_t  OPT_PREVIEW = 0x80;

inline void put16be(std::vector<uint8_t>& v, uint16_t x) {
    v.push_back((x >> 8) & 0xff);
    v.push_back(x & 0xff);
}
inline void put32be(std::vector<uint8_t>& v, uint32_t x) {
    v.push_back((x >> 24) & 0xff);
    v.push_back((x >> 16) & 0xff);
    v.push_back((x >> 8) & 0xff);
    v.push_back(x & 0xff);
}
inline uint16_t get16be(const uint8_t* p) {
    return uint16_t((p[0] << 8) | p[1]);
}
inline uint32_t get32be(const uint8_t* p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

/* flags+length field: upper nibble 0x7, lower 12 bits = bytes from
   this field's offset to the end of the packet */
inline void flagsLen(std::vector<uint8_t>& v, size_t off, size_t total) {
    const size_t len = total - off;
    v.push_back((uint8_t)(0x70 | ((len >> 8) & 0x0f)));
    v.push_back((uint8_t)(len & 0xff));
}

/* 38-byte ACN root layer: 16B preamble, flags+len (total-off),
   vector, 16-byte CID */
inline void rootHeader(std::vector<uint8_t>& v, uint32_t vector,
                       const uint8_t cid[16], size_t total) {
    static const uint8_t pre[16] = {
        0x00, 0x10, 0x00, 0x00,
        'A', 'S', 'C', '-', 'E', '1', '.', '1', '7', 0, 0, 0};
    v.insert(v.end(), pre, pre + 16);
    flagsLen(v, FLEN_ROOT, total);
    put32be(v, vector);
    v.insert(v.end(), cid, cid + 16);
}

/** E1.31 multicast group address for a universe. */
inline void mcastAddr(uint32_t universe, uint8_t ip[4]) {
    ip[0] = 239;
    ip[1] = 255;
    ip[2] = uint8_t((universe >> 8) & 0xFF);
    ip[3] = uint8_t(universe & 0xFF);
}

/** Parameters of a data packet (start code + slots). */
struct DataPacket {
    const uint8_t* cid = nullptr;   ///< 16 bytes
    const char* name = nullptr;     ///< UTF-8, truncated/padded to 64
    uint8_t priority = 100;
    uint16_t syncAddr = 0;
    uint8_t seq = 0;
    uint8_t options = 0;
    uint16_t universe = 1;
    uint8_t startCode = 0;
    const uint8_t* dmx = nullptr;
    size_t dmxLen = 0;
};

inline void appendName(std::vector<uint8_t>& v, const char* name) {
    size_t nl = name ? strnlen(name, NAME_LEN - 1) : 0;
    if (nl) v.insert(v.end(), name, name + nl);
    v.resize(v.size() + (NAME_LEN - nl));
}

/** E1.31 data packet: root + framing + DMP layers. */
inline std::vector<uint8_t> buildDataPacket(const DataPacket& p) {
    const size_t total = 126 + p.dmxLen;
    std::vector<uint8_t> v;
    v.reserve(total);
    rootHeader(v, VEC_DATA, p.cid, total);
    flagsLen(v, FLEN_FRAME, total);
    put32be(v, VEC_FRAME_DATA);
    appendName(v, p.name);
    v.push_back(p.priority);
    put16be(v, p.syncAddr);
    v.push_back(p.seq);
    v.push_back(p.options);
    put16be(v, p.universe);
    flagsLen(v, DMP_OFF, total);
    v.push_back(VEC_DMP_SET);
    v.push_back(0xa1);          /* address type + data type        */
    v.push_back(0x00);
    v.push_back(0x00);
    v.push_back(0x00);          /* first property address          */
    v.push_back(0x01);          /* address increment               */
    put16be(v, uint16_t(p.dmxLen + 1)); /* value count incl. start code */
    v.push_back(p.startCode);
    v.insert(v.end(), p.dmx, p.dmx + p.dmxLen);
    return v;
}

/** E1.31 synchronization packet (49 bytes). */
inline std::vector<uint8_t> buildSyncPacket(const uint8_t cid[16],
                                            uint8_t syncSeq,
                                            uint16_t syncAddr) {
    std::vector<uint8_t> v;
    v.reserve(49);
    rootHeader(v, VEC_EXT, cid, 49);
    flagsLen(v, FLEN_FRAME, 49);
    put32be(v, VEC_FRAME_SYNC);
    v.push_back(syncSeq);
    put16be(v, syncAddr);
    v.push_back(0);
    v.push_back(0);
    return v;
}

/** Single-universe discovery advertisement (122 bytes). */
inline std::vector<uint8_t> buildDiscoveryPacket(const uint8_t cid[16],
                                                 const char* name,
                                                 uint16_t universe) {
    std::vector<uint8_t> v;
    const size_t total = 122;
    v.reserve(total);
    rootHeader(v, VEC_EXT, cid, total);
    flagsLen(v, FLEN_FRAME, total);
    put32be(v, VEC_FRAME_DISC);
    appendName(v, name);
    v.push_back(0);
    v.push_back(0);
    v.push_back(0);
    v.push_back(0);             /* reserved                        */
    flagsLen(v, UDL_OFF, total);
    put32be(v, VEC_UDL_LIST);
    v.push_back(0);             /* page                            */
    v.push_back(0);             /* last page                       */
    put16be(v, universe);
    return v;
}

/** Validate the ACN root preamble and extract the root vector. */
inline bool parseRoot(const uint8_t* p, size_t n, uint32_t& vector) {
    if (n < MIN_PACKET) return false;
    static const uint8_t pre[16] = {
        0x00, 0x10, 0x00, 0x00,
        'A', 'S', 'C', '-', 'E', '1', '.', '1', '7', 0, 0, 0};
    if (memcmp(p, pre, 16) != 0) return false;
    const size_t len = ((size_t)(p[16] & 0x0f) << 8) | p[17];
    if (n < 16 + len || n < MIN_PACKET) return false;
    vector = get32be(p + 18);
    return true;
}

/** Parsed fields of a data packet (dmx view into the packet). */
struct ParsedData {
    uint16_t universe = 0;
    uint8_t priority = 0;
    uint8_t seq = 0;
    uint8_t options = 0;
    uint16_t syncAddr = 0;
    uint8_t startCode = 0;
    const uint8_t* dmx = nullptr;
    size_t dmxLen = 0;
    const uint8_t* name = nullptr;  ///< 64 bytes at NAME_OFF
};

inline bool parseDataPacket(const uint8_t* p, size_t n, ParsedData& out) {
    if (n < 126) return false;
    if (get32be(p + 40) != VEC_FRAME_DATA || p[117] != VEC_DMP_SET ||
        p[118] != 0xa1)
        return false;
    const size_t dmp_len = ((size_t)(p[115] & 0x0f) << 8) | p[116];
    if (115 + dmp_len > n) return false;
    const uint16_t count = get16be(p + 123);
    if (count < 1 || 125 + size_t(count) > n) return false;
    out.universe = get16be(p + 113);
    out.priority = p[108];
    out.seq = p[111];
    out.options = p[112];
    out.syncAddr = get16be(p + 109);
    out.startCode = p[125];
    out.dmx = p + 126;
    out.dmxLen = count - 1;   /* property values minus start code */
    out.name = p + NAME_OFF;
    return true;
}

inline bool parseSyncPacket(const uint8_t* p, size_t n,
                            uint8_t& syncSeq, uint16_t& syncAddr) {
    if (n < 49 || get32be(p + 40) != VEC_FRAME_SYNC) return false;
    syncSeq = p[44];
    syncAddr = get16be(p + 45);
    return true;
}

/** Universe discovery parse: universes view into the packet. */
inline bool parseDiscoveryPacket(const uint8_t* p, size_t n,
                                 uint8_t& page, uint8_t& lastPage,
                                 const uint8_t** unis, size_t* uniCount) {
    if (n < 120 || get32be(p + 40) != VEC_FRAME_DISC ||
        get32be(p + 114) != VEC_UDL_LIST)
        return false;
    const size_t udl_len = ((size_t)(p[112] & 0x0f) << 8) | p[113];
    if (UDL_OFF + udl_len > n) return false;
    size_t uni_bytes = udl_len > 8 ? udl_len - 8 : 0;
    const size_t avail = n > 120 ? n - 120 : 0;
    if (uni_bytes > avail) uni_bytes = avail;
    page = p[118];
    lastPage = p[119];
    *unis = p + 120;
    *uniCount = uni_bytes / 2;
    return true;
}

} // namespace tether::automation::sacn
