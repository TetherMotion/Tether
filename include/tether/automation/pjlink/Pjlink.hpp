/* PJLink (JBMIA projector control) wire codec: command line
 * framing, greeting parse, and the authentication digest built on
 * a compact RFC 1321 MD5.  Pure codec — transport and transaction
 * driving stay with the caller.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstring>
#include <cstddef>
#include <cstdio>

namespace tether::automation::pjlink {

/* compact MD5 (RFC 1321) — used for the PJLink auth digest but
   useful wherever a dependency-free MD5 is needed */
uint32_t rol(uint32_t v, int s) { return (v << s) | (v >> (32 - s)); }

/* compact MD5 (RFC 1321) — only used for the PJLink auth digest */
struct Md5 {
    uint32_t a = 0x67452301, b = 0xEFCDAB89, c = 0x98BADCFE,
             d = 0x10325476;
    uint64_t bits = 0;
    uint8_t buf[64];
    size_t n = 0;

    void block(const uint8_t* p) {
        static const uint32_t K[64] = {
            0xd76aa478,0xe8c7b756,0x242070db,0xc1bdceee,0xf57c0faf,0x4787c62a,
            0xa8304613,0xfd469501,0x698098d8,0x8b44f7af,0xffff5bb1,0x895cd7be,
            0x6b901122,0xfd987193,0xa679438e,0x49b40821,0xf61e2562,0xc040b340,
            0x265e5a51,0xe9b6c7aa,0xd62f105d,0x02441453,0xd8a1e681,0xe7d3fbc8,
            0x21e1cde6,0xc33707d6,0xf4d50d87,0x455a14ed,0xa9e3e905,0xfcefa3f8,
            0x676f02d9,0x8d2a4c8a,0xfffa3942,0x8771f681,0x6d9d6122,0xfde5380c,
            0xa4beea44,0x4bdecfa9,0xf6bb4b60,0xbebfbc70,0x289b7ec6,0xeaa127fa,
            0xd4ef3085,0x04881d05,0xd9d4d039,0xe6db99e5,0x1fa27cf8,0xc4ac5665,
            0xf4292244,0x432aff97,0xab9423a7,0xfc93a039,0x655b59c3,0x8f0ccc92,
            0xffeff47d,0x85845dd1,0x6fa87e4f,0xfe2ce6e0,0xa3014314,0x4e0811a1,
            0xf7537e82,0xbd3af235,0x2ad7d2bb,0xeb86d391};
        static const uint8_t S[64] = {
            7,12,17,22,7,12,17,22,7,12,17,22,7,12,17,22,
            5,9,14,20,5,9,14,20,5,9,14,20,5,9,14,20,
            4,11,16,23,4,11,16,23,4,11,16,23,4,11,16,23,
            6,10,15,21,6,10,15,21,6,10,15,21,6,10,15,21};
        uint32_t m[16];
        for (int i = 0; i < 16; i++)
            m[i] = uint32_t(p[i*4]) | (uint32_t(p[i*4+1]) << 8) |
                   (uint32_t(p[i*4+2]) << 16) | (uint32_t(p[i*4+3]) << 24);
        uint32_t A = a, B = b, C = c, D = d;
        for (int i = 0; i < 64; i++) {
            uint32_t f; int g;
            if (i < 16)      { f = (B & C) | (~B & D); g = i; }
            else if (i < 32) { f = (D & B) | (~D & C); g = (5*i+1) & 15; }
            else if (i < 48) { f = B ^ C ^ D;          g = (3*i+5) & 15; }
            else             { f = C ^ (B | ~D);       g = (7*i) & 15; }
            uint32_t t = D;
            D = C; C = B;
            B = B + rol(A + f + K[i] + m[g], S[i]);
            A = t;
        }
        a += A; b += B; c += C; d += D;
    }
    void update(const void* data, size_t len) {
        const uint8_t* p = static_cast<const uint8_t*>(data);
        bits += uint64_t(len) * 8;
        while (len) {
            size_t take = 64 - n < len ? 64 - n : len;
            memcpy(buf + n, p, take);
            n += take; p += take; len -= take;
            if (n == 64) { block(buf); n = 0; }
        }
    }
    void final(uint8_t out[16]) {
        uint64_t lb = bits;
        uint8_t pad = 0x80, z = 0;
        update(&pad, 1);
        while (n != 56) update(&z, 1);
        uint8_t lb8[8];
        for (int i = 0; i < 8; i++) lb8[i] = uint8_t(lb >> (8*i));
        update(lb8, 8);   /* bits accounting after lb is irrelevant */
        uint32_t h[4] = {a, b, c, d};
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 4; j++)
                out[i*4+j] = uint8_t(h[i] >> (8*j));
    }
};


inline void md5hex(const char* s, char out[33]) {
    static const char* H = "0123456789abcdef";
    Md5 m;
    m.update(s, strlen(s));
    uint8_t d[16];
    m.final(d);
    for (int i = 0; i < 16; i++) {
        out[i*2]   = H[d[i] >> 4];
        out[i*2+1] = H[d[i] & 15];
    }
    out[32] = 0;
}

/** Build `%<cls><cmd4> <param>\r`.  With auth the 32-char digest is
    prepended by the caller. */
inline bool cmdLine(char* dst, size_t cap, unsigned cls, const char* cmd4,
                    const char* param) {
    const int n = snprintf(dst, cap, "%%%u%.4s %s\r", cls, cmd4, param);
    return n > 0 && size_t(n) < cap;
}

/** Greeting classification: `PJLINK 1 <nonce8>` = password auth,
    `PJLINK 0` or bare `PJLINK` = no auth. */
enum class Greeting { NoAuth, Auth, Invalid };

inline Greeting parseGreeting(const char* line, char nonce8[9]) {
    if (strncmp(line, "PJLINK 1 ", 9) == 0 && strlen(line) >= 17) {
        memcpy(nonce8, line + 9, 8);
        nonce8[8] = 0;
        return Greeting::Auth;
    }
    if (strncmp(line, "PJLINK", 6) == 0) return Greeting::NoAuth;
    return Greeting::Invalid;
}

/** Compute the 32-char auth digest: md5hex(nonce8 + password). */
inline void authDigest(const char* nonce8, const char* password,
                       char out[33]) {
    char din[64];
    snprintf(din, sizeof(din), "%.8s%s", nonce8, password);
    md5hex(din, out);
}

} // namespace tether::automation::pjlink
