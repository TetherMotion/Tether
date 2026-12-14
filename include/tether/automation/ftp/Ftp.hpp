/* FTP (RFC 959) control-channel wire codec: reply line parsing
 * (3-digit codes, multiline continuation, reply text extraction)
 * and the PASV 227 (h1,h2,h3,h4,p1,p2) tuple parse.
 * Pure codec — connections and transfer state stay with the caller.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstddef>
#include "tether/automation/TextReply.hpp"

namespace tether::automation::ftp {

inline uint32_t replyCode(const char* line) { return textReplyCode(line); }
inline bool replyFinal(const char* line) { return textReplyFinal(line); }

/** Extract reply text after the "NNN " prefix (CR/LF stripped). */
inline void replyText(const char* line, char* out, size_t cap) {
    size_t n = 0;
    if (line[3] == ' ') {
        const char* p = line + 4;
        while (*p && *p != '\r' && *p != '\n' && n + 1 < cap) out[n++] = *p++;
    }
    out[n] = 0;
}

/** Parse a PASV 227 response text for the "(h1,h2,h3,h4,p1,p2)"
    tuple.  On success returns true with the host octets and the
    port (p1*256 + p2). */
inline bool parsePasvTuple(const char* text, uint8_t host[4],
                           uint16_t* port) {
    const char* lp = nullptr;
    const char* rp = nullptr;
    for (const char* p = text; *p; ++p) {
        if (*p == '(' && !lp) lp = p;
        if (*p == ')') { rp = p; break; }
    }
    unsigned n[6] = {0};
    int cnt = 0;
    bool okp = lp && rp && rp > lp + 1;
    if (okp) {
        const char* p = lp + 1;
        for (int i = 0; i < 6 && okp; i++) {
            unsigned v = 0;
            if (*p < '0' || *p > '9') { okp = false; break; }
            while (*p >= '0' && *p <= '9') {
                v = v * 10 + unsigned(*p - '0');
                p++;
            }
            n[i] = v;
            if (i < 5) {
                if (*p != ',') { okp = false; break; }
                p++;
            } else if (*p != ')') {
                okp = false;
            }
            cnt++;
        }
    }
    if (!okp || cnt != 6 || n[4] > 255 || n[5] > 255) return false;
    for (int i = 0; i < 4; i++) host[i] = uint8_t(n[i]);
    *port = uint16_t((n[4] << 8) | n[5]);
    return true;
}

} // namespace tether::automation::ftp
