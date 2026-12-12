/* Shared 3-digit text-reply line codec used by FTP (RFC 959),
 * SMTP (RFC 5321), and similar line protocols: "NNN text",
 * "NNN-continuation" multiline form.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>

namespace tether::automation {

/** Parse "NNN-x" or "NNN x" reply line; returns the 3-digit code
    or 0 when malformed. */
inline uint32_t textReplyCode(const char* line) {
    if (!line || line[0] < '0' || line[0] > '9') return 0;
    uint32_t c = uint32_t(line[0] - '0') * 100;
    if (line[1] < '0' || line[1] > '9') return 0;
    c += uint32_t(line[1] - '0') * 10;
    if (line[2] < '0' || line[2] > '9') return 0;
    return c + uint32_t(line[2] - '0');
}

/** Final line has ' ' (or EOL) at index 3, continuation '-'. */
inline bool textReplyFinal(const char* line) {
    return line[3] == ' ' || line[3] == '\0' || line[3] == '\r';
}

} // namespace tether::automation
