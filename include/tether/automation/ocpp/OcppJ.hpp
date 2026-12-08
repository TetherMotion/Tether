/* OCPP-J JSON-RPC array framing: the [2,...] CALL, [3,...]
 * CALLRESULT, and [4,...] CALLERROR message envelopes.  Payloads
 * are raw JSON passed through verbatim.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstddef>
#include <string>

namespace tether::automation::ocpp {

inline constexpr int MSG_CALL = 2;
inline constexpr int MSG_CALLRESULT = 3;
inline constexpr int MSG_CALLERROR = 4;

/** [2,"msgId","action",<payload-json>] */
inline std::string frameCall(const char* id, const char* action,
                             const uint8_t* payload, uint32_t len) {
    std::string o = "[2,\"";
    o += id; o += "\",\""; o += action; o += "\",";
    o.append((const char*)payload, len); o += "]";
    return o;
}

/** [3,"msgId",<payload-json>] */
inline std::string frameResult(const char* id, const uint8_t* payload,
                               uint32_t len) {
    std::string o = "[3,\""; o += id; o += "\",";
    o.append((const char*)payload, len); o += "]";
    return o;
}

/** [4,"msgId","errorCode","errorDescription",<details-json>] */
inline std::string frameCallError(const char* id, const char* code,
                                  const char* desc, const uint8_t* details,
                                  uint32_t len) {
    std::string o = "[4,\""; o += id; o += "\",\""; o += code;
    o += "\",\""; o += desc; o += "\",";
    o.append((const char*)details, len); o += "]";
    return o;
}

/** Parse the message-type digit of a received frame: `[2,` etc.
    Returns the type (2/3/4) or -1. */
inline int parseMessageType(const char* frame, size_t len) {
    if (len < 3 || frame[0] != '[') return -1;
    const char t = frame[1];
    if ((t == '2' || t == '3' || t == '4') && frame[2] == ',')
        return t - '0';
    return -1;
}

} // namespace tether::automation::ocpp
