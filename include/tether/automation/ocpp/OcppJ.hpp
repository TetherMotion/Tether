/* OCPP-J JSON-RPC array framing: the [2,...] CALL, [3,...]
 * CALLRESULT, and [4,...] CALLERROR message envelopes.  Payloads
 * are raw JSON passed through verbatim.
 * SPDX-License-Identifier: Apache-2.0 OR MPL-2.0 */
#pragma once

#include <cstdint>
#include <cstddef>
#include <cstring>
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

/* ---- minimal JSON well-formedness check --------------------------
   Recursive-descent validator for the payload documents OCPP-J
   carries (objects/arrays/strings/numbers/literals).  Returns the
   byte offset of the first syntax error, or -1 when the document is
   well-formed JSON.  Not a schema validator — structure only. */
namespace detail {

struct JsonCur {
    const uint8_t* p;
    const uint8_t* end;
};

inline void jws(JsonCur& c) {
    while (c.p < c.end && (*c.p == ' ' || *c.p == '\t' || *c.p == '\n' ||
                          *c.p == '\r'))
        ++c.p;
}

inline bool jlit(JsonCur& c, const char* w) {
    const size_t n = std::strlen(w);
    if (size_t(c.end - c.p) < n || std::memcmp(c.p, w, n) != 0) return false;
    c.p += n;
    return true;
}

inline bool jvalue(JsonCur& c);

inline bool jstring(JsonCur& c) {
    if (c.p >= c.end || *c.p != '"') return false;
    ++c.p;
    while (c.p < c.end) {
        const uint8_t ch = *c.p++;
        if (ch == '"') return true;
        if (ch == '\\') {
            if (c.p >= c.end) return false;
            const uint8_t e = *c.p++;
            if (e == 'u') {
                for (int i = 0; i < 4; ++i) {
                    if (c.p >= c.end) return false;
                    const uint8_t h = *c.p++;
                    const bool ok = (h >= '0' && h <= '9') ||
                                    (h >= 'a' && h <= 'f') ||
                                    (h >= 'A' && h <= 'F');
                    if (!ok) return false;
                }
            } else if (!(e == '"' || e == '\\' || e == '/' || e == 'b' ||
                         e == 'f' || e == 'n' || e == 'r' || e == 't')) {
                return false;
            }
        } else if (ch < 0x20) {
            return false;   /* raw control chars are illegal */
        }
    }
    return false;
}

inline bool jnumber(JsonCur& c) {
    const uint8_t* s = c.p;
    if (c.p < c.end && *c.p == '-') ++c.p;
    if (c.p >= c.end) { c.p = s; return false; }
    if (*c.p == '0') {
        ++c.p;
    } else if (*c.p >= '1' && *c.p <= '9') {
        while (c.p < c.end && *c.p >= '0' && *c.p <= '9') ++c.p;
    } else {
        c.p = s; return false;
    }
    if (c.p < c.end && *c.p == '.') {
        ++c.p;
        if (c.p >= c.end || !(*c.p >= '0' && *c.p <= '9')) {
            c.p = s; return false;
        }
        while (c.p < c.end && *c.p >= '0' && *c.p <= '9') ++c.p;
    }
    if (c.p < c.end && (*c.p == 'e' || *c.p == 'E')) {
        ++c.p;
        if (c.p < c.end && (*c.p == '+' || *c.p == '-')) ++c.p;
        if (c.p >= c.end || !(*c.p >= '0' && *c.p <= '9')) {
            c.p = s; return false;
        }
        while (c.p < c.end && *c.p >= '0' && *c.p <= '9') ++c.p;
    }
    return c.p > s;
}

inline bool jarray(JsonCur& c) {
    ++c.p;   /* '[' */
    jws(c);
    if (c.p < c.end && *c.p == ']') { ++c.p; return true; }
    for (;;) {
        jws(c);
        if (!jvalue(c)) return false;
        jws(c);
        if (c.p >= c.end) return false;
        if (*c.p == ',') { ++c.p; continue; }
        if (*c.p == ']') { ++c.p; return true; }
        return false;
    }
}

inline bool jobject(JsonCur& c) {
    ++c.p;   /* '{' */
    jws(c);
    if (c.p < c.end && *c.p == '}') { ++c.p; return true; }
    for (;;) {
        jws(c);
        if (!jstring(c)) return false;
        jws(c);
        if (c.p >= c.end || *c.p != ':') return false;
        ++c.p;
        jws(c);
        if (!jvalue(c)) return false;
        jws(c);
        if (c.p >= c.end) return false;
        if (*c.p == ',') { ++c.p; continue; }
        if (*c.p == '}') { ++c.p; return true; }
        return false;
    }
}

inline bool jvalue(JsonCur& c) {
    jws(c);
    if (c.p >= c.end) return false;
    switch (*c.p) {
    case '{': return jobject(c);
    case '[': return jarray(c);
    case '"': return jstring(c);
    case 't': return jlit(c, "true");
    case 'f': return jlit(c, "false");
    case 'n': return jlit(c, "null");
    default:  return jnumber(c);
    }
}

} // namespace detail

/** Validate `s[0..len)` as a JSON document.  Returns the byte
    offset of the first syntax error, or -1 when well-formed. */
inline int64_t jsonErrorPos(const uint8_t* s, size_t len) {
    if (len == 0) return 0;   /* empty input is not a JSON document */
    detail::JsonCur c{s, s + len};
    if (!detail::jvalue(c)) {
        const size_t off = size_t(c.p - s);
        return int64_t(off < len ? off : len - 1);
    }
    detail::jws(c);
    if (c.p != c.end) {
        const size_t off = size_t(c.p - s);
        return int64_t(off < len ? off : len - 1);
    }
    return -1;
}

/** Whether a validated JSON *object* document has a top-level
    member named `key`.  Caller must ensure jsonErrorPos passed;
    non-object input returns false.  Key comparison is literal —
    escaped key spellings don't match (OCPP field names never
    need escapes). */
inline bool jsonHasTopKey(const uint8_t* s, size_t len, const char* key) {
    detail::JsonCur c{s, s + len};
    detail::jws(c);
    if (c.p >= c.end || *c.p != '{') return false;
    ++c.p;
    const size_t klen = std::strlen(key);
    for (;;) {
        detail::jws(c);
        if (c.p < c.end && *c.p == '}') return false;
        if (c.p >= c.end || *c.p != '"') return false;
        const uint8_t* ks = ++c.p;   /* key token start (after quote) */
        /* scan the key token honoring escapes */
        bool closed = false;
        while (c.p < c.end) {
            const uint8_t ch = *c.p++;
            if (ch == '"') { closed = true; break; }
            if (ch == '\\' && c.p < c.end) ++c.p;
        }
        if (!closed) return false;
        const uint8_t* ke = c.p - 1; /* before closing quote */
        detail::jws(c);
        if (c.p >= c.end || *c.p != ':') return false;
        ++c.p;
        /* skip the value */
        detail::jws(c);
        if (!detail::jvalue(c)) return false;
        if (size_t(ke - ks) == klen &&
            std::memcmp(ks, key, klen) == 0)
            return true;
        detail::jws(c);
        if (c.p >= c.end) return false;
        if (*c.p == ',') { ++c.p; continue; }
        if (*c.p == '}') return false;
        return false;
    }
}

} // namespace tether::automation::ocpp
