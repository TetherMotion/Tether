/**
 * @file Protocol.hpp
 * @brief Tether IO Protocol — wire format definitions, value types, and buffer utilities.
 *
 * This header defines all message types, value types, trigger modes, error codes,
 * threshold types, feature descriptors, and lightweight binary buffer reader/writer
 * utilities used by the tether_io_protocol module.
 *
 * ## Design overview
 *
 * The protocol separates two first-class entities:
 *  - **Parameters** — values that can be read, written, and streamed in both
 *    directions (get / set / stream-get / stream-set).
 *  - **Signals** — values that are read-only from the client perspective
 *    (get / stream-get only).
 *
 * Wire format conventions:
 *  - All multi-byte integers are **little-endian**.
 *  - Each SLIP packet carries exactly one protocol message.
 *  - The first byte of every message is the `MessageType` discriminator.
 *  - Parameter/signal counts are 4 bytes (uint32) throughout. This intentionally
 *    uses the larger Tether limits where the original ParameterStream format
 *    used uint16_t counts.
 *
 * @copyright Copyright (C) 2025-2026 Tether Authors
 */
#pragma once

#include "tether/io/IoConfig.hpp"

#include <cstdint>
#include <cstddef>
#include <cstring>
#include <array>
#include <string>
#include <string_view>
#include <vector>
#include <map>
#include <limits>

namespace tether { namespace io {

// ---------------------------------------------------------------------------
// Framing mode
// ---------------------------------------------------------------------------
/**
 * Determines how message boundaries are established on the transport.
 *
 * - `Slip`: SLIP framing (0xC0 END delimiter) is applied on top of the
 *   byte-stream transport.  Used for serial lines, raw TCP, and other
 *   byte-stream transports that do not provide native message boundaries.
 * - `None`: No framing — the transport itself provides message boundaries
 *   (e.g. WebSocket, where each frame is a complete message).  The protocol
 *   message is sent/received directly as the transport payload.
 */
enum class Framing : uint8_t {
    Slip = 0, /**< SLIP framing (default, for byte-stream transports) */
    None = 1, /**< No framing (for message-oriented transports like WebSocket) */
};

// ---------------------------------------------------------------------------
// Protocol version
// ---------------------------------------------------------------------------
// V6 is the schema-negotiated protocol. Application messages are valid only
// after the ClientHello/SchemaCommit bootstrap phase.
inline constexpr uint8_t PROTOCOL_VERSION = 6;

/**Default TCP port for the tether IO protocol server */
inline constexpr uint16_t DEFAULT_PORT = 4000;

// ---------------------------------------------------------------------------
// Message types (first byte of every SLIP payload)
// ---------------------------------------------------------------------------
/**
 * @brief Wire message-type identifiers for the Tether IO protocol.
 *
 * First byte of every SLIP-framed payload. Values 0x01–0x13 are the
 * ParameterStreamProtocol v4 namespace and must not change; 0x20+ are
 * Tether extensions (snapshots, datalog, thresholds, peer functions,
 * input streams); 0x50+ are the V6 schema-negotiation bootstrap. A few
 * trailing enumerators are source-level aliases for the canonical v4
 * names, not new wire values.
 */
enum class MessageType : uint8_t {
    // ParameterStreamProtocol v4 wire IDs. Keep these values stable.
    ListParamsReq       = 0x01,
    ListParamsResp      = 0x02,
    ConfigureStream     = 0x03,
    ConfigureAck        = 0x04,
    StartStream         = 0x05,
    StopStream          = 0x06,
    StreamData          = 0x07,
    Error               = 0x08,
    GetMetadataReq      = 0x09,
    GetMetadataResp     = 0x0A,
    SetParameterReq     = 0x0B,
    SetParameterResp    = 0x0C,
    PingReq             = 0x0D,
    PongResp            = 0x0E,
    SubscribeLogReq     = 0x0F,
    SubscribeLogResp    = 0x10,
    UnsubscribeLogReq   = 0x11,
    UnsubscribeLogResp  = 0x12,
    LogData             = 0x13,

    // Tether extensions. They deliberately start outside the v4 namespace.
    ListSignalsReq      = 0x20,
    ListSignalsResp     = 0x21,
    GetParamReq         = 0x22,
    GetParamResp        = 0x23,
    GetSignalReq        = 0x24,
    GetSignalResp       = 0x25,
    SnapshotParamsReq   = 0x26,
    SnapshotParamsResp  = 0x27,
    SnapshotSignalsReq  = 0x28,
    SnapshotSignalsResp = 0x29,
    CatalogChanged      = 0x2C,
    ConfigureDatalogReq = 0x2D,
    ConfigureDatalogResp= 0x2E,
    DatalogStatusReq    = 0x2F,
    DatalogStatusResp   = 0x30,
    ConfigureThresholdReq  = 0x31,
    ConfigureThresholdResp = 0x32,
    ListFunctionsReq    = 0x35,
    ListFunctionsResp   = 0x36,
    CallFunctionReq     = 0x37,
    CallFunctionResp    = 0x38,
    CreateInputStreamReq  = 0x39,
    CreateInputStreamResp = 0x3A,
    InputStreamData       = 0x3B,
    CloseInputStreamReq   = 0x3C,
    CloseInputStreamResp  = 0x3D,
    /**
     * Correlated function invocation carrying a request id and deadline.
     * Unlike CallFunctionReq it is valid in both directions: a client may
     * invoke server functions and the server may invoke functions the
     * client published via RegisterFunctionsReq.
     */
    InvokeExReq           = 0x3E,
    InvokeExResp          = 0x3F,
    /**
     * Client pushes the catalog of functions it hosts (peer functions).
     * Session-scoped: the catalog dies with the connection.
     */
    RegisterFunctionsReq  = 0x40,
    RegisterFunctionsResp = 0x41,

    // V6 schema negotiation bootstrap messages.
    ClientHello            = 0x50,
    ServerHello            = 0x51,
    SchemaRequest          = 0x52,
    SchemaDefinition       = 0x53,
    SchemaCommit            = 0x54,
    SchemaReject            = 0x55,
    SchemaUpdate            = 0x56,
    /**
     * Self-declared client identification (name/version), sent once right
     * after SchemaCommit when ENCODING_FEATURE_IDENTIFICATION was
     * negotiated.  Fire-and-forget: no response, no correlation id.
     * Wire: type U8, client_name str16, client_version str16.
     */
    ClientIdentify          = 0x57,
    /**
     * Self-declared server identification, sent once after the schema
     * commit completes when ENCODING_FEATURE_IDENTIFICATION was
     * negotiated.  Unsolicited push like SchemaUpdate — no correlation id.
     * Wire: type U8, server_name str16, server_version str16,
     * connection_type str16.
     */
    ServerInfo              = 0x58,

    // Source-compatible Tether names for the canonical v4 operations.
    ConfigureStreamReq  = ConfigureStream,
    ConfigureStreamAck  = ConfigureAck,
    SetParamReq         = SetParameterReq,
    SetParamResp        = SetParameterResp,
};

// ---------------------------------------------------------------------------
// Request correlation (ENCODING_FEATURE_REQUEST_CORRELATION)
// ---------------------------------------------------------------------------
/**
 * When the correlation feature bit is negotiated, every request type
 * classified here carries a little-endian u64 request id directly after
 * the type byte, and the matching response echoes it at the same position.
 * The schema bootstrap family (0x50+) is excluded — it is strictly
 * sequential connection setup completed before the bit can matter.
 * InvokeEx is excluded because it natively carries its request id at
 * exactly this position, and fire-and-forget messages (StartStream,
 * StopStream, InputStreamData) are excluded because no response exists
 * to correlate.  Error frames always carry the id field when the bit is
 * negotiated; id 0 marks an unsolicited (non-request) error.
 */
inline constexpr bool isCorrelatedRequestType(uint8_t type) {
    switch (static_cast<MessageType>(type)) {
        case MessageType::ListParamsReq:
        case MessageType::ConfigureStream:
        case MessageType::GetMetadataReq:
        case MessageType::SetParameterReq:
        case MessageType::PingReq:
        case MessageType::SubscribeLogReq:
        case MessageType::UnsubscribeLogReq:
        case MessageType::ListSignalsReq:
        case MessageType::GetParamReq:
        case MessageType::GetSignalReq:
        case MessageType::SnapshotParamsReq:
        case MessageType::SnapshotSignalsReq:
        case MessageType::ConfigureDatalogReq:
        case MessageType::DatalogStatusReq:
        case MessageType::ConfigureThresholdReq:
        case MessageType::ListFunctionsReq:
        case MessageType::CallFunctionReq:
        case MessageType::CreateInputStreamReq:
        case MessageType::CloseInputStreamReq:
        case MessageType::RegisterFunctionsReq:
            return true;
        default:
            return false;
    }
}

/**Response types carrying the echoed request id when correlation is
 * negotiated.  InvokeExResp is excluded (native inline id at the same
 * wire position). */
inline constexpr bool isCorrelatedResponseType(uint8_t type) {
    switch (static_cast<MessageType>(type)) {
        case MessageType::ListParamsResp:
        case MessageType::ConfigureAck:
        case MessageType::Error:
        case MessageType::GetMetadataResp:
        case MessageType::SetParameterResp:
        case MessageType::PongResp:
        case MessageType::SubscribeLogResp:
        case MessageType::UnsubscribeLogResp:
        case MessageType::ListSignalsResp:
        case MessageType::GetParamResp:
        case MessageType::GetSignalResp:
        case MessageType::SnapshotParamsResp:
        case MessageType::SnapshotSignalsResp:
        case MessageType::ConfigureDatalogResp:
        case MessageType::DatalogStatusResp:
        case MessageType::ConfigureThresholdResp:
        case MessageType::ListFunctionsResp:
        case MessageType::CallFunctionResp:
        case MessageType::CreateInputStreamResp:
        case MessageType::CloseInputStreamResp:
        case MessageType::RegisterFunctionsResp:
            return true;
        default:
            return false;
    }
}

// ---------------------------------------------------------------------------
// Value type identifiers
// ---------------------------------------------------------------------------
/**
 * @brief Type tag for values on the wire.
 *
 * Annotates every parameter/signal value so the peer can decode it
 * without schema knowledge. Fixed-width scalars carry a canonical byte
 * size (see valueTypeSize()); variable-length types (strings, binary,
 * enums, varints, structs, arrays) are length-prefixed instead —
 * isVariableLength() classifies them.
 */
enum class ValueType : uint8_t {
    /**
     * No type — used as the "not specified" sentinel in type-union
     * fields (element_type of non-array entries, the value_type slot of
     * schema-typed descriptors). Never a valid entry type.
     */
    None    = 0,
    U8      = 1,
    U16     = 2,
    U32     = 3,
    U64     = 4,
    I8      = 5,
    I16     = 6,
    I32     = 7,
    I64     = 8,
    F32     = 9,
    F64     = 10,
    Bool    = 11,
    String  = 12,
    Binary  = 13,
    IPv4    = 14,
    IPv6    = 15,
    MAC     = 16,
    Enum    = 17,
    UVarint = 18,
    IVarint = 19,
    Struct  = 20, /**< Tether extension: composite binary struct */
    Array   = 21, /**< Length-prefixed sequence of values */
    Stream  = 22, /**< U32 stream handle */
    /**
     * Fixed-capacity string: exactly `SchemaNode::fixedCount` bytes on the
     * schema-value wire, content at offset 0, NUL-padded. Keeps the
     * containing struct's fields at fixed offsets (SchemaLayout.hpp).
     * In the flat v4 param namespace it is treated as variable-length
     * (capacity is schema-side metadata, unavailable there).
     */
    FixedString = 23,
};

/**
 * @brief Whether a ValueType is length-prefixed on the wire.
 *
 * Variable-length types (String, Binary, Enum, UVarint, IVarint, Struct,
 * Array, FixedString) carry no canonical byte size — each occurrence is
 * preceded by a length field. FixedString is classed as variable-length
 * here because its capacity lives in schema metadata, not in the value
 * itself.
 *
 * @param t  ValueType to classify.
 * @return true if the type is length-prefixed; false for fixed-width
 *         scalars.
 */
inline constexpr bool isVariableLength(ValueType t) {
    return t == ValueType::String || t == ValueType::Binary ||
           t == ValueType::Enum || t == ValueType::UVarint ||
           t == ValueType::IVarint || t == ValueType::Struct ||
           t == ValueType::Array || t == ValueType::FixedString;
}

/**
 * @brief Canonical wire size of a fixed-size ValueType.
 *
 * @param t  ValueType to size.
 * @return Byte count for fixed-width types (1–16 depending on type),
 *         or 0 for variable-length types and unrecognized tags — always
 *         pair with isVariableLength() to distinguish "variable" from
 *         "unknown".
 */
inline constexpr uint8_t valueTypeSize(ValueType t) {
    switch (t) {
        case ValueType::U8:   case ValueType::I8:  case ValueType::Bool: return 1;
        case ValueType::U16:  case ValueType::I16:  return 2;
        case ValueType::U32:  case ValueType::I32:  case ValueType::F32: return 4;
        case ValueType::U64:  case ValueType::I64:  case ValueType::F64: return 8;
        case ValueType::IPv4: return 4;
        case ValueType::IPv6: return 16;
        case ValueType::MAC: return 6;
        case ValueType::String: case ValueType::Binary: case ValueType::Enum:
            case ValueType::UVarint: case ValueType::IVarint: case ValueType::Struct:
            case ValueType::Array: return 0;
            case ValueType::Stream: return 4;
        default: return 0;
    }
}

// ---------------------------------------------------------------------------
// Entry kind (parameter vs signal)
// ---------------------------------------------------------------------------
enum class EntryKind : uint8_t {
    Parameter = 0,
    Signal    = 1,
    Function  = 2,
};

// ---------------------------------------------------------------------------
// Entry type tag (how an entry's type is described on the wire)
// ---------------------------------------------------------------------------
/**
 * @brief Discriminant for the type union in catalog/stream/snapshot
 * descriptors.
 *
 * Every entry describes its value type one of two ways:
 *  - `Schema`: the entry is schema-typed. `schema_slot` resolves against
 *    the negotiated manifest/graph and is authoritative; the flat
 *    `value_type`/`value_size`/`max_value_size` fields are 0.
 *  - `Flat`: the entry carries a plain `ValueType`. `value_type`,
 *    `value_size` and `max_value_size` are authoritative and
 *    `schema_slot` is 0. Flat values use the flat encodings (scalars
 *    fixed-width LE, variable types varint-length-prefixed).
 *
 * This makes schema_slot=0 unambiguous: a flat entry in a mixed catalog
 * can no longer be mistaken for the schema at manifest slot 0.
 */
enum class EntryTypeTag : uint8_t {
    Schema = 0, /**< schema_slot is authoritative */
    Flat   = 1, /**< value_type/value_size are authoritative */
};

// ---------------------------------------------------------------------------
// Stream trigger modes
// ---------------------------------------------------------------------------
/**
 * @brief How a stream decides when to emit a sample.
 *
 * Time mode produces periodic samples at the configured interval;
 * OnChange emits only when a designated trigger entry's value changes —
 * used to build event-driven streams without host polling.
 */
enum class TriggerMode : uint8_t {
    Time     = 0, /**< Periodic sampling at interval_ms on the wire */
    OnChange = 1, /**< Trigger when the configured trigger entry changes */
};

// ---------------------------------------------------------------------------
// Log streaming
// ---------------------------------------------------------------------------
enum class LogSeverity : uint8_t {
    Trace = 0,
    Debug = 1,
    Info = 2,
    Warn = 3,
    Error = 4,
    Critical = 5,
};

/**A ParameterStream-compatible log subscription. */
struct LogSubscription {
    uint32_t id = 0;
    LogSeverity minSeverity = LogSeverity::Trace;
    std::string componentFilter;
    std::string messageFilter;
    std::string locationFilter;
};

/**A log record delivered to matching subscriptions. */
struct LogRecord {
    uint64_t timestampUs = 0;
    LogSeverity severity = LogSeverity::Info;
    std::string component;
    std::string message;
    std::string location;
};

#if TETHER_IO_STREAM_FILTERS_ENABLED
enum class FilterPropertyErrorType : uint8_t {
    ParameterUnknown = 0,
    NotImplemented = 1,
    WrongDataType = 2,
    OutsideRange = 3,
    InvalidValue = 4,
    Other = 5,
    None = 6,
};

struct FilterPropertyValue {
    uint32_t schemaEpoch = 0;
    uint32_t schemaSlot = 0;
    std::array<uint8_t, 16> schemaKey{};
    std::vector<uint8_t> data;
};

struct FilterProperty {
    std::string name;
    FilterPropertyValue value;
};

struct FilterPropertyDef {
    std::string name;
    std::array<uint8_t, 16> schemaKey{};
    bool implemented = true;
};

class StreamFilterSchema {
public:
    void defineProperty(FilterPropertyDef definition);

    struct Result {
        bool ok = false;
        FilterPropertyErrorType errorType = FilterPropertyErrorType::Other;
        std::string message;
    };

    Result validate(const FilterProperty& property) const;
    bool empty() const;

private:
    std::map<std::string, FilterPropertyDef> definitions_;
};
#endif // TETHER_IO_STREAM_FILTERS_ENABLED

// ---------------------------------------------------------------------------
// Threshold types for change detection / skip filtering
// ---------------------------------------------------------------------------
/**
 * @brief Change-detection rule kind for threshold-filtered streams.
 *
 * Selects how ThresholdFilter decides whether a value change is
 * significant enough to transmit: none (always), absolute delta,
 * relative delta, or a named custom evaluator with its own config
 * primitives.
 */
enum class ThresholdType : uint8_t {
    None     = 0, /**< No threshold — always send */
    Absolute = 1, /**< Send when |new − old| > threshold */
    Relative = 2, /**< Send when |new − old| / |old| > threshold */
    Custom   = 3, /**< Implementation-defined logic (name + config primitives) */
};

// ---------------------------------------------------------------------------
// Datalogging state
// ---------------------------------------------------------------------------
enum class DatalogState : uint8_t {
    Idle      = 0,
    Recording = 1,
    Stopped   = 2,
    Error     = 3,
};

// ---------------------------------------------------------------------------
// Error codes (used in Error messages)
// ---------------------------------------------------------------------------
/**
 * @brief Error codes carried in Error messages.
 *
 * uint32_t wire field identifying why a request failed — protocol-level
 * problems (malformed frames, unknown types/IDs) and request-level
 * failures (stream state, capacity). InvalidParameterId aliases
 * InvalidId for readability at param-handling call sites.
 */
enum class ErrorCode : uint32_t {
    None                = 0,
    InvalidMessage      = 1,
    UnknownMessageType  = 2,
    InvalidId           = 3,
    InvalidParameterId  = InvalidId,
    StreamNotConfigured = 4,
    AlreadyStreaming     = 5,
    NotStreaming         = 6,
    TooManyEntries      = 7,
    TooManyParameters   = TooManyEntries,
    InternalError       = 8,
    NotWritable         = 9,
    FeatureNotSupported = 10,
    DatalogError        = 11,
    ThresholdError      = 12,
    FunctionInvocationError = 13,
    ResourceBusy        = 14,
    Timeout             = 15, /**< Locally generated when an InvokeEx deadline expires */
};

// ---------------------------------------------------------------------------
// Entry flags
// ---------------------------------------------------------------------------
namespace EntryFlags {
    inline constexpr uint8_t Readable      = 0x01;
    inline constexpr uint8_t Writable      = 0x02;
    inline constexpr uint8_t VariableLen   = 0x04;
    inline constexpr uint8_t HasEnum       = 0x10;
    /**
     * Entry must not be polled by a configured stream (e.g. SDO-backed
     * reads whose cost is a mailbox round-trip, not a memory read).
     * buildCollectPlan resolves such entries out of the collect plan.
     */
    inline constexpr uint8_t NoStream      = 0x20;
} // namespace EntryFlags

// ---------------------------------------------------------------------------
// Varint encoding / decoding (protobuf-style, 7-bit groups, LSB first)
// ---------------------------------------------------------------------------

inline constexpr size_t MAX_VARINT_SIZE = 5;
inline constexpr size_t MAX_MESSAGE_SIZE = TETHER_IO_MAX_MESSAGE_SIZE;
inline constexpr size_t MAX_STRING_SIZE = UINT16_MAX;
inline constexpr size_t MAX_VARIABLE_VALUE_SIZE = TETHER_IO_MAX_MESSAGE_SIZE;
inline constexpr uint32_t MAX_COLLECTION_COUNT = 1'000'000;
/**Bound on outstanding InvokeEx calls per session; callPeer fails past it. */
inline constexpr size_t MAX_PENDING_INVOKES = TETHER_IO_MAX_PENDING_INVOKES;

inline uint32_t zigzagEncode32(int32_t value) {
    return (static_cast<uint32_t>(value) << 1) ^
           static_cast<uint32_t>(value >> 31);
}

inline int32_t zigzagDecode32(uint32_t value) {
    return static_cast<int32_t>((value >> 1) ^ -(value & 1));
}

inline uint64_t zigzagEncode64(int64_t value) {
    return (static_cast<uint64_t>(value) << 1) ^
           static_cast<uint64_t>(value >> 63);
}

inline int64_t zigzagDecode64(uint64_t value) {
    return static_cast<int64_t>((value >> 1) ^ -(value & 1));
}

/**
 * @brief Encode a uint32_t as a base-128 varint.
 *
 * Little-endian 7-bit groups, MSB continuation flag — the standard
 * protobuf-style encoding, max 5 bytes for a 32-bit value.
 *
 * @param buf    Output buffer.
 * @param cap    Capacity of @p buf in bytes.
 * @param value  Value to encode.
 * @return Bytes written (1–5); 0 if @p cap is too small — nothing
 *         meaningful is left in @p buf in that case.
 */
inline size_t encodeVarint(uint8_t* buf, size_t cap, uint32_t value) {
    size_t pos = 0;
    while (value >= 0x80) {
        if (pos >= cap) return 0;
        buf[pos++] = static_cast<uint8_t>(value & 0x7F) | 0x80;
        value >>= 7;
    }
    if (pos >= cap) return 0;
    buf[pos++] = static_cast<uint8_t>(value);
    return pos;
}

/**
 * @brief Decode a base-128 varint.
 *
 * Inverse of encodeVarint(). Rejects encodings that run past the buffer,
 * use more than 5 bytes, or overflow a uint32_t (fifth byte carrying
 * bits above bit 31).
 *
 * @param buf    Input buffer containing the varint.
 * @param len    Readable bytes in @p buf.
 * @param value  [out] Decoded value; set to 0 on entry and only
 *               meaningful when the return is non-zero.
 * @return Bytes consumed (1–5); 0 on truncated input, overlong
 *         encoding, or value overflow.
 */
inline size_t decodeVarint(const uint8_t* buf, size_t len, uint32_t& value) {
    value = 0;
    uint32_t shift = 0;
    for (size_t i = 0; i < len && i < 5; ++i) {
        if (i == 4 && (buf[i] & 0x7F) > 0x0F) return 0;
        value |= static_cast<uint32_t>(buf[i] & 0x7F) << shift;
        shift += 7;
        if ((buf[i] & 0x80) == 0) return i + 1;
    }
    return 0;
}

// ---------------------------------------------------------------------------
// Lightweight binary buffer writer (no allocation, bounds-checked)
// ---------------------------------------------------------------------------
struct BufWriter {
    uint8_t* buf;
    size_t   pos;
    size_t   cap;
    bool     overflow;

    BufWriter(uint8_t* b, size_t c) : buf(b), pos(0), cap(c), overflow(false) {}

    bool ok() const { return !overflow; }

    void putU8(uint8_t v) {
        if (pos >= cap) { overflow = true; return; }
        buf[pos++] = v;
    }
    void putU16(uint16_t v) {
        if (pos > cap || 2 > cap - pos) { overflow = true; return; }
        buf[pos++] = static_cast<uint8_t>(v);
        buf[pos++] = static_cast<uint8_t>(v >> 8);
    }
    void putU32(uint32_t v) {
        if (pos > cap || 4 > cap - pos) { overflow = true; return; }
        for (unsigned i = 0; i < 4; ++i) buf[pos++] = static_cast<uint8_t>(v >> (8 * i));
    }
    void putU64(uint64_t v) {
        if (pos > cap || 8 > cap - pos) { overflow = true; return; }
        for (unsigned i = 0; i < 8; ++i) buf[pos++] = static_cast<uint8_t>(v >> (8 * i));
    }
    void putI32(int32_t v) {
        uint32_t u;
        std::memcpy(&u, &v, 4);
        putU32(u);
    }
    void putF32(float v) {
        uint32_t u;
        std::memcpy(&u, &v, 4);
        putU32(u);
    }
    void putF64(double v) {
        uint64_t u;
        std::memcpy(&u, &v, 8);
        putU64(u);
    }
    void putBytes(const void* d, size_t n) {
        if (n != 0 && d == nullptr) { overflow = true; return; }
        if (pos > cap || n > cap - pos) { overflow = true; return; }
        std::memcpy(buf + pos, d, n); pos += n;
    }
    /**Write a length-prefixed string (uint16_t length + bytes) */
    void putStr16(const char* s, size_t len) {
        if (len > UINT16_MAX) { overflow = true; return; }
        putU16(static_cast<uint16_t>(len));
        putBytes(s, len);
    }
    /**Write a varint-encoded uint32_t. */
    void putVarint(uint32_t v) {
        uint8_t tmp[MAX_VARINT_SIZE];
        size_t n = encodeVarint(tmp, sizeof(tmp), v);
        if (n == 0) { overflow = true; return; }
        putBytes(tmp, n);
    }
};

// ---------------------------------------------------------------------------
// Lightweight binary buffer reader (bounds-checked)
// ---------------------------------------------------------------------------
struct BufReader {
    const uint8_t* buf;
    size_t         pos;
    size_t         len;
    bool           error;

    BufReader(const uint8_t* b, size_t l) : buf(b), pos(0), len(l), error(false) {}

    bool ok() const { return !error; }
    size_t remaining() const { return (pos <= len) ? (len - pos) : 0; }

    uint8_t getU8() {
        if (pos >= len) { error = true; return 0; }
        return buf[pos++];
    }
    uint16_t getU16() {
        if (pos > len || 2 > len - pos) { error = true; return 0; }
        uint16_t v = static_cast<uint16_t>(buf[pos]) |
                     (static_cast<uint16_t>(buf[pos + 1]) << 8);
        pos += 2; return v;
    }
    uint32_t getU32() {
        if (pos > len || 4 > len - pos) { error = true; return 0; }
        uint32_t v = 0;
        for (unsigned i = 0; i < 4; ++i) v |= static_cast<uint32_t>(buf[pos + i]) << (8 * i);
        pos += 4; return v;
    }
    uint64_t getU64() {
        if (pos > len || 8 > len - pos) { error = true; return 0; }
        uint64_t v = 0;
        for (unsigned i = 0; i < 8; ++i) v |= static_cast<uint64_t>(buf[pos + i]) << (8 * i);
        pos += 8; return v;
    }
    int32_t getI32() {
        uint32_t u = getU32();
        int32_t v;
        std::memcpy(&v, &u, 4);
        return v;
    }
    float getF32() {
        uint32_t u = getU32();
        float v;
        std::memcpy(&v, &u, 4);
        return v;
    }
    double getF64() {
        uint64_t u = getU64();
        double v;
        std::memcpy(&v, &u, 8);
        return v;
    }
    const uint8_t* getBytes(size_t n) {
        if (pos > len || n > len - pos) { error = true; return nullptr; }
        const uint8_t* p = buf + pos; pos += n; return p;
    }
    bool skip(size_t n) {
        if (pos > len || n > len - pos) { error = true; return false; }
        pos += n; return true;
    }
    uint32_t getVarint() {
        uint32_t value = 0;
        uint32_t shift = 0;
        for (int i = 0; i < 5; ++i) {
            uint8_t b = getU8();
            if (error) return 0;
            if (i == 4 && (b & 0x7F) > 0x0F) { error = true; return 0; }
            value |= static_cast<uint32_t>(b & 0x7F) << shift;
            shift += 7;
            if ((b & 0x80) == 0) return value;
        }
        error = true;
        return 0;
    }
};

}} // namespace tether::io
