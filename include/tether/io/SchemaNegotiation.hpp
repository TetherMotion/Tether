#pragma once

#include "tether/io/SchemaCatalog.hpp"
#include "tether/io/SchemaWire.hpp"

#include <string>
#include <vector>

namespace tether::io {

inline constexpr uint8_t SCHEMA_PROTOCOL_VERSION = 6;

// ---------------------------------------------------------------------------
// encoding_features bits (ClientHello advertises support; ServerHello returns
// the negotiated intersection = features supported by BOTH sides).
// ---------------------------------------------------------------------------
/**
 * Catalog descriptors (param/signal descriptors, ConfigureAck layout
 * entries, snapshot values) carry the entry type union:
 * [type_tag U8][schema_slot U32][value_type U8][element_type U8]
 * [value_size U8][max_value_size U16]. When this bit is not negotiated,
 * the legacy V6 layout is used instead ([schema_slot U32] only — flat
 * entries are then indistinguishable from manifest slot 0).
 */
inline constexpr uint32_t ENCODING_FEATURE_TYPED_DESCRIPTORS = 0x01;

/**
 * Request/response correlation: when negotiated, every request type
 * classified by isCorrelatedRequestType() carries a little-endian u64
 * request id directly after the type byte and the matching response
 * (including Error; id 0 = unsolicited) echoes it at the same position.
 * InvokeEx already carries its id there natively.  This is a wire-visible
 * encoding change gated on the negotiated intersection, so mixed peers
 * keep the legacy V6 layout byte-identically.  Protocol version stays 6.
 */
inline constexpr uint32_t ENCODING_FEATURE_REQUEST_CORRELATION = 0x02;

/**
 * Microsecond-resolution stream intervals: when negotiated,
 * ConfigureStreamReq interval values with the high bit set are
 * interpreted as microseconds (`interval & 0x7fffffff`); plain values
 * remain milliseconds.  The high-bit encoding itself is backwards
 * compatible on the wire (pre-extension peers never produce it), but a
 * client must only emit it when the server advertised this bit —
 * otherwise the server misreads the value as a huge millisecond
 * interval and the stream effectively stalls without any error.
 */
inline constexpr uint32_t ENCODING_FEATURE_STREAM_INTERVAL_US = 0x04;

/**
 * Peer identification: when negotiated, the client sends a ClientIdentify
 * message (self-declared name/version) right after SchemaCommit and the
 * server sends a ServerInfo message (name/version/connection type) once
 * the schema commit completes.  Both are fire-and-forget pushes carrying
 * informational strings only — successors of the v5 FeatureExchange
 * `server_name`/`connection_type` keys.  Gating on the negotiated bit
 * means pre-extension peers never see these frames at all.
 */
inline constexpr uint32_t ENCODING_FEATURE_IDENTIFICATION = 0x08;

/**All encoding feature bits this implementation supports. */
inline constexpr uint32_t ENCODING_FEATURE_ALL =
    ENCODING_FEATURE_TYPED_DESCRIPTORS | ENCODING_FEATURE_REQUEST_CORRELATION |
    ENCODING_FEATURE_STREAM_INTERVAL_US | ENCODING_FEATURE_IDENTIFICATION;

enum class SchemaRejectCode : uint8_t {
    UnsupportedVersion = 1,
    LimitMismatch = 2,
    InvalidManifest = 3,
    InvalidDefinition = 4,
    MissingDependency = 5,
    DigestMismatch = 6,
};

struct SchemaNegotiationLimits {
    uint32_t maxMessageBytes = 1 << 20;
    uint32_t maxDescriptorBytes = 1 << 16;
    uint32_t maxDefinitions = 1024;
    uint32_t maxValueBytes = 1 << 20;
    uint32_t maxValueDepth = 32;
    uint32_t maxCollectionEntries = 1'000'000;
};

struct ClientHelloV6 {
    uint8_t minVersion = SCHEMA_PROTOCOL_VERSION;
    uint8_t maxVersion = SCHEMA_PROTOCOL_VERSION;
    uint32_t encodingFeatures = 0;
    SchemaNegotiationLimits limits;
    std::vector<SchemaManifestEntry> cachedSchemas;
};

struct ServerHelloV6 {
    uint8_t selectedVersion = SCHEMA_PROTOCOL_VERSION;
    /**Negotiated feature set: intersection of the client's advertised
     * bits and the server's supported bits. */
    uint32_t encodingFeatures = 0;
    SchemaNegotiationLimits limits;
    SchemaEpoch epoch = 0;
    std::vector<SchemaManifestEntry> schemas;
};

struct SchemaRequestV6 {
    SchemaEpoch epoch = 0;
    std::vector<SchemaRef> definitions;
};

struct SchemaDefinitionV6 {
    SchemaEpoch epoch = 0;
    SchemaNode node;
};

struct SchemaCommitV6 {
    SchemaEpoch epoch = 0;
};

struct SchemaRejectV6 {
    SchemaRejectCode code = SchemaRejectCode::InvalidDefinition;
    std::string message;
};

struct SchemaUpdateV6 {
    SchemaEpoch epoch = 0;
    std::vector<SchemaManifestEntry> schemas;
};

namespace schema_negotiation_detail {
inline void putLimits(BufWriter& writer, const SchemaNegotiationLimits& limits) {
    writer.putU32(limits.maxMessageBytes);
    writer.putU32(limits.maxDescriptorBytes);
    writer.putU32(limits.maxDefinitions);
    writer.putU32(limits.maxValueBytes);
    writer.putU32(limits.maxValueDepth);
    writer.putU32(limits.maxCollectionEntries);
}

inline SchemaNegotiationLimits getLimits(BufReader& reader) {
    return {
        reader.getU32(), reader.getU32(), reader.getU32(),
        reader.getU32(), reader.getU32(), reader.getU32()
    };
}

inline void putManifestEntry(BufWriter& writer, const SchemaManifestEntry& entry) {
    schema_wire_detail::putKey(writer, entry.ref.key);
    schema_wire_detail::putDigest(writer, entry.ref.digest);
    writer.putU32(entry.revision);
}

inline bool getManifestEntry(BufReader& reader, SchemaManifestEntry& entry) {
    return schema_wire_detail::getKey(reader, entry.ref.key) &&
           schema_wire_detail::getDigest(reader, entry.ref.digest) &&
           (entry.revision = reader.getU32(), reader.ok());
}

inline void putManifest(BufWriter& writer, const std::vector<SchemaManifestEntry>& manifest) {
    writer.putU32(static_cast<uint32_t>(manifest.size()));
    for (const auto& entry : manifest) putManifestEntry(writer, entry);
}

inline bool getManifest(BufReader& reader, std::vector<SchemaManifestEntry>& manifest,
                        uint32_t maxEntries) {
    const uint32_t count = reader.getU32();
    if (!reader.ok() || count > maxEntries) return false;
    manifest.resize(count);
    for (auto& entry : manifest) {
        if (!getManifestEntry(reader, entry)) return false;
    }
    return true;
}
} // namespace schema_negotiation_detail

inline void encodeClientHelloV6(BufWriter& writer, const ClientHelloV6& hello) {
    using namespace schema_negotiation_detail;
    writer.putU8(hello.minVersion);
    writer.putU8(hello.maxVersion);
    writer.putU32(hello.encodingFeatures);
    putLimits(writer, hello.limits);
    putManifest(writer, hello.cachedSchemas);
}

inline bool decodeClientHelloV6(BufReader& reader, ClientHelloV6& hello,
                                uint32_t maxManifestEntries = 1024) {
    using namespace schema_negotiation_detail;
    ClientHelloV6 decoded;
    decoded.minVersion = reader.getU8();
    decoded.maxVersion = reader.getU8();
    decoded.encodingFeatures = reader.getU32();
    decoded.limits = getLimits(reader);
    if (!getManifest(reader, decoded.cachedSchemas, maxManifestEntries)) return false;
    hello = std::move(decoded);
    return reader.ok();
}

inline void encodeServerHelloV6(BufWriter& writer, const ServerHelloV6& hello) {
    using namespace schema_negotiation_detail;
    writer.putU8(hello.selectedVersion);
    writer.putU32(hello.encodingFeatures);
    putLimits(writer, hello.limits);
    writer.putU32(hello.epoch);
    putManifest(writer, hello.schemas);
}

inline bool decodeServerHelloV6(BufReader& reader, ServerHelloV6& hello,
                                uint32_t maxManifestEntries = 1024) {
    using namespace schema_negotiation_detail;
    ServerHelloV6 decoded;
    decoded.selectedVersion = reader.getU8();
    decoded.encodingFeatures = reader.getU32();
    decoded.limits = getLimits(reader);
    decoded.epoch = reader.getU32();
    if (!getManifest(reader, decoded.schemas, maxManifestEntries)) return false;
    hello = std::move(decoded);
    return reader.ok();
}

inline void encodeSchemaRequestV6(BufWriter& writer, const SchemaRequestV6& request) {
    writer.putU32(request.epoch);
    writer.putU32(static_cast<uint32_t>(request.definitions.size()));
    for (const auto& ref : request.definitions) schema_wire_detail::putRef(writer, ref);
}

inline bool decodeSchemaRequestV6(BufReader& reader, SchemaRequestV6& request,
                                  uint32_t maxDefinitions = 1024) {
    SchemaRequestV6 decoded;
    decoded.epoch = reader.getU32();
    const uint32_t count = reader.getU32();
    if (!reader.ok() || count > maxDefinitions) return false;
    decoded.definitions.resize(count);
    for (auto& ref : decoded.definitions) {
        if (!schema_wire_detail::getRef(reader, ref)) return false;
    }
    request = std::move(decoded);
    return reader.ok();
}

inline void encodeSchemaDefinitionV6(BufWriter& writer,
                                     const SchemaDefinitionV6& definition) {
    writer.putU32(definition.epoch);
    encodeSchemaDefinition(writer, definition.node);
}

inline bool decodeSchemaDefinitionV6(BufReader& reader,
                                     SchemaDefinitionV6& definition,
                                     const SchemaLimits& limits = {}) {
    SchemaDefinitionV6 decoded;
    decoded.epoch = reader.getU32();
    if (!reader.ok() || !decodeSchemaDefinition(reader, decoded.node, limits)) return false;
    definition = std::move(decoded);
    return reader.ok();
}

inline void encodeSchemaCommitV6(BufWriter& writer, const SchemaCommitV6& commit) {
    writer.putU32(commit.epoch);
}

inline bool decodeSchemaCommitV6(BufReader& reader, SchemaCommitV6& commit) {
    SchemaCommitV6 decoded{reader.getU32()};
    if (!reader.ok()) return false;
    commit = decoded;
    return true;
}

inline void encodeSchemaUpdateV6(BufWriter& writer, const SchemaUpdateV6& update) {
    writer.putU32(update.epoch);
    schema_negotiation_detail::putManifest(writer, update.schemas);
}

inline bool decodeSchemaUpdateV6(BufReader& reader, SchemaUpdateV6& update,
                                 uint32_t maxManifestEntries = 1024) {
    SchemaUpdateV6 decoded;
    decoded.epoch = reader.getU32();
    if (!reader.ok() ||
        !schema_negotiation_detail::getManifest(reader, decoded.schemas, maxManifestEntries)) {
        return false;
    }
    update = std::move(decoded);
    return reader.ok();
}

inline void encodeSchemaRejectV6(BufWriter& writer, const SchemaRejectV6& reject) {
    writer.putU8(static_cast<uint8_t>(reject.code));
    schema_wire_detail::putString(writer, reject.message);
}

inline bool decodeSchemaRejectV6(BufReader& reader, SchemaRejectV6& reject,
                                 uint32_t maxMessageBytes = 4096) {
    SchemaRejectV6 decoded;
    decoded.code = static_cast<SchemaRejectCode>(reader.getU8());
    if (!schema_wire_detail::getString(reader, decoded.message, maxMessageBytes)) return false;
    reject = std::move(decoded);
    return reader.ok();
}

} // namespace tether::io
