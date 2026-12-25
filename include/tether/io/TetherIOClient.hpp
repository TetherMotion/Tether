/**
 * @file TetherIOClient.hpp
 * @brief C++ client for the Tether IO binary protocol (Framing::None).
 *
 * Provides typed request/response methods for all Tether IO protocol
 * functions. Works with any ITransport that supports receiveMessage()
 * (e.g. WebSocket, MessagePipeTransport).
 *
 * Usage:
 *   auto [client, server] = MessagePipeTransport::create();
 *   TetherIOClient ioClient(std::move(client));
 *   auto params = ioClient.listParams(0, 1000);
 *   ioClient.setParam(1, someValue);
 *   ioClient.configureStream({10, 11}, 10, 1);
 *   ioClient.startStream();
 *   // ... receive StreamData via stream callback ...
 *   ioClient.stopStream();
 */
#pragma once

#include "tether/io/Protocol.hpp"
#include "tether/io/Transport.hpp"
#include "tether/io/Registry.hpp"
#if TETHER_IO_FUNCTIONS_ENABLED
#include "tether/io/Function.hpp"
#endif
#include "tether/io/SchemaCatalog.hpp"
#include "tether/io/SchemaNegotiation.hpp"
#if TETHER_IO_SCHEMA_ENABLED
#include "tether/io/SchemaValue.hpp"
#endif

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>
#include <expected>
#include <variant>

namespace tether { namespace io {

/**Catalog entry returned by listParams / listSignals. */
struct ClientCatalogEntry {
    uint64_t id = 0;
    uint64_t schemaEpoch = 0;
    /**
     * How this entry's type is described: Schema — schemaSlot is
     * authoritative (resolve via the negotiated graph); Flat — type/
     * valueSize/maxValueSize are authoritative and schemaSlot is 0.
     */
    EntryTypeTag typeTag = EntryTypeTag::Schema;
    uint32_t schemaSlot = 0;
    /**Flat entries only: the entry's ValueType. */
    ValueType type = ValueType::F64;
    /**Flat entries only: element type when type == Array (None otherwise). */
    ValueType elementType = ValueType::None;
    /**Flat entries only: canonical byte size (0 = variable-length). */
    uint8_t valueSize = 0;
    /**Flat entries only: byte cap for variable-length values (0 = fixed). */
    uint16_t maxValueSize = 0;
    uint32_t flags = 0;
    std::string name;
    std::string description;
    std::string group;

    bool schemaTyped() const { return typeTag == EntryTypeTag::Schema; }
    bool flat() const { return typeTag == EntryTypeTag::Flat; }
};

#if TETHER_IO_FUNCTIONS_ENABLED
/**Function parameter descriptor. */
struct ClientFunctionParam {
    uint32_t key = 0;
    std::string name;
    std::string description;
    ValueType type = ValueType::F64;
    uint32_t schemaSlot = 0;
    uint32_t flags = 0;
    uint32_t maxValueSize = 0;
    bool hasDefault = false;
    std::vector<uint8_t> defaultValue;
};

/**Function entry returned by listFunctions. */
struct ClientFunctionEntry {
    uint64_t id = 0;
    uint64_t schemaEpoch = 0;
    std::string name;
    std::string description;
    std::string group;
    std::vector<ClientFunctionParam> parameters;
    bool hasReturnValue = false;
    ValueType returnType = ValueType::F64;
    uint32_t returnSchemaSlot = 0;
};
#endif // TETHER_IO_FUNCTIONS_ENABLED

#if TETHER_IO_STREAMING_ENABLED
/**Stream layout entry from ConfigureStreamAck. */
struct ClientStreamLayoutEntry {
    uint64_t id = 0;
    uint64_t schemaEpoch = 0;
    /**Schema — schemaSlot is authoritative; Flat — type/valueSize are. */
    EntryTypeTag typeTag = EntryTypeTag::Schema;
    uint32_t schemaSlot = 0;
    /**Flat entries only: the entry's ValueType. */
    ValueType type = ValueType::F64;
    /**Flat entries only: element type when type == Array. */
    ValueType elementType = ValueType::None;
    uint8_t valueSize = 0;

    bool schemaTyped() const { return typeTag == EntryTypeTag::Schema; }
};

/**A single stream data row. */
struct ClientStreamRow {
    uint32_t specId = 0;
    uint64_t timestampUs = 0;
    std::vector<std::vector<uint8_t>> values;
};
#endif // TETHER_IO_STREAMING_ENABLED

#if TETHER_IO_METADATA_ENABLED
/**Metadata key-value pair. */
struct ClientMetadata {
    std::string key;
    std::string value;
};
#endif

#if TETHER_IO_SNAPSHOTS_ENABLED
/**Snapshot value entry. */
struct ClientSnapshotValue {
    uint64_t id = 0;
    uint64_t schemaEpoch = 0;
    /**Schema — schemaSlot is authoritative; Flat — type/valueSize are. */
    EntryTypeTag typeTag = EntryTypeTag::Schema;
    uint32_t schemaSlot = 0;
    /**Flat entries only: the entry's ValueType. */
    ValueType type = ValueType::F64;
    /**Flat entries only: element type when type == Array. */
    ValueType elementType = ValueType::None;
    uint8_t valueSize = 0;
    std::vector<uint8_t> value;

    bool schemaTyped() const { return typeTag == EntryTypeTag::Schema; }
};
#endif

/**Error from the server or client. */
struct ClientError {
    ErrorCode code = ErrorCode::None;
    std::string message;
};

#if TETHER_IO_FUNCTIONS_ENABLED
/**Result of a CallFunction request. */
struct ClientCallResult {
    uint64_t functionId = 0;
    bool success = false;
    uint32_t errorCode = 0;
    std::string errorMessage;
    bool hasReturnValue = false;
    std::vector<uint8_t> returnValue;
};
#endif // TETHER_IO_FUNCTIONS_ENABLED

#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
/**Result of a SubscribeLog request. */
struct ClientLogSubscription {
    uint32_t subscriptionId = 0;
    bool failed = false;
    std::string errorMessage;
};

/**Log record received via LogData. */
struct ClientLogRecord {
    uint8_t severity = 0;
    std::string component;
    std::string message;
    std::string location;
};
#endif // TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED

#if TETHER_IO_STREAMING_ENABLED
/**Stream data callback. */
using StreamDataCallback = std::function<void(const ClientStreamRow&)>;
#endif
#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
/**Log data callback. */
using LogDataCallback = std::function<void(const ClientLogRecord&)>;
#endif

#if TETHER_IO_CATALOG_NOTIFY_ENABLED
/**
 * Fired when the server pushes CatalogChanged (0x2C) — the catalog is
 * stale; call the list/catalog APIs again to refresh.
 */
using CatalogChangedCallback = std::function<void()>;
#endif

#if TETHER_IO_SCHEMA_ENABLED
/**
 * Fired when the server pushes SchemaUpdate (0x56) mid-session — the
 * schema epoch changed; previously negotiated slots are stale.
 */
using SchemaUpdateCallback = std::function<void()>;
#endif

/**
 * Fired for any other unhandled unsolicited message type (async error
 * frames, unknown pushes). Receives the raw type byte + body.
 */
using AsyncMessageCallback =
    std::function<void(uint8_t type, const std::vector<uint8_t>& body)>;

/**
 * @brief Synchronous C++ client for the Tether IO binary protocol.
 *
 * Each request method sends a message and waits for the response with
 * a configurable timeout. StreamData and LogData messages are dispatched
 * to registered callbacks asynchronously (during request waits).
 */
class TetherIOClient {
public:
    /**
     * Construct with a transport (takes ownership).
     * @param transport Transport to the server; the client drives it.
     * @param defaultTimeoutMs Default request timeout [ms].
     * @param encodingFeatures Feature bits advertised in the ClientHello.
     *        0 selects the default set (typed descriptors + request
     *        correlation). Pass a smaller mask (e.g. only
     *        ENCODING_FEATURE_TYPED_DESCRIPTORS) to force the legacy
     *        single-flight behaviour against correlation-capable servers.
     */
    explicit TetherIOClient(std::unique_ptr<ITransport> transport,
                            uint32_t defaultTimeoutMs = 5000,
                            uint32_t encodingFeatures = 0,
                            std::string clientName = {},
                            std::string clientVersion = {});
    ~TetherIOClient();

    TetherIOClient(const TetherIOClient&) = delete;
    TetherIOClient& operator=(const TetherIOClient&) = delete;

    // ---- Connection management ----

    bool isConnected() const;
    void close();

    // ---- Negotiated schema state (populated during construction) ----

    /**
     * Schema epoch committed during the V6 bootstrap (0 = not negotiated).
     * @return Negotiated schema epoch.
     */
    uint64_t schemaEpoch() const { return schemaEpoch_; }
#if TETHER_IO_SCHEMA_ENABLED
    /**
     * Schema graph fetched during bootstrap; empty when the server
     * advertised no schemas. All V6 value decoding goes through this.
     * @return Negotiated schema graph.
     */
    const SchemaGraph& schemaGraph() const { return schemaGraph_; }
    /**
     * Server-advertised manifest in slot order (slot == index).
     * @return Manifest entries; slot number equals the vector index.
     */
    const std::vector<SchemaManifestEntry>& schemaManifest() const {
        return manifest_;
    }
#endif // TETHER_IO_SCHEMA_ENABLED
    /**
     * Negotiated protocol limits from ServerHello.
     * @return Limits the client must respect (max message size, counts, ...).
     */
    const SchemaNegotiationLimits& serverLimits() const { return serverLimits_; }
    /**
     * Negotiated encoding feature bits from ServerHello.
     * @return Feature bitmask supported by both sides.
     */
    uint32_t negotiatedFeatures() const { return negotiatedFeatures_; }

    /**
     * Self-declared identification of the connected server, announced in
     * its ServerInfo push (ENCODING_FEATURE_IDENTIFICATION).  Empty until
     * the frame has been received and pumped — typically after the first
     * request or receiveMessage() call — and always empty against
     * pre-feature servers.
     */
    std::string serverName() const {
        std::lock_guard<std::mutex> lock(serverInfoMutex_);
        return serverName_;
    }
    std::string serverVersion() const {
        std::lock_guard<std::mutex> lock(serverInfoMutex_);
        return serverVersion_;
    }
    std::string serverConnectionType() const {
        std::lock_guard<std::mutex> lock(serverInfoMutex_);
        return serverConnType_;
    }

#if TETHER_IO_SCHEMA_ENABLED
    /**
     * Resolve a wire schema slot to a node in the negotiated graph.
     * Returns nullptr for out-of-range slots or missing definitions.
     * @param slot Wire schema slot.
     * @return Node in the negotiated graph, or nullptr when unresolved.
     */
    const SchemaNode* resolveSchemaSlot(uint32_t slot) const {
        if (slot >= manifest_.size()) return nullptr;
        return schemaGraph_.find(manifest_[slot].ref.key);
    }

    /**
     * Limits for decodeValue(): largest bytes / string field, element count,
     * nesting depth. The default allows 1 MiB per field; a client that
     * receives larger values (e.g. camera images) raises maxBytes once,
     * before it decodes. Not thread-safe against concurrent decodeValue().
     */
    void setValueLimits(const SchemaValueLimits& limits) { valueLimits_ = limits; }
    const SchemaValueLimits& valueLimits() const { return valueLimits_; }

    /**
     * Convenience: decode a raw value against a schema slot.
     * Requires exact consumption of `len` bytes.
     * @param schemaSlot Wire schema slot the value was encoded against.
     * @param data Encoded value bytes.
     * @param len Number of bytes in @p data.
     * @return Decoded value, or an error on schema/length mismatch.
     */
    std::expected<SchemaValue, ClientError>
    decodeValue(uint32_t schemaSlot, const uint8_t* data, size_t len) const {
        const SchemaNode* node = resolveSchemaSlot(schemaSlot);
        if (!node) {
            return std::unexpected(
                ClientError{ErrorCode::InvalidMessage, "unknown schema slot"});
        }
        auto v = decodeSchemaValue(schemaGraph_, *node, data, len, valueLimits_);
        if (!v) {
            return std::unexpected(
                ClientError{ErrorCode::InvalidMessage, v.error()});
        }
        return std::move(*v);
    }
#endif // TETHER_IO_SCHEMA_ENABLED

    // ---- Callbacks ----

#if TETHER_IO_STREAMING_ENABLED
    void setStreamDataCallback(StreamDataCallback cb);
#endif
#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    void setLogDataCallback(LogDataCallback cb);
#endif
#if TETHER_IO_CATALOG_NOTIFY_ENABLED
    void setCatalogChangedCallback(CatalogChangedCallback cb);
#endif
#if TETHER_IO_SCHEMA_ENABLED
    void setSchemaUpdateCallback(SchemaUpdateCallback cb);
#endif
    void setAsyncMessageCallback(AsyncMessageCallback cb);

    // ---- Ping ----

    /**
     * Send PingReq with a nonce, expect PongResp. Returns the echoed nonce.
     * @param nonce Value the server must echo back.
     * @return Echoed nonce, or a transport/protocol error.
     */
    std::expected<uint32_t, ClientError> ping(uint32_t nonce = 0);

    // ---- Catalog: Parameters ----

    /**
     * List parameters starting at offset, up to maxCount entries.
     * @param offset Index of the first entry to return.
     * @param maxCount Maximum entries per response.
     * @return Catalog entries, or an error.
     */
    std::expected<std::vector<ClientCatalogEntry>, ClientError>
    listParams(uint32_t offset = 0, uint32_t maxCount = 1000);

    /**
     * Get a parameter's current value.
     * @param id Parameter ID from the catalog.
     * @return Encoded value bytes, or an error.
     */
    std::expected<std::vector<uint8_t>, ClientError>
    getParam(uint64_t id);

    /**
     * Set a parameter's value (fixed-length).
     * @param id Parameter ID from the catalog.
     * @param value Encoded value bytes.
     * @param valueSize Number of bytes in @p value.
     * @return Empty on success, or an error.
     */
    std::expected<void, ClientError>
    setParam(uint64_t id, const void* value, uint8_t valueSize);

    /**
     * Set a parameter's value (variable-length).
     * @param id Parameter ID from the catalog.
     * @param value Encoded value bytes.
     * @param len Number of bytes in @p value.
     * @return Empty on success, or an error.
     */
    std::expected<void, ClientError>
    setParamVar(uint64_t id, const void* value, size_t len);

    // ---- Catalog: Signals ----

    /**
     * List signals starting at offset, up to maxCount entries.
     * @param offset Index of the first entry to return.
     * @param maxCount Maximum entries per response.
     * @return Catalog entries, or an error.
     */
    std::expected<std::vector<ClientCatalogEntry>, ClientError>
    listSignals(uint32_t offset = 0, uint32_t maxCount = 1000);

    /**
     * Get a signal's current value.
     * @param id Signal ID from the catalog.
     * @return Encoded value bytes, or an error.
     */
    std::expected<std::vector<uint8_t>, ClientError>
    getSignal(uint64_t id);

#if TETHER_IO_METADATA_ENABLED
    // ---- Metadata ----

    /**
     * Get metadata key-value pairs for an entry.
     * @param id Parameter/signal ID from the catalog.
     * @return Metadata pairs, or an error.
     */
    std::expected<std::vector<ClientMetadata>, ClientError>
    getMetadata(uint64_t id);
#endif // TETHER_IO_METADATA_ENABLED

#if TETHER_IO_FUNCTIONS_ENABLED
    // ---- Functions ----

    /**
     * List functions starting at offset, up to maxCount entries.
     * @param offset Index of the first entry to return.
     * @param maxCount Maximum entries per response.
     * @return Function entries, or an error.
     */
    std::expected<std::vector<ClientFunctionEntry>, ClientError>
    listFunctions(uint32_t offset = 0, uint32_t maxCount = 1000);

    /**Call a function by ID with keyed, schema-directed arguments. */
    struct FunctionArg {
        uint32_t position = 0;
        ValueType type = ValueType::F64;
        std::vector<uint8_t> value;
        uint32_t key = 0;
    };
    /**
     * @param functionId Function ID from the catalog.
     * @param args Keyed arguments in wire order.
     * @return Call result, or an error.
     */
    std::expected<ClientCallResult, ClientError>
    callFunction(uint64_t functionId, const std::vector<FunctionArg>& args = {});

    // ---- Peer functions + correlated invocation ----

    /**
     * Host local functions and publish their catalog to the server
     * (RegisterFunctionsReq).  Entries are stored for the lifetime of the
     * connection and dispatched when InvokeExReq arrives; each entry must
     * satisfy FunctionEntry::validSignature().  Returns the registered
     * count.  Repeat calls replace the whole catalog.
     * @param functions Function entries to publish.
     * @return Number of functions registered, or an error.
     */
    std::expected<uint32_t, ClientError>
    registerFunctions(const std::vector<FunctionEntry>& functions);

    /**
     * Correlated function call (InvokeEx).  Unlike callFunction() the
     * request carries an explicit request id and a `deadlineUs` hint
     * (0 = none), so calls compose with a pipelined reverse direction on
     * the same connection.  Functionally identical invocation semantics
     * to callFunction().
     *
     * @param functionId Function ID from the catalog.
     * @param args Keyed arguments in wire order.
     * @param deadlineUs Relative deadline hint [us] (0 = none).
     * @param timeoutMs Client-side wait timeout [ms] (0 = default).
     * @return Call result, or an error.
     */
    std::expected<ClientCallResult, ClientError>
    invokeEx(uint64_t functionId, const std::vector<FunctionArg>& args = {},
             uint64_t deadlineUs = 0, uint32_t timeoutMs = 0);

    /**
     * Optional catch-all for InvokeExReq functions not found among the
     * registered localFunctions_.  Runs inside a request()/receiveMessage()
     * wait — keep it non-blocking or delegate.
     */
    using InvokeHandler = std::function<ClientCallResult(
        uint64_t functionId, const std::vector<FunctionArg>& args)>;
    void setInvokeHandler(InvokeHandler cb);
#endif // TETHER_IO_FUNCTIONS_ENABLED

    /// Resolve a catalog `schemaSlot` to its wire ValueType and fixed size.
    /// Returns std::nullopt when the slot is unknown or the server did not
    /// negotiate a schema catalog.  Populated from the V6 schema graph
    /// retained during the ClientHello/SchemaCommit handshake.
    std::optional<std::pair<ValueType, uint8_t>>
    typeForSlot(uint32_t schemaSlot) const;

#if TETHER_IO_STREAMING_ENABLED
    // ---- Streaming ----

    /**Configure a stream. Returns {specId, layout}. */
    struct ConfigureStreamResult {
        uint32_t specId = 0;
        std::vector<ClientStreamLayoutEntry> layout;
    };
    std::expected<ConfigureStreamResult, ClientError>
    configureStream(const std::vector<uint64_t>& entryIds,
                    uint32_t intervalMs = 100,
                    uint32_t chunkSize = 1,
                    uint32_t skipCount = 0,
                    uint8_t triggerMode = 0,
                    uint64_t triggerEntryId = 0);

    /**
     * Microsecond-resolution variant of configureStream() for streaming
     * cadences below 1 ms (e.g. 100 us for 10 kHz state streaming).
     * Encoded on the wire with the interval high bit set.  Fails with
     * FeatureNotSupported unless the server negotiated
     * ENCODING_FEATURE_STREAM_INTERVAL_US — a pre-extension server would
     * otherwise misread the tagged value as a huge millisecond interval
     * and the stream would silently never fire.
     */
    std::expected<ConfigureStreamResult, ClientError>
    configureStreamUs(const std::vector<uint64_t>& entryIds,
                      uint32_t intervalUs,
                      uint32_t chunkSize = 1,
                      uint32_t skipCount = 0,
                      uint8_t triggerMode = 0,
                      uint64_t triggerEntryId = 0);

    /**
     * Start streaming (no response expected).
     * @return Empty on success, or an error.
     */
    std::expected<void, ClientError> startStream();

    /**
     * Stop streaming.
     * @return Empty on success, or an error.
     */
    std::expected<void, ClientError> stopStream();
#endif // TETHER_IO_STREAMING_ENABLED

#if TETHER_IO_SNAPSHOTS_ENABLED
    // ---- Snapshots ----

    /**
     * Snapshot all or specific parameters.
     * Empty ids = snapshot all.
     * @param ids Parameter IDs to include.
     * @return (snapshot timestamp, values) or an error.
     */
    std::expected<std::pair<uint64_t, std::vector<ClientSnapshotValue>>, ClientError>
    snapshotParams(const std::vector<uint64_t>& ids = {});

    /**
     * Snapshot all or specific signals.
     * @param ids Signal IDs to include; empty means all signals.
     * @return (snapshot timestamp, values) or an error.
     */
    std::expected<std::pair<uint64_t, std::vector<ClientSnapshotValue>>, ClientError>
    snapshotSignals(const std::vector<uint64_t>& ids = {});
#endif // TETHER_IO_SNAPSHOTS_ENABLED

#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    // ---- Log Subscription ----

    std::expected<ClientLogSubscription, ClientError>
    subscribeLog(uint8_t minSeverity,
                 const std::string& componentFilter = {},
                 const std::string& messageFilter = {},
                 const std::string& locationFilter = {});

    std::expected<uint32_t, ClientError>
    unsubscribeLog(uint32_t subscriptionId);
#endif // TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED

#if TETHER_IO_DATALOG_ENABLED
    // ---- Datalog ----

    std::expected<bool, ClientError>
    configureDatalog(const std::string& logName,
                     uint32_t sampleRateHz,
                     bool enabled,
                     const std::vector<uint64_t>& entryIds = {});
#endif // TETHER_IO_DATALOG_ENABLED

#if TETHER_IO_THRESHOLDS_ENABLED
    // ---- Threshold ----

    std::expected<bool, ClientError>
    configureThreshold(const std::string& name,
                       bool isWhitelist,
                       const std::vector<uint8_t>& encodedRules);
#endif // TETHER_IO_THRESHOLDS_ENABLED

#if TETHER_IO_INPUT_STREAMS_ENABLED
    // ---- Input Streams ----

    struct CreateInputStreamResult {
        uint32_t streamId = 0;
        bool success = false;
    };
    std::expected<CreateInputStreamResult, ClientError>
    createInputStream(uint32_t schemaSlot, uint32_t maxValueSize,
                      uint32_t maxBatchSize);

    std::expected<void, ClientError>
    inputStreamData(uint32_t streamId,
                    const std::vector<std::vector<uint8_t>>& values);

    std::expected<std::pair<uint32_t, bool>, ClientError>
    closeInputStream(uint32_t streamId);
#endif // TETHER_IO_INPUT_STREAMS_ENABLED

    // ---- Low-level access ----

    /**
     * Send a raw protocol message (no framing).
     * @param data Message bytes.
     * @param len Number of bytes in @p data.
     * @return true when the bytes were handed to the transport.
     */
    bool sendRaw(const uint8_t* data, size_t len);

    /**
     * Receive and dispatch messages: StreamData/LogData go to their
     * callbacks, incoming InvokeExReq messages are answered, and — when
     * request correlation was negotiated — responses are routed to the
     * pending request they belong to.  Returns the frame for anything
     * else (legacy mode: any non-async frame, as before).
     *
     * Safe to call from a dedicated pump thread.  The pump shares the
     * transport receive role through a starvation-free arbitration:
     * a concurrent request() always becomes the receiver within at most
     * one in-progress transport wait, so the pump timeout bounds the
     * worst-case request latency.  Shorter pump timeouts therefore mean
     * lower request latency at some idle CPU cost.
     * @param timeoutMs Maximum wait [ms]; 0 uses the client default.
     * @return Raw frame bytes, or an error.
     */
    std::expected<std::vector<uint8_t>, ClientError>
    receiveMessage(uint32_t timeoutMs = 0);

    /**
     * Send a request and wait for a specific response type.
     * StreamData and LogData messages are dispatched to callbacks while waiting.
     * @param payload Encoded request message.
     * @param expectedResponseType Response type that completes the call.
     * @param timeoutMs Maximum wait [ms]; 0 uses the client default.
     * @return Response payload bytes, or an error.
     */
    std::expected<std::vector<uint8_t>, ClientError>
    request(const std::vector<uint8_t>& payload,
            MessageType expectedResponseType,
            uint32_t timeoutMs = 0);

private:
    std::expected<ConfigureStreamResult, ClientError>
    configureStreamWire(const std::vector<uint64_t>& entryIds,
                        uint32_t interval,
                        bool intervalIsUs,
                        uint32_t chunkSize,
                        uint32_t skipCount,
                        uint8_t triggerMode,
                        uint64_t triggerEntryId);

    std::unique_ptr<ITransport> transport_;
    uint32_t defaultTimeoutMs_;
    SchemaValueLimits valueLimits_{};
#if TETHER_IO_STREAMING_ENABLED
    StreamDataCallback streamCallback_;
    std::vector<ClientStreamLayoutEntry> streamLayout_;
#endif
#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    LogDataCallback logCallback_;
#endif
#if TETHER_IO_CATALOG_NOTIFY_ENABLED
    CatalogChangedCallback catalogChangedCb_;
#endif
#if TETHER_IO_SCHEMA_ENABLED
    SchemaUpdateCallback schemaUpdateCb_;
#endif
    AsyncMessageCallback asyncMessageCb_;
#if TETHER_IO_FUNCTIONS_ENABLED
    InvokeHandler invokeHandler_;
    std::vector<FunctionEntry> localFunctions_;
#endif
    /**
     * Serializes transport_->send() only — short critical sections, never
     * held across a blocking receive.  Fire-and-forget writes
     * (inputStreamData, startStream) therefore never queue behind the
     * receive pump.
     */
    std::mutex sendMutex_;

    // ---- Receive-role arbitration (starvation-free) ----
    /**
     * The transport is single-consumer: exactly one thread may wait in
     * transport_->receiveMessage().  Ownership is passed through this
     * token; threads waiting to issue a request have priority over the
     * pump, so a requester becomes the receiver within at most one
     * in-progress transport wait regardless of OS scheduler fairness.
     * Reentrant for the owning thread (nested dispatch of InvokeExReq
     * may re-enter request machinery on the same thread).
     */
    std::mutex rxMutex_;
    std::condition_variable rxCv_;
    std::thread::id rxOwner_{};
    uint32_t rxDepth_ = 0;
    uint32_t rxWaitingRequesters_ = 0;

    void acquireRx(bool requester);
    bool tryAcquireRx(bool requester);
    void releaseRx();

    /**RAII holder for the receive token. */
    struct RxGuard {
        TetherIOClient* client;
        explicit RxGuard(TetherIOClient* c, bool requester) : client(c) {
            client->acquireRx(requester);
        }
        ~RxGuard() { client->releaseRx(); }
        RxGuard(const RxGuard&) = delete;
        RxGuard& operator=(const RxGuard&) = delete;
    };

    // ---- Correlated request demux ----
    /**
     * When ENCODING_FEATURE_REQUEST_CORRELATION is negotiated, responses
     * are routed by request id: whoever pumps the transport deposits the
     * frame into the matching slot instead of returning it positionally.
     * Slots are registered before the request is sent (a response can be
     * dispatched microseconds after send).  All members are protected by
     * pendingMutex_; each slot's cv shares that mutex.
     */
    struct PendingSlot {
        /**Set (release) after frame is fully written; polled by the
         * pumping thread without taking pendingMutex_. */
        std::atomic<bool> done{false};
        /**Legacy-layout frame (correlation id stripped).  InvokeExResp
         * frames are stored raw — their inline id is part of the body. */
        std::vector<uint8_t> frame;
    };
    std::mutex pendingMutex_;
    std::unordered_map<uint64_t, std::unique_ptr<PendingSlot>> pending_;
    /**Shared wait primitive for all slots: signalled when any slot fills
     * and when the receive token is released with requests still pending
     * (pump-duty handoff).  Waiters re-check their own slot. */
    std::condition_variable pendingCv_;

    bool correlationActive() const {
        return (negotiatedFeatures_ & ENCODING_FEATURE_REQUEST_CORRELATION) != 0;
    }

    /**
     * Dispatch one received frame: async pushes to callbacks, InvokeExReq
     * to the local catalog, correlated responses to their pending slot.
     * @return true when the frame was consumed (never returnable);
     *         false when the caller should treat it as an unexpected
     *         frame (legacy-mode responses, unknown types).
     */
    bool dispatchFrame(std::vector<uint8_t>& msg);

    /**
     * Core pump loop shared by receiveMessage() and the request paths.
     * Caller must hold the receive token.  Receives and dispatches until
     * a non-consumable frame arrives (returned) or the deadline expires.
     */
    std::expected<std::vector<uint8_t>, ClientError>
    pumpUntil(std::chrono::steady_clock::time_point deadline,
              const std::atomic<bool>* stopFlag = nullptr);

    /**Correlated-mode request: register slot, send with id, wait. */
    std::expected<std::vector<uint8_t>, ClientError>
    requestCorrelated(const std::vector<uint8_t>& payload,
                      uint64_t requestId,
                      MessageType expectedResponseType,
                      uint32_t timeoutMs,
                      bool insertId);

    /**Wait for a registered correlated slot, pumping cooperatively. */
    std::expected<std::vector<uint8_t>, ClientError>
    waitForSlot(uint64_t requestId, MessageType expectedResponseType,
                std::chrono::steady_clock::time_point deadline);

    /**State consistency for catalog-like members (was the big lock). */
    std::mutex stateMutex_;

    /// schemaSlot → (ValueType, fixed size) learned during schema
    /// negotiation.  Index order matches the server's SchemaCatalog slot
    /// order (ServerHello.schemas is emitted in slot order).
    std::vector<std::pair<ValueType, uint8_t>> schemaSlotInfo_;
    std::atomic<uint64_t> nextRequestId_{1};
    uint64_t schemaEpoch_ = 0;
#if TETHER_IO_SCHEMA_ENABLED
    SchemaGraph schemaGraph_;
    std::vector<SchemaManifestEntry> manifest_;
#endif
    SchemaNegotiationLimits serverLimits_{};
    uint32_t negotiatedFeatures_ = 0;
    std::string clientName_;
    std::string clientVersion_;
    mutable std::mutex serverInfoMutex_;
    std::string serverName_;
    std::string serverVersion_;
    std::string serverConnType_;

    // Internal helpers
    ClientError makeError(ErrorCode code, std::string msg);
    ClientError parseError(const std::vector<uint8_t>& frame);
#if TETHER_IO_FUNCTIONS_ENABLED
    void handleInvokeExReq(const std::vector<uint8_t>& msg);
    void sendInvokeExResponse(uint64_t requestId, bool success, uint32_t errorCode,
                              std::string_view errorMessage, bool hasReturn,
                              const std::vector<uint8_t>& returnValue);
#endif
    std::vector<uint8_t> encodeVarint(uint32_t value);
    uint32_t decodeVarint(const uint8_t* data, size_t len, size_t& consumed);
    std::string readString16(const uint8_t* data, size_t len, size_t& offset);
};

}} // namespace tether::io
