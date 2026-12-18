/**
 * @file Session.hpp
 * @brief Per-client session for the Tether IO protocol.
 *
 * Each Session handles one transport connection.  It owns:
 *  - Message deframing (SLIP for byte-stream transports, or transport-native
 *    framing for message-oriented transports like WebSocket)
 *  - Protocol message dispatch and response generation
 *  - Stream configuration, collection plan, and data transmission
 *  - Threshold filtering for change-based streaming
 *  - Snapshot support
 *
 * Sessions are independent: no shared mutable state between sessions
 * (only the read-only Registry is shared).
 *
 * @copyright Copyright (C) 2025-2026 Tether Authors
 */
#pragma once

#include "tether/io/MachineControl.hpp"
#include "tether/io/Protocol.hpp"
#include "tether/io/SchemaNegotiation.hpp"
#include "tether/io/Registry.hpp"
#include "tether/io/Transport.hpp"
#include "tether/io/ReceiveBuffer.hpp"
#if TETHER_IO_FUNCTIONS_ENABLED
#include "tether/io/Function.hpp"
#endif
#if TETHER_IO_THRESHOLDS_ENABLED
#include "tether/io/ThresholdFilter.hpp"
#endif
#if TETHER_IO_DATALOG_ENABLED
#include "tether/io/Datalogging.hpp"
#endif
#if TETHER_IO_STREAMING_ENABLED
#include "tether/io/RingStreamSource.hpp"
#endif
#include <cstdint>
#include <cstddef>
#include <functional>
#include <vector>
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#if TETHER_IO_FUNCTIONS_ENABLED
#include <condition_variable>
#endif
#include <thread>

namespace tether { namespace io {

namespace detail {
/**Set while a thread executes Session::run().  Replaces a racy
 * std::thread::id member comparison: publishing the worker's thread id at
 * loop entry races application threads that callPeer() before/concurrent
 * with run() starting (formally UB).  thread_local has no cross-thread
 * publication problem at all, and one thread can only block inside one
 * session's run() at a time. */
inline thread_local bool sessionWorkerActive = false;
} // namespace detail


#if !TETHER_IO_DATALOG_ENABLED
class DatalogRecorder; /**< Forward decl for the gated ctor param. */
#endif
#if !TETHER_IO_STREAMING_ENABLED
class IRingStreamSource; /**< Forward decl for the gated ctor param. */
#endif

/**Precomputed slot for efficient per-cycle data collection. */
struct CollectSlot {
    uint64_t  paramId;
    uint8_t   valueSize;
    EntryView entry;
    bool      isVariable = false;
    uint16_t  maxValueSize = 0;
};

/**Callback returning current time in microseconds. */
using TimestampFn = std::function<uint64_t()>;

/**Optional printf-style log callback. */
using LogFn = void(*)(const char* tag, const char* fmt, ...);

/**
 * Called when a client creates an input stream. The schema reference identifies
 * each value in the committed session schema epoch; the callback may reject it.
 */
using InputStreamCreateFn = std::function<bool(
    uint32_t streamId, const SchemaRef& schema, SchemaEpoch epoch,
    SchemaSlot slot, uint32_t maxValueSize, uint32_t maxBatchSize)>;

/**Called on the session worker after a validated input batch is received. */
using InputStreamDataFn = std::function<void(
    uint32_t streamId, const std::vector<std::vector<uint8_t>>& values)>;

/**
 * @class Session
 * @brief Manages one transport connection for parameter/signal streaming.
 *
 * Lifecycle:
 *  1. Construct with a transport, registry reference, and config.
 *  2. Call run() from the session's dedicated thread.
 *  3. run() blocks until the transport disconnects or requestStop() is called.
 *
 * The `framing` parameter controls how message boundaries are established:
 *  - `Framing::Slip` (default): SLIP deframing is applied on top of the
 *    byte-stream transport.  Used for serial/TCP transports.
 *  - `Framing::None`: The transport provides native message boundaries
 *    (e.g. WebSocket).  No SLIP framing is applied — each transport message
 *    is treated as one protocol message.
 */
class Session {
public:
    Session(std::unique_ptr<ITransport> transport,
            Registry& registry,
            TimestampFn tsFn,
            LogFn logFn = nullptr,
            DatalogRecorder* datalogRecorder = nullptr,
            InputStreamCreateFn inputStreamCreateFn = nullptr,
            InputStreamDataFn inputStreamDataFn = nullptr,
            ReceiveBufferFactory encodedBufferFactory = nullptr,
            ReceiveBufferFactory decodedBufferFactory = nullptr,
            Framing framing = Framing::Slip,
            const std::vector<IRingStreamSource*>* ringSources = nullptr,
            const SchemaCatalog* schemaCatalog = nullptr);
    ~Session();

    /**Run event loop (blocking). */
    void run();

    /**Request graceful shutdown from another thread. */
    void requestStop();

    /**Mark the session as live before its worker thread enters run(). */
    void markRunning() { running_.store(true, std::memory_order_relaxed); }

    /**
     * @brief Whether the event loop is currently executing.
     *
     * Set explicitly via markRunning() before entering run() and cleared
     * when run() returns after requestStop(). Observation is
     * relaxed-atomic — a false→true edge may lag the actual loop entry
     * by a few instructions.
     *
     * @return true while run() is active.
     */
    bool isRunning() const { return running_.load(std::memory_order_relaxed); }

#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    /**
     * Publish a log record to all matching subscriptions on this session.
     * Safe to call from a thread other than the session worker.
     *
     * The record is queued and emitted from the session worker as a
     * LogData frame to every subscription whose severity/component/
     * message/location filters accept it. String arguments are copied,
     * so views into temporary storage are safe.
     *
     * @param severity   Record severity; subscriptions filter on
     *                   minSeverity.
     * @param component  Originating component name matched against
     *                   componentFilter.
     * @param message    Log message body matched against messageFilter.
     * @param location   Optional source location matched against
     *                   locationFilter; empty matches filters expecting
     *                   no location constraint.
     */
    void publishLog(LogSeverity severity, std::string_view component,
                    std::string_view message, std::string_view location = {});
#endif // TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED

#if TETHER_IO_FUNCTIONS_ENABLED
    // ---- Peer (client-hosted) function invocation ----

    /**
     * Outcome of a callPeer() invocation.  Wire results are delivered on
     * the session worker thread; deadline expiries on the sweep thread.
     * `timedOut` distinguishes a locally expired deadline from a
     * peer-reported failure; a late InvokeExResp arriving after expiry
     * is dropped without invoking the callback twice.
     */
    struct InvokeResult {
        uint64_t   requestId  = 0;
        uint64_t   functionId = 0;
        bool       success    = false;
        bool       timedOut   = false;
        ErrorCode  error      = ErrorCode::None;
        std::string errorMessage;
        bool       hasReturnValue = false;
        ValueType  returnType = ValueType::Binary;
        std::vector<uint8_t> returnValue;
        /**Send-to-completion time; includes timeout value for timedOut. */
        uint64_t   rttUs      = 0;
    };
    using InvokeResultFn = std::function<void(const InvokeResult&)>;

    /**
     * Invoke a function the client published via RegisterFunctionsReq.
     * `deadlineUs` bounds the wait as a relative budget in
     * getTimestampUs_() units (added to the send timestamp); 0 waits
     * forever.  Returns false when the pending table is full
     * (MAX_PENDING_INVOKES) or the transport send fails.  Safe to call
     * from any thread; multiple calls may be outstanding concurrently
     * (pipelining).
     *
     * The callback fires exactly once per queued call — on wire response,
     * on deadline expiry (sweep thread), or when the session ends.
     *
     * @param functionId  ID of the peer function, as published in the
     *                    client's RegisterFunctionsReq catalog (see
     *                    findPeerFunctionId() to resolve by name).
     * @param arguments   Positional arguments serialized into the
     *                    InvokeExReq frame.
     * @param deadlineUs  Relative deadline budget in µs;
     *                    0 disables the timeout.
     * @param callback    Invoked exactly once with the InvokeResult —
     *                    on the worker thread for wire responses, on the
     *                    sweep thread for deadline expiries.
     * @return true if the request was queued and sent; false when the
     *         pending table is full (MAX_PENDING_INVOKES) or the
     *         transport send failed — @p callback is not invoked then.
     */
    bool callPeer(uint64_t functionId,
                  const std::vector<FunctionArgument>& arguments,
                  uint64_t deadlineUs,
                  InvokeResultFn callback);

    /**
     * Copy of the catalog the client published via RegisterFunctionsReq.
     * Safe to call from any thread.
     *
     * The catalog is session-scoped — it dies with the connection and is
     * empty until the client registers.
     *
     * @return Snapshot of the peer's published function descriptors; a
     *         copy, so it stays valid across later registration updates.
     */
    std::vector<FunctionDescriptor> peerFunctions() const;

    /**
     * @brief Resolve a peer function's registered ID by name.
     *
     * Looks up @p name in the client's published catalog; use the result
     * as the functionId argument to callPeer().
     *
     * @param name  Function name as published via RegisterFunctionsReq.
     * @return The registered function ID, or std::nullopt when no peer
     *         function with that name exists (including before any
     *         registration).
     */
    std::optional<uint64_t> findPeerFunctionId(std::string_view name) const;

    /**
     * @brief Number of InvokeEx calls currently awaiting a response.
     *
     * @return Count of outstanding callPeer() requests — bounded by
     *         MAX_PENDING_INVOKES; callPeer() fails when this is at the
     *         limit.
     */
    size_t pendingInvokeCount() const;

    /**
     * @brief Consecutive peer-call outcomes that breached their deadline.
     *
     * Incremented by the sweep thread on expiry and when a response
     * arrives past its deadline; reset to zero whenever the peer answers
     * a call within its deadline.  Server::callPeerFunction() uses this
     * as the health score when several sessions host the same function:
     * the provider with the fewest consecutive timeouts wins, ties break
     * by connection order.
     *
     * @return Current count; 0 for a responsive or never-called peer.
     */
    uint32_t consecutiveInvokeTimeouts() const {
        return consecutiveInvokeTimeouts_.load(std::memory_order_relaxed);
    }
#endif // TETHER_IO_FUNCTIONS_ENABLED

    // ---- Session identity (transport-authenticated caller) ----

    /**
     * Stable identifier for this session, generated at construction.
     * Authority leases and audit records reference it.
     *
     * @return The session's unique ID string — constant for the session's
     *         lifetime and distinct from the transport-authenticated
     *         identity() (which describes *who* the caller is).
     */
    const std::string& sessionId() const { return sessionId_; }

    /**
     * Assign the transport-authenticated identity (e.g. from a WebSocket
     * upgrade's TLS/mTLS credential or an authenticated session cookie).
     * Until called, the session is an unauthenticated observer.
     *
     * Function invocations carry this identity into their execution
     * context for permission checks.
     *
     * @param identity  Authenticated identity to associate with the
     *                  session; replaces any previous value.
     */
    void setIdentity(machine::SessionIdentity identity);

    /**
     * @brief Current session identity as seen by function invocation
     *        contexts.
     *
     * @return The identity installed by the last setIdentity() call, or
     *         the unauthenticated-observer default when never set.
     */
    machine::SessionIdentity identity() const;

    // ---- Wire peer identification (ENCODING_FEATURE_IDENTIFICATION) ----

    /**
     * Self-declared identification strings this server sends in the
     * ServerInfo push once a schema commit completes and the feature was
     * negotiated.  Install before the session starts processing — Server
     * applies it from ServerConfig right after construction.
     * Informational only: self-declared by this server, not authenticated.
     */
    struct ServerIdentification {
        std::string serverName;
        std::string serverVersion;
        std::string connectionType;  // e.g. "ethercat", "simulation"
    };
    void setServerIdentification(ServerIdentification id) {
        std::lock_guard lock(identityMutex_);
        serverIdent_ = std::move(id);
    }

    /**
     * Self-declared identification the client sent in its ClientIdentify
     * message (empty until received — and never sent by pre-feature or
     * anonymous clients).  Informational display metadata for logging and
     * dashboards; unlike identity() it is unauthenticated wire data.
     */
    std::string clientName() const;
    std::string clientVersion() const;

private:
    // ---- Message deframing ----
    void feedSlipData(const uint8_t* data, size_t len);
    void onMessage(const uint8_t* data, size_t len);

    // ---- Protocol message handlers ----
    // All handlers remain declared regardless of feature flags: a compiled-out
    // handler answers Error(FeatureNotSupported) so the dispatch table stays
    // uniform and disabled wire operations are rejected gracefully.
    void handleListParamsReq(const uint8_t* body, size_t len);
    void handleListSignalsReq(const uint8_t* body, size_t len);
    void handleGetParamReq(const uint8_t* body, size_t len);
    void handleSetParamReq(const uint8_t* body, size_t len);
    void handleGetSignalReq(const uint8_t* body, size_t len);
    void handleConfigureStreamReq(const uint8_t* body, size_t len);
    void handleStartStream();
    void handleStopStream();
    void handlePingReq(const uint8_t* body, size_t len);
    void handleSubscribeLogReq(const uint8_t* body, size_t len);
    void handleUnsubscribeLogReq(const uint8_t* body, size_t len);
    void handleGetMetadataReq(const uint8_t* body, size_t len);
    void handleSnapshotParamsReq(const uint8_t* body, size_t len);
    void handleSnapshotSignalsReq(const uint8_t* body, size_t len);
    void handleClientHello(const uint8_t* body, size_t len);
    void handleSchemaRequest(const uint8_t* body, size_t len);
    void handleSchemaCommit(const uint8_t* body, size_t len);
    void handleClientIdentify(const uint8_t* body, size_t len);
    void handleConfigureDatalogReq(const uint8_t* body, size_t len);
    void handleDatalogStatusReq();
    void handleConfigureThresholdReq(const uint8_t* body, size_t len);
    void handleListFunctionsReq(const uint8_t* body, size_t len);
    void handleCallFunctionReq(const uint8_t* body, size_t len);
    void handleCreateInputStreamReq(const uint8_t* body, size_t len);
    void handleInputStreamData(const uint8_t* body, size_t len);
    void handleCloseInputStreamReq(const uint8_t* body, size_t len);
    void handleInvokeExReq(const uint8_t* body, size_t len);
    void handleInvokeExResp(const uint8_t* body, size_t len);
    void handleRegisterFunctionsReq(const uint8_t* body, size_t len);

    // ---- Response senders ----
    bool sendRaw(const uint8_t* data, size_t len);
    void sendError(ErrorCode code, const char* msg);
#if TETHER_IO_CATALOG_NOTIFY_ENABLED
    void sendCatalogChanged();
#endif
    void sendPongResp(uint32_t nonce);
#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    void sendSubscribeLogResp(uint32_t subscriptionId, bool success,
                              std::string_view error = {});
    void sendUnsubscribeLogResp(uint32_t subscriptionId, bool found);
    bool matchesLog(const LogSubscription& subscription,
                    const LogRecord& record) const;
    void sendLogData(const LogRecord& record);
#endif
#if TETHER_IO_FUNCTIONS_ENABLED
    void sendFunctionCallResponse(uint64_t functionId, const FunctionReturn& returnValue,
                                  const FunctionCallResult& result);
    void sendInvokeExResponse(uint64_t requestId, const FunctionReturn& returnValue,
                              const FunctionCallResult& result);
    void sendRegisterFunctionsResp(uint32_t count, bool success);
#endif
#if TETHER_IO_INPUT_STREAMS_ENABLED
    void sendInputStreamResponse(MessageType type, uint32_t streamId, bool success);
#endif

#if TETHER_IO_FUNCTIONS_ENABLED
    // ---- Peer invocation internals ----
    /**
     * Deadline-enforcement thread: sleeps until the earliest pending
     * deadline (or a catalog/pending change), then sweeps.  Required
     * because expiry must not depend on wire traffic waking run().
     */
    void invokeSweepLoop();
    /**
     * Fail and remove all pending InvokeEx calls whose deadline passed.
     * Callbacks fire outside invokeMutex_.
     */
    void sweepInvokeDeadlines();
    /**Complete every pending call with an error (session teardown). */
    void finishPendingInvokes();
#endif

#if TETHER_IO_STREAMING_ENABLED
    // ---- Streaming internals ----
    void buildCollectPlan();
    void collectOneRow();
    bool shouldTrigger();
#if TETHER_IO_STREAM_FILTERS_ENABLED
    bool passesStreamFilters(const std::vector<std::vector<uint8_t>>& values) const;
#endif
    void handleStreamingCycle();
    void sendStreamData();

    // ---- Ring-buffered streaming ----
    /**
     * Try to bind the first available ring stream source whose schema covers
     * all configured entries.  Returns true if a source was bound
     * (ringSource_ set) or no source matched (ringSource_ null) — false only
     * when matching sources exist but every one is already bound to another
     * session.
     */
    bool bindRingSource();
    /**
     * Drain pending rows from ringSource_ into chunkBuf_, projecting each
     * schema row onto the configured field subset.
     */
    void collectRingRows();
    /**
     * Stop production and release the bound source (stream stop, reconfigure,
     * session end).
     */
    void releaseRingSource();
#endif // TETHER_IO_STREAMING_ENABLED

    /**
     * Serialized getTimestampUs_() — the user callback may not be
     * thread-safe, but it is invoked from the run thread, the invoke
     * sweep thread, and the datalog recorder.
     */
    uint64_t nowUs();

    // ---- Logging ----
    void log(const char* fmt, ...) __attribute__((format(printf, 2, 3)));

    // ==== Dependencies ====
    std::unique_ptr<ITransport> transport_;
    Registry&        registry_;
    TimestampFn      getTimestampUs_;
    std::mutex       timestampMutex_;
    LogFn            logFn_;
#if TETHER_IO_DATALOG_ENABLED
    DatalogRecorder* datalogRecorder_;
#endif
#if TETHER_IO_INPUT_STREAMS_ENABLED
    InputStreamCreateFn inputStreamCreateFn_;
    InputStreamDataFn inputStreamDataFn_;
#endif
    Framing          framing_ = Framing::Slip;

    // ==== Run state ====
    std::atomic<bool> running_{false};
    std::atomic<bool> stopRequested_{false};

#if TETHER_IO_STREAMING_ENABLED
    // ==== Stream configuration ====
    bool         configured_      = false;
    bool         streaming_       = false;
    TriggerMode  triggerMode_     = TriggerMode::Time;
    uint32_t     intervalUs_      = 100000; /**< Internal microseconds between samples */
    uint32_t     chunkSize_       = 1;
    uint32_t     skipCount_       = 0;
    uint64_t     triggerEntryId_  = 0;
    uint32_t     specId_          = 0;
    std::vector<uint64_t> configuredEntryIds_;
#if TETHER_IO_STREAM_FILTERS_ENABLED
    std::vector<FilterProperty> streamFilters_;
#endif

    // ==== Collection plan ====
    std::vector<CollectSlot> collectPlan_;
    uint32_t rowSize_     = 0;
    uint32_t fullRowSize_ = 0; /**< 8 (timestamp) + rowSize_ */

    // ==== Streaming runtime ====
    uint32_t skipCounter_     = 0;
    uint32_t rowsInChunk_     = 0;
    uint64_t lastSampleTimeUs_ = 0;
    std::vector<uint8_t> chunkBuf_;
    size_t   chunkWritePos_   = 0;
    bool     hasVariableEntries_ = false;
#endif // TETHER_IO_STREAMING_ENABLED

#if TETHER_IO_THRESHOLDS_ENABLED
    // ==== Threshold filtering ====
    ThresholdFilter thresholdFilter_;
#endif
#if TETHER_IO_STREAMING_ENABLED
    std::vector<std::vector<uint8_t>> lastValues_; /**< Per-slot last value */
#endif

#if TETHER_IO_INPUT_STREAMS_ENABLED
    struct InputStreamState {
        uint32_t id = 0;
        SchemaRef schema;
        SchemaEpoch epoch = 0;
        SchemaSlot slot = 0;
        uint32_t maxValueSize = 0;
        uint32_t maxBatchSize = 0;
    };
    std::vector<InputStreamState> inputStreams_;
    uint32_t nextInputStreamId_ = 1;
#endif // TETHER_IO_INPUT_STREAMS_ENABLED

#if TETHER_IO_FUNCTIONS_ENABLED
    // ==== Peer (client-registered) function catalog ====
    /**
     * Written by the session worker on RegisterFunctionsReq; read by
     * applications through peerFunctions()/findPeerFunctionId() from
     * other threads.
     */
    std::vector<FunctionDescriptor> peerFunctions_;
    mutable std::mutex peerFunctionsMutex_;

    // ==== Outbound peer invocation ====
    struct PendingInvoke {
        uint64_t functionId   = 0;
        uint64_t sentAtUs     = 0;
        uint64_t deadlineAtUs = 0; /**< 0 = no deadline */
        InvokeResultFn callback;
    };
    /**
     * request_id → pending call.  Written by callPeer() on application
     * threads and by the worker in handleInvokeExResp/sweeps.
     */
    std::map<uint64_t, PendingInvoke> pendingInvokes_;
    mutable std::mutex invokeMutex_;
    uint64_t nextInvokeRequestId_ = 1;
    /**Deadline enforcement thread + wakeup for newly inserted pendings. */
    std::thread invokeSweepThread_;
    std::condition_variable invokeSweepCv_;
    std::atomic<bool> sweepStop_{false};
    /**
     * Consecutive peer-call outcomes that ended in a deadline breach —
     * sweep expiry or a response arriving past its deadline.  Reset by
     * handleInvokeExResp() on any in-deadline response (the peer is
     * responsive even when it answers with an error).  Server uses this
     * to prefer healthy providers when duplicate peer functions exist.
     */
    std::atomic<uint32_t> consecutiveInvokeTimeouts_{0};
#endif // TETHER_IO_FUNCTIONS_ENABLED

    /**
     * Read-only schema catalog; nullptr in schema-less builds. Kept
     * unconditional — it is a single pointer and every call site would
     * otherwise need its own feature guard.
     */
    const SchemaCatalog* schemaCatalog_ = nullptr;

#if TETHER_IO_STREAMING_ENABLED
    // ==== Ring-buffered streaming ====
    /**Sources registered by the server; consulted in bindRingSource(). */
    const std::vector<IRingStreamSource*>* ringSources_ = nullptr;
    /**
     * Timestamp (getTimestampUs_) of the last ring drain that produced rows.
     * Used to flush a partial chunk when the producer goes quiet.
     */
    uint64_t lastRingRowUs_ = 0;
    /**Bound source (owned elsewhere) while a ring-backed stream is active. */
    IRingStreamSource* ringSource_ = nullptr;
    /**
     * Per collectPlan_ slot: how the matching ring-row field is projected
     * onto the wire row.  Rows are walked field-by-field at drain time
     * (wire row layout: fixed fields raw, variable fields varint-prefixed),
     * so no constant-offset requirement exists for mixed rows.
     */
    struct RingProjection {
        uint32_t fieldIndex = 0; /**< index into the source's schema fields */
        enum Kind : uint8_t {
            FixedCopy = 0, /**< fixed entry, fixed ring field: raw copy */
            VarCopy   = 1, /**< variable entry, variable ring field:
                                copy varint frame verbatim */
            FixedToVar = 2, /**< variable entry, fixed-size ring field
                                 (fixed-layout schema / maxValueSize
                                 invariant): prepend constant varint prefix */
        } kind = FixedCopy;
    };
    std::vector<RingProjection> ringProjection_;

    // ==== OnChange trigger state ====
    std::vector<uint8_t> lastTriggerValue_;
#endif // TETHER_IO_STREAMING_ENABLED

#if TETHER_IO_CATALOG_NOTIFY_ENABLED
    // ==== Catalog change listener ====
    size_t catalogListenerHandle_ = 0;
    std::atomic<bool> catalogDirty_{false};
#endif

    // ==== Session identity ====
    std::string sessionId_;
    machine::SessionIdentity identity_;

    ServerIdentification serverIdent_;
    std::string clientName_;
    std::string clientVersion_;
    mutable std::mutex identityMutex_;

    // ==== V6 schema negotiation state ====
    bool schemaHelloReceived_ = false;
    /**Atomic: written by the worker thread in handleSchemaCommit, read by
     * sendRaw() which may run on application threads (callPeer). */
    std::atomic<bool> schemaCommitted_{false};
    SchemaEpoch schemaEpoch_ = 0;
    /**Negotiated encoding_features intersection from the V6 hello.
     * Atomic: written once by the worker during the hello, read by
     * sendRaw() which may run on application threads (callPeer). */
    std::atomic<uint32_t> negotiatedFeatures_{0};

    // ==== Request correlation (ENCODING_FEATURE_REQUEST_CORRELATION) ====
    /**
     * Request id of the in-flight dispatch on the worker thread, 0
     * outside request handling.  Written only by the worker in
     * onMessage(); sendRaw() reads it only when running on the worker
     * (detail::sessionWorkerActive), so response frames sent synchronously
     * from a handler echo the id while any other send gets id 0.
     */
    uint64_t currentRequestId_ = 0;
    /**Scratch for correlation-id insertion in sendRaw() (sendMutex_). */
    std::vector<uint8_t> txCorBuf_;

    /// Schema slot advertised on the wire for a catalog value.  Entries with
    /// an explicit slot or schema ref use it; legacy typed entries resolve
    /// to a canonical catalog schema matching their ValueType so V6 clients
    /// can decode values.  Slot 0 is a valid catalog slot, so it cannot
    /// double as "no schema".
    SchemaSlot effectiveSchemaSlot(SchemaSlot slot, const SchemaRef& schema,
                                   ValueType type);
    /// Cache for effectiveSchemaSlot() legacy-type lookups, keyed by
    /// (schemaEpoch << 8) | ValueType.
    std::map<uint64_t, SchemaSlot> legacyTypeSlots_;

#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    // ==== Log subscriptions ====
    std::vector<LogSubscription> logSubscriptions_;
    uint32_t nextLogSubscriptionId_ = 1;
#endif
    mutable std::mutex sendMutex_;

    // ==== SLIP receive buffers ====
    std::unique_ptr<IReceiveBuffer> slipRxBuf_;
    size_t  slipRxPos_ = 0;
    bool    slipDiscardUntilEnd_ = false;

    std::unique_ptr<IReceiveBuffer> decodeBuf_;

    // ==== Message-mode receive buffer (Framing::None) ====
    std::vector<uint8_t> rxMsgBuf_;

    // ==== TX buffers ====
    std::vector<uint8_t> txRawBuf_;
    std::vector<uint8_t> txEncBuf_;
};

}} // namespace tether::io
