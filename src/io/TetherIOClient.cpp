/**
 * @file TetherIOClient.cpp
 * @brief C++ client implementation for the Tether IO binary protocol (Framing::None).
 */
#include "tether/io/TetherIOClient.hpp"
#include "tether/io/SchemaNegotiation.hpp"

#include <algorithm>
#include <array>
#include <chrono>

#if TETHER_IO_CLIENT_ENABLED
namespace tether { namespace io {

namespace {

// ---- BufWriter helper (local, minimal) ----

class ClientBufWriter {
public:
    explicit ClientBufWriter(size_t cap) : buf_(cap) {}

    void putU8(uint8_t v) { ensure(1); buf_[pos_++] = v; }
    void putU16(uint16_t v) { ensure(2); buf_[pos_++] = v & 0xFF; buf_[pos_++] = (v >> 8) & 0xFF; }
    void putU32(uint32_t v) {
        ensure(4);
        buf_[pos_++] = v & 0xFF; buf_[pos_++] = (v >> 8) & 0xFF;
        buf_[pos_++] = (v >> 16) & 0xFF; buf_[pos_++] = (v >> 24) & 0xFF;
    }
    void putU64(uint64_t v) {
        ensure(8);
        for (int i = 0; i < 8; ++i) { buf_[pos_++] = (v >> (i * 8)) & 0xFF; }
    }
    void putF64(double v) { uint64_t bits; std::memcpy(&bits, &v, 8); putU64(bits); }
    void putBytes(const void* data, size_t len) {
        ensure(len); std::memcpy(buf_.data() + pos_, data, len); pos_ += len;
    }
    void putString16(std::string_view s) {
        putU16(static_cast<uint16_t>(s.size()));
        putBytes(s.data(), s.size());
    }
    void putVarint(uint32_t value) {
        while (value >= 0x80) { putU8((value & 0x7F) | 0x80); value >>= 7; }
        putU8(value & 0x7F);
    }

    std::vector<uint8_t> finish() { buf_.resize(pos_); return std::move(buf_); }

private:
    std::vector<uint8_t> buf_;
    size_t pos_ = 0;

    void ensure(size_t n) {
        if (pos_ + n > buf_.size()) buf_.resize(pos_ + n);
    }
};

// ---- BufReader helper (local, minimal) ----

class ClientBufReader {
public:
    ClientBufReader(const uint8_t* data, size_t len) : data_(data), len_(len) {}

    bool ok() const { return ok_ && pos_ <= len_; }
    size_t remaining() const { return ok_ ? (pos_ <= len_ ? len_ - pos_ : 0) : 0; }
    size_t pos() const { return pos_; }

    uint8_t getU8() {
        if (!ensure(1)) return 0;
        return data_[pos_++];
    }
    uint16_t getU16() {
        if (!ensure(2)) return 0;
        uint16_t v = data_[pos_] | (data_[pos_ + 1] << 8);
        pos_ += 2;
        return v;
    }
    uint32_t getU32() {
        if (!ensure(4)) return 0;
        uint32_t v = data_[pos_] | (data_[pos_ + 1] << 8) |
                     (data_[pos_ + 2] << 16) | (data_[pos_ + 3] << 24);
        pos_ += 4;
        return v;
    }
    uint64_t getU64() {
        if (!ensure(8)) return 0;
        uint64_t v = 0;
        for (int i = 0; i < 8; ++i) v |= static_cast<uint64_t>(data_[pos_ + i]) << (i * 8);
        pos_ += 8;
        return v;
    }
    double getF64() {
        uint64_t bits = getU64();
        double v;
        std::memcpy(&v, &bits, 8);
        return v;
    }
    uint32_t getVarint() {
        uint32_t value = 0;
        for (int shift = 0; shift < 35; shift += 7) {
            if (!ensure(1)) return 0;
            uint8_t byte = data_[pos_++];
            value |= (byte & 0x7F) << shift;
            if (!(byte & 0x80)) return value;
        }
        ok_ = false;
        return 0;
    }
    std::vector<uint8_t> getBytes(size_t n) {
        if (!ensure(n)) return {};
        std::vector<uint8_t> out(data_ + pos_, data_ + pos_ + n);
        pos_ += n;
        return out;
    }
    std::string getString16() {
        uint16_t len = getU16();
        if (!ok_ || !ensure(len)) return {};
        std::string s(reinterpret_cast<const char*>(data_ + pos_), len);
        pos_ += len;
        return s;
    }

private:
    const uint8_t* data_;
    size_t len_;
    size_t pos_ = 0;
    bool ok_ = true;

    bool ensure(size_t n) {
        if (pos_ + n > len_) { ok_ = false; return false; }
        return true;
    }
};

/// Map a schema node to the wire (ValueType, fixed-size) pair used for
/// catalog entries.  Follows Alias/Optional targets; composite kinds map
/// to their closest ValueType.
inline std::pair<ValueType, uint8_t>
slotTypeInfo(const SchemaGraph& graph, const SchemaNode& node, int depth = 0) {
    switch (node.kind) {
    case SchemaKind::Scalar:
        return {node.scalarType, valueTypeSize(node.scalarType)};
    case SchemaKind::String:  return {ValueType::String, 0};
    case SchemaKind::Bytes:   return {ValueType::Binary, 0};
    case SchemaKind::Enum:    return {ValueType::Enum, 0};
    case SchemaKind::Struct:  return {ValueType::Struct, 0};
    case SchemaKind::FixedArray:
    case SchemaKind::DynamicArray:
        return {ValueType::Array, 0};
    case SchemaKind::Optional:
    case SchemaKind::Alias:
        if (depth < 8 && node.target) {
            if (const auto* target = graph.find(node.target->key))
                return slotTypeInfo(graph, *target, depth + 1);
        }
        return {ValueType::Struct, 0};
    case SchemaKind::Map:
    case SchemaKind::OneOf:
        return {ValueType::Struct, 0};
    }
    return {ValueType::Binary, 0};
}

} // namespace

// ===========================================================================
// TetherIOClient implementation
// ===========================================================================

TetherIOClient::TetherIOClient(std::unique_ptr<ITransport> transport,
                               uint32_t defaultTimeoutMs,
                               uint32_t encodingFeatures,
                               std::string clientName,
                               std::string clientVersion)
    : transport_(std::move(transport))
    , defaultTimeoutMs_(defaultTimeoutMs) {
    if (!transport_ || !transport_->isConnected()) return;

    std::array<uint8_t, 1024> helloBuffer{};
    BufWriter helloWriter(helloBuffer.data(), helloBuffer.size());
    helloWriter.putU8(static_cast<uint8_t>(MessageType::ClientHello));
    ClientHelloV6 hello;
    hello.encodingFeatures = encodingFeatures != 0 ? encodingFeatures
                                                   : ENCODING_FEATURE_ALL;
    encodeClientHelloV6(helloWriter, hello);
    if (!helloWriter.ok() || !transport_->send(helloBuffer.data(), helloWriter.pos)) {
        transport_->close();
        return;
    }

    std::vector<uint8_t> response;
    if (!transport_->receiveMessage(response, defaultTimeoutMs_) || response.empty() ||
        response[0] != static_cast<uint8_t>(MessageType::ServerHello)) {
        transport_->close();
        return;
    }
    BufReader helloReader(response.data() + 1, response.size() - 1);
    ServerHelloV6 serverHello;
    if (!decodeServerHelloV6(helloReader, serverHello) || helloReader.remaining() != 0 ||
        serverHello.selectedVersion != SCHEMA_PROTOCOL_VERSION) {
        transport_->close();
        return;
    }
    schemaEpoch_ = serverHello.epoch;

#if TETHER_IO_SCHEMA_ENABLED
    if (!serverHello.schemas.empty()) {
        SchemaGraph graph;
        std::vector<SchemaRef> pending;
        for (const auto& schema : serverHello.schemas) pending.push_back(schema.ref);
        while (!pending.empty()) {
            SchemaRequestV6 request;
            request.epoch = serverHello.epoch;
            request.definitions = pending;

            std::vector<uint8_t> requestBuffer(MAX_MESSAGE_SIZE);
            BufWriter requestWriter(requestBuffer.data(), requestBuffer.size());
            requestWriter.putU8(static_cast<uint8_t>(MessageType::SchemaRequest));
            encodeSchemaRequestV6(requestWriter, request);
            if (!requestWriter.ok() || !transport_->send(requestBuffer.data(), requestWriter.pos)) {
                transport_->close();
                return;
            }

            std::vector<SchemaRef> nextPending;
            for (const auto& requested : pending) {
                std::vector<uint8_t> definitionFrame;
                if (!transport_->receiveMessage(definitionFrame, defaultTimeoutMs_) ||
                    definitionFrame.empty() ||
                    definitionFrame[0] != static_cast<uint8_t>(MessageType::SchemaDefinition)) {
                    transport_->close();
                    return;
                }
                BufReader definitionReader(definitionFrame.data() + 1, definitionFrame.size() - 1);
                SchemaDefinitionV6 definition;
                if (!decodeSchemaDefinitionV6(definitionReader, definition) ||
                    definitionReader.remaining() != 0 || definition.epoch != serverHello.epoch ||
                    definition.node.key != requested.key ||
                    computeSchemaDigest(definition.node) != requested.digest) {
                    transport_->close();
                    return;
                }
                const bool alreadyKnown = graph.find(definition.node.key) != nullptr;
                if (!alreadyKnown) graph.nodes.push_back(definition.node);

                const auto addDependency = [&](const SchemaRef& dependency) {
                    if (graph.find(dependency.key) != nullptr ||
                        std::find(nextPending.begin(), nextPending.end(), dependency) != nextPending.end()) {
                        return;
                    }
                    nextPending.push_back(dependency);
                };
                if (!alreadyKnown) {
                    if (definition.node.element) addDependency(*definition.node.element);
                    if (definition.node.mapKey) addDependency(*definition.node.mapKey);
                    if (definition.node.mapValue) addDependency(*definition.node.mapValue);
                    if (definition.node.target) addDependency(*definition.node.target);
                    for (const auto& field : definition.node.fields) addDependency(field.schema);
                    for (const auto& [key, dependency] : definition.node.oneOfMembers) {
                        (void)key;
                        addDependency(dependency);
                    }
                }
            }
            pending = std::move(nextPending);
        }
        if (!validateSchemaGraph(graph)) {
            transport_->close();
            return;
        }
        // Retain slot → type info: ServerHello.schemas is emitted in
        // SchemaCatalog slot order, so index i corresponds to slot i.
        schemaSlotInfo_.assign(serverHello.schemas.size(),
                               {ValueType::Binary, 0});
        for (size_t i = 0; i < serverHello.schemas.size(); ++i) {
            if (const auto* node = graph.find(serverHello.schemas[i].ref.key))
                schemaSlotInfo_[i] = slotTypeInfo(graph, *node);
        }
        schemaGraph_ = std::move(graph);
    }
    // Retain the negotiated schema state: the manifest is advertised in
    // slot order (slots are assigned by ascending schema key), so slot i
    // resolves through manifest_[i].
    manifest_ = serverHello.schemas;
#else
    // A schema-less client cannot interpret schema-typed entries: refuse
    // to connect rather than silently mis-decode values.
    if (!serverHello.schemas.empty()) {
        transport_->close();
        return;
    }
#endif // TETHER_IO_SCHEMA_ENABLED
    serverLimits_ = serverHello.limits;
    negotiatedFeatures_ = serverHello.encodingFeatures;

    std::array<uint8_t, 32> commitBuffer{};
    BufWriter commitWriter(commitBuffer.data(), commitBuffer.size());
    commitWriter.putU8(static_cast<uint8_t>(MessageType::SchemaCommit));
    encodeSchemaCommitV6(commitWriter, {serverHello.epoch});
    if (!commitWriter.ok() || !transport_->send(commitBuffer.data(), commitWriter.pos)) {
        transport_->close();
    }

    clientName_ = std::move(clientName);
    clientVersion_ = std::move(clientVersion);
    // Self-declared identification, ordered right behind the commit so the
    // server processes it as the first post-bootstrap frame.  Only sent
    // when negotiated — pre-feature servers never see it — and only when
    // the application actually supplied a name or version.
    if ((negotiatedFeatures_ & ENCODING_FEATURE_IDENTIFICATION) &&
        (!clientName_.empty() || !clientVersion_.empty())) {
        size_t cap = 1 + 2 + clientName_.size() + 2 + clientVersion_.size();
        std::vector<uint8_t> identBuf(cap);
        BufWriter identWriter(identBuf.data(), identBuf.size());
        identWriter.putU8(static_cast<uint8_t>(MessageType::ClientIdentify));
        identWriter.putStr16(clientName_.data(), clientName_.size());
        identWriter.putStr16(clientVersion_.data(), clientVersion_.size());
        if (identWriter.ok()) transport_->send(identBuf.data(), identWriter.pos);
    }
}

TetherIOClient::~TetherIOClient() {
    close();
}

bool TetherIOClient::isConnected() const {
    return transport_ && transport_->isConnected();
}

void TetherIOClient::close() {
    if (transport_) transport_->close();
}

#if TETHER_IO_STREAMING_ENABLED
void TetherIOClient::setStreamDataCallback(StreamDataCallback cb) {
    streamCallback_ = std::move(cb);
}
#endif

#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
void TetherIOClient::setLogDataCallback(LogDataCallback cb) {
    logCallback_ = std::move(cb);
}
#endif

#if TETHER_IO_CATALOG_NOTIFY_ENABLED
void TetherIOClient::setCatalogChangedCallback(CatalogChangedCallback cb) {
    catalogChangedCb_ = std::move(cb);
}
#endif

#if TETHER_IO_SCHEMA_ENABLED
void TetherIOClient::setSchemaUpdateCallback(SchemaUpdateCallback cb) {
    schemaUpdateCb_ = std::move(cb);
}
#endif

void TetherIOClient::setAsyncMessageCallback(AsyncMessageCallback cb) {
    asyncMessageCb_ = std::move(cb);
}

// ---- Error helpers ----

ClientError TetherIOClient::makeError(ErrorCode code, std::string msg) {
    return {code, std::move(msg)};
}

ClientError TetherIOClient::parseError(const std::vector<uint8_t>& frame) {
    if (frame.size() < 2) return makeError(ErrorCode::InvalidMessage, "Malformed error frame");
    ClientBufReader r(frame.data(), frame.size());
    r.getU8(); // skip type byte
    uint32_t code = r.getU32();
    std::string msg = r.getString16();
    return makeError(static_cast<ErrorCode>(code), std::move(msg));
}

// ---- Low-level ----

bool TetherIOClient::sendRaw(const uint8_t* data, size_t len) {
    std::lock_guard<std::mutex> lock(sendMutex_);
    if (!transport_ || !transport_->isConnected()) return false;
    return transport_->send(data, len);
}

// ---- Receive-role arbitration ----

void TetherIOClient::acquireRx(bool requester) {
    std::unique_lock<std::mutex> lock(rxMutex_);
    const auto self = std::this_thread::get_id();
    if (rxDepth_ > 0 && rxOwner_ == self) { ++rxDepth_; return; }
    if (requester) {
        // Counted while waiting: pumps must yield — starvation freedom does
        // not depend on OS mutex fairness, only on this priority rule.
        ++rxWaitingRequesters_;
        rxCv_.wait(lock, [this] { return rxDepth_ == 0; });
        --rxWaitingRequesters_;
    } else {
        rxCv_.wait(lock, [this] { return rxDepth_ == 0 && rxWaitingRequesters_ == 0; });
    }
    rxOwner_ = self;
    rxDepth_ = 1;
}

bool TetherIOClient::tryAcquireRx(bool requester) {
    std::lock_guard<std::mutex> lock(rxMutex_);
    const auto self = std::this_thread::get_id();
    if (rxDepth_ > 0 && rxOwner_ == self) { ++rxDepth_; return true; }
    if (rxDepth_ != 0) return false;
    if (!requester && rxWaitingRequesters_ != 0) return false;
    rxOwner_ = self;
    rxDepth_ = 1;
    return true;
}

void TetherIOClient::releaseRx() {
    {
        std::lock_guard<std::mutex> lock(rxMutex_);
        if (--rxDepth_ != 0) return;
        rxOwner_ = std::thread::id{};
    }
    rxCv_.notify_all();
    // If correlated requests are still waiting for their responses, wake
    // one so it can take over the pump duty — otherwise a response
    // arriving right now would sit in the transport with no reader.
    {
        std::lock_guard<std::mutex> lock(pendingMutex_);
        if (!pending_.empty()) pendingCv_.notify_all();
    }
}

std::expected<std::vector<uint8_t>, ClientError>
TetherIOClient::receiveMessage(uint32_t timeoutMs) {
    if (!transport_ || !transport_->isConnected()) {
        return std::unexpected(makeError(ErrorCode::InternalError, "Not connected"));
    }
    RxGuard guard(this, /*requester=*/false);
    const uint32_t to = (timeoutMs == 0) ? defaultTimeoutMs_ : timeoutMs;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(to);
    return pumpUntil(deadline);
}

bool TetherIOClient::dispatchFrame(std::vector<uint8_t>& msg) {
    if (msg.empty()) return false;
    uint8_t type = msg[0];
#if TETHER_IO_STREAMING_ENABLED
    if (type == static_cast<uint8_t>(MessageType::StreamData)) {
        if (streamCallback_) {
            // Parse StreamData: type(1) + specId(u32) + count(u32) + rows
            ClientBufReader r(msg.data(), msg.size());
            r.getU8(); // type
            uint32_t specId = r.getU32();
            uint32_t count = r.getU32();
            for (uint32_t i = 0; i < count && r.ok(); ++i) {
                ClientStreamRow row;
                row.specId = specId;
                row.timestampUs = r.getU64();
                for (const auto& entry : streamLayout_) {
                    size_t sz = entry.valueSize > 0 ? entry.valueSize
                                                  : r.getVarint();
                    row.values.push_back(r.getBytes(sz));
                }
                streamCallback_(row);
            }
        }
        return true;
    }
#endif
#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    if (type == static_cast<uint8_t>(MessageType::LogData)) {
        if (logCallback_) {
            ClientBufReader r(msg.data(), msg.size());
            r.getU8(); // type
            r.getU64(); // timestampUs
            ClientLogRecord rec;
            rec.severity = r.getU8();
            rec.component = r.getString16();
            rec.message = r.getString16();
            rec.location = r.getString16();
            logCallback_(rec);
        }
        return true;
    }
#endif
#if TETHER_IO_FUNCTIONS_ENABLED
    // A server-originated call: dispatch to the local catalog and answer,
    // then keep waiting for the pending response.
    if (type == static_cast<uint8_t>(MessageType::InvokeExReq)) {
        handleInvokeExReq(msg);
        return true;
    }
#endif
    // Server push notifications — fire callbacks and keep waiting.
#if TETHER_IO_CATALOG_NOTIFY_ENABLED
    if (type == static_cast<uint8_t>(MessageType::CatalogChanged)) {
        if (catalogChangedCb_) catalogChangedCb_();
        return true;
    }
#endif
#if TETHER_IO_SCHEMA_ENABLED
    if (type == static_cast<uint8_t>(MessageType::SchemaUpdate)) {
        if (schemaUpdateCb_) schemaUpdateCb_();
        return true;
    }
#endif
    if (type == static_cast<uint8_t>(MessageType::ServerInfo)) {
        // Self-declared server identification push — parse and store,
        // then keep waiting like any other unsolicited notification.
        if (msg.size() >= 7) {
            size_t pos = 1;
            auto readStr16 = [&](std::string& out) {
                if (pos + 2 > msg.size()) return false;
                uint16_t len = static_cast<uint16_t>(msg[pos]) |
                               static_cast<uint16_t>(msg[pos + 1]) << 8;
                pos += 2;
                if (pos + len > msg.size()) return false;
                out.assign(reinterpret_cast<const char*>(msg.data() + pos), len);
                pos += len;
                return true;
            };
            std::string name, version, connType;
            if (readStr16(name) && readStr16(version) && readStr16(connType)) {
                std::lock_guard<std::mutex> lock(serverInfoMutex_);
                serverName_ = std::move(name);
                serverVersion_ = std::move(version);
                serverConnType_ = std::move(connType);
            }
        }
        return true;
    }
    // Correlated responses: route to the pending request's slot instead of
    // returning them positionally.  InvokeExResp carries its id inline at
    // the same wire position, so routing is uniform; only the strip
    // decision differs (the inline id stays part of the body).
    if (correlationActive() && msg.size() >= 9 &&
        (isCorrelatedResponseType(type) ||
         type == static_cast<uint8_t>(MessageType::InvokeExResp))) {
        uint64_t id = 0;
        for (int i = 0; i < 8; ++i) {
            id |= static_cast<uint64_t>(msg[1 + i]) << (i * 8);
        }
        bool orphaned = false;
        {
            std::lock_guard<std::mutex> lock(pendingMutex_);
            auto it = pending_.find(id);
            if (it != pending_.end()) {
                PendingSlot& slot = *it->second;
                if (type == static_cast<uint8_t>(MessageType::InvokeExResp)) {
                    slot.frame = msg;  // raw — inline id belongs to the body
                } else {
                    // Strip the correlation id: type + body, legacy layout —
                    // response parsers never learn about the extra field.
                    std::vector<uint8_t> stripped;
                    stripped.reserve(msg.size() - 8);
                    stripped.push_back(type);
                    stripped.insert(stripped.end(), msg.begin() + 9, msg.end());
                    slot.frame = std::move(stripped);
                }
                slot.done.store(true, std::memory_order_release);
                pendingCv_.notify_all();
                return true;
            }
            orphaned = true;
        }
        if (orphaned && asyncMessageCb_) {
            // Orphaned response: timed out, never requested, or duplicate.
            // Surface it instead of silently dropping (legacy behaviour
            // would have misdelivered it positionally).  Invoked outside
            // pendingMutex_ — user callbacks may re-enter the client.
            asyncMessageCb_(type, msg);
        }
        return true;
    }
    // Any other unsolicited message: hand to the generic async hook if
    // registered, then keep waiting (only when a callback consumed it —
    // otherwise return so callers can still see unexpected frames).
    if (asyncMessageCb_ &&
        type != static_cast<uint8_t>(MessageType::StreamData) &&
        type != static_cast<uint8_t>(MessageType::LogData)) {
        asyncMessageCb_(type, msg);
        return true;
    }
    return false;
}

std::expected<std::vector<uint8_t>, ClientError>
TetherIOClient::pumpUntil(std::chrono::steady_clock::time_point deadline,
                          const std::atomic<bool>* stopFlag) {
    // Caller holds the receive token: it is the only transport consumer,
    // so a stop flag can only be set by this thread's own dispatching —
    // checking once per received frame is sufficient, no artificial
    // receive slices are needed.
    for (;;) {
        if (stopFlag && stopFlag->load(std::memory_order_acquire)) {
            return std::unexpected(makeError(ErrorCode::InternalError,
                                             "Pump stop"));
        }
        const auto remainMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remainMs <= 0) {
            return std::unexpected(makeError(ErrorCode::InternalError,
                                             "Receive timeout"));
        }
        std::vector<uint8_t> msg;
        if (!transport_->receiveMessage(msg, static_cast<uint32_t>(remainMs))) {
            if (!transport_->isConnected()) {
                return std::unexpected(makeError(ErrorCode::InternalError,
                                                 "Disconnected"));
            }
            return std::unexpected(makeError(ErrorCode::InternalError,
                                             "Receive timeout"));
        }
        if (msg.empty()) {
            return std::unexpected(makeError(ErrorCode::InvalidMessage,
                                             "Empty message"));
        }
        if (dispatchFrame(msg)) continue;
        return msg;
    }
}

std::expected<std::vector<uint8_t>, ClientError>
TetherIOClient::requestCorrelated(const std::vector<uint8_t>& payload,
                                  uint64_t requestId,
                                  MessageType expectedResponseType,
                                  uint32_t timeoutMs,
                                  bool insertId) {
    // Register the slot before sending: a response can be dispatched
    // microseconds after send() — the pending entry must exist or the
    // reply would be orphaned.
    {
        std::lock_guard<std::mutex> lock(pendingMutex_);
        pending_[requestId] = std::make_unique<PendingSlot>();
    }

    std::vector<uint8_t> wire;
    if (insertId) {
        wire.reserve(payload.size() + 8);
        wire.push_back(payload[0]);
        for (int i = 0; i < 8; ++i) {
            wire.push_back(static_cast<uint8_t>((requestId >> (i * 8)) & 0xFF));
        }
        wire.insert(wire.end(), payload.begin() + 1, payload.end());
    } else {
        wire = payload;  // InvokeEx: carries its id inline already
    }

    bool sent;
    {
        std::lock_guard<std::mutex> lock(sendMutex_);
        sent = transport_->send(wire.data(), wire.size());
    }
    if (!sent) {
        std::lock_guard<std::mutex> lock(pendingMutex_);
        pending_.erase(requestId);
        return std::unexpected(makeError(ErrorCode::InternalError, "Send failed"));
    }

    uint32_t to = (timeoutMs == 0) ? defaultTimeoutMs_ : timeoutMs;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(to);
    return waitForSlot(requestId, expectedResponseType, deadline);
}

std::expected<std::vector<uint8_t>, ClientError>
TetherIOClient::waitForSlot(uint64_t requestId,
                            MessageType expectedResponseType,
                            std::chrono::steady_clock::time_point deadline) {
    for (;;) {
        bool pump = false;
        const std::atomic<bool>* doneFlag = nullptr;
        {
            std::unique_lock<std::mutex> lock(pendingMutex_);
            auto it = pending_.find(requestId);
            if (it == pending_.end()) {
                return std::unexpected(makeError(ErrorCode::InternalError,
                                                 "Request slot vanished"));
            }
            PendingSlot& slot = *it->second;
            if (slot.done.load(std::memory_order_acquire)) {
                std::vector<uint8_t> frame = std::move(slot.frame);
                pending_.erase(it);
                lock.unlock();
                if (frame.empty()) {
                    return std::unexpected(makeError(ErrorCode::InvalidMessage,
                                                     "Empty frame"));
                }
                const uint8_t type = frame[0];
                if (type == static_cast<uint8_t>(MessageType::Error)) {
                    return std::unexpected(parseError(frame));
                }
                if (type != static_cast<uint8_t>(expectedResponseType)) {
                    // Routed by id, so the server answered this very request
                    // with the wrong type — a protocol violation, not a
                    // reason to keep waiting.
                    return std::unexpected(makeError(ErrorCode::InvalidMessage,
                                                     "Unexpected response type"));
                }
                return frame;
            }
            if (std::chrono::steady_clock::now() >= deadline) {
                pending_.erase(it);
                return std::unexpected(makeError(ErrorCode::Timeout,
                                                 "Request timed out"));
            }
            if (!transport_->isConnected()) {
                pending_.erase(it);
                return std::unexpected(makeError(ErrorCode::InternalError,
                                                 "Disconnected"));
            }
            doneFlag = &slot.done;

            // Decide under pendingMutex_ whether to pump or wait: the
            // token-release handoff notification in releaseRx() takes the
            // same mutex, so it cannot get lost between the tryAcquire
            // check and entering the wait (the classic lost-wakeup race).
            // Lock order here is pendingMutex_ → rxMutex_ (briefly, inside
            // tryAcquireRx); releaseRx never nests them in reverse.
            if (tryAcquireRx(true)) {
                pump = true;  // pumping happens after unlocking — dispatch
                              // re-enters pendingMutex_
            } else {
                // Another thread currently holds the pump — it dispatches
                // our response when it arrives.  Non-predicate wait in
                // bounded slices: ANY wakeup (slot filled, token-release
                // handoff, slice expiry) re-evaluates the loop top, where
                // tryAcquireRx may now succeed.  A predicate wait on
                // slot.done would be wrong here — it re-sleeps through
                // the pump-duty handoff notification because the response
                // cannot be done before somebody reads it, which is
                // exactly what the handoff is about.
                pendingCv_.wait_for(lock, std::chrono::milliseconds(10));
            }
        }
        if (pump) {
            // Pump duty: receive and dispatch — every slot in the system
            // profits, not just ours.  pumpUntil exits early once our own
            // response is in (stop flag), so the token passes on quickly.
            pumpUntil(deadline, doneFlag);
            releaseRx();
        }
    }
}

std::expected<std::vector<uint8_t>, ClientError>
TetherIOClient::request(const std::vector<uint8_t>& payload,
                        MessageType expectedResponseType,
                        uint32_t timeoutMs) {
    if (!transport_ || !transport_->isConnected()) {
        return std::unexpected(makeError(ErrorCode::InternalError, "Not connected"));
    }
    if (payload.empty()) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage, "Empty request"));
    }

    // Correlated path: responses are routed by request id, so concurrent
    // requests may be in flight and no positional receiver is needed.
    if (correlationActive() && isCorrelatedRequestType(payload[0])) {
        const uint64_t id = nextRequestId_++;
        return requestCorrelated(payload, id, expectedResponseType,
                                 timeoutMs, /*insertId=*/true);
    }

    // Legacy positional path: the requester must BE the receiver for the
    // whole exchange — responses cannot be told apart without ids.  The
    // receive token serializes concurrent requesters fully and gives them
    // priority over the pump, so this never starves.
    RxGuard guard(this, /*requester=*/true);
    {
        std::lock_guard<std::mutex> sendLock(sendMutex_);
        if (!transport_->send(payload.data(), payload.size())) {
            return std::unexpected(makeError(ErrorCode::InternalError, "Send failed"));
        }
    }

    uint32_t to = (timeoutMs == 0) ? defaultTimeoutMs_ : timeoutMs;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(to);

    while (true) {
        const auto remainMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - std::chrono::steady_clock::now()).count();
        if (remainMs <= 0) {
            return std::unexpected(makeError(ErrorCode::Timeout,
                                             "Request timed out"));
        }

        auto result = pumpUntil(deadline);
        if (!result) return std::unexpected(result.error());

        const auto& frame = *result;
        if (frame.empty()) {
            return std::unexpected(makeError(ErrorCode::InvalidMessage, "Empty frame"));
        }

        uint8_t type = frame[0];
        if (type == static_cast<uint8_t>(expectedResponseType)) {
            return frame;
        }
        if (type == static_cast<uint8_t>(MessageType::Error)) {
            return std::unexpected(parseError(frame));
        }
        // Unexpected message type — keep waiting
    }
}

// ---- Ping ----

std::expected<uint32_t, ClientError> TetherIOClient::ping(uint32_t nonce) {
    ClientBufWriter w(6);
    w.putU8(static_cast<uint8_t>(MessageType::PingReq));
    w.putVarint(nonce);
    auto payload = w.finish();

    auto result = request(payload, MessageType::PongResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint32_t echoed = r.getVarint();
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed PongResp"));
    return echoed;
}

std::optional<std::pair<ValueType, uint8_t>>
TetherIOClient::typeForSlot(uint32_t schemaSlot) const {
    if (schemaSlot >= schemaSlotInfo_.size()) return std::nullopt;
    return schemaSlotInfo_[schemaSlot];
}

// ---- List Parameters ----

std::expected<std::vector<ClientCatalogEntry>, ClientError>
TetherIOClient::listParams(uint32_t offset, uint32_t maxCount) {
    ClientBufWriter w(9);
    w.putU8(static_cast<uint8_t>(MessageType::ListParamsReq));
    w.putU32(offset);
    w.putU32(maxCount);
    auto payload = w.finish();

    auto result = request(payload, MessageType::ListParamsResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint32_t total = r.getU32();
    uint32_t returnedOffset = r.getU32();
    uint32_t count = r.getU32();
    const uint64_t epoch = r.getU64();
    if (epoch != schemaEpoch_) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage, "Stale catalog epoch"));
    }
    (void)total; (void)returnedOffset;

    const bool typed = negotiatedFeatures_ & ENCODING_FEATURE_TYPED_DESCRIPTORS;
    std::vector<ClientCatalogEntry> entries;
    entries.reserve(count);
    for (uint32_t i = 0; i < count && r.ok(); ++i) {
        ClientCatalogEntry e;
        e.id = r.getU64();
        e.schemaEpoch = epoch;
        if (typed) {
            e.typeTag = static_cast<EntryTypeTag>(r.getU8());
            e.schemaSlot = r.getU32();
            e.type = static_cast<ValueType>(r.getU8());
            e.elementType = static_cast<ValueType>(r.getU8());
            e.valueSize = r.getU8();
            e.maxValueSize = r.getU16();
        } else {
            e.schemaSlot = r.getU32();
        }
        e.flags = r.getU32();
        if (e.typeTag == EntryTypeTag::Schema) {
            if (auto ti = typeForSlot(e.schemaSlot)) {
                e.type = ti->first;
                e.valueSize = ti->second;
            }
        }
        e.name = r.getString16();
        e.description = r.getString16();
        e.group = r.getString16();
        entries.push_back(std::move(e));
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed ListParamsResp"));
    return entries;
}

// ---- Get Parameter ----

std::expected<std::vector<uint8_t>, ClientError>
TetherIOClient::getParam(uint64_t id) {
    ClientBufWriter w(9);
    w.putU8(static_cast<uint8_t>(MessageType::GetParamReq));
    w.putU64(id);
    auto payload = w.finish();

    auto result = request(payload, MessageType::GetParamResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint64_t respId = r.getU64();
    (void)respId;
    size_t actualSize = r.getVarint();
    auto value = r.getBytes(actualSize);
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed GetParamResp"));
    return value;
}

// ---- Set Parameter (fixed) ----

std::expected<void, ClientError>
TetherIOClient::setParam(uint64_t id, const void* value, uint8_t valueSize) {
    ClientBufWriter w(10 + valueSize);
    w.putU8(static_cast<uint8_t>(MessageType::SetParamReq));
    w.putU64(id);
    w.putVarint(valueSize);
    w.putBytes(value, valueSize);
    auto payload = w.finish();

    auto result = request(payload, MessageType::SetParamResp);
    if (!result) return std::unexpected(result.error());
    return {};
}

// ---- Set Parameter (variable) ----

std::expected<void, ClientError>
TetherIOClient::setParamVar(uint64_t id, const void* value, size_t len) {
    ClientBufWriter w(15 + len);
    w.putU8(static_cast<uint8_t>(MessageType::SetParamReq));
    w.putU64(id);
    w.putVarint(static_cast<uint32_t>(len));
    w.putBytes(value, len);
    auto payload = w.finish();

    auto result = request(payload, MessageType::SetParamResp);
    if (!result) return std::unexpected(result.error());
    return {};
}

// ---- List Signals ----

std::expected<std::vector<ClientCatalogEntry>, ClientError>
TetherIOClient::listSignals(uint32_t offset, uint32_t maxCount) {
    ClientBufWriter w(9);
    w.putU8(static_cast<uint8_t>(MessageType::ListSignalsReq));
    w.putU32(offset);
    w.putU32(maxCount);
    auto payload = w.finish();

    auto result = request(payload, MessageType::ListSignalsResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint32_t total = r.getU32();
    uint32_t returnedOffset = r.getU32();
    uint32_t count = r.getU32();
    const uint64_t epoch = r.getU64();
    if (epoch != schemaEpoch_) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage, "Stale catalog epoch"));
    }
    (void)total; (void)returnedOffset;

    std::vector<ClientCatalogEntry> entries;
    entries.reserve(count);
    const bool typed = negotiatedFeatures_ & ENCODING_FEATURE_TYPED_DESCRIPTORS;
    for (uint32_t i = 0; i < count && r.ok(); ++i) {
        ClientCatalogEntry e;
        e.id = r.getU64();
        e.schemaEpoch = epoch;
        if (typed) {
            e.typeTag = static_cast<EntryTypeTag>(r.getU8());
            e.schemaSlot = r.getU32();
            e.type = static_cast<ValueType>(r.getU8());
            e.elementType = static_cast<ValueType>(r.getU8());
            e.valueSize = r.getU8();
            e.maxValueSize = r.getU16();
        } else {
            e.schemaSlot = r.getU32();
        }
        e.flags = r.getU32();
        if (e.typeTag == EntryTypeTag::Schema) {
            if (auto ti = typeForSlot(e.schemaSlot)) {
                e.type = ti->first;
                e.valueSize = ti->second;
            }
        }
        e.name = r.getString16();
        e.description = r.getString16();
        e.group = r.getString16();
        entries.push_back(std::move(e));
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed ListSignalsResp"));
    return entries;
}

// ---- Get Signal ----

std::expected<std::vector<uint8_t>, ClientError>
TetherIOClient::getSignal(uint64_t id) {
    ClientBufWriter w(9);
    w.putU8(static_cast<uint8_t>(MessageType::GetSignalReq));
    w.putU64(id);
    auto payload = w.finish();

    auto result = request(payload, MessageType::GetSignalResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint64_t respId = r.getU64();
    (void)respId;
    size_t actualSize = r.getVarint();
    auto value = r.getBytes(actualSize);
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed GetSignalResp"));
    return value;
}

// ---- Get Metadata ----

#if TETHER_IO_METADATA_ENABLED
std::expected<std::vector<ClientMetadata>, ClientError>
TetherIOClient::getMetadata(uint64_t id) {
    ClientBufWriter w(9);
    w.putU8(static_cast<uint8_t>(MessageType::GetMetadataReq));
    w.putU64(id);
    auto payload = w.finish();

    auto result = request(payload, MessageType::GetMetadataResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint64_t respId = r.getU64();
    (void)respId;
    uint32_t count = r.getU32();

    std::vector<ClientMetadata> metadata;
    metadata.reserve(count);
    for (uint32_t i = 0; i < count && r.ok(); ++i) {
        ClientMetadata m;
        m.key = r.getString16();
        m.value = r.getString16();
        metadata.push_back(std::move(m));
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed GetMetadataResp"));
    return metadata;
}

// ---- List Functions ----

#endif // TETHER_IO_METADATA_ENABLED

#if TETHER_IO_FUNCTIONS_ENABLED
std::expected<std::vector<ClientFunctionEntry>, ClientError>
TetherIOClient::listFunctions(uint32_t offset, uint32_t maxCount) {
    ClientBufWriter w(9);
    w.putU8(static_cast<uint8_t>(MessageType::ListFunctionsReq));
    w.putU32(offset);
    w.putU32(maxCount);
    auto payload = w.finish();

    auto result = request(payload, MessageType::ListFunctionsResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint32_t total = r.getU32();
    uint32_t returnedOffset = r.getU32();
    uint32_t count = r.getU32();
    const uint64_t epoch = r.getU64();
    if (epoch != schemaEpoch_) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage, "Stale function catalog epoch"));
    }
    (void)total; (void)returnedOffset;

    std::vector<ClientFunctionEntry> functions;
    functions.reserve(count);
    for (uint32_t i = 0; i < count && r.ok(); ++i) {
        ClientFunctionEntry f;
        f.id = r.getU64();
        f.schemaEpoch = epoch;
        f.name = r.getString16();
        f.description = r.getString16();
        f.group = r.getString16();
        uint32_t paramCount = r.getU32();
        for (uint32_t p = 0; p < paramCount && r.ok(); ++p) {
            ClientFunctionParam param;
            param.name = r.getString16();
            param.description = r.getString16();
            param.key = r.getU32();
            param.schemaSlot = r.getU32();
            param.flags = r.getU32();
            if (auto ti = typeForSlot(param.schemaSlot))
                param.type = ti->first;
            if (param.flags & 2) { // hasDefault
                uint32_t defaultLen = r.getVarint();
                param.hasDefault = true;
                param.defaultValue = r.getBytes(defaultLen);
            }
            uint32_t metaCount = r.getU32();
            for (uint32_t m = 0; m < metaCount && r.ok(); ++m) {
                r.getString16(); // key
                r.getString16(); // value
            }
            f.parameters.push_back(std::move(param));
        }
        f.hasReturnValue = r.getU8() != 0;
        if (f.hasReturnValue) {
            r.getString16(); // return name
            r.getString16(); // return description
            f.returnSchemaSlot = r.getU32();
            if (auto ti = typeForSlot(f.returnSchemaSlot))
                f.returnType = ti->first;
            r.getU32();   // return flags
            uint32_t metaCount = r.getU32();
            for (uint32_t m = 0; m < metaCount && r.ok(); ++m) {
                r.getString16();
                r.getString16();
            }
        }
        uint32_t metaCount = r.getU32();
        for (uint32_t m = 0; m < metaCount && r.ok(); ++m) {
            r.getString16();
            r.getString16();
        }
        functions.push_back(std::move(f));
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed ListFunctionsResp"));
    return functions;
}

// ---- Call Function ----

std::expected<ClientCallResult, ClientError>
TetherIOClient::callFunction(uint64_t functionId, const std::vector<FunctionArg>& args) {
    size_t argSize = 4;
    for (const auto& a : args) argSize += FUNCTION_VALUE_HEADER_MAX_SIZE + a.value.size();
    ClientBufWriter w(14 + argSize);
    w.putU8(static_cast<uint8_t>(MessageType::CallFunctionReq));
    w.putU64(functionId);
    w.putU32(static_cast<uint32_t>(args.size()));
    for (const auto& a : args) {
        const uint32_t key = a.key != 0 ? a.key : a.position + 1;
        w.putVarint(key);
        w.putVarint(static_cast<uint32_t>(a.value.size()));
        w.putBytes(a.value.data(), a.value.size());
    }
    auto payload = w.finish();

    auto result = request(payload, MessageType::CallFunctionResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    ClientCallResult cr;
    cr.functionId = r.getU64();
    // Server writes 0 for success, 1 for failure
    cr.success = r.getU8() == 0;
    if (!cr.success) {
        cr.errorCode = r.getU32();
        cr.errorMessage = r.getString16();
    } else {
        // Success path: putU32(0) + putU16(0) + optional keyed payload.
        r.getU32(); // reserved (0)
        r.getU16(); // reserved (0)
        if (r.getU8() != 0) {
            const uint32_t key = r.getVarint();
            const uint32_t len = r.getVarint();
            if (key != 1) return std::unexpected(makeError(
                ErrorCode::InvalidMessage, "Invalid function return key"));
            cr.hasReturnValue = true;
            cr.returnValue = r.getBytes(len);
        }
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed CallFunctionResp"));
    return cr;
}
#endif // TETHER_IO_FUNCTIONS_ENABLED

// ---- Configure Stream ----

#if TETHER_IO_STREAMING_ENABLED
std::expected<TetherIOClient::ConfigureStreamResult, ClientError>
TetherIOClient::configureStream(const std::vector<uint64_t>& entryIds,
                                uint32_t intervalMs,
                                uint32_t chunkSize,
                                uint32_t skipCount,
                                uint8_t triggerMode,
                                uint64_t triggerEntryId) {
    return configureStreamWire(entryIds, intervalMs, false, chunkSize, skipCount,
                               triggerMode, triggerEntryId);
}

std::expected<TetherIOClient::ConfigureStreamResult, ClientError>
TetherIOClient::configureStreamUs(const std::vector<uint64_t>& entryIds,
                                  uint32_t intervalUs,
                                  uint32_t chunkSize,
                                  uint32_t skipCount,
                                  uint8_t triggerMode,
                                  uint64_t triggerEntryId) {
    if (!(negotiatedFeatures_ & ENCODING_FEATURE_STREAM_INTERVAL_US)) {
        // Fail explicitly rather than letting a pre-extension server
        // misread the high-bit tagged value as a ~24-day millisecond
        // interval (a stream that silently never fires).
        return std::unexpected(makeError(ErrorCode::FeatureNotSupported,
            "microsecond stream intervals not negotiated "
            "(ENCODING_FEATURE_STREAM_INTERVAL_US) — use configureStream() "
            "against pre-extension servers"));
    }
    return configureStreamWire(entryIds, intervalUs, true, chunkSize, skipCount,
                               triggerMode, triggerEntryId);
}

std::expected<TetherIOClient::ConfigureStreamResult, ClientError>
TetherIOClient::configureStreamWire(const std::vector<uint64_t>& entryIds,
                                uint32_t interval,
                                bool intervalIsUs,
                                uint32_t chunkSize,
                                uint32_t skipCount,
                                uint8_t triggerMode,
                                uint64_t triggerEntryId) {
    // The high bit is the microsecond tag on the wire, so neither plain
    // millisecond values nor tagged microseconds may occupy it.
    if (interval & 0x80000000u) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage,
            "stream interval out of range (must be < 2^31)"));
    }
    size_t cap = 1 + 1 + 4 + 4 + 4 + 8 + 4 + entryIds.size() * 8 + 4;
    ClientBufWriter w(cap);
    w.putU8(static_cast<uint8_t>(MessageType::ConfigureStream));
    w.putU8(triggerMode);
    w.putU32(intervalIsUs ? (interval | 0x80000000u) : interval);
    w.putU32(chunkSize);
    w.putU32(skipCount);
    w.putU64(triggerEntryId);
    w.putU32(static_cast<uint32_t>(entryIds.size()));
    for (uint64_t id : entryIds) w.putU64(id);
    w.putU32(0); // filterCount
    auto payload = w.finish();

    auto result = request(payload, MessageType::ConfigureStreamAck);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    ConfigureStreamResult cr;
    cr.specId = r.getU32();
    uint32_t count = r.getU32();
    uint32_t rowSize = r.getU32();
    const uint64_t epoch = r.getU64();
    if (epoch != schemaEpoch_) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage, "Stale stream schema epoch"));
    }
    (void)rowSize;
    const bool typed = negotiatedFeatures_ & ENCODING_FEATURE_TYPED_DESCRIPTORS;
    for (uint32_t i = 0; i < count && r.ok(); ++i) {
        ClientStreamLayoutEntry e;
        e.id = r.getU64();
        e.schemaEpoch = epoch;
        if (typed) {
            e.typeTag = static_cast<EntryTypeTag>(r.getU8());
            e.schemaSlot = r.getU32();
            e.type = static_cast<ValueType>(r.getU8());
            e.elementType = static_cast<ValueType>(r.getU8());
        } else {
            e.schemaSlot = r.getU32();
        }
        e.valueSize = r.getU8();
        if (e.typeTag == EntryTypeTag::Schema) {
            if (auto ti = typeForSlot(e.schemaSlot))
                e.type = ti->first;
        }
        cr.layout.push_back(std::move(e));
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed ConfigureStreamAck"));
    streamLayout_ = cr.layout;
    return cr;
}

// ---- Start/Stop Stream ----

std::expected<void, ClientError> TetherIOClient::startStream() {
    std::vector<uint8_t> payload = {static_cast<uint8_t>(MessageType::StartStream)};
    // StartStream has no response — just send
    if (!sendRaw(payload.data(), payload.size())) {
        return std::unexpected(makeError(ErrorCode::InternalError, "Send failed"));
    }
    return {};
}

std::expected<void, ClientError> TetherIOClient::stopStream() {
    std::vector<uint8_t> payload = {static_cast<uint8_t>(MessageType::StopStream)};
    if (!sendRaw(payload.data(), payload.size())) {
        return std::unexpected(makeError(ErrorCode::InternalError, "Send failed"));
    }
    return {};
}
#endif // TETHER_IO_STREAMING_ENABLED

// ---- Snapshots ----

#if TETHER_IO_SNAPSHOTS_ENABLED
std::expected<std::pair<uint64_t, std::vector<ClientSnapshotValue>>, ClientError>
TetherIOClient::snapshotParams(const std::vector<uint64_t>& ids) {
    ClientBufWriter w(6 + ids.size() * 8);
    w.putU8(static_cast<uint8_t>(MessageType::SnapshotParamsReq));
    w.putU32(static_cast<uint32_t>(ids.size()));
    for (uint64_t id : ids) w.putU64(id);
    auto payload = w.finish();

    auto result = request(payload, MessageType::SnapshotParamsResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint64_t ts = r.getU64();
    uint32_t count = r.getU32();
    const uint64_t epoch = r.getU64();
    if (epoch != schemaEpoch_) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage, "Stale snapshot schema epoch"));
    }
    std::vector<ClientSnapshotValue> values;
    values.reserve(count);
    const bool typed = negotiatedFeatures_ & ENCODING_FEATURE_TYPED_DESCRIPTORS;
    for (uint32_t i = 0; i < count && r.ok(); ++i) {
        ClientSnapshotValue v;
        v.id = r.getU64();
        v.schemaEpoch = epoch;
        if (typed) {
            v.typeTag = static_cast<EntryTypeTag>(r.getU8());
            v.schemaSlot = r.getU32();
            v.type = static_cast<ValueType>(r.getU8());
            v.elementType = static_cast<ValueType>(r.getU8());
        } else {
            v.schemaSlot = r.getU32();
        }
        v.valueSize = r.getU8();
        size_t actualSize = v.valueSize;
        if (v.valueSize == 0) actualSize = r.getVarint();
        v.value = r.getBytes(actualSize);
        values.push_back(std::move(v));
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed SnapshotParamsResp"));
    return std::make_pair(ts, std::move(values));
}

std::expected<std::pair<uint64_t, std::vector<ClientSnapshotValue>>, ClientError>
TetherIOClient::snapshotSignals(const std::vector<uint64_t>& ids) {
    ClientBufWriter w(6 + ids.size() * 8);
    w.putU8(static_cast<uint8_t>(MessageType::SnapshotSignalsReq));
    w.putU32(static_cast<uint32_t>(ids.size()));
    for (uint64_t id : ids) w.putU64(id);
    auto payload = w.finish();

    auto result = request(payload, MessageType::SnapshotSignalsResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint64_t ts = r.getU64();
    uint32_t count = r.getU32();
    const uint64_t epoch = r.getU64();
    if (epoch != schemaEpoch_) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage, "Stale snapshot schema epoch"));
    }
    std::vector<ClientSnapshotValue> values;
    values.reserve(count);
    const bool typed = negotiatedFeatures_ & ENCODING_FEATURE_TYPED_DESCRIPTORS;
    for (uint32_t i = 0; i < count && r.ok(); ++i) {
        ClientSnapshotValue v;
        v.id = r.getU64();
        v.schemaEpoch = epoch;
        if (typed) {
            v.typeTag = static_cast<EntryTypeTag>(r.getU8());
            v.schemaSlot = r.getU32();
            v.type = static_cast<ValueType>(r.getU8());
            v.elementType = static_cast<ValueType>(r.getU8());
        } else {
            v.schemaSlot = r.getU32();
        }
        v.valueSize = r.getU8();
        size_t actualSize = v.valueSize;
        if (v.valueSize == 0) actualSize = r.getVarint();
        v.value = r.getBytes(actualSize);
        values.push_back(std::move(v));
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed SnapshotSignalsResp"));
    return std::make_pair(ts, std::move(values));
}
#endif // TETHER_IO_SNAPSHOTS_ENABLED

// ---- Log Subscription ----

#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
std::expected<ClientLogSubscription, ClientError>
TetherIOClient::subscribeLog(uint8_t minSeverity,
                             const std::string& componentFilter,
                             const std::string& messageFilter,
                             const std::string& locationFilter) {
    ClientBufWriter w(16 + componentFilter.size() + messageFilter.size() + locationFilter.size());
    w.putU8(static_cast<uint8_t>(MessageType::SubscribeLogReq));
    w.putU8(minSeverity);
    w.putString16(componentFilter);
    w.putString16(messageFilter);
    w.putString16(locationFilter);
    auto payload = w.finish();

    auto result = request(payload, MessageType::SubscribeLogResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    ClientLogSubscription sub;
    sub.subscriptionId = r.getVarint();
    sub.failed = r.getU8() != 0;
    if (sub.failed) {
        sub.errorMessage = r.getString16();
    }
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed SubscribeLogResp"));
    return sub;
}

std::expected<uint32_t, ClientError>
TetherIOClient::unsubscribeLog(uint32_t subscriptionId) {
    ClientBufWriter w(6);
    w.putU8(static_cast<uint8_t>(MessageType::UnsubscribeLogReq));
    w.putVarint(subscriptionId);
    auto payload = w.finish();

    auto result = request(payload, MessageType::UnsubscribeLogResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint32_t respId = r.getVarint();
    uint8_t notFound = r.getU8();
    (void)notFound;
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed UnsubscribeLogResp"));
    return respId;
}
#endif // TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED

// ---- Datalog ----

#if TETHER_IO_DATALOG_ENABLED
std::expected<bool, ClientError>
TetherIOClient::configureDatalog(const std::string& logName,
                                 uint32_t sampleRateHz,
                                 bool enabled,
                                 const std::vector<uint64_t>& entryIds) {
    ClientBufWriter w(16 + logName.size() + entryIds.size() * 8);
    w.putU8(static_cast<uint8_t>(MessageType::ConfigureDatalogReq));
    w.putString16(logName);
    w.putU32(sampleRateHz);
    w.putU8(enabled ? 1 : 0);
    w.putU32(static_cast<uint32_t>(entryIds.size()));
    for (uint64_t id : entryIds) w.putU64(id);
    auto payload = w.finish();

    auto result = request(payload, MessageType::ConfigureDatalogResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    bool success = (r.getU8() == 0);
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed ConfigureDatalogResp"));
    return success;
}
#endif // TETHER_IO_DATALOG_ENABLED

// ---- Threshold ----

#if TETHER_IO_THRESHOLDS_ENABLED
std::expected<bool, ClientError>
TetherIOClient::configureThreshold(const std::string& name,
                                   bool isWhitelist,
                                   const std::vector<uint8_t>& encodedRules) {
    // The encoded rules are passed as-is to the server.
    ClientBufWriter w(8 + name.size() + encodedRules.size());
    w.putU8(static_cast<uint8_t>(MessageType::ConfigureThresholdReq));
    w.putString16(name);
    w.putU8(isWhitelist ? 1 : 0);
    w.putBytes(encodedRules.data(), encodedRules.size());
    auto payload = w.finish();

    auto result = request(payload, MessageType::ConfigureThresholdResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    bool success = (r.getU8() == 0);
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed ConfigureThresholdResp"));
    return success;
}
#endif // TETHER_IO_THRESHOLDS_ENABLED

// ---- Input Streams ----

#if TETHER_IO_INPUT_STREAMS_ENABLED
std::expected<TetherIOClient::CreateInputStreamResult, ClientError>
TetherIOClient::createInputStream(uint32_t schemaSlot, uint32_t maxValueSize,
                                  uint32_t maxBatchSize) {
    ClientBufWriter w(17);
    w.putU8(static_cast<uint8_t>(MessageType::CreateInputStreamReq));
    w.putU32(static_cast<uint32_t>(schemaEpoch_));
    w.putU32(schemaSlot);
    w.putU32(maxValueSize);
    w.putU32(maxBatchSize);
    auto payload = w.finish();

    auto result = request(payload, MessageType::CreateInputStreamResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    CreateInputStreamResult cr;
    cr.streamId = r.getU32();
    cr.success = r.getU8() == 0;  // status byte: 0 = success
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed CreateInputStreamResp"));
    return cr;
}

std::expected<void, ClientError>
TetherIOClient::inputStreamData(uint32_t streamId,
                                const std::vector<std::vector<uint8_t>>& values) {
    size_t cap = 10;
    for (const auto& v : values) cap += 4 + v.size();
    ClientBufWriter w(cap);
    w.putU8(static_cast<uint8_t>(MessageType::InputStreamData));
    w.putU32(streamId);
    w.putU32(static_cast<uint32_t>(values.size()));
    for (const auto& v : values) {
        w.putU32(static_cast<uint32_t>(v.size()));
        w.putBytes(v.data(), v.size());
    }
    auto payload = w.finish();

    // InputStreamData may not get a response unless there's an error
    if (!sendRaw(payload.data(), payload.size())) {
        return std::unexpected(makeError(ErrorCode::InternalError, "Send failed"));
    }
    return {};
}

std::expected<std::pair<uint32_t, bool>, ClientError>
TetherIOClient::closeInputStream(uint32_t streamId) {
    ClientBufWriter w(6);
    w.putU8(static_cast<uint8_t>(MessageType::CloseInputStreamReq));
    w.putU32(streamId);
    auto payload = w.finish();

    auto result = request(payload, MessageType::CloseInputStreamResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint32_t respId = r.getU32();
    bool success = r.getU8() == 0;  // status byte: 0 = success
    if (!r.ok()) return std::unexpected(makeError(ErrorCode::InvalidMessage, "Malformed CloseInputStreamResp"));
    return std::make_pair(respId, success);
}
#endif // TETHER_IO_INPUT_STREAMS_ENABLED

// ---- Peer functions + correlated invocation ----

#if TETHER_IO_FUNCTIONS_ENABLED
void TetherIOClient::setInvokeHandler(InvokeHandler cb) {
    invokeHandler_ = std::move(cb);
}

std::expected<uint32_t, ClientError>
TetherIOClient::registerFunctions(const std::vector<FunctionEntry>& functions) {
    for (const auto& function : functions) {
        if (!function.validSignature() || function.id == 0) {
            return std::unexpected(makeError(
                ErrorCode::InvalidMessage, "Invalid function signature"));
        }
    }

    std::vector<uint8_t> buf(MAX_MESSAGE_SIZE);
    BufWriter w(buf.data(), buf.size());
    w.putU8(static_cast<uint8_t>(MessageType::RegisterFunctionsReq));
    w.putU32(static_cast<uint32_t>(functions.size()));
    for (const auto& function : functions) {
        if (!encodeFunctionDescriptor(w, FunctionView(&function))) {
            return std::unexpected(makeError(
                ErrorCode::TooManyEntries, "Function catalog too large"));
        }
    }
    buf.resize(w.pos);

    auto result = request(buf, MessageType::RegisterFunctionsResp);
    if (!result) return std::unexpected(result.error());

    ClientBufReader r(result->data(), result->size());
    r.getU8(); // type
    uint32_t count = r.getU32();
    uint8_t status = r.getU8();
    if (!r.ok() || status != 0) {
        return std::unexpected(makeError(ErrorCode::InternalError,
                                         "Function registration rejected"));
    }
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        localFunctions_ = functions;
    }
    return count;
}

std::expected<ClientCallResult, ClientError>
TetherIOClient::invokeEx(uint64_t functionId, const std::vector<FunctionArg>& args,
                         uint64_t deadlineUs, uint32_t timeoutMs) {
    size_t argBytes = 0;
    for (const auto& a : args) argBytes += FUNCTION_VALUE_HEADER_MAX_SIZE + a.value.size();
    std::vector<uint8_t> buf(1 + 8 + 8 + 8 + 4 + argBytes);
    BufWriter w(buf.data(), buf.size());
    const uint64_t requestId = nextRequestId_++;
    w.putU8(static_cast<uint8_t>(MessageType::InvokeExReq));
    w.putU64(requestId);
    w.putU64(functionId);
    w.putU64(deadlineUs);
    w.putU32(static_cast<uint32_t>(args.size()));
    for (const auto& a : args) {
        const uint32_t key = a.key != 0 ? a.key : a.position + 1;
        encodeFunctionValue(w, key, a.value.data(), a.value.size());
    }
    if (!w.ok()) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage,
                                         "InvokeEx request too large"));
    }
    buf.resize(w.pos);

    // InvokeEx carries its correlation id inline — in correlated mode it
    // routes through the pending-slot demux like every other request
    // (without an inserted id field); legacy mode falls back to the
    // positional request path.
    std::expected<std::vector<uint8_t>, ClientError> result =
        correlationActive()
            ? requestCorrelated(buf, requestId, MessageType::InvokeExResp,
                                timeoutMs, /*insertId=*/false)
            : request(buf, MessageType::InvokeExResp, timeoutMs);
    if (!result) return std::unexpected(result.error());

    BufReader r(result->data(), result->size());
    r.getU8(); // type
    const uint64_t responseId = r.getU64();
    ClientCallResult cr;
    cr.functionId = functionId;
    cr.success = r.getU8() == 0;
    cr.errorCode = r.getU32();
    const uint16_t errorLength = r.getU16();
    const uint8_t* errorBytes = r.getBytes(errorLength);
    if (r.ok() && errorLength > 0) {
        cr.errorMessage.assign(reinterpret_cast<const char*>(errorBytes), errorLength);
    }
    const bool hasReturnValue = cr.success && r.getU8() != 0;
    if (hasReturnValue) {
        FunctionArgument returnValue;
        if (decodeFunctionValue(r, returnValue) && returnValue.key == 1) {
            cr.hasReturnValue = true;
            cr.returnValue = std::move(returnValue.value);
        } else {
            return std::unexpected(makeError(ErrorCode::InvalidMessage,
                                             "Malformed InvokeEx return value"));
        }
    }
    if (!r.ok() || r.remaining() != 0) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage,
                                         "Malformed InvokeExResp"));
    }
    if (responseId != requestId) {
        return std::unexpected(makeError(ErrorCode::InvalidMessage,
                                         "Mismatched InvokeEx response id"));
    }
    return cr;
}

void TetherIOClient::handleInvokeExReq(const std::vector<uint8_t>& msg) {
    BufReader r(msg.data(), msg.size());
    r.getU8(); // type
    const uint64_t requestId = r.getU64();
    const uint64_t functionId = r.getU64();
    r.getU64();  // deadline hint: enforced by the caller
    const uint32_t argumentCount = r.getU32();
    if (!r.ok() || argumentCount > MAX_COLLECTION_COUNT) {
        sendInvokeExResponse(requestId, false,
                             static_cast<uint32_t>(ErrorCode::InvalidMessage),
                             "Malformed InvokeEx request", false, {});
        return;
    }

    const FunctionEntry* entry = nullptr;
    std::vector<FunctionEntry> entryCopy;
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        for (const auto& function : localFunctions_) {
            if (function.id == functionId) {
                entryCopy.push_back(function);
                entry = &entryCopy.back();
                break;
            }
        }
    }
    if (entry) {
        FunctionCallResult result =
            invokeFunctionChecked(FunctionView(entry), argumentCount, r);
        sendInvokeExResponse(requestId, result.success,
                             static_cast<uint32_t>(result.error), result.errorMessage,
                             result.success && entry->returnValue.present,
                             result.returnValue);
        return;
    }
    if (invokeHandler_) {
        std::vector<FunctionArg> args;
        args.reserve(argumentCount);
        bool malformed = false;
        for (uint32_t i = 0; i < argumentCount; ++i) {
            FunctionArgument value;
            if (!decodeFunctionValue(r, value)) { malformed = true; break; }
            FunctionArg argument;
            argument.key = value.key;
            argument.value = std::move(value.value);
            args.push_back(std::move(argument));
        }
        if (malformed || !r.ok() || r.remaining() != 0) {
            sendInvokeExResponse(requestId, false,
                                 static_cast<uint32_t>(ErrorCode::InvalidMessage),
                                 "Malformed InvokeEx arguments", false, {});
            return;
        }
        ClientCallResult result = invokeHandler_(functionId, args);
        sendInvokeExResponse(requestId, result.success, result.errorCode,
                             result.errorMessage,
                             result.success && result.hasReturnValue,
                             result.returnValue);
        return;
    }
    sendInvokeExResponse(requestId, false,
                         static_cast<uint32_t>(ErrorCode::InvalidId),
                         "Function not found", false, {});
}

void TetherIOClient::sendInvokeExResponse(uint64_t requestId, bool success,
                                          uint32_t errorCode,
                                          std::string_view errorMessage,
                                          bool hasReturn,
                                          const std::vector<uint8_t>& returnValue) {
    const size_t messageSize = std::min(errorMessage.size(), MAX_STRING_SIZE);
    const size_t valueSize = std::min(returnValue.size(), MAX_VARIABLE_VALUE_SIZE);
    const bool emitReturn = success && hasReturn;
    std::vector<uint8_t> buf(1 + 8 + 1 + 4 + 2 + messageSize +
                             (success ? 1 : 0) +
                             (emitReturn ? FUNCTION_VALUE_HEADER_MAX_SIZE + valueSize : 0));
    BufWriter w(buf.data(), buf.size());
    w.putU8(static_cast<uint8_t>(MessageType::InvokeExResp));
    w.putU64(requestId);
    w.putU8(success ? 0 : 1);
    w.putU32(success ? 0 : errorCode);
    w.putStr16(errorMessage.data(), messageSize);
    if (success) {
        w.putU8(emitReturn ? 1 : 0);
        if (emitReturn) {
            encodeFunctionValue(w, 1, returnValue.data(), valueSize);
        }
    }
    if (w.ok()) sendRaw(buf.data(), w.pos);
}
#endif // TETHER_IO_FUNCTIONS_ENABLED

}} // namespace tether::io
#endif // TETHER_IO_CLIENT_ENABLED
