/**
 * @file Server.hpp
 * @brief Multi-client server for the Tether IO protocol.
 *
 * The Server listens for incoming connections via an ITransportServer,
 * accepts connections, and spawns a dedicated thread for each client.
 *
 * @copyright Copyright (C) 2025-2026 Tether Authors
 */
#pragma once

#include "tether/io/Registry.hpp"
#include "tether/io/Session.hpp"
#include "tether/io/Transport.hpp"
#include "tether/io/Datalogging.hpp"
#include "tether/io/RingStreamSource.hpp"
#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
#include "logging/Logger.hpp"
#endif
#include <cstdint>
#include <cstddef>
#include <string>
#include <string_view>
#include <vector>
#include <memory>
#include <mutex>
#include <atomic>
#include <functional>
#include <thread>

namespace tether { namespace io {

/**Server configuration. */
struct ServerConfig {
    size_t      maxClients   = 4; /**< Max concurrent sessions */
    TimestampFn timestampFn  = nullptr; /**< Required: µs timestamp */
    LogFn       logFn        = nullptr; /**< Optional logging callback */
#if TETHER_IO_INPUT_STREAMS_ENABLED
    InputStreamCreateFn inputStreamCreateFn;
    InputStreamDataFn inputStreamDataFn;
#endif
    ReceiveBufferFactory encodedBufferFactory;
    ReceiveBufferFactory decodedBufferFactory;
    Framing     framing      = Framing::Slip; /**< Message framing mode */
#if TETHER_IO_STREAMING_ENABLED
    /**
     * Ring-buffered stream sources (producer-driven).  A configured stream
     * whose entries are all covered by a source's schema drains the first
     * available compatible source instead of polling entry read functions.
     * Busy compatible sources are skipped, so overlapping covering sources
     * act as an interchangeable pool for concurrent sessions; register them
     * only when either source is an acceptable producer for the shared
     * entries.  ConfigureStream fails with ResourceBusy when every compatible
     * covering source is owned by another session, and falls back to polling
     * when no compatible source covers the configuration.  Sources are owned
     * by the caller and must outlive the Server.
     */
    std::vector<IRingStreamSource*> ringSources;
#endif
    /**
     * Active V6 schemas shared by every session. Entries, functions, and
     * input streams resolve their session-local slots against this catalog.
     */
    const SchemaCatalog* schemaCatalog = nullptr;
    /**
     * Self-declared identification announced to clients in the ServerInfo
     * push when ENCODING_FEATURE_IDENTIFICATION is negotiated (successor of
     * the v5 FeatureExchange server_name/server_version/connection_type
     * keys).  Informational only; empty strings mean "not configured".
     */
    std::string serverName;
    std::string serverVersion;
    std::string connectionType;  // e.g. "ethercat", "simulation", "sensor"

    /**
     * Optional per-session initializer invoked once on the accept thread
     * right after a Session is constructed and before its run thread
     * starts. Lets a server assign a transport-authenticated identity
     * (or other session state) for transports that cannot carry
     * credentials themselves — plain TCP/SLIP has no auth handshake, so
     * a dedicated trusted listener (e.g. the PLC bridge) can opt in here.
     * Must not block; runs synchronously in the accept loop.
     */
    std::function<void(Session&)> sessionInitFn;
};

/**
 * @class Server
 * @brief Accepts transport connections and manages concurrent sessions.
 *
 * Usage:
 *  1. Construct with a Registry, transport server, and config.
 *  2. Call start() to begin accepting connections.
 *  3. Call stop() to shut down all sessions.
 */
class Server {
public:
    Server(Registry& registry,
           std::unique_ptr<ITransportServer> transportServer,
           ServerConfig config);
    ~Server();

    /**
     * @brief Start the accept loop. Returns false on failure.
     * @return true when the transport listener bound and the accept
     *         thread started.
     */
    bool start();

    /**Shut down all sessions and the accept loop. */
    void stop();

    /**
     * @brief Number of active sessions.
     * @return count of currently connected client sessions.
     */
    size_t activeSessionCount() const;

    /**
     * @brief Returns true if the server is accepting connections.
     * @return true between start() and stop().
     */
    bool isRunning() const { return running_.load(std::memory_order_relaxed); }

#if TETHER_IO_DATALOG_ENABLED
    /**
     * @brief Access the server's datalogging recorder (may be null).
     * @return pointer to the embedded recorder; never null here but
     *         recording itself may be disabled by config.
     */
    DatalogRecorder* datalogRecorder() { return &datalogRecorder_; }
#endif

#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    /**
     * @brief Publish a log record to all matching client subscriptions.
     * @param severity   Record severity.
     * @param component  Component tag (e.g. "master", "sii").
     * @param message    Log message text.
     * @param location   Optional source location string.
     */
    void publishLog(LogSeverity severity, std::string_view component,
                    std::string_view message, std::string_view location = {});
#endif

#if TETHER_IO_FUNCTIONS_ENABLED
    // ---- Peer function invocation ----

    /**
     * Invoke a function hosted by a connected client.  Routes to the
     * session whose RegisterFunctionsReq catalog contains
     * `functionName`; sessions that never registered the name (including
     * clients with no functions at all) are never candidates.  When
     * several sessions offer the same name, the provider with the fewest
     * consecutive invoke timeouts wins — a peer that stalls (connected
     * but not answering) yields to a healthier duplicate, and a
     * disconnected peer is skipped outright, so failover to a
     * re-registered provider is automatic.
     *
     * `deadlineUs` bounds the response wait as a relative budget (see
     * Session::callPeer).  Returns false when no connected peer hosts
     * that function or the call could not be queued.  The callback runs
     * on the session worker thread.
     *
     * @param functionName  Registered function name.
     * @param arguments     Encoded argument list.
     * @param deadlineUs    Relative deadline budget for the response (µs);
     *                      0 waits forever.
     * @param callback      Invoked with the invoke result.
     * @return true when the call was queued to a hosting peer.
     */
    bool callPeerFunction(std::string_view functionName,
                          const std::vector<FunctionArgument>& arguments,
                          uint64_t deadlineUs,
                          Session::InvokeResultFn callback);

    /**
     * (name, id) of every function currently registered by connected
     * clients, across all sessions.
     *
     * @return snapshot of registered function names and ids.
     */
    std::vector<std::pair<std::string, uint64_t>> peerFunctions() const;
#endif // TETHER_IO_FUNCTIONS_ENABLED

private:
    void acceptLoop();
    void cleanupFinishedSessions();

    Registry&    registry_;
    std::unique_ptr<ITransportServer> transportServer_;
    ServerConfig config_;
    std::atomic<bool> running_{false};

    struct SessionInfo {
        std::shared_ptr<Session> session;
        std::thread thread;
    };
    mutable std::mutex sessionsMutex_;
    std::vector<SessionInfo> sessions_;
    std::thread acceptThread_;

#if TETHER_IO_DATALOG_ENABLED
    DatalogRecorder datalogRecorder_;
#endif
#if TETHER_IO_LOG_SUBSCRIPTIONS_ENABLED
    Tether::Platform::Logger::HandlerId loggerHandlerId_ = 0;
#endif
};

}} // namespace tether::io
