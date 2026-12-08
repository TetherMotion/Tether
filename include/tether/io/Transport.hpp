/**
 * @file Transport.hpp
 * @brief Abstract transport layer for the Tether IO protocol.
 *
 * The protocol can run over different transports (TCP, serial, etc.).
 * This header defines the abstract `ITransport` interface that transports
 * must implement, plus the `ITransportServer` interface for servers that
 * accept incoming connections.
 *
 * @copyright Copyright (C) 2025-2026 Tether Authors
 */
#pragma once

#include <cstdint>
#include <cstddef>
#include <memory>
#include <functional>
#include <vector>

namespace tether { namespace io {

/**
 * @class ITransport
 * @brief Abstract bidirectional byte-stream transport.
 *
 * Represents a single connection (one client-server pair).
 * Implementations must provide blocking send/receive operations.
 */
class ITransport {
public:
    virtual ~ITransport() = default;

    /**
     * Send exactly `len` bytes. Returns true on success.
     * @param data Bytes to send.
     * @param len Number of bytes in @p data.
     * @return true if all `len` bytes were handed to the underlying link;
     *         false on disconnect or write error (partial sends are not
     *         reported — the call is all-or-nothing).
     */
    virtual bool send(const uint8_t* data, size_t len) = 0;

    /**
     * Receive up to `maxLen` bytes into `buf`.
     * Returns the number of bytes received, or 0 on disconnect/error.
     * May block for up to `timeoutMs` milliseconds (0 = non-blocking poll).
     * @param buf Destination buffer.
     * @param maxLen Capacity of @p buf in bytes.
     * @param timeoutMs Maximum wait time [ms]; 0 polls without blocking.
     * @return Number of bytes written into @p buf — any short count
     *         from 1 to @p maxLen; 0 on timeout, disconnect, or error
     *         (distinguish timeout from disconnect via isConnected()).
     */
    virtual size_t receive(uint8_t* buf, size_t maxLen, uint32_t timeoutMs) = 0;

    /**
     * Microsecond-resolution variant of receive() for latency-critical
     * timing loops (e.g. streaming cadences below 1 ms).  The default
     * implementation rounds the timeout up to whole milliseconds and
     * forwards to receive() — transports with finer-grained waits
     * (TcpTransport uses select(), which is microsecond-resolution)
     * should override it.
     * @param buf Destination buffer.
     * @param maxLen Capacity of @p buf in bytes.
     * @param timeoutUs Maximum wait time [us]; 0 polls without blocking.
     * @return same contract as receive().
     */
    virtual size_t receiveUs(uint8_t* buf, size_t maxLen, uint32_t timeoutUs) {
        return receive(buf, maxLen, (timeoutUs + 999) / 1000);
    }

    /**
     * Receive a complete message into `out`.
     *
     * For message-oriented transports (e.g. WebSocket), this returns one
     * complete transport-level message (one WS frame).  For byte-stream
     * transports, this is not supported and returns false — the caller
     * should use `receive()` with an external framing layer (e.g. SLIP).
     *
     * Returns true if a message was received, false on timeout or disconnect.
     * The default implementation returns false (not supported).
     *
     * @param out Destination buffer receiving the message; contents are
     *            replaced on success.
     * @param timeoutMs Maximum wait time [ms]; 0 polls without blocking.
     * @return true if a complete message was delivered into @p out;
     *         false on timeout, disconnect, or when the transport is
     *         byte-stream oriented and does not support message framing.
     */
    virtual bool receiveMessage(std::vector<uint8_t>& out, uint32_t timeoutMs) {
        (void)out; (void)timeoutMs;
        return false;
    }

    /**Close the connection. */
    virtual void close() = 0;

    /**
     * Returns true if the transport is connected.
     * @return true while the link is usable.
     */
    virtual bool isConnected() const = 0;
};

/**
 * @class ITransportServer
 * @brief Abstract server that accepts incoming transport connections.
 *
 * Implementations create new ITransport instances for each accepted connection.
 */
class ITransportServer {
public:
    virtual ~ITransportServer() = default;

    /**
     * Start listening. Returns true on success.
     * @return true when the server bound its endpoint.
     */
    virtual bool start() = 0;

    /**Stop listening and reject new connections. */
    virtual void stop() = 0;

    /**
     * Accept a new connection. Blocks until a connection arrives or stop() is called.
     * Returns nullptr if the server was stopped or an error occurred.
     * @return Transport for the new connection, or nullptr.
     */
    virtual std::unique_ptr<ITransport> accept() = 0;

    /**
     * Returns true if the server is listening.
     * @return true while the server accepts connections.
     */
    virtual bool isListening() const = 0;
};

/**
 * Factory function type for creating a serial transport.
 * Parameters: port path, baud rate.
 */
using SerialTransportFactory = std::function<
    std::unique_ptr<ITransport>(const char* port, uint32_t baudRate)>;

}} // namespace tether::io
