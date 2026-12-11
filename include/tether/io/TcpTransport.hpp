/**
 * @file TcpTransport.hpp
 * @brief TCP transport implementation for the Tether IO protocol.
 *
 * Provides a TCP-based transport using POSIX sockets.  This implementation
 * works on Linux, macOS, and ESP-IDF (lwIP).
 *
 * @copyright Copyright (C) 2025-2026 Tether Authors
 */
#pragma once

#include "tether/io/Transport.hpp"
#include <cstdint>
#include <atomic>
#include <string>

namespace tether { namespace io {

/**
 * @class TcpTransport
 * @brief A single TCP connection transport.
 *
 * Constructed with an already-connected socket fd. Takes ownership of the fd.
 */
class TcpTransport : public ITransport {
public:
    /**
     * @brief Construct from an already-connected socket fd (takes ownership).
     * @param fd  Connected socket.
     */
    explicit TcpTransport(int fd);
    ~TcpTransport() override;

    bool send(const uint8_t* data, size_t len) override;
    size_t receive(uint8_t* buf, size_t maxLen, uint32_t timeoutMs) override;
    size_t receiveUs(uint8_t* buf, size_t maxLen, uint32_t timeoutUs) override;
    void close() override;
    bool isConnected() const override;

private:
    int fd_;
    std::atomic<bool> connected_{true};
};

/**
 * @brief Connect to a remote host and return a connected TcpTransport.
 *
 * Resolves `host` (name or IPv4/IPv6 literal) via getaddrinfo and tries
 * each address in order with a per-attempt deadline bounded by
 * `timeoutMs`.  Returns nullptr when no address connects in time.
 * @param host       Host name or IP literal.
 * @param port       TCP port.
 * @param timeoutMs  Per-attempt connect deadline.
 * @return connected transport, or nullptr on failure.
 */
std::unique_ptr<TcpTransport> tcpConnect(const char* host, uint16_t port,
                                         uint32_t timeoutMs = 5000);

/** Connect to a Unix-domain SOCK_STREAM path.  Returns a transport
 *  wrapping the connected fd (the TcpTransport byte-stream ops work
 *  unchanged on UDS), or nullptr on failure. */
std::unique_ptr<TcpTransport> unixConnect(const char* path,
                                          uint32_t timeoutMs = 5000);

/**
 * @class TcpTransportServer
 * @brief TCP server that listens on a port and accepts connections.
 */
class TcpTransportServer : public ITransportServer {
public:
    /**
     * @param port TCP port to listen on.
     * @param bindAddress IPv4 address to listen on (e.g. "127.0.0.1" for
     *        loopback only).  Empty or "0.0.0.0" binds all interfaces.
     * @param backlog Listen backlog (default 4).
     */
    explicit TcpTransportServer(uint16_t port, std::string bindAddress = {},
                                int backlog = 4);
    ~TcpTransportServer() override;

    bool start() override;
    void stop() override;
    std::unique_ptr<ITransport> accept() override;
    bool isListening() const override;

private:
    uint16_t port_;
    std::string bindAddress_;
    int backlog_;
    std::atomic<int> listenFd_{-1};
    std::atomic<bool> listening_{false};
};

/** Unix-domain SOCK_STREAM listener.  The path is unlinked on start
 *  (stale socket) and on stop. */
class UnixTransportServer : public ITransportServer {
public:
    explicit UnixTransportServer(std::string path, int backlog = 4);
    ~UnixTransportServer() override;

    bool start() override;
    void stop() override;
    std::unique_ptr<ITransport> accept() override;
    bool isListening() const override;

private:
    std::string path_;
    int backlog_;
    std::atomic<int> listenFd_{-1};
    std::atomic<bool> listening_{false};
};

}} // namespace tether::io
