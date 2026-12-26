// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

namespace rgbd::net {

// Initializes the sockets of the platform. Every user of this file owns one.
class SocketLibrary {
public:
    SocketLibrary();
    ~SocketLibrary();
    SocketLibrary(const SocketLibrary&) = delete;
    SocketLibrary& operator=(const SocketLibrary&) = delete;
};

// Connected TCP socket. Failures and timeouts are thrown as rgbd::Error (Io, Timeout).
class Socket {
public:
    using Milliseconds = std::chrono::milliseconds;

    Socket() = default;
    explicit Socket(std::intptr_t handle);  // takes ownership
    ~Socket() { close(); }
    Socket(Socket&& other) noexcept;
    Socket& operator=(Socket&& other) noexcept;

    static Socket connect(const std::string& host, std::uint16_t port, Milliseconds timeout);

    bool isOpen() const { return handle_ != kInvalid; }
    void close() noexcept;
    // Terminates the connection but keeps the descriptor: unlike the other
    // functions it may be called while another thread uses the socket.
    void shutdown() noexcept;

    // True also when the peer closed the connection: the next receive tells.
    bool waitReadable(Milliseconds timeout) const;
    // The timeout covers the whole transfer.
    void receive(void* dst, std::size_t size, Milliseconds timeout);
    void send(const void* src, std::size_t size, Milliseconds timeout);

private:
    static constexpr std::intptr_t kInvalid = -1;
    std::intptr_t handle_ = kInvalid;
};

class Listener {
public:
    Listener(const std::string& host, std::uint16_t port);  // port 0: any free port
    ~Listener();
    Listener(const Listener&) = delete;
    Listener& operator=(const Listener&) = delete;

    std::uint16_t port() const { return port_; }
    // Returns a closed socket if nobody connected before the timeout.
    Socket accept(std::chrono::milliseconds timeout);

private:
    std::intptr_t handle_;
    std::uint16_t port_ = 0;
};

}  // namespace rgbd::net
