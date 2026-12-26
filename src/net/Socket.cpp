// SPDX-License-Identifier: Apache-2.0
#include "net/Socket.h"

#include <algorithm>
#include <memory>
#include <utility>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "common/Error.h"

namespace rgbd::net {
namespace {

using Clock = std::chrono::steady_clock;
using std::chrono::milliseconds;

#ifdef _WIN32
using Native = SOCKET;
using Length = int;
constexpr int kSendFlags = 0;
int lastError() { return WSAGetLastError(); }
bool isPending(int error) { return error == WSAEWOULDBLOCK; }
bool isInterrupted(int error) { return error == WSAEINTR; }
int pollOne(WSAPOLLFD& entry, int timeout) { return WSAPoll(&entry, 1, timeout); }
using PollEntry = WSAPOLLFD;
void closeNative(Native s) { closesocket(s); }
bool setNonBlocking(Native s) {
    u_long on = 1;
    return ioctlsocket(s, FIONBIO, &on) == 0;
}
constexpr int kShutdownBoth = SD_BOTH;
#else
using Native = int;
using Length = std::size_t;
constexpr int kSendFlags = MSG_NOSIGNAL;
int lastError() { return errno; }
bool isPending(int error) {
    return error == EAGAIN || error == EWOULDBLOCK || error == EINPROGRESS;
}
bool isInterrupted(int error) { return error == EINTR; }
using PollEntry = pollfd;
int pollOne(PollEntry& entry, int timeout) { return ::poll(&entry, 1, timeout); }
void closeNative(Native s) { ::close(s); }
bool setNonBlocking(Native s) {
    return fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK) == 0 &&
           fcntl(s, F_SETFD, FD_CLOEXEC) == 0;
}
constexpr int kShutdownBoth = SHUT_RDWR;
#endif

Native native(std::intptr_t handle) { return static_cast<Native>(handle); }

[[noreturn]] void fail(const std::string& what) {
    throw Error(ErrorCode::Io, what + " (error " + std::to_string(lastError()) + ")");
}

milliseconds remaining(Clock::time_point deadline) {
    const auto left = std::chrono::ceil<milliseconds>(deadline - Clock::now());
    return std::max(left, milliseconds(0));
}

// Any event counts, errors included: the following operation reports them.
bool wait(Native s, short events, milliseconds timeout) {
    const auto deadline = Clock::now() + timeout;
    for (;;) {
        PollEntry entry{};
        entry.fd = s;
        entry.events = events;
        const int result = pollOne(entry, static_cast<int>(remaining(deadline).count()));
        if (result > 0) return true;
        if (result == 0) return false;
        if (!isInterrupted(lastError())) fail("poll failed");
    }
}

void setOption(Native s, int level, int name, int value) {
    setsockopt(s, level, name, reinterpret_cast<const char*>(&value), sizeof(value));
}

void configure(Native s) {
    if (!setNonBlocking(s)) fail("cannot configure the socket");
    setOption(s, IPPROTO_TCP, TCP_NODELAY, 1);
    // Detects within about 6 seconds a peer that vanished, e.g. an unplugged cable.
    setOption(s, SOL_SOCKET, SO_KEEPALIVE, 1);
    setOption(s, IPPROTO_TCP, TCP_KEEPIDLE, 3);
    setOption(s, IPPROTO_TCP, TCP_KEEPINTVL, 1);
    setOption(s, IPPROTO_TCP, TCP_KEEPCNT, 3);
}

struct FreeAddresses {
    void operator()(addrinfo* list) const { freeaddrinfo(list); }
};
using Addresses = std::unique_ptr<addrinfo, FreeAddresses>;

Addresses resolve(const std::string& host, std::uint16_t port, int flags) {
    addrinfo hints{};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_protocol = IPPROTO_TCP;
    hints.ai_flags = flags | AI_NUMERICSERV;
    addrinfo* list = nullptr;
    if (getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &list) != 0)
        throw Error(ErrorCode::Io, "cannot resolve " + host);
    return Addresses(list);
}

bool isValid(std::intptr_t handle) { return handle != -1; }

std::intptr_t createSocket(const addrinfo& address) {
    return static_cast<std::intptr_t>(
        ::socket(address.ai_family, address.ai_socktype, address.ai_protocol));
}

}  // namespace

SocketLibrary::SocketLibrary() {
#ifdef _WIN32
    WSADATA data;
    if (WSAStartup(MAKEWORD(2, 2), &data) != 0) throw Error(ErrorCode::Io, "WSAStartup failed");
#endif
}

SocketLibrary::~SocketLibrary() {
#ifdef _WIN32
    WSACleanup();
#endif
}

// --- Socket ----------------------------------------------------------------

Socket::Socket(std::intptr_t handle) : handle_(handle) {
    try {
        configure(native(handle_));
    } catch (...) {
        close();
        throw;
    }
}

Socket::Socket(Socket&& other) noexcept : handle_(std::exchange(other.handle_, kInvalid)) {}

Socket& Socket::operator=(Socket&& other) noexcept {
    if (this != &other) {
        close();
        handle_ = std::exchange(other.handle_, kInvalid);
    }
    return *this;
}

void Socket::close() noexcept {
    if (isOpen()) closeNative(native(std::exchange(handle_, kInvalid)));
}

void Socket::shutdown() noexcept {
    if (isOpen()) ::shutdown(native(handle_), kShutdownBoth);
}

Socket Socket::connect(const std::string& host, std::uint16_t port, Milliseconds timeout) {
    const auto deadline = Clock::now() + timeout;
    const Addresses addresses = resolve(host, port, 0);
    int left = 0;
    for (const addrinfo* a = addresses.get(); a; a = a->ai_next) ++left;
    for (const addrinfo* a = addresses.get(); a; a = a->ai_next, --left) {
        const std::intptr_t handle = createSocket(*a);
        if (!isValid(handle)) continue;
        Socket socket(handle);
        const Native s = native(handle);
        if (::connect(s, a->ai_addr, static_cast<socklen_t>(a->ai_addrlen)) != 0) {
            // Shares the time left, so that a dead address does not use it all.
            if (!isPending(lastError()) || !wait(s, POLLOUT, remaining(deadline) / left)) continue;
            int error = 0;
            socklen_t size = sizeof(error);
            if (getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&error), &size) != 0 ||
                error != 0)
                continue;
        }
        return socket;
    }
    throw Error(ErrorCode::Io, "cannot connect to " + host + " port " + std::to_string(port));
}

bool Socket::waitReadable(Milliseconds timeout) const {
    if (!isOpen()) throw Error(ErrorCode::Io, "the connection is closed");
    return wait(native(handle_), POLLIN, timeout);
}

void Socket::receive(void* dst, std::size_t size, Milliseconds timeout) {
    if (!isOpen()) throw Error(ErrorCode::Io, "the connection is closed");
    const auto deadline = Clock::now() + timeout;
    auto* out = static_cast<char*>(dst);
    while (size > 0) {
        const auto chunk = static_cast<Length>(std::min<std::size_t>(size, 1 << 30));
        const auto count = ::recv(native(handle_), out, chunk, 0);
        if (count > 0) {
            out += count;
            size -= static_cast<std::size_t>(count);
        } else if (count == 0) {
            throw Error(ErrorCode::Io, "the peer closed the connection");
        } else if (isPending(lastError())) {
            if (!wait(native(handle_), POLLIN, remaining(deadline)))
                throw Error(ErrorCode::Timeout, "timeout while receiving");
        } else if (!isInterrupted(lastError())) {
            fail("receive failed");
        }
    }
}

void Socket::send(const void* src, std::size_t size, Milliseconds timeout) {
    if (!isOpen()) throw Error(ErrorCode::Io, "the connection is closed");
    const auto deadline = Clock::now() + timeout;
    const auto* in = static_cast<const char*>(src);
    while (size > 0) {
        const auto chunk = static_cast<Length>(std::min<std::size_t>(size, 1 << 30));
        const auto count = ::send(native(handle_), in, chunk, kSendFlags);
        if (count >= 0) {
            in += count;
            size -= static_cast<std::size_t>(count);
        } else if (isPending(lastError())) {
            if (!wait(native(handle_), POLLOUT, remaining(deadline)))
                throw Error(ErrorCode::Timeout, "timeout while sending");
        } else if (!isInterrupted(lastError())) {
            fail("send failed");
        }
    }
}

// --- Listener --------------------------------------------------------------

Listener::Listener(const std::string& host, std::uint16_t port) : handle_(-1) {
    const Addresses addresses = resolve(host, port, AI_PASSIVE);
    handle_ = createSocket(*addresses);
    if (!isValid(handle_)) fail("cannot create the socket");
    const Native s = native(handle_);
#ifdef _WIN32
    setOption(s, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, 1);
#else
    setOption(s, SOL_SOCKET, SO_REUSEADDR, 1);
#endif
    sockaddr_storage bound{};
    socklen_t size = sizeof(bound);
    if (!setNonBlocking(s) ||
        ::bind(s, addresses->ai_addr, static_cast<socklen_t>(addresses->ai_addrlen)) != 0 ||
        ::listen(s, 16) != 0 || getsockname(s, reinterpret_cast<sockaddr*>(&bound), &size) != 0) {
        const int error = lastError();
        closeNative(s);
        throw Error(ErrorCode::Io, "cannot listen on " + host + " port " + std::to_string(port) +
                                       " (error " + std::to_string(error) + ")");
    }
    port_ = ntohs(bound.ss_family == AF_INET6
                      ? reinterpret_cast<const sockaddr_in6&>(bound).sin6_port
                      : reinterpret_cast<const sockaddr_in&>(bound).sin_port);
}

Listener::~Listener() { closeNative(native(handle_)); }

Socket Listener::accept(std::chrono::milliseconds timeout) {
    if (!wait(native(handle_), POLLIN, timeout)) return {};
    const auto handle = static_cast<std::intptr_t>(::accept(native(handle_), nullptr, nullptr));
    return isValid(handle) ? Socket(handle) : Socket();
}

}  // namespace rgbd::net
