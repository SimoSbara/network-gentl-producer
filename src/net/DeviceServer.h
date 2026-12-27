// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "backend/IDeviceBackend.h"
#include "net/Protocol.h"
#include "net/Socket.h"

namespace rgbd::net {

// Camera side of the protocol: publishes the first device of a backend. It has
// no access control, so it must only be reachable from a trusted network.
class DeviceServer {
public:
    DeviceServer(std::shared_ptr<IDeviceBackend> backend, const std::string& host,
                 std::uint16_t port);  // port 0: any free port
    ~DeviceServer() { stop(); }

    std::uint16_t port() const { return listener_.port(); }
    void stop();  // drops every connection

private:
    struct Connection {
        Socket socket;
        std::thread thread;
        std::atomic<bool> finished{false};
    };

    void acceptLoop() noexcept;
    void serve(Connection& connection) noexcept;
    void handleRequests(Socket& socket, bool& isOwner);
    Bytes handle(MessageType type, const Bytes& payload, bool& isOwner);
    std::uint64_t openSession();
    void closeSession();
    void stream(Socket& socket, std::uint64_t token);

    const SocketLibrary library_;
    const std::shared_ptr<IDeviceBackend> backend_;
    DeviceDescriptor descriptor_;
    Listener listener_;
    std::atomic<bool> stopping_{false};

    std::mutex mutex_;  // protects the fields below
    std::condition_variable streamEnded_;
    std::shared_ptr<IDeviceSession> session_;
    std::string xml_;  // of session_
    std::uint64_t token_ = 0;         // 0: no session, or the session is closing
    Socket* streamSocket_ = nullptr;  // connection receiving the frames, if any

    std::mutex connectionsMutex_;
    std::list<Connection> connections_;
    std::thread acceptThread_;  // last: it uses all the others
};

}  // namespace rgbd::net
