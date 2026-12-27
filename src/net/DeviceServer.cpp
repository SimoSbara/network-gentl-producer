// SPDX-License-Identifier: Apache-2.0
#include "net/DeviceServer.h"

#include <random>

#include "backend/DeviceRegisters.h"

namespace rgbd::net {
namespace {

using std::chrono::milliseconds;

constexpr std::size_t kMaxConnections = 16;
constexpr milliseconds kPollTime{100};
constexpr milliseconds kFramePollTime{20};
constexpr milliseconds kTransferTimeout{5000};
constexpr milliseconds kDiscoverTimeout{5000};
// Connections that neither open the camera nor receive frames are closed.
constexpr std::chrono::seconds kIdleTimeout{10};

std::uint64_t newToken() {
    std::random_device random;
    std::uint64_t token = 0;
    while (token == 0) token = (static_cast<std::uint64_t>(random()) << 32) | random();
    return token;
}

}  // namespace

DeviceServer::DeviceServer(std::shared_ptr<IDeviceBackend> backend, const std::string& host,
                           std::uint16_t port)
    : backend_(std::move(backend)), listener_(host, port) {
    const auto devices = backend_->discover(kDiscoverTimeout);
    if (devices.empty()) throw Error(ErrorCode::NotFound, "no camera to publish");
    descriptor_ = devices.front();
    acceptThread_ = std::thread(&DeviceServer::acceptLoop, this);
}

void DeviceServer::stop() {
    stopping_ = true;
    if (acceptThread_.joinable()) acceptThread_.join();
    std::lock_guard<std::mutex> lock(connectionsMutex_);
    for (auto& connection : connections_) connection.socket.shutdown();
    for (auto& connection : connections_) connection.thread.join();
    connections_.clear();
}

void DeviceServer::acceptLoop() noexcept {
    while (!stopping_) {
        try {
            Socket socket = listener_.accept(kPollTime);
            std::lock_guard<std::mutex> lock(connectionsMutex_);
            for (auto it = connections_.begin(); it != connections_.end();) {
                if (it->finished) {
                    it->thread.join();
                    it = connections_.erase(it);
                } else {
                    ++it;
                }
            }
            if (!socket.isOpen() || connections_.size() >= kMaxConnections) continue;
            Connection& connection = connections_.emplace_back();
            connection.socket = std::move(socket);
            try {
                connection.thread = std::thread(&DeviceServer::serve, this, std::ref(connection));
            } catch (...) {
                connections_.pop_back();
            }
        } catch (...) {  // a client that gave up, or resources that may come back
            std::this_thread::sleep_for(kPollTime);
        }
    }
}

void DeviceServer::serve(Connection& connection) noexcept {
    bool isOwner = false;
    try {
        handleRequests(connection.socket, isOwner);
    } catch (...) {  // connection closed or malformed message
    }
    if (isOwner) closeSession();
    connection.socket.shutdown();  // the descriptor is released by the accept loop
    connection.finished = true;
}

void DeviceServer::handleRequests(Socket& socket, bool& isOwner) {
    bool greeted = false;
    const auto idleDeadline = std::chrono::steady_clock::now() + kIdleTimeout;
    while (!stopping_) {
        if (!socket.waitReadable(kPollTime)) {
            if (!isOwner && std::chrono::steady_clock::now() > idleDeadline) return;
            continue;
        }
        const Header header = receiveHeader(socket, kMaxMessageSize, kTransferTimeout);
        Bytes payload(header.size);
        socket.receive(payload.data(), payload.size(), kTransferTimeout);

        if (header.type == MessageType::Hello) {
            greeted = payload.size() == 4 && Reader(payload).u32() == kProtocolVersion;
            DeviceDescriptor descriptor = descriptor_;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                descriptor.busy = session_ != nullptr;
            }
            sendMessage(socket, header.type, greeted ? Status::Ok : Status::UnsupportedVersion,
                        encodeDescriptor(descriptor), kTransferTimeout);
            continue;
        }
        if (greeted && !isOwner && header.type == MessageType::Attach && payload.size() == 8)
            return stream(socket, Reader(payload).u64());

        Bytes reply;
        Status status = Status::BadRequest;
        if (greeted) {
            try {
                reply = handle(header.type, payload, isOwner);
                status = Status::Ok;
            } catch (const Error& error) {
                status = toStatus(error.code());
            } catch (...) {
                status = Status::InternalError;
            }
        }
        sendMessage(socket, header.type, status, reply, kTransferTimeout);
    }
}

Bytes DeviceServer::handle(MessageType type, const Bytes& payload, bool& isOwner) {
    if (type == MessageType::Open) {
        const std::uint64_t token = openSession();
        isOwner = true;
        return Writer().u64(token).u32(static_cast<std::uint32_t>(xml_.size())).data();
    }
    if (!isOwner) throw Error(ErrorCode::AccessDenied, "the camera is not open");
    Reader reader(payload);
    switch (type) {
        // session_ and xml_ are only replaced by the connection that owns them: this one.
        case MessageType::Read: {
            const std::uint64_t address = reader.u64();
            const std::size_t size = reader.u32();
            if (size > kMaxRegisterAccess) throw Error(ErrorCode::InvalidAddress, "too long");
            if (address >= reg::kRemoteXmlBase) {
                const std::uint64_t offset = address - reg::kRemoteXmlBase;
                if (offset > xml_.size() || size > xml_.size() - offset)
                    throw Error(ErrorCode::InvalidAddress, "read beyond the XML description");
                const auto begin = xml_.begin() + static_cast<std::ptrdiff_t>(offset);
                return Bytes(begin, begin + static_cast<std::ptrdiff_t>(size));
            }
            Bytes data(size);
            session_->readRegisters(address, data.data(), size);
            return data;
        }
        case MessageType::Write: {
            const std::uint64_t address = reader.u64();
            const std::size_t size = reader.left();
            if (address >= reg::kRemoteXmlBase)
                throw Error(ErrorCode::AccessDenied, "the XML area is read-only");
            session_->writeRegisters(address, reader.take(size), size);
            return {};
        }
        case MessageType::Close:
            isOwner = false;
            closeSession();
            return {};
        default: throw Error(ErrorCode::Io, "unknown request");
    }
}

std::uint64_t DeviceServer::openSession() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (session_) throw Error(ErrorCode::Busy, "the camera is already open");
    const std::uint64_t token = newToken();
    std::shared_ptr<IDeviceSession> session = backend_->open(descriptor_.id);
    std::string xml = session->xml();
    if (xml.size() > kMaxXmlSize) throw Error(ErrorCode::InvalidValue, "the XML is too large");
    session_ = std::move(session);
    xml_ = std::move(xml);
    token_ = token;
    return token;
}

void DeviceServer::closeSession() {
    std::unique_lock<std::mutex> lock(mutex_);
    token_ = 0;
    if (streamSocket_) streamSocket_->shutdown();
    streamEnded_.wait(lock, [this] { return !streamSocket_; });
    session_.reset();
}

void DeviceServer::stream(Socket& socket, std::uint64_t token) {
    std::shared_ptr<IDeviceSession> session;
    {
        std::unique_lock<std::mutex> lock(mutex_);
        const auto valid = [&] { return token != 0 && token == token_; };
        // A client that restarts may be faster than the end of its last stream.
        if (valid() && streamSocket_) {
            streamSocket_->shutdown();
            streamEnded_.wait(lock, [&] { return !streamSocket_ || !valid(); });
        }
        if (valid()) {
            session = session_;
            streamSocket_ = &socket;
        }
    }
    if (!session) {
        sendMessage(socket, MessageType::Attach, Status::AccessDenied, {}, kTransferTimeout);
        return;
    }

    try {
        session->startStream();
        sendMessage(socket, MessageType::Attach, Status::Ok, {}, kTransferTimeout);
        Bytes pixels;
        // The client sends nothing more: a readable socket was closed.
        while (!stopping_ && !socket.waitReadable(milliseconds(0))) {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                if (token != token_) break;
            }
            FrameInfo info;
            if (!session->waitFrame(info, kFramePollTime)) continue;
            pixels.resize(info.transferSize());
            if (session->readPayload(pixels.data(), pixels.size()) != pixels.size()) continue;
            Bytes head = encodeHeader({MessageType::Frame, Status::Ok, kFrameHeaderSize + pixels.size()});
            const Bytes frameHeader = encodeFrameInfo(info);
            head.insert(head.end(), frameHeader.begin(), frameHeader.end());
            socket.send(head.data(), head.size(), kTransferTimeout);
            socket.send(pixels.data(), pixels.size(), kTransferTimeout);
        }
    } catch (...) {  // the client went away: it needs no message
    }
    try {
        session->stopStream();
    } catch (...) {
    }
    session.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    streamSocket_ = nullptr;
    streamEnded_.notify_all();
}

}  // namespace rgbd::net
