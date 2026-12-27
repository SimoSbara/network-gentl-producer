// SPDX-License-Identifier: Apache-2.0
#include "backend/NetworkBackend.h"

#include <algorithm>
#include <mutex>
#include <optional>
#include <thread>

#include "backend/DeviceRegisters.h"
#include "common/Error.h"
#include "net/JpegDecoder.h"
#include "net/Protocol.h"

namespace rgbd {
namespace {

using net::Bytes;
using net::MessageType;
using net::Reader;
using net::Socket;
using net::Status;
using net::Writer;
using std::chrono::milliseconds;

constexpr milliseconds kConnectTimeout{2000};
constexpr milliseconds kReplyTimeout{3000};
constexpr milliseconds kCloseTimeout{1000};
constexpr milliseconds kFrameTimeout{5000};

// Sends a request and returns the payload of the reply, or throws its status.
Bytes request(Socket& socket, MessageType type, const Bytes& payload, milliseconds timeout) {
    net::sendMessage(socket, type, Status::Ok, payload, timeout);
    const net::Header header = net::receiveHeader(socket, net::kMaxMessageSize, timeout);
    Bytes reply(header.size);
    socket.receive(reply.data(), reply.size(), timeout);
    if (header.type != type) throw Error(ErrorCode::Io, "unexpected reply");
    if (header.status != Status::Ok) net::throwStatus(header.status);
    return reply;
}

DeviceDescriptor hello(Socket& socket, milliseconds timeout) {
    const Bytes reply = request(socket, MessageType::Hello,
                                Writer().u32(net::kProtocolVersion).data(), timeout);
    Reader reader(reply);
    return net::decodeDescriptor(reader);
}

class NetworkSession : public IDeviceSession {
public:
    NetworkSession(const Endpoint& endpoint, const std::string& deviceId) : endpoint_(endpoint) {
        control_ = connect();
        if (hello(control_, kReplyTimeout).id != deviceId)
            throw Error(ErrorCode::NotFound, "another camera answers at the address of " + deviceId);
        const Bytes reply = request(control_, MessageType::Open, {}, kReplyTimeout);
        Reader reader(reply);
        token_ = reader.u64();
        const std::size_t size = reader.u32();
        if (size > kMaxXmlSize) throw Error(ErrorCode::Io, "the XML of the camera is too large");
        xml_.resize(size);
        for (std::size_t done = 0; done < size;) {
            const std::size_t count = std::min(size - done, net::kMaxRegisterAccess);
            readRegisters(reg::kRemoteXmlBase + done, &xml_[done], count);
            done += count;
        }
    }

    std::string xml() override { return xml_; }

    ~NetworkSession() override {
        // Waits for the reply, so that the camera can be opened again at once.
        try {
            stream_.close();
            if (control_.isOpen()) request(control_, MessageType::Close, {}, kCloseTimeout);
        } catch (...) {
        }
    }

    void readRegisters(std::uint64_t address, void* dst, std::size_t size) override {
        if (size > net::kMaxRegisterAccess)
            throw Error(ErrorCode::InvalidAddress, "register access too long");
        const Bytes reply = control(MessageType::Read,
                                    Writer().u64(address).u32(static_cast<std::uint32_t>(size)).data());
        if (reply.size() != size) throw Error(ErrorCode::Io, "unexpected size of the registers");
        std::copy(reply.begin(), reply.end(), static_cast<std::uint8_t*>(dst));
    }

    void writeRegisters(std::uint64_t address, const void* src, std::size_t size) override {
        if (size > net::kMaxRegisterAccess)
            throw Error(ErrorCode::InvalidAddress, "register access too long");
        control(MessageType::Write, Writer().u64(address).bytes(src, size).data());
    }

    void startStream() override {
        Socket socket = connect();
        hello(socket, kReplyTimeout);
        request(socket, MessageType::Attach, Writer().u64(token_).data(), kReplyTimeout);
        stream_ = std::move(socket);
        left_ = 0;
    }

    void stopStream() override { stream_.close(); }

    bool waitFrame(FrameInfo& info, milliseconds timeout) override {
        if (!stream_.waitReadable(timeout)) return false;
        const net::Header header =
            net::receiveHeader(stream_, net::kFrameHeaderSize + net::kMaxFrameSize, kFrameTimeout);
        if (header.type != MessageType::Frame || header.size < net::kFrameHeaderSize)
            throw Error(ErrorCode::Io, "unexpected message in the stream");
        Bytes data(net::kFrameHeaderSize);
        stream_.receive(data.data(), data.size(), kFrameTimeout);
        info = net::decodeFrameInfo(data, header.size - net::kFrameHeaderSize);
        left_ = info.transferSize();
        frame_ = info;
        return true;
    }

    std::size_t readPayload(std::uint8_t* dst, std::size_t capacity) override {
        if (frame_.encoding != Encoding::None) return readJpeg(dst, capacity);
        const std::size_t count = std::min(capacity, left_);
        stream_.receive(dst, count, kFrameTimeout);
        left_ -= count;
        skipPayload();
        return count;
    }

    void skipPayload() override {
        Bytes scratch(std::min<std::size_t>(left_, 64 * 1024));
        while (left_ > 0) {
            const std::size_t count = std::min(left_, scratch.size());
            stream_.receive(scratch.data(), count, kFrameTimeout);
            left_ -= count;
        }
    }

private:
    Socket connect() const { return Socket::connect(endpoint_.host, endpoint_.port, kConnectTimeout); }

    // A damaged image stores nothing: the frame is incomplete, the stream goes on.
    std::size_t readJpeg(std::uint8_t* dst, std::size_t capacity) {
        jpeg_.resize(left_);
        stream_.receive(jpeg_.data(), jpeg_.size(), kFrameTimeout);
        left_ = 0;
        const bool mirrored = frame_.encoding == Encoding::JpegMirrored;
        const auto decode = [&](std::uint8_t* pixels) {
            return decoder_.decode(jpeg_.data(), jpeg_.size(), frame_.width, frame_.height, mirrored,
                                   pixels);
        };
        if (capacity >= frame_.payloadSize) return decode(dst) ? frame_.payloadSize : 0;
        Bytes pixels(frame_.payloadSize);
        if (!decode(pixels.data())) return 0;
        std::copy_n(pixels.begin(), capacity, dst);
        return capacity;
    }

    Bytes control(MessageType type, const Bytes& payload) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!control_.isOpen()) throw Error(ErrorCode::Io, "the connection to the camera was lost");
        try {
            return request(control_, type, payload, kReplyTimeout);
        } catch (const Error& error) {
            // After a late or malformed reply the connection is out of step.
            if (error.code() != ErrorCode::Io && error.code() != ErrorCode::Timeout) throw;
            control_.close();
            throw Error(ErrorCode::Io, std::string("connection lost: ") + error.what());
        }
    }

    const Endpoint endpoint_;
    std::mutex mutex_;  // protects control_
    Socket control_;
    std::uint64_t token_ = 0;
    std::string xml_;
    // Used only by the acquisition thread, or while it is not running.
    Socket stream_;
    std::size_t left_ = 0;  // bytes of the current frame still to be received
    FrameInfo frame_;
    Bytes jpeg_;
    net::JpegDecoder decoder_;
};

}  // namespace

std::vector<Endpoint> parseEndpoints(const std::string& text) {
    const auto invalid = [](const std::string& item) {
        return Error(ErrorCode::InvalidValue, "invalid camera address \"" + item + "\"");
    };
    std::vector<Endpoint> endpoints;
    for (std::size_t begin = 0; begin <= text.size();) {
        const std::size_t end = std::min(text.find(',', begin), text.size());
        std::string item = text.substr(begin, end - begin);
        begin = end + 1;
        item.erase(0, item.find_first_not_of(" \t"));
        item.erase(item.find_last_not_of(" \t") + 1);
        if (item.empty()) continue;

        Endpoint endpoint{item, net::kDefaultPort};
        std::string port;
        std::size_t colon = item.rfind(':');
        if (item.front() == '[') {
            const std::size_t bracket = item.find(']');
            if (bracket == std::string::npos) throw invalid(item);
            endpoint.host = item.substr(1, bracket - 1);
            if (bracket + 1 < item.size() && item[bracket + 1] != ':') throw invalid(item);
            colon = bracket + 1 < item.size() ? bracket + 1 : std::string::npos;
        } else if (colon != std::string::npos) {
            endpoint.host = item.substr(0, colon);
        }
        if (colon != std::string::npos) {
            port = item.substr(colon + 1);
            if (port.empty() || port.size() > 5 ||
                port.find_first_not_of("0123456789") != std::string::npos)
                throw invalid(item);
            const unsigned long value = std::stoul(port);
            if (value == 0 || value > 65535) throw invalid(item);
            endpoint.port = static_cast<std::uint16_t>(value);
        }
        // An IPv6 address needs the brackets: its last group is not a port.
        if (endpoint.host.empty() ||
            (item.front() != '[' && endpoint.host.find(':') != std::string::npos))
            throw invalid(item);
        endpoints.push_back(std::move(endpoint));
    }
    return endpoints;
}

NetworkBackend::NetworkBackend(std::vector<Endpoint> endpoints) : endpoints_(std::move(endpoints)) {}

std::vector<DeviceDescriptor> NetworkBackend::discover(milliseconds timeout) {
    // In parallel: a camera that is switched off costs the whole timeout.
    std::vector<std::optional<DeviceDescriptor>> answers(endpoints_.size());
    const auto ask = [&](std::size_t i) noexcept {
        try {
            const auto deadline = std::chrono::steady_clock::now() + timeout;
            Socket socket = Socket::connect(endpoints_[i].host, endpoints_[i].port, timeout);
            const auto left = std::chrono::duration_cast<milliseconds>(
                deadline - std::chrono::steady_clock::now());
            answers[i] = hello(socket, std::max(left, milliseconds(1)));
        } catch (...) {  // unreachable, or not one of our cameras
        }
    };
    struct Threads : std::vector<std::thread> {
        ~Threads() {
            for (auto& thread : *this) thread.join();
        }
    };
    {
        Threads threads;
        threads.reserve(endpoints_.size());
        for (std::size_t i = 0; i < endpoints_.size(); ++i) threads.emplace_back(ask, i);
    }

    std::vector<DeviceDescriptor> found;
    for (std::size_t i = 0; i < answers.size(); ++i) {
        if (!answers[i]) continue;
        const bool duplicate = std::any_of(found.begin(), found.end(), [&](const auto& other) {
            return other.id == answers[i]->id;
        });
        if (duplicate) continue;  // the same camera listed twice
        known_[answers[i]->id] = endpoints_[i];
        found.push_back(std::move(*answers[i]));
    }
    return found;
}

std::unique_ptr<IDeviceSession> NetworkBackend::open(const std::string& deviceId) {
    const auto it = known_.find(deviceId);
    if (it == known_.end()) throw Error(ErrorCode::NotFound, "unknown device " + deviceId);
    return std::make_unique<NetworkSession>(it->second, deviceId);
}

}  // namespace rgbd
