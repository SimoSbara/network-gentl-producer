// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "backend/IDeviceBackend.h"
#include "common/Error.h"
#include "net/Socket.h"

// Our own protocol between the producer and the camera: see docs/protocol.md.
namespace rgbd::net {

constexpr std::uint32_t kProtocolVersion = 2;
constexpr std::uint16_t kDefaultPort = 48210;
constexpr std::size_t kHeaderSize = 12;
constexpr std::size_t kFrameHeaderSize = 32;
// Largest message, frames excluded, and largest register access.
constexpr std::size_t kMaxMessageSize = 64 * 1024;
constexpr std::size_t kMaxRegisterAccess = 32 * 1024;
constexpr std::size_t kMaxFrameSize = 64 * 1024 * 1024;

enum class MessageType : std::uint16_t {
    Hello = 1,
    Open = 2,
    Read = 3,
    Write = 4,
    Close = 5,
    Attach = 6,
    Frame = 7,
};

enum class Status : std::uint16_t {
    Ok = 0,
    InvalidAddress = 1,
    InvalidValue = 2,
    AccessDenied = 3,
    Busy = 4,
    BadRequest = 5,
    UnsupportedVersion = 6,
    InternalError = 7,
};

Status toStatus(ErrorCode code);
[[noreturn]] void throwStatus(Status status);

struct Header {
    MessageType type{};
    Status status = Status::Ok;
    std::size_t size = 0;  // of the payload that follows
};

using Bytes = std::vector<std::uint8_t>;

// Little endian serialization.
class Writer {
public:
    Writer& u16(std::uint16_t value) { return integer(value, 2); }
    Writer& u32(std::uint32_t value) { return integer(value, 4); }
    Writer& u64(std::uint64_t value) { return integer(value, 8); }
    Writer& string(const std::string& value);  // u16 length, then UTF-8
    Writer& bytes(const void* data, std::size_t size);
    const Bytes& data() const { return data_; }

private:
    Writer& integer(std::uint64_t value, int size);
    Bytes data_;
};

// Throws Error(Io) when the data ends too early.
class Reader {
public:
    explicit Reader(const Bytes& data) : data_(data) {}
    std::uint16_t u16() { return static_cast<std::uint16_t>(integer(2)); }
    std::uint32_t u32() { return static_cast<std::uint32_t>(integer(4)); }
    std::uint64_t u64() { return integer(8); }
    std::string string();
    const std::uint8_t* take(std::size_t size);
    std::size_t left() const { return data_.size() - position_; }

private:
    std::uint64_t integer(int size);
    const Bytes& data_;
    std::size_t position_ = 0;
};

Bytes encodeHeader(const Header& header);
void sendMessage(Socket& socket, MessageType type, Status status, const Bytes& payload,
                 std::chrono::milliseconds timeout);
// Throws Error(Io) if the header is malformed or announces more than maxSize bytes.
Header receiveHeader(Socket& socket, std::size_t maxSize, std::chrono::milliseconds timeout);

Bytes encodeDescriptor(const DeviceDescriptor& descriptor);
DeviceDescriptor decodeDescriptor(Reader& reader);

Bytes encodeFrameInfo(const FrameInfo& info);
// Validates every field: the GenTL layer trusts them.
FrameInfo decodeFrameInfo(const Bytes& data, std::size_t transferSize);

}  // namespace rgbd::net
