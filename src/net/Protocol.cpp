// SPDX-License-Identifier: Apache-2.0
#include "net/Protocol.h"

#include <cstring>

#include "backend/DeviceRegisters.h"

namespace rgbd::net {
namespace {

constexpr std::uint8_t kMagic[4] = {'R', 'G', 'B', 'D'};

[[noreturn]] void malformed(const char* what) {
    throw Error(ErrorCode::Io, std::string("malformed message: ") + what);
}

}  // namespace

Status toStatus(ErrorCode code) {
    switch (code) {
        case ErrorCode::InvalidAddress: return Status::InvalidAddress;
        case ErrorCode::InvalidValue: return Status::InvalidValue;
        case ErrorCode::AccessDenied: return Status::AccessDenied;
        case ErrorCode::Busy: return Status::Busy;
        case ErrorCode::Io:
        case ErrorCode::Timeout:
        case ErrorCode::NotFound: break;
    }
    return Status::InternalError;
}

void throwStatus(Status status) {
    switch (status) {
        case Status::InvalidAddress: throw Error(ErrorCode::InvalidAddress, "invalid address");
        case Status::InvalidValue: throw Error(ErrorCode::InvalidValue, "invalid value");
        case Status::AccessDenied: throw Error(ErrorCode::AccessDenied, "access denied");
        case Status::Busy: throw Error(ErrorCode::Busy, "the camera is in use by another client");
        case Status::UnsupportedVersion:
            throw Error(ErrorCode::Io, "the camera uses another version of the protocol");
        default:
            throw Error(ErrorCode::Io, "the camera replied with error " +
                                           std::to_string(static_cast<unsigned>(status)));
    }
}

Writer& Writer::integer(std::uint64_t value, int size) {
    for (int i = 0; i < size; ++i) data_.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
    return *this;
}

Writer& Writer::string(const std::string& value) {
    const std::size_t size = value.size() < 0xFFFF ? value.size() : 0xFFFF;
    return u16(static_cast<std::uint16_t>(size)).bytes(value.data(), size);
}

Writer& Writer::bytes(const void* data, std::size_t size) {
    const auto* first = static_cast<const std::uint8_t*>(data);
    data_.insert(data_.end(), first, first + size);
    return *this;
}

const std::uint8_t* Reader::take(std::size_t size) {
    if (size > left()) malformed("too short");
    const std::uint8_t* data = data_.data() + position_;
    position_ += size;
    return data;
}

std::uint64_t Reader::integer(int size) {
    const std::uint8_t* data = take(static_cast<std::size_t>(size));
    std::uint64_t value = 0;
    for (int i = 0; i < size; ++i) value |= static_cast<std::uint64_t>(data[i]) << (8 * i);
    return value;
}

std::string Reader::string() {
    const std::size_t size = u16();
    const std::uint8_t* data = take(size);
    return std::string(data, data + size);
}

Bytes encodeHeader(const Header& header) {
    Writer writer;
    writer.bytes(kMagic, sizeof(kMagic))
        .u16(static_cast<std::uint16_t>(header.type))
        .u16(static_cast<std::uint16_t>(header.status))
        .u32(static_cast<std::uint32_t>(header.size));
    return writer.data();
}

void sendMessage(Socket& socket, MessageType type, Status status, const Bytes& payload,
                 std::chrono::milliseconds timeout) {
    Bytes message = encodeHeader({type, status, payload.size()});
    message.insert(message.end(), payload.begin(), payload.end());
    socket.send(message.data(), message.size(), timeout);
}

Header receiveHeader(Socket& socket, std::size_t maxSize, std::chrono::milliseconds timeout) {
    Bytes data(kHeaderSize);
    socket.receive(data.data(), data.size(), timeout);
    if (std::memcmp(data.data(), kMagic, sizeof(kMagic)) != 0) malformed("wrong signature");
    Reader reader(data);
    reader.take(sizeof(kMagic));
    Header header;
    header.type = static_cast<MessageType>(reader.u16());
    header.status = static_cast<Status>(reader.u16());
    header.size = reader.u32();
    if (header.size > maxSize) malformed("too long");
    return header;
}

Bytes encodeDescriptor(const DeviceDescriptor& d) {
    Writer writer;
    writer.u32(kProtocolVersion).u32(d.busy ? 1 : 0);
    writer.string(d.id).string(d.vendor).string(d.model).string(d.serial).string(d.version);
    return writer.data();
}

DeviceDescriptor decodeDescriptor(Reader& reader) {
    if (reader.u32() != kProtocolVersion) throwStatus(Status::UnsupportedVersion);
    DeviceDescriptor d;
    d.busy = reader.u32() != 0;
    d.id = reader.string();
    d.vendor = reader.string();
    d.model = reader.string();
    d.serial = reader.string();
    d.version = reader.string();
    if (d.id.empty()) malformed("empty device id");
    return d;
}

Bytes encodeFrameInfo(const FrameInfo& info) {
    Writer writer;
    writer.u64(info.frameId).u64(info.timestampNs);
    writer.u32(info.pixelFormat).u32(info.width).u32(info.height);
    writer.u32(static_cast<std::uint32_t>(info.encoding));
    return writer.data();
}

FrameInfo decodeFrameInfo(const Bytes& data, std::size_t transferSize) {
    Reader reader(data);
    FrameInfo info;
    info.frameId = reader.u64();
    info.timestampNs = reader.u64();
    info.pixelFormat = reader.u32();
    info.width = reader.u32();
    info.height = reader.u32();
    const std::uint32_t encoding = reader.u32();
    // Bits 16-23 of a PFNC value are the bits per pixel.
    const std::uint64_t bits = (info.pixelFormat >> 16) & 0xFF;
    if (info.width == 0 || info.height == 0 || info.width > 0xFFFF || info.height > 0xFFFF ||
        bits == 0)
        malformed("inconsistent frame");
    const std::uint64_t pixelBits = bits * info.width * info.height;
    if (encoding == static_cast<std::uint32_t>(Encoding::None)) {
        if (pixelBits != 8ULL * transferSize) malformed("inconsistent frame");
        info.payloadSize = transferSize;
        return info;
    }
    if (encoding > static_cast<std::uint32_t>(Encoding::JpegMirrored) ||
        info.pixelFormat != reg::kPfncRGB8 || transferSize == 0 || pixelBits > 8ULL * kMaxFrameSize)
        malformed("unsupported encoding");
    info.encoding = static_cast<Encoding>(encoding);
    info.payloadSize = static_cast<std::size_t>(pixelBits / 8);
    info.encodedSize = transferSize;
    return info;
}

}  // namespace rgbd::net
