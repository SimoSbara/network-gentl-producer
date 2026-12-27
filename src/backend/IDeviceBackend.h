// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rgbd {

constexpr std::size_t kMaxXmlSize = 4 * 1024 * 1024;

struct DeviceDescriptor {
    std::string id;
    std::string vendor;
    std::string model;
    std::string serial;
    std::string version;
    bool busy = false;  // open in another application
};

// How a camera sends the pixels of a frame. The values are those of the protocol.
enum class Encoding : std::uint32_t {
    None = 0,
    Jpeg = 1,          // of an RGB8 image
    JpegMirrored = 2,  // the same, to be flipped left to right after decoding
};

struct FrameInfo {
    std::uint64_t frameId = 0;
    std::uint64_t timestampNs = 0;
    std::uint32_t pixelFormat = 0;  // PFNC 32-bit value
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::size_t payloadSize = 0;  // of the pixels, decoded
    // Only between a camera and DeviceServer: the sessions given to the GenTL
    // modules decode the pixels.
    Encoding encoding = Encoding::None;
    std::size_t encodedSize = 0;  // unless the encoding is None

    std::size_t transferSize() const {
        return encoding == Encoding::None ? payloadSize : encodedSize;
    }
};

// An open device. Errors are reported by throwing rgbd::Error.
//
// Register functions may be called from any thread. waitFrame, readPayload and
// skipPayload are called by a single acquisition thread, possibly at the same
// time as register accesses.
class IDeviceSession {
public:
    virtual ~IDeviceSession() = default;

    // GenICam XML description of the registers, at most kMaxXmlSize bytes. If it
    // is empty the producer uses xml/remote_device.xml. It never changes.
    virtual std::string xml() { return {}; }

    virtual void readRegisters(std::uint64_t address, void* dst, std::size_t size) = 0;
    virtual void writeRegisters(std::uint64_t address, const void* src, std::size_t size) = 0;

    // Host side of the stream. The device itself is started and stopped through
    // its AcquisitionStart/AcquisitionStop registers.
    virtual void startStream() = 0;
    virtual void stopStream() = 0;

    // Returns false on timeout. After true, exactly one of readPayload or
    // skipPayload must be called before the next waitFrame.
    virtual bool waitFrame(FrameInfo& info, std::chrono::milliseconds timeout) = 0;
    // Stores at most `capacity` bytes, consumes the whole frame and returns the
    // number of bytes stored.
    virtual std::size_t readPayload(std::uint8_t* dst, std::size_t capacity) = 0;
    virtual void skipPayload() = 0;
};

class IDeviceBackend {
public:
    virtual ~IDeviceBackend() = default;

    virtual std::vector<DeviceDescriptor> discover(std::chrono::milliseconds timeout) = 0;
    virtual std::unique_ptr<IDeviceSession> open(const std::string& deviceId) = 0;
};

}  // namespace rgbd
