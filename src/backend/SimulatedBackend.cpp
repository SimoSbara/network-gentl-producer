// SPDX-License-Identifier: Apache-2.0
#include "backend/SimulatedBackend.h"

#include <algorithm>
#include <array>
#include <condition_variable>
#include <cstring>
#include <mutex>

#include "backend/DeviceRegisters.h"
#include "common/Error.h"
#include "common/RegisterMap.h"

namespace rgbd {
namespace {

using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kDepthWidth = 512;
constexpr std::uint32_t kDepthHeight = 424;
constexpr std::uint32_t kFrameRateMilliHz = 30000;
constexpr std::chrono::nanoseconds kFramePeriod{1'000'000'000'000LL / kFrameRateMilliHz};

const DeviceDescriptor& descriptor() {
    static const DeviceDescriptor d{"RGBD-SIM-0001", "RGBD GenTL Project", "Simulated Kinect v2",
                                    "SIM0001", RGBD_VERSION};
    return d;
}

// Depth in millimetres. A slanted plane, a square moving 4 pixels per frame and
// an invalid (zero) band on the left. The tests rebuild this image from the
// frame id: keep tests/harvester/test_producer.py in sync.
void renderDepthRow(std::uint64_t frameId, std::uint32_t y, std::uint16_t* row) {
    constexpr std::uint32_t kSquare = 64;
    constexpr std::uint32_t kSquareTop = 180;
    const auto left = static_cast<std::uint32_t>((frameId * 4) % (kDepthWidth - kSquare));
    const bool squareRow = y >= kSquareTop && y < kSquareTop + kSquare;
    for (std::uint32_t x = 0; x < kDepthWidth; ++x) {
        std::uint32_t depth = 1500 + 2 * x + y;
        if (squareRow && x >= left && x < left + kSquare) depth = 800;
        if (x < 16) depth = 0;
        row[x] = static_cast<std::uint16_t>(depth);
    }
}

class SimulatedSession : public IDeviceSession {
public:
    SimulatedSession() {
        registers_.addString(reg::kVendorName, [] { return descriptor().vendor; });
        registers_.addString(reg::kModelName, [] { return descriptor().model; });
        registers_.addString(reg::kDeviceVersion, [] { return descriptor().version; });
        registers_.addString(reg::kSerialNumber, [] { return descriptor().serial; });
        registers_.addU32(
            reg::kComponentSelector, [] { return reg::kComponentRange; },
            [](std::uint32_t value) {
                if (value != reg::kComponentRange)
                    throw Error(ErrorCode::InvalidValue, "unsupported component");
            });
        registers_.addU32(reg::kPixelFormat, [] { return reg::kPfncCoord3D_C16; });
        registers_.addU32(reg::kWidth, [] { return kDepthWidth; });
        registers_.addU32(reg::kHeight, [] { return kDepthHeight; });
        registers_.addU32(reg::kPayloadSize, [] { return kPayloadSize; });
        registers_.addU32(
            reg::kAcquisitionStart, [] { return 0u; },
            [this](std::uint32_t value) {
                if (value == 0 || acquiring_) return;
                acquiring_ = true;
                startTime_ = Clock::now();
                nextFrame_ = 0;
                changed_.notify_all();
            });
        registers_.addU32(
            reg::kAcquisitionStop, [] { return 0u; },
            [this](std::uint32_t value) {
                if (value != 0) acquiring_ = false;
            });
        registers_.addU32(
            reg::kTLParamsLocked, [this] { return paramsLocked_; },
            [this](std::uint32_t value) {
                if (value > 1) throw Error(ErrorCode::InvalidValue, "TLParamsLocked is 0 or 1");
                paramsLocked_ = value;
            });
        registers_.addU32(reg::kFrameRateMilliHz, [] { return kFrameRateMilliHz; });
    }

    void readRegisters(std::uint64_t address, void* dst, std::size_t size) override {
        std::lock_guard<std::mutex> lock(mutex_);
        registers_.read(address, dst, size);
    }

    void writeRegisters(std::uint64_t address, const void* src, std::size_t size) override {
        std::lock_guard<std::mutex> lock(mutex_);
        registers_.write(address, src, size);
    }

    void startStream() override {}
    void stopStream() override {}

    bool waitFrame(FrameInfo& info, std::chrono::milliseconds timeout) override {
        const auto deadline = Clock::now() + timeout;
        std::unique_lock<std::mutex> lock(mutex_);
        for (;;) {
            const auto now = Clock::now();
            if (acquiring_ && now >= dueTime(nextFrame_)) break;
            if (now >= deadline) return false;
            changed_.wait_until(lock, acquiring_ ? std::min(deadline, dueTime(nextFrame_)) : deadline);
        }
        // Like a real sensor, frames nobody waited for are gone: jump to the latest.
        const auto elapsed = Clock::now() - startTime_;
        const auto latest = static_cast<std::uint64_t>(elapsed / kFramePeriod) - 1;
        currentFrame_ = std::max(nextFrame_, latest);
        nextFrame_ = currentFrame_ + 1;

        info.frameId = currentFrame_;
        info.timestampNs = static_cast<std::uint64_t>(
            std::chrono::nanoseconds(dueTime(currentFrame_).time_since_epoch()).count());
        info.pixelFormat = reg::kPfncCoord3D_C16;
        info.width = kDepthWidth;
        info.height = kDepthHeight;
        info.payloadSize = kPayloadSize;
        return true;
    }

    std::size_t readPayload(std::uint8_t* dst, std::size_t capacity) override {
        const std::size_t total = std::min<std::size_t>(capacity, kPayloadSize);
        std::array<std::uint16_t, kDepthWidth> row;  // little endian hosts only
        std::size_t done = 0;
        for (std::uint32_t y = 0; done < total; ++y) {
            renderDepthRow(currentFrame_, y, row.data());
            const std::size_t count = std::min(total - done, sizeof(row));
            std::memcpy(dst + done, row.data(), count);
            done += count;
        }
        return done;
    }

    void skipPayload() override {}

private:
    static constexpr std::uint32_t kPayloadSize = kDepthWidth * kDepthHeight * 2;

    Clock::time_point dueTime(std::uint64_t frame) const {
        return startTime_ + kFramePeriod * static_cast<std::int64_t>(frame + 1);
    }

    std::mutex mutex_;
    std::condition_variable changed_;
    RegisterMap registers_;
    bool acquiring_ = false;
    std::uint32_t paramsLocked_ = 0;
    Clock::time_point startTime_{};
    std::uint64_t nextFrame_ = 0;
    std::uint64_t currentFrame_ = 0;  // acquisition thread only
};

}  // namespace

std::vector<DeviceDescriptor> SimulatedBackend::discover(std::chrono::milliseconds) {
    return {descriptor()};
}

std::unique_ptr<IDeviceSession> SimulatedBackend::open(const std::string& deviceId) {
    if (deviceId != descriptor().id) throw Error(ErrorCode::NotFound, "unknown device " + deviceId);
    return std::make_unique<SimulatedSession>();
}

}  // namespace rgbd
