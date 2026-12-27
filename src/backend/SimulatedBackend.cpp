// SPDX-License-Identifier: Apache-2.0
#include "backend/SimulatedBackend.h"

#include <algorithm>
#include <condition_variable>
#include <cstring>
#include <mutex>

#include "backend/DeviceRegisters.h"
#include "common/Error.h"
#include "common/RegisterMap.h"

namespace rgbd {
namespace {

using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kImageWidth = 960;
constexpr std::uint32_t kImageHeight = 540;
constexpr std::uint32_t kRowSize = 3 * kImageWidth;  // RGB8
constexpr std::uint32_t kImageSize = kRowSize * kImageHeight;
constexpr Clock::duration kFramePeriod =
    std::chrono::duration_cast<Clock::duration>(std::chrono::nanoseconds(1'000'000'000 / 30));

const DeviceDescriptor& descriptor() {
    static const DeviceDescriptor d{"RGBD-SIM-0001", "RGBD GenTL Project", "Simulated camera",
                                    "SIM0001", RGBD_VERSION, false};
    return d;
}

// Every image is an RGB8 gradient with a square moving to the right. The tests rebuild
// them from the frame id: keep tests/harvester/test_producer.py in sync.
void renderRow(std::uint64_t frameId, std::uint32_t y, std::uint8_t* row) {
    constexpr std::uint32_t size = kImageWidth / 8;
    constexpr std::uint32_t top = (kImageHeight - size) / 2;
    const auto left =
        static_cast<std::uint32_t>(frameId * (kImageWidth / 128) % (kImageWidth - size));
    for (std::uint32_t x = 0; x < kImageWidth; ++x, row += 3) {
        const bool square = y >= top && y < top + size && x >= left && x < left + size;
        row[0] = static_cast<std::uint8_t>(square ? 255 : x / 4);
        row[1] = static_cast<std::uint8_t>(square ? 128 : y / 3);
        row[2] = static_cast<std::uint8_t>(square ? 0 : 64);
    }
}

class SimulatedSession : public IDeviceSession {
public:
    SimulatedSession() {
        registers_.addString(reg::kVendorName, [] { return descriptor().vendor; });
        registers_.addString(reg::kModelName, [] { return descriptor().model; });
        registers_.addString(reg::kDeviceVersion, [] { return descriptor().version; });
        registers_.addString(reg::kSerialNumber, [] { return descriptor().serial; });
        registers_.addString(reg::kFirmwareVersion, [] { return descriptor().version; });
        registers_.addU32(reg::kPixelFormat, [] { return reg::kPfncRGB8; });
        registers_.addU32(reg::kWidth, [] { return kImageWidth; });
        registers_.addU32(reg::kHeight, [] { return kImageHeight; });
        registers_.addU32(reg::kPayloadSize, [] { return kImageSize; });
        registers_.addU32(
            reg::kAcquisitionStart, [] { return 0u; },
            [this](std::uint32_t value) {
                if (value == 0 || acquiring_) return;
                acquiring_ = true;
                baseTime_ = Clock::now();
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
        const std::int64_t latest = (Clock::now() - baseTime_) / kFramePeriod - 1;
        const std::int64_t frame = std::max(nextFrame_, latest);
        nextFrame_ = frame + 1;
        current_ = static_cast<std::uint64_t>(frame);

        info.frameId = current_;
        info.timestampNs = static_cast<std::uint64_t>(
            std::chrono::nanoseconds(dueTime(frame).time_since_epoch()).count());
        info.pixelFormat = reg::kPfncRGB8;
        info.width = kImageWidth;
        info.height = kImageHeight;
        info.payloadSize = kImageSize;
        return true;
    }

    std::size_t readPayload(std::uint8_t* dst, std::size_t capacity) override {
        const std::size_t total = std::min<std::size_t>(capacity, kImageSize);
        std::vector<std::uint8_t> row(kRowSize);
        std::size_t done = 0;
        for (std::uint32_t y = 0; done < total; ++y) {
            renderRow(current_, y, row.data());
            const std::size_t count = std::min(total - done, row.size());
            std::memcpy(dst + done, row.data(), count);
            done += count;
        }
        return done;
    }

    void skipPayload() override {}

private:
    // Frame n is ready at dueTime(n). Requires mutex_.
    Clock::time_point dueTime(std::int64_t frame) const { return baseTime_ + kFramePeriod * (frame + 1); }

    std::mutex mutex_;
    std::condition_variable changed_;
    RegisterMap registers_;
    bool acquiring_ = false;
    std::uint32_t paramsLocked_ = 0;
    Clock::time_point baseTime_{};
    std::int64_t nextFrame_ = 0;
    std::uint64_t current_ = 0;  // id; acquisition thread only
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
