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

struct Format {
    std::uint32_t component;
    std::uint32_t pixelFormat;
    std::uint32_t width;
    std::uint32_t height;
    std::uint32_t bytesPerPixel;

    constexpr std::uint32_t rowSize() const { return width * bytesPerPixel; }
    constexpr std::uint32_t payloadSize() const { return rowSize() * height; }
};

constexpr Format kFormats[] = {
    {reg::kComponentRange, reg::kPfncCoord3D_C16, 512, 424, 2},
    {reg::kComponentInfrared, reg::kPfncMono16, 512, 424, 2},
    {reg::kComponentIntensity, reg::kPfncRGB8, 960, 540, 3},
};

const Format& findFormat(std::uint32_t component) {
    for (const Format& format : kFormats)
        if (format.component == component) return format;
    throw Error(ErrorCode::InvalidValue, "unsupported component");
}

struct DepthRange {
    std::uint32_t min = 500;
    std::uint32_t max = reg::kDepthLimit;
};

const DeviceDescriptor& descriptor() {
    static const DeviceDescriptor d{"RGBD-SIM-0001", "RGBD GenTL Project", "Simulated Kinect v2",
                                    "SIM0001", RGBD_VERSION, false};
    return d;
}

// Every image is a gradient with a square moving to the right. The tests rebuild
// them from the frame id: keep tests/harvester/test_producer.py in sync.
bool insideSquare(const Format& format, std::uint64_t frameId, std::uint32_t x, std::uint32_t y) {
    const std::uint32_t size = format.width / 8;
    const std::uint32_t top = (format.height - size) / 2;
    const auto left =
        static_cast<std::uint32_t>(frameId * (format.width / 128) % (format.width - size));
    return y >= top && y < top + size && x >= left && x < left + size;
}

void store16(std::uint8_t* dst, std::uint32_t value) {
    dst[0] = static_cast<std::uint8_t>(value);
    dst[1] = static_cast<std::uint8_t>(value >> 8);
}

void renderRow(const Format& format, const DepthRange& range, std::uint64_t frameId,
               std::uint32_t y, std::uint8_t* row) {
    for (std::uint32_t x = 0; x < format.width; ++x, row += format.bytesPerPixel) {
        const bool square = insideSquare(format, frameId, x, y);
        switch (format.component) {
            case reg::kComponentRange: {  // a slanted plane, invalid on the left
                std::uint32_t depth = square ? 800 : 1500 + 2 * x + y;
                if (x < 16 || depth < range.min || depth > range.max) depth = 0;
                store16(row, depth);
                break;
            }
            case reg::kComponentInfrared:
                store16(row, square ? 60000 : 64 * x + 32 * y);
                break;
            default:  // RGB
                row[0] = static_cast<std::uint8_t>(square ? 255 : x / 4);
                row[1] = static_cast<std::uint8_t>(square ? 128 : y / 3);
                row[2] = static_cast<std::uint8_t>(square ? 0 : 64);
        }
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
        registers_.addU32(
            reg::kComponentSelector, [this] { return format_->component; },
            [this](std::uint32_t value) {
                const Format& format = findFormat(value);
                if (&format == format_) return;
                if (acquiring_ || paramsLocked_ != 0)
                    throw Error(ErrorCode::AccessDenied, "the component is locked while acquiring");
                format_ = &format;
            });
        registers_.addU32(reg::kPixelFormat, [this] { return format_->pixelFormat; });
        registers_.addU32(reg::kWidth, [this] { return format_->width; });
        registers_.addU32(reg::kHeight, [this] { return format_->height; });
        registers_.addU32(reg::kPayloadSize, [this] { return format_->payloadSize(); });
        registers_.addU32(
            reg::kDepthRangeMin, [this] { return range_.min; },
            [this](std::uint32_t value) {
                if (value > range_.max)
                    throw Error(ErrorCode::InvalidValue, "DepthRangeMin is above DepthRangeMax");
                range_.min = value;
            });
        registers_.addU32(
            reg::kDepthRangeMax, [this] { return range_.max; },
            [this](std::uint32_t value) {
                if (value < range_.min || value > reg::kDepthLimit)
                    throw Error(ErrorCode::InvalidValue, "DepthRangeMax out of range");
                range_.max = value;
            });
        registers_.addU32(
            reg::kAcquisitionStart, [] { return 0u; },
            [this](std::uint32_t value) {
                if (value == 0 || acquiring_) return;
                acquiring_ = true;
                baseTime_ = Clock::now();
                baseFrame_ = 0;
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
        registers_.addU32(
            reg::kFrameRateMilliHz, [this] { return frameRateMilliHz_; },
            [this](std::uint32_t value) {
                if (value < reg::kMinFrameRateMilliHz || value > reg::kMaxFrameRateMilliHz)
                    throw Error(ErrorCode::InvalidValue, "frame rate out of range");
                if (acquiring_) {
                    // The new period counts from the last frame produced at the old one.
                    const std::int64_t produced = producedSinceBase();
                    baseTime_ += framePeriod() * produced;
                    baseFrame_ += produced;
                }
                frameRateMilliHz_ = value;
                changed_.notify_all();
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
        const std::int64_t latest = baseFrame_ + producedSinceBase() - 1;
        const std::int64_t frame = std::max(nextFrame_, latest);
        nextFrame_ = frame + 1;
        current_ = {format_, range_, static_cast<std::uint64_t>(frame)};

        info.frameId = current_.id;
        info.timestampNs = static_cast<std::uint64_t>(
            std::chrono::nanoseconds(dueTime(frame).time_since_epoch()).count());
        info.pixelFormat = format_->pixelFormat;
        info.width = format_->width;
        info.height = format_->height;
        info.payloadSize = format_->payloadSize();
        return true;
    }

    std::size_t readPayload(std::uint8_t* dst, std::size_t capacity) override {
        const Format& format = *current_.format;
        const std::size_t total = std::min<std::size_t>(capacity, format.payloadSize());
        std::vector<std::uint8_t> row(format.rowSize());
        std::size_t done = 0;
        for (std::uint32_t y = 0; done < total; ++y) {
            renderRow(format, current_.range, current_.id, y, row.data());
            const std::size_t count = std::min(total - done, row.size());
            std::memcpy(dst + done, row.data(), count);
            done += count;
        }
        return done;
    }

    void skipPayload() override {}

private:
    // Snapshot of the settings the current frame was captured with.
    struct Frame {
        const Format* format = nullptr;
        DepthRange range;
        std::uint64_t id = 0;
    };

    // The functions below require mutex_. Frame n is ready at dueTime(n).
    Clock::duration framePeriod() const {
        return std::chrono::duration_cast<Clock::duration>(
            std::chrono::nanoseconds(1'000'000'000'000LL / frameRateMilliHz_));
    }
    std::int64_t producedSinceBase() const { return (Clock::now() - baseTime_) / framePeriod(); }
    Clock::time_point dueTime(std::int64_t frame) const {
        return baseTime_ + framePeriod() * (frame - baseFrame_ + 1);
    }

    std::mutex mutex_;
    std::condition_variable changed_;
    RegisterMap registers_;
    bool acquiring_ = false;
    std::uint32_t paramsLocked_ = 0;
    const Format* format_ = &findFormat(reg::kComponentRange);
    DepthRange range_;
    std::uint32_t frameRateMilliHz_ = reg::kMaxFrameRateMilliHz;
    Clock::time_point baseTime_{};
    std::int64_t baseFrame_ = 0;  // first frame after baseTime_
    std::int64_t nextFrame_ = 0;
    Frame current_;  // acquisition thread only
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
