// SPDX-License-Identifier: Apache-2.0
//
// Publishes the simulated camera over TCP, to try the network backend without
// hardware:  network_sim_server [--jpeg] [--xml FILE] [address] [port]
// With --jpeg the images are sent compressed and mirrored, as some cameras do.
// With --xml it describes itself with that file, instead of the one of the producer.
#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <turbojpeg.h>

#include "backend/DeviceRegisters.h"
#include "backend/SimulatedBackend.h"
#include "common/Error.h"
#include "net/DeviceServer.h"

namespace {
volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }

class DecoratedSession : public rgbd::IDeviceSession {
public:
    DecoratedSession(std::unique_ptr<rgbd::IDeviceSession> source, bool jpeg, std::string xml)
        : source_(std::move(source)), useJpeg_(jpeg), xml_(std::move(xml)) {}
    ~DecoratedSession() override {
        tjFree(jpeg_);
        tjDestroy(handle_);
    }

    std::string xml() override { return xml_; }
    void readRegisters(std::uint64_t address, void* dst, std::size_t size) override {
        source_->readRegisters(address, dst, size);
    }
    void writeRegisters(std::uint64_t address, const void* src, std::size_t size) override {
        source_->writeRegisters(address, src, size);
    }
    void startStream() override { source_->startStream(); }
    void stopStream() override { source_->stopStream(); }

    bool waitFrame(rgbd::FrameInfo& info, std::chrono::milliseconds timeout) override {
        encoded_ = false;
        if (!source_->waitFrame(info, timeout)) return false;
        if (!useJpeg_ || info.pixelFormat != rgbd::reg::kPfncRGB8) return true;
        std::vector<std::uint8_t> pixels(info.payloadSize);
        std::vector<std::uint8_t> mirrored(info.payloadSize);
        source_->readPayload(pixels.data(), pixels.size());
        for (std::size_t y = 0; y < info.height; ++y)
            for (std::size_t x = 0; x < info.width; ++x)
                std::memcpy(&mirrored[3 * (y * info.width + x)],
                            &pixels[3 * ((y + 1) * info.width - 1 - x)], 3);
        if (tjCompress2(handle_, mirrored.data(), static_cast<int>(info.width), 0,
                        static_cast<int>(info.height), TJPF_RGB, &jpeg_, &size_, TJSAMP_422, 95, 0) != 0)
            throw rgbd::Error(rgbd::ErrorCode::Io, "cannot compress the image");
        info.encoding = rgbd::Encoding::JpegMirrored;
        info.encodedSize = size_;
        encoded_ = true;
        return true;
    }
    std::size_t readPayload(std::uint8_t* dst, std::size_t capacity) override {
        if (!encoded_) return source_->readPayload(dst, capacity);
        const std::size_t count = std::min<std::size_t>(capacity, size_);
        std::memcpy(dst, jpeg_, count);
        return count;
    }
    void skipPayload() override {
        if (!encoded_) source_->skipPayload();
    }

private:
    const std::unique_ptr<rgbd::IDeviceSession> source_;
    const bool useJpeg_;
    const std::string xml_;
    const tjhandle handle_ = tjInitCompress();
    unsigned char* jpeg_ = nullptr;
    unsigned long size_ = 0;
    bool encoded_ = false;
};

class DecoratedBackend : public rgbd::IDeviceBackend {
public:
    DecoratedBackend(bool jpeg, std::string xml) : jpeg_(jpeg), xml_(std::move(xml)) {}

    std::vector<rgbd::DeviceDescriptor> discover(std::chrono::milliseconds timeout) override {
        return source_.discover(timeout);
    }
    std::unique_ptr<rgbd::IDeviceSession> open(const std::string& deviceId) override {
        return std::make_unique<DecoratedSession>(source_.open(deviceId), jpeg_, xml_);
    }

private:
    const bool jpeg_;
    const std::string xml_;
    rgbd::SimulatedBackend source_;
};

std::string readFile(const char* path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error(std::string("cannot read ") + path);
    return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

}  // namespace

int main(int argc, char** argv) {
    bool jpeg = false;
    const char* xmlPath = nullptr;
    while (argc > 1) {
        const bool isXml = std::strcmp(argv[1], "--xml") == 0 && argc > 2;
        if (isXml)
            xmlPath = argv[2];
        else if (std::strcmp(argv[1], "--jpeg") == 0)
            jpeg = true;
        else
            break;
        argc -= isXml ? 2 : 1;
        argv += isXml ? 2 : 1;
    }
    const char* host = argc > 1 ? argv[1] : "127.0.0.1";
    const long port = argc > 2 ? std::strtol(argv[2], nullptr, 10) : rgbd::net::kDefaultPort;
    if (argc > 3 || port < 0 || port > 65535) {
        std::fprintf(stderr, "usage: network_sim_server [--jpeg] [--xml FILE] [address] [port]\n");
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    try {
        const auto backend = std::make_shared<DecoratedBackend>(jpeg, xmlPath ? readFile(xmlPath) : "");
        rgbd::net::DeviceServer server(backend, host, static_cast<std::uint16_t>(port));
        std::printf("listening on %s port %u\n", host, static_cast<unsigned>(server.port()));
        std::fflush(stdout);
        while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    return 0;
}
