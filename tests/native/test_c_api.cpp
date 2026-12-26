// SPDX-License-Identifier: Apache-2.0
//
// Loads the .cti like a consumer does and checks the parts of the C interface
// that Harvester does not exercise: exports, error codes, events, flushes.
// With the argument "network" the camera is behind a server in this process.
#include <GenTL_v1_6.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "backend/NetworkBackend.h"
#include "backend/SimulatedBackend.h"
#include "common/Error.h"
#include "net/DeviceServer.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif

using namespace GenTL;

#define CHECK(condition)                                                         \
    do {                                                                         \
        if (!(condition)) {                                                      \
            std::printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #condition);  \
            std::fflush(stdout);                                                 \
            std::_Exit(1);                                                       \
        }                                                                        \
    } while (0)
#define CHECK_EQ(actual, expected)                                               \
    do {                                                                         \
        const long long a = (actual), e = (expected);                            \
        if (a != e) {                                                            \
            std::printf("%s:%d: %s is %lld, expected %lld\n", __FILE__, __LINE__, #actual, a, e); \
            std::fflush(stdout);                                                 \
            std::_Exit(1);                                                       \
        }                                                                        \
    } while (0)
#define OK(call) CHECK_EQ(call, GC_ERR_SUCCESS)

namespace {

#ifdef _WIN32
HMODULE g_library;
void* symbol(const char* name) { return reinterpret_cast<void*>(GetProcAddress(g_library, name)); }
bool load(const char* path) { return (g_library = LoadLibraryA(path)) != nullptr; }
void unload() { FreeLibrary(g_library); }
void setVariable(const char* name, const std::string& value) { SetEnvironmentVariableA(name, value.c_str()); }
#else
void* g_library;
void* symbol(const char* name) { return dlsym(g_library, name); }
bool load(const char* path) { return (g_library = dlopen(path, RTLD_NOW | RTLD_LOCAL)) != nullptr; }
void unload() { dlclose(g_library); }
void setVariable(const char* name, const std::string& value) { setenv(name, value.c_str(), 1); }
#endif

// The whole GenTL 1.6 interface.
#define GENTL_FUNCTIONS(X)                                                                        \
    X(GCGetInfo) X(GCGetLastError) X(GCInitLib) X(GCCloseLib) X(GCReadPort) X(GCWritePort)        \
    X(GCGetPortURL) X(GCGetPortInfo) X(GCRegisterEvent) X(GCUnregisterEvent) X(EventGetData)      \
    X(EventGetDataInfo) X(EventGetInfo) X(EventFlush) X(EventKill) X(TLOpen) X(TLClose)           \
    X(TLGetInfo) X(TLGetNumInterfaces) X(TLGetInterfaceID) X(TLGetInterfaceInfo)                  \
    X(TLOpenInterface) X(TLUpdateInterfaceList) X(IFClose) X(IFGetInfo) X(IFGetNumDevices)        \
    X(IFGetDeviceID) X(IFUpdateDeviceList) X(IFGetDeviceInfo) X(IFOpenDevice) X(DevGetPort)       \
    X(DevGetNumDataStreams) X(DevGetDataStreamID) X(DevOpenDataStream) X(DevGetInfo) X(DevClose)  \
    X(DSAnnounceBuffer) X(DSAllocAndAnnounceBuffer) X(DSFlushQueue) X(DSStartAcquisition)         \
    X(DSStopAcquisition) X(DSGetInfo) X(DSGetBufferID) X(DSClose) X(DSRevokeBuffer)               \
    X(DSQueueBuffer) X(DSGetBufferInfo) X(GCGetNumPortURLs) X(GCGetPortURLInfo)                   \
    X(GCReadPortStacked) X(GCWritePortStacked) X(DSGetBufferChunkData) X(IFGetParentTL)           \
    X(DevGetParentIF) X(DSGetParentDev) X(DSGetNumBufferParts) X(DSGetBufferPartInfo)             \
    X(DSAnnounceCompositeBuffer) X(DSGetBufferInfoStacked) X(DSGetBufferPartInfoStacked)          \
    X(DSGetNumFlows) X(DSGetFlowInfo) X(DSGetNumBufferSegments) X(DSGetBufferSegmentInfo)

struct Api {
#define DECLARE(name) P##name name = nullptr;
    GENTL_FUNCTIONS(DECLARE)
} gc;

void resolveAll() {
#define RESOLVE(name)                                        \
    gc.name = reinterpret_cast<P##name>(symbol(#name));      \
    if (!gc.name) std::printf("missing export %s\n", #name); \
    CHECK(gc.name);
    GENTL_FUNCTIONS(RESOLVE)
}

constexpr std::size_t kPayload = 512 * 424 * 2;
constexpr std::uint64_t kAcquisitionStart = 0x2000;
constexpr std::uint64_t kAcquisitionStop = 0x2004;
constexpr std::uint64_t kTLParamsLocked = 0x2008;
constexpr std::uint64_t kFrameRate = 0x200C;
constexpr std::uint64_t kComponentSelector = 0x1000;
constexpr std::uint64_t kDepthRangeMin = 0x1014;
constexpr std::uint64_t kDepthRangeMax = 0x1018;

struct Session {
    TL_HANDLE tl = nullptr;
    IF_HANDLE iface = nullptr;
    DEV_HANDLE device = nullptr;
    PORT_HANDLE remote = nullptr;
    DS_HANDLE stream = nullptr;

    explicit Session(DEVICE_ACCESS_FLAGS access = DEVICE_ACCESS_EXCLUSIVE) {
        OK(gc.TLOpen(&tl));
        bool8_t changed = false;
        OK(gc.TLUpdateInterfaceList(tl, &changed, 100));
        CHECK(changed);
        char id[64];
        std::size_t size = sizeof(id);
        OK(gc.TLGetInterfaceID(tl, 0, id, &size));
        OK(gc.TLOpenInterface(tl, id, &iface));
        OK(gc.IFUpdateDeviceList(iface, &changed, 100));
        CHECK(changed);
        size = sizeof(id);
        OK(gc.IFGetDeviceID(iface, 0, id, &size));
        OK(gc.IFOpenDevice(iface, id, access, &device));
        CHECK_EQ(gc.IFOpenDevice(iface, id, access, &device), GC_ERR_RESOURCE_IN_USE);
        OK(gc.DevGetPort(device, &remote));
        OK(gc.DevOpenDataStream(device, "Stream0", &stream));
    }
    GC_ERROR writeRemote(std::uint64_t address, std::uint32_t value) const {
        std::size_t size = 4;
        return gc.GCWritePort(remote, address, &value, &size);
    }
    template <typename T>
    T streamInfo(STREAM_INFO_CMD cmd) const {
        T value{};
        INFO_DATATYPE type;
        std::size_t size = sizeof(value);
        OK(gc.DSGetInfo(stream, cmd, &type, &value, &size));
        return value;
    }
    template <typename T>
    T bufferInfo(BUFFER_HANDLE buffer, BUFFER_INFO_CMD cmd) const {
        T value{};
        INFO_DATATYPE type;
        std::size_t size = sizeof(value);
        OK(gc.DSGetBufferInfo(stream, buffer, cmd, &type, &value, &size));
        return value;
    }
};

GC_ERROR nextBuffer(EVENT_HANDLE event, EVENT_NEW_BUFFER_DATA* data, std::uint64_t timeout) {
    std::size_t size = sizeof(*data);
    return gc.EventGetData(event, data, &size, timeout);
}

void testLibrary() {
    TL_HANDLE tl = nullptr;
    CHECK_EQ(gc.TLOpen(&tl), GC_ERR_NOT_INITIALIZED);
    CHECK_EQ(gc.GCCloseLib(), GC_ERR_NOT_INITIALIZED);
    OK(gc.GCInitLib());
    CHECK_EQ(gc.GCInitLib(), GC_ERR_RESOURCE_IN_USE);

    GC_ERROR code = GC_ERR_SUCCESS;
    char text[256];
    std::size_t size = sizeof(text);
    OK(gc.GCGetLastError(&code, text, &size));
    CHECK_EQ(code, GC_ERR_RESOURCE_IN_USE);
    std::thread([] {  // the last error is thread local
        GC_ERROR other = GC_ERR_ERROR;
        char message[64];
        std::size_t length = sizeof(message);
        OK(gc.GCGetLastError(&other, message, &length));
        CHECK_EQ(other, GC_ERR_SUCCESS);
        CHECK(std::string(message) == "No Error");
    }).join();

    // Size query, then too small, then exact.
    INFO_DATATYPE type;
    size = 0;
    OK(gc.GCGetInfo(TL_INFO_TLTYPE, &type, nullptr, &size));
    CHECK_EQ(size, sizeof("Custom"));
    std::size_t small = size - 1;
    CHECK_EQ(gc.GCGetInfo(TL_INFO_TLTYPE, &type, text, &small), GC_ERR_BUFFER_TOO_SMALL);
    OK(gc.GCGetInfo(TL_INFO_TLTYPE, &type, text, &size));
    CHECK(std::string(text) == "Custom");
    CHECK_EQ(type, INFO_DATATYPE_STRING);
    CHECK_EQ(gc.GCGetInfo(TL_INFO_TLTYPE, &type, text, nullptr), GC_ERR_INVALID_PARAMETER);
    CHECK_EQ(gc.GCGetInfo(12345, &type, text, &size), GC_ERR_NOT_IMPLEMENTED);
    OK(gc.GCCloseLib());
}

void testHandlesAndPorts() {
    OK(gc.GCInitLib());
    {
        Session s;
        TL_HANDLE other = nullptr;
        CHECK_EQ(gc.TLOpen(&other), GC_ERR_RESOURCE_IN_USE);
        CHECK_EQ(gc.TLOpen(nullptr), GC_ERR_INVALID_PARAMETER);
        CHECK_EQ(gc.IFClose(nullptr), GC_ERR_INVALID_HANDLE);
        CHECK_EQ(gc.IFClose(s.device), GC_ERR_INVALID_HANDLE);
        CHECK_EQ(gc.DevClose(s.remote), GC_ERR_INVALID_HANDLE);
        CHECK_EQ(gc.TLOpenInterface(s.tl, "nope", &other), GC_ERR_INVALID_ID);
        CHECK_EQ(gc.IFOpenDevice(s.iface, "nope", DEVICE_ACCESS_CONTROL, &other), GC_ERR_INVALID_ID);
        void* parent = nullptr;
        OK(gc.DSGetParentDev(s.stream, &parent));
        CHECK(parent == s.device);
        OK(gc.DevGetParentIF(s.device, &parent));
        CHECK(parent == s.iface);
        OK(gc.IFGetParentTL(s.iface, &parent));
        CHECK(parent == s.tl);

        // Every module exposes a readable XML description.
        for (PORT_HANDLE port : {s.tl, s.iface, s.device, s.remote, s.stream}) {
            std::uint64_t address = 0, length = 0;
            INFO_DATATYPE type;
            std::size_t size = 8;
            OK(gc.GCGetPortURLInfo(port, 0, URL_INFO_FILE_REGISTER_ADDRESS, &type, &address, &size));
            size = 8;
            OK(gc.GCGetPortURLInfo(port, 0, URL_INFO_FILE_SIZE, &type, &length, &size));
            std::string xml(static_cast<std::size_t>(length), '\0');
            size = xml.size();
            OK(gc.GCReadPort(port, address, &xml[0], &size));
            CHECK(xml.compare(0, 5, "<?xml") == 0);
            CHECK(xml.find("</RegisterDescription>") != std::string::npos);
            size = 2;
            CHECK_EQ(gc.GCReadPort(port, address + length - 1, &xml[0], &size), GC_ERR_INVALID_ADDRESS);
            size = 4;
            CHECK_EQ(gc.GCReadPort(port, 0x0, &xml[0], &size), GC_ERR_INVALID_ADDRESS);
            CHECK_EQ(gc.GCReadPort(port, ~0ULL, &xml[0], &size), GC_ERR_INVALID_ADDRESS);
        }

        CHECK_EQ(s.writeRemote(0x1008, 640), GC_ERR_ACCESS_DENIED);   // Width is read-only
        CHECK_EQ(s.writeRemote(0x1000, 99), GC_ERR_INVALID_VALUE);    // unknown component
        std::uint32_t width = 0, height = 0, dummy = 0;
        PORT_REGISTER_STACK_ENTRY entries[] = {{0x1008, &width, 4}, {0x100C, &height, 4}, {0x0, &dummy, 4}};
        std::size_t count = 2;
        OK(gc.GCReadPortStacked(s.remote, entries, &count));
        CHECK(width == 512 && height == 424);
        count = 3;
        CHECK_EQ(gc.GCReadPortStacked(s.remote, entries, &count), GC_ERR_INVALID_ADDRESS);
        CHECK_EQ(count, 2);

        // Components: the payload follows the selector, which locks while acquiring.
        const std::size_t payloads[] = {960 * 540 * 3, kPayload, 0, kPayload};
        for (std::uint32_t component : {0u, 1u, 3u}) {
            OK(s.writeRemote(kComponentSelector, component));
            CHECK_EQ(s.streamInfo<std::size_t>(STREAM_INFO_PAYLOAD_SIZE), payloads[component]);
        }
        CHECK_EQ(s.writeRemote(kComponentSelector, 2), GC_ERR_INVALID_VALUE);  // Ultraviolet
        OK(s.writeRemote(kAcquisitionStart, 1));
        CHECK_EQ(s.writeRemote(kComponentSelector, 1), GC_ERR_ACCESS_DENIED);
        OK(s.writeRemote(kAcquisitionStop, 1));
        OK(s.writeRemote(kTLParamsLocked, 1));
        CHECK_EQ(s.writeRemote(kComponentSelector, 1), GC_ERR_ACCESS_DENIED);
        OK(s.writeRemote(kTLParamsLocked, 0));

        // The device checks the limits by itself, whatever the consumer does.
        CHECK_EQ(s.writeRemote(kDepthRangeMin, 8001), GC_ERR_INVALID_VALUE);
        CHECK_EQ(s.writeRemote(kDepthRangeMax, 8001), GC_ERR_INVALID_VALUE);
        CHECK_EQ(s.writeRemote(kDepthRangeMax, 499), GC_ERR_INVALID_VALUE);
        CHECK_EQ(s.writeRemote(kFrameRate, 0), GC_ERR_INVALID_VALUE);
        CHECK_EQ(s.writeRemote(kFrameRate, 30001), GC_ERR_INVALID_VALUE);

        // Closing the system closes everything below it.
        OK(gc.TLClose(s.tl));
        CHECK_EQ(gc.DSClose(s.stream), GC_ERR_INVALID_HANDLE);
        CHECK_EQ(gc.TLClose(s.tl), GC_ERR_INVALID_HANDLE);
    }
    {
        Session s(DEVICE_ACCESS_READONLY);
        CHECK_EQ(s.writeRemote(kAcquisitionStart, 1), GC_ERR_ACCESS_DENIED);
    }
    OK(gc.GCCloseLib());  // with the system still open
}

void testAcquisition() {
    OK(gc.GCInitLib());
    Session s;
    CHECK_EQ(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, GENTL_INFINITE), GC_ERR_INVALID_BUFFER);

    std::vector<std::vector<std::uint8_t>> memory(3, std::vector<std::uint8_t>(kPayload));
    std::vector<BUFFER_HANDLE> buffers;
    for (auto& block : memory) {
        BUFFER_HANDLE h = nullptr;
        OK(gc.DSAnnounceBuffer(s.stream, block.data(), block.size(), &block, &h));
        CHECK_EQ(gc.DSAnnounceBuffer(s.stream, block.data(), block.size(), nullptr, &h), GC_ERR_RESOURCE_IN_USE);
        OK(gc.DSQueueBuffer(s.stream, h));
        CHECK_EQ(gc.DSQueueBuffer(s.stream, h), GC_ERR_RESOURCE_IN_USE);
        CHECK_EQ(gc.DSRevokeBuffer(s.stream, h, nullptr, nullptr), GC_ERR_BUSY);
        buffers.push_back(h);
    }
    EVENT_HANDLE event = nullptr;
    OK(gc.GCRegisterEvent(s.stream, EVENT_NEW_BUFFER, &event));
    CHECK_EQ(gc.GCRegisterEvent(s.stream, EVENT_NEW_BUFFER, &event), GC_ERR_RESOURCE_IN_USE);
    CHECK_EQ(gc.GCRegisterEvent(s.device, EVENT_MODULE, &event), GC_ERR_NOT_IMPLEMENTED);

    EVENT_NEW_BUFFER_DATA data{};
    CHECK_EQ(nextBuffer(event, &data, 0), GC_ERR_TIMEOUT);

    // A finite acquisition stops by itself, but still needs DSStopAcquisition.
    CHECK_EQ(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, 0), GC_ERR_INVALID_PARAMETER);
    OK(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, 2));
    CHECK_EQ(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, 2), GC_ERR_RESOURCE_IN_USE);
    OK(s.writeRemote(kAcquisitionStart, 1));
    std::uint64_t lastId = 0;
    for (int i = 0; i < 2; ++i) {
        OK(nextBuffer(event, &data, 2000));
        const void* user = data.pUserPointer;
        const auto* block = static_cast<const std::vector<std::uint8_t>*>(user);
        CHECK(s.bufferInfo<void*>(data.BufferHandle, BUFFER_INFO_BASE) == block->data());
        CHECK(s.bufferInfo<bool8_t>(data.BufferHandle, BUFFER_INFO_NEW_DATA));
        CHECK(!s.bufferInfo<bool8_t>(data.BufferHandle, BUFFER_INFO_IS_QUEUED));
        CHECK(!s.bufferInfo<bool8_t>(data.BufferHandle, BUFFER_INFO_IS_INCOMPLETE));
        CHECK_EQ(s.bufferInfo<std::size_t>(data.BufferHandle, BUFFER_INFO_SIZE_FILLED), kPayload);
        CHECK_EQ(s.bufferInfo<std::uint64_t>(data.BufferHandle, BUFFER_INFO_PIXELFORMAT), 0x011000B8);
        const auto id = s.bufferInfo<std::uint64_t>(data.BufferHandle, BUFFER_INFO_FRAMEID);
        CHECK(i == 0 || id > lastId);
        lastId = id;
        CHECK((*block)[0] == 0 && (*block)[2 * 100] != 0);  // invalid band, then depth
        std::uint32_t parts = 0;
        CHECK_EQ(gc.DSGetNumBufferParts(s.stream, data.BufferHandle, &parts), GC_ERR_NO_DATA);

        std::size_t w = 0;
        std::uint64_t bad = 0;
        DS_BUFFER_INFO_STACKED stacked[2] = {{BUFFER_INFO_WIDTH, 0, &w, sizeof(w), 0},
                                             {BUFFER_INFO_FILENAME, 0, &bad, sizeof(bad), 0}};
        OK(gc.DSGetBufferInfoStacked(s.stream, data.BufferHandle, stacked, 2));
        CHECK_EQ(w, 512);
        CHECK_EQ(stacked[0].iResult, GC_ERR_SUCCESS);
        CHECK_EQ(stacked[1].iResult, GC_ERR_NOT_AVAILABLE);
        OK(gc.DSQueueBuffer(s.stream, data.BufferHandle));
        CHECK(!s.bufferInfo<bool8_t>(data.BufferHandle, BUFFER_INFO_NEW_DATA));
    }
    CHECK_EQ(nextBuffer(event, &data, 150), GC_ERR_TIMEOUT);
    CHECK(!s.streamInfo<bool8_t>(STREAM_INFO_IS_GRABBING));
    CHECK_EQ(s.streamInfo<std::uint64_t>(STREAM_INFO_NUM_DELIVERED), 2);
    OK(gc.DSStopAcquisition(s.stream, ACQ_STOP_FLAGS_DEFAULT));
    CHECK_EQ(gc.DSStopAcquisition(s.stream, ACQ_STOP_FLAGS_DEFAULT), GC_ERR_RESOURCE_IN_USE);

    // Nobody requeues: three buffers are delivered, the other frames are lost.
    OK(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, GENTL_INFINITE));
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    CHECK_EQ(s.streamInfo<std::size_t>(STREAM_INFO_NUM_AWAIT_DELIVERY), 3);
    CHECK(s.streamInfo<std::uint64_t>(STREAM_INFO_NUM_UNDERRUN) > 0);

    // EventKill has priority over the buffers in the queue and wakes one waiter.
    OK(gc.EventKill(event));
    CHECK_EQ(nextBuffer(event, &data, 0), GC_ERR_ABORT);
    OK(nextBuffer(event, &data, 0));
    OK(gc.EventFlush(event));
    CHECK_EQ(s.streamInfo<std::size_t>(STREAM_INFO_NUM_AWAIT_DELIVERY), 0);
    std::atomic<int> result{1};
    std::thread waiter([&] {
        EVENT_NEW_BUFFER_DATA d{};
        result = nextBuffer(event, &d, GENTL_INFINITE);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK_EQ(result, 1);
    OK(gc.EventKill(event));
    waiter.join();
    CHECK_EQ(result, GC_ERR_ABORT);

    // After ALL_DISCARD every buffer can be revoked, even while grabbing.
    for (int i = 0; i < 100; ++i) {
        OK(gc.DSFlushQueue(s.stream, ACQ_QUEUE_ALL_TO_INPUT));
        CHECK_EQ(s.streamInfo<std::size_t>(STREAM_INFO_NUM_QUEUED) +
                     s.streamInfo<std::size_t>(STREAM_INFO_NUM_AWAIT_DELIVERY) >= 2, true);
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        OK(gc.DSFlushQueue(s.stream, ACQ_QUEUE_ALL_DISCARD));
        for (BUFFER_HANDLE h : buffers) CHECK(!s.bufferInfo<bool8_t>(h, BUFFER_INFO_IS_QUEUED));
    }
    void* base = nullptr;
    void* user = nullptr;
    OK(gc.DSRevokeBuffer(s.stream, buffers[0], &base, &user));
    CHECK(base == memory[0].data() && user == &memory[0]);
    CHECK_EQ(gc.DSQueueBuffer(s.stream, buffers[0]), GC_ERR_INVALID_HANDLE);

    // Buffers without data come out of an input flush marked as such.
    OK(gc.DSStopAcquisition(s.stream, ACQ_STOP_FLAGS_KILL));
    OK(gc.DSFlushQueue(s.stream, ACQ_QUEUE_UNQUEUED_TO_INPUT));
    OK(gc.DSFlushQueue(s.stream, ACQ_QUEUE_INPUT_TO_OUTPUT));
    OK(nextBuffer(event, &data, 0));
    CHECK(!s.bufferInfo<bool8_t>(data.BufferHandle, BUFFER_INFO_NEW_DATA));

    // Buffers smaller than the payload are refused.
    BUFFER_HANDLE small = nullptr;
    OK(gc.DSAllocAndAnnounceBuffer(s.stream, 16, nullptr, &small));
    CHECK_EQ(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, GENTL_INFINITE), GC_ERR_BUFFER_TOO_SMALL);
    OK(gc.DSRevokeBuffer(s.stream, small, &base, nullptr));
    CHECK(base == nullptr);

    // Unregistering aborts the waits; closing while grabbing is allowed.
    OK(gc.DSFlushQueue(s.stream, ACQ_QUEUE_ALL_DISCARD));
    result = 1;
    std::thread aborted([&] {
        EVENT_NEW_BUFFER_DATA d{};
        result = nextBuffer(event, &d, GENTL_INFINITE);
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    OK(gc.GCUnregisterEvent(s.stream, EVENT_NEW_BUFFER));
    aborted.join();
    CHECK_EQ(result, GC_ERR_ABORT);
    CHECK_EQ(nextBuffer(event, &data, 0), GC_ERR_INVALID_HANDLE);
    OK(gc.DSFlushQueue(s.stream, ACQ_QUEUE_UNQUEUED_TO_INPUT));
    OK(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, GENTL_INFINITE));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    OK(s.writeRemote(kAcquisitionStop, 1));
    OK(gc.GCCloseLib());
}

void testEndpoints() {
    const auto list = rgbd::parseEndpoints(" 10.0.0.5 , cam:99,[::1]:7,[fe80::1],");
    CHECK_EQ(list.size(), 4);
    CHECK(list[0].host == "10.0.0.5" && list[0].port == rgbd::net::kDefaultPort);
    CHECK(list[1].host == "cam" && list[1].port == 99);
    CHECK(list[2].host == "::1" && list[2].port == 7);
    CHECK(list[3].host == "fe80::1" && list[3].port == rgbd::net::kDefaultPort);
    CHECK(rgbd::parseEndpoints("").empty());
    for (const char* bad : {"a:", ":5", "a:0", "a:65536", "a:1x", "::1", "[::1", "[::1]5"}) {
        bool refused = false;
        try {
            rgbd::parseEndpoints(bad);
        } catch (const rgbd::Error&) {
            refused = true;
        }
        CHECK(refused);
    }
    // A wrong address is an error, not a silently missing camera.
    setVariable("RGBD_GENTL_DEVICES", "camera:port");
    TL_HANDLE tl = nullptr;
    OK(gc.GCInitLib());
    CHECK_EQ(gc.TLOpen(&tl), GC_ERR_INVALID_VALUE);
    OK(gc.GCCloseLib());
}

// The camera disappears while the consumer waits for a frame.
void testDisconnection(rgbd::net::DeviceServer& server) {
    OK(gc.GCInitLib());
    Session s;
    EVENT_HANDLE event = nullptr;
    OK(gc.GCRegisterEvent(s.stream, EVENT_NEW_BUFFER, &event));
    for (int i = 0; i < 3; ++i) {
        BUFFER_HANDLE h = nullptr;
        OK(gc.DSAllocAndAnnounceBuffer(s.stream, kPayload, nullptr, &h));
        OK(gc.DSQueueBuffer(s.stream, h));
    }
    OK(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, GENTL_INFINITE));
    OK(s.writeRemote(kAcquisitionStart, 1));
    EVENT_NEW_BUFFER_DATA data{};
    OK(nextBuffer(event, &data, 2000));
    server.stop();
    GC_ERROR result = GC_ERR_SUCCESS;
    for (int i = 0; i < 4 && result == GC_ERR_SUCCESS; ++i) result = nextBuffer(event, &data, 5000);
    CHECK_EQ(result, GC_ERR_IO);
    CHECK_EQ(nextBuffer(event, &data, GENTL_INFINITE), GC_ERR_IO);  // does not hang
    CHECK(!s.streamInfo<bool8_t>(STREAM_INFO_IS_GRABBING));
    CHECK_EQ(s.writeRemote(kAcquisitionStop, 1), GC_ERR_IO);
    OK(gc.DSStopAcquisition(s.stream, ACQ_STOP_FLAGS_DEFAULT));
    CHECK_EQ(gc.DSStartAcquisition(s.stream, ACQ_START_FLAGS_DEFAULT, GENTL_INFINITE), GC_ERR_IO);
    OK(gc.GCCloseLib());
}

}  // namespace

int main(int argc, char** argv) {
    CHECK(argc == 2 || (argc == 3 && std::string(argv[2]) == "network"));
    std::unique_ptr<rgbd::net::DeviceServer> server;
    std::string devices;
    if (argc == 3) {
        server = std::make_unique<rgbd::net::DeviceServer>(std::make_shared<rgbd::SimulatedBackend>(),
                                                           "127.0.0.1", std::uint16_t{0});
        devices = "127.0.0.1:" + std::to_string(server->port());
    }
    CHECK(load(argv[1]));
    resolveAll();
    testLibrary();
    testEndpoints();
    setVariable("RGBD_GENTL_DEVICES", devices);
    testHandlesAndPorts();
    testAcquisition();
    if (server) testDisconnection(*server);
    unload();
    std::printf("all tests passed\n");
    return 0;
}
