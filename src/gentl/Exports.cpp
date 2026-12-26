// SPDX-License-Identifier: Apache-2.0
//
// The GenTL C interface. Every function runs inside guarded(), which turns
// exceptions into error codes: no C++ exception can reach the consumer.
#include <GenTL_v1_6.h>

#include <algorithm>
#include <cstring>
#include <new>
#include <string>
#include <system_error>

#include "common/Error.h"
#include "gentl/DataStreamModule.h"
#include "gentl/DeviceModule.h"
#include "gentl/InterfaceModule.h"
#include "gentl/Library.h"
#include "gentl/SystemModule.h"

using namespace rgbd;
using namespace GenTL;

namespace {

// Fixed storage: recording an error must not allocate, hence not throw.
struct LastError {
    GC_ERROR code = GC_ERR_SUCCESS;
    char text[256] = "No Error";
};
thread_local LastError t_lastError;

GC_ERROR fail(GC_ERROR code, const char* text) noexcept {
    t_lastError.code = code;
    const std::size_t length = std::min(std::strlen(text), sizeof(t_lastError.text) - 1);
    std::memcpy(t_lastError.text, text, length);
    t_lastError.text[length] = '\0';
    return code;
}

GC_ERROR toGenTL(ErrorCode code) noexcept {
    switch (code) {
        case ErrorCode::Io: return GC_ERR_IO;
        case ErrorCode::Timeout: return GC_ERR_TIMEOUT;
        case ErrorCode::InvalidAddress: return GC_ERR_INVALID_ADDRESS;
        case ErrorCode::InvalidValue: return GC_ERR_INVALID_VALUE;
        case ErrorCode::AccessDenied: return GC_ERR_ACCESS_DENIED;
        case ErrorCode::NotFound: return GC_ERR_INVALID_ID;
        case ErrorCode::Busy: return GC_ERR_RESOURCE_IN_USE;
    }
    return GC_ERR_ERROR;
}

template <typename Function>
GC_ERROR guardedAlways(Function&& function) noexcept {
    try {
        function();
        return GC_ERR_SUCCESS;
    } catch (const GenTLError& e) {
        return fail(e.code(), e.what());
    } catch (const Error& e) {
        return fail(toGenTL(e.code()), e.what());
    } catch (const std::bad_alloc&) {
        return fail(GC_ERR_OUT_OF_MEMORY, "out of memory");
    } catch (const std::system_error& e) {
        return fail(GC_ERR_RESOURCE_EXHAUSTED, e.what());
    } catch (const std::exception& e) {
        return fail(GC_ERR_ERROR, e.what());
    } catch (...) {
        return fail(GC_ERR_ERROR, "unknown error");
    }
}

template <typename Function>
GC_ERROR guarded(Function&& function) noexcept {
    return guardedAlways([&] {
        Library::instance().requireInitialized();
        function();
    });
}

std::shared_ptr<SystemModule> getSystem(TL_HANDLE h) { return handles().get<SystemModule>(h); }
std::shared_ptr<InterfaceModule> getInterface(IF_HANDLE h) { return handles().get<InterfaceModule>(h); }
std::shared_ptr<DeviceModule> getDevice(DEV_HANDLE h) { return handles().get<DeviceModule>(h); }
std::shared_ptr<DataStreamModule> getStream(DS_HANDLE h) { return handles().get<DataStreamModule>(h); }
std::shared_ptr<NewBufferEvent> getEvent(EVENT_HANDLE h) { return handles().get<NewBufferEvent>(h); }

std::shared_ptr<Port> getPort(PORT_HANDLE h) {
    const auto object = handles().get<HandleObject>(h);
    if (std::dynamic_pointer_cast<Buffer>(object))
        throw GenTLError(GC_ERR_NOT_IMPLEMENTED, "buffers have no port");
    auto port = std::dynamic_pointer_cast<Port>(object);
    if (!port) throw GenTLError(GC_ERR_INVALID_HANDLE, "not a port");
    return port;
}

std::chrono::milliseconds toMilliseconds(uint64_t timeout) {
    constexpr uint64_t kOneDay = 24 * 3600 * 1000;
    return std::chrono::milliseconds(std::min(timeout, kOneDay));
}

[[noreturn]] void notImplemented(const char* what) { throw GenTLError(GC_ERR_NOT_IMPLEMENTED, what); }

template <typename Access>
void stackedAccess(PORT_REGISTER_STACK_ENTRY* entries, size_t* count, Access access) {
    requirePointer(entries, "pEntries");
    requirePointer(count, "piNumEntries");
    const size_t total = *count;
    // On error the consumer gets the number of successful accesses.
    for (*count = 0; *count < total; ++*count) {
        const PORT_REGISTER_STACK_ENTRY entry = entries[*count];
        requirePointer(entry.pBuffer, "pBuffer");
        access(entry);
    }
}

}  // namespace

extern "C" {
namespace GenTL {

// --- Library ---------------------------------------------------------------

GC_API GCInitLib(void) {
    return guardedAlways([] { Library::instance().init(); });
}

GC_API GCCloseLib(void) {
    return guardedAlways([] { Library::instance().close(); });
}

GC_API GCGetInfo(TL_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] { getProducerInfo(iInfoCmd, InfoOut(piType, pBuffer, piSize)); });
}

// Its own errors are returned without replacing the stored one.
GC_API GCGetLastError(GC_ERROR* piErrorCode, char* sErrText, size_t* piSize) {
    const LastError saved = t_lastError;
    const GC_ERROR result = guarded([&] {
        requirePointer(piErrorCode, "piErrorCode");
        requirePointer(piSize, "piSize");
        writeId(saved.text, sErrText, piSize);
        *piErrorCode = saved.code;
    });
    t_lastError = saved;
    return result;
}

// --- System ----------------------------------------------------------------

GC_API TLOpen(TL_HANDLE* phTL) {
    return guarded([&] {
        requirePointer(phTL, "phSystem");
        *phTL = Library::instance().openSystem()->handle();
    });
}

GC_API TLClose(TL_HANDLE hTL) {
    return guarded([&] { Library::instance().closeSystem(hTL); });
}

GC_API TLGetInfo(TL_HANDLE hTL, TL_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] {
        getSystem(hTL);
        getProducerInfo(iInfoCmd, InfoOut(piType, pBuffer, piSize));
    });
}

GC_API TLGetNumInterfaces(TL_HANDLE hTL, uint32_t* piNumIfaces) {
    return guarded([&] {
        const auto system = getSystem(hTL);
        requirePointer(piNumIfaces, "piNumIfaces");
        *piNumIfaces = system->interfaceCount();
    });
}

GC_API TLGetInterfaceID(TL_HANDLE hTL, uint32_t iIndex, char* sID, size_t* piSize) {
    return guarded([&] { writeId(getSystem(hTL)->interfaceId(iIndex), sID, piSize); });
}

GC_API TLGetInterfaceInfo(TL_HANDLE hTL, const char* sIfaceID, INTERFACE_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] {
        const auto system = getSystem(hTL);
        requirePointer(sIfaceID, "sIfaceID");
        getInterfaceInfo(system->interfaceById(sIfaceID), iInfoCmd, InfoOut(piType, pBuffer, piSize));
    });
}

GC_API TLOpenInterface(TL_HANDLE hTL, const char* sIfaceID, IF_HANDLE* phIface) {
    return guarded([&] {
        const auto system = getSystem(hTL);
        requirePointer(sIfaceID, "sIfaceID");
        requirePointer(phIface, "phIface");
        *phIface = system->openInterface(sIfaceID)->handle();
    });
}

GC_API TLUpdateInterfaceList(TL_HANDLE hTL, bool8_t* pbChanged, uint64_t /*iTimeout*/) {
    return guarded([&] {
        const bool changed = getSystem(hTL)->updateInterfaceList();
        if (pbChanged) *pbChanged = changed;
    });
}

// --- Interface -------------------------------------------------------------

GC_API IFClose(IF_HANDLE hIface) {
    return guarded([&] {
        const auto iface = getInterface(hIface);
        getSystem(iface->parent())->closeInterface(iface);
    });
}

GC_API IFGetInfo(IF_HANDLE hIface, INTERFACE_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] {
        getInterfaceInfo(getInterface(hIface)->descriptor(), iInfoCmd, InfoOut(piType, pBuffer, piSize));
    });
}

GC_API IFGetNumDevices(IF_HANDLE hIface, uint32_t* piNumDevices) {
    return guarded([&] {
        const auto iface = getInterface(hIface);
        requirePointer(piNumDevices, "piNumDevices");
        *piNumDevices = iface->deviceCount();
    });
}

GC_API IFGetDeviceID(IF_HANDLE hIface, uint32_t iIndex, char* sIDeviceID, size_t* piSize) {
    return guarded([&] { writeId(getInterface(hIface)->deviceId(iIndex), sIDeviceID, piSize); });
}

GC_API IFUpdateDeviceList(IF_HANDLE hIface, bool8_t* pbChanged, uint64_t iTimeout) {
    return guarded([&] {
        const bool changed = getInterface(hIface)->updateDeviceList(toMilliseconds(iTimeout));
        if (pbChanged) *pbChanged = changed;
    });
}

GC_API IFGetDeviceInfo(IF_HANDLE hIface, const char* sDeviceID, DEVICE_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] {
        const auto iface = getInterface(hIface);
        requirePointer(sDeviceID, "sDeviceID");
        iface->deviceInfo(sDeviceID, iInfoCmd, InfoOut(piType, pBuffer, piSize));
    });
}

GC_API IFOpenDevice(IF_HANDLE hIface, const char* sDeviceID, DEVICE_ACCESS_FLAGS iOpenFlag, DEV_HANDLE* phDevice) {
    return guarded([&] {
        const auto iface = getInterface(hIface);
        requirePointer(sDeviceID, "sDeviceID");
        requirePointer(phDevice, "phDevice");
        *phDevice = iface->openDevice(sDeviceID, iOpenFlag)->handle();
    });
}

GC_API IFGetParentTL(IF_HANDLE hIface, TL_HANDLE* phSystem) {
    return guarded([&] {
        const auto iface = getInterface(hIface);
        requirePointer(phSystem, "phSystem");
        *phSystem = iface->parent();
    });
}

// --- Device ----------------------------------------------------------------

GC_API DevGetPort(DEV_HANDLE hDevice, PORT_HANDLE* phRemoteDevice) {
    return guarded([&] {
        const auto device = getDevice(hDevice);
        requirePointer(phRemoteDevice, "phRemoteDevice");
        *phRemoteDevice = device->remotePort()->handle();
    });
}

GC_API DevGetNumDataStreams(DEV_HANDLE hDevice, uint32_t* piNumDataStreams) {
    return guarded([&] {
        getDevice(hDevice);
        requirePointer(piNumDataStreams, "piNumDataStreams");
        *piNumDataStreams = 1;
    });
}

GC_API DevGetDataStreamID(DEV_HANDLE hDevice, uint32_t iIndex, char* sDataStreamID, size_t* piSize) {
    return guarded([&] {
        getDevice(hDevice);
        if (iIndex != 0) throw GenTLError(GC_ERR_INVALID_INDEX, "data stream index");
        writeId(DeviceModule::kStreamId, sDataStreamID, piSize);
    });
}

GC_API DevOpenDataStream(DEV_HANDLE hDevice, const char* sDataStreamID, DS_HANDLE* phDataStream) {
    return guarded([&] {
        const auto device = getDevice(hDevice);
        requirePointer(sDataStreamID, "sDataStreamID");
        requirePointer(phDataStream, "phDataStream");
        *phDataStream = device->openStream(sDataStreamID)->handle();
    });
}

GC_API DevGetInfo(DEV_HANDLE hDevice, DEVICE_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] {
        const auto device = getDevice(hDevice);
        getDeviceInfo(device->descriptor(), device->accessStatus(), iInfoCmd, InfoOut(piType, pBuffer, piSize));
    });
}

GC_API DevClose(DEV_HANDLE hDevice) {
    return guarded([&] {
        const auto device = getDevice(hDevice);
        getInterface(device->parent())->closeDevice(device);
    });
}

GC_API DevGetParentIF(DEV_HANDLE hDevice, IF_HANDLE* phIface) {
    return guarded([&] {
        const auto device = getDevice(hDevice);
        requirePointer(phIface, "phIface");
        *phIface = device->parent();
    });
}

// --- Data stream -----------------------------------------------------------

GC_API DSAnnounceBuffer(DS_HANDLE hDataStream, void* pBuffer, size_t iSize, void* pPrivate, BUFFER_HANDLE* phBuffer) {
    return guarded([&] {
        const auto stream = getStream(hDataStream);
        requirePointer(pBuffer, "pBuffer");
        requirePointer(phBuffer, "phBuffer");
        *phBuffer = stream->announce(pBuffer, iSize, pPrivate)->handle();
    });
}

GC_API DSAllocAndAnnounceBuffer(DS_HANDLE hDataStream, size_t iSize, void* pPrivate, BUFFER_HANDLE* phBuffer) {
    return guarded([&] {
        const auto stream = getStream(hDataStream);
        requirePointer(phBuffer, "phBuffer");
        *phBuffer = stream->allocateAndAnnounce(iSize, pPrivate)->handle();
    });
}

GC_API DSFlushQueue(DS_HANDLE hDataStream, ACQ_QUEUE_TYPE iOperation) {
    return guarded([&] { getStream(hDataStream)->flush(iOperation); });
}

GC_API DSStartAcquisition(DS_HANDLE hDataStream, ACQ_START_FLAGS iStartFlags, uint64_t iNumToAcquire) {
    return guarded([&] { getStream(hDataStream)->start(iStartFlags, iNumToAcquire); });
}

GC_API DSStopAcquisition(DS_HANDLE hDataStream, ACQ_STOP_FLAGS iStopFlags) {
    return guarded([&] { getStream(hDataStream)->stop(iStopFlags); });
}

GC_API DSGetInfo(DS_HANDLE hDataStream, STREAM_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] { getStream(hDataStream)->getInfo(iInfoCmd, InfoOut(piType, pBuffer, piSize)); });
}

GC_API DSGetBufferID(DS_HANDLE hDataStream, uint32_t iIndex, BUFFER_HANDLE* phBuffer) {
    return guarded([&] {
        const auto stream = getStream(hDataStream);
        requirePointer(phBuffer, "phBuffer");
        *phBuffer = stream->bufferAt(iIndex);
    });
}

GC_API DSClose(DS_HANDLE hDataStream) {
    return guarded([&] {
        const auto stream = getStream(hDataStream);
        getDevice(stream->parent())->closeStream(stream);
    });
}

GC_API DSRevokeBuffer(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, void** pBuffer, void** pPrivate) {
    return guarded([&] { getStream(hDataStream)->revoke(hBuffer, pBuffer, pPrivate); });
}

GC_API DSQueueBuffer(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer) {
    return guarded([&] { getStream(hDataStream)->queue(hBuffer); });
}

GC_API DSGetBufferInfo(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, BUFFER_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] {
        getStream(hDataStream)->getBufferInfo(hBuffer, iInfoCmd, InfoOut(piType, pBuffer, piSize));
    });
}

GC_API DSGetBufferInfoStacked(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, DS_BUFFER_INFO_STACKED* pInfoStacked, size_t iNumInfos) {
    return guarded([&] {
        const auto stream = getStream(hDataStream);
        stream->requireBuffer(hBuffer);
        requirePointer(pInfoStacked, "pInfoStacked");
        for (size_t i = 0; i < iNumInfos; ++i) {
            // The structure is packed: work on aligned copies.
            DS_BUFFER_INFO_STACKED entry = pInfoStacked[i];
            INFO_DATATYPE type = INFO_DATATYPE_UNKNOWN;
            size_t size = entry.iSize;
            entry.iResult = DSGetBufferInfo(hDataStream, hBuffer, entry.iInfoCmd, &type, entry.pBuffer, &size);
            entry.iType = type;
            entry.iSize = size;
            pInfoStacked[i] = entry;
        }
    });
}

GC_API DSGetBufferChunkData(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, SINGLE_CHUNK_DATA* /*pChunkData*/, size_t* piNumChunks) {
    return guarded([&] {
        getStream(hDataStream)->requireBuffer(hBuffer);
        requirePointer(piNumChunks, "piNumChunks");
        throw GenTLError(GC_ERR_NO_DATA, "the buffer contains no chunk data");
    });
}

GC_API DSGetParentDev(DS_HANDLE hDataStream, DEV_HANDLE* phDevice) {
    return guarded([&] {
        const auto stream = getStream(hDataStream);
        requirePointer(phDevice, "phDevice");
        *phDevice = stream->parent();
    });
}

GC_API DSGetNumBufferParts(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, uint32_t* piNumParts) {
    return guarded([&] {
        getStream(hDataStream)->requireBuffer(hBuffer);
        requirePointer(piNumParts, "piNumParts");
        throw GenTLError(GC_ERR_NO_DATA, "the payload is not multi-part");
    });
}

GC_API DSGetBufferPartInfo(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, uint32_t, BUFFER_PART_INFO_CMD, INFO_DATATYPE*, void*, size_t*) {
    return guarded([&] {
        getStream(hDataStream)->requireBuffer(hBuffer);
        throw GenTLError(GC_ERR_NO_DATA, "the payload is not multi-part");
    });
}

GC_API DSGetBufferPartInfoStacked(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, DS_BUFFER_PART_INFO_STACKED*, size_t) {
    return guarded([&] {
        getStream(hDataStream)->requireBuffer(hBuffer);
        throw GenTLError(GC_ERR_NO_DATA, "the payload is not multi-part");
    });
}

GC_API DSAnnounceCompositeBuffer(DS_HANDLE hDataStream, size_t, void**, size_t*, void*, BUFFER_HANDLE*) {
    return guarded([&] {
        getStream(hDataStream);
        notImplemented("composite buffers are not supported");
    });
}

GC_API DSGetNumFlows(DS_HANDLE hDataStream, uint32_t*) {
    return guarded([&] {
        getStream(hDataStream);
        notImplemented("flows are not supported");
    });
}

GC_API DSGetFlowInfo(DS_HANDLE hDataStream, uint32_t, FLOW_INFO_CMD, INFO_DATATYPE*, void*, size_t*) {
    return guarded([&] {
        getStream(hDataStream);
        notImplemented("flows are not supported");
    });
}

GC_API DSGetNumBufferSegments(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, uint32_t*) {
    return guarded([&] {
        getStream(hDataStream)->requireBuffer(hBuffer);
        notImplemented("composite buffers are not supported");
    });
}

GC_API DSGetBufferSegmentInfo(DS_HANDLE hDataStream, BUFFER_HANDLE hBuffer, uint32_t, SEGMENT_INFO_CMD, INFO_DATATYPE*, void*, size_t*) {
    return guarded([&] {
        getStream(hDataStream)->requireBuffer(hBuffer);
        notImplemented("composite buffers are not supported");
    });
}

// --- Ports -----------------------------------------------------------------

GC_API GCReadPort(PORT_HANDLE hPort, uint64_t iAddress, void* pBuffer, size_t* piSize) {
    return guarded([&] {
        const auto port = getPort(hPort);
        requirePointer(pBuffer, "pBuffer");
        requirePointer(piSize, "piSize");
        port->read(iAddress, pBuffer, *piSize);
    });
}

GC_API GCWritePort(PORT_HANDLE hPort, uint64_t iAddress, const void* pBuffer, size_t* piSize) {
    return guarded([&] {
        const auto port = getPort(hPort);
        requirePointer(pBuffer, "pBuffer");
        requirePointer(piSize, "piSize");
        port->write(iAddress, pBuffer, *piSize);
    });
}

GC_API GCReadPortStacked(PORT_HANDLE hPort, PORT_REGISTER_STACK_ENTRY* pEntries, size_t* piNumEntries) {
    return guarded([&] {
        const auto port = getPort(hPort);
        stackedAccess(pEntries, piNumEntries, [&](const PORT_REGISTER_STACK_ENTRY& entry) {
            port->read(entry.Address, entry.pBuffer, entry.Size);
        });
    });
}

GC_API GCWritePortStacked(PORT_HANDLE hPort, PORT_REGISTER_STACK_ENTRY* pEntries, size_t* piNumEntries) {
    return guarded([&] {
        const auto port = getPort(hPort);
        stackedAccess(pEntries, piNumEntries, [&](const PORT_REGISTER_STACK_ENTRY& entry) {
            port->write(entry.Address, entry.pBuffer, entry.Size);
        });
    });
}

GC_API GCGetPortInfo(PORT_HANDLE hPort, PORT_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] { getPort(hPort)->getPortInfo(iInfoCmd, InfoOut(piType, pBuffer, piSize)); });
}

GC_API GCGetNumPortURLs(PORT_HANDLE hPort, uint32_t* piNumURLs) {
    return guarded([&] {
        getPort(hPort);
        requirePointer(piNumURLs, "piNumURLs");
        *piNumURLs = 1;
    });
}

GC_API GCGetPortURLInfo(PORT_HANDLE hPort, uint32_t iURLIndex, URL_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] { getPort(hPort)->getUrlInfo(iURLIndex, iInfoCmd, InfoOut(piType, pBuffer, piSize)); });
}

// Legacy function: the schema version is part of the URL.
GC_API GCGetPortURL(PORT_HANDLE hPort, char* sURL, size_t* piSize) {
    return guarded([&] { writeId(getPort(hPort)->url() + "?SchemaVersion=1.1.0", sURL, piSize); });
}

// --- Events ----------------------------------------------------------------

GC_API GCRegisterEvent(EVENTSRC_HANDLE hEventSrc, EVENT_TYPE iEventID, EVENT_HANDLE* phEvent) {
    return guarded([&] {
        const auto source = handles().get<HandleObject>(hEventSrc);
        requirePointer(phEvent, "phEvent");
        const auto stream = std::dynamic_pointer_cast<DataStreamModule>(source);
        if (!stream || iEventID != EVENT_NEW_BUFFER) notImplemented("event not implemented by this module");
        *phEvent = stream->registerEvent()->handle();
    });
}

GC_API GCUnregisterEvent(EVENTSRC_HANDLE hEventSrc, EVENT_TYPE iEventID) {
    return guarded([&] {
        const auto stream =
            std::dynamic_pointer_cast<DataStreamModule>(handles().get<HandleObject>(hEventSrc));
        if (!stream || iEventID != EVENT_NEW_BUFFER) notImplemented("event not implemented by this module");
        stream->unregisterEvent();
    });
}

GC_API EventGetData(EVENT_HANDLE hEvent, void* pBuffer, size_t* piSize, uint64_t iTimeout) {
    return guarded([&] {
        const auto event = getEvent(hEvent);
        requirePointer(piSize, "piSize");
        event->stream()->eventGetData(*event, pBuffer, piSize, iTimeout);
    });
}

GC_API EventGetDataInfo(EVENT_HANDLE hEvent, const void* pInBuffer, size_t iInSize, EVENT_DATA_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pOutBuffer, size_t* piOutSize) {
    return guarded([&] {
        getEvent(hEvent);
        requirePointer(pInBuffer, "pInBuffer");
        const InfoOut out(piType, pOutBuffer, piOutSize);
        EVENT_NEW_BUFFER_DATA data;
        if (iInSize < sizeof(data)) throw GenTLError(GC_ERR_INVALID_PARAMETER, "event data too short");
        std::memcpy(&data, pInBuffer, sizeof(data));
        switch (iInfoCmd) {
            case EVENT_DATA_ID: return out.pointer(data.BufferHandle);
            case EVENT_DATA_VALUE: return out.pointer(data.pUserPointer);
            case EVENT_DATA_NUMID: return out.uint64(reinterpret_cast<std::uintptr_t>(data.BufferHandle));
            default: throwUnknownCommand();
        }
    });
}

GC_API EventGetInfo(EVENT_HANDLE hEvent, EVENT_INFO_CMD iInfoCmd, INFO_DATATYPE* piType, void* pBuffer, size_t* piSize) {
    return guarded([&] {
        const auto event = getEvent(hEvent);
        event->stream()->eventGetInfo(*event, iInfoCmd, InfoOut(piType, pBuffer, piSize));
    });
}

GC_API EventFlush(EVENT_HANDLE hEvent) {
    return guarded([&] {
        const auto event = getEvent(hEvent);
        event->stream()->eventFlush(*event);
    });
}

GC_API EventKill(EVENT_HANDLE hEvent) {
    return guarded([&] {
        const auto event = getEvent(hEvent);
        event->stream()->eventKill(*event);
    });
}

}  // namespace GenTL
}  // extern "C"
