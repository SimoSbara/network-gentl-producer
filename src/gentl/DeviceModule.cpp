// SPDX-License-Identifier: Apache-2.0
#include "gentl/DeviceModule.h"

#include <cstring>

#include "backend/DeviceRegisters.h"
#include "common/Error.h"
#include "gentl/DataStreamModule.h"
#include "gentl/Library.h"

namespace rgbd {

using namespace GenTL;

static_assert(Port::kXmlAddress == reg::kRemoteXmlBase, "the XML must not hide device registers");

namespace {

XmlFile remoteXml(IDeviceSession& session) {
    std::string xml = session.xml();
    return xml.empty() ? XmlFile(k_remote_device_xml) : XmlFile(std::move(xml));
}

}  // namespace

RemoteDevicePort::RemoteDevicePort(const DeviceDescriptor& descriptor,
                                   std::shared_ptr<IDeviceSession> session, bool readOnly)
    : Port({descriptor.id, descriptor.vendor, descriptor.model, descriptor.version,
            TLRemoteDeviceModuleName, "Device"},
           remoteXml(*session)),
      session_(std::move(session)),
      readOnly_(readOnly) {}

void RemoteDevicePort::read(std::uint64_t address, void* dst, std::size_t size) {
    if (address < kXmlAddress) return session_->readRegisters(address, dst, size);
    const std::uint64_t offset = address - kXmlAddress;
    if (offset >= xml_.size || size > xml_.size - offset)
        throw Error(ErrorCode::InvalidAddress, "read beyond the XML description");
    std::memcpy(dst, xml_.data + offset, size);
}

void RemoteDevicePort::write(std::uint64_t address, const void* src, std::size_t size) {
    if (readOnly_) throw Error(ErrorCode::AccessDenied, "the device is open read-only");
    if (address >= kXmlAddress) throw Error(ErrorCode::AccessDenied, "the XML area is read-only");
    session_->writeRegisters(address, src, size);
}

DeviceModule::DeviceModule(void* parent, DeviceDescriptor descriptor,
                           std::shared_ptr<IDeviceSession> session, bool readOnly)
    : ModulePort({descriptor.id, descriptor.vendor, descriptor.model, descriptor.version,
                  TLDeviceModuleName, "DevicePort"},
                 k_device_xml),
      parent_(parent),
      descriptor_(std::move(descriptor)),
      session_(std::move(session)),
      readOnly_(readOnly),
      remotePort_(std::make_shared<RemoteDevicePort>(descriptor_, session_, readOnly)) {
    // Addresses must match xml/device.xml.
    registers_.addString(0x100, [this] { return descriptor_.id; });
    registers_.addString(0x140, [this] { return descriptor_.serial; });
    registers_.addString(0x180, [this] { return descriptor_.vendor; });
    registers_.addString(0x1C0, [this] { return descriptor_.model; });
    registers_.addString(0x200, [this] { return descriptor_.version; });
    registers_.addU32(0x1000, [this] { return static_cast<std::uint32_t>(accessStatus()); });
    registers_.addU32(
        0x1004, [] { return 0u; },
        [](std::uint32_t value) {
            if (value != 0) throw Error(ErrorCode::InvalidValue, "StreamSelector out of range");
        });
    registers_.addU32(0x1008, [] { return 0u; });
    registers_.addString(0x1100, [] { return std::string(kStreamId); });
}

void DeviceModule::close() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    closed_ = true;
    if (stream_) closeStream(stream_);
    handles().remove(remotePort_->handle());
    handles().remove(handle());
}

DEVICE_ACCESS_STATUS DeviceModule::accessStatus() const {
    return readOnly_ ? DEVICE_ACCESS_STATUS_OPEN_READONLY : DEVICE_ACCESS_STATUS_OPEN_READWRITE;
}

std::shared_ptr<DataStreamModule> DeviceModule::openStream(const std::string& id) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (closed_) throw GenTLError(GC_ERR_INVALID_HANDLE, "the device is closed");
    if (id != kStreamId) throw GenTLError(GC_ERR_INVALID_ID, "unknown data stream " + id);
    if (stream_) throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the data stream is already open");
    auto stream = std::make_shared<DataStreamModule>(handle(), kStreamId, session_);
    handles().add(stream);
    stream_ = stream;
    return stream;
}

void DeviceModule::closeStream(const std::shared_ptr<DataStreamModule>& stream) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!stream_ || stream != stream_) throw GenTLError(GC_ERR_INVALID_HANDLE, "the stream is closed");
    const auto closing = std::move(stream_);
    stream_.reset();
    closing->close();
}

}  // namespace rgbd
