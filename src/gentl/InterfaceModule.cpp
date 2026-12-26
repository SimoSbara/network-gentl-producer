// SPDX-License-Identifier: Apache-2.0
#include "gentl/InterfaceModule.h"

#include <algorithm>

#include "common/Error.h"
#include "gentl/DeviceModule.h"
#include "gentl/Library.h"

namespace rgbd {

using namespace GenTL;

namespace {
constexpr std::chrono::milliseconds kImplicitUpdateTimeout{1000};
}

void getDeviceInfo(const DeviceDescriptor& descriptor, DEVICE_ACCESS_STATUS status,
                   DEVICE_INFO_CMD cmd, const InfoOut& out) {
    switch (cmd) {
        case DEVICE_INFO_ID: return out.string(descriptor.id);
        case DEVICE_INFO_VENDOR: return out.string(descriptor.vendor);
        case DEVICE_INFO_MODEL: return out.string(descriptor.model);
        case DEVICE_INFO_TLTYPE: return out.string(TLTypeCustomName);
        case DEVICE_INFO_DISPLAYNAME:
            return out.string(descriptor.vendor + " " + descriptor.model + " (" + descriptor.id + ")");
        case DEVICE_INFO_ACCESS_STATUS: return out.int32(status);
        case DEVICE_INFO_USER_DEFINED_NAME:
            throw GenTLError(GC_ERR_NOT_AVAILABLE, "the device has no user defined name");
        case DEVICE_INFO_SERIAL_NUMBER: return out.string(descriptor.serial);
        case DEVICE_INFO_VERSION: return out.string(descriptor.version);
        case DEVICE_INFO_TIMESTAMP_FREQUENCY: return out.uint64(1'000'000'000);
        default: throwUnknownCommand();
    }
}

InterfaceModule::InterfaceModule(void* parent, InterfaceDescriptor descriptor)
    : ModulePort({descriptor.id, kProducerVendor, kProducerModel, kProducerVersion,
                  TLInterfaceModuleName, "InterfacePort"},
                 k_interface_xml),
      parent_(parent),
      descriptor_(std::move(descriptor)) {
    // Addresses must match xml/interface.xml.
    registers_.addString(0x100, [this] { return descriptor_.id; });
    registers_.addString(0x140, [this] { return descriptor_.displayName; });
    registers_.addU32(0x1000, [] { return 0u; },
                      [this](std::uint32_t) { updateDeviceList(kImplicitUpdateTimeout); });
    registers_.addU32(
        0x1004, [this] { return selector_; },
        [this](std::uint32_t value) {
            if (value != 0 && value >= devices_.size())
                throw Error(ErrorCode::InvalidValue, "DeviceSelector out of range");
            selector_ = value;
        });
    registers_.addU32(0x1008, [this] {
        return devices_.empty() ? 0u : static_cast<std::uint32_t>(devices_.size() - 1);
    });
    registers_.addU32(0x100C, [this] {
        return static_cast<std::uint32_t>(devices_.empty() ? DEVICE_ACCESS_STATUS_UNKNOWN
                                                           : devices_[selector_].status);
    });
    registers_.addString(0x1100, [this] { return selected(&DeviceDescriptor::id); });
    registers_.addString(0x1140, [this] { return selected(&DeviceDescriptor::vendor); });
    registers_.addString(0x1180, [this] { return selected(&DeviceDescriptor::model); });
    registers_.addString(0x11C0, [this] { return selected(&DeviceDescriptor::serial); });
}

void InterfaceModule::close() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    closed_ = true;
    while (!open_.empty()) closeDevice(open_.back());
    handles().remove(handle());
}

std::string InterfaceModule::selected(std::string DeviceDescriptor::*field) const {
    return devices_.empty() ? std::string() : devices_[selector_].descriptor.*field;
}

DEVICE_ACCESS_STATUS InterfaceModule::accessStatus(const DeviceDescriptor& descriptor) const {
    for (const auto& child : open_)
        if (child->descriptor().id == descriptor.id) return child->accessStatus();
    return descriptor.busy ? DEVICE_ACCESS_STATUS_BUSY : DEVICE_ACCESS_STATUS_READWRITE;
}

bool InterfaceModule::updateDeviceList(std::chrono::milliseconds timeout) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    std::vector<ListedDevice> found;
    for (auto& descriptor : descriptor_.backend->discover(timeout)) {
        const DEVICE_ACCESS_STATUS status = accessStatus(descriptor);
        found.push_back({std::move(descriptor), status});
    }
    const bool changed =
        !std::equal(found.begin(), found.end(), devices_.begin(), devices_.end(),
                    [](const ListedDevice& a, const ListedDevice& b) {
                        return a.descriptor.id == b.descriptor.id;
                    });
    devices_ = std::move(found);
    if (selector_ >= devices_.size()) selector_ = 0;
    return changed;
}

std::uint32_t InterfaceModule::deviceCount() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return static_cast<std::uint32_t>(devices_.size());
}

std::string InterfaceModule::deviceId(std::uint32_t index) const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (index >= devices_.size()) throw GenTLError(GC_ERR_INVALID_INDEX, "device index");
    return devices_[index].descriptor.id;
}

DeviceDescriptor InterfaceModule::deviceById(const std::string& id) {
    for (const auto& device : devices_)
        if (device.descriptor.id == id) return device.descriptor;
    // IDs may be used without listing the devices first. The consumer's list
    // must not change behind its back, so the result is not stored.
    for (auto& descriptor : descriptor_.backend->discover(kImplicitUpdateTimeout))
        if (descriptor.id == id) return descriptor;
    throw GenTLError(GC_ERR_INVALID_ID, "unknown device " + id);
}

void InterfaceModule::deviceInfo(const std::string& id, DEVICE_INFO_CMD cmd, const InfoOut& out) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const DeviceDescriptor descriptor = deviceById(id);
    getDeviceInfo(descriptor, accessStatus(descriptor), cmd, out);
}

std::shared_ptr<DeviceModule> InterfaceModule::openDevice(const std::string& id,
                                                          DEVICE_ACCESS_FLAGS flags) {
    if (flags >= DEVICE_ACCESS_CUSTOM_ID)
        throw GenTLError(GC_ERR_NOT_IMPLEMENTED, "custom access flags are not supported");
    if (flags != DEVICE_ACCESS_READONLY && flags != DEVICE_ACCESS_CONTROL &&
        flags != DEVICE_ACCESS_EXCLUSIVE)
        throw GenTLError(GC_ERR_INVALID_PARAMETER, "invalid access flags");

    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (closed_) throw GenTLError(GC_ERR_INVALID_HANDLE, "the interface is closed");
    const DeviceDescriptor descriptor = deviceById(id);
    for (const auto& child : open_)
        if (child->descriptor().id == id)
            throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the device is already open");
    auto child = std::make_shared<DeviceModule>(handle(), descriptor, descriptor_.backend->open(id),
                                                flags == DEVICE_ACCESS_READONLY);
    open_.push_back(child);
    handles().add(child);
    handles().add(child->remotePort());
    return child;
}

void InterfaceModule::closeDevice(const std::shared_ptr<DeviceModule>& child) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const auto it = std::find(open_.begin(), open_.end(), child);
    if (it == open_.end()) throw GenTLError(GC_ERR_INVALID_HANDLE, "the device is closed");
    const auto closing = *it;  // `child` may refer to the erased element
    open_.erase(it);
    closing->close();
}

}  // namespace rgbd
