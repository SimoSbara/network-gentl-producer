// SPDX-License-Identifier: Apache-2.0
#include "gentl/SystemModule.h"

#include <algorithm>

#include "backend/NetworkBackend.h"
#include "backend/SimulatedBackend.h"
#include "common/Error.h"
#include "gentl/InterfaceModule.h"
#include "gentl/Library.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <cstdlib>
#endif

namespace rgbd {

using namespace GenTL;

namespace {

std::string environmentVariable(const char* name) {
#ifdef _WIN32
    // getenv would return the copy made when the library was loaded.
    std::string value(GetEnvironmentVariableA(name, nullptr, 0), '\0');
    value.resize(GetEnvironmentVariableA(name, value.data(), static_cast<DWORD>(value.size())));
    return value;
#else
    const char* value = std::getenv(name);
    return value ? value : "";
#endif
}

// The simulated camera is only there when no real one is configured.
std::vector<InterfaceDescriptor> createInterfaces() {
    auto endpoints = parseEndpoints(environmentVariable("RGBD_GENTL_DEVICES"));
    if (!endpoints.empty())
        return {{"RGBD-NET", "RGBD network cameras",
                 std::make_shared<NetworkBackend>(std::move(endpoints))}};
    return {{"RGBD-SIM", "RGBD simulated cameras", std::make_shared<SimulatedBackend>()}};
}

}  // namespace

void getInterfaceInfo(const InterfaceDescriptor& descriptor, INTERFACE_INFO_CMD cmd,
                      const InfoOut& out) {
    switch (cmd) {
        case INTERFACE_INFO_ID: return out.string(descriptor.id);
        case INTERFACE_INFO_DISPLAYNAME: return out.string(descriptor.displayName);
        case INTERFACE_INFO_TLTYPE: return out.string(TLTypeCustomName);
        default: throwUnknownCommand();
    }
}

SystemModule::SystemModule()
    : ModulePort({libraryFileName(), kProducerVendor, kProducerModel, kProducerVersion,
                  TLSystemModuleName, "TLPort"},
                 k_system_xml),
      interfaces_(createInterfaces()) {
    // Addresses must match xml/system.xml.
    registers_.addString(0x100, [] { return libraryFileName(); });
    registers_.addString(0x140, [] { return std::string(kProducerVendor); });
    registers_.addString(0x180, [] { return std::string(kProducerModel); });
    registers_.addString(0x1C0, [] { return std::string(kProducerVersion); });
    registers_.addString(0x200, [] { return libraryFileName(); });
    registers_.addString(0x240, [] { return std::string(kProducerModel); });
    registers_.addString(0x400, [] { return libraryPath(); }, RegisterMap::kPathSize);
    registers_.addU32(0x1000, [] { return 0u; }, [this](std::uint32_t) { updateInterfaceList(); });
    registers_.addU32(
        0x1004, [this] { return selector_; },
        [this](std::uint32_t value) {
            if (value >= interfaces_.size())
                throw Error(ErrorCode::InvalidValue, "InterfaceSelector out of range");
            selector_ = value;
        });
    registers_.addU32(0x1008, [this] { return static_cast<std::uint32_t>(interfaces_.size() - 1); });
    registers_.addString(0x1100, [this] { return interfaces_[selector_].id; });
    registers_.addString(0x1140, [this] { return interfaces_[selector_].displayName; });
}

void SystemModule::close() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    closed_ = true;
    while (!open_.empty()) closeInterface(open_.back());
    handles().remove(handle());
}

bool SystemModule::updateInterfaceList() {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const bool changed = !listed_;
    listed_ = true;
    return changed;
}

std::uint32_t SystemModule::interfaceCount() const {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    return listed_ ? static_cast<std::uint32_t>(interfaces_.size()) : 0;
}

std::string SystemModule::interfaceId(std::uint32_t index) const {
    if (index >= interfaceCount()) throw GenTLError(GC_ERR_INVALID_INDEX, "interface index");
    return interfaces_[index].id;
}

const InterfaceDescriptor& SystemModule::interfaceById(const std::string& id) const {
    for (const auto& descriptor : interfaces_)
        if (descriptor.id == id) return descriptor;
    throw GenTLError(GC_ERR_INVALID_ID, "unknown interface " + id);
}

std::shared_ptr<InterfaceModule> SystemModule::openInterface(const std::string& id) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (closed_) throw GenTLError(GC_ERR_INVALID_HANDLE, "the system is closed");
    const InterfaceDescriptor& descriptor = interfaceById(id);
    for (const auto& child : open_)
        if (child->descriptor().id == id)
            throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the interface is already open");
    auto child = std::make_shared<InterfaceModule>(handle(), descriptor);
    open_.push_back(child);
    handles().add(child);
    return child;
}

void SystemModule::closeInterface(const std::shared_ptr<InterfaceModule>& child) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    const auto it = std::find(open_.begin(), open_.end(), child);
    if (it == open_.end()) throw GenTLError(GC_ERR_INVALID_HANDLE, "the interface is closed");
    const auto closing = *it;  // `child` may refer to the erased element
    open_.erase(it);
    closing->close();
}

}  // namespace rgbd
