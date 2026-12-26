// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "gentl/SystemModule.h"

namespace rgbd {

class DeviceModule;

// Implements both IFGetDeviceInfo and DevGetInfo.
void getDeviceInfo(const DeviceDescriptor& descriptor, GenTL::DEVICE_ACCESS_STATUS status,
                   GenTL::DEVICE_INFO_CMD cmd, const InfoOut& out);

class InterfaceModule : public ModulePort {
public:
    InterfaceModule(void* parent, InterfaceDescriptor descriptor);
    void close();  // called by the parent

    void* parent() const { return parent_; }
    const InterfaceDescriptor& descriptor() const { return descriptor_; }

    bool updateDeviceList(std::chrono::milliseconds timeout);
    std::uint32_t deviceCount() const;
    std::string deviceId(std::uint32_t index) const;
    void deviceInfo(const std::string& id, GenTL::DEVICE_INFO_CMD cmd, const InfoOut& out);

    std::shared_ptr<DeviceModule> openDevice(const std::string& id, GenTL::DEVICE_ACCESS_FLAGS flags);
    void closeDevice(const std::shared_ptr<DeviceModule>& child);

private:
    struct ListedDevice {
        DeviceDescriptor descriptor;
        GenTL::DEVICE_ACCESS_STATUS status;  // at the last list update, as SFNC requires
    };
    DeviceDescriptor deviceById(const std::string& id);
    GenTL::DEVICE_ACCESS_STATUS accessStatus(const DeviceDescriptor& descriptor) const;
    // Field of the device chosen by DeviceSelector, or "" when the list is empty.
    std::string selected(std::string DeviceDescriptor::*field) const;

    void* const parent_;
    const InterfaceDescriptor descriptor_;
    std::vector<ListedDevice> devices_;
    std::uint32_t selector_ = 0;
    std::vector<std::shared_ptr<DeviceModule>> open_;
};

}  // namespace rgbd
