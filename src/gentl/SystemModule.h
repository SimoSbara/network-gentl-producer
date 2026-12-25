// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "backend/IDeviceBackend.h"
#include "gentl/Port.h"

namespace rgbd {

class InterfaceModule;

// One GenTL interface per backend.
struct InterfaceDescriptor {
    std::string id;
    std::string displayName;
    std::shared_ptr<IDeviceBackend> backend;
};

void getInterfaceInfo(const InterfaceDescriptor& descriptor, GenTL::INTERFACE_INFO_CMD cmd,
                      const InfoOut& out);

class SystemModule : public ModulePort {
public:
    SystemModule();
    void close();

    bool updateInterfaceList();
    std::uint32_t interfaceCount() const;
    std::string interfaceId(std::uint32_t index) const;
    const InterfaceDescriptor& interfaceById(const std::string& id) const;

    std::shared_ptr<InterfaceModule> openInterface(const std::string& id);
    void closeInterface(const std::shared_ptr<InterfaceModule>& child);

private:
    const std::vector<InterfaceDescriptor> interfaces_;  // fixed at construction
    bool listed_ = false;  // the list is empty until the first update
    std::uint32_t selector_ = 0;
    std::vector<std::shared_ptr<InterfaceModule>> open_;
};

}  // namespace rgbd
