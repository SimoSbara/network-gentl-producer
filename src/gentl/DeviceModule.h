// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <memory>
#include <string>

#include "backend/IDeviceBackend.h"
#include "gentl/Port.h"

namespace rgbd {

class DataStreamModule;

// Port of the camera itself: registers go to the backend, its XML is
// already here.
class RemoteDevicePort : public Port {
public:
    RemoteDevicePort(const DeviceDescriptor& descriptor, std::shared_ptr<IDeviceSession> session,
                     bool readOnly);

    void read(std::uint64_t address, void* dst, std::size_t size) override;
    void write(std::uint64_t address, const void* src, std::size_t size) override;

protected:
    bool writable() const override { return !readOnly_; }

private:
    const std::shared_ptr<IDeviceSession> session_;
    const bool readOnly_;
};

class DeviceModule : public ModulePort {
public:
    static constexpr const char* kStreamId = "Stream0";

    DeviceModule(void* parent, DeviceDescriptor descriptor, std::shared_ptr<IDeviceSession> session,
                 bool readOnly);
    void close();  // called by the parent

    void* parent() const { return parent_; }
    const DeviceDescriptor& descriptor() const { return descriptor_; }
    const std::shared_ptr<RemoteDevicePort>& remotePort() const { return remotePort_; }
    GenTL::DEVICE_ACCESS_STATUS accessStatus() const;

    std::shared_ptr<DataStreamModule> openStream(const std::string& id);
    void closeStream(const std::shared_ptr<DataStreamModule>& stream);

private:
    void* const parent_;
    const DeviceDescriptor descriptor_;
    const std::shared_ptr<IDeviceSession> session_;
    const bool readOnly_;
    const std::shared_ptr<RemoteDevicePort> remotePort_;
    std::shared_ptr<DataStreamModule> stream_;
};

}  // namespace rgbd
