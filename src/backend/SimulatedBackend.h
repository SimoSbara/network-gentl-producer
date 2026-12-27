// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "backend/IDeviceBackend.h"

namespace rgbd {

// One virtual camera producing synthetic RGB8 images at 30 Hz. It has only the
// features of xml/remote_device.xml.
class SimulatedBackend : public IDeviceBackend {
public:
    std::vector<DeviceDescriptor> discover(std::chrono::milliseconds timeout) override;
    std::unique_ptr<IDeviceSession> open(const std::string& deviceId) override;
};

}  // namespace rgbd
