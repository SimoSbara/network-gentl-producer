// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "backend/IDeviceBackend.h"

namespace rgbd {

// One virtual camera producing synthetic 512x424 depth frames at 30 Hz.
class SimulatedBackend : public IDeviceBackend {
public:
    std::vector<DeviceDescriptor> discover(std::chrono::milliseconds timeout) override;
    std::unique_ptr<IDeviceSession> open(const std::string& deviceId) override;
};

}  // namespace rgbd
