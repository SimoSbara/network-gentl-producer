// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "backend/IDeviceBackend.h"
#include "net/Socket.h"

namespace rgbd {

struct Endpoint {
    std::string host;
    std::uint16_t port = 0;
};

// Parses "host[:port],[ipv6][:port],...". Throws InvalidValue.
std::vector<Endpoint> parseEndpoints(const std::string& text);

// Cameras reachable over TCP at known addresses: see docs/protocol.md.
// Not thread safe, but its sessions are independent from it.
class NetworkBackend : public IDeviceBackend {
public:
    explicit NetworkBackend(std::vector<Endpoint> endpoints);

    // Cameras that do not answer in time are left out.
    std::vector<DeviceDescriptor> discover(std::chrono::milliseconds timeout) override;
    std::unique_ptr<IDeviceSession> open(const std::string& deviceId) override;

private:
    const net::SocketLibrary library_;
    const std::vector<Endpoint> endpoints_;
    std::map<std::string, Endpoint> known_;  // by device id
};

}  // namespace rgbd
