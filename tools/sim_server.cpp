// SPDX-License-Identifier: Apache-2.0
//
// Publishes the simulated camera over TCP, to try the network backend without
// hardware:  rgbd_sim_server [address] [port]
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <thread>

#include "backend/SimulatedBackend.h"
#include "net/DeviceServer.h"

namespace {
volatile std::sig_atomic_t g_stop = 0;
void onSignal(int) { g_stop = 1; }
}  // namespace

int main(int argc, char** argv) {
    const char* host = argc > 1 ? argv[1] : "127.0.0.1";
    const long port = argc > 2 ? std::strtol(argv[2], nullptr, 10) : rgbd::net::kDefaultPort;
    if (argc > 3 || port < 0 || port > 65535) {
        std::fprintf(stderr, "usage: %s [address] [port]\n", argv[0]);
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    try {
        rgbd::net::DeviceServer server(std::make_shared<rgbd::SimulatedBackend>(), host,
                                       static_cast<std::uint16_t>(port));
        std::printf("listening on %s port %u\n", host, static_cast<unsigned>(server.port()));
        std::fflush(stdout);
        while (!g_stop) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    } catch (const std::exception& error) {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }
    return 0;
}
