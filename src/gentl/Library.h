// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "gentl/Port.h"

namespace rgbd {

class SystemModule;

// Maps the opaque handles given to the consumer to live objects. Handles are
// never reused, so a stale handle is always detected.
class HandleRegistry {
public:
    void add(const std::shared_ptr<HandleObject>& object);
    void remove(void* handle);

    // Throws INVALID_HANDLE if the handle is unknown or of another kind.
    template <typename T>
    std::shared_ptr<T> get(void* handle) const {
        auto object = std::dynamic_pointer_cast<T>(find(handle));
        if (!object) throw GenTLError(GenTL::GC_ERR_INVALID_HANDLE, "invalid handle");
        return object;
    }

private:
    std::shared_ptr<HandleObject> find(void* handle) const;

    mutable std::mutex mutex_;
    std::unordered_map<void*, std::shared_ptr<HandleObject>> objects_;
    std::uintptr_t next_ = 0x1000;
};

// Process wide state behind GCInitLib and TLOpen.
class Library {
public:
    static Library& instance();

    void init();
    void close();
    void requireInitialized() const;

    std::shared_ptr<SystemModule> openSystem();
    void closeSystem(void* handle);

    HandleRegistry& handles() { return handles_; }

private:
    std::mutex mutex_;
    std::atomic<bool> initialized_{false};
    std::shared_ptr<SystemModule> system_;
    HandleRegistry handles_;
};

inline HandleRegistry& handles() { return Library::instance().handles(); }

// Identity of the producer, used by the modules without their own.
constexpr const char* kProducerVendor = "Network GenTL Project";
constexpr const char* kProducerModel = "Network GenTL Producer";
constexpr const char* kProducerVersion = RGBD_VERSION;

// Full path of this library, UTF-8.
const std::string& libraryPath();
std::string libraryFileName();

// Implements both GCGetInfo and TLGetInfo.
void getProducerInfo(GenTL::TL_INFO_CMD cmd, const InfoOut& out);

}  // namespace rgbd
