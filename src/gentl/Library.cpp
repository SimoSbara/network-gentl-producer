// SPDX-License-Identifier: Apache-2.0
#include "gentl/Library.h"

#include "gentl/SystemModule.h"

#ifdef _WIN32
#include <windows.h>

#include <vector>
#else
#include <dlfcn.h>
#endif

namespace rgbd {

using namespace GenTL;

void HandleRegistry::add(const std::shared_ptr<HandleObject>& object) {
    std::lock_guard<std::mutex> lock(mutex_);
    void* handle = reinterpret_cast<void*>(next_);
    objects_.emplace(handle, object);
    object->handle_ = handle;
    next_ += 16;
}

void HandleRegistry::remove(void* handle) {
    std::shared_ptr<HandleObject> last;  // destroyed after releasing the lock
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = objects_.find(handle);
    if (it == objects_.end()) return;
    last = std::move(it->second);
    objects_.erase(it);
}

std::shared_ptr<HandleObject> HandleRegistry::find(void* handle) const {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = objects_.find(handle);
    return it == objects_.end() ? nullptr : it->second;
}

Library& Library::instance() {
    // Leaked on purpose: destroying it while the library is being unloaded could
    // join the acquisition thread under the Windows loader lock.
    static Library* library = new Library;
    return *library;
}

void Library::init() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (initialized_) throw GenTLError(GC_ERR_RESOURCE_IN_USE, "GCInitLib already called");
    initialized_ = true;
}

void Library::close() {
    std::lock_guard<std::mutex> lock(mutex_);
    requireInitialized();
    if (system_) system_->close();
    system_.reset();
    initialized_ = false;
}

void Library::requireInitialized() const {
    if (!initialized_) throw GenTLError(GC_ERR_NOT_INITIALIZED, "GCInitLib was not called");
}

std::shared_ptr<SystemModule> Library::openSystem() {
    std::lock_guard<std::mutex> lock(mutex_);
    requireInitialized();
    if (system_) throw GenTLError(GC_ERR_RESOURCE_IN_USE, "the system module is already open");
    auto system = std::make_shared<SystemModule>();
    handles_.add(system);
    system_ = system;
    return system;
}

void Library::closeSystem(void* handle) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto system = handles_.get<SystemModule>(handle);
    system->close();
    system_.reset();
}

namespace {

std::string queryLibraryPath() {
#ifdef _WIN32
    HMODULE module = nullptr;
    if (!GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                                GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                            reinterpret_cast<LPCWSTR>(&queryLibraryPath), &module))
        return {};
    std::vector<wchar_t> wide(MAX_PATH);
    DWORD length = 0;
    while ((length = GetModuleFileNameW(module, wide.data(), static_cast<DWORD>(wide.size()))) ==
           wide.size())
        wide.resize(wide.size() * 2);
    const int wideLength = static_cast<int>(length);
    const int size =
        WideCharToMultiByte(CP_UTF8, 0, wide.data(), wideLength, nullptr, 0, nullptr, nullptr);
    std::string path(static_cast<std::size_t>(size), '\0');
    WideCharToMultiByte(CP_UTF8, 0, wide.data(), wideLength, path.data(), size, nullptr, nullptr);
    return path;
#else
    Dl_info info{};
    if (!dladdr(reinterpret_cast<void*>(&queryLibraryPath), &info) || !info.dli_fname) return {};
    return info.dli_fname;
#endif
}

}  // namespace

const std::string& libraryPath() {
    static const std::string path = queryLibraryPath();
    return path;
}

std::string libraryFileName() {
    const std::string& path = libraryPath();
    return path.substr(path.find_last_of("/\\") + 1);
}

void getProducerInfo(TL_INFO_CMD cmd, const InfoOut& out) {
    switch (cmd) {
        case TL_INFO_ID: return out.string(libraryFileName());
        case TL_INFO_VENDOR: return out.string(kProducerVendor);
        case TL_INFO_MODEL: return out.string(kProducerModel);
        case TL_INFO_VERSION: return out.string(kProducerVersion);
        case TL_INFO_TLTYPE: return out.string(TLTypeCustomName);
        case TL_INFO_NAME: return out.string(libraryFileName());
        case TL_INFO_PATHNAME: return out.string(libraryPath());
        case TL_INFO_DISPLAYNAME: return out.string(kProducerModel);
        case TL_INFO_CHAR_ENCODING: return out.int32(TL_CHAR_ENCODING_UTF8);
        case TL_INFO_GENTL_VER_MAJOR: return out.uint32(GenTLMajorVersion);
        case TL_INFO_GENTL_VER_MINOR: return out.uint32(GenTLMinorVersion);
        default: throwUnknownCommand();
    }
}

}  // namespace rgbd
