// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <GenTL_v1_6.h>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "common/RegisterMap.h"
#include "gentl/EmbeddedXml.h"
#include "gentl/Info.h"

namespace rgbd {

// Anything a GenTL handle can refer to.
class HandleObject {
public:
    virtual ~HandleObject() = default;
    void* handle() const { return handle_; }

private:
    friend class HandleRegistry;
    void* handle_ = nullptr;
};

struct PortInfo {
    std::string id;
    std::string vendor;
    std::string model;
    std::string version;
    std::string module;    // one of the TL*ModuleName constants
    std::string portName;  // <Port> node of the XML description
};

// Object with a register map and a GenICam XML description.
class Port : public HandleObject {
public:
    static constexpr std::uint64_t kXmlAddress = 0x10000000;

    void getPortInfo(GenTL::PORT_INFO_CMD cmd, const InfoOut& out) const;
    void getUrlInfo(std::uint32_t index, GenTL::URL_INFO_CMD cmd, const InfoOut& out) const;
    std::string url() const;

    virtual void read(std::uint64_t address, void* dst, std::size_t size) = 0;
    virtual void write(std::uint64_t address, const void* src, std::size_t size) = 0;

protected:
    Port(PortInfo info, const EmbeddedXml& xml) : info_(std::move(info)), xml_(xml) {}
    virtual bool writable() const { return true; }

    const PortInfo info_;
    const EmbeddedXml& xml_;
};

// Port of a local module, backed by a RegisterMap. `mutex_` protects the module
// state and is held during register accesses. Lock order: parent, then child.
class ModulePort : public Port {
public:
    void read(std::uint64_t address, void* dst, std::size_t size) override;
    void write(std::uint64_t address, const void* src, std::size_t size) override;

protected:
    ModulePort(PortInfo info, const EmbeddedXml& xml);

    mutable std::recursive_mutex mutex_;
    RegisterMap registers_;
    bool closed_ = false;
};

}  // namespace rgbd
