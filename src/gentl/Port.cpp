// SPDX-License-Identifier: Apache-2.0
#include "gentl/Port.h"

#include <cstdio>
#include <utility>

#include "common/Sha1.h"

namespace rgbd {

using namespace GenTL;

// Applications can cache the files by name: cameras with another XML need another name.
XmlFile::XmlFile(std::string xml)
    : text(std::make_shared<const std::string>(std::move(xml))),
      data(reinterpret_cast<const std::uint8_t*>(text->data())),
      size(text->size()),
      sha1(rgbd::sha1(data, size)) {
    char name[32];
    std::snprintf(name, sizeof(name), "camera_%02x%02x%02x%02x.xml", sha1[0], sha1[1], sha1[2],
                  sha1[3]);
    fileName = name;
}

void Port::getPortInfo(PORT_INFO_CMD cmd, const InfoOut& out) const {
    switch (cmd) {
        case PORT_INFO_ID: return out.string(info_.id);
        case PORT_INFO_VENDOR: return out.string(info_.vendor);
        case PORT_INFO_MODEL: return out.string(info_.model);
        case PORT_INFO_TLTYPE: return out.string(TLTypeCustomName);
        case PORT_INFO_MODULE: return out.string(info_.module);
        case PORT_INFO_LITTLE_ENDIAN: return out.boolean(true);
        case PORT_INFO_BIG_ENDIAN: return out.boolean(false);
        case PORT_INFO_ACCESS_READ: return out.boolean(true);
        case PORT_INFO_ACCESS_WRITE: return out.boolean(writable());
        case PORT_INFO_ACCESS_NA: return out.boolean(false);
        case PORT_INFO_ACCESS_NI: return out.boolean(false);
        case PORT_INFO_VERSION: return out.string(info_.version);
        case PORT_INFO_PORTNAME: return out.string(info_.portName);
        default: throwUnknownCommand();
    }
}

std::string Port::url() const {
    char location[48];
    std::snprintf(location, sizeof(location), ";%llX;%llX", static_cast<unsigned long long>(kXmlAddress),
                  static_cast<unsigned long long>(xml_.size));
    return std::string("local:") + xml_.fileName + location;
}

void Port::getUrlInfo(std::uint32_t index, URL_INFO_CMD cmd, const InfoOut& out) const {
    if (index != 0) throw GenTLError(GC_ERR_INVALID_INDEX, "the port has a single URL");
    switch (cmd) {
        case URL_INFO_URL: return out.string(url());
        case URL_INFO_SCHEMA_VER_MAJOR: return out.int32(1);
        case URL_INFO_SCHEMA_VER_MINOR: return out.int32(1);
        case URL_INFO_FILE_VER_MAJOR: return out.int32(1);
        case URL_INFO_FILE_VER_MINOR: return out.int32(0);
        case URL_INFO_FILE_VER_SUBMINOR: return out.int32(0);
        case URL_INFO_FILE_SHA1_HASH:
            return out.raw(INFO_DATATYPE_BUFFER, xml_.sha1.data(), xml_.sha1.size());
        case URL_INFO_FILE_REGISTER_ADDRESS: return out.uint64(kXmlAddress);
        case URL_INFO_FILE_SIZE: return out.uint64(xml_.size);
        case URL_INFO_SCHEME: return out.int32(URL_SCHEME_LOCAL);
        case URL_INFO_FILENAME: return out.string(xml_.fileName);
        default: throwUnknownCommand();
    }
}

ModulePort::ModulePort(PortInfo info, const EmbeddedXml& xml) : Port(std::move(info), xml) {
    registers_.addBlob(kXmlAddress, xml_.data, xml_.size);
}

void ModulePort::read(std::uint64_t address, void* dst, std::size_t size) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    registers_.read(address, dst, size);
}

void ModulePort::write(std::uint64_t address, const void* src, std::size_t size) {
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    registers_.write(address, src, size);
}

}  // namespace rgbd
