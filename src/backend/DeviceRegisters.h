// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

// Registers of a camera described by xml/remote_device.xml, little endian. It is
// our own layout. A camera with its own XML can have any others, but it still
// needs kPayloadSize, and no register from kRemoteXmlBase upwards: its XML is there.
namespace rgbd::reg {

constexpr std::uint64_t kVendorName = 0x0100;    // string[64]
constexpr std::uint64_t kModelName = 0x0140;     // string[64]
constexpr std::uint64_t kDeviceVersion = 0x0180; // string[64]
constexpr std::uint64_t kSerialNumber = 0x01C0;  // string[64]
constexpr std::uint64_t kFirmwareVersion = 0x0200; // string[64]

constexpr std::uint64_t kPixelFormat = 0x1004;        // u32 ro
constexpr std::uint64_t kWidth = 0x1008;              // u32 ro
constexpr std::uint64_t kHeight = 0x100C;             // u32 ro
constexpr std::uint64_t kPayloadSize = 0x1010;        // u32 ro

constexpr std::uint64_t kAcquisitionStart = 0x2000;   // u32 rw, write 1
constexpr std::uint64_t kAcquisitionStop = 0x2004;    // u32 rw, write 1
constexpr std::uint64_t kTLParamsLocked = 0x2008;     // u32 rw, 0 or 1

constexpr std::uint64_t kRemoteXmlBase = 0x10000000;

// PFNC 32-bit value of the only pixel format that can be compressed.
constexpr std::uint32_t kPfncRGB8 = 0x02180014;

}  // namespace rgbd::reg
