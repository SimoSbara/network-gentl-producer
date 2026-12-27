// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>

// Register map of the remote device, little endian. It is our own layout and
// must match xml/remote_device.xml. Addresses from kRemoteXmlBase upwards are not
// registers: the XML of the camera is there, or that file if it has none.
namespace rgbd::reg {

constexpr std::uint64_t kVendorName = 0x0100;    // string[64]
constexpr std::uint64_t kModelName = 0x0140;     // string[64]
constexpr std::uint64_t kDeviceVersion = 0x0180; // string[64]
constexpr std::uint64_t kSerialNumber = 0x01C0;  // string[64]
constexpr std::uint64_t kFirmwareVersion = 0x0200; // string[64]

constexpr std::uint64_t kComponentSelector = 0x1000;  // u32 rw, locked while acquiring
constexpr std::uint64_t kPixelFormat = 0x1004;        // u32 ro
constexpr std::uint64_t kWidth = 0x1008;              // u32 ro
constexpr std::uint64_t kHeight = 0x100C;             // u32 ro
constexpr std::uint64_t kPayloadSize = 0x1010;        // u32 ro
constexpr std::uint64_t kDepthRangeMin = 0x1014;      // u32 rw, millimetres
constexpr std::uint64_t kDepthRangeMax = 0x1018;      // u32 rw, millimetres

constexpr std::uint64_t kAcquisitionStart = 0x2000;   // u32 rw, write 1
constexpr std::uint64_t kAcquisitionStop = 0x2004;    // u32 rw, write 1
constexpr std::uint64_t kTLParamsLocked = 0x2008;     // u32 rw, 0 or 1
constexpr std::uint64_t kFrameRateMilliHz = 0x200C;   // u32 rw

constexpr std::uint64_t kRemoteXmlBase = 0x10000000;

// Values of kComponentSelector (those of the SFNC).
constexpr std::uint32_t kComponentIntensity = 0;
constexpr std::uint32_t kComponentInfrared = 1;
constexpr std::uint32_t kComponentRange = 3;

// PFNC 32-bit pixel formats.
constexpr std::uint32_t kPfncMono16 = 0x01100007;
constexpr std::uint32_t kPfncCoord3D_C16 = 0x011000B8;
constexpr std::uint32_t kPfncRGB8 = 0x02180014;

// Limits, also declared in the XML. Depth values outside
// [kDepthRangeMin, kDepthRangeMax] are streamed as 0, the invalid value.
constexpr std::uint32_t kDepthLimit = 8000;
constexpr std::uint32_t kMinFrameRateMilliHz = 1000;
constexpr std::uint32_t kMaxFrameRateMilliHz = 30000;

}  // namespace rgbd::reg
