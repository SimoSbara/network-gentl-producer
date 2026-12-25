// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <string>

namespace rgbd {

// Virtual little endian register map made of getter/setter callbacks.
// Reads may span adjacent registers; a write must target exactly one integer
// register. The map is immutable once built; callers provide the locking.
class RegisterMap {
public:
    using GetU32 = std::function<std::uint32_t()>;
    using SetU32 = std::function<void(std::uint32_t)>;
    using GetU64 = std::function<std::uint64_t()>;
    using GetString = std::function<std::string()>;

    static constexpr std::size_t kStringSize = 64;
    static constexpr std::size_t kPathSize = 1024;

    void addU32(std::uint64_t address, GetU32 get, SetU32 set = nullptr);
    void addU64(std::uint64_t address, GetU64 get);
    // Fixed size, zero padded. Longer strings are truncated and stay terminated.
    void addString(std::uint64_t address, GetString get, std::size_t size = kStringSize);
    // The referenced memory must outlive the map.
    void addBlob(std::uint64_t address, const std::uint8_t* data, std::size_t size);

    void read(std::uint64_t address, void* dst, std::size_t size) const;
    void write(std::uint64_t address, const void* src, std::size_t size) const;

private:
    struct Entry {
        std::size_t size = 0;
        const std::uint8_t* blob = nullptr;
        std::function<void(std::uint8_t*)> get;
        SetU32 set;
    };
    void add(std::uint64_t address, Entry entry);
    // Returns the register containing `address`, or throws InvalidAddress.
    std::map<std::uint64_t, Entry>::const_iterator find(std::uint64_t address) const;

    std::map<std::uint64_t, Entry> entries_;
};

}  // namespace rgbd
