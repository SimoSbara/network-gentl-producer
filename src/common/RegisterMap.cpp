// SPDX-License-Identifier: Apache-2.0
#include "common/RegisterMap.h"

#include <algorithm>
#include <cstring>
#include <iterator>
#include <stdexcept>
#include <utility>
#include <vector>

#include "common/Error.h"

namespace rgbd {
namespace {

template <typename T>
void storeLe(std::uint8_t* dst, T value) {
    for (std::size_t i = 0; i < sizeof(T); ++i) dst[i] = static_cast<std::uint8_t>(value >> (8 * i));
}

std::uint32_t loadLe32(const std::uint8_t* src) {
    std::uint32_t value = 0;
    for (std::size_t i = 0; i < 4; ++i) value |= static_cast<std::uint32_t>(src[i]) << (8 * i);
    return value;
}

}  // namespace

void RegisterMap::add(std::uint64_t address, Entry entry) {
    const auto next = entries_.lower_bound(address);
    const bool overlapsNext = next != entries_.end() && next->first - address < entry.size;
    const bool overlapsPrev = next != entries_.begin() &&
                              address - std::prev(next)->first < std::prev(next)->second.size;
    if (overlapsNext || overlapsPrev) throw std::logic_error("overlapping registers");
    entries_.emplace(address, std::move(entry));
}

void RegisterMap::addU32(std::uint64_t address, GetU32 get, SetU32 set) {
    Entry entry;
    entry.size = 4;
    entry.get = [get = std::move(get)](std::uint8_t* dst) { storeLe(dst, get()); };
    entry.set = std::move(set);
    add(address, std::move(entry));
}

void RegisterMap::addU64(std::uint64_t address, GetU64 get) {
    Entry entry;
    entry.size = 8;
    entry.get = [get = std::move(get)](std::uint8_t* dst) { storeLe(dst, get()); };
    add(address, std::move(entry));
}

void RegisterMap::addString(std::uint64_t address, GetString get, std::size_t size) {
    Entry entry;
    entry.size = size;
    entry.get = [get = std::move(get), size](std::uint8_t* dst) {
        const std::string value = get();
        std::memset(dst, 0, size);
        std::memcpy(dst, value.data(), std::min(value.size(), size - 1));
    };
    add(address, std::move(entry));
}

void RegisterMap::addBlob(std::uint64_t address, const std::uint8_t* data, std::size_t size) {
    Entry entry;
    entry.size = size;
    entry.blob = data;
    add(address, std::move(entry));
}

std::map<std::uint64_t, RegisterMap::Entry>::const_iterator RegisterMap::find(
    std::uint64_t address) const {
    auto it = entries_.upper_bound(address);
    if (it != entries_.begin()) {
        --it;
        if (address - it->first < it->second.size) return it;
    }
    throw Error(ErrorCode::InvalidAddress, "no register at address " + std::to_string(address));
}

void RegisterMap::read(std::uint64_t address, void* dst, std::size_t size) const {
    auto* out = static_cast<std::uint8_t*>(dst);
    std::vector<std::uint8_t> scratch;
    while (size > 0) {
        const auto it = find(address);
        const Entry& entry = it->second;
        const auto offset = static_cast<std::size_t>(address - it->first);
        const std::size_t count = std::min(size, entry.size - offset);
        if (entry.blob) {
            std::memcpy(out, entry.blob + offset, count);
        } else {
            scratch.resize(entry.size);
            entry.get(scratch.data());
            std::memcpy(out, scratch.data() + offset, count);
        }
        out += count;
        address += count;
        size -= count;
    }
}

void RegisterMap::write(std::uint64_t address, const void* src, std::size_t size) const {
    const auto it = find(address);
    if (!it->second.set) throw Error(ErrorCode::AccessDenied, "register is read-only");
    if (it->first != address || size != 4)
        throw Error(ErrorCode::InvalidAddress, "write must cover exactly one register");
    it->second.set(loadLe32(static_cast<const std::uint8_t*>(src)));
}

}  // namespace rgbd
