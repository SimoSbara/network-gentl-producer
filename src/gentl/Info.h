// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <GenTL_v1_6.h>

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace rgbd {

// Error with a GenTL code. It never leaves the exported functions.
class GenTLError : public std::runtime_error {
public:
    GenTLError(GenTL::GC_ERROR code, const std::string& what) : std::runtime_error(what), code_(code) {}
    GenTL::GC_ERROR code() const noexcept { return code_; }

private:
    GenTL::GC_ERROR code_;
};

// The standard treats both NULL and ~0 as invalid pointers.
inline bool isValidPointer(const void* p) {
    return p != nullptr && reinterpret_cast<std::uintptr_t>(p) != UINTPTR_MAX;
}

inline void requirePointer(const void* p, const char* name) {
    if (!isValidPointer(p))
        throw GenTLError(GenTL::GC_ERR_INVALID_PARAMETER, std::string("invalid pointer: ") + name);
}

[[noreturn]] inline void throwUnknownCommand() {
    throw GenTLError(GenTL::GC_ERR_NOT_IMPLEMENTED, "info command not implemented");
}

// Output triplet shared by all the *GetInfo functions. A NULL buffer is a size query.
class InfoOut {
public:
    InfoOut(GenTL::INFO_DATATYPE* type, void* buffer, std::size_t* size)
        : type_(type), buffer_(buffer), size_(size) {
        requirePointer(type, "piType");
        requirePointer(size, "piSize");
    }

    void string(const std::string& value) const {
        raw(GenTL::INFO_DATATYPE_STRING, value.c_str(), value.size() + 1);
    }
    void int32(std::int32_t value) const { scalar(GenTL::INFO_DATATYPE_INT32, value); }
    void uint32(std::uint32_t value) const { scalar(GenTL::INFO_DATATYPE_UINT32, value); }
    void uint64(std::uint64_t value) const { scalar(GenTL::INFO_DATATYPE_UINT64, value); }
    void size(std::size_t value) const { scalar(GenTL::INFO_DATATYPE_SIZET, value); }
    void pointer(void* value) const { scalar(GenTL::INFO_DATATYPE_PTR, value); }
    void boolean(bool value) const {
        scalar(GenTL::INFO_DATATYPE_BOOL8, static_cast<bool8_t>(value));
    }

    void raw(GenTL::INFO_DATATYPE type, const void* data, std::size_t size) const {
        if (buffer_) {
            if (*size_ < size)
                throw GenTLError(GenTL::GC_ERR_BUFFER_TOO_SMALL, "info buffer too small");
            std::memcpy(buffer_, data, size);
        }
        *type_ = type;
        *size_ = size;
    }

private:
    template <typename T>
    void scalar(GenTL::INFO_DATATYPE type, T value) const {
        static_assert(std::is_trivially_copyable<T>::value, "plain values only");
        raw(type, &value, sizeof(value));
    }

    GenTL::INFO_DATATYPE* type_;
    void* buffer_;
    std::size_t* size_;
};

// Same protocol for the functions returning only an ID string.
inline void writeId(const std::string& value, char* buffer, std::size_t* size) {
    GenTL::INFO_DATATYPE type = GenTL::INFO_DATATYPE_UNKNOWN;
    InfoOut(&type, buffer, size).string(value);
}

}  // namespace rgbd
