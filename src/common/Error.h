// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <stdexcept>
#include <string>

namespace rgbd {

// Errors raised below the GenTL layer, which maps them to GC_ERROR.
enum class ErrorCode {
    Io,
    Timeout,
    InvalidAddress,
    InvalidValue,
    AccessDenied,
    NotFound,
    Busy,
};

class Error : public std::runtime_error {
public:
    Error(ErrorCode code, const std::string& what) : std::runtime_error(what), code_(code) {}
    ErrorCode code() const noexcept { return code_; }

private:
    ErrorCode code_;
};

}  // namespace rgbd
