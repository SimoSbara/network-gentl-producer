// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>

namespace rgbd::net {

class JpegDecoder {
public:
    JpegDecoder();
    ~JpegDecoder();
    JpegDecoder(const JpegDecoder&) = delete;
    JpegDecoder& operator=(const JpegDecoder&) = delete;

    // Writes width * height * 3 bytes of RGB8, flipped left to right if `mirrored`.
    // Returns false if the image is damaged or has another size; `dst` may have
    // been partly written then.
    bool decode(const std::uint8_t* jpeg, std::size_t size, std::uint32_t width,
                std::uint32_t height, bool mirrored, std::uint8_t* dst);

private:
    void* handle_;
};

}  // namespace rgbd::net
