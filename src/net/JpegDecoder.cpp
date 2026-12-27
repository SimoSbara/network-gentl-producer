// SPDX-License-Identifier: Apache-2.0
#include "net/JpegDecoder.h"

#include <turbojpeg.h>

#include <new>
#include <utility>

namespace rgbd::net {

JpegDecoder::JpegDecoder() : handle_(tjInitDecompress()) {
    if (!handle_) throw std::bad_alloc();
}

JpegDecoder::~JpegDecoder() { tjDestroy(handle_); }

bool JpegDecoder::decode(const std::uint8_t* jpeg, std::size_t size, std::uint32_t width,
                         std::uint32_t height, bool mirrored, std::uint8_t* dst) {
    const auto length = static_cast<unsigned long>(size);
    const int columns = static_cast<int>(width);
    const int rows = static_cast<int>(height);
    int realColumns = 0, realRows = 0, subsampling = 0, colorspace = 0;
    if (tjDecompressHeader3(handle_, jpeg, length, &realColumns, &realRows, &subsampling,
                            &colorspace) != 0 ||
        realColumns != columns || realRows != rows)
        return false;
    // A truncated image is only a warning for the library, but it is not 0 either.
    if (tjDecompress2(handle_, jpeg, length, dst, columns, 3 * columns, rows, TJPF_RGB, 0) != 0)
        return false;
    if (!mirrored) return true;

    const std::size_t rowSize = 3 * static_cast<std::size_t>(width);
    for (std::uint32_t y = 0; y < height; ++y, dst += rowSize) {
        std::uint8_t* left = dst;
        std::uint8_t* right = dst + rowSize - 3;
        for (; left < right; left += 3, right -= 3) {
            std::swap(left[0], right[0]);
            std::swap(left[1], right[1]);
            std::swap(left[2], right[2]);
        }
    }
    return true;
}

}  // namespace rgbd::net
