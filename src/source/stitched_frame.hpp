#pragma once

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

extern "C" {
#include <libavutil/pixfmt.h>
}

namespace omni {
// RealTimeStitcher 3.1.5 emits packed RGBA with tag 0 on the tested One RS,
// although its header describes AVPixelFormat (RGBA = 26). Accept that legacy
// tag only for a single packed plane with a valid RGBA byte stride. Do not
// interpret a planar AV_PIX_FMT_YUV420P frame (also tag 0) as RGBA.
inline bool copy_stitched_rgba(uint8_t* const data[4], const int stride[4],
                              int width, int height, int format,
                              std::vector<uint8_t>& rgba, std::string& error) {
  const bool packed_legacy_rgba = format == 0 && !data[1] && !data[2] && !data[3];
  if ((format != AV_PIX_FMT_RGBA && !packed_legacy_rgba) || width <= 0 ||
      height <= 0 || width > 8192 || height > 8192 || !data[0] ||
      stride[0] < static_cast<int64_t>(width) * 4) {
    error = "MediaSDK callback unsupported: format=" + std::to_string(format) +
            ", stride=" + std::to_string(stride[0]) + ", size=" +
            std::to_string(width) + "x" + std::to_string(height);
    rgba.clear();
    return false;
  }
  rgba.resize(static_cast<size_t>(width) * height * 4);
  for (int y = 0; y < height; ++y)
    std::memcpy(rgba.data() + static_cast<size_t>(y) * width * 4,
                data[0] + static_cast<size_t>(y) * stride[0], width * 4);
  error.clear();
  return true;
}
}  // namespace omni
