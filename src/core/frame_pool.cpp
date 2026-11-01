#include "core/frame_pool.hpp"

#include <stdexcept>

namespace omni {
namespace {

int bytes_per_pixel(PixelFormat fmt) {
  switch (fmt) {
    case PixelFormat::BGR24:
      return 3;
    case PixelFormat::NV12:
      return 1;
  }
  throw std::invalid_argument("FramePool: unsupported pixel format");
}

}  // namespace

FramePool::FramePool(int slots, int width, int height, PixelFormat fmt) {
  if (slots <= 0 || width <= 0 || height <= 0) {
    throw std::invalid_argument("FramePool requires positive dimensions");
  }
  const int bpp = bytes_per_pixel(fmt);
  const size_t row_bytes = static_cast<size_t>(width) * bpp;
  // NV12 stores a full luma plane plus a half-height interleaved chroma plane.
  const size_t slot_bytes = fmt == PixelFormat::NV12
                                ? row_bytes * height * 3 / 2
                                : row_bytes * height;
  const size_t count = static_cast<size_t>(slots);

  storage_.assign(count * slot_bytes, 0);
  frames_.resize(count);
  in_use_ = std::vector<std::atomic<bool>>(count);
  for (size_t i = 0; i < count; ++i) {
    Frame& frame = frames_[i];
    frame.data = storage_.data() + i * slot_bytes;
    frame.width = width;
    frame.height = height;
    frame.stride = static_cast<int>(row_bytes);
    frame.fmt = fmt;
    in_use_[i].store(false, std::memory_order_relaxed);
  }
}

int FramePool::acquire() {
  for (size_t i = 0; i < in_use_.size(); ++i) {
    bool expected = false;
    if (in_use_[i].compare_exchange_strong(expected, true)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void FramePool::release(int index) {
  if (index < 0 || index >= capacity()) {
    return;
  }
  in_use_[static_cast<size_t>(index)].store(false, std::memory_order_release);
}

Frame& FramePool::at(int index) { return frames_[static_cast<size_t>(index)]; }

const Frame& FramePool::at(int index) const {
  return frames_[static_cast<size_t>(index)];
}

}  // namespace omni
