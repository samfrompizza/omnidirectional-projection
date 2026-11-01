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
  return 3;
}

}  // namespace

FramePool::FramePool(int slots, int width, int height, PixelFormat fmt) {
  if (slots <= 0 || width <= 0 || height <= 0) {
    throw std::invalid_argument("FramePool requires positive dimensions");
  }
  const int bpp = bytes_per_pixel(fmt);
  const size_t row_bytes = static_cast<size_t>(width) * bpp;
  // NV12 stores a full luma plane plus a half-height interleaved chroma plane.
  const size_t total = fmt == PixelFormat::NV12
                           ? row_bytes * height * 3 / 2
                           : row_bytes * height;
  slots_.resize(static_cast<size_t>(slots));
  for (Slot& slot : slots_) {
    slot.storage.assign(total, 0);
    slot.frame.data = slot.storage.data();
    slot.frame.width = width;
    slot.frame.height = height;
    slot.frame.stride = static_cast<int>(row_bytes);
    slot.frame.fmt = fmt;
  }
}

int FramePool::acquire() {
  for (size_t i = 0; i < slots_.size(); ++i) {
    bool expected = false;
    if (slots_[i].in_use.compare_exchange_strong(expected, true)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void FramePool::release(int index) {
  if (index < 0 || index >= capacity()) {
    return;
  }
  slots_[static_cast<size_t>(index)].in_use.store(false);
}

Frame& FramePool::at(int index) { return slots_[static_cast<size_t>(index)].frame; }

const Frame& FramePool::at(int index) const {
  return slots_[static_cast<size_t>(index)].frame;
}

}  // namespace omni
