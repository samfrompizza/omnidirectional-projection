#pragma once

#include <atomic>
#include <cstdint>
#include <vector>

#include "core/frame.hpp"

namespace omni {

// Fixed set of preallocated frame buffers. Slots are handed out by index so
// that no allocation happens while streaming. All slot storage lives in one
// contiguous block, so a slot's bytes can be handed to a decoder or a GPU
// upload without per-slot indirection.
class FramePool {
 public:
  FramePool(int slots, int width, int height, PixelFormat fmt);

  // Returns a slot index, or -1 when every slot is in use.
  int acquire();

  void release(int index);

  Frame& at(int index);
  const Frame& at(int index) const;

  int capacity() const { return static_cast<int>(frames_.size()); }

 private:
  std::vector<uint8_t> storage_;
  std::vector<Frame> frames_;
  std::vector<std::atomic<bool>> in_use_;
};

}  // namespace omni
