#include <gtest/gtest.h>

#include "core/frame_pool.hpp"

TEST(FramePool, AcquiresDistinctSlots) {
  omni::FramePool pool(4, 64, 32, omni::PixelFormat::BGR24);
  const int a = pool.acquire();
  const int b = pool.acquire();
  EXPECT_GE(a, 0);
  EXPECT_GE(b, 0);
  EXPECT_NE(a, b);
}

TEST(FramePool, ReleasedSlotIsReusable) {
  omni::FramePool pool(2, 64, 32, omni::PixelFormat::BGR24);
  const int a = pool.acquire();
  pool.release(a);
  const int b = pool.acquire();
  EXPECT_EQ(a, b);
}

TEST(FramePool, ExhaustionReturnsMinusOne) {
  omni::FramePool pool(2, 64, 32, omni::PixelFormat::BGR24);
  EXPECT_GE(pool.acquire(), 0);
  EXPECT_GE(pool.acquire(), 0);
  EXPECT_EQ(pool.acquire(), -1);
}

TEST(FramePool, SlotDescribesBufferGeometry) {
  omni::FramePool pool(2, 64, 32, omni::PixelFormat::BGR24);
  const int index = pool.acquire();
  const omni::Frame& frame = pool.at(index);
  EXPECT_EQ(frame.width, 64);
  EXPECT_EQ(frame.height, 32);
  EXPECT_EQ(frame.stride, 64 * 3);
  EXPECT_EQ(frame.fmt, omni::PixelFormat::BGR24);
  EXPECT_NE(frame.data, nullptr);
}
