#include <gtest/gtest.h>

#include "core/ring_buffer.hpp"

TEST(RingBuffer, PushPopPreservesOrder) {
  omni::RingBuffer<int, 4> buffer;
  EXPECT_TRUE(buffer.push(1));
  EXPECT_TRUE(buffer.push(2));
  int value = 0;
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 1);
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 2);
}

TEST(RingBuffer, PopOnEmptyReturnsFalse) {
  omni::RingBuffer<int, 4> buffer;
  int value = 0;
  EXPECT_FALSE(buffer.pop(value));
  EXPECT_EQ(buffer.dropped(), 0u);
}

TEST(RingBuffer, OverflowDropsOldest) {
  omni::RingBuffer<int, 2> buffer;
  EXPECT_TRUE(buffer.push(1));
  EXPECT_TRUE(buffer.push(2));
  EXPECT_TRUE(buffer.push(3));
  EXPECT_EQ(buffer.dropped(), 1u);
  int value = 0;
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 2);
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 3);
}

TEST(RingBuffer, SizeTracksOccupancy) {
  omni::RingBuffer<int, 4> buffer;
  EXPECT_EQ(buffer.size(), 0u);
  buffer.push(7);
  EXPECT_EQ(buffer.size(), 1u);
  int value = 0;
  buffer.pop(value);
  EXPECT_EQ(buffer.size(), 0u);
}
