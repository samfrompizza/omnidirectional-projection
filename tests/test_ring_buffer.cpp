#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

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

TEST(RingBuffer, OverflowDropsNewest) {
  omni::RingBuffer<int, 2> buffer;
  EXPECT_TRUE(buffer.push(1));
  EXPECT_TRUE(buffer.push(2));
  EXPECT_FALSE(buffer.push(3));
  EXPECT_EQ(buffer.dropped(), 1u);
  int value = 0;
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 1);
  EXPECT_TRUE(buffer.pop(value));
  EXPECT_EQ(value, 2);
  EXPECT_FALSE(buffer.pop(value));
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

TEST(RingBuffer, ConcurrentProducerConsumerNeverDuplicatesOrReorders) {
  constexpr uint64_t kTotal = 200000;
  omni::RingBuffer<uint64_t, 8> buffer;
  std::vector<uint64_t> received;
  received.reserve(kTotal);
  std::atomic<bool> producer_done{false};

  std::thread producer([&]() {
    for (uint64_t i = 0; i < kTotal; ++i) {
      buffer.push(i);
    }
    producer_done.store(true, std::memory_order_release);
  });

  uint64_t value = 0;
  for (;;) {
    if (buffer.pop(value)) {
      received.push_back(value);
      continue;
    }
    // "done" means no future pushes; drain anything pushed before the flag
    // was set, then break only when a post-done pop is also empty.
    if (producer_done.load(std::memory_order_acquire)) {
      if (buffer.pop(value)) {
        received.push_back(value);
        continue;
      }
      break;
    }
  }
  producer.join();

  ASSERT_FALSE(received.empty());
  for (size_t i = 1; i < received.size(); ++i) {
    EXPECT_LT(received[i - 1], received[i]) << "at index " << i;
  }
  // Drop-newest FIFO keeps an exact count invariant: every push is either
  // delivered exactly once or counted as dropped.
  EXPECT_EQ(received.size() + buffer.dropped(), kTotal);
}
