#include <gtest/gtest.h>

#include "core/stage_timer.hpp"

TEST(StageTimer, EmptyTimerReportsZero) {
  omni::StageTimer timer;
  EXPECT_EQ(timer.count(), 0u);
  EXPECT_EQ(timer.percentile(0.5), 0);
  EXPECT_DOUBLE_EQ(timer.mean(), 0.0);
}

TEST(StageTimer, PercentileOfKnownSequence) {
  omni::StageTimer timer;
  for (int i = 1; i <= 100; ++i) {
    timer.add(i * 1000);
  }
  EXPECT_EQ(timer.count(), 100u);
  EXPECT_EQ(timer.percentile(0.50), 50000);
  EXPECT_EQ(timer.percentile(0.95), 95000);
  EXPECT_EQ(timer.percentile(1.00), 100000);
}

TEST(StageTimer, MeanOfKnownSequence) {
  omni::StageTimer timer;
  timer.add(1000);
  timer.add(3000);
  EXPECT_DOUBLE_EQ(timer.mean(), 2000.0);
}

TEST(StageTimer, ResetClearsSamples) {
  omni::StageTimer timer;
  timer.add(5000);
  timer.reset();
  EXPECT_EQ(timer.count(), 0u);
}

TEST(StageTimer, KeepsOnlyRecentWindow) {
  omni::StageTimer timer;
  for (int i = 0; i < 300; ++i) {
    timer.add(1000);
  }
  EXPECT_EQ(timer.count(), 256u);
}
