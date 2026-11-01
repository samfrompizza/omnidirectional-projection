#include <gtest/gtest.h>

#include "ui/stats_panel.hpp"

TEST(StatsPanel, FormatsMilliseconds) {
  EXPECT_EQ(ui::format_latency(12340000), "12.34 ms");
}

TEST(StatsPanel, FormatsSubMillisecond) {
  EXPECT_EQ(ui::format_latency(450000), "0.45 ms");
}

TEST(StatsPanel, FormatsZero) {
  EXPECT_EQ(ui::format_latency(0), "0.00 ms");
}

TEST(StatsPanel, FormatsLargeValue) {
  EXPECT_EQ(ui::format_latency(1234567890), "1234.57 ms");
}
