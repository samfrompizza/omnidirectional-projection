#include <gtest/gtest.h>

#include "ui/view_panel.hpp"

TEST(ViewPanel, DefaultsToErp) {
  ui::ViewPanel panel;
  EXPECT_EQ(panel.mode(), ui::ViewMode::Erp);
}

TEST(ViewPanel, SetModeRoundTrips) {
  ui::ViewPanel panel;
  panel.set_mode(ui::ViewMode::SdkStitched);
  EXPECT_EQ(panel.mode(), ui::ViewMode::SdkStitched);
  panel.set_mode(ui::ViewMode::Raw);
  EXPECT_EQ(panel.mode(), ui::ViewMode::Raw);
}

TEST(ViewPanel, ModeCountMatchesEnum) {
  EXPECT_EQ(ui::kViewModeCount,
            static_cast<int>(ui::ViewMode::DynamicErpAruco) + 1);
}
