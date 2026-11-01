#include <gtest/gtest.h>

#include "ui/view_panel.hpp"

TEST(ViewPanel, DefaultsToErp) {
  ui::ViewPanel panel;
  EXPECT_EQ(panel.mode(), ui::ViewMode::Erp);
}

TEST(ViewPanel, SetModeRoundTrips) {
  ui::ViewPanel panel;
  panel.set_mode(ui::ViewMode::Distortion);
  EXPECT_EQ(panel.mode(), ui::ViewMode::Distortion);
  panel.set_mode(ui::ViewMode::Raw);
  EXPECT_EQ(panel.mode(), ui::ViewMode::Raw);
}

TEST(ViewPanel, ModeCountMatchesEnum) {
  EXPECT_EQ(ui::kViewModeCount, 4);
}
