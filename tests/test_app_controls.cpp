#include <gtest/gtest.h>

#include "ui/app.hpp"

// app.hpp's `using omni::ProjectionParams/ProjectionType` live inside
// `namespace ui` and do not leak into this global-scope test file.
using omni::ProjectionParams;
using omni::ProjectionType;

TEST(AppControls, ReadControlsMirrorsPipelineProjection) {
  ProjectionParams params;
  params.yaw_deg = 12.0;
  params.pitch_deg = -7.0;
  params.roll_deg = 3.0;
  params.fov_deg = 150.0;

  const ui::ControlState state =
      ui::read_controls_from(params, ui::ViewMode::DynamicErp, 2.5f);
  EXPECT_FLOAT_EQ(state.yaw_deg, 12.0f);
  EXPECT_FLOAT_EQ(state.pitch_deg, -7.0f);
  EXPECT_FLOAT_EQ(state.roll_deg, 3.0f);
  EXPECT_FLOAT_EQ(state.fov_deg, 150.0f);
  EXPECT_FLOAT_EQ(state.zoom, 2.5f);
  EXPECT_EQ(state.mode, ui::ViewMode::DynamicErp);
}

TEST(AppControls, ApplyControlsWritesProjection) {
  ProjectionParams params;
  ui::ControlState state;
  state.yaw_deg = 45.0f;
  state.pitch_deg = 10.0f;
  state.roll_deg = -5.0f;
  state.fov_deg = 120.0f;
  state.zoom = 1.0f;
  state.mode = ui::ViewMode::Erp;

  ui::apply_controls_to(state, params);
  EXPECT_DOUBLE_EQ(params.yaw_deg, 45.0);
  EXPECT_DOUBLE_EQ(params.pitch_deg, 10.0);
  EXPECT_DOUBLE_EQ(params.roll_deg, -5.0);
  EXPECT_DOUBLE_EQ(params.fov_deg, 120.0);
}

TEST(AppControls, AutomaticErpSelectsAndExitsWithoutChangingManualMode) {
  ProjectionParams params;
  ui::ControlState state;
  state.mode = ui::ViewMode::DynamicErpAruco;
  ui::apply_controls_to(state, params);
  EXPECT_EQ(params.type, ProjectionType::DynamicErpAruco);
  for (auto mode : {ui::ViewMode::Raw, ui::ViewMode::PnpMarker,
                    ui::ViewMode::SdkStitched, ui::ViewMode::Perspective,
                    ui::ViewMode::Erp}) {
    params.type = ProjectionType::DynamicErpAruco;
    state.mode = mode;
    ui::apply_controls_to(state, params);
    EXPECT_EQ(params.type, ProjectionType::Erp);
  }
}

TEST(AppControls, DynamicErpModeSelectsDynamicType) {
  ProjectionParams params;
  ui::ControlState state;
  state.mode = ui::ViewMode::DynamicErp;
  ui::apply_controls_to(state, params);
  EXPECT_EQ(params.type, ProjectionType::DynamicErp);
}

TEST(AppControls, ErpModeSelectsErpType) {
  ProjectionParams params;
  params.type = ProjectionType::DynamicErp;
  ui::ControlState state;
  state.mode = ui::ViewMode::Erp;
  ui::apply_controls_to(state, params);
  EXPECT_EQ(params.type, ProjectionType::Erp);
}

TEST(AppControls, PerspectiveUsesFullStaticSphere) {
  ProjectionParams params;
  params.type = ProjectionType::DynamicErp;
  ui::ControlState state;
  state.mode = ui::ViewMode::Perspective;
  state.fov_deg = 60;
  ui::apply_controls_to(state, params);
  EXPECT_EQ(params.type, ProjectionType::Erp);
  EXPECT_DOUBLE_EQ(params.fov_deg, 180);
}

TEST(AppControls, CameraDragLooksAroundAndWheelChangesFov) {
  ProjectionParams p;
  double fov = 90;
  ui::ViewInput input;
  input.image_width = 1000;
  input.pan_dx = 500;
  input.pan_dy = 10000;
  input.wheel = 1;
  ui::apply_camera_input(input, p, fov);
  EXPECT_NEAR(p.yaw_deg, -45, 1e-5);
  EXPECT_GT(p.pitch_deg, 80);
  EXPECT_LT(fov, 90);
  input.wheel = 10000;
  ui::apply_camera_input(input, p, fov);
  EXPECT_DOUBLE_EQ(fov, 5);
  EXPECT_DOUBLE_EQ(p.pitch_deg, 90);
  input.wheel = -10000;
  ui::apply_camera_input(input, p, fov);
  EXPECT_DOUBLE_EQ(fov, 170);
  EXPECT_GE(p.yaw_deg, -180);
  EXPECT_LE(p.yaw_deg, 180);
}
