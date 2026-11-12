#include <gtest/gtest.h>

#include <cmath>

#include "project/map_builder.hpp"

namespace {

omni::LensRig make_rig() {
  omni::LensRig rig;
  rig.front = insta360_geometry::LensParams{480.0, 480.0, 480.0, 480.0};
  rig.rear = insta360_geometry::LensParams{480.0, 480.0, 480.0, 480.0};
  rig.half_width = 960;
  rig.half_height = 960;
  return rig;
}

omni::ProjectionParams make_params() {
  omni::ProjectionParams params;
  params.type = omni::ProjectionType::Erp;
  params.yaw_deg = 0.0;
  params.pitch_deg = 0.0;
  params.roll_deg = 0.0;
  params.fov_deg = 180.0;
  params.out_width = 1920;
  params.out_height = 960;
  params.seam_feather_deg = 3.0;
  return params;
}

}  // namespace

TEST(MapBuilder, ProducesMapsOfOutputSize) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  EXPECT_EQ(maps.front_x.rows, 960);
  EXPECT_EQ(maps.front_x.cols, 1920);
  EXPECT_EQ(maps.front_x.type(), CV_32F);
  EXPECT_EQ(maps.rear_x.size(), maps.front_x.size());
  EXPECT_EQ(maps.weight.size(), maps.front_x.size());
}

TEST(MapBuilder, CenterPixelHitsFrontLensCenter) {
  const omni::LensRig rig = make_rig();
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), rig);
  const int cx = maps.out_width / 2;
  const int cy = maps.out_height / 2;
  EXPECT_NEAR(maps.front_x.at<float>(cy, cx), rig.front.cx, 1.0f);
  EXPECT_NEAR(maps.front_y.at<float>(cy, cx), rig.front.cy, 1.0f);
}

TEST(MapBuilder, IdentityRotationMatchesPlainErp) {
  omni::ProjectionParams erp = make_params();
  omni::ProjectionParams dynamic = make_params();
  dynamic.type = omni::ProjectionType::DynamicErp;
  const omni::LensRig rig = make_rig();
  const omni::ProjectionMaps a = omni::MapBuilder::build(erp, rig);
  const omni::ProjectionMaps b = omni::MapBuilder::build(dynamic, rig);
  EXPECT_EQ(cv::norm(a.front_x, b.front_x, cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(a.front_y, b.front_y, cv::NORM_INF), 0.0);
}

TEST(MapBuilder, YawMovesCenterToExpectedLensPosition) {
  omni::ProjectionParams params = make_params();
  params.type = omni::ProjectionType::DynamicErp;
  params.yaw_deg = 180.0;
  const omni::LensRig rig = make_rig();
  const omni::ProjectionMaps maps = omni::MapBuilder::build(params, rig);
  const int cx = maps.out_width / 2;
  const int cy = maps.out_height / 2;
  // The rear lens is antipodal to the front lens (body -X), so a 180 degree
  // yaw puts the rear lens axis at the ERP center: the rear map must point at
  // the rear lens principal point.
  EXPECT_NEAR(maps.rear_x.at<float>(cy, cx), rig.rear.cx, 1.0f);
  EXPECT_NEAR(maps.rear_y.at<float>(cy, cx), rig.rear.cy, 1.0f);
}

TEST(MapBuilder, WeightIsZeroAtRearCenterAndOneAtFrontCenter) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  const int cx = maps.out_width / 2;
  const int cy = maps.out_height / 2;
  EXPECT_NEAR(maps.weight.at<float>(cy, cx), 1.0f, 1e-3f);
  EXPECT_NEAR(maps.weight.at<float>(cy, 0), 0.0f, 1e-3f);
}

TEST(MapBuilder, ExtrinsicsAffectRearMapOnly) {
  const omni::LensRig identity = make_rig();
  omni::LensRig calibrated = make_rig();
  calibrated.rear_rotation_deg[0] = -0.5;
  calibrated.rear_rotation_deg[2] = 1.1;
  calibrated.rear_translation[2] = -0.105;
  const omni::ProjectionParams params = make_params();
  const auto a = omni::MapBuilder::build(params, identity);
  const auto b = omni::MapBuilder::build(params, calibrated);
  // The front lens is the reference: extrinsics must not touch its maps.
  EXPECT_EQ(cv::norm(a.front_x, b.front_x, cv::NORM_INF), 0.0);
  EXPECT_EQ(cv::norm(a.front_y, b.front_y, cv::NORM_INF), 0.0);
  // The rear maps must shift (rotation + translation perturb the direction).
  EXPECT_GT(cv::norm(a.rear_x, b.rear_x, cv::NORM_INF), 1e-3);
  EXPECT_GT(cv::norm(a.rear_y, b.rear_y, cv::NORM_INF), 1e-3);
}
TEST(MapBuilder, SameParamsDetectsChange) {
  omni::ProjectionParams a = make_params();
  omni::ProjectionParams b = make_params();
  EXPECT_TRUE(omni::MapBuilder::same_params(a, b));
  b.yaw_deg = 1.0;
  EXPECT_FALSE(omni::MapBuilder::same_params(a, b));
}

TEST(MapBuilder, FovClampsVerticalBand) {
  const omni::LensRig rig;
  omni::ProjectionParams wide;
  wide.fov_deg = 180.0;
  omni::ProjectionParams narrow;
  narrow.fov_deg = 90.0;
  const auto a = omni::MapBuilder::build(wide, rig);
  const auto b = omni::MapBuilder::build(narrow, rig);
  // The top row (y = 0) must map to a different latitude when fov changes.
  EXPECT_GT(cv::norm(a.front_x.row(0), b.front_x.row(0), cv::NORM_INF), 1e-3);
  EXPECT_GT(cv::norm(a.front_y.row(0), b.front_y.row(0), cv::NORM_INF), 1e-3);
}


TEST(MapBuilder, MatrixOverrideMatchesEulerGeometryAndInvalidatesCache) {
  omni::ProjectionParams a;
  a.out_width = 96; a.out_height = 48;
  a.type = omni::ProjectionType::DynamicErp;
  a.yaw_deg = 20; a.pitch_deg = 10; a.roll_deg = 30;
  auto b = a;
  b.rotation_override = true;
  b.camera_from_view = omni::view_rotation(20, 10, 30);
  b.yaw_deg = b.pitch_deg = b.roll_deg = 0;
  const auto x = omni::MapBuilder::build(a, {});
  const auto y = omni::MapBuilder::build(b, {});
  EXPECT_NEAR(cv::norm(x.front_x, y.front_x, cv::NORM_INF), 0, 1e-5);
  EXPECT_NEAR(cv::norm(x.rear_y, y.rear_y, cv::NORM_INF), 0, 1e-5);
  EXPECT_NEAR(cv::norm(x.weight, y.weight, cv::NORM_INF), 0, 1e-6);
  auto changed = b;
  changed.camera_from_view = omni::view_rotation(21, 10, 30);
  EXPECT_FALSE(omni::MapBuilder::same_params(b, changed));
}
