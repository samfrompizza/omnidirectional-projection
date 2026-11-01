#include <gtest/gtest.h>

#include <opencv2/core.hpp>

#include "project/distortion_map.hpp"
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
  params.out_width = 1920;
  params.out_height = 960;
  params.seam_feather_deg = 3.0;
  return params;
}

}  // namespace

TEST(DistortionMap, HasOutputSizeAndFloatType) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  const cv::Mat heat = omni::DistortionMap::compute(maps);
  EXPECT_EQ(heat.rows, 960);
  EXPECT_EQ(heat.cols, 1920);
  EXPECT_EQ(heat.type(), CV_32F);
}

TEST(DistortionMap, ValuesAreNormalised) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  const cv::Mat heat = omni::DistortionMap::compute(maps);
  double min_value = 0.0;
  double max_value = 0.0;
  cv::minMaxLoc(heat, &min_value, &max_value);
  EXPECT_GE(min_value, 0.0);
  EXPECT_LE(max_value, 1.0);
  EXPECT_GT(max_value, 0.0);
}

TEST(DistortionMap, GrowsTowardPoles) {
  const omni::ProjectionMaps maps =
      omni::MapBuilder::build(make_params(), make_rig());
  const cv::Mat heat = omni::DistortionMap::compute(maps);
  const int cx = maps.out_width / 2;
  const double equator = heat.at<float>(maps.out_height / 2, cx);
  const double pole = heat.at<float>(2, cx);
  EXPECT_GT(pole, equator);
}

TEST(DistortionMap, EmptyMapsReturnEmptyHeatmap) {
  omni::ProjectionMaps empty;
  const cv::Mat heat = omni::DistortionMap::compute(empty);
  EXPECT_TRUE(heat.empty());
}
