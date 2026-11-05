#include <gtest/gtest.h>

#include "project/distortion_map.hpp"
#include "project/map_builder.hpp"
TEST(DistortionMap, AnalyticalStretchHasFixedPhysicalScale) {
  auto a = omni::DistortionMap::erp_stretch(360, 180);
  auto b = omni::DistortionMap::erp_stretch(720, 360);
  EXPECT_NEAR(a.at<float>(90, 180), 1, 1e-6);
  EXPECT_NEAR(a.at<float>(30, 180), 2, 1e-5);
  EXPECT_NEAR(b.at<float>(60, 360), 2, 1e-5);
}
TEST(DistortionMap, IdentitySamplingHasUnitAreaAndInvalidBoundaries) {
  omni::ProjectionMaps m;
  m.front_x = cv::Mat(12, 12, CV_32F);
  m.front_y = m.front_x.clone();
  m.rear_x = m.front_x.clone();
  m.rear_y = m.front_x.clone();
  m.weight = cv::Mat(12, 12, CV_32F, cv::Scalar(1));
  for (int y = 0; y < 12; ++y)
    for (int x = 0; x < 12; ++x) {
      m.front_x.at<float>(y, x) = x;
      m.front_y.at<float>(y, x) = y;
    }
  auto a = omni::DistortionMap::compute(m);
  EXPECT_FLOAT_EQ(a.at<float>(5, 5), 1);
  EXPECT_TRUE(std::isnan(a.at<float>(0, 0)));
  m.weight.at<float>(5, 6) = 0;
  auto b = omni::DistortionMap::compute(m);
  EXPECT_TRUE(std::isnan(b.at<float>(5, 5)));
}
TEST(DistortionMap, EmptyReturnsEmpty) {
  EXPECT_TRUE(omni::DistortionMap::compute({}).empty());
}
