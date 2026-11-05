#include <gtest/gtest.h>

#include "geometry/coordinates.hpp"
#include "geometry/equirectangular_camera.hpp"
#include "geometry/polynomial_model.hpp"
#include "project/map_builder.hpp"
TEST(OpticalGeometry, CanonicalDirectionsAndSignedRotations) {
  insta360_geometry::EquirectangularCamera camera(400, 200);
  EXPECT_NEAR(
      (*camera.pixelToRay({200, 100}) - Eigen::Vector3d::UnitZ()).norm(), 0,
      1e-12);
  EXPECT_NEAR(
      (*camera.pixelToRay({300, 100}) - Eigen::Vector3d::UnitX()).norm(), 0,
      1e-12);
  EXPECT_NEAR((*camera.pixelToRay({200, 0}) + Eigen::Vector3d::UnitY()).norm(),
              0, 1e-12);
  EXPECT_NEAR((omni::view_rotation(90, 0, 0) * Eigen::Vector3d::UnitZ() -
               Eigen::Vector3d::UnitX())
                  .norm(),
              0, 1e-12);
  EXPECT_NEAR((omni::view_rotation(0, 90, 0) * Eigen::Vector3d::UnitZ() +
               Eigen::Vector3d::UnitY())
                  .norm(),
              0, 1e-12);
  EXPECT_NEAR((omni::view_rotation(0, 0, 90) * Eigen::Vector3d::UnitX() -
               Eigen::Vector3d::UnitY())
                  .norm(),
              0, 1e-12);
}
TEST(OpticalGeometry,
     PolynomialRoundTripIncludesAnisotropyAndBeyondHemisphere) {
  insta360_geometry::LensParams p{200, 240, 250, 245};
  p.k[0] = .02;
  p.k[1] = -.001;
  p.theta_max = 1.8;
  insta360_geometry::PolynomialModel model;
  for (double t = .1; t < 1.8; t += .15) {
    Eigen::Vector3d ray(std::sin(t) * .6, std::sin(t) * .8, std::cos(t));
    auto pixel = model.rayToPixel(ray, p);
    ASSERT_TRUE(pixel);
    auto inverse = model.pixelToRay(*pixel, p);
    ASSERT_TRUE(inverse);
    EXPECT_NEAR((*inverse - ray).norm(), 0, 1e-10);
  }
  EXPECT_FALSE(model.rayToPixel({0, 0, -1}, p));
}
TEST(OpticalGeometry,
     TranslationDoesNotChangeDirectionMapsAndValidLensIsNotDimmed) {
  omni::LensRig rig;
  rig.front.theta_max = rig.rear.theta_max = 1.7;
  omni::ProjectionParams p;
  p.out_width = 120;
  p.out_height = 60;
  auto a = omni::MapBuilder::build(p, rig);
  rig.rear_translation[0] = 4;
  auto b = omni::MapBuilder::build(p, rig);
  EXPECT_EQ(cv::norm(a.rear_x, b.rear_x, cv::NORM_INF), 0);
  for (int y = 0; y < 60; ++y)
    for (int x = 0; x < 120; ++x) {
      bool f = a.front_valid.at<uint8_t>(y, x),
           r = a.rear_valid.at<uint8_t>(y, x);
      if (f && !r) {
        EXPECT_FLOAT_EQ(a.weight.at<float>(y, x), 1);
      }
      if (r && !f) {
        EXPECT_FLOAT_EQ(a.weight.at<float>(y, x), 0);
      }
    }
}
