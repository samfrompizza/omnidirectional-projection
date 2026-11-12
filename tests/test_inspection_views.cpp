#include <gtest/gtest.h>

#include <opencv2/aruco.hpp>
#include <opencv2/imgcodecs.hpp>

#include "detect/aruco.hpp"
#include "geometry/coordinates.hpp"
#include "project/perspective_view.hpp"

namespace {
cv::Mat direction_image(int width, int height) {
  cv::Mat image(height, width, CV_8UC3);
  for (int y = 0; y < height; ++y)
    for (int x = 0; x < width; ++x) {
      auto ray = omni::erp_ray(x, y, width, height);
      image.at<cv::Vec3b>(y, x) = {
          cv::saturate_cast<uint8_t>((ray.x() + 1) * 120),
          cv::saturate_cast<uint8_t>((ray.y() + 1) * 120),
          cv::saturate_cast<uint8_t>((ray.z() + 1) * 120)};
    }
  return image;
}
}  // namespace
TEST(InspectionViews, PerspectiveLooksInAllDirectionsAndCrossesLongitudeCut) {
  auto image = direction_image(1440, 720);
  insta360_geometry::EquirectangularCamera camera(image.cols, image.rows);
  for (double yaw : {0., 90., 179., -179.}) {
    auto rotation = omni::view_rotation(yaw, 45, 0);
    auto view =
        omni::render_perspective(image, camera, yaw, 45, 0, 90, 101, 101);
    const auto center = view.at<cv::Vec3b>(50, 50);
    auto ray = rotation * Eigen::Vector3d::UnitZ();
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(center[i], (ray[i] + 1) * 120, 1);
    EXPECT_GT(cv::mean(view)[0] + cv::mean(view)[1] + cv::mean(view)[2], 100);
  }
}
TEST(InspectionViews,
     VirtualPreviewUsesTheSolverBasisWithoutSquaringTheMarker) {
  auto image = direction_image(1440, 720);
  insta360_geometry::EquirectangularCamera camera(image.cols, image.rows);
  for (double yaw : {45., 179.}) {
    const auto location = omni::view_rotation(yaw, 30, 0);
    const auto tilt = omni::view_rotation(25, 0, 10);
    const std::array<Eigen::Vector3d, 4> vertices = {
        Eigen::Vector3d(-.3, -.3, 0), Eigen::Vector3d(.3, -.3, 0),
        Eigen::Vector3d(.3, .3, 0), Eigen::Vector3d(-.3, .3, 0)};
    std::array<cv::Point2f, 4> corners;
    for (int i = 0; i < 4; ++i) {
      auto p = camera.rayToPixel(
          location * (Eigen::Vector3d(0, 0, 2) + tilt * vertices[i]));
      ASSERT_TRUE(p);
      corners[i] = *p;
    }
    auto d = omni::estimate_marker(5, corners, camera, .6);
    ASSERT_TRUE(d.pose_valid) << d.reason;
    ASSERT_TRUE(d.virtual_camera.valid);
    const auto &v = d.virtual_camera;
    for (int i = 0; i < 4; ++i) {
      auto ray = camera.pixelToRay(corners[i]);
      ASSERT_TRUE(ray);
      auto local = v.camera_to_world.transpose() * *ray;
      EXPECT_NEAR(v.normalized[i].x, local.x() / local.z(), 1e-10);
      EXPECT_NEAR(v.normalized[i].y, local.y() / local.z(), 1e-10);
    }
    auto preview = omni::render_virtual_marker(image, camera, v);
    ASSERT_EQ(preview.size(), cv::Size(512, 512));
    EXPECT_GT(cv::mean(preview)[0], 50);
    auto annotated = omni::render_virtual_marker(image, camera, v, true);
    EXPECT_GT(cv::norm(preview, annotated, cv::NORM_L1), 0);
  }
  EXPECT_TRUE(omni::render_virtual_marker(image, camera, {}).empty());
}

TEST(InspectionViews, MarkerPixelsRemainDetectableInThePnpCamera) {
  cv::Mat image(720, 1440, CV_8UC3, cv::Scalar(235, 235, 235)), pattern;
  auto dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);
  cv::aruco::drawMarker(dictionary, 5, 256, pattern);
  const Eigen::Matrix3d location = omni::view_rotation(60, 15, 0);
  const Eigen::Matrix3d orientation =
      location * omni::view_rotation(25, 15, 10);
  const Eigen::Vector3d center = location * Eigen::Vector3d(0, 0, 1.5);
  const double side = .5;
  for (int y = 0; y < image.rows; ++y)
    for (int x = 0; x < image.cols; ++x) {
      auto ray = omni::erp_ray(x, y, image.cols, image.rows);
      double denominator = orientation.col(2).dot(ray);
      if (denominator <= 0) continue;
      double t = orientation.col(2).dot(center) / denominator;
      const Eigen::Vector3d local =
          orientation.transpose() * (t * ray - center);
      double u = (local.x() / side + .5) * 256,
             v = (local.y() / side + .5) * 256;
      if (u >= 0 && u < 256 && v >= 0 && v < 256) {
        auto value =
            pattern.at<uint8_t>(static_cast<int>(v), static_cast<int>(u));
        image.at<cv::Vec3b>(y, x) = {value, value, value};
      }
    }
  insta360_geometry::EquirectangularCamera camera(image.cols, image.rows);
  int64_t ns = 0;
  auto detections =
      omni::detect_markers(image, camera, cv::aruco::DICT_6X6_250, side, ns);
  ASSERT_EQ(detections.size(), 1u);
  ASSERT_TRUE(detections[0].pose_valid) << detections[0].reason;
  EXPECT_NEAR(detections[0].distance_m, 1.5, .05);
  auto preview =
      omni::render_virtual_marker(image, camera, detections[0].virtual_camera);
  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(preview, dictionary, corners, ids);
  ASSERT_EQ(ids.size(), 1u);
  EXPECT_EQ(ids[0], 5);
  // A tilted marker must remain a quadrilateral, not a homography-flattened
  // square.
  EXPECT_GT(std::abs(cv::norm(corners[0][0] - corners[0][3]) -
                     cv::norm(corners[0][1] - corners[0][2])),
            10);
  EXPECT_TRUE(cv::imwrite("/tmp/omni_virtual_marker_preview.png", preview));
}

TEST(InspectionViews, PerspectiveCacheTracksSourceOrientationAndPixelChanges) {
  auto image = direction_image(1440, 720);
  insta360_geometry::EquirectangularCamera first(image.cols, image.rows);
  insta360_geometry::EquirectangularCamera rotated(
      image.cols, image.rows, 180, omni::view_rotation(90, 0, 0));
  auto a = omni::render_perspective(image, first, 0, 0, 0, 90, 101, 101);
  auto b = omni::render_perspective(image, rotated, 0, 0, 0, 90, 101, 101);
  EXPECT_GT(cv::norm(a, b, cv::NORM_L1), 100);
  cv::Mat black(image.size(), image.type(), cv::Scalar(0, 0, 0));
  auto c = omni::render_perspective(black, rotated, 0, 0, 0, 90, 101, 101);
  EXPECT_EQ(cv::norm(c, cv::NORM_INF), 0);
}
