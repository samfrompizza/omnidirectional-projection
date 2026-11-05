#pragma once
#include <array>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "geometry/equirectangular_camera.hpp"
namespace omni {
struct MarkerDetection {
  int id = -1;
  std::array<cv::Point2f, 4> corners;
  Eigen::Vector3d direction = Eigen::Vector3d::Zero();
  double distance_m = 0, reprojection_px = 0;
  bool pose_valid = false;
  std::string reason;
  int64_t pose_ns = 0;
};
int aruco_dictionary(const std::string& name);
MarkerDetection estimate_marker(int id, const std::array<cv::Point2f, 4>&,
                                const insta360_geometry::EquirectangularCamera&,
                                double side_m);
std::vector<MarkerDetection> detect_markers(
    const cv::Mat&, const insta360_geometry::EquirectangularCamera&,
    int dictionary, double side_m, int64_t& detect_ns);
}  // namespace omni
