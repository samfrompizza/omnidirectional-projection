#pragma once
#include "project/projection_params.hpp"
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <vector>
namespace omni {
struct VisualRotation {
  Eigen::Quaterniond previous_from_current = Eigen::Quaterniond::Identity();
  bool valid = false;
  size_t inliers = 0, matches = 0;
  double error_deg = 0;
};
// Corresponding unit bearings, current -> previous. Reject independent motion.
VisualRotation
robust_bearing_rotation(const std::vector<Eigen::Vector3d> &current,
                        const std::vector<Eigen::Vector3d> &previous);
class BackgroundRotation {
public:
  VisualRotation update(const cv::Mat &prepared_fisheye, const LensRig &);
  void reset() {
    previous_.release();
    previous_points_.clear();
  }

private:
  cv::Mat previous_;
  std::vector<cv::Point2f> previous_points_;
};
} // namespace omni
