#pragma once
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <vector>

#include "geometry/lens_params.hpp"
namespace omni {
struct CalibrationResult {
  insta360_geometry::LensParams lens{1, 1, 0, 0};
  double training_rms = 0, validation_p50 = 0, validation_p95 = 0;
  std::vector<double> validation_errors;
};
CalibrationResult calibrate_lens(
    const std::vector<std::vector<cv::Point2f>>& train,
    const std::vector<std::vector<cv::Point2f>>& validation,
    cv::Size image_size, cv::Size inner_corners, double square_size,
    double fov_deg = 180);
Eigen::Matrix3d fit_rotation(const std::vector<Eigen::Vector3d>& front,
                             const std::vector<Eigen::Vector3d>& rear,
                             std::vector<double>& angular_errors);
bool run_calibration(const std::string& manifest, std::string& error);
}  // namespace omni
