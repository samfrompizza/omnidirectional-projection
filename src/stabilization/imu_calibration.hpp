#pragma once
#include "stabilization/types.hpp"
#include <deque>
namespace omni {
struct RotationInterval {
  int64_t from = 0, to = 0;
  Eigen::Vector3d angle =
      Eigen::Vector3d::Zero(); // camera-frame physical rotation vector
};
struct ImuAlignment {
  bool valid = false;
  Eigen::Quaterniond camera_from_imu = Eigen::Quaterniond::Identity();
  int64_t time_offset_ns = 0;
  double relative_error = 1;
};
bool integrate_gyro(const std::deque<ImuSample> &, const Eigen::Vector3d &bias,
                    int64_t from, int64_t to, Eigen::Vector3d &angle);
ImuAlignment solve_imu_alignment(const std::deque<ImuSample> &,
                                 const Eigen::Vector3d &bias,
                                 const std::deque<RotationInterval> &);
} // namespace omni
