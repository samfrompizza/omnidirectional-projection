#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <string>

namespace omni {
struct ImuSample {
  int64_t camera_ns = 0, ingress_ns = 0;
  Eigen::Vector3d acceleration =
      Eigen::Vector3d::Zero(); // SDK units until calibrated
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero(); // rad/s
  bool discontinuity = false;
};
struct ExposureSample {
  int64_t camera_ns = 0;
  double seconds = 0;
};
struct StabilizationConfig {
  bool enabled = false, visual_correction = true;
  double smoothing_s = 0.5;
  // Gyroscope in rad/s. Timestamp scaling belongs to SourceConfig; acceleration
  // is checked at rest.
  double acceleration_scale = 0; // 0 = determine g versus m/s^2 at rest
  Eigen::Quaterniond camera_from_imu = Eigen::Quaterniond::Identity();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero(); // IMU frame, rad/s
  int64_t time_offset_ns = 0; // IMU time = frame time + offset
  bool calibrated = false;
};
struct StabilizationStatus {
  std::string state = "Off";
  double imu_hz = 0, age_ms = 0, visual_error_deg = 0, processing_ms = 0;
  size_t visual_inliers = 0, rejected_samples = 0, gaps = 0;
  double raw_rotation_deg = 0, residual_rotation_deg = 0;
  bool active = false, visual_valid = false;
  StabilizationConfig calibration;
};
} // namespace omni
