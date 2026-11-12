#pragma once
#include "stabilization/imu_calibration.hpp"
#include "stabilization/types.hpp"
#include "stabilization/visual_rotation.hpp"
#include <deque>
extern "C" {
#include "FusionAhrs.h"
#include "FusionBias.h"
}
namespace omni {
class Stabilizer {
public:
  explicit Stabilizer(const StabilizationConfig &config = {});
  void reset(const StabilizationConfig &);
  void ingest(const ImuSample &);
  Eigen::Matrix3d process(int64_t camera_ns, bool time_valid,
                          const cv::Mat &prepared, const LensRig &,
                          const Eigen::Matrix3d &user);
  void set_options(bool visual, double smoothing_s);
  const StabilizationStatus &status() const { return status_; }

private:
  bool integrate_raw(int64_t from, int64_t to, Eigen::Vector3d &) const;
  bool calibrate_axes(int64_t now);
  void initialise_filter();
  StabilizationConfig config_;
  StabilizationStatus status_;
  std::deque<ImuSample> samples_;
  std::deque<RotationInterval> calibration_pairs_;
  BackgroundRotation background_;
  FusionAhrs ahrs_{};
  FusionBias bias_{};
  bool filter_ready_ = false, smooth_ready_ = false, stationary_ready_ = false;
  int64_t filter_ns_ = -1, previous_frame_ns_ = -1, stationary_start_ = -1;
  int64_t last_calibration_attempt_ = -1;
  size_t stationary_count_ = 0;
  Eigen::Vector3d stationary_gyro_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d stationary_accel_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_accel_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d last_gyro_camera_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond previous_orientation_ = Eigen::Quaterniond::Identity();
  Eigen::Quaterniond smooth_ = Eigen::Quaterniond::Identity();
  Eigen::Matrix3d held_ = Eigen::Matrix3d::Identity();
};
} // namespace omni
