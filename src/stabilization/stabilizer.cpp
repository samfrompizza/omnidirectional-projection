#include "stabilization/stabilizer.hpp"
#include "geometry/coordinates.hpp"
#include <Eigen/Eigenvalues>
#include <Eigen/SVD>
#include <algorithm>
#include <chrono>
#include <limits>
namespace omni {
namespace {
FusionVector vector(const Eigen::Vector3d &v) {
  FusionVector out;
  out.axis.x = v.x();
  out.axis.y = v.y();
  out.axis.z = v.z();
  return out;
}
Eigen::Quaterniond quaternion(FusionQuaternion q) {
  return Eigen::Quaterniond(q.element.w, q.element.x, q.element.y, q.element.z)
      .normalized();
}
FusionQuaternion quaternion(const Eigen::Quaterniond &q) {
  FusionQuaternion out;
  out.element.w = q.w();
  out.element.x = q.x();
  out.element.y = q.y();
  out.element.z = q.z();
  return out;
}
Eigen::Vector3d rotation_vector(Eigen::Quaterniond q) {
  q.normalize();
  if (q.w() < 0)
    q.coeffs() *= -1;
  Eigen::AngleAxisd aa(q);
  return aa.axis() * aa.angle();
}
Eigen::Quaterniond rotation(const Eigen::Vector3d &v) {
  const double a = v.norm();
  return a < 1e-12 ? Eigen::Quaterniond::Identity()
                   : Eigen::Quaterniond(Eigen::AngleAxisd(a, v / a));
}
} // namespace
Stabilizer::Stabilizer(const StabilizationConfig &c) { reset(c); }
void Stabilizer::reset(const StabilizationConfig &c) {
  config_ = c;
  status_ = {};
  status_.calibration = c;
  status_.state =
      c.enabled
          ? (c.calibrated ? "Waiting for IMU"
                          : "Calibration: hold camera still for 2 seconds")
          : "Off";
  samples_.clear();
  calibration_pairs_.clear();
  background_.reset();
  filter_ready_ = smooth_ready_ = false;
  stationary_ready_ = c.calibrated;
  filter_ns_ = previous_frame_ns_ = stationary_start_ =
      last_calibration_attempt_ = -1;
  stationary_count_ = 0;
  stationary_gyro_.setZero();
  stationary_accel_.setZero();
  last_accel_.setZero();
  held_.setIdentity();
  initialise_filter();
}
void Stabilizer::initialise_filter() {
  FusionAhrsInitialise(&ahrs_);
  auto settings = fusionAhrsDefaultSettings;
  settings.sampleRate = 200;
  settings.gain = .5;
  settings.accelerationRejection = 10;
  settings.rejectionTimeout = 5;
  FusionAhrsSetSettings(&ahrs_, &settings);
  FusionBiasInitialise(&bias_);
  FusionBiasSettings bias_settings{200, .5, 3};
  FusionBiasSetSettings(&bias_, &bias_settings);
}
void Stabilizer::set_options(bool visual, double seconds) {
  config_.visual_correction = visual;
  config_.smoothing_s = seconds;
}
void Stabilizer::ingest(const ImuSample &sample) {
  if (sample.camera_ns < 0 || !sample.acceleration.allFinite() ||
      !sample.angular_velocity.allFinite() ||
      sample.acceleration.norm() < .01 || sample.angular_velocity.norm() > 35) {
    ++status_.rejected_samples;
    return;
  }
  if (!samples_.empty() && sample.camera_ns == samples_.back().camera_ns) {
    ++status_.rejected_samples;
    return;
  }
  if (sample.discontinuity ||
      (!samples_.empty() &&
       (sample.camera_ns < samples_.back().camera_ns ||
        sample.camera_ns - samples_.back().camera_ns > 100000000))) {
    ++status_.gaps;
    samples_.clear();
    calibration_pairs_.clear();
    background_.reset();
    filter_ready_ = smooth_ready_ = false;
    filter_ns_ = previous_frame_ns_ = stationary_start_ = -1;
    stationary_count_ = 0;
    stationary_gyro_.setZero();
    stationary_accel_.setZero();
    initialise_filter();
  }
  if (!samples_.empty()) {
    const double hz = 1e9 / (sample.camera_ns - samples_.back().camera_ns);
    status_.imu_hz = status_.imu_hz == 0 ? hz : .95 * status_.imu_hz + .05 * hz;
  }
  samples_.push_back(sample);
  while (samples_.size() > 12000 ||
         sample.camera_ns - samples_.front().camera_ns > 30000000000LL)
    samples_.pop_front();
  if (!stationary_ready_) {
    const double difference = (sample.acceleration - last_accel_).norm();
    if (sample.angular_velocity.norm() > .08 ||
        (stationary_count_ && difference > .08 * sample.acceleration.norm())) {
      stationary_start_ = -1;
      stationary_count_ = 0;
      stationary_gyro_.setZero();
      stationary_accel_.setZero();
    } else {
      if (stationary_start_ < 0)
        stationary_start_ = sample.camera_ns;
      ++stationary_count_;
      stationary_gyro_ += sample.angular_velocity;
      stationary_accel_ += sample.acceleration;
      if (sample.camera_ns - stationary_start_ >= 2000000000 &&
          stationary_count_ >= 50) {
        const double magnitude = (stationary_accel_ / stationary_count_).norm();
        if (config_.acceleration_scale == 0) {
          if (magnitude > .8 && magnitude < 1.2)
            config_.acceleration_scale = 9.80665;
          else if (magnitude > 7.8 && magnitude < 11.8)
            config_.acceleration_scale = 1;
          else {
            status_.state = "Calibration: unsupported acceleration units";
            return;
          }
        }
        const double g = magnitude * config_.acceleration_scale / 9.80665;
        if (g < .8 || g > 1.2) {
          status_.state =
              "Calibration: acceleration scale disagrees with gravity";
          return;
        }
        config_.gyro_bias = stationary_gyro_ / stationary_count_;
        stationary_ready_ = true;
        status_.state = "Calibration: rotate about all three camera axes in a "
                        "textured scene";
      }
    }
    last_accel_ = sample.acceleration;
  }
}
bool integrate_gyro(const std::deque<ImuSample> &samples,
                    const Eigen::Vector3d &bias, int64_t from, int64_t to,
                    Eigen::Vector3d &out) {
  out.setZero();
  if (to <= from || samples.size() < 2 || from < samples.front().camera_ns ||
      to > samples.back().camera_ns)
    return false;
  auto it = std::upper_bound(
      samples.begin(), samples.end(), from,
      [](int64_t t, const ImuSample &s) { return t < s.camera_ns; });
  --it;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  while (it + 1 != samples.end() && it->camera_ns < to) {
    const auto &a = *it, &b = *(it + 1);
    if (b.camera_ns - a.camera_ns > 100000000)
      return false;
    const int64_t lo = std::max(from, a.camera_ns),
                  hi = std::min(to, b.camera_ns);
    const double fraction = ((lo - a.camera_ns) + (hi - a.camera_ns)) * .5 /
                            (b.camera_ns - a.camera_ns);
    const Eigen::Vector3d omega = (1 - fraction) * a.angular_velocity +
                                  fraction * b.angular_velocity - bias;
    q = (q * rotation(omega * ((hi - lo) * 1e-9))).normalized();
    ++it;
  }
  out = rotation_vector(q);
  return true;
}
bool Stabilizer::integrate_raw(int64_t from, int64_t to,
                               Eigen::Vector3d &out) const {
  return integrate_gyro(samples_, config_.gyro_bias, from, to, out);
}
ImuAlignment
solve_imu_alignment(const std::deque<ImuSample> &samples,
                    const Eigen::Vector3d &bias,
                    const std::deque<RotationInterval> &intervals) {
  double best_error = std::numeric_limits<double>::infinity();
  Eigen::Matrix3d best_rotation = Eigen::Matrix3d::Identity();
  int64_t best_offset = 0;
  std::vector<std::pair<int64_t, double>> costs;
  for (int64_t offset = -250000000; offset <= 250000000; offset += 5000000) {
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero(),
                    excitation = Eigen::Matrix3d::Zero();
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> pairs;
    double energy = 0, gyro_energy = 0;
    for (const auto &p : intervals) {
      Eigen::Vector3d g;
      if (!integrate_gyro(samples, bias, p.from + offset, p.to + offset, g) ||
          g.norm() < .002)
        continue;
      pairs.emplace_back(g, p.angle);
      covariance += p.angle * g.transpose();
      excitation += g * g.transpose();
      energy += p.angle.squaredNorm();
      gyro_energy += g.squaredNorm();
    }
    if (pairs.size() < 35 || energy < .015 || gyro_energy < .015)
      continue;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(excitation);
    if (eig.eigenvalues()[0] < .04 * eig.eigenvalues()[2])
      continue;
    const double scale = std::sqrt(energy / gyro_energy);
    if (scale < .8 || scale > 1.2)
      continue;
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU |
                                                          Eigen::ComputeFullV);
    Eigen::Matrix3d sign = Eigen::Matrix3d::Identity();
    sign(2, 2) = (svd.matrixU() * svd.matrixV().transpose()).determinant();
    Eigen::Matrix3d r = svd.matrixU() * sign * svd.matrixV().transpose();
    double error = 0;
    for (const auto &p : pairs)
      error += (r * p.first - p.second).squaredNorm();
    error = std::sqrt(error / energy);
    costs.emplace_back(offset, error);
    if (error < best_error) {
      best_error = error;
      best_rotation = r;
      best_offset = offset;
    }
  }
  ImuAlignment out;
  out.relative_error = best_error;
  if (best_error > .2 || std::abs(best_offset) >= 250000000)
    return out;
  // Constant angular speed cannot identify a time offset. Require a distinct
  // minimum.
  for (const auto &cost : costs)
    if (std::abs(cost.first - best_offset) >= 20000000 &&
        cost.second <= best_error * 1.1 + .005)
      return out;
  out.valid = true;
  out.camera_from_imu = Eigen::Quaterniond(best_rotation).normalized();
  out.time_offset_ns = best_offset;
  return out;
}
bool Stabilizer::calibrate_axes(int64_t now) {
  if (calibration_pairs_.size() < 40 ||
      (last_calibration_attempt_ >= 0 &&
       now - last_calibration_attempt_ < 1000000000))
    return false;
  last_calibration_attempt_ = now;
  const auto alignment =
      solve_imu_alignment(samples_, config_.gyro_bias, calibration_pairs_);
  if (!alignment.valid) {
    status_.state = "Calibration: need varied rotations, visible static "
                    "background and valid SDK timing";
    return false;
  }
  config_.camera_from_imu = alignment.camera_from_imu;
  config_.time_offset_ns = alignment.time_offset_ns;
  config_.calibrated = true;
  status_.calibration = config_;
  initialise_filter();
  filter_ready_ = smooth_ready_ = false;
  filter_ns_ = -1;
  return true;
}
Eigen::Matrix3d Stabilizer::process(int64_t frame_ns, bool valid,
                                    const cv::Mat &image, const LensRig &rig,
                                    const Eigen::Matrix3d &user) {
  const auto start = std::chrono::steady_clock::now();
  struct Timing {
    StabilizationStatus &s;
    std::chrono::steady_clock::time_point start;
    ~Timing() {
      s.processing_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - start)
                            .count();
    }
  } timing{status_, start};
  status_.active = status_.visual_valid = false;
  if (!config_.enabled) {
    status_.state = "Off";
    return user;
  }
  if (!valid) {
    status_.state = "No frame/IMU time association; compensation held";
    return held_ * user;
  }
  if (status_.imu_hz > 10000) {
    status_.state =
        "Implausible IMU rate; verify source.sdk_timestamp_scale_ns";
    return held_ * user;
  }
  const auto visual = (config_.visual_correction || !config_.calibrated)
                          ? background_.update(image, rig)
                          : VisualRotation{};
  status_.visual_inliers = visual.inliers;
  status_.visual_error_deg = visual.error_deg;
  if (previous_frame_ns_ >= 0 && frame_ns <= previous_frame_ns_) {
    background_.reset();
    previous_frame_ns_ = -1;
    smooth_ready_ = false;
    status_.state = "Frame clock discontinuity; compensation held";
    return held_ * user;
  }
  const double frame_dt =
      previous_frame_ns_ < 0 ? 0 : (frame_ns - previous_frame_ns_) * 1e-9;
  if (!config_.calibrated) {
    if (stationary_ready_ && visual.valid && previous_frame_ns_ >= 0 &&
        frame_dt < .15) {
      auto angle = rotation_vector(visual.previous_from_current);
      if (angle.norm() > .003 && angle.norm() < .15)
        calibration_pairs_.push_back({previous_frame_ns_, frame_ns, angle});
      while (calibration_pairs_.size() > 180)
        calibration_pairs_.pop_front();
      if (!samples_.empty())
        while (!calibration_pairs_.empty() &&
               calibration_pairs_.front().from <
                   samples_.front().camera_ns + 250000000)
          calibration_pairs_.pop_front();
      calibrate_axes(frame_ns);
    }
    previous_frame_ns_ = frame_ns;
    if (!config_.calibrated)
      return held_ * user;
  }
  status_.calibration = config_;
  if (frame_ns < 0 || (config_.time_offset_ns > 0 &&
                       frame_ns > INT64_MAX - config_.time_offset_ns)) {
    status_.state = "Invalid camera time; compensation held";
    return held_ * user;
  }
  const int64_t target = frame_ns + config_.time_offset_ns;
  if (samples_.empty() || target < samples_.front().camera_ns) {
    status_.state = "No synchronized IMU coverage; compensation held";
    previous_frame_ns_ = frame_ns;
    return held_ * user;
  }
  if (filter_ns_ >= 0 && filter_ns_ < samples_.front().camera_ns - 100000000) {
    filter_ready_ = smooth_ready_ = false;
    filter_ns_ = -1;
    initialise_filter();
    ++status_.gaps;
  }
  for (const auto &sample : samples_) {
    if (sample.camera_ns > target)
      break;
    if (sample.camera_ns <= filter_ns_)
      continue;
    const Eigen::Vector3d accel = config_.camera_from_imu *
                                  sample.acceleration *
                                  (config_.acceleration_scale / 9.80665);
    const Eigen::Vector3d gyro =
        config_.camera_from_imu * (sample.angular_velocity - config_.gyro_bias);
    if (!filter_ready_) {
      if (accel.norm() < .8 || accel.norm() > 1.2)
        continue;
      const auto initial = Eigen::Quaterniond::FromTwoVectors(
          accel.normalized(), Eigen::Vector3d::UnitZ());
      FusionAhrsSetQuaternion(&ahrs_, quaternion(initial));
      FusionAhrsSkipStartup(&ahrs_);
      filter_ready_ = true;
      filter_ns_ = sample.camera_ns;
      last_gyro_camera_ = gyro;
      continue;
    }
    const double dt = (sample.camera_ns - filter_ns_) * 1e-9;
    if (dt > .1) {
      filter_ready_ = false;
      smooth_ready_ = false;
      ++status_.gaps;
      continue;
    }
    FusionAhrsSetSamplePeriod(&ahrs_, static_cast<float>(dt));
    // Linear acceleration is not gravity; gate magnitude as well as Fusion's
    // angle rejection.
    const Eigen::Vector3d reliable_accel =
        (accel.norm() >= .85 && accel.norm() <= 1.15) ? accel
                                                      : Eigen::Vector3d::Zero();
    FusionAhrsUpdate(&ahrs_, vector(gyro * (180 / kPi)), vector(reliable_accel),
                     FusionVector{});
    filter_ns_ = sample.camera_ns;
    last_gyro_camera_ = gyro;
  }
  status_.age_ms = filter_ns_ < 0 ? 0 : (target - filter_ns_) * 1e-6;
  if (!filter_ready_ || status_.age_ms < 0 || status_.age_ms > 50) {
    status_.state = "IMU stale or unavailable; compensation held";
    previous_frame_ns_ = frame_ns;
    smooth_ready_ = false;
    return held_ * user;
  }
  Eigen::Quaterniond attitude =
      (quaternion(FusionAhrsGetQuaternion(&ahrs_)) *
       rotation(last_gyro_camera_ * (status_.age_ms * .001)))
          .normalized();
  if (visual.valid && frame_dt > 0 && frame_dt < .15 && smooth_ready_) {
    const Eigen::Quaterniond expected =
        (previous_orientation_ * visual.previous_from_current).normalized();
    const double innovation = attitude.angularDistance(expected);
    // Do not follow a moving scene when the inertial sensor reports no turn.
    const double inertial_turn =
        attitude.angularDistance(previous_orientation_);
    const double innovation_limit =
        std::min(1.5 * kPi / 180, .2 * kPi / 180 + .15 * inertial_turn);
    if (innovation < innovation_limit) {
      status_.visual_valid = true;
      const auto corrected =
          attitude.slerp(1 - std::exp(-frame_dt / .5), expected).normalized();
      const auto change = (corrected * attitude.conjugate()).normalized();
      FusionAhrsSetQuaternion(
          &ahrs_,
          quaternion(change * quaternion(FusionAhrsGetQuaternion(&ahrs_))));
      // Refine bias from visual angular velocity, with a bounded, slow update.
      Eigen::Vector3d measured;
      if (integrate_raw(previous_frame_ns_ + config_.time_offset_ns, target,
                        measured)) {
        const Eigen::Vector3d residual =
            measured - config_.camera_from_imu.conjugate() *
                           rotation_vector(visual.previous_from_current);
        Eigen::Vector3d update = residual / frame_dt;
        if (update.norm() < .05)
          config_.gyro_bias += (1 - std::exp(-frame_dt / 20.)) * update;
      }
      attitude = corrected;
    }
  }
  if (!smooth_ready_) {
    // Re-enter without an image jump after any gap.
    smooth_ = (attitude * Eigen::Quaterniond(held_)).normalized();
    smooth_ready_ = true;
  } else {
    const double alpha =
        1 - std::exp(-std::min(frame_dt, .1) / config_.smoothing_s);
    smooth_ = smooth_.slerp(alpha, attitude).normalized();
  }
  const Eigen::Matrix3d previous_compensation = held_;
  held_ = (attitude.conjugate() * smooth_).toRotationMatrix();
  if (status_.visual_valid) {
    status_.raw_rotation_deg =
        Eigen::AngleAxisd(visual.previous_from_current).angle() * 180 / kPi;
    const Eigen::Matrix3d residual =
        previous_compensation.transpose() *
        visual.previous_from_current.toRotationMatrix() * held_;
    status_.residual_rotation_deg =
        Eigen::AngleAxisd(residual).angle() * 180 / kPi;
  }
  previous_orientation_ = attitude;
  previous_frame_ns_ = frame_ns;
  status_.active = true;
  status_.state = status_.visual_valid ? "IMU + background"
                                       : "IMU only (heading may drift)";
  status_.calibration = config_;
  return held_ * user;
}
} // namespace omni
