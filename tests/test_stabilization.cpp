#include "detect/aruco.hpp"
#include "geometry/coordinates.hpp"
#include "stabilization/stabilizer.hpp"
#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>
#include <random>
namespace {
omni::StabilizationConfig calibrated() {
  omni::StabilizationConfig c;
  c.enabled = c.calibrated = true;
  c.acceleration_scale = 1;
  c.visual_correction = false;
  return c;
}
Eigen::Quaterniond actual(double t) {
  return Eigen::Quaterniond(
      Eigen::AngleAxisd(.15 * t + .06 * std::sin(2 * omni::kPi * 3 * t),
                        Eigen::Vector3d::UnitZ()));
}
omni::ImuSample measurement(double t) {
  omni::ImuSample s;
  s.camera_ns = std::llround(t * 1e9);
  s.acceleration = actual(t).conjugate() * Eigen::Vector3d(0, 0, 9.80665);
  s.angular_velocity = {
      0, 0, .15 + .06 * 2 * omni::kPi * 3 * std::cos(2 * omni::kPi * 3 * t)};
  return s;
}
} // namespace
TEST(Stabilization, SuppressesShakeWhileFollowingSlowTurn) {
  omni::Stabilizer stabilizer(calibrated());
  omni::LensRig rig;
  double error = 0, shake = 0;
  int count = 0;
  for (int i = 0; i <= 2400; ++i) {
    double t = i / 200.;
    stabilizer.ingest(measurement(t));
    if (i % 5)
      continue;
    auto correction = stabilizer.process(std::llround(t * 1e9), true, {}, rig,
                                         Eigen::Matrix3d::Identity());
    ASSERT_TRUE(correction.allFinite());
    ASSERT_TRUE(stabilizer.status().active);
    if (t > 3) {
      Eigen::Quaterniond virtual_world(actual(t).toRotationMatrix() *
                                       correction);
      // A causal 0.5-second smoother lags a constant-rate turn by 0.075
      // radians.
      Eigen::Quaterniond ideal(
          Eigen::AngleAxisd(.15 * (t - .5), Eigen::Vector3d::UnitZ()));
      error += std::pow(virtual_world.angularDistance(ideal), 2);
      shake += std::pow(.06 * std::sin(2 * omni::kPi * 3 * t), 2);
      ++count;
    }
  }
  ASSERT_GT(count, 100);
  EXPECT_LT(std::sqrt(error / count), .5 * std::sqrt(shake / count));
}
TEST(Stabilization, HoldsCompensationDuringMissingTimeAndRecoversWithoutJump) {
  omni::Stabilizer s(calibrated());
  Eigen::Matrix3d last = Eigen::Matrix3d::Identity();
  for (int i = 0; i <= 200; ++i) {
    s.ingest(measurement(i / 200.));
    if (i % 5 == 0)
      last =
          s.process(i * 5000000LL, true, {}, {}, Eigen::Matrix3d::Identity());
  }
  auto held = s.process(1500000000, false, {}, {}, Eigen::Matrix3d::Identity());
  EXPECT_FALSE(s.status().active);
  EXPECT_NEAR((last - held).norm(), 0, 1e-12);
  held = s.process(1600000000, true, {}, {}, Eigen::Matrix3d::Identity());
  EXPECT_FALSE(s.status().active);
  EXPECT_NEAR((last - held).norm(), 0, 1e-12);
  s.ingest(measurement(2));
  auto recovered =
      s.process(2000000000, true, {}, {}, Eigen::Matrix3d::Identity());
  EXPECT_TRUE(s.status().active);
  EXPECT_NEAR((last - recovered).norm(), 0, 1e-10);
  EXPECT_GT(s.status().gaps, 0u);
}
TEST(Stabilization, IgnoresInvalidAndDuplicateMeasurements) {
  omni::Stabilizer s(calibrated());
  auto m = measurement(0);
  s.ingest(m);
  s.ingest(m);
  m.camera_ns += 5000000;
  m.angular_velocity.x() = std::numeric_limits<double>::quiet_NaN();
  s.ingest(m);
  EXPECT_EQ(s.status().rejected_samples, 2u);
}
TEST(Stabilization, NontrivialImuAxesGiveSamePhysicalCompensation) {
  auto c = calibrated();
  c.camera_from_imu = Eigen::Quaterniond(omni::view_rotation(74, -31, 26));
  omni::Stabilizer a(calibrated()), b(c);
  for (int i = 0; i <= 600; ++i) {
    auto sample = measurement(i / 200.);
    a.ingest(sample);
    sample.angular_velocity =
        c.camera_from_imu.conjugate() * sample.angular_velocity;
    sample.acceleration = c.camera_from_imu.conjugate() * sample.acceleration;
    b.ingest(sample);
    if (i % 5 == 0) {
      auto x =
          a.process(i * 5000000LL, true, {}, {}, Eigen::Matrix3d::Identity());
      auto y =
          b.process(i * 5000000LL, true, {}, {}, Eigen::Matrix3d::Identity());
      EXPECT_NEAR((x - y).norm(), 0, 1e-5);
    }
  }
}
TEST(Stabilization, BackgroundFitRejectsIndependentlyMovingForeground) {
  std::mt19937 rng(123);
  std::normal_distribution<double> random(0, 1);
  std::vector<Eigen::Vector3d> a, b;
  auto expected = omni::view_rotation(2, -1, .5);
  auto object = omni::view_rotation(-7, 2, -3);
  for (int i = 0; i < 120; ++i) {
    Eigen::Vector3d ray(random(rng), random(rng), random(rng));
    ray.normalize();
    a.push_back(ray);
    b.push_back((i < 85 ? expected : object) * ray);
  }
  auto result = omni::robust_bearing_rotation(a, b);
  ASSERT_TRUE(result.valid);
  EXPECT_GE(result.inliers, 85u);
  EXPECT_NEAR(
      (result.previous_from_current.toRotationMatrix() - expected).norm(), 0,
      1e-10);
  // No coherent majority: decline the correction.
  for (int i = 0; i < 120; ++i) {
    Eigen::Vector3d ray(random(rng), random(rng), random(rng));
    b[i] = ray.normalized();
  }
  EXPECT_FALSE(omni::robust_bearing_rotation(a, b).valid);
}
TEST(Stabilization, ArucoDistanceAndCameraBearingSurviveArbitraryViewRotation) {
  const auto location = omni::view_rotation(30, 10, 5);
  const Eigen::Vector3d center = location * Eigen::Vector3d(0, 0, 2);
  const std::array<Eigen::Vector3d, 4> vertices = {
      Eigen::Vector3d(-.15, -.15, 0), Eigen::Vector3d(.15, -.15, 0),
      Eigen::Vector3d(.15, .15, 0), Eigen::Vector3d(-.15, .15, 0)};
  for (const auto &r :
       {Eigen::Matrix3d::Identity().eval(), omni::view_rotation(78, -27, 33)}) {
    insta360_geometry::EquirectangularCamera camera(3840, 1920, 180, r);
    std::array<cv::Point2f, 4> corners;
    for (int i = 0; i < 4; ++i) {
      auto p = camera.rayToPixel(center + location * vertices[i]);
      ASSERT_TRUE(p);
      corners[i] = *p;
    }
    auto detection = omni::estimate_marker(5, corners, camera, .3);
    ASSERT_TRUE(detection.pose_valid) << detection.reason;
    EXPECT_NEAR(detection.distance_m, 2, .001);
    EXPECT_NEAR(detection.direction.dot(center.normalized()), 1, 1e-6);
  }
}

TEST(Stabilization, RecoversAxesAndTimeOffsetFromVariedRotations) {
  const Eigen::Quaterniond camera_from_imu(omni::view_rotation(-42, 28, 83));
  const Eigen::Vector3d bias(.003, -.006, .002);
  constexpr double delay = .035;
  auto primitive = [](double t) {
    return -std::cos(t * 4.1) / 4.1 - .4 * std::cos(t * 8.3) / 8.3;
  };
  std::deque<omni::ImuSample> samples;
  for (int i = 0; i <= 4200; ++i) {
    const double ti = i / 500., tv = ti - delay;
    const int axis = std::clamp(static_cast<int>(tv / 2.7), 0, 2);
    Eigen::Vector3d omega = Eigen::Vector3d::Zero();
    omega[axis] = std::sin(tv * 4.1) + .4 * std::sin(tv * 8.3);
    omni::ImuSample s;
    s.camera_ns = std::llround(ti * 1e9);
    s.angular_velocity = camera_from_imu.conjugate() * omega + bias;
    samples.push_back(s);
  }
  std::deque<omni::RotationInterval> intervals;
  for (int axis = 0; axis < 3; ++axis)
    for (int i = 0; i < 45; ++i) {
      const double from = axis * 2.7 + .2 + i * .05, to = from + .05;
      Eigen::Vector3d angle = Eigen::Vector3d::Zero();
      angle[axis] = primitive(to) - primitive(from);
      intervals.push_back(
          {std::llround(from * 1e9), std::llround(to * 1e9), angle});
    }
  auto alignment = omni::solve_imu_alignment(samples, bias, intervals);
  ASSERT_TRUE(alignment.valid) << alignment.relative_error;
  EXPECT_EQ(alignment.time_offset_ns, 35000000);
  EXPECT_LT(alignment.camera_from_imu.angularDistance(camera_from_imu), .001);
  EXPECT_LT(alignment.relative_error, .005);
  // A single rotation axis is insufficient for a three-dimensional alignment.
  while (intervals.size() > 45)
    intervals.pop_back();
  EXPECT_FALSE(omni::solve_imu_alignment(samples, bias, intervals).valid);
}

namespace {
cv::Mat render_background(const omni::LensRig &rig,
                          const Eigen::Matrix3d &world_from_camera) {
  cv::Mat image(320, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  for (int y = 0; y < image.rows; ++y)
    for (int x = 0; x < image.cols; ++x) {
      double nx = ((x % 320) - 160) / rig.front.fx,
             ny = (y - 160) / rig.front.fy;
      double radius = std::hypot(nx, ny);
      if (radius > omni::kPi / 2)
        continue;
      Eigen::Vector3d r = radius < 1e-10
                              ? Eigen::Vector3d(0, 0, 1)
                              : Eigen::Vector3d(std::sin(radius) * nx / radius,
                                                std::sin(radius) * ny / radius,
                                                std::cos(radius));
      if (x >= 320)
        r = omni::rear_to_front(rig.rear_rotation_deg) * r;
      r = world_from_camera * r;
      uint8_t v = cv::saturate_cast<uint8_t>(
          128 + 70 * std::sin(51 * r.x() + 23 * r.z()) * std::cos(37 * r.y()) +
          30 * std::sin(63 * r.z() - 13 * r.y()));
      image.at<cv::Vec3b>(y, x) = {v, v, v};
    }
  return image;
}
} // namespace

TEST(Stabilization, OpticalFlowRecoversSphericalBackgroundRotation) {
  omni::LensRig rig;
  rig.half_width = rig.half_height = 320;
  rig.front = {320 / omni::kPi, 320 / omni::kPi, 160, 160};
  rig.rear = rig.front;
  const auto r = omni::view_rotation(.6, -.4, .25);
  omni::BackgroundRotation background;
  EXPECT_FALSE(
      background
          .update(render_background(rig, Eigen::Matrix3d::Identity()), rig)
          .valid);
  auto result = background.update(render_background(rig, r), rig);
  ASSERT_TRUE(result.valid) << result.matches << " / " << result.inliers;
  EXPECT_LT(result.previous_from_current.angularDistance(Eigen::Quaterniond(r)),
            .003);
  cv::Mat blank(320, 640, CV_8UC3, cv::Scalar(120, 120, 120));
  background.update(blank, rig);
  EXPECT_FALSE(background.update(blank, rig).valid);
}

TEST(Stabilization, CombinedRotationsRemainFiniteAcrossEulerSingularity) {
  omni::Stabilizer stabilizer(calibrated());
  auto pose = [](double t) {
    return Eigen::Quaterniond(
        omni::view_rotation(170 + 15 * t, 70 + 10 * t, 25 * std::sin(t)));
  };
  Eigen::Matrix3d previous = Eigen::Matrix3d::Identity();
  for (int i = 0; i < 1000; ++i) {
    const double t = i / 200.;
    const auto q = pose(t);
    Eigen::Quaterniond delta = q.conjugate() * pose(t + .0001);
    Eigen::AngleAxisd angle(delta);
    omni::ImuSample s;
    s.camera_ns = i * 5000000LL;
    s.acceleration = q.conjugate() * Eigen::Vector3d(0, 0, 9.80665);
    s.angular_velocity = angle.axis() * (angle.angle() / .0001);
    stabilizer.ingest(s);
    if (i % 5)
      continue;
    const auto r = stabilizer.process(s.camera_ns, true, {}, {},
                                      Eigen::Matrix3d::Identity());
    ASSERT_TRUE(stabilizer.status().active);
    EXPECT_TRUE(r.allFinite());
    EXPECT_NEAR(r.determinant(), 1, 1e-10);
    EXPECT_LT(
        Eigen::Quaterniond(previous).angularDistance(Eigen::Quaterniond(r)),
        .1);
    previous = r;
  }
}

TEST(Stabilization, IncorrectTimestampScaleCannotActivateCompensation) {
  omni::Stabilizer s(calibrated());
  for (int i = 0; i < 100; ++i) {
    auto sample = measurement(0);
    sample.camera_ns = i * 2000; // Mistaking milliseconds for microseconds.
    s.ingest(sample);
  }
  const auto r = s.process(198000, true, {}, {}, Eigen::Matrix3d::Identity());
  EXPECT_FALSE(s.status().active);
  EXPECT_NE(s.status().state.find("sdk_timestamp_scale_ns"), std::string::npos);
  EXPECT_NEAR((r - Eigen::Matrix3d::Identity()).norm(), 0, 1e-12);
}

TEST(Stabilization, CoherentSceneMotionWithoutImuRotationIsRejected) {
  auto c = calibrated();
  c.visual_correction = true;
  omni::Stabilizer s(c);
  omni::LensRig rig;
  rig.half_width = rig.half_height = 320;
  rig.front = {320 / omni::kPi, 320 / omni::kPi, 160, 160};
  rig.rear = rig.front;
  for (int i = 0; i <= 8; ++i) {
    omni::ImuSample sample;
    sample.camera_ns = i * 5000000LL;
    sample.acceleration = {0, 0, 9.80665};
    s.ingest(sample);
    if (i != 0 && i != 8)
      continue;
    const auto scene = i == 0 ? Eigen::Matrix3d::Identity().eval()
                              : omni::view_rotation(.6, 0, 0);
    auto r = s.process(sample.camera_ns, true, render_background(rig, scene),
                       rig, Eigen::Matrix3d::Identity());
    ASSERT_TRUE(s.status().active);
    EXPECT_FALSE(s.status().visual_valid);
    EXPECT_NEAR((r - Eigen::Matrix3d::Identity()).norm(), 0, 1e-8);
  }
}
