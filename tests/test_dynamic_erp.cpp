#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <thread>

#include "app/pipeline.hpp"
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

#include "core/frame_pool.hpp"
#include "detect/dynamic_erp.hpp"
#include "project/erp_projector.hpp"

namespace {
omni::ProjectionParams parameters(int width = 640) {
  omni::ProjectionParams p;
  p.type = omni::ProjectionType::DynamicErpAruco;
  p.out_width = width;
  p.out_height = width / 2;
  return p;
}
omni::MarkerDetection observation(int id, float x, float y, float size = 20) {
  omni::MarkerDetection d;
  d.id = id;
  d.corners = {{{x - size, y - size},
                {x + size, y - size},
                {x + size, y + size},
                {x - size, y + size}}};
  return d; // Deliberately no valid PnP.
}

// Render an independent planar pattern into each physical fisheye. This does
// not use ERP maps and does not blend lenses, so it can expose mapping
// mistakes.
void draw_marker(omni::Frame &frame, const omni::LensRig &rig, double yaw,
                 double pitch) {
  cv::Mat image(frame.height, frame.width, CV_8UC3, frame.data, frame.stride);
  image.setTo(cv::Scalar::all(235));
  cv::Mat pattern;
  cv::aruco::drawMarker(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250), 5, 256,
      pattern);
  const Eigen::Matrix3d physical = omni::view_rotation(yaw, pitch, 0);
  for (int y = 0; y < frame.height; ++y)
    for (int x = 0; x < frame.width; ++x) {
      const bool front = x < rig.half_width;
      const auto &p = front ? rig.front : rig.rear;
      const double dx = (x % rig.half_width - p.cx) / p.fx;
      const double dy = (y - p.cy) / p.fy;
      const double theta = std::hypot(dx, dy);
      if (theta > p.theta_max) {
        image.at<cv::Vec3b>(y, x) = {0, 0, 0};
        continue;
      }
      Eigen::Vector3d ray(theta < 1e-12 ? 0 : std::sin(theta) * dx / theta,
                          theta < 1e-12 ? 0 : std::sin(theta) * dy / theta,
                          std::cos(theta));
      if (!front)
        ray = omni::rear_to_front(rig.rear_rotation_deg) * ray;
      ray = physical.transpose() * ray;
      if (ray.z() <= 0)
        continue;
      const int u =
          static_cast<int>(std::floor((ray.x() / ray.z() / .6 + .5) * 256));
      const int v =
          static_cast<int>(std::floor((ray.y() / ray.z() / .6 + .5) * 256));
      if (u >= 0 && u < 256 && v >= 0 && v < 256) {
        const auto value = pattern.at<uint8_t>(v, u);
        image.at<cv::Vec3b>(y, x) = {value, value, value};
      }
    }
}
} // namespace

TEST(DynamicErp, LargestAcquisitionLocksIdAndLossPreservesRotation) {
  const auto p = parameters();
  insta360_geometry::EquirectangularCamera camera(640, 320);
  omni::DynamicErpTracker tracker;
  tracker.reset(p, {});
  tracker.observe({observation(8, 300, 100, 10), observation(5, 350, 120, 20)},
                  camera);
  EXPECT_EQ(tracker.target_id(), 5);
  EXPECT_EQ(tracker.state(), "Tracking");
  const auto before = tracker.projection(p);
  tracker.observe({observation(8, 300, 100, 40)}, camera);
  EXPECT_EQ(tracker.target_id(), 5);
  EXPECT_EQ(tracker.state(), "Lost");
  EXPECT_TRUE(omni::MapBuilder::same_params(before, tracker.projection(p)));
  tracker.observe({observation(5, 310, 160)}, camera);
  EXPECT_EQ(tracker.state(), "Tracking");
  EXPECT_GT(
      (before.camera_from_view - tracker.projection(p).camera_from_view).norm(),
      .01);
  tracker.reset(p, {});
  tracker.observe({observation(8, 300, 100), observation(3, 350, 120)}, camera);
  EXPECT_EQ(tracker.target_id(), 3);
  EXPECT_GT(tracker.projection(p).protection.radius_rad, 2 * omni::kPi / 180);
}

TEST(DynamicErp, RequestedIdIgnoresOthersAndResetRestoresSeed) {
  auto p = parameters();
  p.yaw_deg = 20;
  p.pitch_deg = -10;
  p.roll_deg = 30;
  omni::DynamicErpTracker tracker;
  tracker.reset(p, {7, .15});
  insta360_geometry::EquirectangularCamera camera(640, 320, 180,
                                                  omni::projection_rotation(p));
  tracker.observe({observation(5, 300, 160)}, camera);
  EXPECT_EQ(tracker.state(), "Searching");
  tracker.observe({observation(7, 350, 120)}, camera);
  EXPECT_EQ(tracker.state(), "Tracking");
  tracker.reset(p, {9, .15});
  EXPECT_EQ(tracker.target_id(), 9);
  EXPECT_EQ(tracker.state(), "Searching");
  EXPECT_NEAR(
      (tracker.projection(p).camera_from_view - omni::projection_rotation(p))
          .norm(),
      0, 1e-12);
  EXPECT_EQ(tracker.projection(p).protection.radius_rad, 0);
}

TEST(DynamicErp, CornerMeanCentersNextFrameIncludingPolesAndCut) {
  auto p = parameters();
  omni::DynamicErpTracker tracker;
  tracker.reset(p, {});
  for (const auto &angle : std::vector<std::pair<double, double>>{{0, 20},
                                                                  {178, 0},
                                                                  {-178, 0},
                                                                  {0, 89.8},
                                                                  {45, -89.8},
                                                                  {0, 0},
                                                                  {180, 0}}) {
    const auto current = tracker.projection(p);
    // Construct visible corners in a view independently centered on the target,
    // then map them back to camera directions for exact pole/half-turn tests.
    const auto target_rotation =
        omni::view_rotation(angle.first, angle.second, 0);
    insta360_geometry::EquirectangularCamera camera(640, 320, 180,
                                                    target_rotation);
    auto d = observation(5, 320, 160, 2);
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    double radius = 0;
    for (auto q : d.corners)
      sum += *camera.pixelToRay(q);
    const auto direction = sum.normalized().eval();
    for (auto q : d.corners)
      radius = std::max(
          radius,
          std::acos(std::clamp(camera.pixelToRay(q)->dot(direction), -1., 1.)));
    tracker.observe({d}, camera);
    const auto next = tracker.projection(p);
    insta360_geometry::EquirectangularCamera result(640, 320, 180,
                                                    next.camera_from_view);
    const auto center = result.rayToPixel(direction);
    ASSERT_TRUE(center);
    EXPECT_NEAR(center->x, 320, 1e-8);
    EXPECT_NEAR(center->y, 160, 1e-8);
    EXPECT_NEAR(next.camera_from_view.determinant(), 1, 1e-12);
    EXPECT_NEAR((next.camera_from_view.transpose() * next.camera_from_view -
                 Eigen::Matrix3d::Identity())
                    .norm(),
                0, 1e-12);
    EXPECT_NEAR(next.protection.radius_rad, radius * 1.25 + 2 * omni::kPi / 180,
                1e-12);
    const auto delta =
        next.camera_from_view * current.camera_from_view.transpose();
    EXPECT_NEAR(Eigen::AngleAxisd(delta).angle(),
                std::acos(std::clamp(
                    current.camera_from_view.col(2).dot(direction), -1., 1.)),
                1e-7);
  }
}

TEST(DynamicErp, SingleLensProtectsWholeCapAndRetainsPreference) {
  omni::LensRig rig;
  rig.front = {250, 250, 480, 480};
  rig.front.theta_max = 110 * omni::kPi / 180;
  rig.rear = rig.front;
  auto p = parameters(360);
  p.rotation_override = true;
  p.camera_from_view = omni::view_rotation(90, 0, 0);
  p.protection.direction = p.camera_from_view.col(2);
  p.protection.radius_rad = 8 * omni::kPi / 180;
  auto front = omni::MapBuilder::build(p, rig);
  ASSERT_EQ(front.protected_lens, 0);
  p.protection.preferred_lens = 1;
  auto rear = omni::MapBuilder::build(p, rig);
  ASSERT_EQ(rear.protected_lens, 1);
  // On opposite sides of the cap the two-degree transition joins the normal
  // front/rear blend. At one degree into that band its smoothstep is 0.5.
  EXPECT_NEAR(front.weight.at<float>(90, 189), .5, 1e-5);
  EXPECT_FLOAT_EQ(front.weight.at<float>(90, 191), 0);
  EXPECT_NEAR(rear.weight.at<float>(90, 171), .5, 1e-5);
  EXPECT_FLOAT_EQ(rear.weight.at<float>(90, 169), 1);
  for (int y = 0; y < p.out_height; ++y)
    for (int x = 0; x < p.out_width; ++x) {
      const auto ray =
          p.camera_from_view * omni::erp_ray(x, y, p.out_width, p.out_height);
      if (ray.dot(p.protection.direction) >=
          std::cos(p.protection.radius_rad)) {
        EXPECT_FLOAT_EQ(front.weight.at<float>(y, x), 1);
        EXPECT_FLOAT_EQ(rear.weight.at<float>(y, x), 0);
        EXPECT_GE(rear.rear_x.at<float>(y, x), 1);
        EXPECT_LE(rear.rear_x.at<float>(y, x), rig.half_width - 2);
        EXPECT_GE(rear.rear_y.at<float>(y, x), 1);
        EXPECT_LE(rear.rear_y.at<float>(y, x), rig.half_height - 2);
      }
    }
  // Once the rear cap leaves its field of view, switch to the front.
  p.camera_from_view = omni::view_rotation(65, 0, 0);
  p.protection.direction = p.camera_from_view.col(2);
  EXPECT_EQ(omni::MapBuilder::build(p, rig).protected_lens, 0);
  rig.front.theta_max = rig.rear.theta_max = omni::kPi / 2;
  p.protection.direction = Eigen::Vector3d::UnitX();
  auto unavailable = omni::MapBuilder::build(p, rig);
  EXPECT_EQ(unavailable.protected_lens, -1);
  auto normal_params = p;
  normal_params.protection = {};
  auto normal = omni::MapBuilder::build(normal_params, rig);
  EXPECT_EQ(cv::norm(unavailable.weight, normal.weight, cv::NORM_INF), 0);
}

TEST(DynamicErp, ProtectionRejectsImageEdgeAndChecksOutsideCroppedErp) {
  omni::LensRig rig;
  rig.front = {250, 250, 5, 480};
  rig.front.theta_max = 110 * omni::kPi / 180;
  rig.rear = rig.front;
  auto p = parameters(120);
  p.fov_deg = 5;
  p.protection.radius_rad = 10 * omni::kPi / 180;
  p.protection.direction = Eigen::Vector3d::UnitZ();
  EXPECT_EQ(omni::MapBuilder::build(p, rig).protected_lens, -1);
  rig.front.cx = 480;
  EXPECT_EQ(omni::MapBuilder::build(p, rig).protected_lens, 0);
  auto changed = p;
  changed.protection.radius_rad += .01;
  EXPECT_FALSE(omni::MapBuilder::same_params(p, changed));
}

TEST(DynamicErp, ProtectionUsesPolynomialModelAndRearExtrinsics) {
  omni::LensRig rig;
  rig.model = "polynomial";
  rig.front = {240, 245, 480, 480};
  rig.front.k[0] = .02;
  rig.front.theta_max = 110 * omni::kPi / 180;
  rig.rear = rig.front;
  rig.rear_rotation_deg[2] = 8;
  auto p = parameters(360);
  p.rotation_override = true;
  p.camera_from_view = omni::view_rotation(100, 0, 0);
  p.protection.direction = p.camera_from_view.col(2);
  p.protection.radius_rad = 3 * omni::kPi / 180;
  auto maps = omni::MapBuilder::build(p, rig);
  EXPECT_EQ(maps.protected_lens, 1);
  EXPECT_FLOAT_EQ(maps.weight.at<float>(90, 180), 0);
  // A narrower rear field makes that same rotated lens unsuitable.
  rig.rear.theta_max = 80 * omni::kPi / 180;
  EXPECT_EQ(omni::MapBuilder::build(p, rig).protected_lens, 0);
}

TEST(DynamicErp, MovingSyntheticMarkerUsesPreviousObservationAtFullResolution) {
  cv::setNumThreads(1);
  omni::LensRig rig;
  rig.half_width = rig.half_height = 320;
  rig.front = {320 / omni::kPi, 320 / omni::kPi, 160, 160};
  rig.rear = rig.front;
  omni::FramePool inputs(1, 640, 320, omni::PixelFormat::BGR24);
  omni::FramePool outputs(1, 1920, 960, omni::PixelFormat::BGR24);
  auto p = parameters(1920);
  p.pitch_deg = 20;
  omni::ErpProjector projector;
  projector.set_rig(rig);
  omni::DynamicErpTracker tracker;
  tracker.reset(p, {});
  Eigen::Vector3d previous = Eigen::Vector3d::UnitZ();
  std::vector<double> process_ms;
  for (int i = 0; i < 8; ++i) {
    draw_marker(inputs.at(0), rig, i * 4, 20);
    const auto start = std::chrono::steady_clock::now();
    const auto selected = tracker.projection(p);
    if (i > 0) {
      EXPECT_NEAR((selected.camera_from_view.col(2) - previous).norm(), 0,
                  1e-12);
    }
    projector.project(inputs.at(0), outputs.at(0), selected);
    const auto &out = outputs.at(0);
    insta360_geometry::EquirectangularCamera camera(out.width, out.height, 180,
                                                    selected.camera_from_view);
    int64_t detect_ns = 0;
    auto found = omni::detect_markers(
        cv::Mat(out.height, out.width, CV_8UC3, out.data, out.stride), camera,
        cv::aruco::DICT_6X6_250, .6, detect_ns);
    if (found.empty())
      cv::imwrite(
          "/tmp/omni_dynamic_erp_failed.png",
          cv::Mat(out.height, out.width, CV_8UC3, out.data, out.stride));
    ASSERT_EQ(found.size(), 1u) << "frame " << i;
    EXPECT_EQ(found.front().id, 5);
    ASSERT_TRUE(found.front().pose_valid) << found.front().reason;
    EXPECT_NEAR(found.front().distance_m, 1., .05);
    previous.setZero();
    for (auto q : found.front().corners)
      previous += *camera.pixelToRay(q);
    previous.normalize();
    tracker.set_selected_lens(projector.protected_lens());
    tracker.observe(found, camera);
    process_ms.push_back(std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - start)
                             .count());
  }
  std::sort(process_ms.begin(), process_ms.end());
  const double p50 = process_ms[(process_ms.size() - 1) / 2];
  const double p95 = process_ms.back();
  std::cout << "1920x960 synthetic moving ArUco / OpenCV 1 thread: process p50 "
            << p50 << " ms, p95 " << p95 << " ms\n";
  RecordProperty("process_p50_ms", std::to_string(p50));
  RecordProperty("process_p95_ms", std::to_string(p95));
}

namespace {
omni::AppConfig pipeline_config() {
  static const auto directory =
      std::filesystem::path("/tmp") /
      ("omni_dynamic_erp_" +
       std::to_string(
           std::chrono::steady_clock::now().time_since_epoch().count()));
  static bool generated = false;
  omni::AppConfig c;
  c.rotate_halves = false;
  c.prefer_hw = false;
  c.projection = parameters();
  c.projection.pitch_deg = 20;
  c.dynamic_erp.side_m = .6;
  c.rig.half_width = c.rig.half_height = c.crop_size = 320;
  c.rig.front = {320 / omni::kPi, 320 / omni::kPi, 160, 160};
  c.rig.rear = c.rig.front;
  c.rig.calibrated = true;
  c.source.file = (directory / "clip.mp4").string();
  if (!generated) {
    std::filesystem::create_directories(directory);
    omni::FramePool input(1, 640, 320, omni::PixelFormat::BGR24);
    for (int i = 0; i < 6; ++i) {
      draw_marker(input.at(0), c.rig, i * 4, 20);
      const auto &f = input.at(0);
      if (!cv::imwrite((directory / (std::to_string(i) + ".png")).string(),
                       cv::Mat(f.height, f.width, CV_8UC3, f.data, f.stride)))
        throw std::runtime_error("cannot write synthetic frame");
    }
    const auto command = "ffmpeg -y -loglevel error -framerate 10 -i " +
                         (directory / "%d.png").string() +
                         " -frames:v 6 -c:v libx264 -crf 10 -pix_fmt yuv420p " +
                         c.source.file;
    if (std::system(command.c_str()) != 0)
      throw std::runtime_error("synthetic ffmpeg failed");
    generated = true;
  }
  return c;
}
omni::FrameLease next_frame(omni::Pipeline &p) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    if (auto frame = p.latest())
      return frame;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return {};
}
Eigen::Vector3d observed_direction(const omni::Frame &f) {
  insta360_geometry::EquirectangularCamera camera(f.width, f.height, f.view_fov,
                                                  f.camera_from_view);
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (auto q : f.dynamic_erp->detections.front().corners)
    sum += *camera.pixelToRay(q);
  return sum.normalized();
}
} // namespace

TEST(DynamicErp, PipelineDetectsWithoutUiAndPausedReprojectionDoesNotAdvance) {
  auto c = pipeline_config();
  omni::Pipeline p;
  std::string error;
  ASSERT_TRUE(p.start(c, error)) << error;
  auto first = next_frame(p);
  ASSERT_TRUE(first);
  p.set_paused(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  if (auto pending = p.latest())
    first = std::move(pending);
  ASSERT_TRUE(first.frame().dynamic_erp);
  ASSERT_EQ(first.frame().dynamic_erp->detections.size(), 1u);
  const auto &detection = first.frame().dynamic_erp->detections.front();
  ASSERT_TRUE(detection.pose_valid) << detection.reason;
  EXPECT_NEAR(detection.distance_m, 1., .05);
  EXPECT_EQ(first.frame().dynamic_erp->target_id, 5);
  EXPECT_EQ(first.frame().dynamic_erp->state, "Tracking");
  EXPECT_FALSE(first.frame().stabilized);
  const Eigen::Vector3d previous = observed_direction(first.frame());
  const auto rotation = first.frame().camera_from_view;
  const auto index = first.frame().source_index;
  c.dynamic_erp.side_m = .7;
  p.set_dynamic_erp_options(c.dynamic_erp);
  auto preview = next_frame(p);
  ASSERT_TRUE(preview);
  EXPECT_TRUE(preview.frame().reprojected);
  EXPECT_EQ(preview.frame().source_index, index);
  EXPECT_NEAR((preview.frame().camera_from_view - rotation).norm(), 0, 1e-12);
  EXPECT_EQ(preview.frame().dynamic_erp->state, "Tracking");
  p.step();
  auto advanced = next_frame(p);
  ASSERT_TRUE(advanced);
  ASSERT_EQ(advanced.frame().cycle, first.frame().cycle);
  EXPECT_NEAR((advanced.frame().camera_from_view.col(2) - previous).norm(), 0,
              1e-12);
  EXPECT_GT(p.stats().detect_p50_ns, 0);
  EXPECT_GT(p.stats().tracking_p50_ns, 0);
  EXPECT_GT(p.stats().project_p50_ns, p.stats().detect_p50_ns);
  // Reset on the same paused image restores the seed without consuming its
  // observation again. The following new frame starts acquisition from seed.
  p.reset_dynamic_erp_target();
  first.reset();
  preview.reset();
  auto reset = next_frame(p);
  ASSERT_TRUE(reset);
  EXPECT_EQ(reset.frame().dynamic_erp->state, "Searching");
  EXPECT_EQ(reset.frame().dynamic_erp->target_id, -1);
  EXPECT_NEAR(
      (reset.frame().camera_from_view - omni::projection_rotation(c.projection))
          .norm(),
      0, 1e-12);
  EXPECT_FALSE(reset.frame().dynamic_erp->protection_requested);
  // ID changes are also reset events and never adopt a different visible ID.
  c.dynamic_erp.target_id = 8;
  p.set_dynamic_erp_options(c.dynamic_erp);
  advanced.reset();
  auto changed = next_frame(p);
  ASSERT_TRUE(changed);
  EXPECT_EQ(changed.frame().dynamic_erp->target_id, 8);
  EXPECT_EQ(changed.frame().dynamic_erp->state, "Searching");
  // Leaving automatic mode clears per-frame analysis; re-entry resets it.
  auto params = p.projection();
  params.type = omni::ProjectionType::Erp;
  p.set_projection(params);
  reset.reset();
  auto manual = next_frame(p);
  ASSERT_TRUE(manual);
  EXPECT_FALSE(manual.frame().dynamic_erp);
  params.type = omni::ProjectionType::DynamicErpAruco;
  p.set_projection(params);
  changed.reset();
  auto entered = next_frame(p);
  ASSERT_TRUE(entered);
  EXPECT_EQ(entered.frame().dynamic_erp->state, "Searching");
  EXPECT_EQ(entered.frame().dynamic_erp->target_id, 8);
  p.stop();
  const auto session = entered.frame().session;
  c.dynamic_erp.target_id = -1;
  ASSERT_TRUE(p.start(c, error)) << error;
  auto restarted = next_frame(p);
  ASSERT_TRUE(restarted);
  EXPECT_NE(restarted.frame().session, session);
  EXPECT_EQ(restarted.frame().dynamic_erp->target_id, 5);
  p.stop();
}

TEST(DynamicErp, PipelineLoopAndRigChangesResetTargetOrientation) {
  auto c = pipeline_config();
  omni::Pipeline p;
  std::string error;
  ASSERT_TRUE(p.start(c, error)) << error;
  bool loop_start = false;
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline) {
    auto f = next_frame(p);
    ASSERT_TRUE(f);
    if (f.frame().cycle > 0 && f.frame().source_index == 0) {
      EXPECT_FALSE(f.frame().dynamic_erp->protection_requested);
      EXPECT_NEAR(
          (f.frame().camera_from_view - omni::projection_rotation(c.projection))
              .norm(),
          0, 1e-12);
      loop_start = true;
      break;
    }
  }
  ASSERT_TRUE(loop_start);
  p.set_paused(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  p.latest();
  const double r[3] = {0, .5, 0}, t[3] = {0, 0, 0};
  p.set_extrinsics(r, t);
  auto changed = next_frame(p);
  ASSERT_TRUE(changed);
  EXPECT_FALSE(changed.frame().dynamic_erp->protection_requested);
  EXPECT_EQ(changed.frame().dynamic_erp->state, "Searching");
  EXPECT_NEAR((changed.frame().camera_from_view -
               omni::projection_rotation(c.projection))
                  .norm(),
              0, 1e-12);
  p.stop();
}
