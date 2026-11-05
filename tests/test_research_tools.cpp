#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <fstream>
#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <set>

#include "app/experiment.hpp"
#include "app/video_file.hpp"
#include "calibration/calibration.hpp"
#include "core/frame_pool.hpp"
#include "decode/ffmpeg_decoder.hpp"
#include "detect/aruco.hpp"
#include "geometry/coordinates.hpp"
namespace {
std::array<cv::Point2f, 4> marker(
    const insta360_geometry::EquirectangularCamera& camera,
    const Eigen::Matrix3d& rotation, double side, double distance) {
  double m = side / 2;
  std::array<Eigen::Vector3d, 4> points = {
      Eigen::Vector3d(-m, -m, distance), Eigen::Vector3d(m, -m, distance),
      Eigen::Vector3d(m, m, distance), Eigen::Vector3d(-m, m, distance)};
  std::array<cv::Point2f, 4> result;
  for (size_t i = 0; i < 4; ++i) {
    auto p = camera.rayToPixel(rotation * points[i]);
    if (!p) throw std::runtime_error("synthetic marker outside ERP");
    result[i] = *p;
  }
  return result;
}
}  // namespace
TEST(ResearchTools, DistanceAndDirectionInvariantUnderViewRotation) {
  for (double yaw : {0., 60., 178.})
    for (double pitch : {0., 70.}) {
      Eigen::Matrix3d physical = omni::view_rotation(yaw, pitch, 0);
      for (double view_yaw : {0., -40., 90.}) {
        insta360_geometry::EquirectangularCamera cam(
            1920, 960, 180, omni::view_rotation(view_yaw, -15, 12));
        auto corners = marker(cam, physical, .15, 2);
        auto d = omni::estimate_marker(5, corners, cam, .15);
        ASSERT_TRUE(d.pose_valid) << d.reason << " " << yaw << " " << pitch;
        EXPECT_NEAR(d.distance_m, 2, .005);
        EXPECT_LT((d.direction - physical * Eigen::Vector3d::UnitZ()).norm(),
                  1e-4);
      }
    }
}
TEST(ResearchTools, DegeneratePoseIsInvalid) {
  insta360_geometry::EquirectangularCamera c(1920, 960);
  std::array<cv::Point2f, 4> x;
  for (auto& p : x) p = {960, 480};
  EXPECT_FALSE(omni::estimate_marker(5, x, c, .15).pose_valid);
}
TEST(ResearchTools, CalibrationRecoversAnisotropicLensOnIndependentPoses) {
  cv::Size size(960, 960), board(9, 6);
  std::vector<cv::Point3f> points;
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 9; ++x) points.emplace_back(x * .03, y * .03, 0);
  cv::Mat K = (cv::Mat_<double>(3, 3) << 310, 0, 479, 0, 325, 483, 0, 0, 1),
          D = (cv::Mat_<double>(4, 1) << .015, -.004, .001, -.0001);
  std::vector<std::vector<cv::Point2f>> train, val;
  for (int i = 0; i < 30; ++i) {
    cv::Vec3d r(.15 * (i % 5 - 2), .17 * (i % 7 - 3), .08 * (i % 3 - 1)),
        t(.08 * (i % 4 - 2), .07 * (i % 5 - 2), .45 + .06 * (i % 6));
    std::vector<cv::Point2f> pixels;
    cv::fisheye::projectPoints(points, pixels, r, t, K, D);
    (i < 24 ? train : val).push_back(pixels);
  }
  auto result = omni::calibrate_lens(train, val, size, board, .03);
  EXPECT_NEAR(result.lens.fx, 310, .5);
  EXPECT_NEAR(result.lens.fy, 325, .5);
  EXPECT_LT(result.validation_p95, .01);
}
TEST(ResearchTools, OverlapRotationRejectsDegeneracyAndRecoversKnownPose) {
  std::vector<Eigen::Vector3d> rear, front;
  auto rotation = omni::view_rotation(178, 1, -.5);
  for (int i = 0; i < 12; ++i) {
    Eigen::Vector3d r(.02 * (i % 3 - 1), .1 * (i - 5), 1);
    rear.push_back(r.normalized());
    front.push_back(rotation * r.normalized());
  }
  std::vector<double> errors;
  auto fit = omni::fit_rotation(front, rear, errors);
  EXPECT_NEAR((fit - rotation).norm(), 0, 1e-10);
  std::fill(rear.begin(), rear.end(), Eigen::Vector3d::UnitZ());
  EXPECT_THROW(omni::fit_rotation(front, rear, errors), std::runtime_error);
}
TEST(ResearchTools, Mp4DelayedFramesAreDrainedAndOfflineLoopsRemainSeparate) {
  namespace fs = std::filesystem;
  auto base = fs::path("/tmp/omni_research_test");
  fs::remove_all(base);
  fs::create_directories(base);
  auto video = (base / "clip.mp4").string();
  ASSERT_EQ(
      std::system(
          ("ffmpeg -y -loglevel error -f lavfi -i testsrc=size=320x160:rate=30 "
           "-frames:v 12 -c:v libx264 -bf 3 -pix_fmt yuv420p " +
           video)
              .c_str()),
      0);
  omni::AppConfig c;
  c.prefer_hw = false;
  c.projection.out_width = 160;
  c.projection.out_height = 80;
  omni::SourceInfo info;
  std::string error;
  std::set<uint64_t> indices;
  ASSERT_TRUE(omni::visit_video(
      video, c,
      [&](omni::Frame& f) {
        EXPECT_TRUE(indices.insert(f.source_index).second);
        return true;
      },
      info, error))
      << error;
  EXPECT_EQ(indices.size(), 12u);
  ASSERT_TRUE(omni::save_config((base / "profile.yaml").string(), c, error));
  std::ofstream file(base / "experiment.yaml");
  file << "profile: profile.yaml\noutput_dir: output\nallow_uncalibrated: "
          "true\nloops: 2\nwarmup_frames: 2\naruco: {dictionary: DICT_6X6_250, "
          "target_id: 5, side_m: 0.15}\nclips:\n - file: clip.mp4\n   name: "
          "absent\n   distance_m: 2\n   dynamic: {yaw: 20, pitch: 30, roll: "
          "0}\n   save_frames: [0]\n";
  file.close();
  ASSERT_TRUE(omni::run_experiment((base / "experiment.yaml").string(), error))
      << error;
  auto run = YAML::LoadFile((base / "output/run.yaml").string());
  for (int i = 0; i < 2; ++i)
    for (auto branch : {"static", "dynamic"}) {
      auto n = run["results"]["0_absent"][i][branch];
      EXPECT_EQ(n["frames"].as<int>(), 12);
      EXPECT_EQ(n["p_det"].as<double>(), 0);
      EXPECT_EQ(n["max_missing_streak"].as<int>(), 12);
    }
  EXPECT_TRUE(fs::exists(base / "output/0_0_static.png"));
  EXPECT_TRUE(fs::exists(base / "output/0_0_dynamic.png"));
  EXPECT_EQ(omni::sha256_file(video).size(), 64u);
}

TEST(ResearchTools, RealDetectionAndDistanceRecoverMarkerAcrossErpCut) {
  namespace fs = std::filesystem;
  auto base = fs::path("/tmp/omni_aruco_projection_test");
  fs::remove_all(base);
  fs::create_directories(base);
  cv::Mat pattern;
  cv::aruco::drawMarker(
      cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250), 5, 256,
      pattern);
  cv::Mat raw(320, 640, CV_8UC3, cv::Scalar(235, 235, 235));
  const double focal = 320 / omni::kPi, side = .5, distance = 1;
  const Eigen::Matrix3d physical = omni::view_rotation(178, 0, 0);
  for (int y = 0; y < 320; ++y)
    for (int x = 0; x < 640; ++x) {
      bool front = x < 320;
      double dx = (x % 320 - 160) / focal, dy = (y - 160) / focal,
             t = std::hypot(dx, dy);
      if (t > omni::kPi / 2) {
        raw.at<cv::Vec3b>(y, x) = {0, 0, 0};
        continue;
      }
      Eigen::Vector3d ray(t < 1e-12 ? 0 : std::sin(t) * dx / t,
                          t < 1e-12 ? 0 : std::sin(t) * dy / t, std::cos(t));
      if (!front) ray = Eigen::Vector3d(-ray.x(), ray.y(), -ray.z());
      ray = physical.transpose() * ray;
      if (ray.z() <= 0) continue;
      double u = (ray.x() / ray.z() * distance / side + .5) * 256,
             v = (ray.y() / ray.z() * distance / side + .5) * 256;
      if (u >= 0 && u < 256 && v >= 0 && v < 256) {
        uint8_t value =
            pattern.at<uint8_t>(static_cast<int>(v), static_cast<int>(u));
        raw.at<cv::Vec3b>(y, x) = {value, value, value};
      }
    }
  ASSERT_TRUE(cv::imwrite((base / "raw.png").string(), raw));
  auto cmd = "ffmpeg -y -loglevel error -loop 1 -i " +
             (base / "raw.png").string() +
             " -frames:v 8 -r 30 -c:v libx264 -crf 10 -pix_fmt yuv420p " +
             (base / "clip.mp4").string();
  ASSERT_EQ(std::system(cmd.c_str()), 0);
  omni::AppConfig c;
  c.rotate_halves = false;
  c.prefer_hw = false;
  c.rig.half_width = c.rig.half_height = c.crop_size = 320;
  c.rig.front = {focal, focal, 160, 160};
  c.rig.rear = c.rig.front;
  c.rig.calibrated = true;
  c.projection.out_width = 640;
  c.projection.out_height = 320;
  std::string error;
  ASSERT_TRUE(omni::save_config((base / "profile.yaml").string(), c, error));
  std::ofstream manifest(base / "experiment.yaml");
  manifest
      << "profile: profile.yaml\noutput_dir: output\nwarmup_frames: 1\naruco: "
         "{dictionary: DICT_6X6_250, target_id: 5, side_m: 0.5}\nclips:\n - "
         "file: clip.mp4\n   name: cut\n   distance_m: 1\n   dynamic: {yaw: "
         "178, pitch: 0, roll: 0}\n   save_frames: [0]\n";
  manifest.close();
  ASSERT_TRUE(omni::run_experiment((base / "experiment.yaml").string(), error))
      << error;
  auto report = YAML::LoadFile((base / "output/run.yaml").string());
  auto result = report["results"]["0_cut"][0];
  EXPECT_DOUBLE_EQ(result["static"]["p_det"].as<double>(), 0);
  EXPECT_DOUBLE_EQ(result["dynamic"]["p_det"].as<double>(), 1);
  EXPECT_DOUBLE_EQ(result["dynamic"]["p_valid"].as<double>(), 1);
  EXPECT_LT(result["dynamic"]["mae_m"].as<double>(), .1);
}

TEST(ResearchTools, HevcMp4AndElementaryStreamsDrainAllFrames) {
  for (const std::string extension : {"mp4", "h265"}) {
    std::string path = "/tmp/omni_delayed_hevc." + extension;
    std::string command =
        "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=320x160:rate=30 "
        "-frames:v 7 -c:v libx265 -x265-params "
        "pools=1:frame-threads=1:log-level=error -pix_fmt yuv420p " +
        path + " 2>/tmp/omni-hevc-encoder.log";
    ASSERT_EQ(std::system(command.c_str()), 0);
    omni::AppConfig config;
    config.prefer_hw = false;
    omni::SourceInfo info;
    std::string error;
    uint64_t count = 0;
    ASSERT_TRUE(omni::visit_video(
        path, config,
        [&](omni::Frame& f) {
          EXPECT_EQ(f.source_index, count++);
          return true;
        },
        info, error))
        << error;
    EXPECT_EQ(count, 7u);
    EXPECT_TRUE(info.h265);
  }
}

TEST(ResearchTools, SdkStyleFragmentedAnnexBDrainsWithoutLosingTail) {
  const std::string path = "/tmp/omni_fragmented.h264";
  ASSERT_EQ(
      std::system(
          ("ffmpeg -y -loglevel error -f lavfi -i testsrc=size=320x160:rate=30 "
           "-frames:v 9 -c:v libx264 -bf 2 -pix_fmt yuv420p " +
           path)
              .c_str()),
      0);
  std::ifstream stream(path, std::ios::binary);
  std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(stream)), {});
  omni::FfmpegDecoder decoder;
  ASSERT_TRUE(decoder.open(false, false));
  omni::FramePool pool(1, 320, 160, omni::PixelFormat::BGR24);
  int count = 0;
  for (size_t i = 0; i < bytes.size(); i += 37) {
    omni::EncodedPacket packet;
    packet.complete = false;
    packet.data.assign(bytes.begin() + i,
                       bytes.begin() + std::min(i + 37, bytes.size()));
    packet.ingress_ns = omni::monotonic_ns();
    ASSERT_GE(
        decoder.process(&packet, pool.at(0), [&](omni::Frame&) { ++count; }),
        0);
  }
  ASSERT_GE(
      decoder.process(nullptr, pool.at(0), [&](omni::Frame&) { ++count; }), 0);
  EXPECT_EQ(count, 9);
}

TEST(ResearchTools, TiltedMarkerRecoversMetricCenter) {
  insta360_geometry::EquirectangularCamera camera(
      1920, 960, 180, omni::view_rotation(-40, 20, 15));
  const Eigen::Matrix3d location = omni::view_rotation(70, 45, 0),
                        tilt = omni::view_rotation(0, 40, 20);
  const double m = .15;
  std::array<Eigen::Vector3d, 4> offsets = {
      Eigen::Vector3d(-m, -m, 0), Eigen::Vector3d(m, -m, 0),
      Eigen::Vector3d(m, m, 0), Eigen::Vector3d(-m, m, 0)};
  std::array<cv::Point2f, 4> corners;
  const Eigen::Vector3d center = location * Eigen::Vector3d(0, 0, 2);
  for (size_t i = 0; i < 4; ++i) {
    auto p = camera.rayToPixel(center + location * tilt * offsets[i]);
    ASSERT_TRUE(p);
    corners[i] = *p;
  }
  auto d = omni::estimate_marker(5, corners, camera, .3);
  ASSERT_TRUE(d.pose_valid) << d.reason;
  EXPECT_NEAR(d.distance_m, 2, .001);
  EXPECT_LT((d.direction - center.normalized()).norm(), 1e-5);
}
