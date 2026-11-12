#include <cstring>
#include <string>
#include <chrono>
#include <thread>
#include <cmath>
#include <cstdlib>
#include "source/camera_source.hpp"

#include "app/config.hpp"
#include "app/experiment.hpp"
#include "calibration/calibration.hpp"
#include "core/log.hpp"
#include "ui/app.hpp"

using omni::AppConfig;
using omni::load_config;
using omni::log;
using omni::LogLevel;
using omni::set_log_file;
using omni::validate_config;

namespace {

struct Args {
  std::string config_path = "config/default.yaml";
  std::string log_path;
  std::string source_override;
};

bool parse_args(int argc, char** argv, Args& args, std::string& error) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--config" && i + 1 < argc) {
      args.config_path = argv[++i];
    } else if (arg == "--log" && i + 1 < argc) {
      args.log_path = argv[++i];
    } else if (arg == "--source" && i + 1 < argc) {
      args.source_override = argv[++i];
    } else {
      error = "unknown argument: " + arg;
      return false;
    }
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  if ((argc == 3 || argc == 4) && std::string(argv[1]) == "--stabilization-check") {
    char *end = nullptr;
    const long duration = argc == 4 ? std::strtol(argv[3], &end, 10) : 60;
    if (duration < 5 || duration > 120 || (end && *end)) {
      std::fprintf(stderr, "Diagnostic duration must be 5..120 seconds\n"); return 1;
    }
    AppConfig config;
    std::string error;
    if (!load_config(argv[2], config, error)) {
      std::fprintf(stderr, "%s\n", error.c_str()); return 1;
    }
    config.stabilization.enabled = true;
    config.projection.type = omni::ProjectionType::DynamicErp;
    config.view = "dynamic_erp";
    config.source.sdk_stitch = false;
    omni::Pipeline pipeline;
    if (!pipeline.start(config, error)) {
      std::fprintf(stderr, "%s\n", error.c_str()); return 1;
    }
    const auto start = std::chrono::steady_clock::now();
    auto next = start;
    size_t markers = 0, valid_poses = 0, motion_samples = 0;
    double raw_squared = 0, residual_squared = 0, correction_deg = 0;
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(duration) && pipeline.running()) {
      if (auto lease = pipeline.latest()) {
        const auto &f = lease.frame();
        correction_deg = Eigen::AngleAxisd(f.camera_from_view).angle() * 180 / omni::kPi;
        if (f.stabilized && f.visual_rotation_valid &&
            std::chrono::steady_clock::now() - start > std::chrono::seconds(2)) {
          raw_squared += f.raw_rotation_deg * f.raw_rotation_deg;
          residual_squared += f.residual_rotation_deg * f.residual_rotation_deg;
          ++motion_samples;
        }
        cv::Mat image(f.height, f.width, CV_8UC3, f.data, f.stride);
        insta360_geometry::EquirectangularCamera camera(f.width, f.height, f.view_fov, f.camera_from_view);
        int64_t elapsed = 0;
        const auto detections = omni::detect_markers(image, camera, 10, .15, elapsed);
        markers += detections.size();
        for (const auto &d : detections) valid_poses += d.pose_valid;
      }
      if (std::chrono::steady_clock::now() >= next) {
        const auto stats = pipeline.stats();
        const auto &s = stats.stabilization;
        std::printf("%.0fs | %s | %.1f fps | IMU %.0f Hz age %.1f ms | background %zu | active=%d | gaps=%zu rejected=%zu correction=%.2f deg\n",
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(),
            s.state.c_str(), stats.processed_fps, s.imu_hz, s.age_ms, s.visual_inliers, s.active, s.gaps, s.rejected_samples, correction_deg);
        std::fflush(stdout);
        next += std::chrono::seconds(1);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    const auto status = pipeline.stats().stabilization;
    pipeline.stop();
    if (motion_samples && raw_squared > 1e-12)
      std::printf("Background angular motion RMS/frame: raw=%.4f deg residual=%.4f deg ratio=%.3f samples=%zu\n",
          std::sqrt(raw_squared / motion_samples), std::sqrt(residual_squared / motion_samples),
          std::sqrt(residual_squared / raw_squared), motion_samples);
    if (status.calibration.calibrated) {
      config.stabilization = status.calibration;
      if (!omni::save_config("/tmp/omni-imu-live.yaml", config, error)) {
        std::fprintf(stderr, "%s\n", error.c_str()); return 1;
      }
      std::printf("Calibration saved: /tmp/omni-imu-live.yaml; offset %.1f ms; marker detections=%zu valid poses=%zu (side assumed 0.15 m)\n",
          config.stabilization.time_offset_ns * 1e-6, markers, valid_poses);
      return 0;
    }
    std::fprintf(stderr, "Calibration incomplete: %s\n", status.state.c_str());
    return 1;
  }
  if (argc == 2 && std::string(argv[1]) == "--imu-check") {
    omni::CameraSource source;
    omni::SourceConfig config;
    config.enable_imu = true;
    if (!source.start(config)) {
      std::fprintf(stderr, "%s\n", source.info().reason.c_str()); return 1;
    }
    size_t count = 0, packets = 0, gaps = 0;
    int64_t first_imu = -1, last_imu = 0, first_video = -1, last_video = 0;
    double norm_sum = 0, norm_sq = 0, gyro_max = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
    while (std::chrono::steady_clock::now() < deadline) {
      omni::EncodedPacket packet;
      while (source.pollEncoded(packet)) {
        if (first_video < 0) first_video = packet.ts_ns;
        last_video = packet.ts_ns; ++packets;
      }
      omni::ImuSample sample;
      while (source.pollImu(sample)) {
        if (first_imu < 0) first_imu = sample.camera_ns;
        last_imu = sample.camera_ns; ++count;
        const double norm = sample.acceleration.norm(); norm_sum += norm; norm_sq += norm * norm;
        gyro_max = std::max(gyro_max, sample.angular_velocity.norm());
        gaps += sample.discontinuity;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    source.stop();
    const double mean = count ? norm_sum / count : 0;
    const double sd = count ? std::sqrt(std::max(0., norm_sq / count - mean * mean)) : 0;
    std::printf("IMU samples=%zu rate_hz=%.2f acceleration_norm=%.6f sd=%.6f max_gyro_rad_s=%.6f gaps=%zu\n",
        count, last_imu > first_imu ? (count - 1) * 1e9 / (last_imu - first_imu) : 0, mean, sd, gyro_max, gaps);
    std::printf("Video callbacks=%zu first_ns=%lld last_ns=%lld; IMU first_ns=%lld last_ns=%lld\n",
        packets, static_cast<long long>(first_video), static_cast<long long>(last_video),
        static_cast<long long>(first_imu), static_cast<long long>(last_imu));
    return count && packets ? 0 : 1;
  }

  if (argc == 3 && (std::string(argv[1]) == "--calibrate" ||
                    std::string(argv[1]) == "--experiment")) {
    std::string error;
    bool ok = std::string(argv[1]) == "--calibrate"
                  ? omni::run_calibration(argv[2], error)
                  : omni::run_experiment(argv[2], error);
    if (!ok) {
      std::fprintf(stderr, "%s\n", error.c_str());
      return 1;
    }
    return 0;
  }
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::printf(
        "Usage: omnidirectional_projection [--config profile.yaml] [--source "
        "camera|video.mp4] [--log file]\n       omnidirectional_projection "
        "--calibrate calibration.yaml\n       omnidirectional_projection "
        "--experiment experiment.yaml\n       omnidirectional_projection --imu-check\n"
        "       omnidirectional_projection --stabilization-check profile.yaml [seconds]\n");
    return 0;
  }
  Args args;
  std::string error;
  if (!parse_args(argc, argv, args, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  if (!args.log_path.empty()) {
    set_log_file(args.log_path);
  }

  AppConfig config;
  if (!load_config(args.config_path, config, error)) {
    log(LogLevel::Error, error);
    return 1;
  }
  if (!args.source_override.empty()) {
    // SourceConfig has no `type` field; the source type is implicit: an empty
    // file path means camera, a non-empty path means file replay.
    if (args.source_override == "camera") {
      config.source.file.clear();
    } else {
      config.source.file = args.source_override;
    }
  }
  if (!validate_config(config, error)) {
    log(LogLevel::Error, error);
    return 1;
  }

  ui::App app(config);
  if (!app.init(error)) {
    log(LogLevel::Error, error);
    return 1;
  }
  app.run();
  app.shutdown();
  return 0;
}
