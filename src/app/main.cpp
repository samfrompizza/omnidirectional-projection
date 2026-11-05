#include <cstring>
#include <string>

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
        "--experiment experiment.yaml\n");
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
