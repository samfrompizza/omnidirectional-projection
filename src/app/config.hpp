#pragma once

#include <string>

#include "project/projection_params.hpp"
#include "detect/dynamic_erp.hpp"
#include "source/frame_source.hpp"

namespace omni {

struct AppConfig {
  int schema_version = 2;
  SourceConfig source;
  bool prefer_hw = true;
  std::string vaapi_device = "/dev/dri/renderD128";

  LensRig rig;
  bool rotate_halves = true;
  int crop_size = 960;

  double extrinsics_translation[3] = {0.0, 0.0, 0.0};
  double extrinsics_rotation_deg[3] = {0.0, 0.0, 0.0};

  ProjectionParams projection;
  StabilizationConfig stabilization;
  DynamicErpConfig dynamic_erp;

  std::string view = "erp";
  double zoom = 1.0;
  double virtual_hfov = 90.0;
};

// Reads and validates a version-2 optical-coordinate profile. Missing optional
// keys keep defaults.
bool load_config(const std::string &path, AppConfig &out, std::string &error);

// Resolution adaptation is permitted only for explicitly uncalibrated profiles.
bool resolve_rig(const AppConfig &, int width, int height, LensRig &,
                 std::string &error);
void prepare_halves(cv::Mat &frame, bool rotate);

bool save_config(const std::string &path, const AppConfig &config,
                 std::string &error);

// Checks ranges and enumerations. Returns false with a message naming the
// offending field.
bool validate_config(const AppConfig &config, std::string &error);

}  // namespace omni
