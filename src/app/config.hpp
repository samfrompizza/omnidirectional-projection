#pragma once

#include <string>

#include "project/projection_params.hpp"
#include "source/frame_source.hpp"

namespace omni {

struct AppConfig {
  SourceConfig source;
  bool prefer_hw = true;
  std::string vaapi_device = "/dev/dri/renderD128";

  LensRig rig;
  bool rotate_halves = true;
  int crop_size = 960;

  double extrinsics_translation[3] = {0.0, 0.0, -0.105};
  double extrinsics_rotation_deg[3] = {-0.5, 0.0, 1.1};

  ProjectionParams projection;

  std::string view = "erp";
  double zoom = 1.0;
};

// Reads the YAML document. Missing keys keep their defaults. Returns false only
// when the file cannot be read or parsed.
bool load_config(const std::string& path, AppConfig& out, std::string& error);

bool save_config(const std::string& path, const AppConfig& config,
                 std::string& error);

// Checks ranges and enumerations. Returns false with a message naming the
// offending field.
bool validate_config(const AppConfig& config, std::string& error);

}  // namespace omni
