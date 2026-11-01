#include "app/config.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cstddef>
#include <fstream>
#include <vector>

namespace omni {
namespace {

constexpr std::array<const char*, 4> kResolutions = {"3840x1920", "2560x1280",
                                                     "2304x1152", "1920x960"};

insta360_geometry::LensParams read_lens(const YAML::Node& node,
                                        const insta360_geometry::LensParams& fallback) {
  insta360_geometry::LensParams params = fallback;
  if (!node) {
    return params;
  }
  params.fx = node["fx"] ? node["fx"].as<double>() : params.fx;
  params.fy = node["fy"] ? node["fy"].as<double>() : params.fy;
  params.cx = node["cx"] ? node["cx"].as<double>() : params.cx;
  params.cy = node["cy"] ? node["cy"].as<double>() : params.cy;
  return params;
}

void write_lens(YAML::Emitter& out, const char* key,
                const insta360_geometry::LensParams& params) {
  out << YAML::Key << key << YAML::Value << YAML::Flow << YAML::BeginMap;
  out << YAML::Key << "fx" << YAML::Value << params.fx;
  out << YAML::Key << "fy" << YAML::Value << params.fy;
  out << YAML::Key << "cx" << YAML::Value << params.cx;
  out << YAML::Key << "cy" << YAML::Value << params.cy;
  out << YAML::EndMap;
}

}  // namespace

bool load_config(const std::string& path, AppConfig& out, std::string& error) {
  std::ifstream probe(path);
  if (!probe.good()) {
    error = "cannot open config file: " + path;
    return false;
  }
  probe.close();

  try {
    YAML::Node root = YAML::LoadFile(path);

  if (const YAML::Node source = root["source"]) {
    if (source["type"]) {
      out.source.file = source["type"].as<std::string>() == "file"
                            ? out.source.file
                            : std::string();
    }
    if (source["file"]) {
      out.source.file = source["file"].as<std::string>();
    }
    if (source["resolution"]) {
      out.source.resolution = source["resolution"].as<std::string>();
    }
    if (source["bitrate"]) {
      out.source.bitrate = source["bitrate"].as<int>();
    }
  }

  if (const YAML::Node decode = root["decode"]) {
    if (decode["prefer_hw"]) {
      out.prefer_hw = decode["prefer_hw"].as<bool>();
    }
    if (decode["vaapi_device"]) {
      out.vaapi_device = decode["vaapi_device"].as<std::string>();
    }
  }

  if (const YAML::Node lens = root["lens"]) {
    out.rig.front = read_lens(lens["front"], out.rig.front);
    out.rig.rear = read_lens(lens["rear"], out.rig.rear);
    if (lens["rotate_halves"]) {
      out.rotate_halves = lens["rotate_halves"].as<bool>();
    }
    if (lens["crop_size"]) {
      out.crop_size = lens["crop_size"].as<int>();
    }
  }

  if (const YAML::Node extrinsics = root["extrinsics"]) {
    if (extrinsics["translation"]) {
      const auto values = extrinsics["translation"].as<std::vector<double>>();
      if (values.size() == 3) {
        for (size_t i = 0; i < 3; ++i) {
          out.extrinsics_translation[i] = values[i];
        }
      }
    }
    if (extrinsics["rotation_deg"]) {
      const auto values = extrinsics["rotation_deg"].as<std::vector<double>>();
      if (values.size() == 3) {
        for (size_t i = 0; i < 3; ++i) {
          out.extrinsics_rotation_deg[i] = values[i];
        }
      }
    }
  }

  if (const YAML::Node projection = root["projection"]) {
    if (projection["type"]) {
      const std::string type_str = projection["type"].as<std::string>();
      if (type_str == "erp") {
        out.projection.type = ProjectionType::Erp;
      } else if (type_str == "dynamic_erp") {
        out.projection.type = ProjectionType::DynamicErp;
      } else {
        error = "projection.type must be 'erp' or 'dynamic_erp'";
        return false;
      }
    }
    if (projection["yaw"]) {
      out.projection.yaw_deg = projection["yaw"].as<double>();
    }
    if (projection["pitch"]) {
      out.projection.pitch_deg = projection["pitch"].as<double>();
    }
    if (projection["roll"]) {
      out.projection.roll_deg = projection["roll"].as<double>();
    }
    if (projection["fov"]) {
      out.projection.fov_deg = projection["fov"].as<double>();
    }
    if (projection["out_width"]) {
      out.projection.out_width = projection["out_width"].as<int>();
    }
    if (projection["out_height"]) {
      out.projection.out_height = projection["out_height"].as<int>();
    }
    if (projection["seam_feather_deg"]) {
      out.projection.seam_feather_deg =
          projection["seam_feather_deg"].as<double>();
    }
  }

  if (const YAML::Node ui = root["ui"]) {
    if (ui["view"]) {
      out.view = ui["view"].as<std::string>();
    }
    if (ui["zoom"]) {
      out.zoom = ui["zoom"].as<double>();
    }
  }

    return true;
  } catch (const YAML::Exception& e) {
    error = std::string("cannot parse config file: ") + e.what();
    return false;
  }
}

bool save_config(const std::string& path, const AppConfig& config,
                 std::string& error) {
  YAML::Emitter out;
  out << YAML::BeginMap;

  out << YAML::Key << "source" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "type" << YAML::Value
      << (config.source.file.empty() ? "camera" : "file");
  out << YAML::Key << "file" << YAML::Value << config.source.file;
  out << YAML::Key << "resolution" << YAML::Value << config.source.resolution;
  out << YAML::Key << "bitrate" << YAML::Value << config.source.bitrate;
  out << YAML::EndMap;

  out << YAML::Key << "decode" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "prefer_hw" << YAML::Value << config.prefer_hw;
  out << YAML::Key << "vaapi_device" << YAML::Value << config.vaapi_device;
  out << YAML::EndMap;

  out << YAML::Key << "lens" << YAML::Value << YAML::BeginMap;
  write_lens(out, "front", config.rig.front);
  write_lens(out, "rear", config.rig.rear);
  out << YAML::Key << "model" << YAML::Value << "equidistant";
  out << YAML::Key << "rotate_halves" << YAML::Value << config.rotate_halves;
  out << YAML::Key << "crop_size" << YAML::Value << config.crop_size;
  out << YAML::EndMap;

  out << YAML::Key << "extrinsics" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "translation" << YAML::Value << YAML::Flow
      << YAML::BeginSeq << config.extrinsics_translation[0]
      << config.extrinsics_translation[1] << config.extrinsics_translation[2]
      << YAML::EndSeq;
  out << YAML::Key << "rotation_deg" << YAML::Value << YAML::Flow
      << YAML::BeginSeq << config.extrinsics_rotation_deg[0]
      << config.extrinsics_rotation_deg[1] << config.extrinsics_rotation_deg[2]
      << YAML::EndSeq;
  out << YAML::EndMap;

  out << YAML::Key << "projection" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "type" << YAML::Value
      << (config.projection.type == ProjectionType::DynamicErp ? "dynamic_erp"
                                                               : "erp");
  out << YAML::Key << "yaw" << YAML::Value << config.projection.yaw_deg;
  out << YAML::Key << "pitch" << YAML::Value << config.projection.pitch_deg;
  out << YAML::Key << "roll" << YAML::Value << config.projection.roll_deg;
  out << YAML::Key << "fov" << YAML::Value << config.projection.fov_deg;
  out << YAML::Key << "out_width" << YAML::Value
      << config.projection.out_width;
  out << YAML::Key << "out_height" << YAML::Value
      << config.projection.out_height;
  out << YAML::Key << "seam_feather_deg" << YAML::Value
      << config.projection.seam_feather_deg;
  out << YAML::EndMap;

  out << YAML::Key << "ui" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "view" << YAML::Value << config.view;
  out << YAML::Key << "zoom" << YAML::Value << config.zoom;
  out << YAML::EndMap;

  out << YAML::EndMap;

  std::ofstream file(path);
  if (!file.good()) {
    error = "cannot write config file: " + path;
    return false;
  }
  file << out.c_str() << '\n';
  if (!file.good()) {
    error = "failed to write config file: " + path;
    return false;
  }
  return true;
}

bool validate_config(const AppConfig& config, std::string& error) {
  if (config.rig.front.fx <= 0.0 || config.rig.front.fy <= 0.0) {
    error = "lens.front.fx and lens.front.fy must be positive";
    return false;
  }
  if (config.rig.rear.fx <= 0.0 || config.rig.rear.fy <= 0.0) {
    error = "lens.rear.fx and lens.rear.fy must be positive";
    return false;
  }
  if (config.projection.out_width <= 0 || config.projection.out_height <= 0) {
    error = "projection.out_width and projection.out_height must be positive";
    return false;
  }
  if (config.projection.fov_deg <= 0.0 || config.projection.fov_deg > 180.0) {
    error = "projection.fov must be in (0, 180]";
    return false;
  }
  bool known_resolution = false;
  for (const char* candidate : kResolutions) {
    if (config.source.resolution == candidate) {
      known_resolution = true;
      break;
    }
  }
  if (!known_resolution) {
    error = "source.resolution must be one of 3840x1920, 2560x1280, "
            "2304x1152, 1920x960";
    return false;
  }
  if (config.crop_size <= 0) {
    error = "lens.crop_size must be positive";
    return false;
  }
  const bool known_view = config.view == "raw" || config.view == "erp" ||
                          config.view == "dynamic_erp" ||
                          config.view == "distortion";
  if (!known_view) {
    error = "ui.view must be one of raw, erp, dynamic_erp, distortion";
    return false;
  }
  return true;
}

}  // namespace omni
