#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <limits>
#include <string>

#include "app/config.hpp"

namespace {

std::string write_temp(const std::string &name, const std::string &body) {
  const std::string path = "/tmp/" + name;
  std::ofstream out(path);
  out << "schema_version: 2\ncoordinates: optical_x_right_y_down_z_forward\n"
      << body;
  out.close();
  return path;
}

}  // namespace

TEST(Config, StabilizationRoundTripsWithoutChangingOlderDefaults) {
  omni::AppConfig c, restored;
  std::string error;
  EXPECT_FALSE(c.stabilization.enabled);
  c.stabilization.enabled = c.stabilization.calibrated = true;
  c.stabilization.acceleration_scale = 9.80665;
  c.stabilization.time_offset_ns = -45000000;
  c.stabilization.gyro_bias = {.001, -.002, .003};
  c.stabilization.camera_from_imu = Eigen::Quaterniond(Eigen::AngleAxisd(.6, Eigen::Vector3d::UnitX()));
  ASSERT_TRUE(omni::save_config("/tmp/omni_stabilization_roundtrip.yaml", c, error)) << error;
  ASSERT_TRUE(omni::load_config("/tmp/omni_stabilization_roundtrip.yaml", restored, error)) << error;
  EXPECT_TRUE(restored.stabilization.calibrated);
  EXPECT_EQ(restored.stabilization.time_offset_ns, -45000000);
  EXPECT_NEAR(restored.stabilization.camera_from_imu.angularDistance(c.stabilization.camera_from_imu), 0, 1e-10);
  EXPECT_NEAR((restored.stabilization.gyro_bias - c.stabilization.gyro_bias).norm(), 0, 1e-12);
  c.source.file = "/tmp/no-imu.mp4";
  EXPECT_FALSE(omni::validate_config(c, error));
  c.source.file.clear();
  c.stabilization.camera_from_imu.coeffs().setZero();
  EXPECT_FALSE(omni::validate_config(c, error));
}

TEST(Config, LoadsFullDocument) {
  const std::string path = write_temp("omni_full.yaml", R"(
source:
  type: file
  file: /tmp/clip.mp4
  resolution: 2560x1280
  bitrate: 1048576
decode:
  prefer_hw: false
  vaapi_device: /dev/dri/renderD128
lens:
  front: { fx: 500.0, fy: 501.0, cx: 480.0, cy: 481.0 }
  rear:  { fx: 502.0, fy: 503.0, cx: 482.0, cy: 483.0 }
  model: equidistant
  rotate_halves: false
  crop_size: 960
extrinsics:
  translation: [0.0, 0.0, -0.105]
  rotation_deg: [-0.5, 0.0, 1.1]
projection:
  type: dynamic_erp
  yaw: 12.0
  pitch: -3.0
  roll: 1.5
  fov: 170.0
  out_width: 2560
  out_height: 1280
  seam_feather_deg: 4.0
ui:
  view: dynamic_erp
  zoom: 2.0
)");

  omni::AppConfig config;
  std::string error;
  ASSERT_TRUE(omni::load_config(path, config, error)) << error;

  EXPECT_EQ(config.source.file, "/tmp/clip.mp4");
  EXPECT_EQ(config.source.resolution, "2560x1280");
  EXPECT_EQ(config.source.bitrate, 1048576);
  EXPECT_FALSE(config.prefer_hw);
  EXPECT_DOUBLE_EQ(config.rig.front.fx, 500.0);
  EXPECT_DOUBLE_EQ(config.rig.rear.cy, 483.0);
  EXPECT_FALSE(config.rotate_halves);
  EXPECT_EQ(config.projection.type, omni::ProjectionType::DynamicErp);
  EXPECT_DOUBLE_EQ(config.projection.yaw_deg, 12.0);
  EXPECT_EQ(config.projection.out_width, 2560);
  EXPECT_EQ(config.view, "dynamic_erp");
  EXPECT_DOUBLE_EQ(config.zoom, 2.0);
}

TEST(Config, MissingFileReportsError) {
  omni::AppConfig config;
  std::string error;
  EXPECT_FALSE(omni::load_config("/tmp/omni_missing.yaml", config, error));
  EXPECT_FALSE(error.empty());
}

TEST(Config, RejectsNonPositiveFocalLength) {
  const std::string path = write_temp("omni_bad_fx.yaml", R"(
lens:
  front: { fx: 0.0, fy: 480.0, cx: 480.0, cy: 480.0 }
  rear:  { fx: 480.0, fy: 480.0, cx: 480.0, cy: 480.0 }
)");
  omni::AppConfig config;
  std::string error;
  EXPECT_FALSE(omni::load_config(path, config, error));
  EXPECT_NE(error.find("fx"), std::string::npos);
}

TEST(Config, RejectsUnknownResolution) {
  const std::string path = write_temp("omni_bad_res.yaml", R"(
source:
  resolution: 1234x567
)");
  omni::AppConfig config;
  std::string error;
  EXPECT_FALSE(omni::load_config(path, config, error));
  EXPECT_NE(error.find("resolution"), std::string::npos);
}

TEST(Config, RejectsFovOutOfRange) {
  const std::string path = write_temp("omni_bad_fov.yaml", R"(
projection:
  fov: 200.0
)");
  omni::AppConfig config;
  std::string error;
  EXPECT_FALSE(omni::load_config(path, config, error));
  EXPECT_NE(error.find("fov"), std::string::npos);
}

TEST(Config, RoundTripsThroughSave) {
  const std::string source_path = write_temp("omni_roundtrip_in.yaml", R"(
projection:
  type: dynamic_erp
  yaw: 33.0
  out_width: 2304
  out_height: 1152
)");
  omni::AppConfig original;
  std::string error;
  ASSERT_TRUE(omni::load_config(source_path, original, error)) << error;

  const std::string out_path = "/tmp/omni_roundtrip_out.yaml";
  ASSERT_TRUE(omni::save_config(out_path, original, error)) << error;

  omni::AppConfig reloaded;
  ASSERT_TRUE(omni::load_config(out_path, reloaded, error)) << error;
  EXPECT_EQ(reloaded.projection.type, omni::ProjectionType::DynamicErp);
  EXPECT_DOUBLE_EQ(reloaded.projection.yaw_deg, 33.0);
  EXPECT_EQ(reloaded.projection.out_width, 2304);
}

TEST(Config, DefaultsAreValid) {
  omni::AppConfig config;
  std::string error;
  EXPECT_TRUE(omni::validate_config(config, error)) << error;
}

TEST(Config, InspectionAndSdkSettingsPersistAndRejectInvalidSources) {
  omni::AppConfig c;
  c.view = "perspective";
  c.virtual_hfov = 61;
  c.source.sdk_stitch = true;
  c.source.sdk_width = 1280;
  c.source.sdk_height = 640;
  std::string error;
  ASSERT_TRUE(omni::save_config("/tmp/omni_inspection_config.yaml", c, error))
      << error;
  omni::AppConfig loaded;
  ASSERT_TRUE(
      omni::load_config("/tmp/omni_inspection_config.yaml", loaded, error))
      << error;
  EXPECT_EQ(loaded.view, "perspective");
  EXPECT_DOUBLE_EQ(loaded.virtual_hfov, 61);
  EXPECT_TRUE(loaded.source.sdk_stitch);
  EXPECT_EQ(loaded.source.sdk_width, 1280);
  c.source.file = "raw.mp4";
  EXPECT_FALSE(omni::validate_config(c, error));
  c.source.file.clear();
  c.source.sdk_width = 1279;
  EXPECT_FALSE(omni::validate_config(c, error));
  c.source.sdk_width = 1280;
  c.virtual_hfov = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(omni::validate_config(c, error));
}

TEST(Config, TypeMismatchReportsError) {
  const std::string path = write_temp("omni_bad_type.yaml", R"(
source:
  bitrate: "high"
)");
  omni::AppConfig config;
  std::string error;
  EXPECT_FALSE(omni::load_config(path, config, error));
  EXPECT_FALSE(error.empty());
}

TEST(Config, RejectsUnknownProjectionType) {
  const std::string path = write_temp("omni_bad_proj_type.yaml", R"(
projection:
  type: dynamic_erpp
)");
  omni::AppConfig config;
  std::string error;
  EXPECT_FALSE(omni::load_config(path, config, error));
  EXPECT_NE(error.find("projection.type"), std::string::npos);
}

TEST(Config, RemovedDiagnosticViewsLoadAsErp) {
  for (const std::string view : {"distortion", "coverage", "seam", "front", "rear", "density", "overlap"}) {
    auto path = write_temp("omni_removed_view.yaml", "ui: {view: " + view + "}\n");
    omni::AppConfig config;
    std::string error;
    ASSERT_TRUE(omni::load_config(path, config, error)) << error;
    EXPECT_EQ(config.view, "erp");
  }
}

TEST(Config, AutomaticErpRoundTripsAndRejectsConflictingOrInvalidOptions) {
  omni::AppConfig c, restored;
  std::string error;
  c.projection.type = omni::ProjectionType::DynamicErpAruco;
  c.view = "dynamic_erp_aruco";
  c.dynamic_erp = {17,.23};
  c.projection.yaw_deg = 35;
  c.projection.pitch_deg = -12;
  c.projection.roll_deg = 8;
  ASSERT_TRUE(omni::save_config("/tmp/omni_dynamic_erp.yaml",c,error)) << error;
  ASSERT_TRUE(omni::load_config("/tmp/omni_dynamic_erp.yaml",restored,error)) << error;
  EXPECT_EQ(restored.projection.type,omni::ProjectionType::DynamicErpAruco);
  EXPECT_EQ(restored.view,"dynamic_erp_aruco");
  EXPECT_EQ(restored.dynamic_erp.target_id,17);
  EXPECT_DOUBLE_EQ(restored.dynamic_erp.side_m,.23);
  EXPECT_DOUBLE_EQ(restored.projection.yaw_deg,35);
  EXPECT_DOUBLE_EQ(restored.projection.pitch_deg,-12);
  EXPECT_DOUBLE_EQ(restored.projection.roll_deg,8);
  c.stabilization.enabled = true;
  EXPECT_FALSE(omni::validate_config(c,error));
  EXPECT_NE(error.find("cannot be combined"),std::string::npos);
  c.stabilization.enabled = false;
  for (int id : {-2,250}) {
    c.dynamic_erp.target_id = id;
    EXPECT_FALSE(omni::validate_config(c,error));
  }
  c.dynamic_erp.target_id = -1;
  for (double side : {0.,-1.,std::numeric_limits<double>::quiet_NaN()}) {
    c.dynamic_erp.side_m = side;
    EXPECT_FALSE(omni::validate_config(c,error));
  }
  auto path = write_temp("omni_auto_defaults.yaml",
      "projection: {type: dynamic_erp_aruco}\nui: {view: dynamic_erp_aruco}\n");
  ASSERT_TRUE(omni::load_config(path,restored,error)) << error;
  EXPECT_EQ(restored.dynamic_erp.target_id,-1);
  EXPECT_DOUBLE_EQ(restored.dynamic_erp.side_m,.15);
}
