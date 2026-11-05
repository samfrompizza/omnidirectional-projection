#ifndef OMNI_UI_APP_HPP_
#define OMNI_UI_APP_HPP_

#include <GL/gl.h>

#include <opencv2/core.hpp>
#include <string>

#include "app/config.hpp"
#include "app/pipeline.hpp"
#include "core/log.hpp"
#include "ui/view_panel.hpp"

namespace ui {

using omni::AppConfig;
using omni::Frame;
using omni::log;
using omni::LogLevel;
using omni::Pipeline;
using omni::ProjectionParams;
using omni::ProjectionType;

struct ControlState {
  float yaw_deg = 0.0f;
  float pitch_deg = 0.0f;
  float roll_deg = 0.0f;
  float fov_deg = 180.0f;
  float zoom = 1.0f;
  ViewMode mode = ViewMode::Erp;
};

ControlState read_controls_from(const ProjectionParams& params, ViewMode mode,
                                float zoom);
void apply_controls_to(const ControlState& state, ProjectionParams& params);

class App {
 public:
  explicit App(const AppConfig& config);
  ~App();

  bool init(std::string& error);
  void run();
  void shutdown();

 private:
  void upload_texture(const Frame& frame);
  void upload_distortion(const cv::Mat& heatmap);
  void upload_raw(const cv::Mat& frame);
  void draw_control_panel();
  void apply_extrinsics();

  AppConfig config_;
  Pipeline pipeline_;
  ViewPanel view_panel_;
  GLuint texture_ = 0;
  int tex_width_ = 0;
  int tex_height_ = 0;
  GLuint distortion_texture_ = 0;
  int dist_tex_width_ = 0;
  int dist_tex_height_ = 0;
  GLuint raw_texture_ = 0;
  int raw_tex_width_ = 0;
  int raw_tex_height_ = 0;
  float zoom_ = 1.0f;
  bool running_ = true, initialized_ = false;
  char file_path_[1024] = {}, profile_path_[1024] = "config/session.yaml";
  bool file_source_ = false, detect_enabled_ = false;
  float marker_side_ = 0.15f;
  std::string notice_, detection_status_;

  // Rear-lens extrinsics (calibration sliders). Seeded from config in init().
  float ext_roll_deg_ = 0.0f;
  float ext_pitch_deg_ = 0.0f;
  float ext_yaw_deg_ = 0.0f;
  float ext_tx_ = 0.0f;
  float ext_ty_ = 0.0f;
  float ext_tz_ = 0.0f;
};

}  // namespace ui

#endif  // OMNI_UI_APP_HPP_
