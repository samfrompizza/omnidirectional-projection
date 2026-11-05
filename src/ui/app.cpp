#include "ui/app.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

#include "core/log.hpp"
#include "detect/aruco.hpp"
#include "geometry/coordinates.hpp"
#include "ui/stats_panel.hpp"

namespace ui {
namespace {

void glfw_error_callback(int code, const char* description) {
  std::fprintf(stderr, "GLFW error %d: %s\n", code, description);
}

int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

ControlState read_controls_from(const ProjectionParams& params, ViewMode mode,
                                float zoom) {
  ControlState state;
  state.yaw_deg = static_cast<float>(params.yaw_deg);
  state.pitch_deg = static_cast<float>(params.pitch_deg);
  state.roll_deg = static_cast<float>(params.roll_deg);
  state.fov_deg = static_cast<float>(params.fov_deg);
  state.zoom = zoom;
  state.mode = mode;
  return state;
}

void apply_controls_to(const ControlState& state, ProjectionParams& params) {
  params.yaw_deg = state.yaw_deg;
  params.pitch_deg = state.pitch_deg;
  params.roll_deg = state.roll_deg;
  params.fov_deg = state.fov_deg;
  if (state.mode == ViewMode::DynamicErp) {
    params.type = ProjectionType::DynamicErp;
  } else if (state.mode == ViewMode::Erp) {
    params.type = ProjectionType::Erp;
  }
}

App::App(const AppConfig& config) : config_(config) {
  std::snprintf(file_path_, sizeof(file_path_), "%s",
                config.source.file.c_str());
  file_source_ = !config.source.file.empty();
  zoom_ = config.zoom;
  const char* names[] = {"raw",      "erp",    "dynamic_erp", "distortion",
                         "coverage", "seam",   "front",       "rear",
                         "density",  "overlap"};
  for (int i = 0; i < kViewModeCount; ++i)
    if (config.view == names[i]) view_panel_.set_mode(static_cast<ViewMode>(i));
}

App::~App() { shutdown(); }

bool App::init(std::string& error) {
  glfwSetErrorCallback(glfw_error_callback);
  if (glfwInit() == GLFW_FALSE) {
    error = "glfwInit failed";
    return false;
  }
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
  GLFWwindow* window = glfwCreateWindow(1600, 900, "omnidirectional projection",
                                        nullptr, nullptr);
  if (window == nullptr) {
    error = "glfwCreateWindow failed";
    glfwTerminate();
    return false;
  }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::StyleColorsDark();
  ImGui_ImplGlfw_InitForOpenGL(window, true);
  ImGui_ImplOpenGL3_Init("#version 130");

  glGenTextures(1, &texture_);
  glBindTexture(GL_TEXTURE_2D, texture_);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glBindTexture(GL_TEXTURE_2D, 0);

  glGenTextures(1, &distortion_texture_);
  glBindTexture(GL_TEXTURE_2D, distortion_texture_);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glBindTexture(GL_TEXTURE_2D, 0);

  glGenTextures(1, &raw_texture_);
  glBindTexture(GL_TEXTURE_2D, raw_texture_);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glBindTexture(GL_TEXTURE_2D, 0);

  initialized_ = true;
  std::string pipeline_error;
  if (!pipeline_.start(config_, pipeline_error)) {
    notice_ = pipeline_error;
    log(LogLevel::Warn, "pipeline did not start: " + pipeline_error);
  }
  ext_roll_deg_ = static_cast<float>(config_.extrinsics_rotation_deg[0]);
  ext_pitch_deg_ = static_cast<float>(config_.extrinsics_rotation_deg[1]);
  ext_yaw_deg_ = static_cast<float>(config_.extrinsics_rotation_deg[2]);
  ext_tx_ = static_cast<float>(config_.extrinsics_translation[0]);
  ext_ty_ = static_cast<float>(config_.extrinsics_translation[1]);
  ext_tz_ = static_cast<float>(config_.extrinsics_translation[2]);
  return true;
}

void App::upload_texture(const Frame& frame) {
  if (frame.data == nullptr || frame.width <= 0 || frame.height <= 0) {
    return;
  }
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, frame.stride / 3);
  glBindTexture(GL_TEXTURE_2D, texture_);
  if (frame.width != tex_width_ || frame.height != tex_height_) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, frame.width, frame.height, 0, GL_BGR,
                 GL_UNSIGNED_BYTE, frame.data);
    tex_width_ = frame.width;
    tex_height_ = frame.height;
  } else {
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, frame.width, frame.height, GL_BGR,
                    GL_UNSIGNED_BYTE, frame.data);
  }
  glBindTexture(GL_TEXTURE_2D, 0);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
}

void App::upload_distortion(const cv::Mat& heatmap) {
  if (heatmap.empty()) {
    return;
  }
  cv::Mat u8;
  // Fixed scale: ERP stretch 1..8 (values outside are clipped only for
  // display).
  cv::Mat finite = heatmap.clone();
  cv::patchNaNs(finite, 0);
  finite.convertTo(u8, CV_8U, 255.0 / 8.0);
  cv::Mat colored;
  cv::applyColorMap(u8, colored, cv::COLORMAP_JET);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glBindTexture(GL_TEXTURE_2D, distortion_texture_);
  if (colored.cols != dist_tex_width_ || colored.rows != dist_tex_height_) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, colored.cols, colored.rows, 0,
                 GL_BGR, GL_UNSIGNED_BYTE, colored.data);
    dist_tex_width_ = colored.cols;
    dist_tex_height_ = colored.rows;
  } else {
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, colored.cols, colored.rows, GL_BGR,
                    GL_UNSIGNED_BYTE, colored.data);
  }
  glBindTexture(GL_TEXTURE_2D, 0);
}

void App::upload_raw(const cv::Mat& frame) {
  if (frame.empty()) {
    return;
  }
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, static_cast<int>(frame.step / 3));
  glBindTexture(GL_TEXTURE_2D, raw_texture_);
  if (frame.cols != raw_tex_width_ || frame.rows != raw_tex_height_) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, frame.cols, frame.rows, 0, GL_BGR,
                 GL_UNSIGNED_BYTE, frame.data);
    raw_tex_width_ = frame.cols;
    raw_tex_height_ = frame.rows;
  } else {
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, frame.cols, frame.rows, GL_BGR,
                    GL_UNSIGNED_BYTE, frame.data);
  }
  glBindTexture(GL_TEXTURE_2D, 0);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
}

void App::apply_extrinsics() {
  const double rot[3] = {ext_roll_deg_, ext_pitch_deg_, ext_yaw_deg_};
  const double trans[3] = {ext_tx_, ext_ty_, ext_tz_};
  pipeline_.set_extrinsics(rot, trans);
  std::copy(rot, rot + 3, config_.extrinsics_rotation_deg);
  std::copy(trans, trans + 3, config_.extrinsics_translation);
  config_.rig.rotation_calibrated = false;
}

void App::draw_control_panel() {
  ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
  ImGui::SetNextWindowSize(ImVec2(kPanelWidth, ImGui::GetIO().DisplaySize.y));
  ImGui::Begin("controls", nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove);

  ImGui::TextWrapped("%s", pipeline_.stats().state.c_str());
  if (!notice_.empty()) ImGui::TextWrapped("%s", notice_.c_str());
  ImGui::Text("Source / profile");
  if (!pipeline_.running()) {
    ImGui::Checkbox("File source", &file_source_);
    ImGui::InputText("video", file_path_, sizeof(file_path_));
    const char* resolutions[] = {"1920x960", "2240x1120", "2560x1280",
                                 "3840x1920"};
    int selected = 0;
    for (int i = 0; i < 4; ++i)
      if (config_.source.resolution == resolutions[i]) selected = i;
    if (ImGui::Combo("resolution", &selected, resolutions, 4))
      config_.source.resolution = resolutions[selected];
    ImGui::InputInt("output width", &config_.projection.out_width);
    ImGui::InputInt("output height", &config_.projection.out_height);
  }
  bool loop = pipeline_.loop();
  if (ImGui::Checkbox("Loop", &loop)) {
    pipeline_.set_loop(loop);
    config_.source.loop = loop;
  }
  if (file_source_ && pipeline_.running()) {
    if (ImGui::Button(pipeline_.paused() ? "Resume" : "Pause"))
      pipeline_.set_paused(!pipeline_.paused());
    ImGui::SameLine();
    if (ImGui::Button("Step")) pipeline_.step();
  }
  ImGui::InputText("profile", profile_path_, sizeof(profile_path_));
  if (!pipeline_.running() && ImGui::Button("Load profile")) {
    AppConfig loaded;
    std::string error;
    if (omni::load_config(profile_path_, loaded, error)) {
      config_ = loaded;
      pipeline_.set_loop(config_.source.loop);
      zoom_ = config_.zoom;
      file_source_ = !config_.source.file.empty();
      std::snprintf(file_path_, sizeof(file_path_), "%s",
                    config_.source.file.c_str());
      ext_roll_deg_ = config_.extrinsics_rotation_deg[0];
      ext_pitch_deg_ = config_.extrinsics_rotation_deg[1];
      ext_yaw_deg_ = config_.extrinsics_rotation_deg[2];
      ext_tx_ = config_.extrinsics_translation[0];
      ext_ty_ = config_.extrinsics_translation[1];
      ext_tz_ = config_.extrinsics_translation[2];
      notice_ = "Profile loaded; press Start";
    } else
      notice_ = error;
  }
  if (ImGui::Button("Save settings/profile")) {
    if (pipeline_.running()) config_.projection = pipeline_.projection();
    config_.source.file =
        file_source_ ? std::string(file_path_) : std::string();
    config_.zoom = zoom_;
    const char* names[] = {"raw",      "erp",    "dynamic_erp", "distortion",
                           "coverage", "seam",   "front",       "rear",
                           "density",  "overlap"};
    config_.view = names[static_cast<int>(view_panel_.mode())];
    std::string error;
    config_.source.loop = pipeline_.loop();
    notice_ = omni::save_config(profile_path_, config_, error) ? "Profile saved"
                                                               : error;
  }
  ImGui::Text("Calibration: %s",
              config_.rig.calibrated ? "measured intrinsics" : "UNCALIBRATED");
  ImGui::Text("Rear rotation: %s", config_.rig.rotation_calibrated
                                       ? "measured"
                                       : "unverified/manual");
  const auto actual_rig = pipeline_.running() ? pipeline_.rig() : config_.rig;
  for (auto lens : {&actual_rig.front, &actual_rig.rear})
    ImGui::Text("fx %.2f fy %.2f c %.2f %.2f", lens->fx, lens->fy, lens->cx,
                lens->cy);
  ImGui::Separator();
  ImGui::Text("View");
  const ViewMode mode_before = view_panel_.mode();
  for (int i = 0; i < kViewModeCount; ++i) {
    const ViewMode mode = static_cast<ViewMode>(i);
    if (ImGui::RadioButton(view_mode_name(mode), view_panel_.mode() == mode)) {
      view_panel_.set_mode(mode);
    }
  }
  const bool mode_changed = (view_panel_.mode() != mode_before);

  ImGui::Separator();
  ImGui::Text("Projection");
  ControlState state = read_controls_from(
      pipeline_.running() ? pipeline_.projection() : config_.projection,
      view_panel_.mode(), zoom_);
  bool changed = false;
  changed |=
      ImGui::SliderFloat("yaw", &state.yaw_deg, -180.0f, 180.0f, "%.1f deg");
  changed |=
      ImGui::SliderFloat("pitch", &state.pitch_deg, -90.0f, 90.0f, "%.1f deg");
  changed |=
      ImGui::SliderFloat("roll", &state.roll_deg, -180.0f, 180.0f, "%.1f deg");
  changed |=
      ImGui::SliderFloat("fov", &state.fov_deg, 10.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("zoom", &state.zoom, 1.0f, 8.0f, "%.2fx");
  if (changed || mode_changed) {
    zoom_ = state.zoom;
    ProjectionParams params =
        pipeline_.running() ? pipeline_.projection() : config_.projection;
    apply_controls_to(state, params);
    config_.projection = params;
    if (pipeline_.running()) pipeline_.set_projection(params);
  }
  if (ImGui::Button("Reset")) {
    zoom_ = 1.0f;
    auto reset =
        pipeline_.running() ? pipeline_.projection() : config_.projection;
    reset.yaw_deg = reset.pitch_deg = reset.roll_deg = 0;
    reset.fov_deg = 180;
    config_.projection = reset;
    if (pipeline_.running()) pipeline_.set_projection(reset);
  }

  ImGui::Separator();
  ImGui::Text("Rear correction: roll Z / pitch X / yaw Y");
  ImGui::TextWrapped("Translation is metadata; no depth compensation.");
  bool ext_changed = false;
  ext_changed |=
      ImGui::SliderFloat("rot roll", &ext_roll_deg_, -15.0f, 15.0f, "%.2f deg");
  ext_changed |= ImGui::SliderFloat("rot pitch", &ext_pitch_deg_, -15.0f, 15.0f,
                                    "%.2f deg");
  ext_changed |=
      ImGui::SliderFloat("rot yaw", &ext_yaw_deg_, -15.0f, 15.0f, "%.2f deg");
  ext_changed |= ImGui::SliderFloat("tx", &ext_tx_, -0.10f, 0.10f, "%.4f m");
  ext_changed |= ImGui::SliderFloat("ty", &ext_ty_, -0.10f, 0.10f, "%.4f m");
  ext_changed |= ImGui::SliderFloat("tz", &ext_tz_, -0.30f, 0.05f, "%.4f m");
  if (ext_changed) {
    apply_extrinsics();
  }
  if (ImGui::Button("Zero extrinsics")) {
    ext_roll_deg_ = ext_pitch_deg_ = ext_yaw_deg_ = 0.0f;
    ext_tx_ = ext_ty_ = ext_tz_ = 0.0f;
    apply_extrinsics();
  }

  ImGui::Separator();
  ImGui::Text("Source: %s", pipeline_.running() ? "running" : "stopped");
  if (ImGui::Button(pipeline_.running() ? "Stop" : "Start")) {
    if (pipeline_.running()) {
      pipeline_.stop();
    } else {
      std::string error;
      config_.source.file =
          file_source_ ? std::string(file_path_) : std::string();
      if (file_source_ && config_.source.file.empty()) {
        notice_ = "Enter a video file path";
      } else if (!pipeline_.start(config_, error)) {
        notice_ = error;
        log(LogLevel::Warn, "pipeline did not start: " + error);
      }
    }
  }

  ImGui::Checkbox("ArUco overlay (6x6_250)", &detect_enabled_);
  ImGui::InputFloat("measured marker side, m", &marker_side_, 0.01f, 0.1f,
                    "%.4f");
  if (!detection_status_.empty())
    ImGui::TextWrapped("%s", detection_status_.c_str());
  draw_stats(pipeline_.stats());

  ImGui::End();
}

void App::run() {
  GLFWwindow* window = glfwGetCurrentContext();

  int64_t upload_start_ns = 0;
  int64_t upload_end_ns = 0;
  int64_t rendered_sdk_ns = 0;
  while (running_ && glfwWindowShouldClose(window) == GLFW_FALSE) {
    glfwPollEvents();

    bool uploaded = false, record_timing = false;
    if (auto lease = pipeline_.latest()) {
      const Frame& frame = lease.frame();
      record_timing = !frame.reprojected;
      rendered_sdk_ns = frame.stage_ts_ns[omni::kStageSdk];
      upload_start_ns = now_ns();
      if (detect_enabled_ && marker_side_ > 0) {
        cv::Mat image(frame.height, frame.width, CV_8UC3, frame.data,
                      frame.stride);
        cv::Mat annotated = image.clone();
        insta360_geometry::EquirectangularCamera camera(
            frame.width, frame.height, frame.view_fov,
            frame.dynamic_projection
                ? omni::view_rotation(frame.view_yaw, frame.view_pitch,
                                      frame.view_roll)
                : Eigen::Matrix3d::Identity());
        int64_t time = 0;
        auto detections = omni::detect_markers(
            image, camera, cv::aruco::DICT_6X6_250, marker_side_, time);
        detection_status_ = "frame " + std::to_string(frame.source_index) +
                            ", cycle " + std::to_string(frame.cycle) +
                            ", IDs " + std::to_string(detections.size());
        for (auto& d : detections) {
          for (int i = 0; i < 4; ++i)
            cv::line(annotated, d.corners[i], d.corners[(i + 1) % 4],
                     cv::Scalar(0, 255, 0), 2);
          detection_status_ +=
              " | " + std::to_string(d.id) + ": " +
              (d.pose_valid ? std::to_string(d.distance_m) + " m" : d.reason);
        }
        Frame display = frame;
        display.data = annotated.data;
        display.stride = static_cast<int>(annotated.step);
        upload_start_ns = now_ns();
        upload_texture(display);
      } else
        upload_texture(frame);
      upload_end_ns = now_ns();
      uploaded = true;
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    for (int key = GLFW_KEY_1; key <= GLFW_KEY_4; ++key) {
      if (glfwGetKey(window, key) == GLFW_PRESS) {
        view_panel_.set_mode(static_cast<ViewMode>(key - GLFW_KEY_1));
        auto params = pipeline_.projection();
        apply_controls_to(read_controls_from(params, view_panel_.mode(), zoom_),
                          params);
        pipeline_.set_projection(params);
      }
    }
    draw_control_panel();
    const ViewMode mode = view_panel_.mode();
    pipeline_.enable_overlap(mode == ViewMode::Overlap);
    pipeline_.set_raw_view_enabled(mode == ViewMode::Raw ||
                                   mode == ViewMode::Front ||
                                   mode == ViewMode::Rear);
    GLuint display_texture = texture_;
    int draw_w = tex_width_;
    int draw_h = tex_height_;
    if (mode == ViewMode::Distortion || mode == ViewMode::Density) {
      upload_distortion(mode == ViewMode::Distortion ? pipeline_.distortion()
                                                     : pipeline_.diagnostic(2));
      display_texture = distortion_texture_;
      draw_w = dist_tex_width_;
      draw_h = dist_tex_height_;
    } else if (mode == ViewMode::Coverage || mode == ViewMode::Seam ||
               mode == ViewMode::Overlap) {
      upload_raw(pipeline_.diagnostic(mode == ViewMode::Coverage ? 0
                                      : mode == ViewMode::Seam   ? 1
                                                                 : 3));
      display_texture = raw_texture_;
      draw_w = raw_tex_width_;
      draw_h = raw_tex_height_;
    } else if (mode == ViewMode::Raw || mode == ViewMode::Front ||
               mode == ViewMode::Rear) {
      cv::Mat raw;
      if (pipeline_.latest_raw(raw)) {
        if (mode == ViewMode::Front || mode == ViewMode::Rear)
          upload_raw(raw(cv::Rect(mode == ViewMode::Front ? 0 : raw.cols / 2, 0,
                                  raw.cols / 2, raw.rows)));
        else
          upload_raw(raw);
      }
      display_texture = raw_texture_;
      draw_w = raw_tex_width_;
      draw_h = raw_tex_height_;
    }
    const ViewInput input =
        view_panel_.draw(display_texture, draw_w, draw_h, zoom_);
    if (input.pan_dx != 0.0f || input.pan_dy != 0.0f || input.wheel != 0.0f) {
      ProjectionParams params = pipeline_.projection();
      params.yaw_deg -= input.pan_dx * 0.25;
      params.pitch_deg += input.pan_dy * 0.25;
      if (params.pitch_deg > 90.0) params.pitch_deg = 90.0;
      if (params.pitch_deg < -90.0) params.pitch_deg = -90.0;
      zoom_ *= (1.0f + input.wheel * 0.1f);
      if (zoom_ < 1.0f) zoom_ = 1.0f;
      if (zoom_ > 8.0f) zoom_ = 8.0f;
      pipeline_.set_projection(params);
    }

    ImGui::Render();
    int display_w = 0;
    int display_h = 0;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(window);
    if (uploaded && record_timing) {
      pipeline_.record_latency(upload_start_ns, upload_end_ns, now_ns(),
                               rendered_sdk_ns);
    }
  }
}

void App::shutdown() {
  pipeline_.stop();
  if (!initialized_) return;
  initialized_ = false;
  if (texture_ != 0) {
    glDeleteTextures(1, &texture_);
    texture_ = 0;
  }
  if (distortion_texture_ != 0) {
    glDeleteTextures(1, &distortion_texture_);
    distortion_texture_ = 0;
  }
  if (raw_texture_ != 0) {
    glDeleteTextures(1, &raw_texture_);
    raw_texture_ = 0;
  }
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  glfwTerminate();
}

}  // namespace ui
