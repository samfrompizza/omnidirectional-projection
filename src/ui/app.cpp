#include "ui/app.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <opencv2/aruco.hpp>
#include <opencv2/imgproc.hpp>

#include "core/log.hpp"
#include "detect/aruco.hpp"
#include "geometry/coordinates.hpp"
#include "project/perspective_view.hpp"
#include "ui/stats_panel.hpp"

namespace ui {
namespace {

void glfw_error_callback(int code, const char *description) {
  std::fprintf(stderr, "GLFW error %d: %s\n", code, description);
}

int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

bool slider_number(const char *label, float *value, float low, float high,
                   const char *format) {
  ImGui::PushID(label);
  ImGui::TextUnformatted(label);
  ImGui::SetNextItemWidth(170);
  bool changed = ImGui::SliderFloat("##slider", value, low, high, format);
  ImGui::SameLine();
  ImGui::SetNextItemWidth(90);
  changed |= ImGui::InputFloat("##number", value, 0, 0, "%.3f");
  if (changed)
    *value = std::isfinite(*value) ? std::clamp(*value, low, high) : low;
  ImGui::PopID();
  return changed;
}
constexpr const char *view_keys[] = {
    "raw", "erp", "dynamic_erp", "pnp_marker", "sdk_stitched", "perspective",
    "dynamic_erp_aruco"};
static_assert(sizeof(view_keys) / sizeof(*view_keys) == kViewModeCount);
}  // namespace

void apply_camera_input(const ViewInput &input, ProjectionParams &p,
                        double &hfov) {
  const double focal = std::max(1.0f, input.image_width) /
                       (2 * std::tan(hfov * omni::kPi / 360));
  p.yaw_deg = std::remainder(
      p.yaw_deg - std::atan(input.pan_dx / focal) * 180 / omni::kPi, 360.0);
  p.pitch_deg = std::clamp(
      p.pitch_deg + std::atan(input.pan_dy / focal) * 180 / omni::kPi, -90.0,
      90.0);
  hfov = std::clamp(hfov * std::exp(-input.wheel * .1), 5.0, 170.0);
}

ControlState read_controls_from(const ProjectionParams &params, ViewMode mode,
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

void apply_controls_to(const ControlState &state, ProjectionParams &params) {
  params.yaw_deg = state.yaw_deg;
  params.pitch_deg = state.pitch_deg;
  params.roll_deg = state.roll_deg;
  params.fov_deg = state.fov_deg;
  if (state.mode == ViewMode::DynamicErpAruco) {
    params.type = ProjectionType::DynamicErpAruco;
  } else if (state.mode == ViewMode::DynamicErp) {
    params.type = ProjectionType::DynamicErp;
  } else if (state.mode == ViewMode::Erp ||
             state.mode == ViewMode::Perspective ||
             params.type == ProjectionType::DynamicErpAruco) {
    params.type = ProjectionType::Erp;
    if (state.mode == ViewMode::Perspective) params.fov_deg = 180;
  }
}

App::App(const AppConfig &config) : config_(config) {
  std::snprintf(file_path_, sizeof(file_path_), "%s",
                config.source.file.c_str());
  file_source_ = !config.source.file.empty();
  zoom_ = config.zoom;
  for (int i = 0; i < kViewModeCount; ++i)
    if (config.view == view_keys[i])
      view_panel_.set_mode(static_cast<ViewMode>(i));
  if (view_panel_.mode() == ViewMode::Perspective) {
    config_.projection.type = ProjectionType::Erp;
    config_.projection.fov_deg = 180;
  }
}

App::~App() { shutdown(); }

bool App::init(std::string &error) {
  glfwSetErrorCallback(glfw_error_callback);
  if (glfwInit() == GLFW_FALSE) {
    error = "glfwInit failed";
    return false;
  }
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
  GLFWwindow *window = glfwCreateWindow(1600, 900, "omnidirectional projection",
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

void App::upload_texture(const Frame &frame) {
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

void App::upload_raw(const cv::Mat &frame) {
  if (frame.empty()) {
    return;
  }
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  // A cropped lens can retain its parent's stride; clone when the byte stride
  // cannot be represented by OpenGL's row-length-in-pixels setting.
  const cv::Mat pixels = frame.step % 3 ? frame.clone() : frame;
  glPixelStorei(GL_UNPACK_ROW_LENGTH, static_cast<int>(pixels.step / 3));
  glBindTexture(GL_TEXTURE_2D, raw_texture_);
  if (frame.cols != raw_tex_width_ || frame.rows != raw_tex_height_) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, frame.cols, frame.rows, 0, GL_BGR,
                 GL_UNSIGNED_BYTE, pixels.data);
    raw_tex_width_ = frame.cols;
    raw_tex_height_ = frame.rows;
  } else {
    glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, frame.cols, frame.rows, GL_BGR,
                    GL_UNSIGNED_BYTE, pixels.data);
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
    const char *resolutions[] = {"1920x960", "2240x1120", "2560x1280",
                                 "3840x1920"};
    int selected = 0;
    for (int i = 0; i < 4; ++i)
      if (config_.source.resolution == resolutions[i]) selected = i;
    if (ImGui::Combo("resolution", &selected, resolutions, 4))
      config_.source.resolution = resolutions[selected];
    if (!file_source_) {
      ImGui::Checkbox("Enable SDK stitching", &config_.source.sdk_stitch);
      if (config_.source.sdk_stitch) {
        ImGui::InputInt("SDK width (2:1)", &config_.source.sdk_width);
        config_.source.sdk_height = config_.source.sdk_width / 2;
      }
    }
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
  ImGui::Text("Source: %s", pipeline_.running() ? "running" : "stopped");
  if (ImGui::Button(pipeline_.running() ? "Stop" : "Start")) {
    if (pipeline_.running()) {
      pipeline_.stop();
    } else {
      projected_image_.release();
      projected_metadata_ = {};
      detections_.clear();
      std::string error;
      if (file_source_) config_.source.sdk_stitch = false;
      notice_.clear();
      config_.source.file =
          file_source_ ? std::string(file_path_) : std::string();
      apply_controls_to(read_controls_from(config_.projection, view_panel_.mode(), zoom_),
                        config_.projection);
      config_.view = view_keys[static_cast<int>(view_panel_.mode())];
      if (file_source_ && config_.source.file.empty()) {
        notice_ = "Enter a video file path";
      } else if (!pipeline_.start(config_, error)) {
        notice_ = error;
        log(LogLevel::Warn, "pipeline did not start: " + error);
      }
    }
  }

  ImGui::InputText("profile", profile_path_, sizeof(profile_path_));
  if (!pipeline_.running() && ImGui::Button("Load profile")) {
    AppConfig loaded;
    std::string error;
    if (omni::load_config(profile_path_, loaded, error)) {
      config_ = loaded;
      for (int i = 0; i < kViewModeCount; ++i)
        if (config_.view == view_keys[i])
          view_panel_.set_mode(static_cast<ViewMode>(i));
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
    if (pipeline_.running()) {
      config_.projection = pipeline_.projection();
      const auto st = pipeline_.stats().stabilization;
      if (config_.stabilization.enabled && st.calibration.calibrated)
        config_.stabilization = st.calibration;
    }
    config_.source.file =
        file_source_ ? std::string(file_path_) : std::string();
    config_.zoom = zoom_;
    if (file_source_) config_.source.sdk_stitch = false;
    config_.view = view_keys[static_cast<int>(view_panel_.mode())];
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
  int selected_mode = static_cast<int>(view_panel_.mode());
  if (ImGui::BeginCombo("##view mode", view_mode_name(view_panel_.mode()))) {
    for (int i = 0; i < kViewModeCount; ++i) {
      const auto mode = static_cast<ViewMode>(i);
      ImGui::BeginDisabled(mode == ViewMode::DynamicErpAruco && config_.stabilization.enabled);
      if (ImGui::Selectable(view_mode_name(mode), selected_mode == i))
        view_panel_.set_mode(mode);
      ImGui::EndDisabled();
    }
    ImGui::EndCombo();
  }
  const bool mode_changed = (view_panel_.mode() != mode_before);

  ImGui::Separator();
  ImGui::Text("IMU stabilization");
  if (!pipeline_.running()) {
    ImGui::BeginDisabled(view_panel_.mode() == ViewMode::DynamicErpAruco);
    if (ImGui::Checkbox("Enable IMU stabilization", &config_.stabilization.enabled) && config_.stabilization.enabled) {
      view_panel_.set_mode(ViewMode::DynamicErp);
      config_.projection.type = ProjectionType::DynamicErp;
      config_.view = "dynamic_erp";
    }
    ImGui::EndDisabled();
  } else ImGui::TextUnformatted(config_.stabilization.enabled ? "Enabled (change while stopped)" : "Off (enable while stopped)");
  if (config_.stabilization.enabled) {
    float smoothing = config_.stabilization.smoothing_s;
    bool options_changed = slider_number("Smoothing seconds", &smoothing, .05f, 3.f, "%.2f s");
    options_changed |= ImGui::Checkbox("Correct from background", &config_.stabilization.visual_correction);
    config_.stabilization.smoothing_s = smoothing;
    if (options_changed && pipeline_.running())
      pipeline_.set_stabilization_options(config_.stabilization.visual_correction, smoothing);
    const auto st = pipeline_.stats().stabilization;
    ImGui::TextWrapped("%s", pipeline_.running() ? st.state.c_str() : "Start camera; first hold still, then rotate about three axes.");
    if (pipeline_.running()) {
      ImGui::Text("IMU %.0f Hz / age %.1f ms", st.imu_hz, st.age_ms);
      ImGui::Text("Background %zu / error %.2f deg", st.visual_inliers, st.visual_error_deg);
      ImGui::Text("Estimator %.1f ms / gaps %zu", st.processing_ms, st.gaps);
      if (st.calibration.calibrated)
        ImGui::Text("Video-IMU offset %.1f ms", st.calibration.time_offset_ns * 1e-6);
      if (ImGui::Button("Recalibrate IMU")) {
        config_.stabilization.calibrated = false;
        pipeline_.recalibrate_stabilization();
      }
    }
    if (file_source_) ImGui::TextWrapped("Requires live CameraSDK IMU; ordinary videos have no sensor stream.");
    if (view_panel_.mode() != ViewMode::DynamicErp)
      ImGui::TextWrapped("Select Dynamic ERP to view compensation. SDK panorama is independent.");
  }
  ImGui::Separator();
  ImGui::Text("Projection");
  ControlState state = read_controls_from(
      pipeline_.running() ? pipeline_.projection() : config_.projection,
      view_panel_.mode(), zoom_);
  const bool perspective = view_panel_.mode() == ViewMode::Perspective;
  if (perspective) state.fov_deg = config_.virtual_hfov;
  bool changed = false;
  const bool automatic = view_panel_.mode() == ViewMode::DynamicErpAruco;
  ImGui::BeginDisabled(automatic && pipeline_.running());
  changed |= slider_number("yaw", &state.yaw_deg, -180, 180, "%.1f deg");
  changed |= slider_number("pitch", &state.pitch_deg, -90, 90, "%.1f deg");
  changed |= slider_number("roll", &state.roll_deg, -180, 180, "%.1f deg");
  ImGui::EndDisabled();
  changed |= slider_number(perspective ? "Horizontal FOV" : "ERP vertical FOV",
                           &state.fov_deg, perspective ? 5 : 10,
                           perspective ? 170 : 180, "%.1f deg");
  if (!perspective)
    changed |= slider_number("Image zoom", &state.zoom, 1, 8, "%.2fx");
  ImGui::TextWrapped(perspective ? "Drag image: look around. Wheel: change FOV."
                                 : "Wheel: zoom image. Drag: move zoomed "
                                   "image. Yaw/pitch rotate Dynamic ERP.");
  if (changed || mode_changed) {
    zoom_ = state.zoom;
    if (perspective) config_.virtual_hfov = state.fov_deg;
    ProjectionParams params =
        pipeline_.running() ? pipeline_.projection() : config_.projection;
    apply_controls_to(state, params);
    config_.projection = params;
    config_.view = view_keys[static_cast<int>(view_panel_.mode())];
    if (pipeline_.running()) pipeline_.set_projection(params);
  }
  if (ImGui::Button("Reset")) {
    zoom_ = 1.0f;
    config_.virtual_hfov = 90;
    view_panel_.reset_pan();
    auto reset =
        pipeline_.running() ? pipeline_.projection() : config_.projection;
    reset.yaw_deg = reset.pitch_deg = reset.roll_deg = 0;
    reset.fov_deg = 180;
    config_.projection = reset;
    if (pipeline_.running()) pipeline_.set_projection(reset);
    if (automatic && pipeline_.running()) pipeline_.reset_dynamic_erp_target();
  }

  ImGui::Separator();
  if (ImGui::CollapsingHeader("Rear lens correction")) {
    ImGui::Text("roll Z / pitch X / yaw Y");
    ImGui::TextWrapped("Translation is metadata; no depth compensation.");
    bool ext_changed = false;
    ext_changed |=
        slider_number("rot roll", &ext_roll_deg_, -15.0f, 15.0f, "%.2f deg");
    ext_changed |=
        slider_number("rot pitch", &ext_pitch_deg_, -15.0f, 15.0f, "%.2f deg");
    ext_changed |=
        slider_number("rot yaw", &ext_yaw_deg_, -15.0f, 15.0f, "%.2f deg");
    ext_changed |= slider_number("tx", &ext_tx_, -0.10f, 0.10f, "%.4f m");
    ext_changed |= slider_number("ty", &ext_ty_, -0.10f, 0.10f, "%.4f m");
    ext_changed |= slider_number("tz", &ext_tz_, -0.30f, 0.05f, "%.4f m");
    if (ext_changed) {
      apply_extrinsics();
    }
    if (ImGui::Button("Zero extrinsics")) {
      ext_roll_deg_ = ext_pitch_deg_ = ext_yaw_deg_ = 0.0f;
      ext_tx_ = ext_ty_ = ext_tz_ = 0.0f;
      apply_extrinsics();
    }

    ImGui::Separator();
  }

  if (view_panel_.mode() == ViewMode::SdkStitched) {
    ImGui::TextWrapped(
        "MediaSDK DYNAMICSTITCH, FlowState off. Original SDK "
        "panorama; projection controls do not modify it.");
    if (file_source_)
      ImGui::TextWrapped(
          "Live stitching needs a camera. Stop and deselect File source.");
    else if (!config_.source.sdk_stitch)
      ImGui::TextWrapped("Stop, enable SDK stitching above, then Start.");
  }
  if (ImGui::Checkbox("ArUco overlay (6x6_250)", &detect_enabled_))
    detection_dirty_ = true;
  if (automatic) {
    ImGui::TextUnformatted("Target ID (-1 = largest, then lock)");
    if (ImGui::InputInt("##tracking id", &config_.dynamic_erp.target_id)) {
      config_.dynamic_erp.target_id = std::clamp(config_.dynamic_erp.target_id, -1, 249);
      if (pipeline_.running()) pipeline_.set_dynamic_erp_options(config_.dynamic_erp);
    }
    if (ImGui::Button("Reset target") && pipeline_.running())
      pipeline_.reset_dynamic_erp_target();
    ImGui::TextWrapped("Angles set the initial view while stopped. Detection stays on without overlay.");
    const auto analysis = projected_metadata_.dynamic_erp;
    if (analysis && pipeline_.running()) {
      ImGui::Text("%s / target ID %d", analysis->state.c_str(), analysis->target_id);
      ImGui::Text("Protected lens: %s", analysis->selected_lens == 0 ? "front" :
                  analysis->selected_lens == 1 ? "rear" : "none");
      if (analysis->protection_requested && analysis->selected_lens < 0)
        ImGui::TextWrapped("Seam unavoidable: no lens covers the entire target region.");
      else if (!analysis->protection_requested)
        ImGui::TextUnformatted("Seam protection: waiting for observation");
    }
  }
  if (view_panel_.mode() == ViewMode::PnpMarker) {
    ImGui::TextUnformatted("Marker ID (-1 = first)");
    ImGui::SetNextItemWidth(150);
    if (ImGui::InputInt("##marker id", &marker_id_))
      marker_id_ = std::max(-1, marker_id_);
    ImGui::Checkbox("Show PnP corner numbers", &marker_corners_);
    for (const auto &d : detections_) {
      if (marker_id_ >= 0 && marker_id_ != d.id) continue;
      if (d.virtual_camera.valid)
        for (int i = 0; i < 4; ++i)
          ImGui::Text("corner %d: %.6f, %.6f", i,
                      d.virtual_camera.normalized[i].x,
                      d.virtual_camera.normalized[i].y);
      break;
    }
    ImGui::TextWrapped(
        "Tangent camera used by IPPE: only the marker with a "
        "small margin. PnP receives 4 normalized corners, K = "
        "identity; it does not receive an image.");
  }
  ImGui::TextUnformatted("Measured marker side (m)");
  ImGui::SetNextItemWidth(150);
  if (automatic) {
    double side = config_.dynamic_erp.side_m;
    if (ImGui::InputDouble("##tracking side", &side, .01, .1, "%.4f") &&
        std::isfinite(side) && side > 0) {
      config_.dynamic_erp.side_m = side;
      if (pipeline_.running()) pipeline_.set_dynamic_erp_options(config_.dynamic_erp);
    }
  } else if (ImGui::InputFloat("##marker side", &marker_side_, 0.01f, 0.1f, "%.4f"))
      detection_dirty_ = true;
  if (!detection_status_.empty())
    ImGui::TextWrapped("%s", detection_status_.c_str());
  draw_stats(pipeline_.stats());

  ImGui::End();
}

void App::run() {
  GLFWwindow *window = glfwGetCurrentContext();
  ViewMode last_mode = view_panel_.mode();
  cv::Mat derived;
  bool derived_dirty = true;
  int previous_marker_id = marker_id_;
  bool previous_corners = marker_corners_;
  double previous_side = marker_side_;
  omni::ProjectionParams last_view;
  double last_hfov = -1;
  while (running_ && glfwWindowShouldClose(window) == GLFW_FALSE) {
    glfwPollEvents();
    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
    if (!ImGui::GetIO().WantTextInput && !ImGui::GetIO().WantCaptureKeyboard) {
      for (int i = 0; i < 4; ++i) {
        if (ImGui::IsKeyPressed(static_cast<ImGuiKey>(ImGuiKey_1 + i), false)) {
          view_panel_.set_mode(static_cast<ViewMode>(i));
          auto params =
              pipeline_.running() ? pipeline_.projection() : config_.projection;
          apply_controls_to(
              read_controls_from(params, view_panel_.mode(), zoom_), params);
          config_.projection = params;
          if (pipeline_.running()) pipeline_.set_projection(params);
        }
      }
    }
    draw_control_panel();
    const ViewMode mode = view_panel_.mode();
    if (last_mode != mode) {
      derived.release();
      derived_dirty = true;
      detection_dirty_ = true;
      detections_.clear();
      detection_status_.clear();
      last_mode = mode;
    }
    pipeline_.set_raw_view_enabled(mode == ViewMode::Raw);

    bool uploaded = false, record_timing = false;
    int64_t upload_start = 0, upload_end = 0, sdk_ns = 0;
    if (auto lease = pipeline_.latest()) {
      const Frame &frame = lease.frame();
      projected_image_ =
          cv::Mat(frame.height, frame.width, CV_8UC3, frame.data, frame.stride)
              .clone();
      projected_metadata_ = frame;
      projected_metadata_.data = nullptr;
      record_timing = !frame.reprojected;
      sdk_ns = frame.stage_ts_ns[omni::kStageSdk];
      detection_dirty_ = derived_dirty = true;
      upload_start = now_ns();
      upload_texture(frame);
      upload_end = now_ns();
      uploaded = true;
    }
    const bool automatic = mode == ViewMode::DynamicErpAruco;
    if (automatic && detection_dirty_) {
      const auto &analysis = projected_metadata_.dynamic_erp;
      detections_ = analysis ? analysis->detections : std::vector<omni::MarkerDetection>{};
      detection_status_ = analysis ? analysis->state + ", IDs " +
          std::to_string(analysis->detections.size()) : "Waiting for automatic ERP frame";
      for (const auto &d : detections_)
        detection_status_ +=
            " | " + std::to_string(d.id) + ": " +
            (d.pose_valid ? std::to_string(d.distance_m) + " m" : d.reason);
      detection_dirty_ = false;
    }
    const bool need_detection = !automatic && (detect_enabled_ || mode == ViewMode::PnpMarker);
    if (!projected_image_.empty() && need_detection && detection_dirty_) {
      detections_.clear();
      if (std::isfinite(marker_side_) && marker_side_ > 0) {
        const auto &f = projected_metadata_;
        insta360_geometry::EquirectangularCamera camera(
            f.width, f.height, f.view_fov,
            f.camera_from_view);
        int64_t time = 0;
        detections_ =
            omni::detect_markers(projected_image_, camera,
                                 cv::aruco::DICT_6X6_250, marker_side_, time);
        detection_status_ = "frame " + std::to_string(f.source_index) +
                            ", IDs " + std::to_string(detections_.size());
        for (const auto &d : detections_)
          detection_status_ +=
              " | " + std::to_string(d.id) + ": " +
              (d.pose_valid ? std::to_string(d.distance_m) + " m" : d.reason);
      } else
        detection_status_ = "Enter a finite positive marker side";
      detection_dirty_ = false;
      derived_dirty = true;
    }
    GLuint display_texture = texture_;
    int draw_w = projected_image_.empty() ? 0 : tex_width_;
    int draw_h = projected_image_.empty() ? 0 : tex_height_;
    std::string view_message;
    cv::Mat raw;
    if (mode == ViewMode::Raw) {
      pipeline_.latest_raw(raw);
    } else if (mode == ViewMode::SdkStitched) {
      int64_t timestamp = 0;
      if (pipeline_.running() &&
          pipeline_.latest_stitched(raw, timestamp, view_message))
        view_message = "MediaSDK panorama " + std::to_string(raw.cols) + " x " +
                       std::to_string(raw.rows) + ", timestamp " +
                       std::to_string(timestamp) + " us";
      else if (view_message.empty())
        view_message = pipeline_.running()
                           ? "Waiting for MediaSDK frames..."
                           : "Start the camera with SDK stitching enabled";
    } else if (mode == ViewMode::PnpMarker || mode == ViewMode::Perspective) {
      auto params =
          pipeline_.running() ? pipeline_.projection() : config_.projection;
      if (params.yaw_deg != last_view.yaw_deg ||
          params.pitch_deg != last_view.pitch_deg ||
          params.roll_deg != last_view.roll_deg ||
          config_.virtual_hfov != last_hfov ||
          previous_marker_id != marker_id_ ||
          previous_corners != marker_corners_ || previous_side != marker_side_)
        derived_dirty = true;
      if (derived_dirty) {
        derived.release();
        if (!projected_image_.empty()) {
          const auto &f = projected_metadata_;
          insta360_geometry::EquirectangularCamera camera(
              f.width, f.height, f.view_fov,
              f.camera_from_view);
          if (mode == ViewMode::Perspective)
            derived = omni::render_perspective(
                projected_image_, camera, params.yaw_deg, params.pitch_deg,
                params.roll_deg, config_.virtual_hfov);
          else {
            for (const auto &d : detections_)
              if (marker_id_ < 0 || marker_id_ == d.id) {
                derived = omni::render_virtual_marker(projected_image_, camera,
                                                      d.virtual_camera,
                                                      marker_corners_);
                break;
              }
          }
        }
        last_view = params;
        last_hfov = config_.virtual_hfov;
        previous_marker_id = marker_id_;
        previous_corners = marker_corners_;
        previous_side = marker_side_;
        derived_dirty = false;
      }
      raw = derived;
      if (mode == ViewMode::PnpMarker) {
        view_message = "Marker not found in the current ERP";
        for (const auto &d : detections_)
          if (marker_id_ < 0 || marker_id_ == d.id) {
            view_message = "Marker " + std::to_string(d.id) + ": " + d.reason +
                           " | tangent camera, four normalized corners, K = I";
            break;
          }
      }
    } else if (detect_enabled_ && !projected_image_.empty()) {
      raw = projected_image_.clone();
      for (const auto &d : detections_)
        for (int i = 0; i < 4; ++i)
          cv::line(raw, d.corners[i], d.corners[(i + 1) % 4],
                   cv::Scalar(0, 255, 0), 2);
    }
    const bool uses_raw_texture =
        mode != ViewMode::Erp && mode != ViewMode::DynamicErp &&
        mode != ViewMode::DynamicErpAruco;
    if (uses_raw_texture || (detect_enabled_ && !raw.empty())) {
      upload_raw(raw);
      display_texture = raw_texture_;
      draw_w = raw.empty() ? 0 : raw_tex_width_;
      draw_h = raw.empty() ? 0 : raw_tex_height_;
    }
    const ViewInput input =
        view_panel_.draw(display_texture, draw_w, draw_h,
                         mode == ViewMode::Perspective ? 1 : zoom_);
    if (input.pan_dx != 0 || input.pan_dy != 0 || input.wheel != 0) {
      if (mode == ViewMode::Perspective) {
        auto params =
            pipeline_.running() ? pipeline_.projection() : config_.projection;
        apply_camera_input(input, params, config_.virtual_hfov);
        config_.projection = params;
        if (pipeline_.running()) pipeline_.set_projection(params);
        derived_dirty = true;
      } else
        zoom_ = std::clamp(zoom_ * std::exp(input.wheel * .1f), 1.0f, 8.0f);
    }
    if (!view_message.empty()) {
      ImGui::SetNextWindowPos(ImVec2(kPanelWidth + 20, 16));
      ImGui::SetNextWindowBgAlpha(.85f);
      ImGui::Begin("View status", nullptr,
                   ImGuiWindowFlags_AlwaysAutoResize |
                       ImGuiWindowFlags_NoDecoration |
                       ImGuiWindowFlags_NoInputs);
      ImGui::TextUnformatted(view_message.c_str());
      ImGui::End();
    }
    ImGui::Render();
    int display_w = 0, display_h = 0;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(.1f, .1f, .1f, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(window);
    if (uploaded && record_timing)
      pipeline_.record_latency(upload_start, upload_end, now_ns(), sdk_ns);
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
