#include "ui/app.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cstdio>

#include "core/log.hpp"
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

App::App(const AppConfig& config) : config_(config) {}

App::~App() { shutdown(); }

bool App::init(std::string& error) {
  glfwSetErrorCallback(glfw_error_callback);
  if (glfwInit() == GLFW_FALSE) {
    error = "glfwInit failed";
    return false;
  }
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
  GLFWwindow* window =
      glfwCreateWindow(1600, 900, "omnidirectional projection", nullptr, nullptr);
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

  std::string pipeline_error;
  if (!pipeline_.start(config_, pipeline_error)) {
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
}

void App::upload_distortion(const cv::Mat& heatmap) {
  if (heatmap.empty()) {
    return;
  }
  cv::Mat u8;
  heatmap.convertTo(u8, CV_8U, 255.0);
  cv::Mat colored;
  cv::applyColorMap(u8, colored, cv::COLORMAP_JET);
  glBindTexture(GL_TEXTURE_2D, distortion_texture_);
  if (colored.cols != dist_tex_width_ || colored.rows != dist_tex_height_) {
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, colored.cols, colored.rows, 0, GL_BGR,
                 GL_UNSIGNED_BYTE, colored.data);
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
}

void App::apply_extrinsics() {
  const double rot[3] = {ext_roll_deg_, ext_pitch_deg_, ext_yaw_deg_};
  const double trans[3] = {ext_tx_, ext_ty_, ext_tz_};
  pipeline_.set_extrinsics(rot, trans);
}

void App::draw_control_panel() {
  ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
  ImGui::SetNextWindowSize(ImVec2(kPanelWidth, ImGui::GetIO().DisplaySize.y));
  ImGui::Begin("controls", nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove);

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
  ControlState state =
      read_controls_from(pipeline_.projection(), view_panel_.mode(), zoom_);
  bool changed = false;
  changed |= ImGui::SliderFloat("yaw", &state.yaw_deg, -180.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("pitch", &state.pitch_deg, -90.0f, 90.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("roll", &state.roll_deg, -180.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("fov", &state.fov_deg, 10.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("zoom", &state.zoom, 1.0f, 8.0f, "%.2fx");
  if (changed || mode_changed) {
    zoom_ = state.zoom;
    ProjectionParams params = pipeline_.projection();
    apply_controls_to(state, params);
    pipeline_.set_projection(params);
  }
  if (ImGui::Button("Reset")) {
    zoom_ = 1.0f;
    pipeline_.set_projection(ProjectionParams{});
  }

  ImGui::Separator();
  ImGui::Text("Extrinsics (rear lens)");
  bool ext_changed = false;
  ext_changed |= ImGui::SliderFloat("rot roll", &ext_roll_deg_, -15.0f, 15.0f, "%.2f deg");
  ext_changed |= ImGui::SliderFloat("rot pitch", &ext_pitch_deg_, -15.0f, 15.0f, "%.2f deg");
  ext_changed |= ImGui::SliderFloat("rot yaw", &ext_yaw_deg_, -15.0f, 15.0f, "%.2f deg");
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
      if (!pipeline_.start(config_, error)) {
        log(LogLevel::Warn, "pipeline did not start: " + error);
      }
    }
  }

  draw_stats(pipeline_.stats());

  ImGui::End();
}

void App::run() {
  GLFWwindow* window = glfwGetCurrentContext();
  int held_slot = -1;
  int64_t upload_start_ns = 0;
  int64_t upload_end_ns = 0;
  int64_t rendered_sdk_ns = 0;
  while (running_ && glfwWindowShouldClose(window) == GLFW_FALSE) {
    glfwPollEvents();

    bool uploaded = false;
    Frame frame{};
    int slot = -1;
    if (pipeline_.latest(frame, slot)) {
      if (slot != held_slot) {
        if (held_slot >= 0) {
          pipeline_.release(held_slot);
        }
        held_slot = slot;
      }
      rendered_sdk_ns = frame.stage_ts_ns[omni::kStageSdk];
      upload_start_ns = now_ns();
      upload_texture(frame);
      upload_end_ns = now_ns();
      pipeline_.mark_consumed();
      uploaded = true;
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    draw_control_panel();
    const ViewMode mode = view_panel_.mode();
    pipeline_.set_raw_view_enabled(mode == ViewMode::Raw);
    GLuint display_texture = texture_;
    int draw_w = tex_width_;
    int draw_h = tex_height_;
    if (pipeline_.running() && mode == ViewMode::Distortion) {
      upload_distortion(pipeline_.distortion());
      display_texture = distortion_texture_;
      draw_w = dist_tex_width_;
      draw_h = dist_tex_height_;
    } else if (pipeline_.running() && mode == ViewMode::Raw) {
      cv::Mat raw;
      if (pipeline_.latest_raw(raw)) {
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
    if (uploaded) {
      pipeline_.record_latency(upload_start_ns, upload_end_ns, now_ns(),
                               rendered_sdk_ns);
    }
  }
}

void App::shutdown() {
  pipeline_.stop();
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
