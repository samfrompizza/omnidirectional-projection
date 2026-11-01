#include "ui/app.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <cstdio>

#include "core/log.hpp"

namespace ui {
namespace {

void glfw_error_callback(int code, const char* description) {
  std::fprintf(stderr, "GLFW error %d: %s\n", code, description);
}

}  // namespace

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

  std::string pipeline_error;
  if (!pipeline_.start(config_, pipeline_error)) {
    log(LogLevel::Warn, "pipeline did not start: " + pipeline_error);
  }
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

void App::draw_control_panel() {
  ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
  ImGui::SetNextWindowSize(ImVec2(320.0f, ImGui::GetIO().DisplaySize.y));
  ImGui::Begin("controls", nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove);

  ImGui::Text("View");
  for (int i = 0; i < kViewModeCount; ++i) {
    const ViewMode mode = static_cast<ViewMode>(i);
    if (ImGui::RadioButton(view_mode_name(mode), view_panel_.mode() == mode)) {
      view_panel_.set_mode(mode);
    }
  }

  ImGui::Separator();
  ImGui::Text("Projection");
  ProjectionParams params = pipeline_.projection();
  bool changed = false;
  // ProjectionParams stores double, but ImGui::SliderFloat takes float*; use a
  // local float scratch and write back only when a value changed.
  float yaw = static_cast<float>(params.yaw_deg);
  float pitch = static_cast<float>(params.pitch_deg);
  float roll = static_cast<float>(params.roll_deg);
  float fov = static_cast<float>(params.fov_deg);
  changed |= ImGui::SliderFloat("yaw", &yaw, -180.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("pitch", &pitch, -90.0f, 90.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("roll", &roll, -180.0f, 180.0f, "%.1f deg");
  changed |= ImGui::SliderFloat("fov", &fov, 10.0f, 180.0f, "%.1f deg");
  if (changed) {
    params.yaw_deg = yaw;
    params.pitch_deg = pitch;
    params.roll_deg = roll;
    params.fov_deg = fov;
    pipeline_.set_projection(params);
  }
  if (ImGui::Button("Reset")) {
    ProjectionParams reset;
    pipeline_.set_projection(reset);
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

  ImGui::End();
}

void App::run() {
  GLFWwindow* window = glfwGetCurrentContext();
  int held_slot = -1;
  while (running_ && glfwWindowShouldClose(window) == GLFW_FALSE) {
    glfwPollEvents();

    Frame frame{};
    int slot = -1;
    if (pipeline_.latest(frame, slot)) {
      if (slot != held_slot) {
        if (held_slot >= 0) {
          pipeline_.release(held_slot);
        }
        held_slot = slot;
      }
      upload_texture(frame);
      pipeline_.mark_consumed();
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();

    draw_control_panel();
    view_panel_.draw(texture_, tex_width_, tex_height_, 1.0f);

    ImGui::Render();
    int display_w = 0;
    int display_h = 0;
    glfwGetFramebufferSize(window, &display_w, &display_h);
    glViewport(0, 0, display_w, display_h);
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(window);
  }
}

void App::shutdown() {
  pipeline_.stop();
  if (texture_ != 0) {
    glDeleteTextures(1, &texture_);
    texture_ = 0;
  }
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext();
  glfwTerminate();
}

}  // namespace ui
