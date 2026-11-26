#include "ui/view_panel.hpp"

#include <imgui.h>

#include <algorithm>

namespace ui {

const char *view_mode_name(ViewMode mode) {
  switch (mode) {
    case ViewMode::PnpMarker:
      return "PnP virtual marker";
    case ViewMode::SdkStitched:
      return "SDK stitched (live)";
    case ViewMode::Perspective:
      return "Perspective virtual camera";
    case ViewMode::Raw:
      return "Raw fisheye";
    case ViewMode::Erp:
      return "ERP";
    case ViewMode::DynamicErp:
      return "Dynamic ERP (manual / IMU)";
    case ViewMode::DynamicErpAruco:
      return "Dynamic ERP (ArUco)";
  }
  return "ERP";
}

ViewInput collect_view_input() {
  ViewInput input;
  if (ImGui::IsItemHovered() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
    const ImVec2 delta = ImGui::GetIO().MouseDelta;
    input.pan_dx = delta.x;
    input.pan_dy = delta.y;
  }
  if (ImGui::IsItemHovered()) {
    input.wheel = ImGui::GetIO().MouseWheel;
  }
  return input;
}

ViewInput ViewPanel::draw(GLuint texture, int tex_width, int tex_height,
                          float zoom) {
  const ImGuiViewport *viewport = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(
      ImVec2(viewport->WorkPos.x + kPanelWidth, viewport->WorkPos.y));
  ImGui::SetNextWindowSize(
      ImVec2(viewport->WorkSize.x - kPanelWidth, viewport->WorkSize.y));
  ImGui::Begin("view", nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                   ImGuiWindowFlags_NoBringToFrontOnFocus |
                   ImGuiWindowFlags_NoScrollWithMouse);

  const ImVec2 avail = ImGui::GetContentRegionAvail();
  ViewInput input;
  if (tex_width > 0 && tex_height > 0 && avail.x > 0.0f && avail.y > 0.0f) {
    const float scale = std::min(avail.x / static_cast<float>(tex_width),
                                 avail.y / static_cast<float>(tex_height)) *
                        zoom;
    const ImVec2 size(static_cast<float>(tex_width) * scale,
                      static_cast<float>(tex_height) * scale);
    const ImVec2 cursor = ImGui::GetCursorPos();
    const float max_x = std::max(0.0f, (size.x - avail.x) * .5f);
    const float max_y = std::max(0.0f, (size.y - avail.y) * .5f);
    pan_x_ = std::clamp(pan_x_, -max_x, max_x);
    pan_y_ = std::clamp(pan_y_, -max_y, max_y);
    ImGui::SetCursorPos(ImVec2(cursor.x + (avail.x - size.x) * 0.5f + pan_x_,
                               cursor.y + (avail.y - size.y) * 0.5f + pan_y_));
    ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<intptr_t>(texture)),
                 size);
    input = collect_view_input();
    input.image_width = size.x;
    input.image_height = size.y;
    if (mode_ != ViewMode::Perspective) {
      pan_x_ = std::clamp(pan_x_ + input.pan_dx, -max_x, max_x);
      pan_y_ = std::clamp(pan_y_ + input.pan_dy, -max_y, max_y);
    }
  }
  ImGui::End();
  return input;
}

}  // namespace ui
