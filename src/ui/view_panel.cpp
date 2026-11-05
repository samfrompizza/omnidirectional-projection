#include "ui/view_panel.hpp"

#include <imgui.h>

#include <algorithm>

namespace ui {

const char* view_mode_name(ViewMode mode) {
  switch (mode) {
    case ViewMode::Overlap:
      return "Overlap overlay";
    case ViewMode::Coverage:
      return "Lens coverage (green front / blue rear)";
    case ViewMode::Seam:
      return "Front blend weight";
    case ViewMode::Front:
      return "Front lens";
    case ViewMode::Rear:
      return "Rear lens";
    case ViewMode::Density:
      return "Source sampling area";
    case ViewMode::Raw:
      return "Raw fisheye";
    case ViewMode::Erp:
      return "ERP";
    case ViewMode::DynamicErp:
      return "Dynamic ERP";
    case ViewMode::Distortion:
      return "Distortion map";
  }
  return "ERP";
}

ViewInput collect_view_input() {
  ViewInput input;
  if (ImGui::IsWindowHovered() &&
      ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
    const ImVec2 delta = ImGui::GetIO().MouseDelta;
    input.pan_dx = delta.x;
    input.pan_dy = delta.y;
  }
  if (ImGui::IsWindowHovered()) {
    input.wheel = ImGui::GetIO().MouseWheel;
  }
  return input;
}

ViewInput ViewPanel::draw(GLuint texture, int tex_width, int tex_height,
                          float zoom) {
  const ImGuiViewport* viewport = ImGui::GetMainViewport();
  ImGui::SetNextWindowPos(
      ImVec2(viewport->WorkPos.x + kPanelWidth, viewport->WorkPos.y));
  ImGui::SetNextWindowSize(
      ImVec2(viewport->WorkSize.x - kPanelWidth, viewport->WorkSize.y));
  ImGui::Begin("view", nullptr,
               ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar |
                   ImGuiWindowFlags_NoBringToFrontOnFocus);

  const ImVec2 avail = ImGui::GetContentRegionAvail();
  if (tex_width > 0 && tex_height > 0 && avail.x > 0.0f && avail.y > 0.0f) {
    const float scale = std::min(avail.x / static_cast<float>(tex_width),
                                 avail.y / static_cast<float>(tex_height)) *
                        zoom;
    const ImVec2 size(static_cast<float>(tex_width) * scale,
                      static_cast<float>(tex_height) * scale);
    const ImVec2 cursor = ImGui::GetCursorPos();
    ImGui::SetCursorPos(ImVec2(cursor.x + (avail.x - size.x) * 0.5f,
                               cursor.y + (avail.y - size.y) * 0.5f));
    ImGui::Image(reinterpret_cast<ImTextureID>(static_cast<intptr_t>(texture)),
                 size);
  }

  const ViewInput input = collect_view_input();
  ImGui::End();
  return input;
}

}  // namespace ui
