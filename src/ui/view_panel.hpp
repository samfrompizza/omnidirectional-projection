#ifndef OMNI_UI_VIEW_PANEL_HPP_
#define OMNI_UI_VIEW_PANEL_HPP_

#include <GL/gl.h>

namespace ui {

enum class ViewMode {
  Raw = 0,
  Erp = 1,
  DynamicErp = 2,
  Distortion = 3,
  Coverage = 4,
  Seam = 5,
  Front = 6,
  Rear = 7,
  Density = 8,
  Overlap = 9
};

constexpr int kViewModeCount = 10;

// Fixed width of the control panel docked on the left; the view window starts
// immediately to its right.
constexpr float kPanelWidth = 320.0f;

const char* view_mode_name(ViewMode mode);

struct ViewInput {
  float pan_dx = 0.0f;
  float pan_dy = 0.0f;
  float wheel = 0.0f;
};

// Reads drag and wheel deltas for the view window. Must be called while the
// view window is the current ImGui window.
ViewInput collect_view_input();

class ViewPanel {
 public:
  ViewMode mode() const { return mode_; }
  void set_mode(ViewMode mode) { mode_ = mode; }

  // Draws the texture into the remaining window area, letterboxed, and
  // returns the drag/wheel input captured while the view window was current.
  ViewInput draw(GLuint texture, int tex_width, int tex_height, float zoom);

 private:
  ViewMode mode_ = ViewMode::Erp;
};

}  // namespace ui

#endif  // OMNI_UI_VIEW_PANEL_HPP_
