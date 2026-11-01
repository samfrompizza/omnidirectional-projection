#ifndef OMNI_UI_APP_HPP_
#define OMNI_UI_APP_HPP_

#include <GL/gl.h>

#include <string>

#include "app/config.hpp"
#include "app/pipeline.hpp"
#include "core/log.hpp"
#include "ui/view_panel.hpp"

namespace ui {

using omni::AppConfig;
using omni::Frame;
using omni::LogLevel;
using omni::Pipeline;
using omni::ProjectionParams;
using omni::log;

class App {
 public:
  explicit App(const AppConfig& config);
  ~App();

  bool init(std::string& error);
  void run();
  void shutdown();

 private:
  void upload_texture(const Frame& frame);
  void draw_control_panel();

  AppConfig config_;
  Pipeline pipeline_;
  ViewPanel view_panel_;
  GLuint texture_ = 0;
  int tex_width_ = 0;
  int tex_height_ = 0;
  bool running_ = true;
};

}  // namespace ui

#endif  // OMNI_UI_APP_HPP_
