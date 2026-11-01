#include <gtest/gtest.h>

#include <cstdlib>
#include <string>

#include "app/pipeline.hpp"

namespace {

std::string make_fixture() {
  const std::string path = "/tmp/omni_pipeline_fixture.h264";
  const std::string cmd =
      "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=1920x960:rate=30"
      " -t 2 -c:v libx264 -preset ultrafast -pix_fmt yuv420p " + path;
  if (std::system(cmd.c_str()) != 0) {
    return std::string();
  }
  return path;
}

omni::AppConfig make_config(const std::string& file) {
  omni::AppConfig config;
  config.source.file = file;
  config.prefer_hw = false;
  config.rig.front = insta360_geometry::LensParams{480.0, 480.0, 480.0, 480.0};
  config.rig.rear = insta360_geometry::LensParams{480.0, 480.0, 480.0, 480.0};
  config.rig.half_width = 960;
  config.rig.half_height = 960;
  config.projection.out_width = 1920;
  config.projection.out_height = 960;
  return config;
}

}  // namespace

TEST(Pipeline, ProcessesFileEndToEnd) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty()) << "ffmpeg fixture generation failed";

  omni::Pipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.start(make_config(path), error)) << error;

  int frames = 0;
  for (int attempt = 0; attempt < 400 && frames < 10; ++attempt) {
    omni::Frame frame;
    int slot = -1;
    if (pipeline.latest(frame, slot)) {
      EXPECT_EQ(frame.width, 1920);
      EXPECT_EQ(frame.height, 960);
      EXPECT_NE(frame.data, nullptr);
      pipeline.release(slot);
      ++frames;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  EXPECT_GT(frames, 0);
  const omni::PipelineStats stats = pipeline.stats();
  EXPECT_GT(stats.fps, 0.0);
  pipeline.stop();
}

TEST(Pipeline, StartFailsOnMissingFile) {
  omni::Pipeline pipeline;
  std::string error;
  EXPECT_FALSE(pipeline.start(make_config("/tmp/omni_no_such_file.mp4"), error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(pipeline.running());
}

TEST(Pipeline, ProjectionParamsCanBeChangedWhileRunning) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty());

  omni::Pipeline pipeline;
  std::string error;
  ASSERT_TRUE(pipeline.start(make_config(path), error)) << error;

  omni::ProjectionParams params = pipeline.projection();
  params.type = omni::ProjectionType::DynamicErp;
  params.yaw_deg = 45.0;
  pipeline.set_projection(params);

  EXPECT_EQ(pipeline.projection().type, omni::ProjectionType::DynamicErp);
  EXPECT_DOUBLE_EQ(pipeline.projection().yaw_deg, 45.0);
  pipeline.stop();
}

TEST(Pipeline, StopIsIdempotent) {
  omni::Pipeline pipeline;
  pipeline.stop();
  pipeline.stop();
  EXPECT_FALSE(pipeline.running());
}
