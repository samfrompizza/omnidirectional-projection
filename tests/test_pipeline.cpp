#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <set>
#include <thread>

#include "app/pipeline.hpp"
#include "app/video_file.hpp"
namespace {
std::string fixture() {
  cv::setNumThreads(1);
  std::string p = "/tmp/omni_pipeline_loop.mp4";
  if (std::system(
          ("ffmpeg -y -loglevel error -f lavfi -i testsrc=size=320x160:rate=30 "
           "-frames:v 6 -c:v libx264 -bf 2 -pix_fmt yuv420p " +
           p)
              .c_str()))
    return {};
  return p;
}
omni::AppConfig config(const std::string& path) {
  omni::AppConfig c;
  c.source.file = path;
  c.prefer_hw = false;
  c.projection.out_width = 128;
  c.projection.out_height = 64;
  return c;
}
omni::FrameLease next(omni::Pipeline& p) {
  for (int i = 0; i < 5000; ++i) {
    auto f = p.latest();
    if (f) return f;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return {};
}
}  // namespace
TEST(Pipeline, PublishesDistinctFramesAndSurvivesRestartWithOutstandingLease) {
  auto file = fixture();
  ASSERT_FALSE(file.empty());
  auto c = config(file);
  c.source.loop = false;
  omni::Pipeline p;
  std::string error;
  ASSERT_TRUE(p.start(c, error)) << error;
  auto held = next(p);
  ASSERT_TRUE(held);
  auto session = held.frame().session;
  uint8_t pixel = held.frame().data[0];
  std::set<uint64_t> ids{held.frame().source_index};
  for (int i = 0; i < 2000; ++i) {
    auto f = p.latest();
    if (f) {
      EXPECT_TRUE(ids.insert(f.frame().source_index).second);
    }
    if (!p.running()) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  p.stop();
  ASSERT_GE(ids.size(), 2u);
  ASSERT_TRUE(p.start(c, error));
  auto fresh = next(p);
  ASSERT_TRUE(fresh);
  EXPECT_NE(session, fresh.frame().session);
  EXPECT_EQ(held.frame().data[0], pixel);
  p.stop();
  p.stop();
}
TEST(Pipeline, TenLoopsKeepFrameAndCycleIdentity) {
  auto file = fixture();
  ASSERT_FALSE(file.empty());
  auto c = config(file);
  omni::Pipeline p;
  std::string error;
  ASSERT_TRUE(p.start(c, error)) << error;
  std::set<std::pair<uint64_t, uint64_t>> seen;
  std::set<uint64_t> starts, ends, cycles;
  std::pair<uint64_t, uint64_t> previous{0, 0};
  bool first = true;
  const int64_t deadline = omni::monotonic_ns() + 10000000000LL;
  while (omni::monotonic_ns() < deadline) {
    auto f = p.latest();
    if (f) {
      auto& x = f.frame();
      EXPECT_TRUE(seen.insert({x.cycle, x.source_index}).second);
      auto identity = std::make_pair(x.cycle, x.source_index);
      if (!first) {
        EXPECT_GT(identity, previous);
      }
      first = false;
      previous = identity;
      cycles.insert(x.cycle);
      if (x.source_index == 0) starts.insert(x.cycle);
      if (x.source_index == 5) ends.insert(x.cycle);
      if (x.cycle >= 9 && x.source_index == 5) break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  EXPECT_GE(p.stats().decoded, 60u);
  p.stop();
  for (uint64_t i = 0; i < 10; ++i) {
    EXPECT_TRUE(cycles.count(i)) << i;
  }
  // Realtime may replace the startup result while the first map is built.
  // Exact no-drop frame counts are tested by the offline reader instead.
  EXPECT_TRUE(starts.count(9));
  EXPECT_TRUE(ends.count(9));
}
TEST(Pipeline, PauseAndStepPublishOneNewFrame) {
  auto c = config(fixture());
  omni::Pipeline p;
  std::string error;
  ASSERT_TRUE(p.start(c, error));
  ASSERT_TRUE(next(p));
  p.set_paused(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  p.latest();
  EXPECT_FALSE(p.latest());
  p.step();
  auto f = next(p);
  ASSERT_TRUE(f);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_FALSE(p.latest());
  p.stop();
}
TEST(Pipeline, MissingFileFailsAndStopIsIdempotent) {
  omni::Pipeline p;
  std::string e;
  EXPECT_FALSE(p.start(config("/tmp/no_omni_video.mp4"), e));
  EXPECT_FALSE(e.empty());
  p.stop();
  p.stop();
}
TEST(Pipeline, SlowConsumerDoesNotModifyHeldPixels) {
  auto c = config(fixture());
  omni::Pipeline p;
  std::string e;
  ASSERT_TRUE(p.start(c, e));
  auto held = next(p);
  ASSERT_TRUE(held);
  auto& f = held.frame();
  std::vector<uint8_t> copy(f.data, f.data + f.stride * f.height);
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  EXPECT_TRUE(std::equal(copy.begin(), copy.end(), f.data));
  EXPECT_GT(p.stats().dropped_frames, 0u);
  p.stop();
}

TEST(Pipeline, PausedFrameCanBeReprojectedWithoutAdvancingInput) {
  auto c = config(fixture());
  omni::Pipeline p;
  std::string error;
  ASSERT_TRUE(p.start(c, error));
  ASSERT_TRUE(next(p));
  p.set_paused(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  p.latest();
  p.step();
  auto before = next(p);
  ASSERT_TRUE(before);
  auto params = p.projection();
  params.type = omni::ProjectionType::DynamicErp;
  params.yaw_deg = 45;
  p.set_projection(params);
  auto after = next(p);
  ASSERT_TRUE(after);
  EXPECT_EQ(before.frame().source_index, after.frame().source_index);
  EXPECT_GT(after.frame().params_version, before.frame().params_version);
  EXPECT_EQ(after.frame().view_yaw, 45);
  p.stop();
}
