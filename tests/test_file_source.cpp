#include <gtest/gtest.h>

#include <cstdlib>
#include <string>
#include <unistd.h>

#include "source/file_source.hpp"

namespace {

// Generates a 1-second video-only H.264 fixture with ffmpeg and returns its
// path. Returns an empty string if ffmpeg is unavailable or fails.
std::string make_fixture() {
  const std::string path =
      "/tmp/omni_test_fixture_" + std::to_string(::getpid()) + ".h264";
  const std::string cmd =
      "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=1920x960:rate=30"
      " -t 1 -c:v libx264 -preset ultrafast -pix_fmt yuv420p " + path;
  if (std::system(cmd.c_str()) != 0) {
    return std::string();
  }
  return path;
}

}  // namespace

TEST(FileSource, MissingFileFailsToStart) {
  omni::FileSource source;
  omni::SourceConfig config;
  config.file = "/tmp/omni_does_not_exist.mp4";
  EXPECT_FALSE(source.start(config));
  EXPECT_FALSE(source.info().connected);
  EXPECT_FALSE(source.info().reason.empty());
}

TEST(FileSource, ReadsPacketsFromFixture) {
  const std::string path = make_fixture();
  if (path.empty()) {
    GTEST_SKIP() << "ffmpeg unavailable or fixture generation failed";
  }

  omni::FileSource source;
  omni::SourceConfig config;
  config.file = path;
  ASSERT_TRUE(source.start(config));
  EXPECT_TRUE(source.info().connected);
  EXPECT_EQ(source.info().width, 1920);
  EXPECT_EQ(source.info().height, 960);

  omni::EncodedPacket packet;
  int packets = 0;
  while (packets < 10 && source.pollEncoded(packet)) {
    EXPECT_FALSE(packet.data.empty());
    ++packets;
  }
  EXPECT_GT(packets, 0);
  source.stop();
}

TEST(FileSource, PollAfterStopReturnsFalse) {
  const std::string path = make_fixture();
  if (path.empty()) {
    GTEST_SKIP() << "ffmpeg unavailable or fixture generation failed";
  }

  omni::FileSource source;
  omni::SourceConfig config;
  config.file = path;
  ASSERT_TRUE(source.start(config));
  source.stop();

  omni::EncodedPacket packet;
  EXPECT_FALSE(source.pollEncoded(packet));
}
