#include <gtest/gtest.h>

#include <cstdlib>
#include <string>

#include "core/frame_pool.hpp"
#include "decode/ffmpeg_decoder.hpp"
#include "source/file_source.hpp"

namespace {

std::string make_fixture() {
  const std::string path = "/tmp/omni_decoder_fixture.h264";
  const std::string cmd =
      "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=1920x960:rate=30"
      " -t 1 -c:v libx264 -preset ultrafast -pix_fmt yuv420p " + path;
  if (std::system(cmd.c_str()) != 0) {
    return std::string();
  }
  return path;
}

}  // namespace

TEST(FfmpegDecoder, DecodesFixtureToBgrFrames) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty()) << "ffmpeg fixture generation failed";

  omni::FileSource source;
  omni::SourceConfig config;
  config.file = path;
  ASSERT_TRUE(source.start(config));

  omni::FfmpegDecoder decoder;
  ASSERT_TRUE(decoder.open(source.info().h265, /*prefer_hw=*/true));

  omni::FramePool pool(4, source.info().width, source.info().height,
                       omni::PixelFormat::BGR24);

  omni::EncodedPacket packet;
  int decoded = 0;
  while (decoded < 5 && source.pollEncoded(packet)) {
    const int slot = pool.acquire();
    ASSERT_GE(slot, 0);
    omni::Frame& frame = pool.at(slot);
    if (decoder.decode(packet, frame)) {
      EXPECT_EQ(frame.width, 1920);
      EXPECT_EQ(frame.height, 960);
      EXPECT_EQ(frame.fmt, omni::PixelFormat::BGR24);
      EXPECT_NE(frame.data, nullptr);
      ++decoded;
    }
    pool.release(slot);
  }
  EXPECT_GT(decoded, 0);
  decoder.close();
  source.stop();
}

TEST(FfmpegDecoder, SoftwareFallbackDecodes) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty());

  omni::FileSource source;
  omni::SourceConfig config;
  config.file = path;
  ASSERT_TRUE(source.start(config));

  omni::FfmpegDecoder decoder;
  ASSERT_TRUE(decoder.open(source.info().h265, /*prefer_hw=*/false));
  EXPECT_FALSE(decoder.hardware());

  omni::FramePool pool(4, source.info().width, source.info().height,
                       omni::PixelFormat::BGR24);
  omni::EncodedPacket packet;
  int decoded = 0;
  while (decoded < 3 && source.pollEncoded(packet)) {
    const int slot = pool.acquire();
    ASSERT_GE(slot, 0);
    if (decoder.decode(packet, pool.at(slot))) {
      ++decoded;
    }
    pool.release(slot);
  }
  EXPECT_GT(decoded, 0);
  decoder.close();
  source.stop();
}

TEST(FfmpegDecoder, DecodeBeforeOpenReturnsFalse) {
  omni::FfmpegDecoder decoder;
  omni::EncodedPacket packet;
  omni::Frame frame;
  EXPECT_FALSE(decoder.decode(packet, frame));
}
