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

TEST(FfmpegDecoder, FragmentedLivePacketsKeepTheirOwnCameraTimestamp) {
  const std::string path = make_fixture();
  ASSERT_FALSE(path.empty());
  omni::FileSource source;
  omni::SourceConfig config; config.file = path;
  ASSERT_TRUE(source.start(config));
  omni::FfmpegDecoder decoder;
  ASSERT_TRUE(decoder.open(false, false));
  omni::FramePool pool(1, 1920, 960, omni::PixelFormat::BGR24);
  omni::EncodedPacket packet;
  std::map<int64_t, int64_t> expected;
  int index = 0, decoded = 0;
  auto check = [&](omni::Frame &f) {
    ++decoded;
    ASSERT_TRUE(f.camera_time_valid);
    ASSERT_TRUE(expected.count(f.pts_ns)) << f.pts_ns;
    EXPECT_EQ(f.sdk_callback_timestamp, f.pts_ns / 1000);
    EXPECT_EQ(f.stage_ts_ns[omni::kStageSdk], expected.at(f.pts_ns));
  };
  while (source.pollEncoded(packet)) {
    const int64_t pts = 1000000000LL + index * 33333000LL;
    expected[pts] = 9000000000LL + index * 33000000LL;
    const size_t size = packet.data.size();
    for (size_t begin = 0; begin < size;) {
      const size_t end = std::min(size, begin + std::max<size_t>(1, size / 3));
      omni::EncodedPacket fragment;
      fragment.data.assign(packet.data.begin() + begin, packet.data.begin() + end);
      fragment.ts_ns = pts; fragment.sdk_timestamp = pts / 1000;
      fragment.ingress_ns = expected[pts];
      fragment.camera_time_valid = true; fragment.complete = false;
      ASSERT_GE(decoder.process(&fragment, pool.at(0), check), 0);
      begin = end;
    }
    ++index;
  }
  ASSERT_GE(decoder.process(nullptr, pool.at(0), check), 0);
  EXPECT_EQ(decoded, index);
}

TEST(FfmpegDecoder, ReorderedPicturesKeepTheirOwnTimestampMetadata) {
  const std::string path = "/tmp/omni_reordered_fixture.mp4";
  ASSERT_EQ(std::system(
      "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=160x80:rate=30 "
      "-t 0.6 -c:v libx264 -bf 2 -g 15 -pix_fmt yuv420p /tmp/omni_reordered_fixture.mp4"), 0);
  omni::FileSource source;
  omni::SourceConfig config; config.file = path;
  ASSERT_TRUE(source.start(config));
  omni::FfmpegDecoder decoder;
  decoder.configure(source.info().extradata);
  ASSERT_TRUE(decoder.open(false, false));
  omni::FramePool pool(1, 160, 80, omni::PixelFormat::BGR24);
  std::map<int64_t, int64_t> expected;
  int64_t previous = INT64_MIN;
  int decoded = 0;
  auto check = [&](omni::Frame &f) {
    ++decoded;
    ASSERT_TRUE(f.camera_time_valid);
    ASSERT_TRUE(expected.count(f.pts_ns));
    EXPECT_GT(f.pts_ns, previous);
    previous = f.pts_ns;
    EXPECT_EQ(f.sdk_callback_timestamp, f.pts_ns / 1000000);
    EXPECT_EQ(f.stage_ts_ns[omni::kStageSdk], expected.at(f.pts_ns));
  };
  omni::EncodedPacket packet;
  int index = 0;
  while (source.pollEncoded(packet)) {
    packet.sdk_timestamp = packet.ts_ns / 1000000;
    packet.camera_time_valid = true;
    packet.ingress_ns = 10000000000LL + index * 1000000LL;
    expected[packet.ts_ns] = packet.ingress_ns;
    ASSERT_GE(decoder.process(&packet, pool.at(0), check), 0);
    ++index;
  }
  ASSERT_GE(decoder.process(nullptr, pool.at(0), check), 0);
  EXPECT_EQ(decoded, index);
}
