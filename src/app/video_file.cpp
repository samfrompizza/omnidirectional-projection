#include "app/video_file.hpp"

#include <chrono>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "core/frame_pool.hpp"
#include "decode/ffmpeg_decoder.hpp"
#include "source/file_source.hpp"
extern "C" {
#include <libavutil/mem.h>
#include <libavutil/sha.h>
}
namespace omni {
int64_t monotonic_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
std::string sha256_file(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("cannot hash " + path);
  AVSHA* ctx = av_sha_alloc();
  if (!ctx) throw std::bad_alloc();
  av_sha_init(ctx, 256);
  char data[65536];
  while (file) {
    file.read(data, sizeof(data));
    auto n = file.gcount();
    if (n > 0) av_sha_update(ctx, reinterpret_cast<uint8_t*>(data), n);
  }
  if (!file.eof()) {
    av_free(ctx);
    throw std::runtime_error("read error hashing " + path);
  }
  uint8_t digest[32];
  av_sha_final(ctx, digest);
  av_free(ctx);
  std::ostringstream out;
  for (auto b : digest)
    out << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(b);
  return out.str();
}
bool visit_video(const std::string& path, const AppConfig& config,
                 const std::function<bool(Frame&)>& callback, SourceInfo& info,
                 std::string& error) {
  try {
    FileSource source;
    SourceConfig sc = config.source;
    sc.file = path;
    sc.loop = false;
    if (!source.start(sc)) {
      error = source.info().reason;
      return false;
    }
    info = source.info();
    if (config.rotate_halves && info.width != info.height * 2) {
      error = "rotated input must have square halves";
      return false;
    }
    FfmpegDecoder decoder;
    decoder.configure(info.extradata);
    if (!decoder.open(info.h265, config.prefer_hw, config.vaapi_device)) {
      error = "cannot open decoder";
      return false;
    }
    FramePool pool(1, info.width, info.height, PixelFormat::BGR24);
    Frame& frame = pool.at(0);
    uint64_t index = 0;
    bool keep = true;
    auto output = [&](Frame& f) {
      if (!keep) return;
      f.source_index = index++;
      f.seq = f.source_index;
      const int64_t prep = monotonic_ns();
      cv::Mat image(f.height, f.width, CV_8UC3, f.data, f.stride);
      prepare_halves(image, config.rotate_halves);
      f.prepare_ns = monotonic_ns() - prep;
      keep = callback(f);
    };
    EncodedPacket packet;
    while (keep && source.pollEncoded(packet)) {
      frame.stage_ts_ns[kStageDecode] = monotonic_ns();
      if (decoder.process(&packet, frame, output) < 0) {
        error = "decode error in " + path;
        return false;
      }
    }
    if (keep) {
      if (source.status() == SourceStatus::Error) {
        error = source.info().reason;
        return false;
      }
      frame.stage_ts_ns[kStageDecode] = monotonic_ns();
      if (decoder.process(nullptr, frame, output) < 0) {
        error = "decoder drain error";
        return false;
      }
    }
    if (index == 0) {
      error = "no decodable frames in " + path;
      return false;
    }
    return true;
  } catch (const std::exception& e) {
    error = e.what();
    return false;
  }
}
}  // namespace omni
