#pragma once

#include <cstdint>
#include <map>
#include <string>

#include "decode/decoder.hpp"

struct AVCodec;
struct AVCodecContext;
struct AVCodecParserContext;
struct AVPacket;
struct AVFrame;
struct SwsContext;
struct AVBufferRef;

namespace omni {

// H.264/H.265 decoder. Tries VAAPI first, falls back to software when the
// hardware path is unavailable or fails mid-stream.
class FfmpegDecoder : public IDecoder {
 public:
  FfmpegDecoder() = default;
  ~FfmpegDecoder() override;

  void configure(const std::vector<uint8_t>& data) override {
    extradata_ = data;
  }
  int process(const EncodedPacket*, Frame&,
              const std::function<void(Frame&)>&) override;
  bool open(bool h265, bool prefer_hw,
            const std::string& vaapi_device = "/dev/dri/renderD128") override;
  void close() override;
  bool decode(const EncodedPacket& packet, Frame& out) override;
  bool hardware() const override { return hardware_; }

  int consecutive_errors() const { return consecutive_errors_; }

 private:
  bool open_hardware(bool h265, const std::string& vaapi_device);
  bool open_software(bool h265);
  bool convert_to_bgr(AVFrame* source, Frame& out);
  void reset_parser();
  int receive(Frame&, const std::function<void(Frame&)>&);
  int send(const uint8_t*, int, int64_t, int64_t, Frame&,
           const std::function<void(Frame&)>&);
  void set_extradata();
  std::vector<uint8_t> extradata_;
  int64_t ingress_ns_ = 0, work_start_ns_ = 0, pending_work_ns_ = 0;
  struct PacketTime { int64_t ingress = 0, sdk = 0; bool camera = false; };
  std::map<int64_t, PacketTime> ingress_by_pts_;
  uint64_t sequence_ = 0;

  AVCodec* codec_ = nullptr;
  AVCodecContext* codec_ctx_ = nullptr;
  AVCodecParserContext* parser_ = nullptr;
  AVPacket* packet_ = nullptr;
  AVFrame* hw_frame_ = nullptr;
  AVFrame* sw_frame_ = nullptr;
  SwsContext* sws_ = nullptr;
  AVBufferRef* hw_device_ = nullptr;
  int hw_pix_fmt_ = -1;
  bool hardware_ = false;
  bool h265_ = false;
  bool hw_recreated_ = false;
  int consecutive_errors_ = 0;
  int last_width_ = 0;
  int last_height_ = 0;
  std::string vaapi_device_;
};

}  // namespace omni
