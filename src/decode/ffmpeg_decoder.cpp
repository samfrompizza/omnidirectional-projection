#include "decode/ffmpeg_decoder.hpp"

#include <algorithm>
#include <chrono>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}

#include "core/log.hpp"

namespace omni {
namespace {

int64_t clock_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

AVPixelFormat pick_hw_format(AVCodecContext* ctx,
                             const AVPixelFormat* formats) {
  const auto wanted = static_cast<AVPixelFormat>(
      ctx->opaque != nullptr ? *static_cast<int*>(ctx->opaque)
                             : AV_PIX_FMT_NONE);
  for (const AVPixelFormat* p = formats; *p != AV_PIX_FMT_NONE; ++p) {
    if (*p == wanted) {
      return *p;
    }
  }
  return AV_PIX_FMT_NONE;
}

}  // namespace

FfmpegDecoder::~FfmpegDecoder() { close(); }

bool FfmpegDecoder::open(bool h265, bool prefer_hw,
                         const std::string& vaapi_device) {
  close();
  h265_ = h265;
  hw_recreated_ = false;
  vaapi_device_ = vaapi_device;
  if (prefer_hw && open_hardware(h265, vaapi_device)) {
    return true;
  }
  return open_software(h265);
}

bool FfmpegDecoder::open_hardware(bool h265, const std::string& vaapi_device) {
  const AVCodecID id = h265 ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264;
  if (av_hwdevice_ctx_create(
          &hw_device_, AV_HWDEVICE_TYPE_VAAPI,
          vaapi_device.empty() ? nullptr : vaapi_device.c_str(), nullptr,
          0) < 0) {
    log(LogLevel::Warn, "VAAPI device unavailable, using software decode");
    return false;
  }

  codec_ = avcodec_find_decoder(id);
  if (codec_ == nullptr) {
    av_buffer_unref(&hw_device_);
    return false;
  }

  codec_ctx_ = avcodec_alloc_context3(codec_);
  if (codec_ctx_ == nullptr) {
    av_buffer_unref(&hw_device_);
    return false;
  }

  hw_pix_fmt_ = AV_PIX_FMT_VAAPI;
  codec_ctx_->opaque = &hw_pix_fmt_;
  codec_ctx_->get_format = pick_hw_format;
  codec_ctx_->hw_device_ctx = av_buffer_ref(hw_device_);

  set_extradata();
  if (avcodec_open2(codec_ctx_, codec_, nullptr) < 0) {
    log(LogLevel::Warn, "VAAPI decoder failed to open, using software decode");
    close();
    return false;
  }

  parser_ = av_parser_init(codec_->id);
  packet_ = av_packet_alloc();
  hw_frame_ = av_frame_alloc();
  sw_frame_ = av_frame_alloc();
  hardware_ = true;
  log(LogLevel::Info, "decoder: VAAPI");
  return true;
}

bool FfmpegDecoder::open_software(bool h265) {
  const AVCodecID id = h265 ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264;
  codec_ = avcodec_find_decoder(id);
  if (codec_ == nullptr) {
    log(LogLevel::Error, "no decoder available for this codec");
    return false;
  }

  codec_ctx_ = avcodec_alloc_context3(codec_);
  if (codec_ctx_ == nullptr) {
    return false;
  }

  set_extradata();
  if (avcodec_open2(codec_ctx_, codec_, nullptr) < 0) {
    log(LogLevel::Error, "software decoder failed to open");
    close();
    return false;
  }

  parser_ = av_parser_init(codec_->id);
  packet_ = av_packet_alloc();
  hw_frame_ = av_frame_alloc();
  hardware_ = false;
  log(LogLevel::Info, "decoder: software");
  return true;
}

void FfmpegDecoder::close() {
  if (sws_ != nullptr) {
    sws_freeContext(sws_);
    sws_ = nullptr;
  }
  if (parser_ != nullptr) {
    av_parser_close(parser_);
    parser_ = nullptr;
  }
  if (packet_ != nullptr) {
    av_packet_free(&packet_);
  }
  if (hw_frame_ != nullptr) {
    av_frame_free(&hw_frame_);
  }
  if (sw_frame_ != nullptr) {
    av_frame_free(&sw_frame_);
  }
  if (codec_ctx_ != nullptr) {
    avcodec_free_context(&codec_ctx_);
  }
  if (hw_device_ != nullptr) {
    av_buffer_unref(&hw_device_);
  }
  codec_ = nullptr;
  hardware_ = false;
  consecutive_errors_ = 0;
  ingress_by_pts_.clear();
  pending_work_ns_ = 0;
  last_width_ = 0;
  last_height_ = 0;
}

void FfmpegDecoder::reset_parser() {
  if (parser_ != nullptr) {
    av_parser_close(parser_);
    parser_ = av_parser_init(codec_ != nullptr ? codec_->id : AV_CODEC_ID_H264);
  }
}

bool FfmpegDecoder::convert_to_bgr(AVFrame* source, Frame& out) {
  if (source->width != last_width_ || source->height != last_height_) {
    if (sws_ != nullptr) {
      sws_freeContext(sws_);
    }
    sws_ = sws_getContext(source->width, source->height,
                          static_cast<AVPixelFormat>(source->format),
                          source->width, source->height, AV_PIX_FMT_BGR24,
                          SWS_POINT, nullptr, nullptr, nullptr);
    if (sws_ == nullptr) {
      log(LogLevel::Error, "sws_getContext failed");
      return false;
    }
    last_width_ = source->width;
    last_height_ = source->height;
  }

  if (out.width != source->width || out.height != source->height) {
    log(LogLevel::Error, "frame slot size does not match decoded frame");
    return false;
  }

  uint8_t* dst_data[4] = {out.data, nullptr, nullptr, nullptr};
  int dst_linesize[4] = {out.stride, 0, 0, 0};
  sws_scale(sws_, source->data, source->linesize, 0, source->height, dst_data,
            dst_linesize);
  return true;
}

void FfmpegDecoder::set_extradata() {
  codec_ctx_->pkt_timebase = AVRational{1, 1000000000};
  if (!extradata_.empty()) {
    codec_ctx_->extradata = static_cast<uint8_t*>(
        av_mallocz(extradata_.size() + AV_INPUT_BUFFER_PADDING_SIZE));
    if (codec_ctx_->extradata) {
      std::copy(extradata_.begin(), extradata_.end(), codec_ctx_->extradata);
      codec_ctx_->extradata_size = static_cast<int>(extradata_.size());
    }
  }
  sequence_ = 0;
}
int FfmpegDecoder::receive(Frame& out,
                           const std::function<void(Frame&)>& callback) {
  int count = 0;
  for (;;) {
    int r = avcodec_receive_frame(codec_ctx_, hw_frame_);
    if (r == AVERROR(EAGAIN) || r == AVERROR_EOF) return count;
    if (r < 0) {
      ++consecutive_errors_;
      return -1;
    }
    AVFrame* display = hw_frame_;
    if (hw_frame_->format == AV_PIX_FMT_VAAPI) {
      if (av_hwframe_transfer_data(sw_frame_, hw_frame_, 0) < 0) {
        av_frame_unref(hw_frame_);
        ++consecutive_errors_;
        return -1;
      }
      display = sw_frame_;
    }
    bool ok = convert_to_bgr(display, out);
    if (ok) {
      out.capture_ts_ns = hw_frame_->best_effort_timestamp;
      out.sdk_callback_timestamp = 0;
      out.camera_time_valid = false;
      out.pts_ns = out.capture_ts_ns;
      out.seq = sequence_++;
      out.stage_ts_ns[kStageSdk] = ingress_ns_;
      auto entry = ingress_by_pts_.find(out.pts_ns);
      if (entry != ingress_by_pts_.end()) {
        out.stage_ts_ns[kStageSdk] = entry->second.ingress;
        out.sdk_callback_timestamp = entry->second.sdk;
        out.camera_time_valid = entry->second.camera;
        ingress_by_pts_.erase(entry);
      }
      out.decode_ns = pending_work_ns_ + clock_ns() - work_start_ns_;
      pending_work_ns_ = 0;
      callback(out);
      work_start_ns_ = clock_ns();
      ++count;
      consecutive_errors_ = 0;
    }
    av_frame_unref(hw_frame_);
    if (display == sw_frame_) av_frame_unref(sw_frame_);
    if (!ok) return -1;
  }
}
int FfmpegDecoder::send(const uint8_t* data, int size, int64_t pts, int64_t dts,
                        Frame& out, const std::function<void(Frame&)>& cb) {
  av_packet_unref(packet_);
  if (data && size > 0) {
    if (av_new_packet(packet_, size) < 0) return -1;
    std::copy(data, data + size, packet_->data);
    packet_->pts = pts;
    packet_->dts = dts;
  }
  int count = 0, r = avcodec_send_packet(codec_ctx_, data ? packet_ : nullptr);
  if (r == AVERROR(EAGAIN)) {
    int n = receive(out, cb);
    if (n < 0) return -1;
    count += n;
    r = avcodec_send_packet(codec_ctx_, data ? packet_ : nullptr);
  }
  if (r < 0 && r != AVERROR_EOF) {
    ++consecutive_errors_;
    return -1;
  }
  int n = receive(out, cb);
  return n < 0 ? -1 : count + n;
}
int FfmpegDecoder::process(const EncodedPacket* input, Frame& out,
                           const std::function<void(Frame&)>& cb) {
  work_start_ns_ = clock_ns();
  struct Budget {
    int64_t& pending;
    int64_t& start;
    ~Budget() { pending += clock_ns() - start; }
  } budget{pending_work_ns_, work_start_ns_};
  if (!codec_ctx_ || !parser_) return -1;
  if (input && input->discontinuity) {
    avcodec_flush_buffers(codec_ctx_);
    reset_parser();
    ingress_by_pts_.clear();
  }
  if (input) {
    ingress_ns_ = input->ingress_ns;
    if (input->ts_ns != INT64_MIN) {
      ingress_by_pts_.try_emplace(input->ts_ns, PacketTime{input->ingress_ns, input->sdk_timestamp, input->camera_time_valid});
      if (ingress_by_pts_.size() > 512)
        ingress_by_pts_.erase(ingress_by_pts_.begin());
    }
  }
  if (!input) {
    uint8_t* data = nullptr;
    int size = 0;
    av_parser_parse2(parser_, codec_ctx_, &data, &size, nullptr, 0,
                     AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);
    int n = 0;
    if (size) {
      n = send(data, size, parser_->pts, parser_->dts, out, cb);
      if (n < 0) return -1;
    }
    int tail = send(nullptr, 0, 0, 0, out, cb);
    return tail < 0 ? -1 : n + tail;
  }
  if (input->complete)
    return send(input->data.data(), static_cast<int>(input->data.size()),
                input->ts_ns, input->dts_ns, out, cb);
  // Parser input must include FFmpeg's zero padding, even for SDK-owned chunks.
  std::vector<uint8_t> padded = input->data;
  padded.resize(padded.size() + AV_INPUT_BUFFER_PADDING_SIZE, 0);
  const uint8_t* begin = padded.data();
  int remaining = static_cast<int>(input->data.size()), count = 0;
  bool first_chunk = true;
  while (remaining > 0) {
    uint8_t* data = nullptr;
    int size = 0;
    int used = av_parser_parse2(parser_, codec_ctx_, &data, &size, begin,
                                remaining, first_chunk ? input->ts_ns : AV_NOPTS_VALUE,
                                first_chunk ? input->dts_ns : AV_NOPTS_VALUE, 0);
    first_chunk = false;
    if (used < 0 || (used == 0 && size == 0)) return -1;
    begin += used;
    remaining -= used;
    if (size) {
      int n = send(data, size, parser_->pts, parser_->dts, out, cb);
      if (n < 0) return -1;
      count += n;
    }
  }
  return count;
}
bool FfmpegDecoder::decode(const EncodedPacket& packet, Frame& out) {
  return process(&packet, out, [](Frame&) {}) > 0;
}
}  // namespace omni
