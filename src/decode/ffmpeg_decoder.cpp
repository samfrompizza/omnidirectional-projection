#include "decode/ffmpeg_decoder.hpp"

#include <algorithm>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/hwcontext.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}

#include "core/log.hpp"

namespace omni {
namespace {

constexpr int kMaxConsecutiveErrors = 30;

AVPixelFormat pick_hw_format(AVCodecContext* ctx,
                             const AVPixelFormat* formats) {
  const auto wanted = static_cast<AVPixelFormat>(ctx->opaque != nullptr
                                                     ? *static_cast<int*>(ctx->opaque)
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
  if (av_hwdevice_ctx_create(&hw_device_, AV_HWDEVICE_TYPE_VAAPI,
                             vaapi_device.empty() ? nullptr : vaapi_device.c_str(),
                             nullptr, 0) < 0) {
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

bool FfmpegDecoder::decode(const EncodedPacket& packet, Frame& out) {
  if (codec_ctx_ == nullptr || parser_ == nullptr || packet_ == nullptr) {
    return false;
  }

  const uint8_t* data = packet.data.data();
  size_t remaining = packet.data.size();
  bool produced = false;

  while (remaining > 0) {
    const int consumed = av_parser_parse2(
        parser_, codec_ctx_, &packet_->data, &packet_->size, data,
        static_cast<int>(remaining), AV_NOPTS_VALUE, AV_NOPTS_VALUE, 0);
    if (consumed < 0) {
      ++consecutive_errors_;
      return false;
    }
    data += consumed;
    remaining -= static_cast<size_t>(consumed);

    if (packet_->size == 0) {
      continue;
    }

    if (avcodec_send_packet(codec_ctx_, packet_) < 0) {
      ++consecutive_errors_;
      if (consecutive_errors_ >= kMaxConsecutiveErrors) {
        log(LogLevel::Warn, "too many decode errors, recreating decoder");
        const bool was_hw = hardware_;
        const bool was_h265 = h265_;
        const bool force_sw = was_hw && hw_recreated_;
        close();
        open(was_h265, was_hw && !force_sw, vaapi_device_);
        if (was_hw && !force_sw) {
          hw_recreated_ = true;
        } else if (force_sw) {
          log(LogLevel::Warn,
              "hardware decode failed repeatedly, switched to software");
        }
      }
      return false;
    }

    while (true) {
      const int result = avcodec_receive_frame(codec_ctx_, hw_frame_);
      if (result == AVERROR(EAGAIN) || result == AVERROR_EOF) {
        break;
      }
      if (result < 0) {
        ++consecutive_errors_;
        return false;
      }

      consecutive_errors_ = 0;
      AVFrame* display = hw_frame_;
      if (hw_frame_->format == AV_PIX_FMT_VAAPI) {
        if (av_hwframe_transfer_data(sw_frame_, hw_frame_, 0) < 0) {
          log(LogLevel::Error, "hardware frame transfer failed");
          av_frame_unref(hw_frame_);
          return false;
        }
        display = sw_frame_;
      }

      if (convert_to_bgr(display, out)) {
        out.capture_ts_ns = packet.ts_ns;
        produced = true;
      }
      av_frame_unref(hw_frame_);
      if (display == sw_frame_) {
        av_frame_unref(sw_frame_);
      }
    }
  }

  return produced;
}

}  // namespace omni
