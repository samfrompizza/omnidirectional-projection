#include "source/file_source.hpp"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/avutil.h>
}

#include <chrono>

#include "core/log.hpp"

namespace omni {

FileSource::~FileSource() { stop(); }

bool FileSource::start(const SourceConfig& config) {
  stop();
  info_ = SourceInfo{};

  if (config.file.empty()) {
    info_.reason = "no file path given";
    return false;
  }

  if (avformat_open_input(&format_, config.file.c_str(), nullptr, nullptr) <
      0) {
    info_.reason = "cannot open " + config.file;
    log(LogLevel::Error, info_.reason);
    format_ = nullptr;
    return false;
  }

  if (avformat_find_stream_info(format_, nullptr) < 0) {
    info_.reason = "cannot read stream info from " + config.file;
    log(LogLevel::Error, info_.reason);
    stop();
    return false;
  }

  stream_index_ =
      av_find_best_stream(format_, AVMEDIA_TYPE_VIDEO, -1, -1, nullptr, 0);
  if (stream_index_ < 0) {
    info_.reason = "no video stream in " + config.file;
    log(LogLevel::Error, info_.reason);
    stop();
    return false;
  }

  const AVCodecParameters* params = format_->streams[stream_index_]->codecpar;
  info_.width = params->width;
  info_.height = params->height;
  if (params->codec_id != AV_CODEC_ID_H264 &&
      params->codec_id != AV_CODEC_ID_HEVC) {
    info_.reason = "only H.264/H.265 are supported";
    stop();
    status_ = SourceStatus::Error;
    return false;
  }
  info_.h265 = params->codec_id == AV_CODEC_ID_HEVC;
  if (params->extradata_size > 0)
    info_.extradata.assign(params->extradata,
                           params->extradata + params->extradata_size);
  const AVRational fps =
      av_guess_frame_rate(format_, format_->streams[stream_index_], nullptr);
  if (fps.num > 0 && fps.den > 0) info_.fps = av_q2d(fps);
  status_ = SourceStatus::Ready;
  info_.connected = true;
  eof_ = false;
  log(LogLevel::Info, "file source opened: " + config.file);
  return true;
}

void FileSource::stop() {
  if (format_ != nullptr) {
    avformat_close_input(&format_);
    format_ = nullptr;
  }
  stream_index_ = -1;
  eof_ = false;
  info_.connected = false;
}

bool FileSource::pollEncoded(EncodedPacket& out) {
  if (format_ == nullptr || eof_) {
    return false;
  }

  AVPacket* packet = av_packet_alloc();
  if (packet == nullptr) {
    return false;
  }

  // Drain non-video packets so a false return always means "no more video".
  for (;;) {
    const int result = av_read_frame(format_, packet);
    if (result < 0) {
      status_ = result == AVERROR_EOF ? SourceStatus::End : SourceStatus::Error;
      if (status_ == SourceStatus::Error) {
        char b[AV_ERROR_MAX_STRING_SIZE];
        av_strerror(result, b, sizeof(b));
        info_.reason = b;
      }
      av_packet_free(&packet);
      eof_ = true;
      return false;
    }

    if (packet->stream_index != stream_index_) {
      av_packet_unref(packet);
      continue;
    }

    out.data.assign(packet->data, packet->data + packet->size);
    out.camera_time_valid = false;
    out.sdk_timestamp = 0;
    auto ns = [&](int64_t t) {
      return t == AV_NOPTS_VALUE
                 ? INT64_MIN
                 : av_rescale_q(t, format_->streams[stream_index_]->time_base,
                                AVRational{1, 1000000000});
    };
    out.ts_ns = ns(packet->pts);
    out.dts_ns = ns(packet->dts);
    out.complete = true;
    out.ingress_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count();
    status_ = SourceStatus::Ready;
    out.keyframe = (packet->flags & AV_PKT_FLAG_KEY) != 0;
    av_packet_free(&packet);
    return true;
  }
}

SourceInfo FileSource::info() const { return info_; }

}  // namespace omni
