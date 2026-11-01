#include "source/file_source.hpp"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/avutil.h>
}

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

  if (avformat_open_input(&format_, config.file.c_str(), nullptr, nullptr) < 0) {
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

  stream_index_ = av_find_best_stream(format_, AVMEDIA_TYPE_VIDEO, -1, -1,
                                      nullptr, 0);
  if (stream_index_ < 0) {
    info_.reason = "no video stream in " + config.file;
    log(LogLevel::Error, info_.reason);
    stop();
    return false;
  }

  const AVCodecParameters* params = format_->streams[stream_index_]->codecpar;
  info_.width = params->width;
  info_.height = params->height;
  info_.h265 = params->codec_id == AV_CODEC_ID_HEVC;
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
      av_packet_free(&packet);
      eof_ = true;
      return false;
    }

    if (packet->stream_index != stream_index_) {
      av_packet_unref(packet);
      continue;
    }

    out.data.assign(packet->data, packet->data + packet->size);
    out.ts_ns = packet->pts >= 0
                    ? av_rescale_q(packet->pts,
                                   format_->streams[stream_index_]->time_base,
                                   AVRational{1, 1000000000})
                    : 0;
    out.keyframe = (packet->flags & AV_PKT_FLAG_KEY) != 0;
    av_packet_free(&packet);
    return true;
  }
}

SourceInfo FileSource::info() const { return info_; }

}  // namespace omni
