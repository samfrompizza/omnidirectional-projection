#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <opencv2/core.hpp>

#include "app/config.hpp"
#include "core/frame_pool.hpp"
#include "core/ring_buffer.hpp"
#include "core/stage_timer.hpp"
#include "decode/decoder.hpp"
#include "project/projector.hpp"
#include "source/frame_source.hpp"

namespace omni {

struct PipelineStats {
  int64_t decode_p50_ns = 0;
  int64_t decode_p95_ns = 0;
  int64_t project_p50_ns = 0;
  int64_t project_p95_ns = 0;
  int64_t total_p50_ns = 0;
  int64_t total_p95_ns = 0;
  int64_t upload_p50_ns = 0;
  int64_t upload_p95_ns = 0;
  int64_t render_p50_ns = 0;
  int64_t render_p95_ns = 0;
  size_t dropped_packets = 0;
  size_t dropped_frames = 0;
  size_t dropped_pool = 0;
  double fps = 0.0;
  bool hardware_decoder = false;
};

// Owns the source, decoder, projector and the threads that connect them.
// Frames move between stages by pool index through SPSC ring buffers.
class Pipeline {
 public:
  Pipeline();
  ~Pipeline();

  bool start(const AppConfig& config, std::string& error);
  void stop();
  bool running() const { return running_.load(); }

  PipelineStats stats() const;

  void set_projection(const ProjectionParams& params);
  ProjectionParams projection() const;

  // Hands the newest projected frame to the caller. The caller owns the slot
  // until it calls release(slot). Returns false when nothing is ready.
  bool latest(Frame& out, int& slot);
  void release(int slot);
  // Signals that the consumer has finished reading the published frame, so
  // the project thread may publish the next one.
  void mark_consumed();

  // Records end-to-end latency for the frame just presented by the renderer.
  // sdk_ns is the stage_ts_ns[kStageSdk] carried by the projected frame.
  void record_latency(int64_t upload_start_ns, int64_t upload_end_ns,
                      int64_t render_end_ns, int64_t sdk_ns);

  cv::Mat distortion() const;

  // Toggles per-frame snapshotting of the decoded (raw) frame for the
  // "Raw fisheye" view. Off by default so the ERP/Distortion paths pay no copy.
  void set_raw_view_enabled(bool enabled);
  // Returns the newest raw snapshot (shallow, refcounted copy). False when
  // none has been captured yet.
  bool latest_raw(cv::Mat& out) const;

  // Live calibration of the rear-lens extrinsics (rotation [roll,pitch,yaw] in
  // degrees + translation in metres). The new pose is applied on the project
  // thread so the map rebuild never races project()/rebuild().
  void set_extrinsics(const double rotation_deg[3],
                      const double translation[3]);

 private:
  void decode_loop();
  void project_loop();

  std::unique_ptr<IFrameSource> source_;
  std::unique_ptr<IDecoder> decoder_;
  std::unique_ptr<IProjector> projector_;

  FramePool decoded_pool_;
  FramePool projected_pool_;
  RingBuffer<int, 8> decoded_ready_;

  std::thread decode_thread_;
  std::thread project_thread_;
  std::atomic<bool> running_{false};

  mutable std::mutex params_mutex_;
  ProjectionParams params_;

  mutable std::mutex stats_mutex_;
  StageTimer decode_timer_;
  StageTimer project_timer_;
  StageTimer total_timer_;
  StageTimer upload_timer_;
  StageTimer render_timer_;
  double fps_ = 0.0;
  bool hardware_ = false;
  bool rotate_halves_ = false;

  std::atomic<int> latest_slot_{-1};
  std::atomic<bool> projected_consumed_{true};
  std::atomic<size_t> dropped_projected_{0};
  std::atomic<size_t> dropped_pool_{0};

  mutable std::mutex raw_mutex_;
  cv::Mat raw_view_;
  std::atomic<bool> raw_view_enabled_{false};

  mutable std::mutex rig_mutex_;
  LensRig rig_;
  std::atomic<bool> rig_dirty_{false};
};

}  // namespace omni
