#pragma once
#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <string>
#include <thread>

#include "app/config.hpp"
#include "core/frame_lease.hpp"
#include "core/stage_timer.hpp"
#include "decode/decoder.hpp"
#include "project/erp_projector.hpp"
#include "source/frame_source.hpp"
#include "stabilization/stabilizer.hpp"
namespace omni {
struct PipelineStats {
  int64_t decode_p50_ns = 0, decode_p95_ns = 0, project_p50_ns = 0,
          project_p95_ns = 0;
  int64_t total_p50_ns = 0, total_p95_ns = 0, upload_p50_ns = 0,
          upload_p95_ns = 0, render_p50_ns = 0, render_p95_ns = 0;
  int64_t rebuild_p50_ns = 0, rebuild_p95_ns = 0, queue_p50_ns = 0,
          queue_p95_ns = 0;
  int64_t detect_p50_ns = 0, detect_p95_ns = 0,
          tracking_p50_ns = 0, tracking_p95_ns = 0;
  size_t dropped_packets = 0, dropped_frames = 0, dropped_pool = 0;
  uint64_t decoded = 0, processed = 0, presented = 0, cycle = 0;
  double fps = 0, processed_fps = 0, presented_fps = 0;
  bool hardware_decoder = false;
  StabilizationStatus stabilization;
  std::string state;
};
class Pipeline {
 public:
  Pipeline() = default;
  ~Pipeline();
  bool start(const AppConfig &, std::string &);
  void stop();
  bool running() const { return running_.load(); }
  PipelineStats stats() const;
  LensRig rig() const {
    std::lock_guard<std::mutex> l(rig_mutex_);
    return rig_;
  }
  void set_projection(const ProjectionParams &);
  ProjectionParams projection() const;
  FrameLease latest();
  void record_latency(int64_t, int64_t, int64_t, int64_t);
  void set_raw_view_enabled(bool);
  bool latest_raw(cv::Mat &) const;
  bool latest_stitched(cv::Mat &, int64_t &, std::string &) const;
  void set_stabilization_options(bool visual, double smoothing_s);
  void recalibrate_stabilization();
  void set_dynamic_erp_options(const DynamicErpConfig &);
  void reset_dynamic_erp_target();
  void set_extrinsics(const double[3], const double[3]);
  void set_loop(bool value) {
    loop_ = value;
    control_cv_.notify_all();
  }
  bool loop() const { return loop_.load(); }
  void set_paused(bool);
  bool paused() const { return paused_.load(); }
  void step();

 private:
  void decode_loop();
  void project_loop();
  void state(const std::string &);
  bool wait_playback(int64_t pts, uint64_t index);
  AppConfig config_;
  SourceInfo source_info_;
  std::unique_ptr<IFrameSource> source_;
  std::unique_ptr<IDecoder> decoder_;
  std::unique_ptr<ErpProjector> projector_;
  std::shared_ptr<FramePool> decoded_pool_, projected_pool_;
  std::thread decode_thread_, project_thread_;
  std::atomic<bool> running_{false}, decode_done_{false}, paused_{false},
      loop_{true};
  std::atomic<uint64_t> cycle_{0}, params_version_{0};
  uint64_t session_ = 0;
  mutable std::mutex params_mutex_;
  ProjectionParams params_;
  StabilizationConfig stabilization_config_;
  DynamicErpConfig dynamic_erp_config_;
  uint64_t tracking_reset_ = 0;
  std::atomic<bool> recalibrate_{false};
  mutable std::mutex stats_mutex_;
  PipelineStats counters_;
  StageTimer decode_timer_, project_timer_, total_timer_, upload_timer_,
      render_timer_, rebuild_timer_, queue_timer_;
  StageTimer detect_timer_, tracking_timer_;
  int64_t start_ns_ = 0;
  mutable std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<FrameLease> decoded_ready_;
  FrameLease newest_;
  mutable std::mutex raw_mutex_;
  cv::Mat raw_view_;
  std::atomic<bool> raw_view_enabled_{false};
  mutable std::mutex rig_mutex_;
  LensRig rig_;
  std::atomic<bool> rig_dirty_{false};
  std::mutex control_mutex_;
  std::condition_variable control_cv_;
  unsigned steps_ = 0;
  int64_t playback_start_ = 0, first_pts_ = INT64_MIN;
};
}  // namespace omni
