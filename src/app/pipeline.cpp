#include "app/pipeline.hpp"

#include <chrono>
#include <cstring>
#include <opencv2/aruco.hpp>

#include "core/log.hpp"
#include "decode/ffmpeg_decoder.hpp"
#include "source/camera_source.hpp"
#include "source/file_source.hpp"
namespace omni {
namespace {
int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
std::atomic<uint64_t> sessions{0};
}  // namespace
Pipeline::~Pipeline() { stop(); }
void Pipeline::state(const std::string &value) {
  std::lock_guard<std::mutex> l(stats_mutex_);
  counters_.state = value;
}
bool Pipeline::start(const AppConfig &c, std::string &error) {
  stop();
  try {
    if (!validate_config(c, error)) return false;
    config_ = c;
    source_ = c.source.file.empty()
                  ? std::unique_ptr<IFrameSource>(new CameraSource)
                  : std::unique_ptr<IFrameSource>(new FileSource);
    SourceConfig source_config = c.source;
    source_config.enable_imu = c.stabilization.enabled;
    if (!source_->start(source_config)) {
      error = source_->info().reason;
      state(error);
      source_.reset();
      return false;
    }
    source_info_ = source_->info();
    if (!resolve_rig(c, source_info_.width, source_info_.height, rig_, error)) {
      source_->stop();
      state(error);
      return false;
    }
    decoded_pool_ = std::make_shared<FramePool>(
        12, source_info_.width, source_info_.height, PixelFormat::BGR24);
    projected_pool_ = std::make_shared<FramePool>(
        4, c.projection.out_width, c.projection.out_height, PixelFormat::BGR24);
    decoder_ = std::make_unique<FfmpegDecoder>();
    decoder_->configure(source_info_.extradata);
    if (!decoder_->open(source_info_.h265, c.prefer_hw, c.vaapi_device)) {
      error = "decoder failed to open";
      source_->stop();
      state(error);
      return false;
    }
    projector_ = std::make_unique<ErpProjector>();
    projector_->set_rig(rig_);
    rig_dirty_ = false;
    {
      std::lock_guard<std::mutex> l(params_mutex_);
      params_ = c.projection;
      stabilization_config_ = c.stabilization;
      dynamic_erp_config_ = c.dynamic_erp;
      tracking_reset_ = 0;
      recalibrate_ = false;
    }
    {
      std::lock_guard<std::mutex> l(stats_mutex_);
      counters_ = {};
      counters_.state = "Running";
      decode_timer_.reset();
      project_timer_.reset();
      total_timer_.reset();
      upload_timer_.reset();
      render_timer_.reset();
      rebuild_timer_.reset();
      queue_timer_.reset();
      detect_timer_.reset();
      tracking_timer_.reset();
    }
    {
      std::lock_guard<std::mutex> l(raw_mutex_);
      raw_view_.release();
    }
    session_ = ++sessions;
    cycle_ = 0;
    params_version_ = 0;
    paused_ = false;
    steps_ = 0;
    loop_ = c.source.loop;
    decode_done_ = false;
    start_ns_ = now_ns();
    running_ = true;
    decode_thread_ = std::thread(&Pipeline::decode_loop, this);
    project_thread_ = std::thread(&Pipeline::project_loop, this);
    return true;
  } catch (const std::exception &e) {
    error = e.what();
    stop();
    state(error);
    return false;
  }
}
void Pipeline::stop() {
  running_ = false;
  control_cv_.notify_all();
  queue_cv_.notify_all();
  if (decode_thread_.joinable()) decode_thread_.join();
  if (project_thread_.joinable()) project_thread_.join();
  if (source_) source_->stop();
  if (decoder_) decoder_->close();
  {
    std::lock_guard<std::mutex> l(queue_mutex_);
    decoded_ready_.clear();
    newest_.reset();
  }
  state("Stopped");
}
void Pipeline::set_paused(bool value) {
  {
    std::lock_guard<std::mutex> l(control_mutex_);
    paused_ = value;
    steps_ = 0;
    playback_start_ = 0;
    first_pts_ = INT64_MIN;
  }
  control_cv_.notify_all();
}
void Pipeline::step() {
  std::lock_guard<std::mutex> l(control_mutex_);
  paused_ = true;
  ++steps_;
  control_cv_.notify_all();
}
bool Pipeline::wait_playback(int64_t pts, uint64_t index) {
  std::unique_lock<std::mutex> l(control_mutex_);
  control_cv_.wait(l, [&] { return !running_ || !paused_ || steps_ > 0; });
  if (!running_) return false;
  if (paused_) {
    --steps_;
    return true;
  }
  int64_t t = pts == INT64_MIN
                  ? static_cast<int64_t>(index * 1e9 / source_info_.fps)
                  : pts;
  if (playback_start_ == 0) {
    playback_start_ = now_ns();
    first_pts_ = t;
  }
  int64_t due = playback_start_ + std::max<int64_t>(0, t - first_pts_);
  while (running_ && !paused_ && now_ns() < due)
    control_cv_.wait_for(l, std::chrono::milliseconds(2));
  if (paused_) {
    l.unlock();
    return wait_playback(pts, index);
  }
  return running_;
}
void Pipeline::decode_loop() {
  try {
    FramePool scratch(1, source_info_.width, source_info_.height,
                      PixelFormat::BGR24);
    Frame &frame = scratch.at(0);
    unsigned failures = 0;
    bool hw_retried = false;
    int64_t check = 0;
    do {
      uint64_t index = 0;
      {
        std::lock_guard<std::mutex> l(control_mutex_);
        playback_start_ = 0;
        first_pts_ = INT64_MIN;
      }
      bool cancelled = false;
      auto output = [&](Frame &f) {
        if (!running_) {
          cancelled = true;
          return;
        }
        if (!config_.source.file.empty() && !wait_playback(f.pts_ns, index)) {
          cancelled = true;
          return;
        }
        const int64_t prep = now_ns();
        cv::Mat image(f.height, f.width, CV_8UC3, f.data, f.stride);
        prepare_halves(image, config_.rotate_halves);
        f.prepare_ns = now_ns() - prep;
        int slot = decoded_pool_->acquire();
        {
          std::lock_guard<std::mutex> l(stats_mutex_);
          ++counters_.decoded;
          counters_.cycle = cycle_;
          counters_.hardware_decoder = decoder_->hardware();
          decode_timer_.add(f.decode_ns);
          if (slot < 0) ++counters_.dropped_pool;
        }
        if (slot >= 0) {
          FrameLease lease(decoded_pool_, slot);
          auto &dest = lease.frame();
          uint8_t *data = dest.data;
          int stride = dest.stride;
          dest = f;
          dest.data = data;
          dest.stride = stride;
          dest.session = session_;
          dest.cycle = cycle_;
          dest.source_index = index;
          dest.seq = counters_.decoded;
          dest.stage_ts_ns[kStageDecode] = now_ns();
          std::memcpy(dest.data, f.data,
                      static_cast<size_t>(f.stride) * f.height);
          std::lock_guard<std::mutex> l(queue_mutex_);
          if (decoded_ready_.size() >= 8) {
            decoded_ready_.pop_front();
            std::lock_guard<std::mutex> s(stats_mutex_);
            ++counters_.dropped_frames;
          }
          decoded_ready_.push_back(std::move(lease));
          queue_cv_.notify_one();
        }
        ++index;
      };
      EncodedPacket packet;
      while (running_) {
        if (config_.source.file.empty() && now_ns() - check > 1000000000LL) {
          check = now_ns();
          auto info = source_->info();
          if (!info.connected) {
            state(info.reason);
            cancelled = true;
            break;
          }
        }
        if (!source_->pollEncoded(packet)) {
          if (!config_.source.file.empty()) {
            if (source_->status() == SourceStatus::Error) {
              state(source_->info().reason);
              cancelled = true;
            }
            break;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
          continue;
        }
        frame.stage_ts_ns[kStageDecode] = now_ns();
        int n = decoder_->process(&packet, frame, output);
        if (n < 0) {
          ++failures;
          if (!config_.source.file.empty()) {
            state("File decode error");
            cancelled = true;
            break;
          }
          if (failures >= 30) {
            bool hw = decoder_->hardware() && !hw_retried;
            hw_retried = true;
            decoder_->close();
            decoder_->configure(source_info_.extradata);
            if (!decoder_->open(source_info_.h265, hw, config_.vaapi_device)) {
              state("Decoder recovery failed");
              cancelled = true;
              break;
            }
            failures = 0;
          }
        } else if (n > 0)
          failures = 0;
      }
      if (!cancelled && running_) {
        frame.stage_ts_ns[kStageDecode] = now_ns();
        if (decoder_->process(nullptr, frame, output) < 0) {
          state("Decoder drain failed");
          cancelled = true;
        }
      }
      if (cancelled || config_.source.file.empty() || !running_) break;
      if (!loop_) {
        state("End of file");
        break;
      }
      if (index == 0) {
        state("No decodable frames; loop stopped");
        break;
      }
      {
        std::unique_lock<std::mutex> lock(control_mutex_);
        const int64_t due =
            playback_start_ +
            static_cast<int64_t>(index * 1e9 / source_info_.fps);
        while (running_ && !paused_ && now_ns() < due)
          control_cv_.wait_for(lock, std::chrono::milliseconds(2));
      }
      source_->stop();
      if (!source_->start(config_.source)) {
        state(source_->info().reason);
        break;
      }
      decoder_->close();
      decoder_->configure(source_info_.extradata);
      if (!decoder_->open(source_info_.h265, config_.prefer_hw,
                          config_.vaapi_device)) {
        state("Loop decoder restart failed");
        break;
      }
      ++cycle_;
    } while (running_);
  } catch (const std::exception &e) {
    state(e.what());
  }
  decode_done_ = true;
  queue_cv_.notify_all();
}
void Pipeline::project_loop() {
  try {
    Stabilizer stabilizer(config_.stabilization);
    DynamicErpTracker tracker;
    bool was_tracking = false;
    uint64_t tracker_cycle = UINT64_MAX, applied_reset = UINT64_MAX;
    ProjectionParams tracker_seed;
    ProjectionParams rendered_tracking_params;
    FrameLease input;
    uint64_t rendered_version = UINT64_MAX;
    while (running_) {
      bool fresh = false;
      {
        std::unique_lock<std::mutex> l(queue_mutex_);
        queue_cv_.wait(l, [&] {
          return !running_ || !decoded_ready_.empty() || decode_done_ ||
                 (input && paused_ &&
                  (params_version_ != rendered_version || rig_dirty_));
        });
        if (!running_) break;
        if (!decoded_ready_.empty()) {
          while (decoded_ready_.size() > 1) {
            decoded_ready_.pop_front();
            std::lock_guard<std::mutex> lock(stats_mutex_);
            ++counters_.dropped_frames;
          }
          input = std::move(decoded_ready_.front());
          decoded_ready_.pop_front();
          fresh = true;
        } else if (decode_done_)
          break;
        if (!input) continue;
      }

      LensRig frame_rig;
      bool rig_changed;
      {
        std::lock_guard<std::mutex> l(rig_mutex_);
        frame_rig = rig_;
        rig_changed = rig_dirty_.exchange(false);
        if (rig_changed) projector_->set_rig(frame_rig);
      }
      ProjectionParams params;
      uint64_t version;
      uint64_t tracking_reset;
      DynamicErpConfig tracking_options;
      {
        std::lock_guard<std::mutex> l(params_mutex_);
        params = params_;
        version = params_version_;
        tracking_options = dynamic_erp_config_;
        tracking_reset = tracking_reset_;
      }
      int slot = projected_pool_->acquire();
      if (slot < 0) {
        std::lock_guard<std::mutex> l(stats_mutex_);
        ++counters_.dropped_pool;
        continue;
      }
      FrameLease result(projected_pool_, slot);
      Frame &out = result.frame();
      const Frame &in = input.frame();
      const int64_t start = now_ns();
      const bool tracking = params.type == ProjectionType::DynamicErpAruco;
      int64_t tracking_ns = 0;
      if (tracking) {
        const auto begin = now_ns();
        const bool reset = !was_tracking || tracker_cycle != in.cycle || rig_changed ||
            applied_reset != tracking_reset ||
            tracker_seed.yaw_deg != params.yaw_deg ||
            tracker_seed.pitch_deg != params.pitch_deg ||
            tracker_seed.roll_deg != params.roll_deg;
        if (reset) {
          tracker.reset(params, tracking_options);
        }
        tracker_seed = params;
        tracker_cycle = in.cycle;
        applied_reset = tracking_reset;
        params = tracker.projection(params);
        if (!fresh && !reset) {
          params.camera_from_view = rendered_tracking_params.camera_from_view;
          params.protection = rendered_tracking_params.protection;
        }
        rendered_tracking_params = params;
        tracking_ns = now_ns() - begin;
      }
      was_tracking = tracking;
      if (config_.stabilization.enabled) {
        StabilizationConfig options;
        { std::lock_guard<std::mutex> l(params_mutex_); options = stabilization_config_; }
        if (recalibrate_.exchange(false)) {
          options.calibrated = false; options.acceleration_scale = 0;
          options.camera_from_imu = Eigen::Quaterniond::Identity();
          options.gyro_bias.setZero(); options.time_offset_ns = 0;
          stabilizer.reset(options);
        }
        stabilizer.set_options(options.visual_correction, options.smoothing_s);
        ImuSample sample;
        while (source_->pollImu(sample)) stabilizer.ingest(sample);
        ExposureSample exposure;
        while (source_->pollExposure(exposure)) {} // Reserved for verified exposure-centre alignment.
        const cv::Mat raw(in.height, in.width, CV_8UC3, in.data, in.stride);
        const auto rotation = stabilizer.process(in.capture_ts_ns, in.camera_time_valid, raw, frame_rig,
            view_rotation(params.yaw_deg, params.pitch_deg, params.roll_deg));
        if (params.type == ProjectionType::DynamicErp) {
          params.rotation_override = true;
          params.camera_from_view = rotation;
        }
        std::lock_guard<std::mutex> l(stats_mutex_);
        counters_.stabilization = stabilizer.status();
      }
      projector_->project(in, out, params);
      out.dynamic_erp.reset();
      if (tracking) {
        auto analysis = std::make_shared<DynamicErpFrame>();
        const auto detection_start = now_ns();
        insta360_geometry::EquirectangularCamera camera(
            out.width, out.height, params.fov_deg, projection_rotation(params));
        int64_t detector_ns = 0;
        analysis->detections = detect_markers(
            cv::Mat(out.height, out.width, CV_8UC3, out.data, out.stride),
            camera, cv::aruco::DICT_6X6_250, tracking_options.side_m, detector_ns);
        analysis->detect_ns = now_ns() - detection_start;
        const auto tracking_start = now_ns();
        analysis->selected_lens = projector_->protected_lens();
        analysis->protection_requested = params.protection.radius_rad > 0;
        if (fresh) {
          tracker.set_selected_lens(analysis->selected_lens);
          tracker.observe(analysis->detections, camera);
        }
        analysis->target_id = tracker.target_id();
        analysis->state = tracker.state();
        analysis->tracking_ns = tracking_ns + now_ns() - tracking_start;
        out.dynamic_erp = std::move(analysis);
      }
      const int64_t end = now_ns();
      out.reprojected = !fresh;
      out.session = in.session;
      out.cycle = in.cycle;
      out.source_index = in.source_index;
      out.seq = in.seq;
      out.pts_ns = in.pts_ns;
      out.capture_ts_ns = in.capture_ts_ns;
      out.camera_time_valid = in.camera_time_valid;
      out.camera_from_view = projection_rotation(params);
      out.stabilized = !tracking && params.rotation_override && stabilizer.status().active;
      out.visual_rotation_valid = out.stabilized && stabilizer.status().visual_valid;
      out.raw_rotation_deg = stabilizer.status().raw_rotation_deg;
      out.residual_rotation_deg = stabilizer.status().residual_rotation_deg;
      out.sdk_callback_timestamp = in.sdk_callback_timestamp;
      out.params_version = version;
      rendered_version = version;
      out.decode_ns = in.decode_ns;
      out.prepare_ns = in.prepare_ns;
      out.view_yaw = params.yaw_deg;
      out.view_pitch = params.pitch_deg;
      out.view_roll = params.roll_deg;
      out.view_fov = params.fov_deg;
      out.dynamic_projection = params.type != ProjectionType::Erp;
      std::copy(in.stage_ts_ns, in.stage_ts_ns + kStageCount, out.stage_ts_ns);
      out.stage_ts_ns[kStageProject] = end;
      if (raw_view_enabled_) {
        std::lock_guard<std::mutex> l(raw_mutex_);
        raw_view_ =
            cv::Mat(in.height, in.width, CV_8UC3, in.data, in.stride).clone();
      }
      {
        std::lock_guard<std::mutex> l(stats_mutex_);
        ++counters_.processed;
        project_timer_.add(end - start);
        if (out.dynamic_erp) {
          detect_timer_.add(out.dynamic_erp->detect_ns);
          tracking_timer_.add(out.dynamic_erp->tracking_ns);
        }
        if (fresh) queue_timer_.add(start - in.stage_ts_ns[kStageDecode]);
        if (projector_->last_rebuild_ns() > 0)
          rebuild_timer_.add(projector_->last_rebuild_ns());
      }
      {
        std::lock_guard<std::mutex> l(queue_mutex_);
        if (newest_) {
          std::lock_guard<std::mutex> s(stats_mutex_);
          ++counters_.dropped_frames;
        }
        newest_ = std::move(result);
      }
    }
  } catch (const std::exception &e) {
    state(e.what());
    running_ = false;
    control_cv_.notify_all();
  }
  running_ = false;
  control_cv_.notify_all();
}
FrameLease Pipeline::latest() {
  std::lock_guard<std::mutex> l(queue_mutex_);
  return std::move(newest_);
}
void Pipeline::set_projection(const ProjectionParams &p) {
  if (p.type == ProjectionType::DynamicErpAruco && config_.stabilization.enabled) {
    state("Dynamic ERP (ArUco) cannot be combined with IMU stabilization");
    return;
  }
  // Output pool dimensions remain stable during a session.
  if (p.out_width != config_.projection.out_width ||
      p.out_height != config_.projection.out_height) {
    state("Change output dimensions while stopped, then Start");
    return;
  }
  for (double v :
       {p.fov_deg, p.yaw_deg, p.pitch_deg, p.roll_deg, p.seam_feather_deg})
    if (!std::isfinite(v)) return;
  if (p.fov_deg <= 0 || p.fov_deg > 180 || p.seam_feather_deg < 0 ||
      p.seam_feather_deg > 45)
    return;
  std::lock_guard<std::mutex> l(params_mutex_);
  if (MapBuilder::same_params(params_, p)) return;
  if (params_.type != p.type) ++tracking_reset_;
  params_ = p;
  ++params_version_;
  queue_cv_.notify_one();
}
ProjectionParams Pipeline::projection() const {
  std::lock_guard<std::mutex> l(params_mutex_);
  return params_;
}
void Pipeline::set_extrinsics(const double r[3], const double t[3]) {
  {
    std::lock_guard<std::mutex> l(rig_mutex_);
    std::copy(r, r + 3, rig_.rear_rotation_deg);
    std::copy(t, t + 3, rig_.rear_translation);
    rig_.rotation_calibrated = false;
  }
  rig_dirty_ = true;
  {
    std::lock_guard<std::mutex> l(params_mutex_);
    ++tracking_reset_;
  }
  queue_cv_.notify_one();
}
void Pipeline::set_stabilization_options(bool visual, double seconds) {
  if (!std::isfinite(seconds) || seconds < .05 || seconds > 3) return;
  std::lock_guard<std::mutex> l(params_mutex_);
  stabilization_config_.visual_correction = visual;
  stabilization_config_.smoothing_s = seconds;
}
void Pipeline::recalibrate_stabilization() { recalibrate_ = true; }
void Pipeline::set_dynamic_erp_options(const DynamicErpConfig &options) {
  if (options.target_id < -1 || options.target_id >= 250 ||
      !std::isfinite(options.side_m) || options.side_m <= 0) return;
  {
    std::lock_guard<std::mutex> l(params_mutex_);
    if (dynamic_erp_config_.target_id == options.target_id &&
        dynamic_erp_config_.side_m == options.side_m) return;
    if (dynamic_erp_config_.target_id != options.target_id) ++tracking_reset_;
    dynamic_erp_config_ = options;
    ++params_version_;
  }
  queue_cv_.notify_one();
}
void Pipeline::reset_dynamic_erp_target() {
  {
    std::lock_guard<std::mutex> l(params_mutex_);
    ++tracking_reset_;
    ++params_version_;
  }
  queue_cv_.notify_one();
}
void Pipeline::set_raw_view_enabled(bool b) { raw_view_enabled_ = b; }
bool Pipeline::latest_raw(cv::Mat &out) const {
  std::lock_guard<std::mutex> l(raw_mutex_);
  out = raw_view_;
  return !out.empty();
}
bool Pipeline::latest_stitched(cv::Mat &out, int64_t &ts,
                               std::string &error) const {
  if (auto camera = dynamic_cast<CameraSource *>(source_.get()))
    return camera->latest_stitched(out, ts, error);
  out.release();
  error = "SDK live stitching requires a camera source";
  return false;
}
void Pipeline::record_latency(int64_t a, int64_t b, int64_t c,
                              int64_t ingress) {
  if (a <= 0 || b < a || c < b) return;
  std::lock_guard<std::mutex> l(stats_mutex_);
  upload_timer_.add(b - a);
  render_timer_.add(c - b);
  if (ingress > 0 && c >= ingress) total_timer_.add(c - ingress);
  ++counters_.presented;
}
PipelineStats Pipeline::stats() const {
  std::lock_guard<std::mutex> l(stats_mutex_);
  PipelineStats s = counters_;
  s.decode_p50_ns = decode_timer_.percentile(.5);
  s.decode_p95_ns = decode_timer_.percentile(.95);
  s.project_p50_ns = project_timer_.percentile(.5);
  s.project_p95_ns = project_timer_.percentile(.95);
  s.total_p50_ns = total_timer_.percentile(.5);
  s.total_p95_ns = total_timer_.percentile(.95);
  s.upload_p50_ns = upload_timer_.percentile(.5);
  s.upload_p95_ns = upload_timer_.percentile(.95);
  s.render_p50_ns = render_timer_.percentile(.5);
  s.render_p95_ns = render_timer_.percentile(.95);
  s.rebuild_p50_ns = rebuild_timer_.percentile(.5);
  s.rebuild_p95_ns = rebuild_timer_.percentile(.95);
  s.queue_p50_ns = queue_timer_.percentile(.5);
  s.queue_p95_ns = queue_timer_.percentile(.95);
  s.detect_p50_ns = detect_timer_.percentile(.5);
  s.detect_p95_ns = detect_timer_.percentile(.95);
  s.tracking_p50_ns = tracking_timer_.percentile(.5);
  s.tracking_p95_ns = tracking_timer_.percentile(.95);
  double seconds = std::max(.001, (now_ns() - start_ns_) * 1e-9);
  s.fps = s.decoded / seconds;
  s.processed_fps = s.processed / seconds;
  s.presented_fps = s.presented / seconds;
  if (auto camera = dynamic_cast<CameraSource *>(source_.get()))
    s.dropped_packets = camera->dropped();
  return s;
}
}  // namespace omni
