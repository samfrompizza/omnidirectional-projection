#include "app/pipeline.hpp"

#include <chrono>

#include "core/log.hpp"
#include "decode/ffmpeg_decoder.hpp"
#include "project/erp_projector.hpp"
#include "source/camera_source.hpp"
#include "source/file_source.hpp"

namespace omni {
namespace {

int64_t now_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

void resolution_size(const std::string& name, int& width, int& height) {
  if (name == "3840x1920") {
    width = 3840;
    height = 1920;
  } else if (name == "2560x1280") {
    width = 2560;
    height = 1280;
  } else if (name == "2240x1120") {
    width = 2240;
    height = 1120;
  } else {
    width = 1920;
    height = 960;
  }
}

}  // namespace

Pipeline::Pipeline()
    : decoded_pool_(12, 1920, 960, PixelFormat::BGR24),
      projected_pool_(12, 1920, 960, PixelFormat::BGR24) {}

Pipeline::~Pipeline() { stop(); }

bool Pipeline::start(const AppConfig& config, std::string& error) {
  stop();

  int width = 0;
  int height = 0;
  resolution_size(config.source.resolution, width, height);

  if (config.source.file.empty()) {
    source_ = std::make_unique<CameraSource>();
  } else {
    source_ = std::make_unique<FileSource>();
  }

  if (!source_->start(config.source)) {
    error = source_->info().reason.empty() ? "source failed to start"
                                           : source_->info().reason;
    source_.reset();
    return false;
  }

  const SourceInfo info = source_->info();
  if (info.width > 0 && info.height > 0) {
    width = info.width;
    height = info.height;
  }

  decoded_pool_ = FramePool(12, width, height, PixelFormat::BGR24);
  projected_pool_ = FramePool(12, config.projection.out_width,
                              config.projection.out_height,
                              PixelFormat::BGR24);

  decoder_ = std::make_unique<FfmpegDecoder>();
  if (!decoder_->open(info.h265, config.prefer_hw, config.vaapi_device)) {
    error = "decoder failed to open";
    source_->stop();
    source_.reset();
    decoder_.reset();
    return false;
  }
  hardware_ = decoder_->hardware();

  projector_ = std::make_unique<ErpProjector>();
  LensRig rig = config.rig;
  rig.half_width = width / 2;
  rig.half_height = height;
  // Equidistant fisheye: the full 180-degree hemisphere is inscribed in each
  // square half, so the image circle radius is R = half_width / 2. With the
  // equidistant model r = f * theta, the focal length is f = R / (pi/2)
  // = half_width / pi. The config's hardcoded fx/fy (480) treated the radius
  // as the focal length, so only the central ~57 deg of each hemisphere was
  // projected and the ERP rendered as three fisheye discs on black.
  const double kPi = 3.14159265358979323846;
  const double f = rig.half_width / kPi;
  rig.front.fx = rig.front.fy = f;
  rig.rear.fx = rig.rear.fy = f;
  rig.front.cx = rig.front.cy = rig.half_width / 2.0;
  rig.rear.cx = rig.rear.cy = rig.half_height / 2.0;
  // Rear-lens extrinsics: pose offset of the rear lens relative to the front
  // (rotation [roll, pitch, yaw] + translation), from the config's extrinsics
  // section (insta360_ros_driver calibration: [-0.5, 0, 1.1] deg, [0,0,-0.105] m).
  for (int i = 0; i < 3; ++i) {
    rig.rear_rotation_deg[i] = config.extrinsics_rotation_deg[i];
    rig.rear_translation[i] = config.extrinsics_translation[i];
  }
  projector_->set_rig(rig);
  {
    std::lock_guard<std::mutex> lock(rig_mutex_);
    rig_ = rig;
  }
  rig_dirty_.store(false, std::memory_order_relaxed);

  {
    std::lock_guard<std::mutex> lock(params_mutex_);
    params_ = config.projection;
  }

  rotate_halves_ = config.rotate_halves;
  if (config.crop_size != 960) {
    log(LogLevel::Warn, "crop_size is not yet wired (deferred)");
  }

  running_.store(true);
  decode_thread_ = std::thread(&Pipeline::decode_loop, this);
  project_thread_ = std::thread(&Pipeline::project_loop, this);
  log(LogLevel::Info, "pipeline started");
  return true;
}

void Pipeline::stop() {
  if (!running_.exchange(false)) {
    if (source_) {
      source_->stop();
    }
    return;
  }
  if (decode_thread_.joinable()) {
    decode_thread_.join();
  }
  if (project_thread_.joinable()) {
    project_thread_.join();
  }
  if (source_) {
    source_->stop();
  }
  if (decoder_) {
    decoder_->close();
  }

  // Drain any decoded slots the project thread did not consume and release
  // the newest projected slot, so a later restart starts from a clean state
  // (stale indices in decoded_ready_ would otherwise be re-read against the
  // freshly reassigned pool on the next start()).
  int slot = -1;
  while (decoded_ready_.pop(slot)) {
    decoded_pool_.release(slot);
  }
  decoded_ready_.clear();
  const int latest = latest_slot_.exchange(-1);
  if (latest >= 0) {
    projected_pool_.release(latest);
  }

  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    decode_timer_.reset();
    project_timer_.reset();
    total_timer_.reset();
    upload_timer_.reset();
    render_timer_.reset();
    fps_ = 0.0;
  }

  projected_consumed_.store(true, std::memory_order_relaxed);
  dropped_projected_.store(0, std::memory_order_relaxed);
  dropped_pool_.store(0, std::memory_order_relaxed);
}

void Pipeline::decode_loop() {
  EncodedPacket packet;
  int frames_in_window = 0;
  int64_t window_start_ns = now_ns();

  while (running_.load()) {
    if (!source_->pollEncoded(packet)) {
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      continue;
    }

    const int slot = decoded_pool_.acquire();
    if (slot < 0) {
      dropped_pool_.fetch_add(1, std::memory_order_relaxed);
      continue;
    }

    Frame& frame = decoded_pool_.at(slot);
    const int64_t start_ns = now_ns();
    if (!decoder_->decode(packet, frame)) {
      decoded_pool_.release(slot);
      continue;
    }

    if (rotate_halves_ && frame.width >= 2) {
      const int half = frame.width / 2;
      cv::Mat src(frame.height, frame.width, CV_8UC3, frame.data, frame.stride);
      cv::Mat front, back, combined;
      cv::transpose(src(cv::Rect(0, 0, half, frame.height)), front);
      cv::flip(front, front, 1);  // left half: 90 deg clockwise
      cv::transpose(src(cv::Rect(half, 0, half, frame.height)), back);
      cv::flip(back, back, 0);  // right half: 90 deg counter-clockwise
      cv::hconcat(front, back, combined);
      combined.copyTo(src);
    }

    frame.stage_ts_ns[kStageSdk] = start_ns;
    frame.stage_ts_ns[kStageDecode] = now_ns();
    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      decode_timer_.add(frame.stage_ts_ns[kStageDecode] - start_ns);
    }

    if (!decoded_ready_.push(slot)) {
      decoded_pool_.release(slot);
    } else if (raw_view_enabled_.load(std::memory_order_relaxed)) {
      std::lock_guard<std::mutex> lock(raw_mutex_);
      raw_view_ =
          cv::Mat(frame.height, frame.width, CV_8UC3, frame.data, frame.stride)
              .clone();
    }

    ++frames_in_window;
    const int64_t now = now_ns();
    const int64_t elapsed_ns = now - window_start_ns;
    if (elapsed_ns > 0) {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      fps_ = static_cast<double>(frames_in_window) * 1e9 /
             static_cast<double>(elapsed_ns);
      if (elapsed_ns >= 1000000000LL) {
        frames_in_window = 0;
        window_start_ns = now;
      }
    }
  }
}

void Pipeline::project_loop() {
  int slot = -1;
  while (running_.load()) {
    // Apply pending extrinsics changes on the project thread (set_rig must not
    // race project()/rebuild(), which also run here).
    if (rig_dirty_.exchange(false, std::memory_order_acquire)) {
      std::lock_guard<std::mutex> lock(rig_mutex_);
      projector_->set_rig(rig_);
    }

    if (!decoded_ready_.pop(slot)) {
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      continue;
    }

    // Drop the decoded frame when the consumer has not finished reading the
    // previously published projection. At most one projected frame is ever in
    // flight, so the render thread never reads a slot the producer is about to
    // overwrite (drop-newest at the project stage).
    if (!projected_consumed_.load(std::memory_order_acquire)) {
      decoded_pool_.release(slot);
      dropped_projected_.fetch_add(1, std::memory_order_relaxed);
      continue;
    }

    ProjectionParams params;
    {
      std::lock_guard<std::mutex> lock(params_mutex_);
      params = params_;
    }

    const int out_slot = projected_pool_.acquire();
    if (out_slot < 0) {
      decoded_pool_.release(slot);
      continue;
    }

    const int64_t start_ns = now_ns();
    Frame& in = decoded_pool_.at(slot);
    Frame& out = projected_pool_.at(out_slot);
    projector_->project(in, out, params);
    out.stage_ts_ns[kStageSdk] = in.stage_ts_ns[kStageSdk];
    out.stage_ts_ns[kStageDecode] = in.stage_ts_ns[kStageDecode];
    out.stage_ts_ns[kStageProject] = now_ns();

    {
      std::lock_guard<std::mutex> lock(stats_mutex_);
      project_timer_.add(out.stage_ts_ns[kStageProject] - start_ns);
    }

    decoded_pool_.release(slot);

    // Publish. The render thread owns the previous slot until it calls
    // release(), so the producer never frees it here.
    latest_slot_.store(out_slot, std::memory_order_release);
    projected_consumed_.store(false, std::memory_order_release);
  }
}

PipelineStats Pipeline::stats() const {
  std::lock_guard<std::mutex> lock(stats_mutex_);
  PipelineStats out;
  out.decode_p50_ns = decode_timer_.percentile(0.50);
  out.decode_p95_ns = decode_timer_.percentile(0.95);
  out.project_p50_ns = project_timer_.percentile(0.50);
  out.project_p95_ns = project_timer_.percentile(0.95);
  out.total_p50_ns = total_timer_.percentile(0.50);
  out.total_p95_ns = total_timer_.percentile(0.95);
  out.upload_p50_ns = upload_timer_.percentile(0.50);
  out.upload_p95_ns = upload_timer_.percentile(0.95);
  out.render_p50_ns = render_timer_.percentile(0.50);
  out.render_p95_ns = render_timer_.percentile(0.95);
  out.dropped_packets = decoded_ready_.dropped();
  out.dropped_frames = dropped_projected_.load();
  out.dropped_pool = dropped_pool_.load();
  out.fps = fps_;
  out.hardware_decoder = hardware_;
  return out;
}

void Pipeline::set_projection(const ProjectionParams& params) {
  std::lock_guard<std::mutex> lock(params_mutex_);
  params_ = params;
}

ProjectionParams Pipeline::projection() const {
  std::lock_guard<std::mutex> lock(params_mutex_);
  return params_;
}

bool Pipeline::latest(Frame& out, int& slot) {
  const int current = latest_slot_.load();
  if (current < 0) {
    return false;
  }
  out = projected_pool_.at(current);
  slot = current;
  return true;
}

void Pipeline::release(int slot) {
  if (slot >= 0) {
    projected_pool_.release(slot);
  }
}

void Pipeline::mark_consumed() {
  projected_consumed_.store(true, std::memory_order_release);
}

void Pipeline::record_latency(int64_t upload_start_ns, int64_t upload_end_ns,
                              int64_t render_end_ns, int64_t sdk_ns) {
  if (sdk_ns <= 0 || upload_end_ns <= upload_start_ns) {
    return;
  }
  std::lock_guard<std::mutex> lock(stats_mutex_);
  upload_timer_.add(upload_end_ns - upload_start_ns);
  render_timer_.add(render_end_ns - upload_end_ns);
  total_timer_.add(render_end_ns - sdk_ns);
}

cv::Mat Pipeline::distortion() const {
  if (!projector_) {
    return {};
  }
  return projector_->distortion();
}

void Pipeline::set_raw_view_enabled(bool enabled) {
  raw_view_enabled_.store(enabled, std::memory_order_relaxed);
}

bool Pipeline::latest_raw(cv::Mat& out) const {
  std::lock_guard<std::mutex> lock(raw_mutex_);
  if (raw_view_.empty()) {
    return false;
  }
  out = raw_view_;
  return true;
}

void Pipeline::set_extrinsics(const double rotation_deg[3],
                              const double translation[3]) {
  {
    std::lock_guard<std::mutex> lock(rig_mutex_);
    for (int i = 0; i < 3; ++i) {
      rig_.rear_rotation_deg[i] = rotation_deg[i];
      rig_.rear_translation[i] = translation[i];
    }
  }
  rig_dirty_.store(true, std::memory_order_release);
}

}  // namespace omni
