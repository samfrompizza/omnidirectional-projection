> Historical MVP design. Superseded on 2026-11-05 by the implemented optical-coordinate research workflow in `docs/PROJECT_GUIDE.md`. In particular, the body axes, quaternion reference axis, calibration, queue ownership, playback and detection descriptions below are historical.

# Omnidirectional Projection — MVP Design

Date: 2026-11-01
Status: approved for implementation planning

## 1. Purpose

A standalone C++ application that reads the live dual-fisheye stream from an
Insta360 camera and renders it in a chosen projection, with interactive
control over the projection parameters. It replaces the existing ROS2 stack
(`insta360_ros_driver` + `insta360_perception`) for the latency-critical part
of the pipeline.

The application serves two goals:

1. **Research tool.** It is the instrument for the paper "Перспективы
   применения панорамных камер в задачах детекции и слежения для динамичных
   платформ". It must make the effect of projection choice on distortion
   visible and measurable, and it must report per-stage latency so the
   bottleneck can be identified rather than guessed.
2. **Foundation.** It is the base onto which detection and tracking will be
   added later (ArUco first, then learned detectors).

### Non-goals for the MVP

- GPU projection backend (interface is designed for it, implementation is not).
- Projections other than ERP and dynamic-ERP (tangent, Panini, stereographic).
- IMU/gyro stabilization.
- Detection and tracking.
- Video or screenshot recording.
- Camera HTTP preview endpoint and on-camera stitching comparison.

## 2. Constraints from the environment

Verified on the target machine:

| Item | Value |
|---|---|
| CPU | AMD Ryzen 7 5700U, 8 cores / 16 threads |
| GPU | Vega 8 iGPU (no NVIDIA, no CUDA) |
| HW video decode | VAAPI works: `VAProfileH264High`, `VAProfileHEVCMain`, `/dev/dri/renderD128` |
| FFmpeg | libavcodec 58.134.100, libavutil 56.70.100, libswscale 5.9.100 |
| OpenCV | 4.5.4 |
| Eigen | 3.4.0 |
| yaml-cpp | 0.7.0 |
| GLEW | 2.2.0 |
| GLFW | **not installed** — `apt install libglfw3-dev` required |
| Compiler / build | g++ 11.4.0, cmake 3.22.1 |
| Display | X11, `DISPLAY=:1` |

The camera is not always connected, so the application must be fully usable
with a recorded file as the source.

## 3. Architecture

### 3.1 Module layout

```
src/
  core/        Frame, FramePool, RingBuffer, StageTimer, Log
  geometry/    ported from insta360_geometry (Eigen + OpenCV only)
  source/      IFrameSource -> CameraSource | FileSource
  decode/      IDecoder -> VaapiDecoder | SwDecoder
  project/     IProjector -> ErpProjector (CPU), MapBuilder, DistortionMap
  ui/          App (GLFW + ImGui), ViewPanel
  app/         main.cpp, Config (yaml-cpp)
```

Each module has one responsibility and communicates through a narrow
interface. No module knows another exists except `app/main.cpp`, which
assembles them. This is what allows `ErpProjector` to be replaced by a GPU
implementation, or `TangentProjector` to be added, without touching anything
else.

### 3.2 Core types

`Frame` is a descriptor of a buffer, not an owner:

```cpp
struct Frame {
  uint8_t* data;
  int width, height, stride;
  PixelFormat fmt;          // BGR24 | NV12
  int64_t capture_ts_ns;    // from the SDK
  int64_t stage_ts_ns[5];   // sdk, decode, project, upload, render
  uint32_t seq;
};
```

`FramePool` is a fixed array of 12 slots, each with `std::atomic<bool> in_use`.
A slot is taken, filled, and its index is pushed into a `RingBuffer`. There is
no allocation and no `clone` in the hot path.

`RingBuffer<T>` is single-producer/single-consumer with `std::atomic<size_t>`
head and tail, capacity 4–8, drop-oldest policy: on overflow the writer
overwrites the oldest slot and increments `dropped`. No mutexes, no condition
variables.

### 3.3 Interfaces

```cpp
class IFrameSource {
public:
  virtual ~IFrameSource() = default;
  virtual bool start(const SourceConfig&) = 0;
  virtual void stop() = 0;
  virtual bool pollEncoded(EncodedPacket& out) = 0;  // false if no data
  virtual SourceInfo info() const = 0;               // resolution, encode type
};

class IDecoder {
public:
  virtual ~IDecoder() = default;
  virtual bool decode(const EncodedPacket&, Frame& out) = 0;
};

class IProjector {
public:
  virtual ~IProjector() = default;
  virtual void project(const Frame& in, Frame& out,
                       const ProjectionParams&) = 0;
};
```

`CameraSource` implements `ins_camera::StreamDelegate::OnVideoData` internally
and pushes packets into its own SPSC buffer; `pollEncoded` drains it.
`FileSource` reads a video file through `avformat` and emits the same packet
type, so the decoder cannot tell the two apart.

`ProjectionParams` is `{type, yaw, pitch, roll, fov, out_w, out_h}`. Its fields
are `std::atomic` so the UI thread can write them while the project thread
reads them once per frame.

### 3.4 Threads and buffers

```
[SDK callback]  --pkt-->  [decode]  --Frame-->  [project]  --Frame-->  [render]
  (SDK-owned)             (VAAPI)              (cv::remap)            (GL+ImGui)
```

Four threads, three boundaries, each boundary an SPSC ring buffer with
drop-oldest.

1. **SDK callback thread.** Not ours; must never block. `OnVideoData` copies
   the packet into the source's SPSC buffer and returns. No decoding, no logic.
2. **Decode thread.** Feeds packets to `avcodec_send_packet` /
   `avcodec_receive_frame`. Output is a `Frame` in a pool slot in BGR24.
3. **Project thread.** Applies `IProjector` to the newest ready frame, writes
   into another pool slot, publishes the index.
4. **Render thread.** GLFW main loop. Takes the freshest result,
   `glTexSubImage2D`, draws ImGui. Sliders live here.

Drop-oldest rather than blocking: if a stage cannot keep up, showing a fresh
frame with gaps is better than falling progressively behind. Lag does not
shrink by itself.

Ownership is strictly linear — a slot moves from stage to stage by index and is
released when evicted from a ring buffer or consumed by the next stage. No
`shared_ptr` in the hot path.

Project and render are deliberately kept as separate threads even though they
could be merged: the cost is one ring buffer, and the gain is the ability to
measure projection and upload latency separately, which the paper needs.

### 3.5 Copy elimination

This is the primary performance concern, based on the ROS2 experience where
the bottleneck was data movement rather than decoding.

1. **VAAPI to CPU.** Decode to `AV_PIX_FMT_NV12` (native for VAAPI), then a
   single `sws_scale` NV12 to BGR24 writing directly into a pool slot. No
   intermediate `av_hwframe_transfer_data` frame followed by a second
   conversion.
2. **Projection.** `cv::remap` with precomputed `CV_32F` maps, writing into a
   pool slot. Maps are rebuilt only when projection parameters change.
3. **CPU to GL.** `glTexSubImage2D` into an already-allocated texture, format
   `GL_BGR`, so no RGB conversion is needed.

### 3.6 Instrumentation

Every boundary stamps `Frame::stage_ts_ns`. Derived metrics:

```
t_decode  = ts[decode]  - ts[sdk]
t_project = ts[project] - ts[decode]
t_upload  = ts[upload]  - ts[project]
t_total   = ts[render]  - ts[sdk]
```

Each boundary also counts `dropped`. The GUI shows p50 and p95 for each metric.
These are the numbers behind the "resolution × latency" table and the answer to
"where is the bottleneck".

## 4. Projection

### 4.1 Coordinate conventions

- **Body frame:** +X along the front lens axis, +Y left, +Z down. This is the
  convention used by the ported `insta360_geometry` code (`ray_body = (erp.z,
  -erp.x, -erp.y)` in `EquirectangularCamera`, `opticalToBody = (r.z, -r.x,
  -r.y)` in `FisheyeCamera`) and by every downstream consumer (`MapBuilder`,
  `ErpProjector`).
- **ERP image:** `lon = (x/W)*2π − π`, `lat = (y/H)*π − π/2`;
  `ray = (cos(lat)sin(lon), sin(lat), cos(lat)cos(lon))`; +Z_erp is the image
  center and equals body +X.
- **Fisheye lens frame:** Z along the optical axis, X right, Y down.
  Equidistant model `r = f·θ`.

### 4.2 Single pipeline for all modes

```
for each output pixel (u,v):
  1. ray_erp  = erpPixelToRay(u, v, W, H)
  2. ray_body = R(yaw, pitch, roll) * ray_erp
  3. lens     = (ray_body.x >= 0) ? front : rear
  4. ray_lens = bodyToOptical(ray_body, lens)
  5. (px,py)  = equidistantProject(ray_lens, f, c)     // r = f*theta
  6. map_x[u,v] = px + offset_x ; map_y[u,v] = py + offset_y
```

Then `cv::remap(fisheye_frame, out, map_x, map_y, INTER_LINEAR)`.

Plain ERP is dynamic-ERP with `R = identity`. There is no second code path: one
projector, one map builder, one test suite.

### 4.3 Map cache

Maps are `CV_32F`, `out_h × out_w`, two arrays (`map_x`, `map_y`). They are
rebuilt only when `yaw`, `pitch`, `roll`, `fov`, `out_w`, `out_h`, lens
intrinsics, or input resolution change. A slider drag triggers a rebuild
(2–5 ms at 1920×960); every subsequent frame is a pure `cv::remap` (3–8 ms).

While a slider is being dragged (`ImGui::IsItemActive()`), maps are rebuilt at
half resolution; full resolution is restored on release. This keeps the UI
responsive at 3840×1920.

### 4.4 Seam blending

A hard `ray_body.x >= 0` split produces a visible seam. The MVP uses geometric
feathering:

- `w_front = smoothstep(-ε, +ε, ray_body.x)` with `ε ≈ 0.05` (about 3°).
- `out = w_front * front_sample + (1 − w_front) * back_sample`.
- Implemented as two `cv::remap` calls, one per lens, each with its own map,
  followed by a weighted blend using a precomputed `CV_32F` weight map.

Each remap covers roughly half the output pixels, so total work is comparable
to a single remap. Photometric seam blending (exposure and gain compensation)
is out of scope; geometric feathering is enough to avoid a visible line.

### 4.5 Slider semantics

- **yaw** — rotates the pole along the horizon; moves which direction lands at
  the ERP center.
- **pitch** — tilts the pole up or down. This is the main lever for the paper's
  pole-selection criterion: pitching the pole toward the region of interest
  moves the high-distortion poles away from it.
- **roll** — rotates the image in-plane; keeps the horizon level.
- **fov** — for ERP, controls the vertical extent (a cropped band); for a
  future tangent projection it is the real field of view.
- **zoom** — a view transform, not a projection change: crop a sub-region of
  the ERP and scale it up in the render stage. The projection math is
  untouched.

In the MVP the sliders are a manual view and zoom control. Automatic pole
selection is a later research step.

### 4.6 Distortion map

Computed at map-build time from the same `map_x`/`map_y`, so it costs nothing
per frame. For each output pixel the 2×2 Jacobian of `(u,v) → (px,py)` is
estimated by finite differences on the map arrays; the scalar measure is
`sqrt(|det J|)` (area scale). Stored as a `CV_32F` heatmap and shown as a view
mode in the curtain selector.

### 4.7 Extension points

- `FisheyeModel` is abstract; equidistant is the MVP implementation and
  Kannala-Brandt drops in later without redesign.
- `IProjector` is abstract; a GPU backend and additional projections are added
  as new implementations.
- `ProjectionParams` carries a hook for an automatic pole selector (unused in
  the MVP, present in the interface).

### 4.8 Reuse

The geometry math is ported from `insta360_perception/insta360_geometry`
(`EquidistantModel`, `FisheyeCamera`, `EquirectangularCamera`, basis
conversions). It depends only on Eigen and OpenCV, has no ROS dependency, and
already has six unit tests. The sources and tests are copied into
`src/geometry/`; the math is not re-derived.

## 5. GUI

One GLFW window. Left panel about 320 px wide, view area fills the rest.

**Left panel, top to bottom:**

1. **Source** — combo `Camera | File`, file path field and `Open`, resolution
   combo (3840x1920 / 2560x1280 / 2304x1152 / 1920x960), `Start` / `Stop`.
2. **View (curtain selector)** — `Raw fisheye` | `ERP` | `Dynamic ERP` |
   `Distortion map`. Future entries: `Tangent`, `Panini`.
3. **Projection** — sliders `yaw` (−180..180°), `pitch` (−90..90°), `roll`
   (−180..180°), `fov` (10..180°), `zoom` (1..8×), `out_w` / `out_h`, and a
   `Reset` button.
4. **Calibration** — `Read from camera`, `Load YAML`, `Save YAML`, and a
   read-only display of `fx, fy, cx, cy` per lens.
5. **Stats** — table of `fps`, `t_decode`, `t_project`, `t_upload`, `t_total`
   (p50/p95), `dropped` per stage, and the active decoder (`VAAPI` or `SW`).

**View area:** the selected view drawn as a full-size texture with
aspect-preserving letterbox. Mouse drag pans (adjusts yaw and pitch), wheel
zooms, keys `1..4` switch the view mode.

Sliders write into `std::atomic` fields; the project thread reads them once per
frame. The render thread never blocks on the project thread — it always draws
the last complete frame.

## 6. Configuration

Single YAML file `config/default.yaml`, read at startup with yaml-cpp and
written back from the GUI with `Save YAML`.

```yaml
source:
  type: camera            # camera | file
  file: ""                # path, if type: file
  resolution: 1920x960    # 3840x1920 | 2560x1280 | 2304x1152 | 1920x960
  bitrate: 524288

decode:
  prefer_hw: true         # VAAPI, else software
  vaapi_device: /dev/dri/renderD128

lens:
  front: { fx: 480.0, fy: 480.0, cx: 480.0, cy: 480.0 }
  rear:  { fx: 480.0, fy: 480.0, cx: 480.0, cy: 480.0 }
  model: equidistant      # equidistant | kannala_brandt (later)
  rotate_halves: true     # 90-deg rotation of halves (as in old driver)
  crop_size: 960

extrinsics:               # rear lens pose relative to front lens
  translation: [0.0, 0.0, -0.105]
  rotation_deg: [-0.5, 0.0, 1.1]

projection:
  type: erp               # erp | dynamic_erp
  yaw: 0.0
  pitch: 0.0
  roll: 0.0
  fov: 180.0
  out_width: 1920
  out_height: 960
  seam_feather_deg: 3.0

ui:
  view: erp               # raw | erp | dynamic_erp | distortion
  zoom: 1.0
```

Decisions:

- **Calibration is data, not code.** `lens.front` and `lens.rear` map directly
  onto `LensParams`. No hardcoded values in sources.
- **`Read from camera`** calls `PreviewParam::GetCalibration(i)` and attempts to
  parse the result. If the format turns out to be unusable, the button dumps
  the raw string to the log and YAML remains the working source. This is a
  cheap hypothesis check, not a dependency.
- **`extrinsics`** uses the same field names as the old
  `config/equirectangular.yaml`, so already-calibrated values can be reused.
- **`rotate_halves`** is a flag because on X2/X3 the raw stream arrives rotated
  while other models may not rotate it. Verified once by eye.
- **Validation on load:** `fx > 0`, `out_width` and `out_height` positive,
  `fov` in (0, 180], `resolution` from the allowed list. A violation produces a
  message naming the field and the expected range, and the application does not
  start.

## 7. Error handling

The application never crashes or hangs because of the camera. Every failure has
predictable behavior and is visible in the GUI.

1. **Camera not found or will not open.** `CameraSource::start()` returns
   `false` with a reason string. The GUI shows a banner "Camera not found —
   switch to File source"; the application keeps running and the user can open
   a file. No `exit(1)`.
2. **VAAPI unavailable or failing.** At startup `h264_vaapi` is tried; if
   `avcodec_open2` fails, fall back to the software decoder and log it. If
   VAAPI fails mid-stream, recreate the decoder once; on a second failure
   switch to software and show `decoder: SW (fallback)` in Stats. A
   `hw_failures` counter is shown.
3. **Corrupt packet or lost GOP.** An `avcodec_send_packet` error drops the
   packet and increments `decode_errors`. The decoder is not recreated, because
   the next keyframe restores the stream. If errors exceed 30 consecutive, the
   decoder is recreated.
4. **Camera disconnects mid-session.** `IsConnected()` is polled once per second
   in the decode thread; on failure the source is stopped and a banner "Camera
   disconnected" is shown. There is no automatic reconnect loop — the user
   presses `Start` manually.
5. **Buffers full.** Not an error but a normal mode: drop-oldest with a
   `dropped` counter in Stats. A steadily growing counter is the signal that a
   stage cannot keep up, which is exactly what the paper wants to show.
6. **Invalid config.** Handled at load, see section 6.
7. **GL or ImGui failure.** Window creation failure is the only case that exits
   with code 1 and a stderr message: without a window the application has
   nothing to do.
8. **Logging.** No logging library. Messages go to stderr with `INFO`, `WARN`,
   `ERROR` levels and timestamps. An optional log file is enabled with
   `--log <path>`.

Not in the MVP: telemetry, crash reports, automatic process restart, watchdog
thread.

## 8. Testing

Test what can be verified without a camera and without an eye. Everything else
is a manual checklist.

**Unit tests (GoogleTest, run through `ctest`):**

1. **Geometry** — the six tests ported from `insta360_geometry`
   (`test_equidistant_model`, `test_fisheye_camera`,
   `test_equirectangular_camera`, `test_erp_convention`, `test_lens_params`,
   `test_fisheye_model`). They cover the `pixel → ray → pixel` round trip.
2. **`RingBuffer`** — SPSC write and read, overflow with drop-oldest, `dropped`
   counter correctness, no loss in normal operation.
3. **`FramePool`** — slot acquire and release, no double issue, behavior on
   exhaustion.
4. **Map builder** — for a set of `(yaw, pitch, roll)` verify that `map_x` and
   `map_y` at the ERP center point to the expected fisheye location. Invariant:
   with `R = identity` the result matches plain ERP.
5. **Distortion map** — on a synthetic identity projection the measure is
   constant; on ERP it grows toward the poles.
6. **Config** — YAML parsing, defaults, rejection of invalid values.

**Integration test without a camera:**

7. **`FileSource` + decoder + projector** on a short test video (a few seconds,
   1920x960): run N frames, verify non-empty output frames of the right size,
   `dropped == 0`, and `t_project` within a reasonable budget. This is the only
   test that catches "it compiles but does not actually work".

**Manual checklist (in README):**

- camera connected, `Start`, raw fisheye visible;
- switch curtain to ERP, image stitched with no visible seam;
- move the pitch slider, pole moves and the image rebuilds without freezing;
- select 3840x1920, Stats shows growth in `t_project` and `t_total`;
- disconnect the camera mid-run, banner appears, application stays alive.

Not tested in the MVP: visual stitching quality (subjective), calibration
accuracy (needs a real calibration set), performance on other machines.

## 9. Dependencies

| Dependency | Role | Source |
|---|---|---|
| Insta360 CameraSDK 2.1.8 | camera discovery, live stream | `libCameraSDK.so` + headers, copied from `~/ros2_ws/src/insta360_ros_driver` |
| FFmpeg (libavcodec, libavformat, libavutil, libswscale) | H.264/H.265 decode, file demux | system |
| libva | VAAPI hardware decode | system |
| OpenCV 4.5.4 | `remap`, `Mat`, image ops | system |
| Eigen 3.4.0 | geometry math | system |
| yaml-cpp 0.7.0 | configuration | system |
| GLFW 3.3 | window and input | system, **must be installed** |
| GLEW 2.2.0 | GL function loading | system |
| Dear ImGui | GUI widgets | vendored in `3rdparty/` |
| GoogleTest | unit tests | system or vendored |

No other frameworks. No ROS, no Qt, no SDL, no logging library, no
serialization library.

## 10. Build

CMake, C++17, single executable `omnidirectional_projection` plus a test
executable. `3rdparty/imgui` is added as a subdirectory. The SDK is linked from
`3rdparty/insta360_sdk/` (library and headers copied into the repository so the
build does not depend on `~/ros2_ws`).

```
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build
./build/omnidirectional_projection --config config/default.yaml
```

## 11. Open questions deferred to implementation

- Whether `PreviewParam::GetCalibration(i)` returns anything usable. The
  `Read from camera` button answers this; YAML is the fallback either way.
- Whether the raw stream is rotated 90° on the target camera model. The
  `rotate_halves` flag answers this by eye.
- Actual CPU cost of projection at 3840×1920. The Stats panel answers this; if
  it does not fit the frame budget, the GPU backend moves up in priority.
