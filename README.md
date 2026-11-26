# Omnidirectional Projection

Standalone C++ application that reads the live dual-fisheye stream from an
Insta360 camera and renders it in a chosen projection with interactive
control. Replaces the ROS2 stack for the latency-critical part of the
pipeline.

## Requirements

- Ubuntu 22.04, g++ 11, CMake 3.22
- OpenCV 4.5, Eigen 3.4, yaml-cpp 0.7, GLEW 2.2, GLFW 3.3
- FFmpeg development libraries (libavcodec, libavformat, libavutil, libswscale)
- libva (VAAPI) for hardware decoding
- Insta360 CameraSDK 2.1.8 (vendored in `3rdparty/insta360_sdk`)

Install the missing system packages:

```bash
sudo apt install -y libglfw3-dev libglew-dev libopencv-dev libeigen3-dev \
  libyaml-cpp-dev libavcodec-dev libavformat-dev libavutil-dev \
  libswscale-dev libva-dev
```

## Build

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build
```

For the optional live MediaSDK panorama, provide an unpacked MediaSDK 3.1.5
directory containing `include/ins_realtime_stitcher.h` and `lib/libMediaSDK.so`:

```bash
cmake -S . -B build -DOMNI_MEDIA_SDK_ROOT=/path/to/MediaSDK
cmake --build build -j
```

The SDK module loads only when stitching is enabled. It uses the vendor's
private dependencies through a plain-buffer interface, keeping SDK OpenCV
objects out of the application. Do not add the MediaSDK library directory to
the application's global `LD_LIBRARY_PATH`. File replay works without MediaSDK.

In the view selector:

- **PnP virtual marker** shows only the selected marker in the tangent camera
  used by IPPE. Enter a marker ID, or -1 for the first detection. Optional corner
  numbers and normalized coordinates match the four points passed to PnP with
  an identity camera matrix. This is a perspective resampling, not a homography
  that forces the marker into a square. Detection still happens in the ERP.
- **SDK stitched (live)** displays the actual MediaSDK callback panorama.
  Stop the source, enable **Enable SDK stitching**, then Start. Default output
  is 960x480, `DYNAMICSTITCH`, FlowState off. It needs a connected camera and a
  supported GPU runtime. SDK errors and missing frames are shown explicitly.
- **Perspective virtual camera** lets you look around the full sphere: drag to
  change yaw/pitch; use the wheel to change horizontal FOV (5–170 degrees).
  Its inspection image does not replace the detector's ERP input.

Projection controls have both sliders and numeric inputs. In other views the
wheel magnifies the displayed image and dragging moves that magnified image;
use the yaw/pitch/roll controls to orient Dynamic ERP. Image zoom and pan do not
change the detector input. Reset restores orientation, FOV and display pan.

The view selector contains Raw, ERP, Dynamic ERP (manual / IMU),
Dynamic ERP (ArUco), PnP virtual marker, SDK stitched and Perspective virtual camera.

## Run

Live IMU stabilization of Dynamic ERP is available as an opt-in prototype.
It combines x-io Fusion with local background rotation correction and preserves
ArUco range/bearing in the physical camera frame. Start with the calibration and
hardware-check instructions in [docs/IMU_STABILIZATION.md](docs/IMU_STABILIZATION.md).

```bash
# Live camera stream (default when config has an empty source.file):
./build/omnidirectional_projection --config config/default.yaml
# Replay a recorded file instead of the camera:
./build/omnidirectional_projection --config config/default.yaml --source /path/to/video.mp4
# Also write a log file:
./build/omnidirectional_projection --config config/default.yaml --log run.log
```

`--source` accepts either the literal `camera` (force camera) or a path to a
video file. The source is otherwise taken from `source.file` in the config.

## Camera setup

The camera must have a micro-SD card inserted, be in dual-lens mode, and have
its USB mode set to Android. A udev rule must create `/dev/insta`:

```
SUBSYSTEM=="usb", ATTR{idVendor}=="2e1a", MODE="0777", SYMLINK+="insta"
```

The Insta360 SDK library is not on the default linker path; run with it
explicitly when using the camera source:

```bash
LD_LIBRARY_PATH=3rdparty/insta360_sdk/lib ./build/omnidirectional_projection --config config/default.yaml
```

Supported live resolutions (all 30 FPS): `3840x1920`, `2560x1280`,
`2240x1120`, `1920x960`. SDK timestamps are opaque until their unit and clock are verified; application timing uses monotonic clocks.


## Manual checklist

- [ ] Camera connected, press `Start`, raw fisheye is visible.
- [ ] Switch the view to ERP, the image is stitched with no visible seam.
- [ ] Move the pitch slider, the pole moves and the image rebuilds without
      freezing.
- [ ] Select 3840x1920, the Stats panel shows growth in `project` and `total`.
- [ ] Disconnect the camera mid-run, a banner appears and the application
      stays alive.

## Layout

```
src/core/      Frame, FramePool, RingBuffer, StageTimer, logging
src/geometry/  fisheye and equirectangular camera models
src/source/    IFrameSource: camera (SDK) and file (FFmpeg)
src/decode/    IDecoder: VAAPI with software fallback
src/project/   map builder, distortion map, CPU ERP projector
src/app/       config, pipeline, main
src/ui/        GLFW + ImGui application
```

## Optical-coordinate research workflow (2026-11-05)

Profiles now use schema version 2: **X right, Y down, Z forward**, referenced to the front lens. Legacy geometric profiles are rejected rather than silently reinterpreted. The default profile is explicitly uncalibrated.

- [Capture instructions (Russian)](docs/CALIBRATION_CAPTURE.md): chessboard printing, both lenses, validation recordings and ArUco series.
- [Project guide (Russian)](docs/PROJECT_GUIDE.md): geometry, implementation, terminology, profile migration and command reference.
- [Calibration manifest](config/calibration.example.yaml).
- [Paired experiment manifest](config/experiment.example.yaml).

```bash
./build/omnidirectional_projection --calibrate config/calibration.example.yaml
./build/omnidirectional_projection --experiment config/experiment.example.yaml
```

Replace example paths and measurements before running. Relative paths resolve from the manifest directory. GUI file playback loops by default and supports pause, step and reprojection while paused. Headless experiments default to one finite pass and export per-frame results, a summary table and selected illustrations. Repeated passes are reported separately.

The historical November 1 design/implementation documents are retained as history; the project guide describes the current behavior.

Automatic **Dynamic ERP (ArUco)** centers the previously detected target on the next processed ERP frame, with ID locking and single-lens seam protection where coverage permits. It is separate from IMU stabilization. See [setup, behavior and limitations](docs/DYNAMIC_ERP.md).
