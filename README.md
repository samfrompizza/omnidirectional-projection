# Omnidirectional Projection

A C++17 application for experimenting with panoramic vision on Insta360 dual-fisheye video. It takes a live camera stream or a recording, builds equirectangular and virtual perspective views, and detects ArUco markers with range and bearing estimates.

- **Camera geometry.** Equidistant or calibrated fisheye models, spherical reprojection, interactive Dynamic ERP and virtual-camera views.
- **Marker perception.** ArUco detection with a tangent-camera PnP view for inspecting the pose-estimation inputs.
- **Video and timing.** FFmpeg replay, optional VAAPI decoding and per-stage timing for projection and processing.

## Replay without the camera SDK

On Ubuntu 22.04, install GCC, CMake 3.22 or newer, and the system libraries:

```sh
sudo apt install build-essential cmake pkg-config libglfw3-dev libglew-dev \
  libopencv-dev libeigen3-dev libyaml-cpp-dev libavcodec-dev \
  libavformat-dev libavutil-dev libswscale-dev libva-dev
```

From the repository root, build, run the tests and open a dual-fisheye recording:

```sh
cmake -S . -B build-replay -DOMNI_WITH_CAMERA=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build-replay -j
ctest --test-dir build-replay --output-on-failure
./build-replay/omnidirectional_projection --config config/default.yaml --source /path/to/video.mp4
```

## Live camera build

The live backend uses Insta360 CameraSDK 2.1.8. CMake expects the SDK headers and library under `3rdparty/insta360_sdk`. Follow the [camera setup](#camera-setup) below before starting a live stream.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DOMNI_WITH_CAMERA=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

## Technical notes

- [Projection and calibration guide](docs/PROJECT_GUIDE.md)
- [ArUco-driven Dynamic ERP](docs/DYNAMIC_ERP.md)
- [Calibration capture workflow](docs/CALIBRATION_CAPTURE.md)

## Live stitching and view modes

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
its USB mode set to Android. Configure the local udev rule for USB vendor ID `2e1a` to create `/dev/insta` and grant access to the user running the application.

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
