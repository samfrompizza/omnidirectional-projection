# IMU stabilization: live prototype

This mode suppresses angular shake while following slower camera turns. It uses
the application's direct dual-fisheye → Dynamic ERP projection. The independent
MediaSDK panorama and its FlowState settings are unchanged.

## Start

Launch with `./build/omnidirectional_projection --config config/imu.example.yaml`
for a separate example profile, or enable the option in the existing profile.

1. Stop the source and select the live camera.
2. Enable **Enable IMU stabilization**. This selects **Dynamic ERP (manual / IMU)**.
3. Start. Hold the camera still for at least two seconds.
4. When prompted, rotate it around all three axes, varying the speed. Keep
   textured stationary surroundings visible to both lenses. Pure rotation is
   preferable during calibration.
5. Calibration needs at least 40 suitable image intervals, excitation around all
   three axes, and an identifiable video–IMU time offset. Otherwise compensation
   remains held and the panel explains what is missing.
6. Once **IMU + background** or **IMU only** appears, enable the ArUco overlay and
   set the actual marker side length. **Save settings/profile** saves sensor
   alignment, acceleration scale, gyro bias and time offset.

**Recalibrate IMU** restarts sensor calibration. Changing the camera, SDK or image
preparation convention requires a new calibration. Lens intrinsics need separate
optical calibration; IMU calibration does not establish metric ArUco accuracy.

Smoothing defaults to 0.5 seconds, adjustable between 0.05 and 3 seconds. Larger
values suppress more shake and increase lag during intentional turns. Manual
yaw/pitch/roll selects the view relative to the smoothed camera orientation.

## Data, time and coordinates

Callbacks enqueue raw IMU samples. A bounded 1024-sample queue never waits for the
image worker; overflow signals a discontinuity. The worker retains at most
30 seconds / 12000 samples and consumes IMU even when video frames are dropped.

**Hardware observation, ONE RS / CameraSDK 2.1.8:** video and gyro timestamps are
milliseconds, IMU rate is approximately 500 Hz, and stationary acceleration has
magnitude approximately 1 g. This differs from the microsecond contract described
in local MediaSDK headers.

`source.sdk_timestamp_scale_ns` converts the CameraSDK counter to nanoseconds:

- `1000000`: milliseconds, the verified default for this ONE RS.
- `1000`: microseconds, for an SDK/backend that actually supplies them.
- `1`: nanoseconds.

Verify measured IMU rate and video elapsed time against wall time after changing
camera/SDK. Accelerometer g versus m/s² is checked at rest. Angular velocity is
required in rad/s. Implausible values are rejected.

Timestamps pass through the FFmpeg parser/decoder with the access unit they
describe. Frames without a matching timestamp are invalid for stabilization.
The latest callback is never used as their capture time. The convention is
**IMU time = frame time + time_offset_ns**. Calibration searches ±250 ms in 5 ms
steps and rejects poorly constrained solutions. Exposure metadata is collected;
no undocumented exposure-centre correction is assumed.

Orientations use quaternions and matrices. With `R_WC` mapping physical camera
coordinates into the estimator's local reference:

~~~text
R_WV = smooth(R_WC) * R_user
R_CV = transpose(R_WC) * R_WV
~~~

`R_CV` maps output ERP rays into the physical optical frame: X right, Y down,
Z forward. The exact matrix is saved with its frame and used by ArUco and derived
views. Distance and direction remain in the physical camera frame.

ERP ray grids are cached, attitude-dependent maps update in parallel, and
diagnostic density/stretch maps are computed only on request. The final ERP
samples the lenses once, without an intermediate rotated ERP image.

## Background correction and limitations

Sparse pyramidal Lucas–Kanade flow tracks both prepared fisheye halves.
Spherical-bearing RANSAC estimates common rotation. Spatial quotas,
forward/backward tracking checks, distributed support in both lenses and
agreement with IMU reject unreliable corrections. Recognised DICT_6X6_250 markers
are excluded from feature seeding because they may be moving targets.

Moving objects are expected. When stationary background is insufficient, the
system falls back to IMU while ArUco detection continues. A coherent moving
foreground dominating both lenses is ambiguous: background identification
cannot be guaranteed. Strong parallax, blur, repetitive texture and poor light
also reduce confidence.

The pinned MIT-licensed x-io Fusion AHRS rejects inconsistent accelerometer
directions; an additional magnitude gate suppresses correction during linear
acceleration. Stationary initialization estimates gyro bias. Accepted background
rotation slowly refines bias during operation.

This is local rotational stabilization without a world map, loop closure or
absolute heading reference. It does not guarantee zero long-term yaw drift.
Translation, parallax, exposure blur and rolling shutter are not corrected by a
single frame rotation.

IMU gaps or missing frame timestamps hold the last compensation. Images and the
detector continue; the panel reports degradation. Re-entry preserves the current
transform to avoid an abrupt jump. Uncalibrated sessions do not silently apply an
assumed IMU-axis mapping.

## Diagnostics

~~~bash
./build/omnidirectional_projection --imu-check
./build/omnidirectional_projection --stabilization-check config/session.yaml 60
~~~

The first command reads eight seconds and reports IMU rate, acceleration norm,
dispersion, gaps and timestamp ranges. Keep the camera still.

The second runs the full live pipeline and ArUco without a window. Hold still,
rotate around three axes, then shake gently before stationary textured
surroundings. Its diagnostic marker side is 0.15 m. Successful calibration saves
a separate profile to `/tmp/omni-imu-live.yaml` and never overwrites the input.
No IMU/video dataset is recorded.

Compare off/on for stationary jitter, deliberate turns, moving markers, occluded
background and recovery. Assess image shake, detection availability, range
scatter, FPS and delay separately. Ordinary videos have no sensor stream, so
this live feature is unavailable in file replay.

## Build

Fusion's pinned revision is in `3rdparty/Fusion/UPSTREAM.md`.
Tracking uses the static `libopencv_video.a` archive from the OpenCV development
package. On Ubuntu 22.04 the shared video library also loads DNN/Protobuf, which
collides with CameraSDK's private exported Protobuf and crashes before `main()`.
Only needed tracking objects are linked; DNN/system Protobuf are not introduced.


## Initial validation, 2026-11-12

- Release builds with CameraSDK/optional MediaSDK and without CameraSDK pass all
  25 CTest targets, including 11 stabilization scenarios, fragmented video chunks,
  reordered B pictures and matrix-aware ArUco geometry.
- Synthetic tests recover a known 35 ms offset and nontrivial IMU-axis rotation,
  reject insufficient excitation and moving scene rotation inconsistent with IMU,
  preserve smooth turns and reduce 3 Hz shake RMS by more than two times.
- On the connected ONE RS, IMU samples arrive at approximately 500 Hz. A two-second
  stationary phase followed by varied rotations completed calibration, estimating
  a +25 ms video–IMU offset. The live pipeline switched between IMU + background
  and IMU-only without losing compensation.
- A subsequent quiet-scene run had zero IMU gaps/rejected measurements and 0–1 ms
  estimator age. Accepted background pairs (82) gave angular RMS/frame of 0.1093°
  before compensation and 0.0405° after it (ratio 0.371).
- During the faster shake run, most visual estimates were unavailable. Its 23
  accepted pairs gave 0.4527° raw and 0.4562° residual. These sparse samples do not
  establish shake suppression; that condition needs further visual validation.
- Output 1920×960 with ArUco enabled processed approximately 9–10 frames/s in the
  calibrated runs. The CPU projection path needs further optimization for 30 fps.
- No ArUco markers were detected in these hardware runs. Physical range accuracy
  and marker detection improvement have therefore not been demonstrated.

These are prototype diagnostics from accepted model-based background rotations,
not independent motion ground truth or publication-ready experimental results.
A local measured profile is saved as `config/imu.one-rs.local.yaml`; local device
profiles are ignored by git and do not replace `config/session.yaml`.

ASan/UBSan and LeakSanitizer cover the stabilization and software decoder paths.
The hardware decoder test passes its functional assertions but LeakSanitizer
reports 2136 bytes allocated inside the external Radeon VAAPI/AMDGPU drivers;
that driver leak is not treated as a passing leak check.

The separate **Dynamic ERP (ArUco)** view performs target-driven reorientation and cannot be combined with IMU stabilization. Use the manual / IMU view for compensation.
