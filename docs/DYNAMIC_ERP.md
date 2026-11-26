# Dynamic ERP (ArUco)

Automatic target centering is a separate view from **Dynamic ERP (manual / IMU)**.
It works with a live dual-fisheye camera and file playback, without IMU data.
It cannot be combined with IMU stabilization. Existing `dynamic_erp` profiles
and the static/manual paired experiment CLI retain their original meaning.

## Use

1. Stop the pipeline and select **Dynamic ERP (ArUco)**.
2. Set yaw/pitch/roll to the initial acquisition view. Use an ERP vertical FOV
   of 180 degrees when acquisition must cover all latitudes.
3. Enter the target ID (0–249). With **−1**, acquisition chooses the largest
   detected contour; equal areas are resolved by the smaller ID. The acquired
   ID stays locked even when another marker becomes larger.
4. Set the measured marker side in metres (default 0.15). The dictionary is
   `DICT_6X6_250`. Start the camera or video.
5. **Searching**, **Tracking**, and **Lost** describe the target state. Detection
   always runs in this mode, including when the ArUco overlay is disabled.
   Image zoom/pan only affect display, not the detector input.
6. **Reset target** restores the configured initial orientation and ID policy.
   Changing the target ID also resets acquisition. Initial angles are editable
   while stopped; the ordinary projection Reset button zeroes those angles.

The direction measured on processed frame N determines the projection of the
next processed frame. That previous direction is placed at `(width/2,height/2)`,
on the equator and opposite the ERP longitude cut. A moving marker on frame N+1
can therefore be off-center: there is no prediction or smoothing. The shortest
rotation transports the previous view axes, avoiding extra rotation about the
target direction. Exact half-turns use the previous right axis.

The direction for centering is the normalized sum of the four corner rays in
physical camera coordinates. Centering does not require a successful PnP pose.
Pose and range still use the exact per-frame `camera_from_view` matrix. The
detection status reports distance in metres for each detected ID, or the PnP
failure reason when the pose is invalid. Set the actual measured marker side
for a correctly scaled distance.

When the target disappears, orientation and the last protected lens region are
held. Only the same ID resumes tracking; other markers do not steal the target.
There is no scan over other orientations. A marker initially split by the ERP
cut or outside a cropped vertical FOV may need a different initial view.

Pause does not advance the controller. Reprojecting a paused frame (for example,
after changing marker side) retains that frame's orientation; Step processes
one new source frame. Reset on a paused frame displays the initial view and
waits for a new source frame before updating the controller. Each file loop,
restart, mode transition, ID change, or lens geometry change starts acquisition
afresh. Frame drops use the last processed observation, without replaying
observations or depending on UI frame rate.

## Physical lens seam

The ERP longitude cut and the physical lens seam are different. Rotation alone
cannot move an object away from the physical seam. Automatic mode additionally
requests a single source lens for a spherical cap around the last target:

- Radius: 1.25 times the farthest corner angle, plus 2 degrees.
- Both lens models, usable FOVs, rear rotation, and input image bounds are checked
  for the whole cap, with a one-pixel interpolation reserve. A conservative
  boundary bound also covers regions hidden by a cropped ERP.
- A suitable previously selected lens is retained. Otherwise the lens with the
  larger minimum angular FOV margin is selected, with front winning a tie.
- Inside the cap, weights are exactly one lens. A smooth two-degree transition
  outside the cap rejoins the normal seam blend. Invalid source pixels are never
  forced into use by the transition.

**Seam unavoidable** means neither lens covers the entire protected cap. Normal
stitching is used and recognized targets can still update centering. The message
refers to the region requested for the displayed frame, based on the preceding
observation. Acquisition has no protected cap until its first observation.
Fast target motion can leave the protected region.

Default and current uncalibrated ONE RS profiles declare 180-degree lens FOVs.
They do not establish usable overlap across the physical seam. This feature does
not enlarge those FOVs, calibrate optical overlap, correct parallax, or guarantee
that a marker at an actual lens boundary becomes readable.

## Profile and implementation

Optional additions to schema version 2:

```yaml
projection:
  type: dynamic_erp_aruco
  yaw: 0
  pitch: 0
  roll: 0
  fov: 180
  out_width: 1920
  out_height: 960
  seam_feather_deg: 3
dynamic_erp:
  target_id: -1
  side_m: 0.15
ui:
  view: dynamic_erp_aruco
```

Angles in `projection` remain the acquisition seed when saving a live profile;
the runtime tracking matrix and lens selection are transient. Old files without
`dynamic_erp` retain the default target settings. A profile combining this view
or projection with `stabilization.enabled: true` is rejected.

The project thread owns `DynamicErpTracker` and performs projection, detection,
and next-frame controller update in order. Published frames own immutable
analysis containing detections, target state, lens choice, and timings. The UI
uses that analysis without a second detector invocation. Runtime target options
and reset requests are synchronized with projection options.

Stats show **ArUco + pose**, **target tracking**, and **process (all)**. The last
includes map rebuild, remap/blend, detection, and controller update. Existing
queue/decode/map-rebuild timings remain separate; displayed total latency also
includes presentation. Automatic rotation can rebuild maps every processed
frame, so performance depends on output resolution and CPU thread settings.

## Verification

`test_dynamic_erp` covers geometric centering, pole/cut/half-turn cases, ID locking,
loss/reset, single-lens protection and fallback, cropped fields and source bounds,
independently rendered moving ArUco at 1920×960, and headless pipeline behavior
including pause, loop, mode changes, geometry changes, and restart. The moving
fixture prints processing p50/p95 for its eight-frame sequence with OpenCV set
to one thread. It excludes fixture rendering and video decoding; it is a small
synthetic timing sample, not sustained camera FPS or hardware accuracy evidence.

Run the complete CTest suites in the regular build and an
`-DOMNI_WITH_CAMERA=OFF` build. Physical camera tracking and optical overlap
quality need separate recordings and calibration validation.

Verification on 2026-11-17: Release builds with CameraSDK enabled and disabled
each passed all 26 CTest targets, including the nine Dynamic ERP scenarios.
A separate eight-frame 1920×960 run with one OpenCV thread measured processing
p50 **265.3 ms**, p95 **377.6 ms**, using nearest-rank percentiles and including
the initial map build. These figures exclude source rendering, decoding and GUI
presentation. Real-camera tracking and seam readability have not been validated.
