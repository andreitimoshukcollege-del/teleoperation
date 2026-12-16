# The scan's calibration file

`python -m teleop_recon calibrate` writes it at the start of every session
(docs/adr/0040 amendment 3, step S0). The scan builder reads it. This page is the
specification. `teleop_recon/calib/schema.py` is its one writer and reader, and
`schema.read(path)` validates a file.

Format `"teleop-recon-calib"`, version 1. Version 1 changes only by adding keys:
a reader ignores keys it does not know. Renaming or removing a key, or changing
what a key means, needs version 2.

## Conventions

- **base**: the JetRover's URDF `base_link` (`robot/jetrover/urdf/jetrover.urdf`).
  ROS convention: x forward, z up, metres.
- **Joint angles**: URDF joint angle = joint-state reading + `joint_offsets_deg[motor id]`.
  The readings are the `robothost.jlog` FR values (radians). The motor ids map to joints
  as follows: `"1"` base_yaw, `"2"` proximal, `"3"` distal, `"4"` wrist, `"5"` roll,
  `"10"` gripper.
- **Gripper**: hold the gripper's fingers fixed (the 2026-12-03 footage shows motor 10
  not moving the jaws). The URDF's gripper and fingers are wrong: the real pad tips sit
  13 to 27 mm nearer the wrist than the URDF's. Do not fit or score against them.
- **Cameras**: OpenCV convention: x right, y down, z forward.
- **Transforms**: 4x4 row-major nested lists. `T_a_b` maps coordinates in frame b to
  coordinates in frame a. So `T_base_cam` is the camera's pose in base: a point
  `p_base = T_base_cam @ p_cam`.
- **Images**: the files exactly as `just femto-record` wrote them. Colour is 1280x720
  JPEG. The Femto's depth is a 512x512 16-bit PNG in mm (WFOV binned). The DaBai's depth
  is 1024x768 mm.

## Top level

| key | type | meaning |
|---|---|---|
| `format`, `version` | str, int | `"teleop-recon-calib"`, `1` |
| `created_utc` | str | ISO 8601 UTC |
| `robot` | str | `"jetrover"` |
| `urdf_sha256` | str | sha256 of the URDF file the poses and offsets were fitted with. A reader with a different URDF must refuse the file |
| `joint_offsets_deg` | {motor id: deg} | added to the readings (see Conventions). A missing id means 0 |
| `cameras` | {id: camera} | `"left"`, `"right"` (Femto Bolts), `"wrist"` (the DaBai on the wrist) |
| `source` | object | inputs: `recording`, `take`, `last` (the previous calibration), `robot` (the robot calibration the offsets and wrist mount came from), each a path or null |
| `fit` | object | `tool`, `git` (commit), `seconds` (wall time), `started_utc` |
| `pass` | bool | every check of every camera passed. Do not build a scan from a file with `pass` false |
| `notes` | [str] | optional, free text |

## Camera

| key | type | meaning |
|---|---|---|
| `kind` | `"femto"` or `"wrist"` | |
| `serial` | str | the device serial from the recording's `calibration.json`. Device-level values (intrinsics, `T_color_depth`, depth bias) belong to this serial |
| `streams.color`, `streams.depth` | stream | see below. `depth` may be missing |
| `T_color_depth` | 4x4 | depth camera to colour camera, the fitted value (the Femto's factory matrix is not a rotation, see Notes) |
| `checks` | {name: check} | see Checks |
| `fit` | object | `method`: `"refit-cold"`, `"refit-warm"`, `"checked"` (the pose passed the session's checks unchanged), `"carried"` (taken over without a check: only for the wrist mount when a check could not run, which also fails `pass`), or `"default"` (a robot calibration file, not a session). Plus method details (`seconds`, `holds`, the start pose's source) |

## Stream

| key | type | meaning |
|---|---|---|
| `width`, `height` | int | image size in pixels |
| `K` | [fx, fy, cx, cy] | pinhole intrinsics of the raw image, pixels. Pixel centres are integers (OpenCV) |
| `distortion` | {model, coeffs} | `model` `"opencv8"`. `coeffs` are [k1, k2, p1, p2, k3, k4, k5, k6] in `cv2.projectPoints` order. Undistort with `cv2.initUndistortRectifyMap(K, coeffs, None, K, size)` and project into the rectified image with the plain pinhole `K` |
| `pose` | pose or null | null = unknown (a robot calibration file holds no Femto pose) |
| `time` | {clock, offset_s} | when the frame was taken, as a joint-log time (below) |
| `depth_bias` | {s, a_m} | depth streams only: true depth in metres = `s * d + a_m`, where d is the PNG value / 1000 |
| `source` | str, optional | `"femto-record"` (the default: the frames and `index_<stream>.csv` that `just femto-record` writes) or `"camerahost"` (the robot's CameraHost: the take's `camera.jlog` `VF` lines and the `camera/<name>.rgb.frames` sidecar). Since 2026-12-15 the wrist colour comes through CameraHost at 640x360 and there is no wrist depth |

**Pose.** It takes one of two forms:

- `{"frame": "base", "T_base_cam": 4x4}`: a camera fixed for the session (a Femto).
- `{"frame": "link", "link": "wrist_link", "T_link_cam": 4x4}`: a camera on the arm. At
  joint readings q, `T_base_cam = FK(q + offsets)[link] @ T_link_cam`.

**Time.** A frame's time on the joint log's clock (CLOCK_MONOTONIC, seconds) is computed
from its row in `index_<stream>.csv`:

- `global_ts_us` (Femto): `t = (global_ts_us * 1000 - (host_realtime_ns - host_mono_ns)) / 1e9`.
- `system_ts_us` (DaBai): the same formula with `system_ts_us`. The host arrival time
  trails the SDK's time by 0 to 380 ms, so do not use it.
- `host_mono_ns`: `t = host_mono_ns / 1e9`.
- `camerahost_sensed_ns` (CameraHost): field 4 of the take's `camera.jlog` line
  `VF|queued_ns|frame|sensed_ns|flags|<name>.rgb:offset:length`, `t = sensed_ns / 1e9`.
  CameraHost stamps it from V4L2's buffer time (start of exposure) on the Jetson's
  CLOCK_MONOTONIC, the clock the joint states use; the line's first field is when the
  frame was queued, a median 32 ms later.

`time` may also carry `spread_s` (how far the offset is known: the interquartile half-width
of the measurements, seconds) and `method` (how it was measured).

The joint readings that match the frame are the readings at `t + offset_s`, linearly
interpolated. The Femto's offset is +0.040 s. The DaBai SDK colour's was -0.079 s on
2026-12-03 (the arm was where it was 79 ms before the SDK stamped the frame). The
CameraHost wrist colour's is measured every session (see the file's `method`).

## Checks

Each check is `{value, threshold, compare, unit, pass, detail?}`. `value` and `threshold`
are null when the check could not run, and then `pass` is false. A check never uses a
reference built from the camera's own frames.

| camera | check | what it measures | threshold |
|---|---|---|---|
| femto | `arm_outline_px` | the URDF arm's outline (the proximal and distal links, the green ones) against the green arm's edges in the colour frames: the median over frames of each frame's median distance in pixels, clamped at 20. The spike's metric (calib2 `arm_metrics`). When the pose was refitted, each frame is scored with a fit that did not use its hold (2-fold) | 3.0 px |
| femto | `arm_depth_mm` | the Femto's depth of the moving arm against the URDF arm at the same joints: the median distance in mm from the arm's depth points to the posed model | 8 mm |
| wrist | `wrist_mount_shift_mm`, `wrist_mount_rot_deg` | the wrist depth camera's scene, at the hold poses, registered to the Femtos' depth of the same scene: one rigid correction to the mount shared by every hold, its translation in mm and rotation in degrees. It catches a moved or rotated camera, and a wrong wrist-joint offset | see `detail` |
| wrist | `wrist_scene_mm` | the same registration made per hold: the median over holds of the scene's displacement (mm) before correction. It catches wrong joint offsets as well | see `detail` |
| wrist | `wrist_plane_mm` | when there are no Femtos: the wrist depth's support plane against the plane the robot stands on (height and tilt only; the rest is listed as unobservable in `detail`) | see `detail` |

A wrist check that fails stops the scan. The robot has changed (the camera moved, or a
servo was replaced), and a full calibration is a separate session (ADR 0040 amendment 3).

## Notes for readers

- **Femto colour from depth.** `T_base_color = T_base_depth @ inv(T_color_depth)`. Both
  poses are in the file. The factory `depth_to_color` matrix's row 0 has norm 0.994, so
  it is not a rotation. The fitted `T_color_depth` divides that row by its norm, and the
  colour `K` carries the factor in fx. Use the file's values, not the factory's.
- **Wrist colour and depth** are both link poses, so the robot's joints at the frame's
  time decide where they are.
- **Static scene.** A Femto pose holds for one session only: the Femtos travel with the
  robot.

## Example

A shortened file (matrices cut):

```json
{
 "format": "teleop-recon-calib", "version": 1, "created_utc": "2026-12-16T10:00:00Z",
 "robot": "jetrover", "urdf_sha256": "e618d0a2...",
 "joint_offsets_deg": {"1": 2.354, "2": -7.174, "3": -0.061, "4": -0.439, "5": 0.0, "10": 0.0},
 "cameras": {
  "left": {"kind": "femto", "serial": "CL8K14101J3",
   "streams": {
    "color": {"width": 1280, "height": 720, "K": [743.96, 748.08, 648.16, 369.67],
              "distortion": {"model": "opencv8", "coeffs": [0.0741, -0.1013, -0.0003, 0.0001, 0.0411, 0, 0, 0]},
              "pose": {"frame": "base", "T_base_cam": [[...]]},
              "time": {"clock": "global_ts_us", "offset_s": 0.04}},
    "depth": {"width": 512, "height": 512, "K": [252.47, 252.42, 267.45, 258.55],
              "distortion": {"model": "opencv8", "coeffs": [...]},
              "pose": {"frame": "base", "T_base_cam": [[...]]},
              "time": {"clock": "global_ts_us", "offset_s": 0.04},
              "depth_bias": {"s": 0.99479, "a_m": 0.00417}}},
   "T_color_depth": [[...]],
   "checks": {"arm_outline_px": {"value": 1.9, "threshold": 3.0, "compare": "<=", "unit": "px", "pass": true}},
   "fit": {"method": "refit-cold", "seconds": 95.0}},
  "wrist": {"kind": "wrist", "serial": "CH27543008L",
   "streams": {"color": {"...": "...", "pose": {"frame": "link", "link": "wrist_link", "T_link_cam": [[...]]},
                         "time": {"clock": "system_ts_us", "offset_s": -0.0792}},
               "depth": {"...": "..."}},
   "checks": {"wrist_mount_shift_mm": {"value": 4.1, "threshold": 10.0, "compare": "<=", "unit": "mm", "pass": true}},
   "fit": {"method": "checked"}}
 },
 "source": {"recording": "...", "take": "...", "last": null, "robot": "teleop_recon/calib/data/jetrover-robot.json"},
 "fit": {"tool": "teleop_recon calibrate", "git": "...", "seconds": 180.0},
 "pass": true
}
```

## Robot calibration file

`teleop_recon/calib/data/jetrover-robot.json` uses the same format. It holds no Femto
pose (`pose` null), and every camera's `fit.method` is `"default"`. It carries
everything that stays put between sessions:

- the joint offsets (calib2 `ALL_kc`, 2026-12-03);
- the wrist camera's mount: colour from calib3 W3 (`mount_W3.json`), depth from calib2
  `ALL_kc` X_depth;
- each Femto's device values by serial: colour K, `T_color_depth`, depth bias.

`calibrate` starts from this file, or from `--robot FILE`, or from `--last`'s robot part.
Rebuild it with `python -m teleop_recon.calib.spike_import` after a full calibration.
