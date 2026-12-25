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
CameraHost wrist colour's is measured every session from image motion: per move between
holds, the mean absolute difference of consecutive frames against the joints' speed, the
lag that maximises their normalized cross-correlation (grid -0.30 to +0.30 s in 5 ms
steps); the offset is the median over moves whose correlation exceeds 0.5 (at least
three), `spread_s` the interquartile half-width. On 2026-12-15 it was +0.040 s (spread
0.015 s, 17 moves). When it cannot be measured the default +0.040 s is written, with
`method` saying so. The same method on a Femto, whose offset is known (+0.040 s), gave
+0.035 s.

## Checks

Each check is `{value, threshold, compare, unit, pass, detail?}`. `value` and `threshold`
are null when the check could not run, and then `pass` is false. A check never uses a
reference built from the camera's own frames.

| camera | check | what it measures | threshold |
|---|---|---|---|
| femto | `arm_outline_px` | the URDF arm's outline (the proximal and distal links, the green ones) against the green arm's edges in the colour frames: the median over frames of each frame's median distance in pixels, clamped at 20. The spike's metric (calib2 `arm_metrics`). When the pose was refitted, each frame is scored with a fit that did not use its hold (2-fold). "Green" is HSV hue 40-90, saturation over 90, value over 20: at the spike's 50 a camera that sees the arm dark kept only patches of it, and the edges between them were fitted and scored as its outline (2026-12-20, right Femto) | 3.0 px |
| femto | `arm_depth_mm` | the Femto's depth of the moving arm against the URDF arm at the same joints: the median distance in mm from the arm's depth points to the posed model | 8 mm |
| wrist | `wrist_mount_shift_mm`, `wrist_mount_rot_deg` | the wrist depth camera's scene, at the hold poses, registered to the Femtos' depth of the same scene (only Femtos that passed their own checks): one rigid correction to the mount shared by every hold (robust: Cauchy 3 mm, residuals past 15 mm get no weight), its translation in mm and rotation in degrees. It catches a moved or rotated camera, and a wrong proximal, distal or wrist offset (a rotation about the pitch axis). Both fail when the correction is unobservable (`detail.observable` false): refitted with each hold left out it moves by more than half a threshold (`leave_one_hold_out_max_shift_mm`, `leave_one_hold_out_max_rot_deg`), or a 2 cm / 3 deg error injected into the mount along a camera axis comes back less than half (`recovered_fraction` per axis, `blind_axes`). Then `detail.inconclusive` is true unless the scene check or the observable axes alone (`shift_seen_mm`, `rot_seen_deg`) already fail | 10 mm, 1.5 deg |
| wrist | `wrist_scene_mm` | the wrist depth at the carried mount and offsets against the Femto scene: the median over holds of each hold's median point-to-plane distance (mm). It catches wrong joint offsets as well | 10 mm |
| wrist | `wrist_plane_mm` | when there are no Femtos: the wrist depth's support plane against the plane the robot stands on (height and tilt only) | 10 mm, tilt 1.5 deg |
| wrist | `wrist_handeye_rot_deg` | colour only (CameraHost, no wrist depth): the relative rotations between pairs of hold frames, from their essential matrices (SIFT), against the carried mount and the joints. One rotation correction of the mount, trimmed fit (pairs off by more than max(3 deg, 3x the median) are dropped, up to four rounds). Translation is not observable from colour alone (`detail.shift_mm_unobservable`). `detail.spread_deg` is the median difference between the full fit and fits on 20 random halves of the pairs; above 0.75 deg the check is `detail.inconclusive` | 1.5 deg |

A wrist check that fails stops the scan. The robot has changed (the camera moved, or a
servo was replaced), and a full calibration is a separate session (ADR 0040 amendment 3).
A check that fails only because it is inconclusive (colour only, or a mount axis the
scene cannot show) does not stop it on its own: the carried mount and offsets are
written, the file's `pass` is false, and `calibrate` exits 4 so the caller decides.
Record the wrist depth through the SDK (`front/`) over holds that view the scene from
several directions (a tilted wrist, objects with edges both ways) for a real check: on
2026-12-03 every hold looked straight down at the table and the camera's x shift was
blind.

### The two Femtos against each other

Each Femto is fitted to the arm alone, so both can pass and still be degrees apart. When
both pass, `calibrate` compares their tables (`calib/femto_pair.py`): each Femto's
robot-free static depth, and the support-plane step of the build's registration, left
against right. The result is the file's `femto_pair`:

| `result` | when | effect |
|---|---|---|
| `apart` | the recording's two halves give the same tilt and height (within 0.33° and 3.3 mm), and the whole recording's is over 1° or 10 mm | the file's `pass` is false, exit 2, as for a failed Femto |
| `not shown` | anything else, `why` says what | a note; the exit code does not change |

**`not shown` does not mean that they agree.** The table shows tilt and height only. A turn
about the vertical, or a shift along the table, leaves both planes where they are. On
2026-12-20 the boards showed 4.1° to 4.4°, and the table only 2.1° to 2.2° of it. On a
table seen badly the plane itself is unsure. The coloured ICP is in the file as
`icp_not_judged`: with the Femtos facing each other it can settle on a wrong answer.

**An `apart` only just over 1° is no proof either.** On 2026-12-20 a pair that agreed with
the boards to 0.4° still had its tables 1.2° apart in the depth. Let the board decide.

The check that sees all six directions is a ChArUco board that both Femtos see, at two
places or more:

```bash
just femto-board-check ~/recon-session/calib.json recordings/depth/*-wd-board[1-6]
just femto-board-check ~/recon-session/calib.json board=<file> recordings/depth/*-wd-board[1-6]
```

For each place it gives the rotation and the distance at the board's middle between the
two Femtos, for the calibration as given and leaving one out (the relative pose fitted to
the other places). The limits are 1° and 10 mm. It also measures the board's squares in
the depth: more than 5 % off the board file's means the wrong file. The board file
defaults to `robot/femto/charuco-board.json`. Exit codes: 0 every place passes both; 2 over
a limit, or the wrong board file; 3 cannot tell (board not found in both Femtos, no depth
on it, or one place only); 1 an error.

**Lay the board flat, or nearly.** In rendered pictures a Femto doesn't find the board from
under about 20° to 25° above its surface. With the Femtos facing each other across the
table, a board tilted towards one is lost to the other, so tilt it by about 10° at most. A
larger board (33 mm squares) helped little.

**The build corrects what it can see.** `build` measures the two Femtos' relative pose from
what both see in the longest still stretch (`pair.py`) and moves each by half of it, before
it registers their depth. When it can't measure, isn't sure, or the two agree, nothing moves
and the scan's manifest says why (`calibration.build_notes`). It isn't sure when leaving a part
of the scene out changes the answer as much, or when only the depth asks for a shift (along
the line between the cameras, where a depth error looks the same). It refuses a correction that
moves the two depth clouds apart, but that says little about a slide along the table.
`debug/calib-used.json` holds the poses it used, so the board check can judge them:
`just femto-board-check <build>/debug/calib-used.json ...`; `evaluate` takes it too and doesn't
apply the corrections twice. The calibration file itself stays as `calibrate` wrote it.

A re-scan reuses what the first build with the same calibration found (corrected or agree,
never a refusal), so that the scene doesn't jump. It only looks whether a Femto has moved since
and warns above 2° or 25 mm: then calibrate again. After a correction the build also measures
the arm's outline in both Femtos and warns above 4.3 px.

Limitation: a yaw offset (motor 1) turns the arm and the Femto poses fitted from it
together; no check here can see it.

## Exit codes

`python -m teleop_recon calibrate` writes `--out` in every case and exits:

| code | meaning |
|---|---|
| 0 | every check passed; the scan may use the file |
| 1 | an error (bad input, mismatched URDF, missing device calibration) |
| 2 | a Femto failed its checks after refitting, or both passed and their tables are `apart` |
| 3 | the wrist failed its check: the scan stops |
| 4 | the wrist could not be checked (colour only, inconclusive); the Femtos passed and were not found `apart`. `pass` is false here too, so `just recon-scan` builds with `--allow-failed-calib` and a note |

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

**The wrist mount changed on 2026-12-20.** From 2026-12-02 the wrist camera was tilted down to look at the
gripper (73.4° below the link, image top toward the wrist); that is the mount this file holds. On 2026-12-20
it went back parallel to the gripper, its original mounting, which nothing here has measured yet.
- **Until a new hand-eye calibration replaces the wrist entry, every wrist frame is placed wrong:** a full
  scan's sweep keyframes, textures and masks, and the live wrist updates. A re-scan uses only the Femtos and
  is unaffected.
- **The old mount is kept** in `data/wrist-mount-20261203-looking-at-gripper.json` (the wrist entry as it
  was, and the scan planner's `camera_mount` for it), with its recordings and solver results on the GPU
  machine (`~/data/real-cameras/calibration/20261203-wrist-mount-looking-at-gripper/`, archived to the
  cluster).
