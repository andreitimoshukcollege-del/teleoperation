# Run-sheet: capturing reconstruction data at the robot (docs/adr/0040 amendments 1 and 2)

One session with the user at the JetRover. **Nothing here has run on the robot yet.** Do the steps in order, and stop
at each **Go** until the user has said yes. The commands run from the C: checkout once branch `femto-settings` (which holds `recon-capture`) is
merged, or from a worktree of it: part A2's settings exist only there.

**What moves.**
- Parts A and B move nothing: they stop and restart only the camera senders of the cameras they record.
- Part C moves the arm. Each run is shown first as a dry run and plot, then the user confirms that the workspace is clear.
- Nothing deploys or restarts RobotHost, ROS or the servo driver.

## 0. Before the session

| Check | Command | Expect |
|---|---|---|
| Robot up, services running | `just robot-status`, `just camera-logs 20` | RobotHost, relay, arm control, the three camera senders active |
| Disk | `just robot-recordings` | about 5.6 GB free; each recording below leaves 3.5 GB |
| Femto Bolts on DC power | `just femto-record probe 1 5 0 true` | both report `dc power state: 1`; exit 0 |
| PC on the SINRG Wi-Fi | — | over Tailscale the pull runs at about 1 MB/s: a 700 MB scan takes 12 min instead of 1–2 |
| GPU machine | `just lerobot-watch-status` | the watcher copies real takes to `~/data/takes/jetrover-real/` |

**The scene.** The still scene is the user's: boxes, cans and the ChArUco board (7×9, 28 mm). It needs:
- **no object taller than 15 cm** under the scan. Taller ones need `object_height_cm` raised, and the dry run re-checked;
- the board's measured size in `robot/femto/charuco-board.json`, if another board is used.

## A. Cameras only (nothing moves; about 40 min)

**Log the arm's joint angles with every still recording** (added 2026-12-02 after reconstruction v3c). Recordings with
no joint states leave the arm's pose to be guessed from depth, and v3c's guess for scene1 still points the gripper up
where the photos show it hanging down. The arm is still during part A, so one reading per recording is enough. Right
after each `femto-record` run, read it, nothing moves:
`just joint-probe 3 > recordings/depth/<that run's UTC>-<label>/joints.txt`
(the C2/C3 sweeps record joint states in their takes already.)

**Measure the column at the robot's right** (added 2026-12-02; nothing moves; about 2 min). The building column 0.34 m to
the right of the arm's turntable axis is the one fixed obstacle within the arm's reach, and the arm has hit it. The
cameras barely see it: it is at the right edge of the left Femto's colour image, its NFOV depth reaches only the first
5 cm of the face toward the robot (the grey corner trim), and the right Femto cannot see it at all. Reconstruction
v3c+column fits that face (flat to 0.6 mm, vertical to 0.2°) but has to assume how far the column runs back and how deep
it is. With a tape, from the turntable's centre (the arm's yaw axis), write into
`recordings/depth/<today>-column.txt`:
- the perpendicular distance from the turntable axis to the column's face toward the robot (v3c+column: 0.34 m);
- where the column's front corner is along the robot's forward axis, ahead of (+) or behind (-) the turntable axis
  (v3c+column: +0.05 m);
- the column's length along that face, front corner to back corner, and its depth away from the robot (both assumed:
  0.45 m and 0.45 m);
- anything mounted on it within 0.5 m of the arm (the cable plugged in at table height, a camera bracket).


**A1. Probe all three cameras.** About 1 min.
- **Go:** the headset loses the three camera feeds for about a minute.
- **Command:** `just femto-record probe 1 5 0 true nfov_unbinned true`
- **What it prints:** for every camera, every stream profile it offers, then (docs/adr/0040 amendment 2) every property
  with its value and range, the depth sensor's recommended filters, the device temperature, and the Jetson's
  `usbfs_memory_mb`.
- **Check:**
  - the Femto Bolts list properties 24, 40 and 41 (the soft filter) as `rw`. If not, skip A2's B2;
  - a `temperature (C)` line. If it says `not reported`, the warm-up still works but is not logged;
  - `usbfs_memory_mb`. Below 64, watch B5 and B6 for dropped frames, and note it. Raising it changes the robot (a
    sysfs write or a kernel parameter): the user's go, not part of this session.
- **Decision.** If the DaBai offers depth but no colour through the SDK, use `dabai=depth` below: its colour then stays
  with CameraHost. If it has no depth profile at 5 fps, set `DABAI_FPS` to one it offers.

**A2. The Femto Bolts' settings, A/B on one still scene** (docs/adr/0040 amendment 2). About 25 min, about 1.8 GB in
all, each recording pulled and deleted before the next.
- **Why.** Offline, the near work zone is already 98–99% valid, and per-frame filters change the fused result by a
  point at most (ADR 0040 amendment 2). What is left to choose is what only the device can change: the mode (coverage
  against noise), the SDK's soft filter, and the frame rate the Jetson can carry.
- **The scene:** the still scene of part A with the board on the box. **Nothing may move during or between the runs**,
  people included. The headset loses the Femto Bolts' feeds while each run records.
- **Go** before B1: the cameras stream for 10 min before recording (the warm-up); their senders stay stopped meanwhile.

| Run | Command | Size | Tests |
|---|---|---|---|
| B1 | `FEMTO_WARMUP_S=600 just femto-record ab-nfov 40 5 1 false nfov_unbinned false` | 255 MB | the baseline, after 10 min of warm-up (temperature.csv shows the curve). IR on every frame, for the board |
| B2 | `FEMTO_SOFT_FILTER=off just femto-record ab-softoff 40 5 5 false nfov_unbinned false` | 145 MB | what the SDK's speckle filter removes |
| B3 | `just femto-record ab-binned 40 5 5 false nfov_binned false` | 70 MB | lower noise and weak-signal holes, against half the resolution |
| B4 | `just femto-record ab-wfov-binned 40 5 5 false wfov_binned false` | 115 MB | coverage at the same noise up to 1.5 m (published) |
| B5 | `just femto-record ab-wfov 40 5 1 false wfov_unbinned false` | 640 MB | coverage at full angular resolution; noisier (published 0.85 against 0.61 mm at 0.8 m); 2.8× the pixels. IR on every frame |
| B6 | `just femto-record ab-15fps 40 15 5 false nfov_unbinned false` | 430 MB | the Jetson's load at 15 fps (CPU, USB, disk, drops). Per-frame noise should equal B1's |
| B7 | `just femto-record ab-nfov-end 40 5 5 false nfov_unbinned false` | 145 MB | B1 again: the drift over the session |

- **Optional, if time:**
  - **B8, the SDK's own filters** beside the raw depth, for their Jetson cost and against the offline emulation:
    `FEMTO_POST_FILTERS=spatial:alpha=0.5:diff=5:magnitude=1:radius=0,temporal:scale=0.1:weight=0.4 just femto-record ab-sdkfilt 40 5 0 false nfov_unbinned false`
    (about 185 MB).
  - **B9 and B10, one Femto Bolt at a time** (with B1: the direct interference check; offline, 2–3% of the free-running
    frames are hit): `FEMTO_ONLY=left just femto-record ab-left 40 5 5 false nfov_unbinned false`, then the same with
    `right`.
  - **S1, hardware sync,** only if both 8-pin sync cables are in the sync hub (left in Primary In, right in a
    Secondary Cam port):
    `FEMTO_SYNC_ROLES=left=primary,right=secondary FEMTO_DEPTH_DELAY_US=right=160 just femto-record ab-sync 40 5 5 false nfov_unbinned false`.
    The right camera starts first. If it gets no trigger, the run stops with exit 8 and says so. Either way the cameras
    are set back to standalone before their senders restart.
- **Check after each run** (`record.log`):
  - every stream shows `queue drops 0, missed 0`;
  - the `usb stream:` lines and the `cpu.log:` line;
  - `settings_restored` in `summary.json` is `restored` or `nothing changed`.
  - **For B2,** confirm the filter really was off: `grep -h "FrameSoftFilter\|active blocks" <B2>/sdk-log/*.txt` shows no
    soft filter in the chain, and `calibration.json` `settings.changes` reads `after_start: false`.
- **Compare** where OpenCV is (the GPU machine's `~/isaacsim/lerobot-venv`):
  ```
  python3 robot/femto/depth_quality.py <B1> <B2> <B3> <B4> <B5> <B6> <B7> --json ab.json
  python3 robot/femto/depth_compare.py <B1> <B2> <B7>              # the same mode, pixel by pixel
  python3 robot/femto/depth_compare.py <B9> <B1> && python3 robot/femto/depth_compare.py <B10> <B1>   # if B9/B10 ran
  ```
  `depth_quality.py` gives per camera: invalid share (all lit, and the 0.3–1.5 m work zone), noise by range, flying
  pixels, islands, coverage of the work zone in dm², bias against B1 at the same rays, and the Jetson's CPU and disk rate.

**A3. Interference with the DaBai (designed in ADR 0040 amendment 1, item 3).** 3 × 40 s; about 55, 115 and 170 MB.
- Nothing in the scene may move between the three, people included.
- **The DaBai alone:** `FEMTO_ONLY=front just femto-record intf-dabai 40 5 0 false nfov_unbinned true`
- **The Femto Bolts alone:** `just femto-record intf-femtos 40 5 0 false nfov_unbinned false`
- **All three:** `just femto-record intf-all 40 5 0 false nfov_unbinned true`
- **Then, on the GPU machine or wherever OpenCV is:**
  - `python3 robot/femto/depth_compare.py <intf-dabai> <intf-all>`: the DaBai, alone against with the Femto Bolts;
  - `python3 robot/femto/depth_compare.py <intf-femtos> <intf-all>`: the Femto Bolts, alone against with the DaBai.
- **Interference is present** when the invalid share rises by more than 2 points, the noise by more than 30%, or the
  bias exceeds 2 mm. If it is, record the scan in C3 with the DaBai and the Femto Bolts in turn, not together.

**A4. The Femto Bolts' settings for part C and for P0's recordings.** Choose from A2 and note the choice here.
- **Mode.** Take `wfov_binned` or `wfov_unbinned` when it covers clearly more of the work zone (`coverage_dm2` up by
  more than 30%), with work-zone noise no more than 1.3× B1's, and the Jetson carried it (no drops; CPU under about
  80%). Otherwise keep `nfov_unbinned`. Take `nfov_binned` only if it removes holes B1 has in the work zone at no loss
  of coverage. The proposal before the data was `wfov_unbinned` at 5 fps (amendment 1). **The column counts double:** in
  NFOV the left Femto's depth ends 5 cm into the column's face (its depth field is narrower than its colour image);
  prefer the mode whose depth covers that face back to the colour image's edge (B4/B5's left camera: the grey trim and
  the white face behind it), since the arm can reach it.
- **The soft filter.** Keep the SDK default (on), unless B2 shows that it removes real thin structure (cables, dowels,
  the arm's edges): then record with it off, and filter in the pipeline, where the same speckle filter runs offline.
- **Frame rate.** 5 fps for long recordings (the disk). 15 fps for short takes of the moving arm, if B6 dropped nothing.
- **Warm-up.** Before any recording that P0's gate is measured on, warm up for at least 30 min (`FEMTO_WARMUP_S=1800`),
  or until `temperature.csv` levels off. The A/B runs only need the 10 min of B1, because they compare noise and
  coverage, not millimetres of bias.

**As run on 2026-12-02** (recordings in `recordings/depth/20261203T*`; scores in the GPU machine's
`~/scratch/femto-ab-20261202/ab.json`, research output, not citable):
- **Chosen: `wfov_binned`, soft filter on (the default), 5 fps.** Work-zone coverage and noise at 0.8–1.2 m against B1
  (redone as `ab-nfov2` with a 3-min warm-up, after the cameras were moved during a pause):

  | camera | B1 nfov_unbinned | B4 wfov_binned | B5 wfov_unbinned |
  |---|---|---|---|
  | left | 89 dm², 2.16 mm | 197 dm², 1.39 mm | 275 dm², 2.80 mm (1.30×) |
  | right | 69 dm², 1.51 mm | 115 dm², 1.19 mm | 149 dm², 2.06 mm (1.36×) |

  B5 fails the 1.3× noise bar on the right camera; B4 passes on both and is quieter than B1. Its cost: about twice B1's
  flying pixels (15 against 8–11 per 1000), which the pipeline filters. No run dropped a frame, B5's 16 MB/s included.
  The Jetson's CPU is unknown: `cpu.log` held only its header in every run (an awk bug, fixed after the session).
- **At flat angles, B1 against B4** (checked on 2026-12-24 on the same two recordings): on upright faces 45–75° from
  head-on the modes come out equal, each covering 98–99 % of the surface with the same error spread. On the table at
  50–70° B1 is better: it covers 99–100 % of the 1 cm cells against 88–91 %, and its error spreads over 10 and 12 mm
  (left, right) against 14 and 14 mm. B4 sees twice as much of the table (52 against 24 dm² left, 38 against 18 dm²
  right), so the choice stands. With the cameras further away, B1's four times denser points may count for more;
  compare the two again when the cameras move.
- **B2 was not a soft-filter A/B:** the SDK switches the filter back on when the stream starts (`after_start: true`),
  so B1 and B2 were both filtered. Redo it once the recorder sets the filter after the start.
- **B6 and B7 were dropped** for time.
- **A3 is incomplete:** `intf-dabai` and `intf-femtos` were recorded, then the scene changed before `intf-all`. The set
  moves to C3, on the final scene and in the chosen mode (see C3).
- **The DaBai's depth is 1024x768 Y12 at 5 fps** (the recorder's auto pick; firmware RD2462 offers only Y11/Y12, which
  the recorder accepts since this session), delivered unpacked, value scale 1.0 mm.

## B. Mount the DaBai on the wrist (the user; about 10 min)

1. **Park and relax the arm** (`just robot-off`). **Go:** the arm moves to its rest pose, a few seconds, then goes limp.
2. **The user mounts the DaBai** on the wrist bracket, where the JetRover's camera normally sits: above the gripper,
   looking forward and down along it, on the link before the roll servo. If it goes elsewhere, measure roughly where (cm
   ahead of and above the wrist joint, degrees below the wrist) and pass it as `camera_mount` below.
3. **The DaBai's cable** runs along the arm with slack for yaw ±60° and the wrist's travel. Tape it so it cannot catch on
   the arm or the chassis.
4. **Torque on** (`just robot-on`): the arm stiffens where it rests; nothing moves.
5. **Check the feed** (`just camera-view`): the DaBai's picture, upright, shows the gripper's side of the scene.

## C. The wrist sweeps (the arm moves; about 30 min)

**C1. The plans, for the user's approval.** Nothing moves.
- **Commands:**
  - `just scan-preview scan 0.4 300 15`
  - `just scan-preview handeye 0.4 300 15 0.38,0`
- **What they show.** Each prints every viewpoint and writes `recordings/scan/preview.svg`: a top view and a side view.
  Open it in a browser and show it to the user. The plans as of 2026-12-02, also in `Downloads/recon-capture/`:
  - **scan:** 21 viewpoints in 75 s. Yaw -60..60°, the wrist 0.10–0.20 m out and 0.10–0.15 m up. The lowest part of the
    arm or camera stays 0.20 m above the table. Every joint stays at or below 0.5 rad/s (0.4 in the scan, 0.5 for the
    approach and return), holding 1.5 s at each viewpoint.
  - **handeye:** 20 viewpoints in 65 s, around the board 38 cm ahead. Yaw -15..15°, lowest part 0.19 m above the table.
  - **The column.** These plans' collision check knows the robot, its camera and the table, not the column 0.34 m to the
    right. Both stay at yaw ≥ -60°: the closest point to the column is the wrist camera at the far ring's -60° viewpoint,
    about 12 cm in front of the column's front corner (checked against reconstruction v3c+column on 2026-12-02). Do not
    widen the yaw range to the right without checking again; the arm reaches the column at yaw -80..-112° when extended.
- **Go:** the user confirms three things: the plot matches the real space, nothing in the scan's footprint is taller than
  15 cm, and the space within about 35 cm of the arm is clear of people and loose things (the column excepted: see above).

**C2. Hand-eye sweeps: three placements of the board, 65 s each, and the cameras recording.**
- **One-time setup.** Add the scenarios. `just robot-scenarios` shows the current list; copy it to a file, add
  `recon-handeye | the wrist camera's hand-eye sweep` and `recon-scan | the wrist camera's scan`, and set it with
  `just robot-scenarios-set <file>`. **Go:** this changes a file on the robot; nothing restarts.
- **Placement 1, the board 38 cm straight ahead,** face up, its long side across the robot's front.
  - **Terminal 1:** `just femto-record handeye1 100 5 5 false <mode> true`. Wait for `[front] started`, about 10 s.
  - **Terminal 2:** `just scan-take recon-handeye handeye 0.4 300 15 0.38,0`.
  - **Go:** the arm first moves slowly from where it rests to its home pose, then sweeps for 65 s. Enter stops it where
    it is.
- **Placement 2, the board 38 cm out at 45° to the left:** at x 0.27, y 0.27 m in the base frame, its long side across
  that direction. The same two commands, with label `handeye2` and board `0.27,0.27`.
- **Placement 3, at 45° to the right:** label `handeye3`, board `0.27,-0.27`.
- **Data.** About 0.5 GB each (NFOV) or 0.95 GB (WFOV unbinned); femto-record prints its estimate before it starts.

**C3. The scan, all cameras recording.** Take the board away, put the scene back, and keep it still.
- **First, 20 s of the scene as it now stands**, the arm still (part B and the board's placements have touched it):
  `just femto-record scan-still 20 5 5 false <mode> true`, then
  `just joint-probe 3 > recordings/depth/<that run's UTC>-scan-still/joints.txt`. The scan is then checked against a
  still of the same arrangement: on 12-01 the box was moved between scene1 and the arm take, so the take could not
  check the box's reconstruction.
- **If A3 is incomplete (2026-12-02),** the still is its "all three" run, and the other two follow at once, nothing
  moving: `just femto-record scan-still 30 5 5 false <mode> true`, then
  `FEMTO_ONLY=front just femto-record intf-dabai2 30 5 0 false <mode> true` and
  `just femto-record intf-femtos2 30 5 0 false <mode> false`, with `joint-probe` after each. Compare as in A3
  (`depth_compare.py <intf-dabai2> <scan-still>`, `depth_compare.py <intf-femtos2> <scan-still>`) before the scan.
- **Terminal 1:** `just femto-record scan 110 5 5 false <mode> true`
- **Terminal 2:** `just scan-take recon-scan scan 0.4 300 15`
- **Go:** the same motion as previewed, about 75 s.
- **Data.** About 0.55 GB (NFOV) or 1.0 GB (WFOV unbinned): 1–3 min to pull over the LAN, 9–17 min over Tailscale.
- **If A3 found interference,** run C3 twice: once with `dabai=true FEMTO_ONLY=front`, once with `dabai=false`.

**C4. Park.** `just robot-off`. **Go:** the arm moves to its rest pose and relaxes.

**As run on 2026-12-02/03** (recordings `recordings/depth/20261203T0*-handeye*`; takes `recon-handeye` 1-4):
- **The mount, as estimated by the user:** the DaBai on a new bracket about 0.10 m ahead of and 0.08 m above the wrist
  joint, looking 60° down (`--camera-mount 0.10,0,0.08,60`); the cable taped.
- **The column was not measured** (the user's choice). Instead, every plan kept its viewpoints left of yaw −40°
  (`SCAN_YAW_MIN=-40`, new in this session), and placement 3's board moved to (0.33, −0.19), 30° right. With the
  column where reconstruction v3c+column puts it, that leaves at least 16.5 cm even if the robot had moved 5 cm back
  and 4 cm right.
- **The DaBai's depth needs `FEMTO_USBFS_MB=128`** beside two Femto Bolts in `wfov_binned`. At the default 16 MB it
  delivered one depth frame and stopped (ENOMEM; the first placement-1 recording, FAILED). Each later recording raised
  the cap with the user's go and set it back.
- **The first placement 1 was refused before moving:** the arm's start pose had the elbow at −121°, outside the ranges
  less the margin. `just move-arm 0.15 0 0.08` first fixed it.
- **Three placements recorded, all three cameras, no frame dropped:** (0.38, 0) as `handeye1` (take 1), (0.27, 0.27)
  as `handeye2b` (take 3), and (0.33, −0.19) as `handeye3` (take 4). The first placement 2 (`handeye2`, take 2) is
  void: the servo board had gone silent ten minutes earlier, so the arm never moved (robot/README.md, 2026-12-03
  02:49:40). It was recovered with `just robot-shutdown` and the main switch.
- **The board is in none of the recordings.** Neither the wrist camera nor either Femto Bolt shows a single
  DICT_5X5_100 marker, in any of the three placements or in part A's runs. The same detector finds up to 24 markers a
  frame in the 2026-11-24 board recording. The wrist camera's frames show the gripper's jaws, the table beside the
  robot and, on the high ring, the robot's own chassis. So `handeye_calibrate.py` cannot solve from this data (it also
  needed a wider hold tolerance first: the servos read in 0.24° counts). Before the next hand-eye attempt, check in
  `just camera-view` that the board is in the wrist camera's picture at the first viewpoint.
- **A board-free estimate since (2026-12-10, ADR 0040 amendment 4):** `handeye_depth.py` fitted the mount from the
  DaBai's own depth in the three sweeps. The depth camera sits about (0.13, −0.02, 0.09) m in the wrist link and looks
  73° below it, the image's top toward the wrist. It is good to about 1.5° and 1–2 cm, least sure of how far ahead it
  sits (0.11–0.13 m). It also found the shoulder reading about 7° above the arm's true angle (`docs/later.md`).
- **C3 and C4 were not run:** the stills (`scan-still`, `intf-dabai2`, `intf-femtos2`) and the scan are still to do.
  The user switched the robot off.
- **The Jetson logged over-current alarms** (`soctherm: OC ALARM`, 55 of them) while all three depth cameras streamed,
  and once its USB hub with the servo board and the DaBai dropped out right after two of them (robot/README.md). None
  occurred in the boot after the power cycle.

## D. After the session (nothing at the robot)

**Where things are.**
- **Recordings:** in `recordings/depth/<UTC>-<label>/` on the PC. `femto-record` copies each to the cluster archive
  (`teleop-data/real-cameras/depth/`) and deletes the robot's copy once the pull checks out.
- **Takes:** the robot's `~/recordings/scenarios/recon-*/`. The GPU machine's watcher copies them to
  `~/data/takes/jetrover-real/recon-*/`. It then skips them for LeRobot, because they hold no CameraHost frames (the
  DaBai was the SDK's), and says so in `skipped.jsonl`.

**Hand-eye**, where OpenCV is (the GPU machine's `~/isaacsim/lerobot-venv`):
```
python3 robot/femto/handeye_calibrate.py --recording <handeye1> --recording <handeye2> --recording <handeye3> \
    --take <take 1> --take <take 2> --take <take 3> --femto left,right
```
- It writes `handeye.json`: the camera in the wrist link, each board placement in the base frame, the Femto Bolts' colour
  cameras in the base frame through the board, and the residuals and split-half.
- **What to expect** (synthetic): about 1.5° and 13 mm at the median, up to 3° and 20 mm with three placements, because
  the servos' reading error dominates. The split-half shows the real figure.

**Hand-eye without the board** (the 2026-12-03 sweeps; ADR 0040 amendment 4), in the same venv:
```
python3 robot/femto/handeye_depth.py --recording <handeye1> --take <take 1> --recording <handeye2b> --take <take 3> \
    --recording <handeye3> --take <take 4> --table-z -0.197
```
- The recordings and the takes pair in order. `--table-z` is the table top's height in the base frame, known from
  something other than this fit. For 2026-12-03 it is −0.197 m, from the Femto Bolts with the URDF's chassis fitted
  to their depth (ADR 0040 amendment 4, item 2). It moves only the camera's height on the link.
  `--init` (default 0.10,0,0.08) is the mount's estimated position, held to within about 3 cm.
- It writes `handeye-depth.json` in the first recording: the depth and colour cameras in the wrist link, the shoulder
  offset it fitted (`--free prox`, the default), the table, and each take and half solved alone.
- It needs the table in view at every hold, and marks on the table (tape, paper) for the colour step. A board run would
  check both the mount and the shoulder offset (ADR 0040 amendment 4, item 4).

**How the reconstruction work uses the data** (docs/adr/0040):
- **The interference result** decides whether the wrist and third-person cameras may record together (P0's interference
  gate).
- **NFOV against WFOV** of one still scene feeds P0's cross-camera checks and the choice of mode for the twin's Femto model
  (ADR 0039).
- **The scan.** Every DaBai frame inside a hold, posed by FK of the take's joint states (`FR`, the Jetson clock, as
  femto_record's `host_mono_ns`) times the hand-eye X, then refined by registering its depth to the Femto Bolts' fused
  static scene. These are new views from above and close in: what the frontier section found missing ("free viewpoints
  need more cameras").
- **The arm.** The Femto Bolts' frames during the scan see the arm still at 21 known poses: the "slow sweep with stops"
  that method A (P0 as built) asked for, to bring its split-half under 1° and 5 mm.
- **The board.** It poses the Femto Bolts in the base frame (decision 5, a fourth way). That pose is checked against
  method A, never trusted over it.

## If something goes wrong

- **A sender stays down after a recording.** The script prints each sender's state at the end. A systemd timer starts them
  anyway 5 minutes after the recording should have ended. Check with `just camera-logs 20`.
- **femto-record refuses: a camera is missing, underpowered, or cannot stream as asked.** The message says which.
  Nothing was recorded, and the senders come back.
- **The pull breaks off** (`Timeout, server not responding`, `tar: Unexpected EOF`). The robot keeps its copy until a
  pull checks out: fetch it with `just femto-pull <UTC>-<label>`. On 2026-12-02 the cause was the headset: with the
  Teleop app open it pulls all three camera feeds (4.5 MB/s) from the moment the senders restart after a recording, and
  the PC lost 40–50% of its packets even to the router. **Close the Teleop app on the headset before part A.** Check
  with `just camera-logs 20` (`subscriber <address>` in the senders' stats).
- **scan-take refuses to plan.** It names the viewpoint, leg and reason, for example the arm's start pose colliding with
  the camera. Move the arm clear with `just move-arm 0.15 0 0.08` (the validated pose; **Go**), then run again.
- **The arm does something unexpected.** Press Enter in terminal 2: joint-drive holds the arm where it is. The power
  switch is the last resort.
