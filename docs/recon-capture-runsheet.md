# Run-sheet: capturing reconstruction data at the robot (docs/adr/0040 amendment 1)

One session with the user at the JetRover. **Nothing here has run on the robot yet.** Do the steps in order, and stop
at each **Go** until the user has said yes. The commands run from the C: checkout once branch `recon-capture` is merged,
or from a worktree of it.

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

## A. Cameras only (nothing moves; about 25 min)

**A1. The DaBai through the SDK (probe).** About 1 min.
- **Go:** the headset loses the `front` feed for about a minute.
- **Command:** `just femto-record probe 1 5 0 true nfov_unbinned true`
- **What it prints:** for all three cameras, every stream profile they offer, their properties (laser, exposure,
  mirroring) and the DaBai's firmware.
- **Decision.** If the DaBai offers depth but no colour through the SDK, use `dabai=depth` below: its colour then stays
  with CameraHost. If it has no depth profile at 5 fps, set `DABAI_FPS` to one it offers.

**A2. WFOV and NFOV of one still scene.** 2 × 40 s; about 250 MB and 640 MB.
- **Commands:**
  - `just femto-record still-nfov 40 5 1 false nfov_unbinned false`
  - `just femto-record still-wfov 40 5 1 false wfov_unbinned false`
- **IR on every frame** (`ir_every=1`), so the board can be found in IR too.
- **Check `record.log`:**
  - every stream: `queue drops 0, missed 0`;
  - the `usb stream:` lines: each mode's raw USB payload;
  - the `cpu.log:` line: the Jetson's CPU and disk rate.

**A3. Interference (designed in ADR 0040 amendment 1, item 3).** 3 × 40 s; about 55, 115 and 170 MB.
- Nothing in the scene may move between the three, people included.
- **The DaBai alone:** `FEMTO_ONLY=front just femto-record intf-dabai 40 5 0 false nfov_unbinned true`
- **The Femto Bolts alone:** `just femto-record intf-femtos 40 5 0 false nfov_unbinned false`
- **All three:** `just femto-record intf-all 40 5 0 false nfov_unbinned true`
- **Then, on the GPU machine or wherever OpenCV is:**
  - `python3 robot/femto/depth_compare.py <intf-dabai> <intf-all>`: the DaBai, alone against with the Femto Bolts;
  - `python3 robot/femto/depth_compare.py <intf-femtos> <intf-all>`: the Femto Bolts, alone against with the DaBai.
- **Interference is present** when the invalid share rises by more than 2 points, the noise by more than 30%, or the
  bias exceeds 2 mm. If it is, record the scan in C3 with the DaBai and the Femto Bolts in turn, not together.

**A4. Depth mode for part C.** Pick from A2 (the default proposal is `wfov_unbinned` at 5 fps) and note it here.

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
- **Go:** the user confirms three things: the plot matches the real space, nothing in the scan's footprint is taller than
  15 cm, and the space within about 35 cm of the arm is clear of people and loose things.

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
- **Terminal 1:** `just femto-record scan 110 5 5 false <mode> true`
- **Terminal 2:** `just scan-take recon-scan scan 0.4 300 15`
- **Go:** the same motion as previewed, about 75 s.
- **Data.** About 0.55 GB (NFOV) or 1.0 GB (WFOV unbinned): 1–3 min to pull over the LAN, 9–17 min over Tailscale.
- **If A3 found interference,** run C3 twice: once with `dabai=true FEMTO_ONLY=front`, once with `dabai=false`.

**C4. Park.** `just robot-off`. **Go:** the arm moves to its rest pose and relaxes.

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
- **scan-take refuses to plan.** It names the viewpoint, leg and reason, for example the arm's start pose colliding with
  the camera. Move the arm clear with `just move-arm 0.15 0 0.08` (the validated pose; **Go**), then run again.
- **The arm does something unexpected.** Press Enter in terminal 2: joint-drive holds the arm where it is. The power
  switch is the last resort.
