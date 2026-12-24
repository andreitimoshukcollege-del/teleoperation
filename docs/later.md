# Work for later

Things found and deliberately parked. Each entry says what is known, where the work so far lives, and the next
step, so it can be picked up without re-deriving it. Remove an entry when it is done or dropped.

## Two twins below 30 fps (parked 2026-12-01)

**Symptom.** On the RTX 5090 (32 threads), each twin alone holds 30 fps. Two twins drop to 26.6 fps each with no view
cameras, and to 22.2 fps with one view camera each. That fills 1.45–1.72% of frames, against world-models' target of
under 1%. For now, safety batches run on **one twin with one camera**.

**Measured** (quiet machine, 2026-11-25):

| Setup | fps | render / read / frame ms | GPU busy |
|---|---|---|---|
| 1 twin | 30.0 | 17.9 / 5.2 / 25.3 | 36% |
| 1 twin + 1 view | 29.6 | 21.9 / 6.7 / 30.8 | 44% |
| 2 twins | 26.6 each | 30.1 / 5.9 / 38.4 | 68% |
| 2 twins + 1 view each | 22.2 each | 37.1 / 7.6 / 46.4 | 68% |

**Most likely cause: the two renderers use the GPU at the same moments.**
- A frame is about C ≈ 13 ms of render-thread CPU work plus G ≈ 12–15 ms of GPU work.
- Two twins that stay in step give frame ≈ C + 2G. That predicts 37 ms and 65% GPU busy, against 38.4 ms and 68%
  measured; with views, 43 ms and 69%, against 46.4 ms and 68%. It also explains why `render` doubles while the GPU
  is only about two-thirds busy.
- If the twins took turns, a frame would be max(C + G, 2G) ≈ 25–30 ms, within the 33.3 ms budget.

**Secondary causes:**
- **CPU contention.** Each Kit process starts 16 carb.tasking and 16 TBB workers, sized from `os.cpu_count()`. Both
  renderers are pinned to the same CPUs, 8–23, and eight of those share physical cores with the always-busy bridges.
- **An unused default viewport** that renders every frame. Its GPU cost is unknown, somewhere between 0 and about
  4 ms a frame.
- **Stalls of 80–100 ms** in most 5 s reports, even with one twin. They probably cause the remaining ~1.5% filled
  frames. Their cause is unknown.
- **Ruled out:** MPS (RTX renders through Vulkan, and it needs root) and NUMA (the machine has one node).

**Work so far:** the levers below are merged to main from branch `twin-fps` (2026-12-02); every one is opt-in, so the
twins run as before until someone turns one on. Isaac and LeRobot tests pass. The levers:
- `--phase` / `ISAAC_STAGGER=true`: twin N runs half a frame behind twin N−1.
- `--gpu-lock FILE`: the renderers render one at a time.
- `--no-viewport-updates`.
- `--kit-threads N`, on the renderer and the bridge.
- `ISAAC_CPUS=ccd`: each twin on its own CCD.
- `--fps N`.
- `--idle-every N`.
- `--rtx-setting`, `--kit-arg`.
- `--timing-log`.
- `scripts/gpu/twin_fps.py`: a read-only probe that reports CPU and run-queue wait, each process's GPU share, and the
  overlap between the two renderers.
- On by default: faster frame conversions (colour, depth and masks), about 5.6 ms less on the render thread per
  recorded frame, with byte-identical output.
- The model, measurements and ranked hypotheses are at the end of ADR 0037 ("Two twins' frame rate") on that branch.

**Next step:** run the twin experiment matrix, about 2 h with the twins free:
1. **One twin:** S0 (baseline), S1 (`--no-viewport-updates`).
2. **Two twins, no views:** D0 (as is), D1 (stagger), D2 (GPU lock), D3 (CPU levers only), D4 (viewport off).
3. **Two twins, one `safety` view each:** V0 (as is), V1 (best of D1/D2 plus viewport off), V2 (plus the CPU levers),
   V3 (`--fps 15` fallback), V4 (`--idle-every 3`).

The cause is confirmed if D0 shows high overlap at phase ≈ 0 and D1 or D2 brings `render` to about 22 ms or less and
fps to 29.5 or more. Then validate with 4-take batches on each twin, write the figures into ADR 0037, and decide which
options become defaults. The full matrix and what to read for each step are in `docs/gpu-machine.md` ("Frame-rate
options") on main.

## Other parked items

- **Femto Bolt firmware.** Depth works since the DC adapters went in (2026-12-01), on SDK v1.10.37 because the cameras
  run firmware 1.0.9. Updating to firmware 1.1.3 would allow SDK v2, but it changes the devices permanently and needs
  the user's go.
- **Femto Bolt hardware sync.** The two cameras run free (sync mode standalone) and drift up to 100 ms apart. A 3.5 mm
  sync cable, with one camera as primary and a depth delay, fixes it without firmware changes (ADR 0040 open question 3).
- **ADR 0040's open questions** (mesh or splats, live compute, the bars, non-commercial weights, ...): the ADR stays
  Proposed until the user answers them.
- **The real cameras' poses relative to the robot base.** They are calibrated to each other (ADR 0014 amendment 4) but
  not to the base. Once they are, put the real layout in a fixed-view spec (ADR 0038 V) so a test set has exactly the
  real cameras.
- **`verify_session.py` only understands FR3 takes.** It fails on any JetRover take ("not a serial-chain profile"). For
  the Femto depth model, `depth_stats.py --categories` is the JetRover take check (ADR 0039 amendment 1).
- **Nightly cluster archive not installed.** `just cluster-archive-schedule` installs it. Without it, sessions reach
  the cluster only through `just cluster-archive`.
- **Views sets 2 and 3.** The held-out scene with training views, and the training scene with held-out views, have not
  been recorded; set 1 (`jetrover_views_set1_20261202`) has.
- **Servo board silences.** The board stopped answering three times on 2026-12-01 and the robot's USB tree failed once
  with error -71. Battery 10.5-11.2 V, so low voltage does not explain it. Log each event (robot/README.md incident log).
  Twice more on 2026-12-02/03 (logged there): once mid-take, once idle, 12.2 V both times. Each needed the main switch.
- **The servo driver opens `/dev/ttyACM0` by name** (`robot_board_manager.py`, `robot_controller_sdk.py`). On
  2026-12-03 the USB hub with the board dropped out and came back, and the board re-enumerated as `ttyACM1` because the
  driver still held the dead `ttyACM0`. systemd's restarts of the driver then failed, as do the `robot-board-*` and
  `robot-shutdown` recipes, which also name `ttyACM0`. Next: open
  `/dev/serial/by-id/usb-1a86_USB_Single_Serial_586B016705-if00`, or a udev symlink, in all of them. `just deploy-ros`
  restarts the driver, so it needs the user's go.
- **The Jetson's over-current alarms with three depth cameras.** One boot (MAXN, 2026-12-03) logged 55
  `soctherm: OC ALARM` lines, all while both Femto Bolts and the DaBai streamed. Two came 5-10 s before the drop of
  USB hub 1-2 (the servo board, the DaBai, both CH340s), after which the DaBai's depth device did not enumerate until
  the power cycle. The boot before logged none, and so did the boot after (two three-camera recordings). The Femto Bolts
  have their own power supplies, so the load is the Jetson's own plus the DaBai's. Next: log the INA3221 rails
  (`just robot-battery`) during a three-camera recording; if they sit at the limit, try a powered hub for the DaBai.
- **`femto-record`'s restore and the servo board.** At the end of each recording the restore re-enumerates the Femto
  Bolts (bus 2) and re-authorizes the DaBai's colour device on hub 1-2, the board's hub. The 2026-12-03 02:49:40
  silence began 5 s after one such restore: one coincidence, and the other silences had none. Next: skip the DaBai's
  re-authorization when CameraHost does not need its colour, and watch whether silences follow restores.
- **The recon capture is unfinished** (docs/recon-capture-runsheet.md, "As run on 2026-12-02/03"):
  - **Hand-eye has a board-free estimate only.** The ChArUco board is in none of the three placements' recordings, in
    any camera, though the detector finds it in the 2026-11-24 recording. `handeye_depth.py` fitted the mount from the
    DaBai's own depth instead (ADR 0040 amendment 4): the depth camera at about (0.14, −0.02, 0.07) m in the wrist link,
    73° below it, the image's top toward the wrist, good to about 1.5° and 1–2 cm. Redo C2 with the board in the wrist
    camera's view, checked in `just camera-view` at the first viewpoint, to confirm it and the shoulder offset below.
    `handeye_calibrate.py`'s hold tolerance is fixed (0d97db4).
  - **C3 was not run:** the three stills (the A3 interference set) and the scan.
  - **B2 needs a redo:** the soft filter is now set again after the stream starts (femto_record.cpp, unbuilt until the
    next recording on the robot).
  - **The column** at the robot's right is still unmeasured; plans keep left of yaw -40° until it is.
- **After the arm's zeros of 2026-12-20** (robot/README.md, "2026-12 (arm zeros)"). The shoulder looked about 7° off
  and the yaw about 2.5° (ADR 0040 amendment 4, item 2). Both were measured directly: the base read −2.64° pointing
  straight ahead along the chassis. The shoulder's wheel had been replaced first, so the old 7° can no longer be
  checked; its zero now comes from a level. Left over: `ScanScript.TableAllowanceMeters` (2 cm) can be revisited
  against the model's 0.196 m table, and the column contacts (next item) compared again with the arm's zeros right.
- **The arm model does not explain the column contacts** (the 2026-12-01 arm take, take 5; reconstruction v3d,
  2026-12-10, `Downloads/recon-v3/v3d-armtake/README.txt`; scripts on the GPU machine in `~/scratch/recon-v3/code/v3d/`).
  With the shoulder corrected and the robot placed by the Femto Bolts' fit, the URDF arm follows the take's depth much
  better: the share of its visible surface within 1 cm of a depth point goes from 0.72 to 0.81 in the left camera and
  from 0.62 to 0.77 in the right. At the two contacts, though, the model puts the fingers 45 and 41 mm inside the column
  (38 and 34 mm before). The relay log shows the contact was real: at the first contact the turntable stopped 8–11°
  short of its −104.8° target for about 0.6 s, and 3–4° short at the second. So the readings are sensed positions, and
  at that pose (base about −95° as read, arm stretched out) either the model is several centimetres off the arm or the
  column's face is not where one 5 cm strip of depth put it. Next: the column's tape measurement (run sheet, C3), then
  compare again.
- **The reconstruction's left colour pose is 23 mm and 0.9° off the camera's own calibration** (v3d, same README). The
  static scene was textured through v2's photometric refinement of that pose, so it lines up in the renders. The robot,
  placed from depth, lines up only through the calibrated pose (the two differ by 29 px at 0.4 m and 7 px at 1 m), so
  v3d moves the robot per camera for display. The right camera agrees with its calibration to 4 mm. Next: re-texture the
  scene through the calibrated colour poses.
- **The scan planner refuses the fitted wrist camera mount.** `--camera-mount`'s pitch must be at most 69° below the
  wrist (ScanScript.cs, `Validate`); the fit says 73°. The shoulder's zero is settled (2026-12-20) and the camera went
  back parallel to the gripper the same day, so this matters only if it is tilted again.
- **The twin's wrist camera is the other way up from the real one** (`core/Scenes/jetrover-bench.json`, camera `wrist`):
  the twin's looks 20.6° below the link with the image's top toward the gripper; the real one looked about 73° below,
  its top toward the wrist, until 2026-12-20, when it went back parallel to the gripper (`robot/recon/CALIBRATION.md`).
  Measure the new mount before changing the twin's. Changing the twin's mount changes the scene's sha (the headset needs
  `just unity-xr-jetrover-world`) and every later dataset's wrist view, so it waits for the board run.
- **The frozen bench layouts fail under the Windows SDK.** `SceneMixedTests.TheBenchsPoolLayouts_AreFrozen_*` failed in
  `just core-check` from the Windows side on 2026-12-10, while CI (Linux) passed the same commit (78836f9).
  Probably floating point that differs between platforms in a frozen golden. Next: confirm it on main from Windows,
  then make the comparison tolerant or the computation platform-stable.
- **The collision model's generated ranges are stale for the shoulder and the elbow** (found 2026-12-20).
  `JetRoverCollisionModel.g.cs` was generated on 2026-10-20 with the shoulder's zero then (+7°). Each joint's servo
  range in the IK's angles is ±120° minus its zero offset, so a rerun of `just robot-collision-model` with today's
  profile moves the ends taken from the servo range: the shoulder's upper end from 113° (the old servo end) to wherever
  the CAD sweep finds contact, and the elbow's ends by −2.04°. On 2026-12-20 only the wrist's range was edited by hand,
  to the measured stops in the new angles (−119.18 to 110.52°), which is what the generator now computes for it.
  Next, with Unity closed: rerun it, review the diff, and decide whether the shoulder may lean back past 113° before
  that is deployed.
- **A scan moves the arm before RobotHost has agreed to record** (found 2026-12-20). `joint-drive --take` drives the
  arm from wherever it rests to home after the countdown and asks for the take only at the script's start
  (`JointDriveCommand`, the take starting at `ScriptStart`). On 2026-12-20 RobotHost refused the take for disk
  (`LowDisk`: 4.97 GiB free, the floor 5), so the arm swung about 50° at the shoulder to home for a take that never
  started. The status RobotHost already sends carries its free space (whole GB), not the floor. Next: have RobotHost
  say whether a take could start (the floor in the status, or a check-only request) and refuse before the countdown.
- **The Femto depth failure that the power check misses** (2026-12-20). Both Femto Bolts recorded colour only; the
  depth engine refused (`retCode:103`) while each reported its DC plugged and USB at 0.9 A, so femto-record's
  underpower check passed and it exited 0. The signature in `sdk-log/OrbbecSDK.log.txt`: "Depth engine got nvram data
  size:1048576" (the whole 1024x512 calibration frame, unparsed) where a working camera reports its own size
  (491048 left, 491832 right, every recording 12-01 to 12-18), and the IR sensor's temperature flat at 25 in
  `summary.json`. Unplugging each camera's 12 V and USB-C and plugging the 12 V back first fixed it (the next
  recording: 491048 and 491832 again, depth from both). `recon-run.sh` now stops a scan after such a still, before
  the arm moves. Next: femto-record itself should exit non-zero when depth was asked for and none came.
- **The wrist cannot lift the camera at 0.5 rad/s** (2026-12-20, take `recon-scan` 20261220T214211Z-take001). On
  the scan's way back home the wrist pitch (motor 4) was commanded up from about −37° to +20° at the plan's fastest
  smooth speed and followed at about 12°/s, falling 49° behind (`robothost.jlog`, 74.7–77.1 s into the take), then
  caught up; the other joints stayed within 4° meanwhile, and every joint within 8.1° through the sweep's own moves
  (0.4 rad/s, holds). Moving down
  the same joint kept pace (the park, 0.5 rad/s, 147° in about 5 s). The DaBai now sits on the gripper, about 10 cm
  out. Nothing refused or stalled, but for that time the arm was not where its plan said. Next: measure the wrist's
  loaded speed up and down (`just stop-latency` has the swings), then cap joint-drive's approach and return speed or
  the wrist's share of it to match.

## The scan in the operator app: small things left (parked 2026-12-17)

Found by the review rounds of the scan-in-the-app work (ADR 0040 amendment 3, item 11; built on branch `recon-scan`). None
blocks a first try on the headset.

- **Buttons on the scanned bench.** The right wing's buttons (PREV, NEXT, NEW LAYOUT, RECORD, DISCARD LAST, ...) stand
  on the bench's surface, so the keep-out boxes drop the scan under them, and from the operator's seat they hide what
  is near the bench's edges. In the round 4 preview the 12-03 grey box, left of the arm, is hidden behind the left
  console's RESCAN/SCAN column; the card still names it ("changed: grey box (left of the arm)"). Next: move both wings
  off the bench's footprint, or lift them, and re-run the occlusion and keep-out checks (`just unity-preview-recon-xr`).
- **The training course's labels overlap** the bench's other labels ("TRAINING COURSE", "Press START", "SIZE -",
  "SIZE +" over each other) in every preview. It predates the scan.
- **A "NO SIGNAL" line under the paused notice.** In the round 3 previews of a scan in progress, "NO SIGNAL · waiting
  for the robot camera" still shows below "Paused for a scene scan". `CameraStatusBar` says PAUSED during a scan, so it
  is probably the static placeholder of another screen (`LabDisplay.cs`, about line 107). Next: check on the headset.
- **The scan's render cost.** The keep-out uses 16 boxes since round 4 (12 dropped 35 % of a test cube in front of
  RECORD on one scan). In the editor the scan costs 0.37-0.52 ms at 16 boxes against 0.25 ms at 12; the headset's cost
  is unmeasured, and the S2 frame-rate gate decides it. If it does not fit, merge only neighbouring controls at 12 boxes.
- **`robot/recon/tests/test_scan_file.py` needs a version 0 export** at `~/work/recon-scan-export/12-03-v6` (or
  `TELEOP_RECON_V0_EXPORT`); without one, its export tests skip. Next: commit a small fixture, or build one in the test.
- **The room, as seen in the round 6 previews** (`12-03-r11a03`, `12-15-r11a`; every check passes):
  - *The link lamp floats.* The red rectangle on the floor (`Workcell/StatusRing`) stays at the lab floor's height
    (y 0.0035) while the room's floor lies 0.1 to 0.2 m lower, so in wide views it hangs in the air. Next: drop it to
    the room floor's height while the room floor is drawn, or hide it with the floor and show the link state elsewhere.
  - *The backdrop is open at the top,* so the camera's clear colour (dark blue) shows above it in wide views, and a
    thin seam of it shows between the floor and the backdrop from behind. Next: a cap or a matching clear colour while
    the room shows, and a floor that reaches the cylinder.
  - *The invented table reads lighter than the real one.* The 12-15 support extension is 80 % invented: light grey
    against a dark real table, with blocky texel-sized edges round the seen patch near PREV/NEXT. Next: tone invented
    support texels toward the seen texels' mean rather than toward their own luminance, or dim harder on that kind.
  - *Rigs when the operator moves.* The 12-03 camera bodies (no tripods) and most of the 12-15 left rig sit inside the
    0.4 m keep-out from the default eye. If the operator leans back 0.2 m or more, the 12-03 bodies appear as small
    grey boxes floating 0.4 m over the bench's near edge, and the fringe of the 12-15 rig fades in. Check on the headset.
  - *Bench gaps show the floor.* Where the scan's table does not cover the virtual bench (whose top is hidden while a
    scan shows) one sees down to the floor, now the room's light-grey floor. It predates the room.
  - *`ReconToastBacking.mat` churns* from 2990 to 3000 on every Unity load: the generator sets the queue
    (`RenderQueue.Transparent - 10`) and URP resets it. Next: set `_QueueOffset` instead of the queue.
  - *The device's cost is unmeasured.* In the editor the room adds about 0.5 ms over the bench scene; the S2 gate decides.

## femtod: left for the robot (parked 2026-12-17)

- **The motion thresholds at 15 and 30 fps.** `motion_mean_mm = 3.0` and `motion_changed_frac = 0.005` were measured
  at 5 fps; at higher rates the 0.4 s lag spans more frames and the noise per pair is the same, but nobody has checked.
  The callers keep `pre_max_s = 0` until a still/moving recording at the service's rate confirms them.
- **The tap's `capture_ns` keeps the transport delay.** The lower envelope removes the queueing jitter but not the
  fixed delay (about 400 ms after the SDK's global stamp at 5 fps on 2026-12-15). Measure it at 30 fps on the robot
  (CameraHost's timestamp spike against `tap_stamp = global` and `host`) before the side views' stamps feed latency
  figures; ADR 0014 §4 wants start of exposure.
- **The motion check's small-sample guard.** femtod gives no score (and so "moves") when a pair has under 16 valid grid
  pixels or under 1 % of the grid; `motion_check.py` scores any non-empty pair. The golden does not reach the case.
  Next: adopt the guard in `motion_check.py` and the golden, or drop it from femtod, by agreement.
- **The SDK's different depth and colour rates** are settled from the headers (free-run only) but not tried on the
  cameras; `status` shows `rate_note` when the camera refused.
- **The streamed still on the robot** (round 2). `femtoctl still --tar` polls the folder every 20 ms; on the GPU
  machine that cost 0.2 s of CPU over a 14 s still, on the Jetson perhaps 4 to 6 times that (untried). Over the real
  robot -> PC -> GPU pipe the overlap is untried too: in replay with a 2.4 MB/s reader the 32 MB still was read whole
  0.01 s after `done` (27.4 s after the request when tarred at `done`). Measure both on the first re-scan through
  femtod; inotify through ctypes is the fallback if the polling shows.

- **A re-scan could reuse the full scan's surroundings** (rescan-swarm round 2, build role; measured, not built). In a
  warm 12-15 build (n070, 21.4 s) the texture stage takes 6.7 s, of which the surroundings take 5.2 s (the two tripods
  3.5 s, on worker threads 1.7 + 1.8 s; the plates 0.7 s; classification 0.5 s; camera offsets 0.1 s) and the room 1.0 s
  (LaMa inpainting 0.95 s). Reusing the session's full-scan results when the rigs have not moved would save about
  3.5 s (tripods only) to 5-6 s (surroundings and room) of a ~19-21 s warm re-scan. What it would depend on: the same
  calibration (camera poses and intrinsics: the tripods are fitted in their frames); a depth-change test outside the
  work zone (the fixed cameras' median depth and steady masks feed the tripod fit); no new object in front of the
  tripod evidence (the scan's object meshes and the other bodies' z-buffer cut it); the same SAM plate masks; and for
  the room, the same plate colours and no person in the frames. Next: a cheap "rig unchanged" test (median depth and
  colour outside the work zone against the full scan's) and a reuse path behind it, checked byte for byte against a
  fresh fit on a re-scan whose rigs did not move.
- **torch.compile makes the fit depend on what the process compiled before** (rescan-swarm round 2, build role). The
  SDF kernels (`prim.py`, `compile_fn`, `dynamic=True`) are compiled for the first shapes a process sees, and
  Inductor's size hints set the reduction order of the backward's sums. A warm server that built 12-03 then fitted the
  12-15 still's teal box 0.1 mm differently (IoU 5e-4); a fit worker that ran the leave-one-out pieces alone, freshly
  compiled, differed from the serial build on 12-03 (purple block, IoU 5e-4, 1 px). With `TELEOP_RECON_NO_COMPILE=1`
  every one of these matched. The warm server now drops its kernels when the camera setup changes
  (`device.kernel_family`) and routes each piece to a fixed worker, and every check matched byte for byte; within one
  camera setup the identity is measured, not guaranteed. Next: make the kernels shape-history-free (compile only the
  forward and reduce the parameter gradients eagerly, or `mark_unbacked` sizes so Inductor uses fixed hints). It
  changes the scan's last digits once, so it needs the accuracy table (n070, n100, 12-03), and then a warm build and
  any number of fit workers equal a cold serial build by construction.
- **CUDA graphs do not fit the recon fit loop as it stands** (rescan-swarm round 2, build role; tried, not kept). Cudagraph
  trees (`torch.compile(mode="reduce-overhead")`) refuse the SDF backward ("tensor(s) in the cudagraph pool not tracked
  as outputs", even with cloned outputs and `cudagraph_mark_step_begin` per step). On the no-grad ray searches alone
  they run: a cold n070 build was byte-identical but no faster (fit 16.2/15.9 s against 15.7/15.8 s serial). In a warm
  server, the second recording (n070 after n100) failed with a bare `AssertionError` inside the graphed search, so the
  teal box kept its hull (surfaced by the fit-error warning). `tilt_box` syncs to the host (`float()`) per pivot and tilt
  around nvdiffrast, and `hull.carve` is numpy/scipy on the CPU, so neither can be captured without a restructure.
  Next, only if the fit stays launch-bound after the shape-history fix above: graph a hand-written, fixed-shape inner
  step (padded ray batches, eager-free gradients) and check it byte for byte, warm, across recordings.
- **The held-out depth count falls off a cliff at 62 frames** (rescan-swarm round 3, review finding; documented in
  `build.depth_split`, not changed). From n = 62 a fixed camera's median takes 60 frames spread over the recording, and
  the held-out frames are only those of a 30-point spread that miss them:

  | n | 30 | 59 | 60 | 61 | 62 | 64 | 70 | 80 | 90 | 100 | 120 | 140 | 200 |
  |---|---|---|---|---|---|---|---|---|---|---|---|---|---|
  | held-out frames | 15 | 29 | 16 | 14 | 1 | 2 | 4 | 6 | 11 | 12 | 9 | 16 | 19 |

  The re-scan default (70 frames) rests on 4 per camera. The still-length study measured that N = 70 passes the accuracy
  gate under exactly this rule, so nothing is broken today, but the choice by held-out depth sees fewer frames than its
  name suggests, and more frames can mean fewer held out (100 → 12, 120 → 9). Proposal: hold out every frame the median
  does not take, up to HELD_DEPTH_FRAMES, spread evenly (n = 70 → 10, 100 → 30). It changes every scan, full scans
  included, so it needs the accuracy table again: kept part per object, IoU within 0.012, no object missing or spurious,
  on the 12-15 still at n070 and n100 and on 12-03, plus the n030 study row.
- **femtod: the IR stream can still be switched off under a job that begins during the switch** (rescan-swarm round 3,
  femtod role; review finding 14, partly fixed). After an `ir_every` job the SDK thread now turns IR off only while no
  job runs, but a restart of the pipeline that began between jobs is not interrupted if the next job (with IR) is
  accepted meanwhile: that job then waits for IR to come back, up to its `max_wait_s`. Rare (IR is for calibration
  stills, not re-scans) and it fails with `timeout`, never silently. A full fix keeps IR on for a grace period after
  an IR job, or has the job request IR through the source and wait on its answer.
- **femtod's SDK paths from round 3 are compiled, not run** (rescan-swarm round 3, femtod role). The SDK thread's
  try/catch (an `ob::Error` while streaming reopens that camera; one that ends the thread marks the cameras `opening`
  and exits 1), `configure()` reporting through a string instead of redirecting `std::cerr`, and the wrapped
  `startPipe`/`close` build against Orbbec SDK 1.10.37 (x64) with no warnings, but the tests run the NO_SDK replay
  source only. Check on the robot: unplug a Femto while it streams (state `opening`, reason given, the other camera
  unaffected), and `journalctl -u teleop-femtod` for refusal reasons on a bad `depth_mode`.
