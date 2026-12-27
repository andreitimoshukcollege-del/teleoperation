# Recon in the app: the scene watch

Written by the Watch agent on branch `recon-scan-watch`. Part of ADR 0040 amendment 3 (the scene scan on the headset) and
of the recon-in-the-app protocol (docs/recon-scan-delivery.md, decisions D2, D3, D4 and D6).

The scene watch runs on the PC while the operator works. It decides whether the scan the headset shows still
matches the workspace. It reports one of three things:

- **unchanged**;
- **scene changed**: what changed, where, how much and since when;
- **new place**: the views no longer match the scan at all, or a Femto moved.

It reports by writing the robot's `~/recon/watch.json`, which RobotHost turns into the headset's status: Watching,
SceneChanged, AutoRescanSoon and ScanNeeded. With the headset's AUTO on, a change that persists while the arm
rests starts a re-scan (`just recon-rescan`). The watch moves nothing. It uses pretrained models only, and trains
nothing.

## Running it

```bash
just recon-watch                          # the real robot (looked up as every recipe does)
just recon-watch twin=1                   # Isaac twin 1 on the GPU machine (ports 100·N up)
just recon-watch auto=off                 # report only, never re-scan
just recon-watch rescan=dry seconds=60    # log the re-scans it would start; stop after a minute
```

- **Where it runs.** Attached, on the PC: the RTX 4060 laptop. Never run it detached on the GPU machine.
- **Stopping it.** Enter, or Ctrl+C.
- **What it needs.**
  - `robot/recon/.venv`, from `just recon-setup local`.
  - RobotHost started with `--recon-dir` and `--joint-observer-port 6010`. `deploy-robothost` and the twins pass
    both.
  - The session's calibration at `$RECON_SESSION_DIR/calib.json` (default `~/recon-session`), which
    `just recon-scan` writes. `calib=<file>` overrides it.
- **Arguments.** All are `key=value`: `host=`, `twin=`, `calib=`, `auto=obey|off`, `rescan=<command>|dry` and
  `seconds=`.

The CLI underneath is `python -m teleop_recon watch` (run it from `robot/recon`). It has three subcommands:

| Subcommand | What it does |
|---|---|
| `watch live --host H [--recon user@host\|local:DIR] [--scan F] [--cam ID=PORT] [--joint-port P] [--scan-port P] [--rescan-cmd CMD\|dry] [--auto obey\|off] [--seconds S]` | What the recipe runs. |
| `watch replay REC [REC ...] --calib C [--scan F] [--takes-root D] --out DIR [--realtime] [--sim-auto]` | Runs recorded Femto sessions (and, for joints, their takes) through the same loop. It writes `watch.json` and `watch-events.jsonl` (every state change, write, countdown, cancel and trigger) into DIR. `--sim-auto` stands in for a RobotHost with AUTO on and the scan offered, so the countdown and trigger run without a robot. Re-scans are logged, never run. |
| `watch eval --out DIR ...` | The headless evaluation below. |

Common options are `--people auto|download|off`, `--persist T`, `--idle I` and `--cooldown S`. The person
segmenter is used only when its weights are in the torch hub cache, unless you pass `--people download` once.

## What it reads

| Input | From | Used for |
|---|---|---|
| Live colour, both Femto Bolts | CameraHost's **observer** role (ADR 0014 amendment 7: keepalive v2, role 1, capped at 2 fps per camera, never displaces the headset). Ports 6008 and 6009, +100·N for a twin | everything |
| Joint states | RobotHost's joint observer port 6010 (ADR 0018 amendment 10), through Delivery's `recon_wire.JointObserver` at 10 Hz | masking the arm in each frame, and whether the arm is idle (D2) |
| The offered scan (`.tscan`) | robothost.json's `offer_sha256`. In order: the local copy `$RECON_SESSION_DIR/current.tscan` if its sha256 matches, then a cache in `$RECON_SESSION_DIR/watch/`, then RobotHost's scan port 6006, then `ssh cat ~/recon/current.tscan`. Every copy is sha256-checked | the scan check, and naming the changed parts |
| The session calibration | `$RECON_SESSION_DIR/calib.json`, reloaded when it changes | each Femto's pose and intrinsics |
| robothost.json | the robot's `~/recon`, read every second | AUTO (`auto_rescan`), `offer_sha256` and `pipeline_state` (the watch pauses while it is scanning..delivering) |

The joint observer is required: without joints nothing can mask the arm. A refusal (another observer has the slot)
or silence (an older RobotHost) stops the watch with a message.

## Method

Two comparisons run per camera. Both work on undistorted colour, with the robot masked out.

### 1. Live watch: the sensitive one

The **reference** is a robot-free median of 5 frames over at least 2 s. It is taken after the scan check has
answered, from frames whose mean brightness agrees within 10%, which keeps auto-exposure steps out of it. Where
nothing changed, it is updated slowly (α 0.05), so slow lighting drift never builds up.

Each new frame is compared with the reference at 640×360. A pixel's dissimilarity combines two terms:

- **Texture.** 1 − the best zero-mean normalised cross-correlation in a 7×7 window, over shifts of up to 2 px,
  after a global shift estimate (±12 px). This is invariant to gain and offset, so exposure and lighting changes
  cancel, and it tolerates small shake.
- **Colour.** The chromaticity distance after a global white balance. It is scaled so that 0.035 counts fully, and
  it catches a same-texture object of another colour.

Some pixels are left out of the comparison:

- flat pixels (local std under 3 grey levels) and saturated pixels (any channel ≥ 250, i.e. specular highlights);
- the robot: the URDF posed at the joint readings 0.2 s either side of the frame, grown 1.5 cm plus 8 px;
- people, when the segmenter runs. It is torchvision's DeepLabV3-MobileNetV3, pretrained (VOC person class).

Pixels whose dissimilarity exceeds 0.5 are opened with a 2 px radius, which drops shadow edges and seams, and
grouped into blobs. A blob becomes a **change** only when all of these hold:

- it covers at least 0.12% of the view (about 280 px);
- it lies on the workspace (the scan surface within 1 m of the arm's yaw axis);
- it starts more than 8 cm from the arm and more than 20 cm from the chassis and turntable, where the cable bundle
  and the arm's own shadow live;
- its pixels have stayed different from the reference, and **the same as each other** (live-to-live dissimilarity
  under 0.35), for 4 s. A person, a hand and the arm keep moving, so they never stay the same; an object that was
  moved does.

The scan's part ids at the blob's pixels name what changed, for example "box 3 moved". Without a scan, the text
names the view and the region of the view.

### 2. Scan check: the coarse one

The live frame is compared with the scan, rendered from the camera's calibrated pose with the recon package's
torch rasteriser (colour, depth and part id at 320 px). When the build corrected the cameras' poses, the scan's
manifest says so (`registration`), and the watch renders that scan, and masks the robot, from the corrected
poses. A scan's texture is not a photograph, so the check compares geometry, not colour: how much of each part's
outline is supported by a live edge within 2 px, against the view's chance level (the live edge density). It
runs on every frame until the startup answer, and every 5 s after that.

It answers three questions:

- **D4, the startup answer.** Once each camera has 3 checks, the offered scan is **changed** when an object part's
  outline support is under 0.35, or under 1.25 × chance, in at least 2 of a camera's last 3 checks. An object part is
  one of kind `object` in the scan's `part_meta`, whatever its name. A person
  crossing once does not count. Until it has answered, the watch writes no `scan_sha256`, so silence cannot be
  read as "unchanged". An offer made before a restart is checked the same way.
- **New place.** A view **matches** when its outlines are supported at least 1.1 × chance and the best global
  shift lies inside the ±12 px search. When the last 3 checks of every camera fail that, the result is
  `new_place`: "the views don't match the scan: a new place, scan needed".
  - Evidence from the real views on 12-03 and 12-15: matching views scored 1.17–2.03; a view of another scene
    scored 0.44–1.04, or reached its best only at the search's edge. The edge rule was added after the first
    evaluation, in which the 12-03 left Femto scored 1.31 against the 12-15 scan with its shift pinned at 12 px.
  - A check whose live edges are denser than 0.8 (a dark, noisy frame) is inconclusive.
- **Camera moved.** When one camera fails the match, or its best shift has moved 6 px from its startup value in 3
  checks running, the result is `new_place` with the text "<id> Femto moved: recalibrate". A re-scan cannot fix
  that.

## The re-scan policy

`watch_policy.Policy` is a state machine (`starting`, `watching`, `changed`, `countdown`, `rescanning`, `paused`,
`new_place`). The clock is passed in, and the policy does no I/O.

| Setting | Value | Meaning |
|---|---|---|
| T (`persist_s`) | 10 s | a change must have been reported this long (on top of the detector's own 4 s) ... |
| I (`idle_s`) | 5 s | ... with the arm idle this long (every joint within 0.5° of where it settled) ... |
| countdown | 5 s | ... before the countdown, which watch.json's `auto_rescan_in_s` carries (the headset shows AutoRescanSoon, D2) |
| cooldown | 300 s | at most one auto re-scan per 5 min |
| heartbeat | 4 s | watch.json is rewritten at least this often (D3: at most 5) |
| after a run | 5 s | the wait after a pipeline run, for the Femtos to stream again |
| stale joints | 2 s | with no joint reading for this long, the arm's state is unknown and no re-scan starts |
| stale robothost.json | 5 s | RobotHost is taken as down, and AUTO as off |

- **AUTO belongs to RobotHost.** robothost.json's `auto_rescan` is off at every start, and only the headset turns
  it on. `auto=off` on the watch's side overrides it to never.
- **What cancels a countdown.** AUTO off, robothost.json going stale, any arm motion, the change going away, or a
  pipeline run starting. The cancel and its reason go to the log and to `watch-events.jsonl`.
- **At zero.** The watch runs `just recon-rescan auto=watch why="<text>"` from the repo root. That run carries
  AutoTriggered, and its first stage shows `why`.
  - Exit 75 means another run holds the lock. The policy reads it as busy and waits for the pipeline to finish.
    The cooldown counts from the trigger whatever the exit code.
  - The re-scan is a Femto still, built with the session calibration, and moves no arm. It stops the camera
    senders for about 20 s, so the watch pauses (`pipeline_state` scanning..delivering) and then checks the new
    offer from scratch.
- **The operator's re-scan.** The headset's RESCAN goes through RobotHost's request log to `just recon-serve`, not
  through the watch. The watch sees the run in `pipeline_state` and pauses the same way.
- **New place never triggers anything.** It is written as `new_place` (ScanNeeded), and the session-start flow
  (`just recon-scan`, which sweeps the arm) waits for the operator.

watch.json (v 1, docs/recon-scan-delivery.md section 1):

- **The v1 fields.** `changed`, `new_place`, `scan_sha256` (empty until the D4 answer), `score`, `text`,
  `changed_parts` (at most 4 part indices, named in `text`, D6) and `auto_rescan_in_s` (only during a countdown).
- **Extra keys**, which RobotHost ignores and the logs keep: `cams` (per camera: ready, blob count, lighting, scan
  match, parts), `watch_auto`, `camera_moved` and `watch_state`.
- **How it is written.** Through ssh to `robot_link watch` (tmp then rename on the robot), from a worker thread,
  so a slow link never stalls the frames.
- **When nothing arrives.** The loop still ticks while the cameras and joints are silent (a scan holding the
  Femtos, or CameraHost down), so the heartbeat holds.

## Evaluation

`python -m teleop_recon watch eval` replays recordings through the detector and the policy as fast as they go,
on the GPU machine. Run it attached, through `~/work/recon-scan/watch/real-eval.sh`; outputs go to
`~/scratch/recon-scan/watch/eval/<name>/eval.json`. The metrics are docs/metrics.md section 11.

### Real recordings

| Case | Recordings | Calibration, scan | What should happen |
|---|---|---|---|
| neg-1215-scan | 12-15 scene-still, then scan-sweep (the arm sweeping the wrist camera) | s0-calib new-cold, scan new4 (that scene) | nothing |
| neg-1203-scan | 12-03 handeye1, 2b and 3 (the arm moving throughout) | 12-03 allkc, scan full12 (that scene) | nothing |
| neg-1201-scene1 | 12-01 scene1 still | 12-01, no scan | nothing |
| pos-1201-box-moved | 12-01 scene1 still, then the arm take, with the box moved between them | 12-01, no scan | one change, after the box moved |
| offer-1215-vs-1203scan | 12-15 recordings, offered the 12-03 scan | | new place or changed |
| offer-1203-vs-1215scan | 12-03 recordings, offered the 12-15 scan | | new place or changed |
| offer-1215-match, offer-1203-match | each scene, offered its own scan | | unchanged |

Results (runs `real2`, people off, and `real3`, people auto with the segmenter on the CPU; both on the GPU
machine at commit f45d46c0 and earlier, identical verdicts):

| Case | Watched | Result | Policy |
|---|---|---|---|
| neg-1215-scan | 448 s | 0 false positives; startup answer unchanged | no countdown |
| neg-1203-scan | 2007 s | 0 false positives; startup answer unchanged | no countdown |
| neg-1201-scene1 | 86 s | 0 false positives | no countdown |
| pos-1201-box-moved | 1589 s | one change, "left view middle left changed", from 1516.8 s to the end. The arm take starts about 1512 s after scene1 by the folder times, so it was reported about 5 s into the first recording that shows the moved box | one countdown, cancelled by "the arm moved" (the take moves the arm throughout); no trigger |
| offer-1215-vs-1203scan | | new place after 1.8 s | |
| offer-1203-vs-1215scan | | new place after 1.2 s | |
| offer-1215-match | | unchanged after 2.1 s | |
| offer-1203-match | | unchanged after 1.3 s | |

- **All 8 cases right.** The real negatives total 2541 s (42.4 min) with no false positive: 0 per hour, on
  42 minutes only, so the bound is loose.
- **The longest write gap** (`watch_max_write_gap_s`, the gap less the recordings' own holes) was 4.3 s, inside
  D3's 5 s.
- **The scan check answered within 2.1 s** of the first frames in all four offers (D4).
- **Compute.** On the GPU machine with nvdiffrast, 0.14 s a frame (people off) to 0.33 s (people on, segmenter on
  the CPU). Since commit acf5433b the segmenter runs on the GPU when there is one. On a CPU-only torch (the PC's
  `robot/recon/.venv` from requirements-test.txt is `torch+cpu`) the first measurement was 0.79 s a frame, of which
  0.63 s was the robot mask (five posed renders a frame in the torch rasteriser). The CPU rasteriser now renders
  the mask at half size and widens the margin by the lost pixels: 0.34 s a frame (neg-1201-scene1, 8 threads,
  people off, still 0 false positives). The Femtos send 2 frames/s each, so a CPU-only watch keeps up with about
  3 of 4 frames. The live source keeps only the newest frame per camera and drops the rest, so it never falls
  behind; it reacts a little later. A CUDA torch on the RTX 4060 removes the gap.

### Isaac twin

The 136 source takes of `jetrover_views_set1_20261202` were run scan-free, using the live watch only and each
take's own camera records as calibration. A **knock** is an object that moved more than 3 cm or turned more than
30°, by robothost.jlog's WO records. A knock is **judged** when at least 10 s of the take is left after it and the
gripper spends at least 6 s of that more than 15 cm from where it was. The detector by design starts no change
within 8 cm of the arm, and the twin's arm often stays beside the object it pushed.

Results (run `twin-full2`, commit acf5433b, people auto, on the GPU machine; 10 188 frames in 2452 s of compute):

| | Count |
|---|---|
| takes | 136 |
| knocks | 57 |
| judged | 10: **8 detected, 2 missed** |
| not judged: under 10 s of the take left | 13 |
| not judged: the arm stayed within 15 cm | 34 |
| not judged, but reported anyway | 16 of the 47 |
| detection delay (judged, detected) | median 5.1 s, p90 7.0 s (the detector's 4 s persistence included) |
| false positives | 17 in 1422.6 s of knock-free watching, **43 per hour**, in 13 takes |
| policy countdowns, triggers | 0, 0 (no change lasted the policy's 10 s, and the takes run 16 to 28 s) |
| longest write gap | 4.56 s |

- **The misses.** Both misses are object 71 (mug-sized), moved 3.1 to 3.2 cm and turned 18°: just over the knock
  threshold.
- **The false positives.** All but one are the lower-left or lower-right region of a third-person view, from
  0.5 s to 8.7 s long: the arm's shadow in the reference (see the limits below). One take (401) has an upper
  region.
- **Judging.** The judged count is small because the twin's scripted arm usually stays beside the object it has
  just knocked, which the detector leaves alone by design (8 cm). Detections and misses are counted over the
  same judged set; the 16 detections of unjudged knocks are listed apart and not counted.
- **Twin and real are not pooled.** The twin's 43 per hour comes from short, arm-busy takes, which are the worst
  case for a shadow in the reference. The real recordings, with the same thresholds, had none in 42 minutes.

## Known limits and risks

- **Shadows in the reference (twin).** The arm's shadow can be baked into the reference. When the arm leaves, the
  lit floor there reads as a change. This is most of the twin's false positives: lower-left or lower-right regions
  of a third-person view, 0.5 to 9 s long. None lasted the policy's 10 s, so none would have reached a countdown.
  The takes are short, though, so some events were cut off by the take's end.
- **A knocked object next to the arm is not reported** until the arm leaves it by 8 cm. This is deliberate,
  against the cable and shadow, and it is why 34 of the twin's knocks were not judged.
- **Small knocks.** Both twin misses are a mug-sized object (object 71) moved just over 3 cm and turned 18°.
- **The scan check depends on the calibration.** A calibration a few pixels off lowers the outline support. The
  1.1 threshold has margin on the two real scenes (matching views scored 1.17 at the lowest), but a worse
  calibration could read as a moved Femto. That would show ScanNeeded and "recalibrate", never trigger a re-scan.
- **People.** None of the evaluated recordings has a person moving in front of a Femto for long, so the people
  rule is untested on real data. The real cases gave the same verdicts with the segmenter on (`real3`) and off
  (`real2`), and the twin has no people. Against a person, the watch relies on the stability rule (a person keeps
  moving) and on the segmenter, which needs its weights in the torch hub cache (`--people download` once) and
  costs about 0.2 s a frame on a CPU. A person standing still for 4 s in view of the workspace would read as a
  change; the policy's 10 s and the idle-arm rule make a re-scan from that unlikely but not impossible.
- **The PC's CPU torch.** See the compute note under the real results: about 3 of 4 frames on a CPU torch.
- **Long watches.** The longest real recordings are 26 min (the 12-01 arm take) and 33 min (12-03), each with the
  arm moving. Watches of hours, or across a change of daylight, have not been evaluated.
- **The real robot has not been watched live.** The live source, the link and the recipe are tested over
  loopback (a fake CameraHost and a fake joint port) and against a local recon folder. The robot is off, and the
  twin is stopped.
