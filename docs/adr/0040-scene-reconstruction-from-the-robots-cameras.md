# 40. Scene reconstruction from the robot's cameras, anchored to the robot, evaluated on the twin

## Status

Proposed (2026-12-01). Mostly design. Built so far: the recording tools of amendments 1 and 2; amendment 3's scan for
the headset (items 11 and 12) and amendment 4's board-free hand-eye solve, both on main since 2026-12-17; amendment 9's
and amendment 10's corrections of that scan; amendments 11 to 19 and 22 correct and extend it further.
A throwaway spike ran most of P0 on the 2026-12-01 recordings; its results are in P0's "as built" part. Not accepted
until the user says so.

Root `CLAUDE.md` ("Direction", "Where new code goes") says a capability that interprets the world needs an ADR before
any code. This is that ADR, for the user's next step: **scene reconstruction on the headset from the robot's camera
feeds, consistent whatever the camera positions**. It builds on:

- docs/adr/0014 (camera downlink; amendment 4: recording and calibrating the three real cameras);
- docs/adr/0032 (Isaac cameras; decision 5: depth and masks are privileged labels);
- docs/adr/0037 and 0038 (twin scenes and safety data). Its amendment "V, views" is on branch `v2-views` and not on `main`
  at 232b967;
- docs/adr/0039 (the Femto Bolt depth model). It is on branches `femto-depth` and `femto-tune` and is still Proposed.

## Context

### What is true today

**No predictor, no host and no headset code interprets an image.** The robot reports its own body: the wrist pose and
the joint-state stream (ADR 0018). The headset shows camera feeds on floating displays (ADR 0014, ADR 0032 amendment 4).
The twin's world is drawn from the scene file, not reconstructed. The headset's IK and RobotHost's refusal check ignore
objects on purpose.

**The real JetRover's cameras** (ADR 0014 amendment 4, `docs/later.md` on branch `later`, `recordings/depth/`):

| Camera | Where | What it gives |
|---|---|---|
| `left` (Femto Bolt, CL8K14101J3) | third-person, tripod | ToF depth (NFOV unbinned 640×576, 16-bit mm) and IR, through Orbbec SDK v1.10.37 on the Jetson (`just femto-record`); colour 1280×720 (recorded, and streamed live to the headset at 30 fps by CameraHost on port 6008) |
| `right` (Femto Bolt, CL8K14101EY) | third-person, tripod, 46.7 cm from `left` on 2026-11-24 and 49.5 cm on 2026-12-01 (re-placed; P0 as built) | the same (port 6009) |
| `front` (Orbbec DaBai DCW) | normally on the wrist; third-person behind the robot for now | colour 640×360 at 30 fps (port 6003). Its depth needs Orbbec's SDK, and nothing reads it |

- **The Femto Bolts run on DC power now.** `femto-record` writes per camera:
  - depth, IR (every n-th frame) and colour;
  - `calibration.json` (factory intrinsics, distortion, `depth_to_color`, sync configuration);
  - `index_<stream>.csv`: device, SDK and global timestamps, plus the host's CLOCK_MONOTONIC and CLOCK_REALTIME at the
    callback.
- **The recordings of 2026-12-01** are in `recordings/depth/` on the PC and the cluster archive
  `/projects/world-models/timoshuk.a/teleop-data/real-cameras/depth/`. All are at 5 fps:
  - `20261201T232543Z-calib`: 120 s of the ChArUco board (7×9, 28/21 mm, DICT_5X5), with IR on every frame;
  - `20261201T233329Z-scene1-still`: 95 s of a still scene;
  - `20261201T235841Z-arm-take`: 100 s holding the 60 s scripted arm take with joint states (take 5, LeRobot
    `jetrover-real/free-play` episode 3). It has 490/488 colour and 501/500 depth frames per camera, with no queue drops
    and no SDK index gaps.
- **The Jetson Nano can run the depth engine.** While recording both Femto Bolts at 5 fps, its CPU was about 45–55% busy
  (`cpu.log`). Its maximum depth rate with both cameras has not been measured.
- **The two Femto Bolts are not hardware-synchronised.** `calibration.json` reports `syncMode` 2 for both. In Orbbec's
  enumeration that is standalone; I read this from the enum, and nobody has checked it on the device. Microsoft's guide
  for the same depth module says overlapping depth cameras must offset their captures by at least 160 µs, or their
  lasers interfere ([ms-sync]). Whether our two interfere has not been measured. Their frame clocks are free-running:
  the right camera runs 0.5% fast, so the offset between them sweeps 0–100 ms at 5 fps (P0 as built).
- **Calibration so far.** The 2026-11-24 colour-only ChArUco recording (`scripts/gpu/charuco_calibrate.py`) gave:
  - intrinsics rms 0.37–0.40 px;
  - a joint pose solve with reprojection rms 0.53–0.91 px;
  - a front→left→right loop closure of 0.99° and 8.6 mm before the joint solve.

  **No camera is calibrated to the robot's base.** Moving a camera invalidates its pose.

**The twin** (Isaac Sim on the RTX 5090):

- **What it records.** Exact colour, metric depth and instance masks for its fixed cameras: `third-left` and
  `third-right` (640×360, 69°, about 1 m from the work area) and `wrist`. Each frame joins the robot's state exactly. Every
  object's pose (`WO`), size factor (`WZ`) and the scene file are recorded, so the true geometry of every frame can be
  rebuilt. Contacts come from `WC`.
- **Opt-in view cameras** (ADR 0038 V):
  - **Placement:** random seeded viewpoints, drawn around the workspace under rejection rules, or fixed spec positions.
    They are static, or moving on closed loops (`recon.json`: 2 views, 30% moving; `recon-720.json`: a 1280×720 slot like
    the Femto colour).
  - **Held-out directions:** the robot's left side, azimuth 60–120°. `safety-holdout.json` draws only inside that
    region, and `safety.json` never does.
  - **Records:** `VS`, `VW` and `VP`.
  - **The recon spec makes no split promise:** 295 of its 2,000 offline draws fall in the held-out region.
- **A Femto depth model** (ADR 0039):
  - it writes `<camera>.depth_femto` beside the exact depth;
  - `femto-warp` is recommended because it adds no GPU;
  - it was fitted to HILO's Azure Kinect data and has not been checked against our own devices.
- **Safety datasets with depth and masks** (`--views --depth-masks 160x90`):
  - per-episode `.npz` sidecars, nearest-sampled so a pixel's depth and id are one surface's;
  - plus `scenes.jsonl` with every camera's intrinsics and pose and every object's pose;
  - two twins make about 240 takes an hour together (ADR 0037, `docs/agent-operations.md`).
- **Limits:**
  - the room is an HDRI at infinity, so nothing beyond the screens and floor has depth;
  - two twins with one view each run at 22.2 fps, not 30 (parked in `docs/later.md`).

**Compute:**

| Machine | What it can do |
|---|---|
| Jetson Nano | runs the cameras and the depth engine; weak otherwise |
| PC | RTX 4060 laptop, 8 GB |
| 5090 | runs the twins |
| Explorer cluster (H200) | training only |
| Galaxy XR headset | Snapdragon XR2+ Gen 2. Displays default to 72 Hz, with 90 Hz "upon service request" per press reports ([gx-sam], [gx-press]) |

### The question, made precise

"Consistent whatever the camera positions" can mean three things. This ADR treats all three as requirements and measures
each separately:

1. **Placement-robust.** Reconstruction quality does not collapse when the cameras stand somewhere else. This is measured
   as the spread of quality over camera placements of one scene state.
2. **View-consistent.** Reconstructions of one scene state from two different camera sets agree with each other and with
   the truth, and a reconstruction looks right from a viewpoint no camera had. This is measured on held-out viewing
   directions.
3. **Placement-agnostic to set up.** After a camera is moved, the system recovers its pose without a manual calibration
   session. This is measured as pose error after re-placement, with no oracle help.

### Why the latency work wants this

Root `CLAUDE.md` lists view synthesis among the platform's axes, and ADR 0014 resolved question 2 deferred the
"classical predictive display", which needs the cameras' extrinsics. A reconstruction in the robot's base frame does two
things for latency:

- **The headset can render it from the operator's current head pose at display rate.** Head motion then never waits on
  the network.
- **The arm, which moves fastest, is already drawn from joint states and the predictor.** It can be composited into that
  scene.

That is an inference from the architecture, not a result. Stotko et al. built the decoupling for a mobile robot in VR,
but their abstract reports no latency figure ([stotko]). It is why P3 measures it.

## Decision

### 1. One canonical output: metric geometry in the robot's base frame

- **The frame.** Every method, classical or learned, produces geometry in the robot's base frame, in metres, ROS
  convention (Core's). No method's own arbitrary frame counts as output. Anchoring to the base frame (decision 5) is part
  of each method and is scored with it.
- **Internal representation: a colour TSDF** over a workspace box, the arm's reach plus margins:
  - the box is x −0.10 to 0.70 m, y ±0.50 m, z from 0.05 m below the table top to 0.50 m above it, set per scene file;
  - voxels are 5 mm, with 2 mm and 10 mm swept in P1;
  - each voxel holds a truncated signed distance, a weight and a colour, as in KinectFusion's volumetric fusion
    ([kfusion]);
  - it is chosen because it fuses noisy depth from any number of calibrated cameras, carves free space (so a removed
    object disappears), and yields a mesh for display and an occupancy or distance field for later consumers. nvblox
    computes TSDF, occupancy, ESDF and meshes incrementally on GPUs ([nvblox]).
- **Evaluated output: point samples of the surface.** Every method is scored on points sampled from its surface: the TSDF
  zero crossing, a learned pointmap, or splat centres filtered by opacity. So the metrics (decision 9) compare methods
  whatever they store.
- **Headset representation: a vertex-coloured triangle mesh in voxel blocks** (16³ voxels, 8 cm at 5 mm), sent
  incrementally. Only changed blocks travel.
  - A mesh is what URP on Android renders natively. It needs no compute shaders, and the headset already draws meshes
    for the twin's world.
  - Gaussian splats are an appearance layer to evaluate (decision 8, P2), not the first output. Splatting renders in real
    time on desktop GPUs ([3dgs]). The Unity splat renderer that exists supports Vulkan, says mobile "may or might not
    work", reports some Android devices failing, and its author plans no further development ([aras]). Whether the
    Galaxy XR renders splats within its frame budget is unmeasured, and P3 measures it before splats are shown.
- **Not the output:**
  - NeRF-style fields, which are too slow to render at 72–90 Hz stereo;
  - raw per-frame point clouds, kept as baseline B1 (decision 8).

### 2. The robot's own body is never reconstructed

- **The arm is masked by its kinematics.** It is the one object whose geometry (URDF meshes) and pose (joint states) the
  robot always reports. Every depth frame has the robot rendered into it from FK at that frame's joint state, with a
  margin, and those pixels are excluded from fusion:
  - the margin is 15 mm, plus the arm's speed times the frame's timing uncertainty;
  - the robot includes chassis, links, gripper and fingers.

  The headset already draws the arm from joint states and the predictor, so it is drawn once.
- **The twin's masks are not used as input.** ADR 0032 decision 5 makes them privileged labels. On the twin they score
  the kinematic mask (`recon_arm_leak_pct`); they are never fused.
- **An object in the gripper moves with the arm and is not masked by the URDF.** P1 measures how much it smears (ghost
  share), and the remedy is P2's (a grown mask while the gripper is closed, or a dynamic layer).
- **Other moving objects** (a knocked box) are handled by free-space carving and a weight cap, so the map forgets. How
  fast it forgets is a measured trade (`recon_staleness_ms` against noise). The twin's `WO` gives the true time and pose
  of every move.

### 3. Where it runs, and the latency budget

| Stage | Where | Notes |
|---|---|---|
| capture, depth engine, light compression | Jetson Nano | the Femto Bolts are USB devices on the robot; the Nano already runs the depth engine. Nothing heavier runs there |
| fusion, meshing, learned inference, evaluation | PC (live, P3) or 5090 (offline, P0–P2) | the 4060's 8 GB is ample for TSDF fusion of decision 1's box at 5 mm (about 5 M voxels, about 60 MB dense). Learned models are first run offline on the 5090 (P2), and whether any runs live on the PC is P2's finding |
| render | headset | mesh blocks from the PC, arm from joint states and the predictor as now, video panels kept |

- **The headset never reconstructs.** Fusing depth there would compete with the 13.9 ms frame (72 Hz) and with the JPEG
  decodes already on its main thread (ADR 0014 amendment 2 item 4). That is rejected below.
- **The PC is new in the live loop** (open question 2). Today the headset talks to the robot directly.
- **Two loops with different budgets:**
  - **head motion:** local rendering at display rate, with no network on the path;
  - **world change:** from the first depth exposure that shows a change to the headset drawing it. Proposed P3 budget: p95
    ≤ 500 ms at a 5 Hz geometry update, and p50 ≤ 250 ms. For comparison, the live video's capture-to-send alone is about
    one frame period (ADR 0014 resolved question 1).

  These are proposals for the user to confirm (open question 7), and P3 measures the stage breakdown before any is
  claimed.
- **One clock domain for stamps.** A capture stamp stays in the robot's domain (Jetson CLOCK_MONOTONIC, RobotHost's clock)
  from the Jetson through the PC to the headset:
  - the PC adds only durations on its own monotonic clock;
  - the headset converts robot-domain stamps with the pose path's existing `ClockSync`, as ADR 0014 §5 does for video;
  - so the PC needs no synchronisation of its own.
- **The Femto stamp needs care.** `femto-record`'s `host_mono_ns` is the SDK callback time, not the exposure. The device
  timestamp is on the camera's clock. P0 fits each camera's offset to CLOCK_MONOTONIC (`global_ts_us` and `device_ts_us`
  against `host_mono_ns`), and the fitted offset is recorded, never assumed. The spike's finding (P0 as built): the
  frame time is `global_ts_us` put on CLOCK_MONOTONIC through each row's realtime–monotonic pair. It is 399 ms before
  the callback, and it agrees with the joint clock to tens of milliseconds.

### 4. Bandwidth: depth goes to the PC, geometry goes to the headset

- **Uplink, Jetson to PC.** Depth streaming is not implemented; ADR 0014 left it open. Estimates:

  | Depth stream | Size | Per camera | Two cameras |
  |---|---|---|---|
  | NFOV unbinned, raw | 737,280 B a frame (the `bytes` column of `index_depth.csv`) | 88 Mbit/s at 15 fps | 177 Mbit/s |
  | lossless PNG | about 121–166 KB a frame (ADR 0039: HILO's raw depth and the model; our devices' size not yet measured) | 15–20 Mbit/s at 15 fps | 29–40 Mbit/s |
  | RVL | claims ratios similar to or better than other lossless methods, much faster ([rvl]) | measured in P0 on our frames | |
  | NFOV 2×2 binned (320×288) | a quarter of the pixels | | |

  - PNG may be too costly to encode on the Nano, which is why RVL is measured.
  - Depth runs on its own flow, never multiplexed with poses (ADR 0014 §1's reason applies), with its own subscription.
    Its wire is decided in P3, as a depth mode of ADR 0014's chunked wire or a sibling, through an amendment to ADR 0014.
- **Downlink, PC to headset.** Mesh blocks with quantised positions (16-bit in the block) and 8-bit colour, about 12 bytes a
  vertex.
  - A 1.5 m² surface at 5 mm is about 6 × 10⁴ vertices (1.5 m² / (5 mm)²), under 1 MB once.
  - After that only changed blocks are sent: near zero for a still scene, a few blocks per moved object.
  - This is an estimate; P3 measures `recon_downlink_bytes_per_s`.
- **Tailscale relays (DERP) are not a target.** The live colour feeds already strain them (ADR 0014 Consequences).

### 5. The robot is the calibration target

Every camera's pose in the base frame comes from the robot itself, so a moved camera can be re-posed without a board
session:

- **Intrinsics.** For each Femto Bolt, the factory depth intrinsics and `depth_to_color` from `calibration.json`. For
  colour, the factory values, checked against the ChArUco intrinsics (0.37 px). For the DaBai, ChArUco.
- **Camera to camera.** The existing ChArUco joint solve, recomputed on the 2026-12-01 recording with depth and IR. Each
  Femto's depth camera can then be posed from the board in its own IR image and checked against the colour pose through
  `depth_to_color`.
- **Camera to base, three ways, used to check each other:**

  | Method | How | Arm motion | Notes |
  |---|---|---|---|
  | **A. The arm as the target (markerless)** | the arm's URDF surface, posed by FK at each frame's joint state, is registered to that camera's depth pixels over many frames, solving the camera's pose and a time offset. Still stretches only (joint speed under a threshold, as `charuco_calibrate.py` uses still board views) | none: it runs on any recorded take, starting with take 5 | the method this ADR wants live: placement-agnostic, no board, re-run at every session start or continuously. Its accuracy is bounded by the JetRover's FK accuracy (servo zero offsets, backlash, a replaced shoulder servo with a fitted offset), which nobody has measured against a camera |
  | **B. A board on the gripper** | robot-world/hand-eye (AX = ZB, OpenCV's `calibrateRobotWorldHandEye`, documented in [opencv-hecal]) | yes: needs the user's go and a clear workspace (root CLAUDE.md, "Testing the real robot") | |
  | **C. A board at a measured spot on the chassis** | one still shot per camera | none | bounded by how well the spot is known |

  P0 runs A. B or C, whichever the user prefers, follows (open question 4). They must agree within 5 mm and 1° before any
  base-frame number is cited.
- **Learned pose estimation** (decision 8) is a fourth source of camera-to-camera poses, compared against ChArUco, not
  trusted over it. It still needs A to reach the base frame.
- **The chassis is assumed not to move during a session.** A rover that drives invalidates every pose (open question 5).

### 6. Code lives outside Core, in a new `robot/recon/`; Core gets only wire and bookkeeping, and only in P3

- **`robot/recon/`** is a Python package with its own venv, like `robot/lerobot/` (ADR 0036). It runs on the PC and the
  GPU machine.
  - **Inputs:** sessions as `trainer/contract/SESSION_FORMAT.md` defines them, and `femto-record` folders.
  - **Imports:** nothing from `trainer/`.
  - **Contents:** readers, calibration (decision 5), the TSDF baseline (Open3D, CPU, deterministic: [open3d]; nvblox or
    a GPU path only once it matches the CPU path on the P1 benchmark), wrappers for the learned methods, the metrics
    (decision 9) and the live service (P3).
  - **Root `CLAUDE.md`'s directory table** gains its row in the PR that creates it, and the "Direction" paragraph gets a
    pointer to this ADR.
- **Fine-tuning a learned model** (P2, if it comes to that) is `trainer/`'s, which imports nothing from the repo and
  exports what `robot/recon/` loads.
- **Nothing in P0–P2 touches Core, Bridge or the headset.**
- **P3 adds a Core `Reconstruction/` folder,** the same shape as ADR 0014 §6's `Camera/`:
  - **a block codec:** encodes and decodes one mesh-block update, allocation-free into caller-owned spans;
  - **a fixed-capacity block store:** preallocated slots, newest revision of a block wins, counting superseded and
    incomplete updates;
  - **a latency recorder:** emits decision 9's live metrics, fed by host stamps, with the pose path's `ClockSync`;
  - all of it pure, deterministic, `netstandard2.1`/C# 9, IL2CPP-safe, with no I/O, no clock and no allocation per
    frame, and tested headlessly against `EmulatedTransport`'s impairments.
- **No `Contracts/` interface and no registry entry, for ADR 0014's reason.** Core never reconstructs. There is one wire
  shape and one block rule, and the competing reconstruction methods are compared in `robot/recon/` on recorded data with
  results manifests (decision 10).
  - A `Contracts/` interface comes, through its own ADR, when Core first has alternatives that consume the
    reconstruction. Two examples: a display policy that chooses between reconstruction and video, or a predictor that
    reads occupancy (the "arm stops at the wall" of root `CLAUDE.md`'s Direction).
  - Invariant 9 governs Core algorithms. It is not waived; nothing here is one.
- **Bridge:** a `ReconMeshBridge` (socket, Core decode, mesh upload, draw). It **needs human review and an IL2CPP Galaxy
  build**, and `just bridge-check` catches nothing about rendering.
- **The twin side:** the renderer gains a live depth feed in P3 (the `femto-warp` depth on the same wire as the real
  sender), so the live pipeline runs against the twin before the real robot.

### 7. Inputs on the twin are the real sensors' kind; truth is only for scoring

- **On the twin, a method's input is what the real robot would give it:**
  - colour;
  - `depth_femto` (ADR 0039, geometry `warp` or `sensor`) for Femto-like cameras;
  - joint states for the arm mask;
  - calibration with the real procedure's measured error injected, never the exact `CM`/`VW` poses unless the run is
    labelled an oracle.
- **Exact depth, masks, `WO`/`WZ` and exact poses are truth.** They are used only to score, as ADR 0032 decision 5
  requires.
- **Oracle runs** (exact depth, exact poses) are reported beside the real-input runs as the noise floor, labelled so.

### 8. What is compared

| Id | Method | Poses | Role |
|---|---|---|---|
| B0 | one camera's depth, back-projected, latest frame only | calibrated | the floor |
| B1 | all depth cameras' latest frames as one point cloud, no temporal fusion | calibrated | what streaming raw depth would show |
| **B2** | **TSDF fusion of all depth cameras over time, arm masked (decisions 1–2)** | calibrated (decision 5) | **the baseline a learned method must beat** |
| B2-oracle | B2 on exact depth and exact poses | oracle | the noise floor, twin only |
| L1 | VGGT: feed-forward cameras, depth and pointmaps from one to hundreds of views ([vggt]) | estimated | pose-free reconstruction; camera-to-camera poses |
| L2 | MASt3R / DUSt3R: pairwise pointmaps with global alignment, no calibration needed ([dust3r], [mast3r]) | estimated | the same, the older family |
| L3 | MapAnything: metric geometry and cameras from images, optionally with intrinsics, poses or depth as inputs ([mapanything]) | estimated or given | uses our calibration and depth when they exist and falls back when they do not; the closest fit to "any placement" |
| L4 | CUT3R: a recurrent state updated per frame, online metric pointmaps, static and dynamic content ([cut3r]) | estimated | streaming; the moving arm and objects |
| L5 | feed-forward splats: NoPoSplat (unposed, [noposplat]), MVSplat (posed, [mvsplat]) | estimated or given | appearance from sparse views; novel-view metrics |
| L6 | per-scene 3DGS initialised from B2's surface ([3dgs]) | calibrated | offline upper bound on appearance; never live |

- **What the papers report, and what is inferred.** The papers report the capabilities in the table on their own
  benchmarks: indoor and outdoor scenes, mostly static, colour only. None reports results on a robot tabletop with ToF
  depth and two to four fixed cameras a metre away. The following are my inferences, which P2 tests:
  - L3 should gain from our depth and intrinsics;
  - L1–L4 should beat B2 on camera pose after re-placement but not on surface accuracy, where ToF depth already gives
    millimetres;
  - their value is likeliest in the DaBai's colour-only view, in completing what no depth camera sees, and in
    self-calibration.
- **Completion is dangerous.** Geometry no camera saw is a guess. An operator who trusts it can drive into it. So
  precision is scored separately from recall, a learned method's unobserved geometry is tagged as such, and it is never
  drawn like measured geometry (P3 decides how).
- **Licences.** Some of these checkpoints may be non-commercial. Each one's licence is checked before it is used, and
  recorded in the results manifest.
- **Depth refinement before fusion** (models that clean one camera's depth for B2) is a separate family, surveyed and
  first tried in "Depth refinement models" below.

### 9. Metrics (proposed `docs/metrics.md` §11; added there by the PR that first emits them, as ADR 0014 §9 did)

**Common terms.**
- **The evaluation region** is the workspace box of decision 1 minus the robot's own body. The body is the URDF surfaces
  at the frame's FK, grown by 10 mm.
- **The truth surface** is sampled at 1 point per mm², uniformly by area:
  - the table top and fixtures from the scene file;
  - every object's mesh or primitive at its `WO` pose and `WZ` size at the frame.
- **Visible truth** is the truth samples that at least one input camera sees: not occluded in its exact depth, within its
  frustum and depth range. Completeness metrics use it unless named `_all`.
- **A method's samples** are its surface samples in the region, thinned to at most 1 per mm².
- **τ** is 5 mm and 10 mm, both reported.

**Geometry** (twin; per evaluated frame, reported as p50/p90 over frames and takes):

| Metric | Unit | Definition |
|---|---|---|
| `recon_accuracy_mm` | mm | for each method sample, the distance to the nearest truth sample; the frame's mean |
| `recon_completeness_mm` | mm | for each visible-truth sample, the distance to the nearest method sample; the frame's mean. `recon_completeness_all_mm` uses all truth |
| `recon_chamfer_mm` | mm | (`recon_accuracy_mm` + `recon_completeness_mm`) / 2 |
| `recon_precision_pct`, `recon_recall_pct`, `recon_fscore_pct` | % | at τ: the share of method samples within τ of truth; the share of visible-truth samples within τ of the method; their harmonic mean. This follows the convention of Tanks and Temples ([tnt]; I read only the abstract page of the paper, and the definitions here are ours) |
| `recon_arm_leak_pct` | % | the share of method samples within 10 mm of the robot's true surface at the frame (URDF at exact FK): the body leaking into the static map. Target 0 |

**Depth and views** (twin and real):

| Metric | Unit | Definition |
|---|---|---|
| `recon_depth_error_mm` | mm | the method's surface rendered as depth into a camera (an input camera, or a held-out one), against that camera's exact depth (twin) or measured depth (real), over pixels valid in both, inside the region and off the body; per-pixel absolute difference, the frame's median and p90 |
| `recon_depth_coverage_pct` | % | the share of the reference's valid region pixels where the method gives depth |
| `recon_novel_psnr_db` | dB | the method's colour render into a held-out camera against its exact colour, over region pixels off the body |
| `recon_cross_depth_error_mm` | mm | real data: reconstruct without camera k, render into camera k, and compare with k's own measured depth as in `recon_depth_error_mm`; reported per k (leave-one-camera-out) |
| `recon_board_plane_rms_mm` | mm | real data: the RMS distance of the method's surface samples on the ChArUco board (inside its detected outline) to the board plane posed from the colour detection |

**Cameras:**

| Metric | Unit | Definition |
|---|---|---|
| `recon_cam_rot_error_deg`, `recon_cam_trans_error_mm` | deg, mm | each camera's base-frame pose from the method's own anchoring (decision 5, no oracle alignment) against the truth (`CM`/`VW`/`VP` on the twin; on real data, the agreed calibration of decision 5). `_sim3` variants after an oracle similarity alignment are diagnostics only and never headline figures |
| `arm_depth_residual_mm` | mm | real and twin: the arm's URDF surface at FK, rendered into a calibrated depth camera, against its measured depth over unoccluded arm pixels, on frames not used to calibrate; the median |

**Placement and change** (twin):

| Metric | Unit | Definition |
|---|---|---|
| `recon_placement_spread_pct` | % | for one scene state reconstructed from K camera sets (K ≥ 5, drawn by one views spec), max − min of `recon_fscore_pct` at 5 mm |
| `recon_cross_chamfer_mm` | mm | the Chamfer distance between two reconstructions of one scene state from disjoint camera sets, over samples both cover |
| `recon_staleness_ms` | ms | after an object moves by more than 3 cm or 30° (`WO`, ADR 0038's knock rule), the time from the move's end until the object's new pose reaches `recon_recall_pct` ≥ 80% at 10 mm and its vacated volume holds under 5% of its former samples. Missing when it never does within the take, counted separately |

**Live** (P3; per displayed block update, stamped like §9's camera stamps):

| Metric | Unit | Definition |
|---|---|---|
| `recon_capture_to_render_ms` | ms | `t_render` of the first headset frame drawing a block update, minus the capture stamp of the newest depth frame integrated into it (robot domain, converted by `ClockSync`). Exists only while synced (as §9) |
| stage breakdown | ms | capture→send (Jetson), uplink transit, integrate, mesh, downlink transit, upload, upload→render. The stages sum to `recon_capture_to_render_ms` by construction, as §9's do |
| `recon_downlink_bytes_per_s`, `depth_uplink_bytes_per_s` | B/s | per second of session |
| `recon_render_ms` | ms | the headset GPU time attributable to drawing the reconstruction, from the host's frame timing |

**Rules:**
- Real-input and oracle runs are never pooled.
- **Each result names:**
  - the views spec and its split;
  - the depth model (or `exact`);
  - the calibration source;
  - the voxel size;
  - the method's weights' sha256.
- **Every comparison reports B2.** This is reporting rule 1 of §8 applied here: the baseline appears even when it loses.
- **Precision and recall are reported together,** as prediction error and correction cost are (§8 rule 2).
- **The spread is stated.** Seeds are takes and placements. A difference inside the spread over takes is not a result
  (§8 rule 3).

### 10. Results are written as every result is

- **`robot/recon/eval`** writes:
  - `results/<experiment-id>/<UTC>/manifest.json` (`results/CLAUDE.md`'s fields, plus the inputs' session ids and hashes,
    the calibration file's sha256, the depth model's sha256, the views spec's sha256 and the weights' sha256);
  - `<method>/<dataset-split>/metrics.csv` in the `name,value,ticks` form, where ticks is the frame's robot-domain stamp.
- **One YAML per experiment** under `experiments/`.
- **`analysis/` reads them.**
- **Repeatability:**
  - the CPU TSDF path runs twice and must give identical metrics, which is `verify`'s idea applied here;
  - GPU and learned paths are not bit-reproducible (ADR 0032 decision 7). Two runs must agree within a stated tolerance,
    and both are kept.
- **Frames stay training data, never results.** Results are the metrics computed from them.

## Datasets

| Set | What it gives | What it lacks |
|---|---|---|
| **Twin recon takes** (new, P1): full-resolution views of the `mixed` script, with `femto-warp` on the Femto-like cameras | exact depth and colour from many placements, exact poses, `WO`/`WZ` truth, knocks for staleness | the HDRI room has no geometry (scored inside the region only); 640×360 except the `recon-720` slot; the depth model is unvalidated against our devices |
| **New spec pair**, `recon-train.json` and `recon-test.json` | a held-out region for reconstruction, as ADR 0038 V's safety pair has (static only, since a region refuses moving views) | needs an Isaac-side spec only, no renderer change. The real layout is added as a fixed spec once decision 5 has base poses (`docs/later.md`) |
| **Safety datasets** with `--views --depth-masks 160x90` | many layouts and placements, depth and masks per camera, `scenes.jsonl` poses | 160×90 is about 8 mm a pixel at 1 m with 69°: coarse truth, useful for learned-model training and coarse checks only |
| **Real recordings, 2026-12-01** | calibration (board truth), a still scene (cross-camera checks), an arm take with joint states (calibration A, arm masking, `arm_depth_residual_mm`) | no geometry truth; 5 fps; unsynchronised cameras; one layout |
| **To record (real)** | a one-camera-at-a-time still scene (ToF interference check); a still scene with measured objects (box sizes, a cylinder); a scene before and after moving one object (staleness); a re-placed camera (decision 5 A without a new board session) | the cameras only move when the user places them; nothing here moves the arm except B, with the user's go |

**The world-models collaborator's safety head** reads the safety datasets (ADR 0038). If they want reconstruction outputs
(an occupancy or distance field per frame) as a sidecar, that is a later amendment, asked of them first (open question
9). Nothing here changes those datasets.

## Depth refinement models: survey and first trial (2026-12-01)

Decision 8 compares reconstruction methods. A second family sits before fusion: models that take one camera's frame
and return better depth, which B2 then fuses unchanged. This section surveys the open-source ones against P0's failure
areas and reports a first zero-shot trial on scene1-still. Throwaway scripts: the PC's `~/work/depth-models/scripts/`
(copy on the GPU machine in `~/scratch/agent-depth-models/`); outputs and the README with every number:
`Downloads/depth-models/`. Nothing is in `results/`, so nothing here is citable.

### What a refinement model could fix

P0's failure areas, and what kind of model addresses each:

| Failure | Kind of model |
|---|---|
| multipath at the concave box/table corner (10–30 mm) | ToF multipath correction; RGB-guided refinement |
| the glossy black bench at grazing angles (bias, holes) | RGB-guided completion |
| the metal arm (flying pixels, specular returns, 8–9 mm) | RGB-guided refinement; in any case the URDF mask (decision 2) |
| flying pixels at depth edges | edge-aware refinement |
| holes inside the illumination hexagon | depth completion |
| the colour camera's field of view beyond the depth camera's | monocular depth or completion: completion by definition (decision 8, "completion is dangerous") |
| temporal flicker on moving content (the arm take) | video-consistent depth |

### Candidates

Licences are those on each model card or README on 2026-12-01; "NC" means non-commercial only (open question 8).

| Model | Input → output | Addresses | Code / weights licence | Tried |
|---|---|---|---|---|
| **Prompt Depth Anything** (PromptDA, CVPR 2025) [promptda] | RGB + a low-resolution metric depth prompt (iPhone LiDAR in training) → metric depth at the image's resolution | holes, edges, the colour view; a ViT-S variant fine-tuned for transparent objects | Apache-2.0 / Apache-2.0 (ViT-L 340M, ViT-S 25M, ViT-S transparent) | yes: L, S, L at full colour resolution |
| **Camera Depth Models** (CDM, ICLR 2026) [cdm] | RGB + raw depth → denoised metric depth, one model per sensor, trained on simulated sensor noise; an **Azure Kinect** model, the Femto Bolt's depth module | sensor noise, holes, edges | Apache-2.0 / **CC BY-NC 4.0** (ViT-L, dual branch) | yes: the Kinect model |
| Prior Depth Anything (ICLR 2026) [priorda] | RGB + any prior (sparse, low-resolution, with holes) → dense metric depth; also refines another model's depth | holes, completion | Apache-2.0 / Apache-2.0 on its card; its coarse stage uses Depth Anything V2, whose Large weights are NC | no |
| OMNI-DC (ICCV 2025) [omnidc] | RGB + sparse depth → dense | holes | BSD-3 / BSD on its card; needs PyTorch 1.10 and CUDA 11.3 | no |
| Marigold-DC (ICCV 2025) [marigolddc] | diffusion guided by sparse depth | holes | Apache-2.0 / Marigold's weights OpenRAIL++-M | no: many denoising steps per frame |
| **MoGe-2** (NeurIPS 2025) [moge] | one RGB image (optional field of view) → metric point map | the colour view; holes after scaling to the sensor | MIT / MIT | yes: ViT-L |
| Depth Anything V2, metric [dav2] | one RGB image → metric depth (indoor: Hypersim) | the same | Apache-2.0 / Small Apache-2.0, relative Base/Large NC; Hypersim-Large Apache-2.0 on its card | no |
| Depth Anything 3 [da3] | one or many views → depth, rays, poses; `DA3METRIC-LARGE` is metric | the same, plus multi-view (it overlaps L1/L3) | Apache-2.0 / Small, Base, Metric-Large, Mono-Large Apache-2.0; Large and Giant NC in the README (the Large-1.1 card says Apache-2.0: they conflict, so treat it as NC) | no |
| Metric3D v2 [metric3d] | one RGB image → metric depth and normals | the colour view | BSD-2 code with a request that commercial users contact the authors / no licence on the card | no |
| UniDepth v2 [unidepth] | one RGB image → metric depth and camera | the colour view | CC BY-NC 4.0 | no |
| Depth Pro [depthpro] | one RGB image → metric depth | the colour view | Apple sample-code licence / Apple ML research licence (research only) | no |
| Video Depth Anything [vda] | video → temporally consistent depth, metric variants, a streaming mode | flicker on the moving arm | Apache-2.0 / Small Apache-2.0, Base and Large NC | no: the still scene cannot show its benefit |
| FoundationStereo [fstereo] | a rectified stereo pair → disparity | — | NVIDIA licences; a commercial TAO build exists | no: our colour cameras are 49.5 cm apart and turned about 62°, not a stereo pair, and the Femto's IR is one ToF sensor |
| DeepToF and other ToF multipath networks [deeptof] | ToF depth (or raw correlations) → multipath-corrected depth | corner multipath | research code, mostly unreleased | no: the Femto's depth engine is closed (ADR 0039), and most need the raw phase images it does not expose |

### The trial

- **Set-up.** scene1-still, 24 frames per camera spread over the 95 s. Every method is evaluated in each camera's colour
  camera, undistorted to a 640×360 pinhole; the Femto depth is reprojected there through the factory depth-to-colour
  extrinsic. The left–right pose is the spike's ICP-refined one. A method's static output is the per-pixel median of its
  24 outputs. There is no ground truth, so the scores are cross-camera agreement, planarity, stability and behaviour in
  the failure regions (the regions: a hand polygon around the robot, and the table, box, corner band and > 65° incidence
  from the raw median's geometry).
- **Methods.** Raw depth; CDM (Kinect); PromptDA L and S (prompt 320×180, holes filled with the nearest value), and L at
  full colour resolution; MoGe-2 as metric and with one scale per frame fitted to the Femto depth; and hybrids
  (`+fill`): the Femto depth where valid, the model's depth plus the local mean offset to the Femto depth elsewhere.
- **Where.** The RTX 5090, after the twin had stopped; the same pipeline on the RTX 4060 laptop agreed to 0.3 mm.

**Results** (left → right / right → left where two figures are given):

| Method | Cross-camera on measured pixels: sigma, p90, within 10 mm | Bias vs raw on the table | Temporal std, 0.8–1.2 m | Flying pixels ‰ | 5090 / 4060 per frame |
|---|---|---|---|---|---|
| raw | 5.1 / 5.8 mm; 23 / 27 mm; 77 / 73% | 0 | 1.9 / 1.6 mm | 23 / 17 | — |
| CDM (Kinect) | 18 / 25 mm; 34 / 39 mm; 29 / 32% | +6.0 / −0.7 mm; −40 mm at grazing (left) | 5.2 / 3.7 mm | 270 / 247 | 149 ms (118 ms fp16) / 1.2 s |
| PromptDA-L | 14 / 16 mm; 37 / 38 mm; 53 / 49% | +13.9 / +7.0 mm | 7.6 / 2.2 mm | 224 / 212 | 50 ms / 321 ms |
| PromptDA-S | 14 / 20 mm; 38 / 37 mm; 27 / 32% | +11.4 / +8.3 mm | 4.2 / 2.5 mm | 266 / 227 | 15 ms / 57 ms |
| PromptDA-L, full resolution | 16 / 17 mm; 37 / 39 mm; 45 / 46% | +13.5 / +3.7 mm | 6.3 / 4.4 mm | 302 / 234 | 158 ms / 1.3 s |
| MoGe-2, metric | — (scale 21% / 56% off: +178 / +480 mm on the table) | | | | 43 ms / 333 ms |
| MoGe-2, scaled per frame | 17 / 9 mm; 40 / 29 mm; 26 / 38% | 0 / −1.1 mm | 4.5 / 2.5 mm | 201 / 99 | |
| PromptDA-L + fill | 5.7 / 6.3 mm; 27 / 29 mm; 73 / 70% | 0 (raw kept) | 4.2 / 2.1 mm | 224 / 217 | |

- **On measured surfaces every model is worse than the sensor.** Cross-camera sigma rises from 5–6 mm to 9–25 mm. The
  models add a bias (PromptDA +4 to +14 mm on the table) or large errors at grazing angles (CDM), flicker two to four
  times more, and turn the edges the depth engine invalidates into ramps of flying points (100–300 ‰ against 17–23 ‰).
- **The failure regions are not fixed.** The corner band's p90 is 11–38 mm against raw's 18–34 mm; the one low value
  (the scaled MoGe-2, right camera) carries a +8 mm bias. On the metal arm the cross-camera sigma is 16–24 mm against
  raw's 9–12 mm.
- **Planarity.** Only CDM (1.8 against 2.7 mm on the right camera's table) and the scaled MoGe-2 (1.7) give flatter
  tables, and both are biased elsewhere.
- **Filling holes.** As hybrids, the models fill the lit region's holes at 40–49% (left) and 60–66% (right) within 10 mm
  of the other camera's measurement, where it sees them. That check rests on only 200–800 pixels per direction, gated at
  50 mm. Measured pixels reach 72–77%. Beyond the depth camera's field of view, completion agrees 17–53% within 10 mm.
- **Through the TSDF** (B2 on each camera's static output, leave one camera out, rendered into the other and compared
  with its raw median):

  | Method | Within 10 mm, left → right | Within 10 mm, right → left | Fused table rms |
  |---|---|---|---|
  | raw | 57% | 60% | 8.1 mm |
  | hybrids | 56–57% | 60–64% | 8.2 mm |
  | CDM | 43% | 67% | 6.4 mm |
  | PromptDA-L | 33% | 44% | 9.7 mm |

  Every method shows the same −5 mm median, which is the single-frame TSDF's own bias in another view. The renders
  (`renders_before_after.jpg`) show no visible gain.
- **Speed.** On the 5090 every tried model fits a 5 Hz geometry update (15–158 ms a frame). On the 4060 laptop only
  PromptDA-S (57 ms) and PromptDA-L (321 ms) come near it, and CDM takes 1.2 s.

### Recommendation

- **P1 (twin benchmark).** Carry no refinement model into B2. Keep a hybrid hole-filler (PromptDA, Apache-2.0) as an
  ablation `B2+fill`, its filled pixels tagged as unobserved and scored separately (precision and recall, decision 9),
  never mixed with measured depth.
- **P2 (learned).** Carry two:
  - **PromptDA-L** (Apache-2.0, 50 ms on the 5090): for the DaBai's colour-only view and the Femto colour cameras'
    margins beyond the depth view, where it is the only source;
  - **CDM-Kinect** (NC; needs open question 8's answer): the only sensor-matched model, and the only one that flattened
    the fused table.

  Both are re-run on hardware-synchronised recordings and on the twin with `femto-warp` depth, where truth exists.
- **Not carried forward:**
  - monocular metric models (MoGe-2 and kin) as depth sources: scale is off by tens of percent;
  - stereo models: no stereo pair;
  - ToF multipath networks: no raw phase.
- **Video Depth Anything** waits for the arm take with sync.
- **Multipath** at concave corners stays a masking problem: down-weight by incidence angle and by distance to depth
  edges in the TSDF, as the spike recommended. No model removes it.
- **Fusing refined depth.** The TSDF takes any per-frame depth. A learned refinement goes in as a separate weighted
  input with a per-pixel confidence, so a later learned method can be switched off without touching B2.

## Frontier 3D models: three directions tried (2026-12-02)

The user asked for frontier models that "better render the scene and fill in gaps that the camera can't see". Three
directions were researched and run on the 2026-12-01 real recordings, in parallel: multi-view geometry (A), object-level
amodal completion (B), and novel-view rendering (C). Detailed notes, numbers and licences are in docs/research-log/
`2026-12-02-recon-frontier-multiview-geometry.md`, `-object-completion.md` and `-novel-view-rendering.md`; renders and
videos in the user's `Downloads/recon-frontier/`. These are spike numbers: nothing is in `results/`, so none is citable.

The common test is to build from one Femto and score in the other, about 60° and 0.5 m away. About half of that view was
never measured by the source camera, so the measured part and the unmeasured part are reported apart.

**A, multi-view geometry.** Tried: Pi3X, Depth Anything 3, MapAnything (both weight sets), VGGT.
- No model beats measured Femto depth.
- They reproduce given depth poorly: 19-88% within 10 mm against 93-96% for the raw depth.
- Image-only metric scale is off by 35-104%.
- As completion, with the right camera's depth withheld:

  | Method | Within 10 mm | Coverage |
  |---|---|---|
  | Raw left depth rendered into the right camera | 57% | 53% |
  | Pi3X, scale from the Femto | 66% | 99% |
  | DA3, calibration poses | 69% | 95% |

  From the left camera they lose to raw: 40-44% against 64%.
- Without a free-space filter, 10-25% of the new voxels lie in space a Femto saw through.
- Every model that worked has non-commercial weights.

**B, object completion.** Segmentation is Grounding DINO + SAM 2.1. SAM 3 cut the ChArUco sheet out of the box.
- On boxes, cans and dowels, a support-aware primitive (a cuboid or upright cylinder on the table) matches every
  generator: 85-87% of the unseen back within 10 mm.
- On irregular objects, Hunyuan3D-Omni with our partial cloud as point control is the best generator: twin back 86%,
  free-space violation 4%, size error 9 mm.
- SAM 3D Objects is usable only with our metric pointmap: 63-69% with it, 0-21% with its own (MoGe) depth.
- Image-only generators (TripoSG) cannot be placed reliably.
- Generation takes 5-60 s per object.

**C, novel-view rendering.**
- A depth-initialised, depth-supervised gsplat splat beats the TSDF mesh where a camera saw: PSNR 17.5 against 14.3
  dB, and LPIPS 0.25-0.27 against 0.30. Its depth there is 2-5x worse: 6-13 mm against 1.7-2.7 mm.
- Difix repair improves perceived quality (LPIPS down to 0.19) but fills no holes.
- Generative view synthesis invents content: Stable Virtual Camera got the scale wrong and duplicated a box; ViewCrafter
  redrew the arm in poses it never had.
- Beyond about 45-60° from either camera, every method is holes or streaks.
- Unity and Android XR have no native splat rendering, and no Galaxy XR figures exist (the best open renderer, SplatXR,
  reports ~100k splats at 72 fps on Quest 3).

### What this decides

The result is the same in all three directions: **measured Femto depth stays the geometry; frontier models are separate,
tagged layers for what the cameras did not measure.** Concretely:

1. **B2 (calibrated TSDF fusion of raw Femto depth) stays the reconstruction.** No model's output replaces measured
   depth, enters the TSDF as measurement, or is used by collision checks or the refusal check.
2. **Unmeasured-region fill (A): ablation `B2+FF`.**
   - Pi3X or DA3 predicts depth for regions no Femto measured.
   - Scale comes from the Femto depth, poses from the calibration.
   - A free-space filter runs against every camera before anything is kept.
   - The output is tagged unobserved and scored separately on the twin.
3. **Object completion (B): ablation `B2+objects`.**
   - Offline, once per object or when it moves.
   - Default: the primitive fit. A depth-conditioned generator (Hunyuan3D-Omni point control; SAM 3D with our pointmap
     as the alternative) only when the primitive fits the visible points poorly.
   - Placed in a frame we choose and refined against the source camera.
   - Rejected if it violates any camera's free space.
4. **Appearance (C).**
   - Keep decision 1's mesh plus camera video on the headset.
   - Next step: bake the splat's colour into the mesh (most of the 3 dB is colour).
   - Splats go on the headset only after a measured Galaxy XR frame time on a pruned 100-200k-splat scene.
   - Difix (or Fixer, which has a commercial licence) is an offline repair for display, never for geometry.
5. **Generative fills are labelled as hallucination** in geometry and appearance alike (decision 8's violet tag),
   and are never shown as if measured.
6. **Free viewpoints need more cameras, not models.** Two cameras support about ±45-60° around their views; widening
   that is a camera-placement question for P1 (the twin's held-out view spec can measure it).

### Changes to the phases

- **P1:** add `B2+FF` and `B2+objects` as tagged ablations, scored only on unmeasured regions with the twin's exact
  geometry (Chamfer/F-score of completed objects against the scene's meshes, depth error in unseen regions), next to B2.
- **P2:** the candidate list becomes Pi3X / DA3 (fill), Hunyuan3D-Omni and SAM 3D (objects), and gsplat with depth
  supervision plus Difix/Fixer (appearance).
  - Also worth a look: fine-tuning Pi3X on twin data so it keeps given depth and learns metric scale.
  - On the watch list: VGGT-Omega (gated, access refused), WorldMirror 2.0, GEN3C/Lyra, TRELLIS.2.
- **Re-run everything on hardware-synced recordings** before trusting any number for the moving scene.

### Licences (open question 8 decides what can ship)

| Licence | Models |
|---|---|
| Apache-2.0, MIT or BSD | gsplat, Grounding DINO, SAM 2.1, TripoSG, ViewCrafter (sparse), DepthSplat, AnySplat, DA3-Base/Small |
| NVIDIA Open Model License (commercial allowed) | Fixer, GEN3C, Lyra |
| Non-commercial | Pi3X weights, DA3-nested/giant, MapAnything (NC set), VGGT, Difix, Stable Virtual Camera |
| Custom SAM licence | SAM 3, SAM 3D Objects |
| Tencent community licence (excludes the EU, UK and South Korea) | Hunyuan3D-Omni |

## Phases, each with a gate

**P0: a baseline on today's real recordings (offline, PC or 5090; no arm motion, no Core).**
- **Steps:**
  - read `femto-record` folders;
  - fit each camera's stamp offset;
  - measure RVL and PNG sizes and encode times on our frames;
  - re-solve camera-to-camera with depth and IR;
  - calibrate camera-to-base with method A on take 5;
  - fuse the still scene with B2, and the arm take with the arm masked;
  - record a short one-camera-at-a-time still scene and compare noise and invalid share with both running (interference).
  - Also feeds ADR 0039's own validation: its `depth_stats.py` runs on these frames.
- **Gate:**
  - `recon_board_plane_rms_mm` ≤ 3 mm per camera;
  - `recon_cross_depth_error_mm` median ≤ 5 mm on the still scene's table;
  - `arm_depth_residual_mm` median ≤ 10 mm on held-out frames;
  - interference either absent or fixed with a sync cable and a 160 µs offset;
  - written to `results/` with a manifest;
  - the user has looked at a rendered fly-through of the fused scene.

  Failing a threshold does not end the phase. It ends it with a written diagnosis (calibration, depth bias, FK) and a
  decision on what to fix.

#### P0 as built: first results (2026-12-01)

A throwaway spike ran most of P0's steps on the three recordings of 2026-12-01. It is not repo code: scripts in the
PC's `~/work/recon-spike/` (copy on the GPU machine in `~/scratch/agent-recon-spike/code/`), outputs and its report in
`Downloads/recon-spike/` (`README.txt`) and `~/scratch/agent-recon-spike/out/`. Nothing was written to `results/`, so
none of these numbers is citable yet. Every figure below is in the left Femto Bolt's depth frame unless named otherwise.

**Calibration, camera to camera** (the 120 s board recording, factory intrinsics):
- **Intrinsics.** The factory values in `calibration.json` were used as they are: depth and IR with the 8-term rational
  model (k1–k6, p1, p2). Undistorting a ray and projecting it back returns the same pixel (0.000 px).
- **The board in IR.** Detections needed 2–3× upscaling, because at 640×576 a marker bit is about 2 px. Usable
  detections: IR 250 (left) and 158 (right) of 601 frames; colour 238 and 256. Median PnP rms with the factory
  intrinsics: IR 0.47 / 0.29 px, colour 0.59 / 0.43 px.
- **The left–right joint solve** (board poses and the extrinsic together, Huber loss; 60 still pairs within 110 ms,
  |dt| median 42 ms):

  | Sensor | rms left / right | Pairwise spread | Split-half | Baseline |
  |---|---|---|---|---|
  | IR (the depth sensors) | 0.46 / 0.33 px | 0.50° / 6.4 mm | 0.25° / 2.9 mm | 494.6 mm |
  | colour | 0.60 / 0.46 px | 0.22° / 2.7 mm | 0.20° / 2.8 mm | 497.1 mm |

  The IR extrinsic and the colour extrinsic, mapped through each camera's factory depth-to-colour transform, agree to
  0.06° and 2.6 mm. So colour is an adequate stand-in for IR, and the factory depth-to-colour transforms are good to a
  few millimetres. The budget of one board calibration is about 0.25° and 3 mm (split-half).
- **The cameras had been re-placed since 2026-11-24.** The pose differs from that colour calibration by 9.5° and about
  13 cm. The right camera now sits 49.5 cm from the left, not 46.7 cm.
- **Depth against the board** (the plane posed by IR PnP against the depth pixels inside the board, 0.64–0.97 m):

  | Camera | Views | Depth minus board, median (p10, p90) | Depth plane-fit rms | Normal |
  |---|---|---|---|---|
  | left | 98 | +1.9 mm (+0.5, +3.3) | 1.5 mm | 0.8° |
  | right | 82 | +0.3 mm (−2.2, +1.8) | 1.5 mm | 0.7° |

  This is raw depth, not B2's surface, so it is the input to `recon_board_plane_rms_mm`, not the metric itself.
- **The DaBai (`front`) is provisional.** From 38 still views its intrinsics came out at rms 0.32 px but fx 368.9
  (2026-11-24: 335) and cx 305.0 (329). Either its capture mode changed, or 38 views with the board in part of the
  image do not pin them. Its pose solve (joint rms 0.58 / 0.37 px, spread 0.51° / 6.1 mm) is only as good as those
  intrinsics.

**The cameras moved relative to each other during the evening.** ICP of each recording's static background, starting
from the board session's extrinsic:

| Recording | Time | ICP correction (scene-centre shift) | Static residual median \|r\|, board extrinsic | Note |
|---|---|---|---|---|
| scene1-still | 23:33 | 3.8 mm (0.26°) | 5.3 mm | same Jetson boot as the board session |
| arm-waypoints | 23:46 | 20.8 mm (1.33°) | 13.1 mm | after a Jetson reboot |
| arm-take | 23:58 | 38.7 mm (1.62°) | 23.0 mm | after another reboot |

With the ICP-refined extrinsic the arm take's static residual drops to 3–4 mm. Something (a mount, a cable tug,
handling around the reboots) shifts a camera by centimetres within 25 minutes. Two consequences for the plan:
- **Every session checks its extrinsics against its own static background** before any of its frames are fused: the
  ICP correction from the stored calibration and the static residual after it. Past a threshold the session is refused
  or re-calibrated, never fused silently. The proposed thresholds are the spike's: an ICP correction over 10 mm at the
  scene centre, or a static residual median |r| over 8 mm. A correction under the threshold is applied and recorded.
  This check becomes a step of P0 and of every later phase that reads real recordings, and its numbers go into each
  result's manifest beside the calibration file's sha256 (decision 10).
- **The mounts are fixed mechanically** before the calibration recording that P0's gate is measured on. Decision 5's
  "moving a camera invalidates its pose" now includes moves nobody intended.

**The static scene** (scene1-still, 95 s, 476 / 475 depth frames):
- **Method.** Each camera's per-pixel temporal median (a pixel kept if valid in ≥ 60% of frames, range ≤ 3.5 m), coloured
  from its own colour stream through the factory transform with a z-buffer occlusion test. Depth was undistorted to a
  pinhole (nearest-neighbour), then fused with Open3D's tensor `VoxelBlockGrid` TSDF: 5 mm voxels, 2 cm truncation.
  - Open3D 0.20.0's legacy `ScalableTSDFVolume` returned an empty mesh.
  - `VoxelBlockGrid` needs `weight_threshold` below 1 when each camera contributes one integrated frame.
  - The mesh had 225k vertices; it was not cropped to decision 1's box, so it says nothing about decision 4's estimate.
- **Temporal noise** (per-pixel standard deviation, trimmed at 30 mm):

  | Range | left | right |
  |---|---|---|
  | 0.3–0.8 m | 1.0 mm | 1.1 mm |
  | 0.8–1.2 m | 2.1 mm | 1.6 mm |
  | 2.0–3.5 m | 2.5 mm | 2.4 mm |

  A median over 476 frames leaves about 0.1 mm of it. Temporal noise is not the limit; bias is.
- **Cross-camera agreement on planes** (each camera's points fitted separately; right minus left along the normal).
  With the board extrinsic: table +0.6 mm and 0.95°, box top +0.8 mm and 0.46°, box side +4.0 mm and 1.31°. With the
  ICP-refined extrinsic: 1.0, 0.9 and 0.5 mm; 0.48°, 0.21° and 0.97°. So after refinement the planes agree to 1 mm.
- **Pixel-wise** (left pixels into the right depth image, |r| < 50 mm counted as co-visible): median −2.2 mm, robust
  sigma 6.3 mm. On the table alone: median +3.3 mm (right into left) and −4.0 mm (left into right), but only 26–36%
  of table pixels within 10 mm. The median meets the gate's 5 mm; the tail is the failure areas below.
- **Where it fails** (the residual maps `residual_*.png`):
  - **multipath** in the concave box/table corner: the right camera sees the table 10–30 mm farther next to the box;
  - **the glossy black bench** at grazing angles;
  - **the board's black and white squares:** a few mm of intensity-dependent ToF bias;
  - **the metal arm:** flying pixels and specular returns.

  ADR 0039's model leaves multipath at concave corners out (its "Not modelled"), so the twin will not show the first of
  these unless that changes.

**Time stamps and sync:**
- **No hardware sync.** Both cameras ran sync mode 2 (standalone) in every recording. The left camera's frame period
  is 199.998 ms and the right's 198.998 ms: the right runs 0.5% fast, so their phase sweeps a whole frame about every
  40 s. The nearest-frame offset between the cameras is spread uniformly over 0–100 ms (median 41 ms, p90 84 ms) at 5 fps.
- **The frame time is the SDK's global timestamp** (the device clock mapped to host time), put on CLOCK_MONOTONIC with
  each index row's realtime–monotonic pair. It sits 399 ms before our callback for depth (about 230 ms to the SDK's
  receipt plus 170 ms of depth engine and frame sync) and 402 ms for colour, in every recording. `host_mono_ns` (the
  callback) is never a frame time.
- **Against the joint clock:** scanning the lag between joint states (`sensedTicks`) and the depth frames' global
  timestamps from −200 to +200 ms, the arm fit below is best at +40 ms with a shallow optimum (+20 to +60 ms). So the
  global timestamp agrees with the robot's clock to tens of milliseconds, and the 399 ms is pipeline latency, not a clock
  offset. The arm take's speeds are too low to sharpen it.
- **The effect on the moving arm could not be separated.** At the take's speeds (median 0.37 rad/s, p90 1.13 rad/s) a
  100 ms offset moves the tip up to about 26 mm. But the two cameras see different faces of thin metal links about 60°
  apart, and the arm's own ToF error (moving pixels' median |r| 8–9 mm even when still) dominates: the correlation of the
  residual with speed × |dt| was 0.0.

**Camera to base from the arm (method A, a feasibility test, not a calibration).** The URDF's visual meshes, posed by FK
at each depth frame's joint state (linear interpolation of `sensedTicks`), were registered to both cameras' depth
(refined extrinsic, flying-pixel filtered, ≤ 1.5 m) over 89 frames of the 53 s take: trimmed multi-frame ICP,
point-to-point, thresholds 8 → 1 cm, seeded from the table normal and the turntable pixel with yaw scanned every 30°
(7 of 12 seeds reached the same basin).
- **Result:** median observed-to-model distance 5.4 mm; 52% of the model's points have an observation within 1 cm (the
  rest is self-occluded or unseen); base z 2.6° from the table normal; the base origin 179 mm above the table.
- **Split-half** (first against second half of the frames): 3.4° and 8.1 mm. That is three times decision 5's 1°.
- **The overlay** (`arm_base_overlay.jpg`) lands on the arm in all six sampled frames; the worst (arm extended, moving
  fast) is a centimetre or two off at the wrist.
- **The chassis is a weak check:** only 21% of the CAD `base_link`'s points lie within 1 cm of an observation, because
  the real chassis carries a screen, mounts and cables the CAD lacks.

So A works on a take nobody planned for it, but it is not yet a calibration. Making it one needs a dedicated recording:
a slow sweep covering the workspace with the arm stopping at waypoints (which removes timing from the fit),
point-to-plane registration on the mesh faces, and a marker or sharp colour edges on the gripper. That sweep moves the
arm, so it needs the user's go and a clear workspace (root `CLAUDE.md`, "Testing the real robot"), and it is redone
whenever the extrinsic check flags a move.

**Not done in the spike:** RVL and PNG sizes and encode times; the one-camera-at-a-time interference recording; the arm
masked by the URDF inside fusion (only the overlay); `arm_depth_residual_mm` on held-out frames; ADR 0039's
`depth_stats.py` on these frames; anything in `results/`.

**What this changes in P0:**
- **Steps added:**
  - the per-session extrinsic check against the static background, with its refuse/re-calibrate thresholds;
  - fixing the mounts, then a new board recording at closer range (more IR detections);
  - a calibration sweep for method A (arm motion, the user's go);
  - frames fused across cameras only when their global timestamps are within a stated tolerance, until the cameras
    are hardware-synchronised. With the sync cable that tolerance is the trigger's; without it, still scenes only.
- **The gate, revised** (the reasons follow each bar):
  - `recon_board_plane_rms_mm` ≤ 3 mm per camera: kept. Raw depth already gives 1.5 mm plane rms and a +1.9 / +0.3 mm
    bias, so the bar tests B2 and the calibration, not the sensor;
  - `recon_cross_depth_error_mm` median ≤ 5 mm on the still scene's table: kept, and **its p90 is reported beside it**,
    with the failure regions masked and unmasked. The median met it with the board extrinsic (3.3 / −4.0 mm) while only
    a third of the table's pixels were within 10 mm, so a median alone would hide the multipath tail;
  - **new: the per-session extrinsic check passes** (ICP correction ≤ 10 mm at the scene centre and static residual
    median |r| ≤ 8 mm) on every recording the gate uses. The evening's drift (3.8 → 20.8 → 38.7 mm) is larger than every
    other error measured, so no other bar means anything without it;
  - `arm_depth_residual_mm` median ≤ 10 mm on held-out frames: kept. The fitting frames gave 5.4 mm, but nothing was
    held out;
  - **new: method A's split-half ≤ 1° and 5 mm on the calibration sweep,** before the A-against-B/C agreement of
    decision 5 is attempted. The unplanned take gave 3.4° and 8.1 mm;
  - **new: the joint-state-to-depth lag** is fitted on the sweep and recorded, and its optimum is no wider than ±20 ms.
    The take gave +40 ms with a ±20 ms-flat optimum, too shallow to bound the arm mask's timing margin (decision 2);
  - interference: unchanged, still to measure. The sync cable is now recommended for a second reason (the 0–100 ms
    offset), whatever interference shows (open question 3);
  - `results/` with a manifest, and the user's look at a fly-through: unchanged. The spike's turntable renders
    (`Downloads/recon-spike/scene1-still/renders/`) are a first look, not the gate's.

**P1: the twin benchmark (5090, offline).**
- **Steps:**
  - the recon spec pair;
  - a batch of recon takes on one twin, with `femto-warp`;
  - truth sampling from the scene file;
  - decision 9's geometry, depth, camera and placement metrics, with unit tests on ray-cast synthetic scenes (a plane, a
    box, a cylinder) whose answers are known;
  - B0, B1, B2 and B2-oracle on train and held-out placements, with the voxel size and weight cap swept.
- **Gate:**
  - the CPU B2 path repeats bit for bit;
  - B2's held-out numbers, with their spread over takes and placements, are in `results/`;
  - the twin–real gap is stated, with B2's `recon_cross_depth_error_mm` and `arm_depth_residual_mm` on twin takes whose
    fixed views copy the real layout, next to P0's real figures;
  - the primary metric and the margin a learned method must beat are written down before P2 runs any learned model
    (pre-registration).

**P2: learned methods (5090; training on the cluster if needed).**
- **Steps:**
  - L1–L5 zero-shot on P1's benchmark and P0's real checks;
  - L3 with and without our depth and intrinsics;
  - pose error after re-placement against decision 5;
  - fine-tune in `trainer/` only if a zero-shot method comes within the margin.
- **Gate:** a learned method beats B2 on the pre-registered primary metric by more than the spread over takes and
  placements, without losing precision (`recon_precision_pct` at 5 mm no lower than B2's) and within a live budget on the
  PC or 5090. Otherwise a negative result is recorded (`robot/recon/CLAUDE.md`, "Tried and rejected") and B2 goes to P3
  alone.

**P3: live on the headset.**
- **P3a, headless:**
  - the depth sender: an ADR 0014 amendment for the wire, on the Jetson and in the twin's renderer;
  - the live service on the PC;
  - the Core `Reconstruction/` folder (decision 6), with tests and allocation tests;
  - a replay harness that feeds recorded takes to the service at their recorded times, so `recon_capture_to_render_ms`'s
    PC stages are measured with no headset.
- **P3b, the headset:**
  - `ReconMeshBridge` (human review, IL2CPP Galaxy build);
  - the twin first, then the real robot.
- **Gate:**
  - the headset holds its frame rate with the reconstruction drawn (`recon_render_ms` inside the budget P3a sets);
  - `recon_capture_to_render_ms` meets the budget the user confirmed;
  - its stages sum;
  - it has one physical validation: an object moved in view of a camera that films the headset's display, against the
    software figure, as ADR 0014 §9 validates video latency;
  - `just core-check` and `just bridge-check` pass.

  Splats are shown only if P2 kept a splat method and the Galaxy renders it within budget.

## Not decided here (out of scope)

- **Any consumer of the reconstruction other than the display:**
  - a predictor that reasons about obstacles;
  - IK or RobotHost refusal using the reconstruction (they ignore objects on purpose);
  - autonomy.

  Each is its own ADR, with a `Contracts/` interface when there are alternatives.
- **Object-level understanding:** segmentation, identities, poses of individual objects, physics.
- **A camera on the moving wrist as a reconstruction input.** It needs the wrist pose per frame (FK), and the DaBai's
  depth via Orbbec's SDK. This is later, after P3.
- **A driving rover.** The base frame is assumed fixed during a session.
- **Depth compression research** beyond choosing between PNG and RVL; H.264 or other lossy depth.
- **The FR3 Duo** (development targets the JetRover since 2026-11-14).
- **User studies** of operators with the reconstruction. They need `docs/metrics.md` §7's protocol and their own plan.
- **Firmware changes to the Femto Bolts** (SDK v2 needs firmware 1.1.3 and changes the devices permanently,
  `docs/later.md`).

## Risks

- **ToF interference** between two unsynchronised Femto Bolts with overlapping views ([ms-sync]). It would show as noise
  or holes that look like a depth model problem. P0 checks it first. The fix is a 3.5 mm sync cable and a depth delay,
  set through the SDK the recorder already uses, with no firmware change; the device reports sync modes supported
  (bitmap 0xf).
- **Cameras that move unnoticed.** On 2026-12-01 the left–right pose drifted by up to 38.7 mm in 25 minutes (P0 as built).
  Fused with a stale calibration, every surface doubles. The per-session extrinsic check refuses such sessions; fixing the
  mounts removes the cause.
- **The Jetson Nano** runs two depth engines and three colour feeds. Live depth at 15 fps may not fit beside CameraHost
  and RobotHost, and a camera fault must not stop arm control (ADR 0014 Consequences). The fallbacks are binned depth,
  5 fps, or a separate compute box at the robot (open question 2).
- **FK accuracy bounds calibration A** and the arm mask. If the JetRover's FK is off by a centimetre, A is too, and the
  arm leaks into the map. Method B or C checks A, and the mask margin is set from `arm_depth_residual_mm`.
- **The twin–real gap.** The HDRI room, the unvalidated depth model and 640×360 colour mean a method ranked on the twin
  may rank differently on real data. P1's gate states the gap, and P0's real checks run on every method in P2.
- **Wrong geometry is worse than none.** An operator trusts a surface drawn in 3D more than a video panel. Precision-first
  gates, tagging completion, and keeping the video panels address it.
- **Stale world, fresh arm.** When an object is knocked, the arm (from joint states) is current and the reconstruction
  lags by `recon_staleness_ms`. The operator can see the arm pass through a box that is no longer there. A staleness cue
  is P3's design question.
- **Splats on the Galaxy XR** are unmeasured, and the Unity renderer that exists is unmaintained ([aras]).
- **Learned models:** licences, 8 GB on the PC, and benchmarks unlike ours (decision 8).
- **Size.** P3 touches the robot, the PC, Core, Bridge and the headset. P0 and P1 are cheap and stand alone. If P2 fails,
  P3 with B2 alone is still the classical predictive display that ADR 0014 deferred.

## Alternatives considered

- **Raw depth point clouds streamed to the headset (B1 as the product).** It is the simplest, but it flickers, has every
  sensor's noise and holes, costs the headset a decode per camera-frame, and uses the most bandwidth. Kept as a baseline.
- **Reconstruct on the headset.** It saves the PC hop, but competes with the frame budget and the JPEG decodes on the main
  thread. Rejected for P3, and revisitable if the PC hop dominates the stage breakdown.
- **Reconstruct on the Jetson Nano.** No headroom beside the depth engines, CameraHost and RobotHost.
- **Learned-only, no classical baseline.** It breaks reporting rule 1. And with ToF depth, the classical method may
  simply win on geometry.
- **NeRF-style fields.** Too slow to render at 72–90 Hz stereo, and per-scene training.
- **Video only, with a calibrated backdrop** (ADR 0014 resolved question 2). It needs the same calibration (decision 5)
  and stays on: the panels remain the ground-truth view. It does not give head-motion-independent 3D.
- **Placing the twin's scene file on the real robot** (objects at measured positions). That is a model of the scene file,
  not of the room, and it fails the moment anything moves.
- **A `Contracts/IReconstructor` in Core now.** Core cannot reconstruct (GPU, Python models), and there is no Core
  consumer with alternatives yet. An interface with no second implementation and no Core caller would be invented
  structure.

## Consequences

- **Root `CLAUDE.md`:**
  - its "No real robot's environment is modelled today" stays true through P2, since offline reconstructions of
    recordings are not part of the live system;
  - it becomes false when P3b lands, and that PR updates the Direction paragraph, `README.md` and
    `core/Teleop.Core/Plant/CLAUDE.md`, as ADR 0014's PR did;
  - the directory table gains `robot/recon/` with P0.
- **`docs/metrics.md` gains §11** in the PR that first emits each metric.
- **The real cameras' base-frame poses** (decision 5) unblock two parked items: the real layout as a fixed views spec
  (`docs/later.md`), and ADR 0039's like-for-like comparison of real and modelled depth.
- **The headset gains a third data path** (depth to the PC, geometry to the headset) beside poses and video, each on its
  own flow, with its loss and delay attributable to itself.
- **The PC becomes part of the live system** in P3, with its own deploy recipe (a `just` recipe, per root `CLAUDE.md`,
  "Testing the real robot").

## Sources

All accessed 2026-12-01. Each entry gives what the source shows. What this ADR infers from it is said where it is used.

- [ms-sync]: Microsoft, "Synchronize multiple Azure Kinect DK devices" (archived docs, updated 2024-08-28).
  <https://learn.microsoft.com/en-us/azure/kinect-dk/multi-camera-sync>. Shows: overlapping depth cameras must offset
  captures by ≥ 160 µs to avoid laser interference; 3.5 mm sync in/out; NFOV unbinned exposure 12.8 ms. The Femto Bolt
  carries the same depth module (ADR 0039 Context).
- [kfusion]: Newcombe et al., "KinectFusion: Real-Time Dense Surface Mapping and Tracking", ISMAR 2011.
  <https://www.microsoft.com/en-us/research/publication/kinectfusion-real-time-dense-surface-mapping-tracking/>. Shows: depth
  fused into one implicit surface model in real time, with camera pose tracked by ICP against the model.
- [nvblox]: Millane et al., "nvblox: GPU-Accelerated Incremental Signed Distance Field Mapping", ICRA 2024.
  <https://arxiv.org/abs/2311.00626>. Shows: TSDF or occupancy, ESDF and meshing on GPUs including embedded ones; reports up
  to 177× faster surface reconstruction than CPU methods. Apache 2.0 (<https://github.com/nvidia-isaac/nvblox>).
- [open3d]: Zhou, Park & Koltun, "Open3D: A Modern Library for 3D Data Processing", 2018.
  <https://arxiv.org/abs/1801.09847>.
- [3dgs]: Kerbl et al., "3D Gaussian Splatting for Real-Time Radiance Field Rendering", ACM TOG 2023.
  <https://arxiv.org/abs/2308.04079>. Shows: ≥ 30 fps novel-view synthesis at 1080p on desktop GPUs, with per-scene
  optimisation.
- [aras]: Pranckevičius, UnityGaussianSplatting. <https://github.com/aras-p/UnityGaussianSplatting>. Shows: D3D12, Metal or
  Vulkan only (no OpenGL ES); some VR headsets work (Quest 3 listed); mobile "may or might not work" and some Android
  devices fail; 6.3 ms for a 6.1 M-splat scene on an RTX 3080 Ti; no significant further development planned. MIT.
- [dust3r]: Wang et al., "DUSt3R: Geometric 3D Vision Made Easy", 2023. <https://arxiv.org/abs/2312.14132>. Shows: dense
  reconstruction from unposed, uncalibrated image collections by regressing pointmaps, with global alignment for many
  views.
- [mast3r]: Leroy, Cabon & Revaud, "Grounding Image Matching in 3D with MASt3R", 2024. <https://arxiv.org/abs/2406.09756>.
  Shows: DUSt3R with a dense matching head, robust to large viewpoint changes.
- [vggt]: Wang et al., "VGGT: Visual Geometry Grounded Transformer", CVPR 2025. <https://arxiv.org/abs/2503.11651>.
  Shows: feed-forward camera parameters, depth, pointmaps and tracks from one to hundreds of views; reports outperforming
  DUSt3R and MASt3R, under a second per scene on their hardware.
- [mapanything]: Keetha et al., "MapAnything: Universal Feed-Forward Metric 3D Reconstruction", 3DV 2026.
  <https://arxiv.org/abs/2509.13414>. Shows: metric geometry and cameras from images, with optional intrinsics, poses, depth
  or partial reconstructions as inputs. Its benchmark numbers were not checked here.
- [cut3r]: Wang et al., "Continuous 3D Perception Model with Persistent State", 2025. <https://arxiv.org/abs/2501.12387>.
  Shows: a recurrent state updated per image, giving online metric pointmaps of static and dynamic content.
- [noposplat]: Ye et al., "No Pose, No Problem: Surprisingly Simple 3D Gaussian Splats from Sparse Unposed Images", 2024.
  <https://arxiv.org/abs/2410.24207>. Shows: feed-forward splats from unposed sparse views, real-time inference claimed.
- [mvsplat]: Chen et al., "MVSplat: Efficient 3D Gaussian Splatting from Sparse Multi-View Images", ECCV 2024.
  <https://arxiv.org/abs/2403.14627>. Shows: feed-forward splats via a plane-sweep cost volume, 22 fps inference on their
  benchmarks.
- [rvl]: Wilson, "Fast Lossless Depth Image Compression", ACM ISS 2017.
  <https://www.microsoft.com/en-us/research/uploads/prod/2018/09/p100-wilson.pdf>. Shows: run-length plus variable-length
  coding with ratios similar to or better than other lossless methods at much higher speed, tested on eight Kinect v2
  cameras.
- [tnt]: Knapitsch, Park, Zhou & Koltun, "Tanks and Temples: Benchmarking Large-Scale Scene Reconstruction", ACM TOG 2017.
  <https://vladlen.info/publications/tanks-temples-benchmarking-large-scale-scene-reconstruction/>. Only the abstract page
  was read (the PDF exceeded the fetch limit). Decision 9's precision, recall and F-score are this ADR's definitions.
- [opencv-hecal]: OpenCV calib3d reference, `calibrateRobotWorldHandEye`.
  <https://docs.opencv.org/4.5.5/d9/d0c/group__calib3d.html>. Found by search; the 4.x page returned HTTP 403 to the
  fetcher. The signature (world-to-camera and base-to-gripper in, base-to-world and gripper-to-camera out) is from the
  search result.
- [stotko]: Stotko et al., "A VR System for Immersive Teleoperation and Live Exploration with a Mobile Robot", IROS 2019.
  <https://arxiv.org/abs/1908.02949>. Shows: RGB-D streamed to a SLAM system whose model is streamed to VR clients, so the
  operator's view is independent of the robot's. The abstract gives no latency or bandwidth figures.
- Related prior work, not relied on:
  - Li et al., "Reality Fusion" (IROS 2024), <https://arxiv.org/abs/2408.01225>: 3DGS plus live depth in VR for a mobile
    robot; a 24-person study; no latency figure in the abstract.
  - Wilder-Smith, Patil & Hutter, "Radiance Fields for Robotic Teleoperation" (IROS 2024),
    <https://arxiv.org/abs/2407.20194>: online NeRF/3DGS from multiple cameras, shown in VR; no numbers in the abstract.
- [gx-sam]: Samsung Newsroom, "Introducing Galaxy XR: Opening New Worlds".
  <https://news.samsung.com/za/introducing-galaxy-xr-opening-new-worlds>.
- [gx-press]: SamMobile, "Galaxy XR has two 4K OLED displays, but what's their refresh rate?".
  <https://www.sammobile.com/news/galaxy-xr-has-two-4k-oled-displays-but-whats-their-refresh-rate/>. Reports 72 Hz by
  default, 90 Hz "upon service request". Press report, not a measurement here.

Depth refinement models (accessed 2026-12-01; licences from the model cards through the Hugging Face API and the
READMEs):
- [promptda]: Lin et al., "Prompting Depth Anything for 4K Resolution Accurate Metric Depth Estimation", CVPR 2025.
  <https://arxiv.org/abs/2412.14015>, <https://github.com/DepthAnything/PromptDA>,
  <https://huggingface.co/depth-anything/prompt-depth-anything-vitl>. Shows: a low-resolution metric depth prompt
  (iPhone LiDAR) guides Depth Anything to metric depth at the image's resolution. Apache-2.0.
- [cdm]: Liu et al., "Manipulation as in Simulation: Enabling Accurate Geometry Perception in Robots" (Camera Depth
  Models), ICLR 2026. <https://arxiv.org/abs/2509.02530>, <https://github.com/ByteDance-Seed/manip-as-in-sim-suite>
  (Apache-2.0), <https://huggingface.co/depth-anything/camera-depth-model-kinect> (CC BY-NC 4.0). Shows: per-sensor
  models taking RGB and raw depth, trained on simulated sensor noise; models for RealSense, ZED 2i and Azure Kinect.
- [priorda]: Wang et al., "Depth Anything with Any Prior", ICLR 2026. <https://arxiv.org/abs/2505.10565>,
  <https://github.com/SpatialVision/Prior-Depth-Anything>. Shows: zero-shot completion, super-resolution and inpainting
  from any depth prior.
- [omnidc]: Zuo et al., "OMNI-DC: Highly Robust Depth Completion with Multiresolution Depth Integration", ICCV 2025.
  <https://arxiv.org/abs/2411.19278>, <https://github.com/princeton-vl/OMNI-DC>.
- [marigolddc]: Viola et al., "Marigold-DC: Zero-Shot Monocular Depth Completion with Guided Diffusion", ICCV 2025.
  <https://arxiv.org/abs/2412.13389>, <https://github.com/prs-eth/Marigold-DC>; weights
  <https://huggingface.co/prs-eth/marigold-depth-v1-1> (OpenRAIL++-M).
- [moge]: Wang et al., "MoGe-2: Accurate Monocular Geometry with Metric Scale and Sharp Details", NeurIPS 2025.
  <https://arxiv.org/abs/2507.02546>, <https://github.com/microsoft/MoGe> (MIT; weights MIT on their card).
- [dav2]: Depth Anything V2. <https://github.com/DepthAnything/Depth-Anything-V2>. Small Apache-2.0; Base, Large and Giant
  CC BY-NC 4.0; metric Hypersim-Large card Apache-2.0.
- [da3]: Depth Anything 3. <https://github.com/ByteDance-Seed/Depth-Anything-3>. Shows: the model zoo and licences
  quoted above; `DA3METRIC-LARGE` depth = focal × output / 300.
- [metric3d]: Hu et al., "Metric3D v2", TPAMI 2024. <https://github.com/YvanYin/Metric3D>.
- [unidepth]: Piccinelli et al., "UniDepthV2", 2025. <https://arxiv.org/abs/2502.20110>,
  <https://github.com/lpiccinelli-eth/UniDepth> (CC BY-NC 4.0).
- [depthpro]: Bochkovskii et al., "Depth Pro". <https://github.com/apple/ml-depth-pro>; weights
  <https://huggingface.co/apple/DepthPro> (apple-amlr).
- [vda]: Chen et al., "Video Depth Anything: Consistent Depth Estimation for Super-Long Videos", 2025.
  <https://arxiv.org/abs/2501.12375>, <https://github.com/DepthAnything/Video-Depth-Anything>.
- [fstereo]: Wen et al., "FoundationStereo: Zero-Shot Stereo Matching", CVPR 2025. <https://github.com/NVlabs/FoundationStereo>.
- [deeptof]: Marco et al., "DeepToF: Off-the-Shelf Real-Time Correction of Multipath Interference in Time-of-Flight
  Imaging", SIGGRAPH Asia 2017. <https://arxiv.org/abs/1805.09305>. Shows: a CNN correcting multipath from a single ToF
  depth image, trained on transient renderings.

## Open questions for the user

1. **What comes first for the operator:** accurate geometry (a mesh, decision 1), or photoreal views from new angles
   (splats)? The plan assumes geometry.
2. **The live compute:** may the PC (RTX 4060 laptop) join the live loop? Or should live reconstruction run on the 5090
   beside the twins, or on a new box at the robot?
3. **A sync cable for the two Femto Bolts: recommended** (P0 as built). Without it the cameras' offset sweeps 0–100 ms,
   so two cameras never see the moving arm at one instant, and interference cannot be ruled out. May we fit one, and set
   primary/secondary with a depth delay of at least 160 µs? There is no firmware change.
4. **Camera-to-base check:** a board on the gripper with arm motion (B, needs your go each time), or a board at a measured
   spot on the chassis (C)? And may we record a slow calibration sweep with stops for method A (arm motion, your go)?
   On an unplanned take A reached 5.4 mm median but a 3.4° / 8.1 mm split-half, which is not yet a calibration.
5. **Does the JetRover's chassis stay still** relative to the tripods during sessions? And can the camera mounts be
   fixed? On 2026-12-01 the left–right pose moved 3.8 → 20.8 → 38.7 mm in 25 minutes, across two Jetson reboots.
6. **The DaBai:** does it go back to the wrist? Should its colour feed the reconstruction while it is third-person? Its
   intrinsics disagreed between 2026-11-24 and 2026-12-01 (fx 335 against 369): did its capture mode change?
7. **The targets:** P0's thresholds (3 mm board plane, 5 mm cross-camera median with its p90 reported, 10 mm arm
   residual; and, added after the spike, the per-session extrinsic check at 10 mm / 8 mm, method A's split-half at 1° /
   5 mm, and the lag optimum within ±20 ms) and P3's latency budget (p95 ≤ 500 ms, p50 ≤ 250 ms at 5 Hz updates). Are
   they the right bars?
8. **Licences:** are non-commercial research checkpoints acceptable? The first one that matters is CDM's Azure Kinect
   model (CC BY-NC 4.0), recommended for P2 in "Depth refinement models".
9. **The world-models collaborator:** should reconstruction outputs (occupancy or a distance field) become a sidecar in the
   safety datasets later?
10. **A new top-level package:** is `robot/recon/` the right home, beside `robot/isaac/` and `robot/lerobot/`?

## Amendment 1 (2026-12-02): capturing new data, the Femto Bolts' wide mode and the DaBai's depth on the wrist

The user approved two capture changes on 2026-12-02: the Femto Bolts' wide-field depth mode, and the DaBai DCW on the wrist,
swept slowly over the scene by the arm. Their rule for the models (pre-trained only, no training of our own) does not
touch capture, and nothing here trains or adds a model. This amendment is the capture side only. It changes "Not decided
here": the wrist camera becomes a reconstruction **input recorded now**, posed by forward kinematics and a hand-eye
calibration, and refined per view against the Femto Bolts' static scene. Fusing it is P1/P2's, offline. The steps at the
robot are in `docs/recon-capture-runsheet.md`. Nothing below has run on the robot yet.

**1. The Femto Bolts' depth modes** (`just femto-record ... <depth_mode>`; the default stays `nfov_unbinned`).

| Mode | Depth | Field of view | Range | Frame rates | Exposure |
|---|---|---|---|---|---|
| `nfov_unbinned` | 640×576 | 75°×65° | 0.5–3.86 m | 5, 15, 25, 30 | 12.8 ms |
| `nfov_binned` | 320×288 | 75°×65° | 0.5–5.46 m | 5, 15, 25, 30 | 12.8 ms |
| `wfov_binned` | 512×512 | 120°×120° | 0.25–2.88 m | 5, 15, 25, 30 | 12.8 ms |
| `wfov_unbinned` | 1024×1024 | 120°×120° | 0.25–2.21 m | 5, 15 | 20.3 ms |

- **Sources.** The ranges, fields of view and exposures are Orbbec's Femto Bolt specifications ([femto-spec]). Our SDK v1
  offers exactly these frame rates for these sizes: the profile lists in the 2026-12-01 SDK logs.
- **What WFOV changes.** WFOV unbinned has the same angular resolution as NFOV unbinned (about 8.5 px a degree) over the
  whole workspace, and works down to 0.25 m. It reaches less far and exposes longer, and its wider illumination may add
  multipath at the box/table corner. The run-sheet records NFOV and WFOV of one still scene, so P0's checks can compare them.
- **What the recorder writes.** `calibration.json` gets the mode (its nominal field of view, range, exposure and
  illuminator) and the device's illumination and exposure properties: laser, laser power, flood, IR mode and exposures,
  each where the device reports it readable. `summary.json` gets the mode and every camera's chosen profiles.
- **What the recorder checks.** The frame rate against the mode, in the script and again against the device.

**2. The DaBai's depth and colour** (`dabai=true`, recorded as `front`).
- **The device.** SDK v1 already enumerates the DaBai: the 2026-12-01 logs list `DaBai DCW, PID 0x0659, SN CH27543008L,
  USB2.0`. It is two USB 2 devices behind its own hub: the OpenNI-protocol depth camera at usb 1-2.2.1 and the UVC colour
  camera at 1-2.2.3, the one CameraHost streams. So it shares no bandwidth with the Femto Bolts' USB 3 link.
- **Its profiles** are not known yet. The recorder picks the largest 16-bit depth profile at the session's rate, and
  1280×720 MJPEG colour or the next best. `probe=true` prints every profile of every camera first.
- **Depth units.** The depth value scale is recorded (`depth_value_scale_mm`), never assumed in millimetres.
- **The sender.** `teleop-camerahost`, the DaBai's colour sender on 6003, stops for the capture, so the headset loses the
  `front` feed meanwhile. It is started again on every exit path:
  - an EXIT trap, with signals routed through exit;
  - a re-enumeration of the colour camera if the SDK left it without a V4L2 node;
  - a systemd timer as a safety net, should the script be killed outright.
- **If the SDK cannot open the colour camera,** `dabai=depth` records only the depth and leaves the sender running.
- **A missing camera** that `--labels` names stops the run before anything records.

**3. Interference: designed, not yet measured.**
- **Why it may happen.** The Femto Bolts are time-of-flight cameras with modulated 850 nm light. The DaBai is
  structured-light with its own IR projector. Each can add light to the other's sensor: shot noise for a ToF camera, a
  washed-out pattern (holes) for structured light.
- **The test.** One still scene, about 40 s each, at the same depth mode and rate:
  1. the DaBai alone (`FEMTO_ONLY=front`, `dabai=true`: the Femto Bolts are not opened, so their lasers stay off);
  2. the Femto Bolts alone (`dabai=false`: the DaBai's projector runs only while the SDK streams its depth);
  3. all three together.
- **The measures.** `robot/femto/depth_compare.py` compares each camera on the pixels its reference recording sees in 60%
  of frames: invalid share, trimmed temporal noise, flicker and median bias.
- **Proposed reading.** Interference is present when, against a camera's run alone, the invalid share rises by more than
  2 points, or the noise by more than 30%, or the bias exceeds 2 mm.
- **Remedies, in order:** record the DaBai and the Femto Bolts in turn; then separate their views. The sync cable (open
  question 3) staggers the two Femto Bolts only, not the DaBai.

**4. The wrist scan** (`joint-drive --script scan|handeye`, `just scan-preview`, `just scan-take`).
- **The viewpoints.** Rings of viewpoints, each ring at one camera pitch, its optical axis meeting the table at one
  distance from the base, at a fan of yaws:
  - `scan`: pitch -50, -60 and -75 degrees, meeting the table 0.55, 0.45 and 0.35 m out, at yaws -60 to 60 every 20;
  - `handeye`: aimed at a ChArUco board lying on the table, at yaws -15 to 15 every 7.5 about it, each ring's middle view
    pitched 5 degrees up and down.
- **How each pose is chosen.** The joints come from a closed-form elbow-up solve. Each ring's wrist sits 2 cm above the
  lowest height the checks allow.
- **Checks, before anything moves.** Against the JetRover's collision model with:
  - the camera added to the wrist: the DaBai's 90×25×25 mm box grown 1 cm, also kept off the distal link;
  - the floor raised to the tallest object (15 cm by default) plus 2 cm (the real table top is 1.7 cm above the model's
    floor, P0 as built);
  - the envelope (the IK's ranges less 15 degrees);
  - the table 0.25–1 m along the camera's axis (the DaBai's depth range is 0.2–2.5 m);
  - for `handeye`, the whole board in view.

  The approach from wherever the arm is, and the return home, are checked again with the camera. A viewpoint that fails
  is left out, and the dry run says why.
- **Speed.** Minimum-jerk legs at no more than 0.5 rad/s, each viewpoint held 1.5 s for still frames.
- **The dry run** prints every viewpoint and draws a top view and a side view (`--plot`), for the user's approval.
- **The plans as built** (dry run, 2026-12-02; the plots are in `Downloads/recon-capture/`):

  | Script | Viewpoints | Length | Joints | Lowest point of arm or camera | Camera to table |
  |---|---|---|---|---|---|
  | `scan` | 21 of 21 | 75 s | yaw -60..60°, proximal 54–70°, distal -84..-74°, wrist -49..-9° | 0.20 m above the table | 0.30–0.37 m |
  | `handeye` | 20 of 21 | 65 s | yaw -15..15°, proximal 55–94°, distal -100..-34°, wrist -78..-22° | 0.19 m above the table | 0.28–0.36 m |

**5. Hand-eye calibration, and the Femto Bolts through the board** (`robot/femto/handeye_calibrate.py`).
- **The solve.**
  1. The holds come from the take's joint-state frames. Only the wrist camera's frames exposed wholly inside a hold are
     used: their global timestamp when the camera has one, else the callback less a 0.5 s latency bound.
  2. ChArUco poses (PnP, factory intrinsics).
  3. OpenCV's `calibrateHandEye` for X, refined with each board placement's base-frame pose by Levenberg-Marquardt on
     the corners' reprojection.
  4. A split-half, as the result's own repeatability.
- **What it can give** (synthetic, `robot/femto/tests/test_handeye_calibrate.py`). The servos' reading error dominates.
  At 0.3° per joint per pose, X comes out within about 1.5° and 13 mm at the median, against under 0.1° and 1 mm from
  0.3 px corner noise alone. The reason: the arm turns the camera about two axes only, the base yaw and the summed pitch.
  Three board placements (ahead and ±45°) cut the worst case from 5.4° and 26 mm to 3.1° and 20 mm, not the median.
- **So X is an initialisation.** The wrist camera's pose for fusion is refined per view by registering its depth to the
  Femto Bolts' static scene, as decision 5's per-session check already does for the Femto Bolts.
- **A fourth way to put a camera in the base frame.** The same board, seen by a Femto Bolt during the sweep, poses that
  camera in the base frame through the board (`--femto left,right`). It is bounded by the board's pose, which is bounded
  by X and FK, and it is compared with A and B/C, never trusted over them.

**6. Timestamps.**
- **Femto-record.** Every frame is stamped with the host's CLOCK_MONOTONIC and CLOCK_REALTIME at the callback, the
  device timestamp and the global timestamp (when the device has one).
- **RobotHost.** Its `FR` records carry the servos' sensed time on the same Jetson clock. The two join without a sync step.
- **The holds** make the remaining latency irrelevant for still frames.
- **The DaBai** may have no global timestamp. Then its frames are placed by the callback less a latency bound.

**7. What it costs the Jetson.**
- **Measured.** Two Femto Bolts at NFOV 5 fps keep its CPU 45–55% busy (2026-12-01).
- **USB.** The SDK log shows each Femto Bolt's raw stream in NFOV: 7680×434 16-bit, 6.7 MB a frame, so 33 MB/s per camera
  at 5 fps, 67 MB/s (0.53 Gbit/s) for two on the shared 5 Gbit/s link. WFOV's raw stream and the DaBai's are logged by
  the recorder from now on (`usb stream:` lines in `record.log`).
- **CPU and disk.** `cpu.log` now samples, every 5 s, the CPU's busy share, the recorder's own CPU, the disk's write
  rate and the free space. Nothing about three cameras or WFOV is claimed until those logs exist.
- **Disk, estimated per recording.** From the 2026-12-01 sizes scaled by pixels, at 5 fps with IR every 5th frame:
  - NFOV, two Femto Bolts: 3.6 MB/s (measured: 356 MB in 100 s);
  - WFOV unbinned: about 8 MB/s;
  - plus the DaBai: about 1.4 MB/s.

  The robot had about 5.6 GB free. The script refuses a recording whose estimate would leave under 3.5 GB, and the
  recorder stops at that floor, so a take (which stops below 3 GB) is never starved. That leaves about 2 GB per
  recording: about 4 minutes of WFOV unbinned with the DaBai, 7 of NFOV. Each recording is pulled to the PC and deleted
  from the robot.

**Not built here:** fusing the wrist camera's depth (P1/P2), the per-view registration, the sync cable, any change to
CameraHost's sessions or the LeRobot datasets. The recorder's changes compile cleanly (g++ -std=c++14 -Wall -Wextra,
syntax only) against the robot's own SDK v1.10.37 headers, read from the Jetson on 2026-12-02, and its 25 property ids
match that SDK's; it has not been linked or run on the Jetson.

[femto-spec]: Orbbec, "Femto Bolt Hardware Specifications" (accessed 2026-12-02).
<https://doc.orbbec.com/documentation/Orbbec%20Femto%20Bolt%20Documentation/Femto%20Bolt%20Hardware%20Specifications>.
Shows the depth modes table above and 850 nm illumination.

## Amendment 2 (2026-12-02): the Femto Bolts' settings for reconstruction

The user asked for the two Femto Bolts' data to be as good as possible for reconstruction. This amendment covers the
research, the offline trials on the 2026-12-01 recordings, the recorder options they lead to, and the A/B runs at the
robot. Nothing here ran on the robot. Sources and every number: `docs/research-log/2026-12-02-femto-settings.md`. Spike
numbers, not in `results/`, so not citable.

**1. What the device offers, and what it does not.**
- **Choosable:** the depth mode (NFOV unbinned, NFOV 2×2 binned, WFOV 2×2 binned, WFOV unbinned); the frame rate; the
  SDK's host-side soft filter; the SDK's optional host filters; hardware sync with a depth delay; colour controls.
- **Not adjustable:** depth exposure, gain, laser power. The SDK registers the ToF exposure read-only, and no laser
  property for the Femto Bolt.
- **The exposure is fixed per mode,** so per-frame noise does not depend on the frame rate.
- **The soft filter is on by default** in SDK v1 (`FrameSoftFilter: maxdiff:300, maxSpeckleSize:25` in our SDK logs).
  It is a speckle filter: it runs before the frame reaches the recorder, so what it removes cannot be recovered.
- **The SDK's recommended host filters** for the Femto Bolt are decimation, spatial, temporal, hole filling and
  threshold, all off by default.
- **Overlapping depth cameras must capture at least 160 µs apart.** A secondary starts before the primary.
- **The depth drifts by about 2 mm over 35–60 min of warm-up.** The device's temperature is readable.

**2. What the recordings show** (the research log, part 2):
- **The near work zone (≤ 1.5 m, not the robot) is already 98–99% valid; the table is 99.8–99.9% valid.** The whole
  frame's 43–48% invalid is the illumination mask, the robot and the room beyond range. The work zone's remaining holes
  are mostly pixels with signal that the engine invalidated (edges, multipath), not weak signal. So **completeness is a
  matter of field of view, occlusion and viewpoints** (the wide mode, the wrist scan), not of filters.
- **Per-frame filters move the fused result by a point at most:**
  - **removal filters help a little.** An edge filter removes 83–91% of the flying pixels and cuts leave-one-out floaters
    by 11–38%. A grazing cut costs coverage, so fusion should down-weight by incidence instead;
  - **smoothing does not help a TSDF.** The temporal filter halves per-frame noise and leaves the fused result as it
    was. The spatial filter adds flicker on slanted surfaces;
  - **hole filling invents depth.** Filled pixels are 44–46% within 10 mm of the other camera, against 79–83% for
    measured ones, with σ 15–17 mm.
- **The soft filter is active in our frames.** Re-applying it removes 1–2 px a frame.
- **The two free-running Femto Bolts interfere.** Of the frames whose exposures overlap (|Δt| < 13 ms, 73 per camera),
  11–13 are noisier than the 99th percentile of the others, by up to 26–82% in mean deviation. That is about 2–3% of all
  frames. This settles P0's open interference item for Femto against Femto. The DaBai's part is still to measure
  (amendment 1, item 3).

**3. Decision: record raw, filter in the pipeline, choose the mode on the robot.**
- **Recordings stay raw:** no SDK host filter is applied to the recorded depth. Every one of them is reproducible
  offline from raw frames, and those frames are the only thing that cannot be redone.
- **The reconstruction pipeline (B2) applies, per frame:**
  - the speckle filter, when the soft filter was off at capture;
  - the edge filter: drop pixels within 1 px of a depth jump over max(20 mm, 2% of depth);
  - weights that fall with incidence and near depth edges (as v2's fusion already does).

  It never fills holes into measured geometry. A hole-filler stays a tagged ablation (amendment of 2026-12-01,
  "Recommendation").
- **Until the cameras are hardware-synchronised,** fusion drops frames whose global-timestamp offset to the other
  Femto Bolt is under 13 ms, or gates frames by their deviation from the running median. With sync, the depth delay is
  160 µs.
- **The mode, the soft filter and the frame rate** are chosen from the A/B runs (run-sheet part A2, criteria in A4).
  Until then the default stays NFOV unbinned at 5 fps, soft filter on.

**4. femto-record's new options** (opt-in; unset, the recorder changes nothing):

| Option (environment of `just femto-record`) | Recorder flag | What it does |
|---|---|---|
| `FEMTO_SOFT_FILTER=keep\|on\|off`, `FEMTO_SOFT_MAX_DIFF`, `FEMTO_SOFT_SPECKLE` | `--soft-filter`, `--soft-filter-max-diff`, `--soft-filter-speckle` | the SDK's speckle filter (properties 24, 40, 41) |
| `FEMTO_PROPS=NAME=VALUE,...` | `--prop` | any other property, by name or numeric id, on the Femto Bolts |
| `FEMTO_WARMUP_S` | `--warmup-s` | streams before recording. Frames are counted (`warmup_framesets`), not written |
| `FEMTO_TEMP_EVERY_S` (default 5) | `--temp-every-s` | the device temperature to `temperature.csv` (phases before, warmup, record, after) |
| `FEMTO_SYNC_ROLES=left=primary,right=secondary`, `FEMTO_DEPTH_DELAY_US=right=160`, `FEMTO_COLOR_DELAY_US`, `FEMTO_TRIGGER_OUT` | `--sync-roles`, `--depth-delay-us`, `--color-delay-us`, `--trigger-out` | hardware sync through the hub. Secondaries start first. A secondary with no frame within 5 s stops the run (exit 8) |
| `FEMTO_POST_FILTERS=spatial:...,temporal:...` | `--post-filters` | the SDK's host filters, written to `depth_filtered/` with its own index, beside the raw depth, never instead of it |
| — | `--sync-reset` | sets every labelled Femto Bolt to standalone, the state found on 2026-12-01 |

- **Every change is recorded** in `calibration.json` `settings`: the value before, after setting, and after the
  stream started. `summary.json` gains `warmup_s`, `soft_filter`, `post_filters`, `sync_roles`, and per camera
  `warmup_framesets`, `sync_role`, `settings_restored`, `temperature_first` and `temperature_last`, and the post-filter
  error and no-output counts.
- **Every change is set back** when the recorder ends, on every exit path it controls (a guard object). A run that
  changed sync also gets `--sync-reset` from femto-record.sh before the senders restart: a camera left as a secondary
  without a trigger would stall its colour feed.
- **A setting the device refuses stops the run before anything records** (exit 9), as a missing camera does.
- **The probe now prints** every property with its value and range, the recommended filters and the temperature.
  The script prints the Jetson's `usbfs_memory_mb` (read only). Linux's default 16 MB per controller is, in
  Microsoft's words, "usually enough to support a single" device; Orbbec suggests 128 MB.
- **Size estimate:** it now includes `depth_filtered/`, and the safety-net timer allows for the warm-up.
- **Checked:** g++ `-std=c++14 -Wall -Wextra`, syntax only, against the robot's own SDK v1.10.37 headers, clean. Not
  linked or run on the Jetson. The new code uses SDK v1's API; the v2 build path (unused, firmware 1.0.9) has not been
  checked against it.

**5. Scoring the A/B: `robot/femto/depth_quality.py`.** `depth_compare.py` compares only at one resolution. This tool
compares recordings of one still scene across modes, each through its own calibration, in the depth camera's frame.
Per camera it gives:
- invalid share, over all lit pixels and over the work zone;
- noise by range;
- flying pixels and islands (per 1000 valid);
- coverage of the work zone in dm² (distinct 1 cm cells);
- the bias against the first recording, at the same rays;
- the run's settings, temperature and Jetson load, from `summary.json` and `cpu.log`.

It is tested on synthetic recordings (`tests/test_depth_quality.py`) and ran on the 2026-12-01 recordings in 4 s.

**6. Not changed:**
- the default recording;
- CameraHost, sessions and `camera.jlog`;
- the LeRobot datasets (ADR 0036: the real datasets keep the one camera `front`; no dataset feature changes);
- the twin's depth model (ADR 0039). Its `femto-warp` is NFOV, and the A/B decides whether a WFOV model is needed.

## Amendment 3 (2026-12-15): a scan for the headset, built at the start of every session, wherever it is

The user wants the reconstruction on the Galaxy XR, and will test in several environments, not only the lab. The user
confirmed on 2026-12-15 that a GPU machine, the 5090 or another computer, will be reachable from every test
environment. The user also said the two Femto Bolts travel with the robot: their places may differ from scene to scene,
and when the robot drives within a scene, they move with it. This amendment adds a path ahead of P3: a static scan of the scene, built at the start of each session
where the session is, and drawn on the headset. P3's live path stays as written. It is built (item 11), and on main
since 2026-12-17.

**Approved to build, 2026-12-15.** After seeing the 12-03 scan on the headset (a preview app with the scan baked in), the
user asked for this amendment's path: "build the real thing". S0, S1 and S2 are being built; S3 stays after S2. The
same day the Femto Bolts were moved and the scene around the robot changed completely. So the first scan is already
in a new place: item 3's Femto calibration runs from no usable last fit, and item 4's build gets no 12-03 priors.
Item 9's questions are still open.

**What it builds on.** A spike on the GPU machine rebuilt the 2026-12-03 recordings (the two Femto Bolts and the DaBai
on the wrist, the arm moving) five times between 2026-12-10 and 2026-12-15. Code and outputs are in `~/scratch/recon-fast/`
and `~/scratch/recon-swarm/` there, deliverables in the PC's `Downloads/recon-fast/`. Its swarm compared four ways to
model the objects (fitted shapes, carving, SDF surface fitting, and a generator, Hunyuan3D-Omni) on the real recordings
and on a synthetic bench with exact geometry (`Downloads/recon-fast/swarm-report-2026-12-15.md`). The answer:
calibrate first; then fit rounded boxes, superquadrics or tapered cylinders to SAM 2.1 masks, depth and free space; then
texture each surface from its best view. The last build, 12-03-v5, put every object at 0.889 mask IoU or better in every
Femto view, the arm's outline within 1.9 px (left) and 2.3 px (right), and took 44.7 s on the 5090. None of it is in
`results/`, so none of it is citable.

**1. What a scan is.**
- **The static scene around the robot at one moment,** in the robot's base frame, in metres, ROS convention: decision
  1's frame. The robot's own body is never in it (decision 2).
- **Parts, each tagged measured or completed** ("What this decides", item 5: completed surfaces are never shown as
  measured):
  - support surfaces (a table, a floor, a shelf), found by plane fits;
  - measured mesh for everything else the cameras saw: B2's TSDF, with amendment 2's per-frame filters;
  - fitted shapes in place of an object's measured mesh, where the fit passes item 4's test. Their unseen sides are
    completed;
  - nothing outside the workspace box (decision 1's, set per scan). The spike's backdrop and floor are left out: they
    were mostly completed, and in stereo they would read as painted walls.
- **One texture atlas,** each surface projected from its best view. The swarm found this beats a fitted colour field,
  and it looks better than decision 1's vertex colours at 5 mm voxels.
- **A manifest:**
  - the scan's id, the environment's label, the robot, the build time;
  - the source recordings, and which cameras took part;
  - the calibration used (the camera poses, the wrist camera's mount, the joint offsets) and its checks (item 3);
  - the part list with tags, and the build's own scores.
- **Size: a few MB.** The spike's workspace texture is about 1.5 M texels (its 4.8 M included the backdrop and the
  floor), and each of its three objects has under 900 vertices.

**2. When it is built: at the start of every session, in that session's place.**
- **A scan belongs to one session in one place.** It is never carried to another environment.
- **It is built again when:**
  - a session starts: always, in a new place or in the same place another day;
  - the robot drives. The Femto Bolts move with it, so their calibration still holds, but the scene has moved in the
    base frame;
  - a camera is moved or knocked relative to the robot. That camera also needs its calibration again (item 3);
  - the scene changes in a way the operator needs to see: objects added, removed or moved. The PC asks for it.
- **A re-scan with the Femto Bolts needs no arm motion and no calibration.** Their frames and the session's calibration
  rebuild the scene in about the build's time, with the arm masked by its kinematics (decision 2), so it can run during
  a session.
- **A re-scan without the Femto Bolts (item 5's fallback) needs the sweep** of item 3, and the headset stops commanding
  the arm while it runs: `scan-take` today needs the headset app closed.
- **A driving rover, changed from decision 5.** Decision 5 assumed the chassis stays still during a session, because a
  rover that drives would invalidate every camera pose (and "Not decided here" left a driving rover out). With the Femto
  Bolts riding with the robot, a drive leaves their poses in the base frame as they were and moves only the world:
  - after a drive, the headset hides the scan until a re-scan replaces it;
  - nothing in the repo sees the base drive today (no odometry or velocity topic in `robot/ros/` or RobotHost), so the
    operator asks for the re-scan. A drive signal from the robot is a later addition;
  - so is a staleness check: the Femto Bolts' live colour, already streamed, against the scan rendered from their poses
    (built on 2026-12-16 as the scene watch, item 11);
  - so is re-anchoring the old scan by registering new frames to it, which would measure the drive (P3 or its own
    amendment).
- **Between scans the video panels are the truth** for whatever changed (decision 3 keeps them), and the headset shows the
  scan's age. Live updates are P3's.

**3. The scan step: one recipe, proposed `just recon-scan <environment>`.**
1. **Plan the sweep.** `just scan-preview` (amendment 1) plans the wrist camera's sweep against the collision model and
   draws it for approval. The plan knows the robot, the camera on the wrist and an object height on the robot's own
   support surface (`object_height_cm`); it knows nothing of the room. So the operator approves the plan and confirms the
   space around the arm is clear each time, as root `CLAUDE.md` requires for any arm motion, and `SCAN_YAW_MIN` and
   `object_height_cm` narrow it where the place needs. The sweep is never re-planned automatically.
2. **Record.** `just femto-record` with `dabai=true`, then `just scan-take`: the wrist camera's depth and colour always,
   the two Femto Bolts' if they are placed. The sweep holds still at each viewpoint, and its frames are also the
   calibration data (decision 5, method A).
3. **Copy to the GPU machine** only the frames the build uses (the still frames at the viewpoints, and the Femto Bolts'
   frames around them), so the copy stays bounded, and time it. Copying one recording from the PC to the cluster took
   10 min for 250 MB on 2026-12-02 (`femto-record`'s note); that alone would spend the budget below.
4. **Calibrate.**
   - **The Femto Bolts' poses are checked at every session start, and fitted again when the check fails,** from the
     arm in their views (method A), starting from the last fit. Their places may differ from scene to scene, so in a
     new place the check usually fails. Check: the arm's outline within 3 px median in each Femto view (the spike's
     bar; the 12-03 calibration reached 1.9 and 2.3–2.7 px). A drive needs no new fit, since the cameras move with the
     robot.
   - **The wrist camera's mount and the joint offsets belong to the robot, not to the place.** They are carried over and
     only checked: the wrist camera's depth against the Femto Bolts' depth, or against the support plane when there are
     no Femto Bolts. A failed check means the robot changed (the camera knocked, a servo replaced). It stops the scan, and
     a full calibration is a separate session.
   - The spike's full fits took about 10 min each on the 5090 with many parameters free. A refit of two camera poses from
     a warm start should take much less; S1 measures it.
5. **Build** (item 4), then **write the scan file**.
6. **Deliver it to the headset:** by adb first (proposed `just push-galaxy-scene`, beside `just push-galaxy-config`), over
   the network at session start later. The headset loads it while running, with no rebuild of the app. (As built, the
   network comes first and adb is the fallback: item 11.)

**Proposed budget:** five minutes or less from `recon-scan` to the scan drawn, the sweep included (item 9).

**4. The build has to work anywhere.** The spike's build is tuned to the 12-03 lab scene:
- it assumes a table rectangle with a height field, and the building column as a box;
- it carries priors chosen for its three objects: equal sides and sharp corners for the cube, a corner-radius grid for
  the case, a base-height grid, and colour classes on that table.

In other places:
- **Measured mesh is the default** for everything the cameras saw.
- **Support surfaces are found, not assumed:** plane fits on the fused depth, the largest one within the arm's reach
  first.
- **Objects are proposed automatically:** clusters above a support surface, then SAM 2.1 masks prompted from each
  cluster's projection in every view.
- **A fitted shape replaces an object's mesh only if it passes a test:**
  - its silhouette IoU on views it was not fitted to, and its depth residual against the object's measured points;
  - thresholds set on the twin (decision 7);
  - shape families only (rounded box, superquadric, tapered cylinder, as the swarm's `prim` candidate fitted), and no
    per-object constants.

  An object that fails keeps its measured mesh, with its unseen side open or completed and tagged.

  *Since 2026-12-18:*
  - **Prompts and masks keep to the pixels a view shows.** A plate's robot pixels are blacked out. A SAM prompt that
    landed there segmented that patch, and the mask was rejected: the 12-15 book stack, which the arm hides from the
    left Femto, kept one view and no fit.
  - **The unseen side is completed, never open.** The visual hull or the measured mesh is kept, and the measured mesh's
    open edges hang walls down to its plane, tagged completed.
  - **A platform's shape or hull stops at its top**, because the objects standing on it are objects of their own.
    (Since amendment 9 a platform that is itself a stack turned against each other is split into its levels.)
    Something on it too small to be an object of its own (the 12-18 toy on the books, two 3.8 cm² clusters) keeps
    its fused surface on the platform's part, closed with walls down to the top. Without that it left the scan.
  - **A hull stays over its object's core footprint.** The cluster's footprint also holds the fused surface's low
    smear beside the object. Where the object hides that smear from both Femtos, nothing carves the hull down to it.
  - **A fitted shape's unseen texels are filled from its own seen sides.** The sides are unrolled into one strip
    around the footprint and the top is laid out as seen from above. A fill in the atlas would smear unrelated charts
    into them. Each strip row is interpolated round the object. LaMa fills only holes in the top: on the strip it
    repeated features of the seen faces on unseen ones. A hull or a measured mesh keeps the atlas fill: on a hull's
    lumpy unseen side the rows drew streaks like chrome, and its rim a dark flange on the table. (Since amendment 10 a
    row takes its most common seen colour instead, and an object built from several solids has a fill of its own.)
- **No training:** pre-trained models only (amendment 1). SAM 2.1 is pre-trained and Apache-2.0.
- **Scored on the twin first** (decision 7): ADR 0037's varied layouts give exact geometry for decision 9's geometry
  metrics. The swarm's synthetic bench found held-out image IoU weak on its own (the exact truth scored only about
  0.79), so the geometry metrics lead.

**5. The wrist scan alone, as a fallback.**
- **The Femto Bolts travel with the robot,** so this is for a session where one of them fails or cannot see the
  workspace. The DaBai on the wrist is the one camera that is always there, and item 3's sweep is then the whole scan: the wrist camera's depth and colour, each view posed by forward kinematics and the wrist mount, then
  refined against the support plane and the overlapping views.
- **This brings forward** what "Not decided here" left until after P3, "a camera on the moving wrist as a reconstruction
  input". Amendment 1 already records it.
- **Its limits:**
  - it sees only what the sweep reaches;
  - every pose carries the arm's play. On 12-03 the wrist camera's residual came in blocks of 10–60 s, constant between
    moves, with a 90th percentile of 15–19 px (about 1 cm on the table at 0.4 m);
  - the wrist calibration is being redone. calib2's wrist model was about 30 px off the Femto-anchored scene in two of
    the three 12-03 recordings, which its own score could not see: that score compared against a mosaic built from the
    wrist frames themselves. A refit against Femto-anchored targets started on 2026-12-15.
- **The lesson holds for every scan:** a camera is checked against an independent sensor, never against a reference
  built from its own frames.
- **The scan file is the same either way;** the manifest names the cameras.

**6. On the headset.**
- **Loaded at run time** from the app's storage, and placed at the robot's root frame: the transform
  `SerialChainWorldTwin` already uses for the twin's objects. Coordinates are converted only in `CoordConversion.cs`.
- **Drawn with the arm** from joint states and the predictor, as now. The video panels stay. A toggle shows or hides
  the scan, completed parts are tinted (decision 8's violet tag), and the scan's age is shown.
- **The file:** a small binary file in the base frame (per part: positions, normals, texture coordinates, indices), the
  atlas, and the manifest as JSON. Not glTF: glTF importers convert axes themselves, which would make a second
  conversion site (root `CLAUDE.md`, "Coordinate handedness").
- **Code:**
  - **`robot/recon/`** (decision 6) writes the file.
  - **Core** gains its decoder: pure and deterministic, with no I/O (the Bridge reads the bytes), and pinned against the
    writer by a golden file, as the relay and camera wires are. It goes in decision 6's `Reconstruction/` folder, which
    this brings forward from P3. It decodes once at load, never per frame.
  - **Bridge:** a `ReconSceneBridge` (file, Core decode, mesh upload, draw). It needs human review and an IL2CPP Galaxy
    build. P3's `ReconMeshBridge` later reuses its drawing and its tags.
- **Precondition: the headset's joint offsets.** A scan's frame comes from calibrated forward kinematics. On 12-03 the
  joint fit put the shoulder 7.2° below its reading and the base yaw 2.35° off, against `core/RobotProfiles/jetrover.json`
  as it is. The headset draws the arm from that profile, so until it changes, the drawn gripper sits about 3–4 cm off the
  scanned table. Changing the profile needs an inclinometer check and the user's go. The manifest records the offsets the
  scan used, and the headset warns when they differ from its profile by more than 0.5°.

**7. Phases S0–S3, before P3.**
- **S0, the pipeline in the repo:** `robot/recon/` with item 4's build and the scan writer. Gate:
  - the twin's varied layouts scored with decision 9's geometry metrics, B2 beside it;
  - the 12-03 lab scene rebuilt at least as well as the spike's v5: every object at 0.85 mask IoU or better in every Femto
    view, the look checked by the user;
  - the build time on the GPU machine.
- **S1, the scan step at the robot** (item 3). Gate:
  - two environments besides the lab, each scanned and looked at by the user;
  - the time from `recon-scan` to the file, by stage;
  - item 3's calibration checks pass, and a failed check stops the scan (tested with a deliberately wrong mount).
- **S2, the headset** (item 6). Gate:
  - the frame rate holds with the scan drawn (`recon_render_ms` within the budget the user confirms);
  - an alignment check, with item 6's joint offsets fixed first: the real gripper touching a scanned surface looks
    touching on the headset, judged by the user and on a recording of the headset's view;
  - `just core-check`, `just bridge-check`, an IL2CPP Galaxy build.
- **S3, the wrist scan alone** (item 5), after S2: the Femto Bolts travel, so it is a fallback. Gate: on the twin, the wrist-only
  scan against Femto + wrist with the geometry metrics; one real environment.
- **P3 stays as written,** and reuses S2's drawing.

**8. Metrics** (proposed for `docs/metrics.md` §11 beside decision 9's, added by the PR that first emits them):

| Metric | Unit | Definition |
|---|---|---|
| `recon_scan_total_s` | s | from `recon-scan`'s start to the first headset frame drawing the scan. Stages: plan approval (the operator), sweep and record, copy, calibrate, build, deliver, load. The stages sum to the total by construction |
| `recon_scan_build_s` | s | the build alone on the named GPU machine, from the copied frames to the written file |

`recon_render_ms` (decision 9) is the scan's cost on the headset; decision 9's geometry and depth metrics are its
quality.

**9. Open questions for the user.**
1. **The sweep in a new place:** is `scan-preview`'s plan, approved by the operator with the space confirmed clear, enough
   each time? Or should the first depth frames narrow the plan before it is shown?
2. **The budget:** five minutes from `recon-scan` to the scan drawn?
3. **The joint offsets on the headset:** may we schedule the inclinometer check, then change `jetrover.json` (item 6's
   precondition)?
4. **Which environments first,** for S1's gate?

Settled here, by the user on 2026-12-15:
- **the compute for scans:** a GPU machine reachable from every environment builds them. Open question 2's live loop,
  for P3, is still open;
- **the Femto Bolts:** they travel with the robot, their places may differ from scene to scene, and they move with the
  robot when it drives. This answers open question 5 for the scan path: the chassis may move, and the cameras with it.

**10. Not changed:**
- decision 1's canonical output and B2; P3's live path, its budget and its metrics;
- "the headset never reconstructs" (decision 3): it only draws the scan;
- the headset's IK and RobotHost's refusal check still ignore the world (root `CLAUDE.md`, "Not decided here"). Using a
  scan for them is its own ADR;
- no `Contracts/` interface and no registry entry, for decision 6's reason;
- licences: the build's rasteriser (nvdiffrast, NVIDIA's non-commercial source licence) and SAM 2.1 (Apache-2.0) run
  only on the GPU machine, and only the scan file reaches the headset. Open question 8 still decides what the GPU side
  may use.

**11. Built on 2026-12-16: the scan in the operator app, re-scans from the headset, and the scene watch.** The user asked
the same day to "merge the scene reconstruction into the teleop app, it should automatically detect a new scene and
display it to the user", with a swarm of agents to make sure it "looks good and is easy to use". It was built on branch
`recon-scan` and merged to main on 2026-12-17. It has not run at the robot, and nothing is installed on the headset. What changed from items 2, 3 and 6:
- **Delivery goes through RobotHost first** (`docs/recon-scan-delivery.md`, protocol v1):
  - The PC writes the scan and the pipeline's state into the Jetson's `~/recon/`, each as a temporary file and a rename.
  - RobotHost offers the newest scan, and sends the headset the pipeline's state once a second on the joint port (0x8F).
  - The headset fetches the scan in chunks on UDP 6006, at up to 16 Mbit/s, or 2 Mbit/s while joint commands are
    arriving. Each twin adds 100 to every port.
  - `just recon-deliver` also pushes the file over adb when a headset is on USB. That is the fallback when the network
    fetch gives up.
- **Re-scans are asked for from the headset.** RESCAN runs `just recon-rescan`, through `just recon-serve` on the PC. It
  uses the Femto Bolts only, with the session's calibration, and moves no arm. The headset offers it only when it can
  work:
  - a pipeline is listening;
  - the session calibration is under 12 h old (`RECON_CALIB_MAX_AGE_H`);
  - the place is not new.
- **The staleness check is built,** no longer a later addition. `just recon-watch` (`docs/recon-scan-watch.md`) does
  two things:
  - It compares each Femto Bolt's live colour with a reference. It takes the colour as an observer beside the headset
    (ADR 0014 amendment 7). The arm is masked by its kinematics, from the joint observer (ADR 0018 amendment 10), and
    people by a pre-trained segmenter.
  - It checks the offered scan's outlines against the live edges. That tells a changed scene, a new place and a moved
    camera apart.
- **Automatic re-scans exist and are off by default.** RobotHost holds the AUTO setting: off at every start, and changed
  only from the headset. With AUTO on, the watch re-scans only when:
  - a change has lasted 10 s;
  - the arm has been still for 5 s;
  - a 5 s countdown announced on the headset has run out. Switching AUTO off cancels it, and so does any arm motion;
  - 300 s have passed since the last automatic re-scan.

  A new place never starts anything. The headset asks for the session-start scan instead.
- **The sweep never runs while a headset is connected.** Two senders on the joint port fight.
  - `just recon-scan` waits up to 3 min for the headset app to close, and the headset says so. Then it gives up.
  - A headset that connects mid-sweep ends the run.
  - The headset sends no arm command while RobotHost reports the arm moving.
- **A failed Femto check after its refit warns, and does not stop** (calibrate's exit 2). The scan is built, and the
  headset shows the warning. A failed wrist check still stops the scan (exit 3), as item 3 says. The user can still choose
  to stop on a failed Femto check instead.
- **On the headset** (`docs/recon-scan-format.md`):
  - One card beside the arm says what the pipeline is doing and what to do. RESCAN and AUTO sit beside the SCAN switch.
  - A new scan replaces the old one with a 0.7 s dissolve, once the operator's hand is idle.
  - Parts the watch names as changed pulse yellow.
  - Completed surfaces are hatched. An obstacle more than half completed, and any other part at least 90 % completed,
    is drawn as an outline, so an invented surface never reads as measured.
  - A scan from before a robot restart stays hidden until the watch confirms it still matches.
  - The camera screens say when a re-scan pauses their video.
  - The scan's bench scene is clipped to the bench volume, and never drawn over the camera screens, the card or the
    controls. A check in the previews fails if it is.
- **The room is drawn too (2026-12-17).** The user asked the same day to "show the reconstructed background in the
  headset as well". It was built on branch `recon-scan-room` and is on `recon-scan` (`docs/recon-scan-format.md`, "The room"):
  - The backdrop and floor, and the surroundings and camera rig the build is adding, are drawn around the bench,
    not clipped. They stay in the robot's frame, so what stands on the measured floor stays on it. The floor is
    moved down only if it would rise above the app's floor. On the 12-03 and 12-15 scans it is about 0.1 m below it.
  - Seen texels are drawn in true colour. Invented ones, which the completion PNG marks even on a part tagged
    `completed`, are greyed and dimmed, without violet lines. That still meets item 5 of "What this decides": no
    invented texel is drawn as if measured. The violet lines stay for the bench scene, where invented surface sits
    among things the operator acts on. A 2.5 m cylinder hatched violet would read as a debug view.
  - SCAN cycles SCAN: ROOM, SCAN: BENCH and SCAN: OFF. While the room shows, the virtual lab's walls, ceiling, sign
    and decor are hidden; the bench, the robot, the screens and every control stay.
  - Nothing of the room except the floor is drawn within 0.4 m of the operator's head. Room geometry in front of the
    bench volume is drawn faint, like the screens' soft boxes, except up to 3 cm over the bench top, where the support
    extension stands in for the hidden virtual top. Room geometry in front of the screens, the card or any control is
    not drawn at all: the 12-03 surroundings stand where the right console is. A preview check fails if a room part
    hides the bench, the robot or the interface.
  - Measured in the editor's previews of the r11 scans (RTX 4060 Laptop, 2048 x 2048, 4x MSAA; not the device; not
    citable). Both pass every check: screens and card 0 px occluded, the right console 1 and 10 px of about 46 500,
    and room in front of the bench and robot 26 % and 20 % (all faint, limit 45 %). The 12-03 camera bodies lie inside
    0.4 m and are not drawn. The 12-15 support extension neither z-fights nor cuts the virtual bench. The room costs
    +0.46 and +0.50 ms over the bench scene alone (frames 3.98 and 4.41 ms).
- **Reviewed** by a visual reviewer and a usability reviewer, from editor previews of every state, not from the headset.
  After their second round both judged it ready for a headset test once three named faults were fixed. Those fixes, and
  a fourth round (part kinds from the manifest, obstacles as outlines), were checked against new previews, with the
  2026-12-17 scans below. The small things left are in `docs/later.md`.
- **Headless runs on the 5090,** from the 12-15 recordings: `recon-scan` took 287 s from the copied recordings (calibrate
  218 s, build 67 s). A Femto re-scan took 34 s. Neither is in `results/`, so neither is citable.
- **The build's look, after three rounds (2026-12-17).** Fitted shapes are kept unless held-out depth scores them 3 mm
  worse than the hull (since amendment 9 sharp outlines can overrule that); box shapes may tilt up to 25 degrees; tall structures in the arm's reach become obstacles; the
  table is matte. Item 7's measure, each object's lowest silhouette IoU over every Femto view:
  - 12-03: parcel 0.899, teal box 0.893, cube 0.885, all at the bar;
  - 12-15: books 0.860; the teal case 0.759, the white T 0.785 and the purple toy 0.637 are not. The two fixed cameras
    cannot carve the T's and the toy's concave shapes (since amendment 10 both are built from solids), and the wrist camera's poses are a few millimetres off until the
    joint offsets are calibrated. (Amendment 9 improves both. These scores used outlines that move with the scan, so
    they do not compare with its scores.)

  A build takes 60-72 s, and two builds, or a build from the integrated branch, give byte-identical parts. Not citable.
- **Not yet:**
  - a run at the robot (S1's gate);
  - the headset (S2's gate);
  - the 12-15 scene's objects at item 7's bar. On the 12-03 recordings, the rebuilt objects meet it. The 12-15 scene was
    taken apart after its recording, so the next session's scan is the next test.

**12. What stands around the bench (added 2026-12-17).** The user asked why the scan removed the other camera and its
tripod. The scan now keeps them. The object parts stay byte for byte as before. On the headset all three kinds below
are room (item 11, "The room is drawn too"): drawn around the bench, not clipped to it, and never as outlines.
- **Kinds:** three new part kinds, all measured things, so not `optional`, and `unlit`
  (`docs/recon-scan-format.md`, "Part kinds").
  - `rig_<id>`: each fixed Femto Bolt at its calibrated colour pose, sized from Orbbec's drawing, with its tripod
    in the same mesh and atlas. (The first build of this item had a kind `camera` and left the tripods to the
    surroundings; see Tripods.)
  - `surroundings_<id>`: that camera's median depth near the bench that no rig explains: the other mount's leftovers,
    cables over the edge. It stops at the backdrop's far rule.
  - `support_extension`: the table past the workspace box, out to its measured edge.
- **Order:** they are built after the texture atlas, so the object parts keep their bytes.
- **Tripods:** a fitted model, not meshed depth (`teleop_recon/tripod.py`): a hub at Orbbec's 1/4-20 mount, a centre
  column, three tapered legs to feet on the table's or floor's plane, fitted in another camera's view to the SAM 2.1
  mask of the rig, to the upper legs' steady depth and to the plane. The first build drew tripods from depth alone,
  widening a cone under each camera in which depth was kept. It failed: the lower legs are one or two depth pixels
  wide at a metre, so their points were few and unsteady, the bench zone and speckle filters removed most of them
  (820 to 305 points on 12-15), and the cone let in floating flakes of whatever else stood inside it. The colour
  silhouette is 10 to 20 pixels wide along every leg, so the model takes where the legs go from it and only anchors
  to depth where depth is dense. On 12-15 the fitted rigs reach a silhouette IoU of 0.77 (right camera, seen from the
  left) and 0.68 (left camera's tripod, seen from the right), against 0.36 and 0.33 for the depth-only build. A tripod
  without enough evidence (12-03: neither tripod is in the other camera's view) is not drawn, never guessed.
- **Lens:** one rule for both cameras: the colour lens is the drawing's end lens ("RGB camera"), which the
  calibration's depth-to-colour sign agrees with. Fitting the body's offset to the other camera's depth gave -40 mm
  (left camera) and -15 mm (right camera) against the end lens' -30 mm; their mean is 2.5 mm from it, the middle lens
  (-2 mm) about 25 mm off. The right camera alone would fit the middle lens a little better; the spread is put down to
  the calibration, whose held-out check failed (4.8 px).
- **Floating pieces:** a surroundings piece that touches none of the table, the floor, a rig or the backdrop is dropped
  unless it is at least 0.40 m across. Floating pieces measured 0.06 to 0.27 m on both recordings; the largest resting
  piece is 0.40 m.
- **What is not kept:** over the workspace's table, farther than 0.30 m from a camera, only low clutter (at most
  0.10 m): the space above it is the scan's and the arm's. In the first 12-03 build the depth's leftovers of the moving
  arm (its edge where the mask missed it, and its cables, which the robot model does not have) floated there as flakes.
  A depth pixel is also kept only where 80 % of its frames agree with the median, so what moved is not drawn.
- **Matte rule:** the support's dark-blob matte rule now flattens a blob only where the depth says the table is flat.
- `--no-surroundings` turns the three off.

## Amendment 4 (2026-12-10): the wrist camera's mount without the board

Written on 2026-12-10 on branch `handeye-depth` as amendment 3. It became amendment 4 when it reached main on
2026-12-17, after amendment 3 (the scan for the headset, written 2026-12-15) had merged first.

The three hand-eye sweeps of 2026-12-03 show the ChArUco board in no frame (run sheet, "As run"), so the board solve
(amendment 1, item 5) had nothing to work with. The user asked to try fitting the camera's own depth instead. This
amendment records the method, what it found, a finding about the robot that it surfaced, and that finding checked
with the two Femto Bolts. Analysis of recordings only; nothing ran on the robot. Spike numbers, not in `results/`, so
not citable.

**1. The method** (`robot/femto/handeye_depth.py`, tested on synthetic data in `tests/test_handeye_depth.py`).
- **The idea.** The scene only has to stay still. Each hold's depth, placed in the base frame through FK of the hold's
  joint readings and the mount X, must agree with every other hold's. Only X is unknown, with what step 2 frees.
- **Step 1, the holds.** As the board solve finds them, with the DaBai's depth frames in place of the colour. Each hold's
  depth is the per-pixel median of its frames.
- **Step 2, the table solve.** The table plane in each hold (RANSAC) fixes the camera's tilt, its height and how far
  ahead of the wrist it sits, and the table's tilt and height in the base frame. Two priors keep it determined: the
  camera's position held loosely at the run sheet's estimate (3 cm), and the table top held 0.197 m below the base
  (5 mm), where the Femto Bolts put it (item 2).
- **Step 3, the depth registration.** Point to plane between holds, in X and the free joint offset. The camera's
  position along its own axis stays the table solve's. Looking down at a table from every viewpoint, that position
  trades against the table's height.
- **Step 4, the colour.** SIFT features on the table, matched between holds and lifted onto each hold's table plane,
  must land on one base-frame point. This fixes only the twist about the camera's axis and the two shifts across it,
  which a mostly flat scene leaves to the depth's weakest directions.
- **Checks.** Each take solved alone, and two halves of the viewpoints solved apart.

**2. The robot's shoulder reads about 7° above its true angle.** With the joints taken at their word, no single mount
explains the sweeps: a 4 mm median residual, and the "best" camera sits 15 cm below the wrist. One constant offset on
the proximal reading explains them, and every check points the same way:
- **The fit.** The table distances fit to 1 mm median and 2.5 mm worst. The offset is −6.9 ± 0.4° in the table solve,
  and −6.1°, −5.9° and −7.4° from each take alone. The registration finds −7.1°. The table's height does not move it:
  −6.9° with the table held at −0.197 m, held at −0.179 m, or left free.
- **The table's height.** Without the table prior, the solve puts the table top at −0.191 m. With the chassis in the
  model and the shoulder freed, the Femto Bolts put it at −0.197 to −0.200 m on both days (below), and the URDF's
  wheels touch at −0.196 m. The −0.179 m that `ScanScript.cs`'s table allowance calls measured is not a measurement.
  It is the 2026-12-01 base fit's figure (method A, above), which took the joints as read. Fits of the arm alone with
  the joints as read put the base too low: 0.179 to 0.195 m above the table.
- **Its rivals do worse.** Without the table prior, a depth reading 7% long fits the planes a little worse (χ² 204
  against 192) and puts the table at −0.124 m. A distal link 1 cm long fits worse (χ² 207) and puts it at −0.138 m.
  Freed beside the offset, the depth scale stays at 0.999 ± 0.018 and the distal offset at −1.0 ± 0.9°, while the
  offset stays at −6.1 ± 1.9°.
- **The Femto Bolts agree.** This check uses other cameras and another method. The URDF arm and chassis are posed by
  each hold's readings plus constant joint offsets. They are fitted point to plane to the two Femto Bolts' depth at
  the same 61 holds, each camera's pose free (a spike: the GPU machine's `~/scratch/handeye-20261203/farm/`). Every
  fit that frees the shoulder puts it below its reading. With the yaw and the other joints refitted at each shoulder
  offset, the best fit is at −11° on 2026-12-03 and at −5° to −7° on 2026-12-01, and 0° is clearly worse on both
  days.
  - **The shoulder alone** (with the yaw against the chassis): −8.5°. Each camera alone and each half of the holds
    lands within 0.3° of it. The median distance drops from 2.32 to 2.03 mm.
  - **With the elbow free too:** −11°, the elbow +5°. The two trade off: from outside, the depth fixes the arm's
    outline better than how its bend divides between the joints. Over the shoulder the fit is flat from −7° to −13°.
  - **Without the chassis**, the base's tilt left free: −6.5°.
  - **On another day.** The 2026-12-01 arm take has 18 holds of free play, the yaw over 204°, in NFOV. There the
    shoulder alone gives −6.2° (cameras −5.8° and −6.5°, halves −4.9° and −6.4°), and the other variants −4.3° to
    −7.8°. Drawn with the shoulder corrected, the URDF arm lands on the real one in every hold; drawn as read, it does
    not. That is most of why the 2026-12-02 reconstruction of that take found the arm off through the whole take.
  - **Together:** 4° to 11° over two days, two kinds of motion and both cameras, with the wrist camera's 7° in the
    middle. The Femto Bolts confirm the sign and the size. They do not pin the value closer than the wrist camera does.
  - **The yaw.** Both days' fits also put the turntable about 2.5° further counter-clockwise (seen from above) than its
    reading, measured against the chassis. The chassis model lacks the screen and the mounts, so that figure is weaker.
- **A likely cause.** On 2026-11-11 the replaced shoulder servo's zero was set with the arm held vertical by hand
  (`zeroOffsetRadians` −0.64494798 in `core/RobotProfiles/jetrover.json`). `move-arm`'s convergence check cannot see
  such an error: it compares readings with commands in the same frame.
- **Not changed here.** The profile change would move the IK, the collision checks, the twin and every dataset's joint
  labels. So it waits for a check on the robot: the upper arm's tilt, measured with an inclinometer, against the
  shoulder's reading. The finding predicts the arm about 7° further forward than the reading (steps in `docs/later.md`).
- **Settled on 2026-12-20, by measurement** (robot/README.md, "2026-12 (arm zeros)"). The shoulder servo's wheel was
  replaced first, so the 7° itself can no longer be checked. The arm was then held straight up against a level and the
  base turned straight ahead along the chassis: the zeros became base −2.64° (the 2.5° above agrees), shoulder −49.20°,
  elbow +2.04° and wrist +6.48°, and recon's joint offsets went to 0.

**3. The mount** (on the link that the corrected joints place). It comes from the run sheet's command with
`--table-z -0.197`; the output is on the GPU machine at `~/scratch/handeye-20261203/handeye-depth-20261203-tz197.json`.

| | Position in the wrist link (m) | Looks below the link | Turned toward +y | Image's top |
|---|---|---|---|---|
| Depth camera | (0.138, −0.022, 0.074) | 73° | 1.1° | 177°: toward the wrist |
| Colour camera | (0.138, −0.009, 0.073) | 73° | 1.0° | 178° |
| Run sheet's estimate | (0.10, 0, 0.08) | 60° | — | — |
| Twin's wrist camera (`core/Scenes/jetrover-bench.json`) | (0.10, 0, 0.05) | 20.6° | 0° | 0°: toward the gripper |

- **Repeatability.** Each take alone lands within 1.8° and 14 mm of the fit. Two halves of the viewpoints land 1.4° and
  8 mm apart.
- **The camera's height on the link follows the table's.** Holding the table at −0.179 m instead puts the camera
  16 mm higher, at z 0.090 m; left free, z is 0.079 m. Its angles and the offset do not change.
- **The weakest part is how far ahead the camera sits.** The table solve puts it at 0.113 m, the colour step at
  0.138 m. The table planes accept the colour's value at a cost (χ² 192 → 221, worst distance 2.5 → 4.8 mm, offset
  −5.6°). Take it as 0.11–0.14 m until a board run says otherwise.
- **The registration's residual** is 1.9 mm median between holds' clouds (2.1 mm at the table solve's mount).
- **For the twin.** The image is the other way up from the twin's wrist camera: its top points back toward the wrist.
  With the wrist link level, the real camera looks 73° below horizontal and the twin's 21°.

**4. What follows.**
- X remains an initialisation, to be refined by registering the DaBai's depth to the Femto Bolts' scene (amendment 1,
  item 5). Its accuracy now (about 1.5° and 1–2 cm) is what the board solve was expected to give (about 1.5° and
  13 mm at the median).
- **The scan planner cannot take this mount yet.** `--camera-mount` refuses pitches past 69°. Its FK also uses the
  joints as read, so it would aim 7° off until the shoulder is settled.
- **A board run** (run sheet C2, with the board checked in the wrist camera's picture first) would test both the mount
  and the offset. `handeye_calibrate.py` takes the joints as read, so it would show the same inconsistency the depth
  showed.

## Amendment 5 (2026-12-17): the Femto Bolts stay streaming; a re-scan holds the arm still for about a second

A re-scan (amendment 3, item 11) pauses the scene for about 19 s:
- `femto-record` stops the Femto Bolts' camera senders, so the headset's side views and the scene watch go dark.
- The Orbbec recorder then takes about 5.2 s to open both cameras, and the colour needs about 5.5 s to settle.
- The still is 70 frames at 5 fps (14 s), because the build's held-out depth check needs at least 62 frames.

The user asked on 2026-12-17 to keep the cameras streaming, take the alternate-frame split, record faster, and "get
the time down as low as possible and keep the accuracy up". The Orbbec SDK and CameraHost's V4L2 capture cannot hold
a Femto Bolt at once, so one process must own both cameras.

**1. A resident Femto service, `femtod`.** It is `robot/femto/femto_record.cpp`'s `serve` mode, run by systemd while
the robot runs. It owns both Femto Bolts:
- depth at a rate R, in `wfov_binned`: the run sheet's choice on 2026-12-02 and the 12-15 recordings' mode.
  `recon-run.sh`'s older `nfov_unbinned` default goes, since a still now comes in the service's mode;
- colour 1280x720 MJPEG at the side views' 30 fps (the senders' mode already, so no re-encoding), where the SDK lets
  colour and depth run at different rates. Otherwise both run at R;
- IR only while a command asks for it;
- the reconstruction settings of amendment 2 from a config file.

The robot's computer is a Jetson Nano, so the measurement (item 2) decides how much of this it can carry.

It keeps the last few seconds of frames in RAM, and offers:
- **`still`:** N frames per camera written in femto-record's folder layout. It may include frames from before the
  request (item 3).
- **`record`:** a stretch written at a lower output rate (every k-th frame).
- **`status`:** rate, drops, temperatures and clients.
- **A colour tap:** each camera's MJPEG frames with their capture stamps, for CameraHost (ADR 0014 amendment 8).

The protocol is in `docs/femtod-protocol.md`.

**2. The rate R and the frames N are measured before they are adopted.** Until the measurement, the service's default
is today's 5 fps and the re-scan's default is 70 frames. The measurement is a still scene recorded at 5, 15 and 30 fps:
- **The Jetson's load at R:** no over-current, no USB reset, no dropped frames, CPU and temperatures logged. It runs
  with the arm parked: a hub drop on 2026-12-03 cut the servo board off.
- **Builds from the first N frames at each rate:** they must make the same part choices as a 100-frame 5 fps still of
  the same scene, with every object within the measured noise of its silhouette IoU.

The fastest rate and the fewest frames that pass become the defaults. Expected: R = 30, N about 30.

**3. Frames from before the request.** A re-scan may use buffered frames from before it was asked for, but only when
two things hold over their whole span:
- the joint stream shows the arm idle;
- the service's motion check (frame-to-frame depth change) shows nothing moving.

Otherwise it takes the next N frames, and the arm holds still for N/R s.

**4. The split rule.** With fewer than 62 frames from a fixed camera, the build's median takes the even frames and its
held-out depth check the odd ones. With 30 frames at 5 fps, this kept the 100-frame part choices (the still-length
study).

**5. The full scan** records its still and sweep through `record` at today's 5 fps output, so its builds are unchanged.
It no longer waits for the cameras to start.

**6. `femto-record`** (manual recordings, and the DaBai) stops the service for the recording and always starts it again,
as it does the senders today.

**7. Not changed:** the scan file, the delivery protocol, the calibration, and what the headset draws.

**8. The rest of the re-scan's time:**
- **The build** skips the QA orbit video (rendered after delivery, if at all), and runs in a warm build process with its
  models loaded where that is faster. Its outputs must stay the same.
- **The still** goes from the robot to the GPU machine streamed through the PC, without a disk stop.

Each change is measured stage by stage: capture, copy, build, delivery.

## Amendment 8 (2026-12-24): the scan of 2026-12-20, and what the arm check cannot see

Amendments 5 to 7 are on other branches (faster re-scans, the live wrist updates, the wrist depth).

Analysis of recordings only; nothing ran on the robot. Spike numbers, not in `results/`, so not citable.

The scan of 2026-12-20 was not delivered: the two Femto Bolts put the scene 5.7° to 6.2° apart, measured on three
ChArUco board placements that both cameras saw.

**1. A fault, corrected.** The right Femto saw the arm dark (median HSV value 57; the left 151). The green mask's value
cut of 50 kept 40 % of the arm there, in patches, and the fit and its check took the patches' edges for the outline. The
cut is now 20, chosen from pictures before any fit. `evaluate` uses the same mask. Each Femto alone, held out:

| | Cut 50 | Cut 20 | Limit |
|---|---|---|---|
| Left outline / arm depth | 2.96 px / 6.04 mm | 2.83 px / 6.16 mm | 3.0 px / 8.0 mm |
| Right outline / arm depth | 4.69 px / 6.60 mm | 2.79 px / 5.69 mm | 3.0 px / 8.0 mm |
| Left to right against the boards | 5.6–6.2° | **4.1–4.4°** | none in `calibrate` |

The old right pose scored with the new mask is 3.46 px and still fails.

**2. Not corrected: the calibration is still 4° wrong between the cameras. `calibrate` now fails it.**
- Its two Femto checks compare each camera with the arm alone. Turning the right Femto's pose about the arm by 2° about
  any axis keeps its outline under 3.0 px. The likely reason is how little of the scene the arm covers.
- The build's registration refuses corrections over 3°, so it does not repair a 4° error either. (Since amendment 9 the
  build corrects the pair before that, up to 6°; `calibrate` still fails it.)
- So once both Femtos pass, `calibrate` compares their tables, with the build's own plane step. Over 1° or 10 mm, with
  the recording's two halves agreeing to a third of that, is "apart": exit 2, like a failed Femto. Anything else is "not
  shown", a note. The rule was fixed before the figures below were seen.

  | Recording | Whole | First half | Second half | Halves differ | Result |
  |---|---|---|---|---|---|
  | 2026-12-20 sweep | 2.20°, -3.4 mm | 2.20°, -3.3 mm | 2.21°, -3.4 mm | 0.01°, 0.1 mm | apart |
  | 2026-12-20 still | 2.06°, -3.7 mm | 2.06°, -3.6 mm | 2.06°, -3.7 mm | 0.00°, 0.1 mm | apart |
  | 2026-12-15 sweep | 0.98°, +1.6 mm | 0.94°, +1.6 mm | 0.93°, +1.6 mm | 0.02°, 0.0 mm | not shown |
  | 2026-12-03 handeye1 | 2.42°, -14.8 mm | 2.11°, -12.2 mm | 1.63°, -8.0 mm | 0.73°, 4.1 mm | not shown |
  | 2026-12-03 handeye2b | 0.84°, +1.0 mm | 2.17°, -14.5 mm | 1.08°, +0.4 mm | 2.51°, 14.9 mm | not shown |

  On 2026-12-03 the table's plane is not a steady measure: another random seed gives handeye1 0.84° instead of 2.42°
  (handeye3 is as unsteady). The 2026-12-15 calibration is one whose left Femto had failed its outline check.
- The table cannot show a turn about the vertical or a shift along it, and most of the 4° is such a turn. "Not shown" is
  therefore never agreement. `just femto-board-check` compares the Femtos on a board that both see, in all six
  directions; on 2026-12-20 it gives 4.44°, 4.13° and 4.24°, and fails.
- The coloured ICP is printed, not judged. On a simulated scene with the Femtos facing each other it settled up to 1°
  wrong, all its starts agreeing.

**3. Tying the two Femtos together by the boards does not pass either.** With each board held out in turn, the pose misses
it by 1.95°, 1.20° and 1.69° (limit 1°). With the shoulder, elbow and wrist offsets free it misses by 1.58°, 1.12° and
1.46°. The boards agree with each other to 0.22–0.72°, so the arm pulls the cameras away from them: the arm model or the
joint angles are off. The free fit wants the shoulder at −5.8° and the elbow at +4.4°, against zeros measured with a level
the same day. That is not adopted. These recordings cannot tell a wrong zero from a wrong arm geometry.

Holding the two Femtos rigidly together does not pass either. Their relative pose came from the boards and stayed fixed,
and the arm placed the pair as one body; the rule was fixed before the run. Held out, the outlines are 3.41 px (left) and
3.47 px (right) against 3.0 px; the arm depths pass (6.24 and 7.42 mm). So no calibration that passes comes out of these
recordings; it takes new ones.

That pair agrees with all three boards to 0.32–0.41°, and yet its tables are 1.22° apart in the still ("apart") and 1.00°
in the sweep. That part must lie in the depth: its pose to the colour camera, or the depth itself (not tested). An
"apart" only just over 1° is therefore a reason to check with the board, not proof of a wrong calibration.

**4. A second fault, corrected: no scan could be built once the Femtos passed.** The scan's sweep records no wrist depth, so
the wrist check has ended "inconclusive" in every scan so far. That is meant to be a note (exit 4), but it leaves the
file's `pass` false, and the build refuses such a file. Until now a Femto had failed each time, and exit 2 builds with
`--allow-failed-calib`. `recon-run.sh` now does the same for exit 4. Found by reading, then confirmed on the file that
`calibrate` writes for 2026-12-03 handeye1.

## Amendment 9 (2026-12-25): every object once, three books as three parts, closer outlines

The user looked at the scan of 2026-12-20: objects had a second, painted copy beside them, the three stacked books were
one block, and the small objects had the wrong shape. This amendment changes the build (`robot/recon/`) for that. The
scan file's format, the delivery, the calibration's own checks and the headset stay as they are.

Recordings only; nothing ran on the robot or the headset. Spike numbers, not in `results/`, so not citable.

**1. The cause of the doubled paint was the arm camera, not the 4° between the Femto Bolts.** Its pictures lay about 45
mm beside the real objects. Of the texels it painted on the books, 15.1 % had the colour of the teal box or the purple
ball; of those the Femtos painted, 0.5 %. The 4° (amendment 8) hurt the shapes, and it had to be corrected first: the
arm camera can only be checked against a pair that agrees.

**2. The build corrects the two Femtos against each other (`pair.py`).** Amendment 8, item 2 said it could not.
- **How.** Both cameras' pictures of the still scene are matched through their depth, and the relative pose is solved in
  all six directions. Each camera moves by half. The depth registration (still at most 3°) then runs on the corrected
  poses.
- **When it moves nothing:** the two agree within 1° and 10 mm; the correction would be over 6° or 50 mm; the matches
  are too few, too close together, too level or don't agree; leaving out a part of the scene changes the answer by more
  than 2° or 15 mm, or by at least half of the correction itself; only a shift along the line between the cameras is
  asked for; or the two depth clouds lie further apart afterwards. The manifest says which.
- **A re-scan reuses the first build's result** with the same calibration (`--pair-dir`), so the scene does not jump. It
  only checks whether a camera has moved since, and warns above 2° or 25 mm.
- **Result on 2026-12-20,** at the three ChArUco boards, which the build never reads: 4.1–4.5° and 27–33 mm before. The
  measurement alone gives 0.4–1.0°, and 0.9–1.7° when seeds and matches vary. The full build gives
  0.3–0.8° and 3–8 mm; an earlier build gave 1.01°, just over the 1° limit. The boards themselves disagree
  by 0.7°. On 2026-12-15 and 2026-12-18 it refused, and the poses stayed as they were.
- `calibrate` still fails such a pair, and a good calibration is still better than this correction.

**3. The arm camera's pictures are checked against the Femtos, and corrected together (`armfix.py`).**
- Each frame is matched against the Femtos' pictures. Raw, the frames of 2026-12-20 were 15–57 mm off. One common error
  explains most of it: the base yaw by +3.8° and the shoulder by +4.5°. It takes the book's cover from 32 to 4 mm, and
  objects that were not used to find it to 4–7 mm.
- The correction is used only when it at least halves the error of frames it did not see, to under 6 mm, and stays under
  8°. Frames already within 6 mm are used as read. Otherwise the scan is built without the arm camera, and the manifest
  says so. With the pair left uncorrected, that is what happens.
- A frame still more than 10 mm off, or taken while a joint turned faster than 30°/s, is used for nothing. Of the 27
  frames that could be checked, 4 were. A frame that cannot be checked paints only what no other view sees.
- This corrects one scan's pictures. It does not say which joint zero or arm length is wrong, and changes neither the
  calibration file nor the robot profile.
- The arm camera's own depth, where it was recorded, is still fused at the uncorrected poses, and the manifest says so.

**4. Paint keeps to its object.** In an arm-camera frame, an object's pixels are its mask and its drawn outline, widened
by what the pose may be off where the two disagree. They paint nothing else, and the mask paints its object only where
it agrees with the outline. On 2026-12-20, on a calibration tied to the boards: foreign paint on the books 7.5 → 0.7 %,
the teal box 81 → 89 % teal, the ball 27 → 94 % purple. In the final build: books 0.8 %, box 83 % (goal
86 %: missed), ball 96 %, T 93 % white.

**5. A stack is split into its levels (`stack.py`).** Until now a platform was one part, whatever it was made of.
- The Femtos' depth shows the covers that stick out from under the top one. Each level gets an upright box, its own
  masks and its own part. All levels are then fitted together to the masks in the two Femto pictures, and the pictures'
  own edges must agree. That fit draws each level as the scan shows it, with rounded edges, and takes its masks from an
  enlarged crop (`sharp.py`).
- Only levels turned at least 8° against each other are split. A parallel step can be one object's lid, so the stack of
  2026-12-15, almost parallel, stays one part.
- On 2026-12-20, in the final build:

  | | Built | True |
  |---|---|---|
  | Top to middle book | 24.1° | 24.5° |
  | Top to bottom book | 6.7° | 7° |
  | Middle to bottom book | 17.4° | 17.5° |
  | Covers, top / middle / bottom | +2.9 / +2.7 / +4.7 mm | 81 / 51 / 19 mm above the table |

  The covers' limit was 4 mm: the bottom one misses it. The two Femtos' own depth differs by 6 mm on that cover.

**6. Small objects: sharper masks and a better hull.**
- **`sharp.py`:** SAM answers on a grid of about 5 px a cell, too coarse for an object 50 px wide. Each small object is
  now segmented again in an enlarged crop of the Femto pictures. A mask refused before gets a second chance.
  Of SAM's three masks per prompt the one it is surest of counts: its single answer left out the T's bright top in the
  right Femto (IoU 0.82 against the outline drawn by hand, 0.97 now). A stack's levels keep the single answer: there it
  made one mask worse and the fitted books no better.
- **`hull.py`:** the hull is carved finer (2 mm or less), with the masks not widened. Each arm-camera mask is first
  moved, by at most 10 mm, to where it fits. Thin parts that the silhouettes cut through are put back.
- **The choice of shape** (amendment 3, item 11) was made by held-out depth alone, which cannot tell small shapes apart.
  Where every Femto mask is sharp, a shape under 0.85 in its worst Femto now gives way to a hull that is at least 0.05
  better.
- **An object with one outline in all gets no hull:** it would be a guess along the camera's rays. It keeps the measured
  surface where that fills at least half of the outline, and otherwise it is no object. The half rests on four false
  objects (a gap between cables, the books' shadow), which reach 0.14–0.39.
- **A hull of two outlines matches them whatever the object is.** It replaces a fitted shape only where that shape is
  wrong: under 0.72 in its worst Femto, or more than 3 mm further from the held-out depth than the hull.
- **The white T** was lost in the fused surface. Objects on a platform are now also looked for in the Femtos' raw depth.

**7. A camera's own tripod leg is no object (`tripod.is_leg`).** With the pair corrected, a leg of the left Femto's
tripod stood in the workspace as a small false object. Only a thin thing whose line, and measured surface, lead up to
the camera's mount counts as one. The tripod is drawn as before (amendment 3, item 12).

**8. The scene watch uses the corrected poses.** With the calibration's own it saw the left view 24 px off and asked for
a new calibration of a scene that had not changed. Scans without a correction give the same answers as before.

**9. `evaluate` has a fixed reference.** Until now its outlines were prompted with the scan's own, so they moved with
the scan, and a missing object cost nothing. With `--outlines` it scores against outlines of the real objects, drawn on
the pictures alone (`robot/recon/outlines/`, three scenes). An object without a part scores 0. Each object's lowest IoU
over the Femto views (`docs/metrics.md` §12, bar 0.85):

| 2026-12-20 | Before | Now |
|---|---|---|
| Top book | 0.62 | 0.94 |
| Middle book | no part: 0 | 0.84 (missed) |
| Bottom book | no part: 0 | 0.89 |
| Teal box | 0.41 | 0.93 |
| Purple ball | 0.53 | 0.92 |
| White T | no part: 0 | 0.96 |

- False objects left: none.
- 2026-12-15: teal box 0.78 → 0.79 (three seeds); the stack, one part, 0.61 → 0.60; the
  other objects had no part before and have none now.
- 2026-12-18: no object gets a part, before or now. Its calibration leaves the arm's outline 15 px off in the left Femto.
- 2026-12-03 has no outlines file. Against the outline that moves with the scan (before: two seeds, now: one):
  cardboard box 0.91 and 0.90 → 0.92, teal box 0.92 and 0.89 → 0.89, purple block 0.89 and 0.89 → 0.81.
  - The block's drop is that reference's error, a rim of 1-2 px on an object 33 px wide. Against its outline drawn by
    hand, in one median picture and one raw frame per Femto, it rose from 0.75-0.78 to 0.89-0.92 (from 0.79-0.82 to
    0.85-0.91 when its contact shadow counts as block).
  - None of the arm camera's 48 frames could be matched there, so the scan is built without them. That took the table's
    grey off the block's top and mended the cardboard box's torn corner. A stretch of cable that only the arm camera saw
    is gone from the table.
- Build time on 2026-12-20: 215–217 s → 176–182 s, on the RTX 4060 laptop, two runs each in turn.

**10. Limits.**
- **The pair is good to about 1°, not better.** The check on the depth clouds hardly sees a wrong turn or slide along
  the table: 3° changes it by 0.4 mm.
- **The arm correction cannot tell a moved object from an arm error** when all its matches lie on one object. On
  2026-12-20, 96 % of them lie on one book's cover. The build then says so in its log and in the manifest.
- **The numbers come mainly from one scene,** 2026-12-20. Its fixed outlines were also used to choose between ideas for
  the books, so its scores are not an independent test. The build never reads the outlines.
- **The "held out" arm views are no longer held out from the hull.** They now help to shape it. The choice between shape
  and hull is judged on the two Femtos, whose masks also made both.
- **The middle book is limited by its masks.** The right camera sees only strips of it, and SAM leaves out about a fifth
  of them. With perfect masks the same fit reaches 0.89.
- **Where no camera looks, the hull is lumpy,** and the shapes' edges come out rounder than the real ones. (Since
  amendment 10 the T and the ball are built from solids instead of a hull.)

**11. Tried and left out: the arm camera's pictures as bridges between the two Femtos.** The pair passed the board check
in 15 of 30 varied runs instead of 5, but the default run failed it (1.22°). The gain was about 0.1°, on the only scene
that can show it, for 336 lines.

## Amendment 10 (2026-12-25): true sizes and forms, measured in millimetres, and cleaner paint

The user's priority for the scan is accurate shapes, then paint. After amendment 9 the objects matched the pictures'
outlines, but not their real sizes: the same teal box was 125, 139 and 143 mm long in three scans, and the white T was
twice too thick. This amendment changes the build (`robot/recon/`) for that. The scan file's format, the delivery, the
calibration and the headset stay as they are.

Recordings only; nothing ran on the robot or the headset. Spike numbers, not in `results/`, so not citable.

**1. Shapes are measured in millimetres against reference models (`meshcheck.py`, `docs/metrics.md` §12).**
- **Why the outline score was not enough.** It hardly sees thickness. A T 21 mm thick scored 0.956 in its worst view on
  2026-12-20; the true T, 10 mm thick and at its true place, scores 0.949. The better T of item 4 scores 0.932, and the
  ball with pegs fell from 0.912 to 0.897 (true shape: 0.913), although both are now right in millimetres. So did the
  purple cube of 2026-12-03, from 0.932 to 0.921, while its longest edge went from 40.5 to 33.4 mm. All other objects
  score the same or better.
- **The references** are unions of simple solids made from the pictures alone, never from a build. They and the limits
  were frozen before any new build was measured. They are not in the repo. In mm:

  | Object | Reference | Uncertainty |
  |---|---|---|
  | Teal box | 136.2 x 76.0 x 27.1 | 2.0 / 2.5 / 1.0 |
  | White T | 49.9 x 49.7 x 10.3 | 1.5 / 1.5 / 0.8 |
  | Ball with pegs | ball 36.9 between its flats, 76.9 from peg tip to peg tip | 1.6 / 1.0 |
  | Purple cube | 33.3 | 1.5 |
  | Cardboard box | 217.5 x 213 x 67 | about 6, its left end is hidden |
  | Top and middle book | 219.4 x 150.2 x 30 | 2.5 / 3 / 1.5 |
  | Bottom book | 222 x 150.7 x 20.5 | 3 / 4 / 2 |

- **Limits:** each edge within 3 mm (cardboard box: 9 / 10 / 7 mm, its uncertainty added). After the best rigid move,
  the seen surface within 2 mm at the median and 5 mm at the 95th percentile.

**2. The last size of a box comes from the fixed cameras' outlines, not from depth (`true_size` in `heldout.py`).**
- **Cause.** The Femtos' depth reads 5 to 16 mm behind the surface of plastic, and it pulled the fitted size with it.
- **How.** After the kind of shape is chosen, a box is refined once more on the two Femtos' masks alone. Its base may
  leave its support, and each camera's outline may shift by some pixels, both at a cost. This keeps errors of the
  cameras' poses out of the size. The box itself stays on what it stands on.
- **The outlines also decide which kind of box it is** where the fit leaves that open. A box can have its large rounding
  round its upright axis or, lying on its side, round a level one. Where the depth reads behind both, the two fit
  equally well, and the wrong one has the wrong size too: from the still recording of 2026-12-20 alone, which is what a
  re-scan sees, the teal box came out 126 mm long for 136. When the fit's two losses are within 0.008, both kinds are
  fitted to the outlines down to the very minimum. The other kind is taken when it is better by 0.004 and its size
  passes the checks below. The box is now 136 mm long there, from each of six random starts.
- **An edge the outlines hold only weakly,** as on a large box, is measured again from 10 mm too long and from 10 mm too
  short. Both must end within 4 mm of each other.
- **A box that leans** (`tilt_box`) is also measured standing upright. It stands up for good only when that fits
  the outlines better than leaning, and to a pixel: a wrong size often looked like a lean.
- **When it changes nothing** (the build log says why):
  - the shape is no box, or the two cameras do not both have its mask, or see it from less than 20° apart;
  - the mean IoU gains less than 0.003, or one view loses that much;
  - the outlines had to be shifted further than they came closer: then the shift is the finding, not the size;
  - an edge would change by more than 16 mm, or the base leave its support by more than 8 mm: that is another error,
    such as a turned camera;
  - an edge could be 4 mm longer or shorter for less than 0.004 IoU and is not found again as above.
- **Result on made-up boxes** of known size, seen by cameras up to 2° off, each set drawn after the rules were written
  down. Largest edge error:
  - 48 boxes, the size step: mean 5.1 mm without it, 3.4 mm with it. Within 3 mm: 18 boxes, then 28. One got worse by
    more than 1 mm; with the step's first version, which had no rule for shifts, eight did.
  - 24 more, the same step as merged: median 4.9 → 2.7 mm, nine in ten under 12.2 → 5.6 mm. Within 3 mm: 8 boxes, then
    14.
  - 48 more, half of them well hidden in one camera, the choice of the kind added: mean 5.6 → 5.4 mm. The kind changed
    on two boxes, both times to the right one, and one box got 1.6 mm worse. On an earlier 24 boxes the choice changed
    no kind, so the test it was meant to pass there (the right kind more often) failed.
- **Known limit:** a shadow that the mask takes for the object gives a wrong size.

**3. A box's own straight edges in the pictures tell its size where the outlines do not (`creases.py`).**
- **Cause.** An outline is a pixel or two too wide, 1 to 2 mm. The purple cube of 2026-12-03, 33 mm, came out 40 mm
  long. And when a camera stands turned, as the right one did on 2026-12-15, no box fits both outlines.
- **How.** The creases between the faces a Femto sees, and the straight sides of its outline, are looked for in its
  picture near the place where the box has them, in three rounds of 4, 2.5 and 1.5 mm. The box is fitted to these lines.
  Each camera may be shifted and turned by about a degree, at a cost. Where no side was read, the mask's border counts a
  little. Edges at the foot are left out (the picture has the shadow's edge there), and so is an edge with a second line
  nearly as strong beside it, such as print or a flap.
- **It starts** from the size of item 2, taken or not, except for a box that still leans.
- **Its size counts** when at least four creases are read, and half of those in view; every edge is known to 2.5 mm (one
  standard deviation); lines and outlines then miss by one pixel at most; and no edge changes by more than 16 mm. An
  error while reading them is logged and leaves the size of item 2.
- **Result.** The cube: 33.4 x 32.3 x 33.4 mm. The teal box now has one size on all three days, within 2 mm. The
  cardboard box and the stack of 2026-12-15 are refused: too little of their edges is read.
- **Made-up boxes,** the cameras turned by up to 2°. Largest edge error, mean:

  | Boxes | As fitted | Item 2 | Items 2 and 3 |
  |---|---|---|---|
  | 96 of earlier draws | 5.5 mm | 3.4 mm | 2.4 mm |
  | 24 fresh ones, half of them strongly rounded, lit as in the lab | not measured | 3.3 mm | 2.5 mm |

  Of the fresh ones, none ended more than 1 mm worse than item 2 leaves it.
- **Known limits:**
  - A printed line or a frame 2 to 6 mm beside an edge can be taken for the edge. A rule against it was tried and left
    out: it cost real boxes good edges.
  - On a very round box the light moves the line. One made-up box went from 1.8 to 7.8 mm off.
  - A mask 2 to 3 pixels too wide all round still makes the cube 11 to 15 mm too long.
- **Time:** together with item 2, 1 to 5 s a box (item 7).

**4. An object that is no single box is built from rounded boxes and balls (`solids.py`).**
- **Cause.** Such an object kept its visual hull. Two cameras about 90° apart cannot carve a hull thin: even perfect
  outlines leave the T 25.6 mm thick.
- **How.** The inside of the hull is shared among up to six solids in eight ways. All are fitted together to the masks
  and the depth, and solids are left out or joined while that pays. The least sum of outline error and number of free
  sizes wins. Each arm-camera frame may move a little, and all of them together weigh no more than one Femto.
- **The hull stays** when:
  - one box would do;
  - the union is not one piece, or ends more than 4 mm from its support;
  - a size is not held by the outlines;
  - a view that was left out fits worse than with the hull, or its depth does by more than 0.25 mm;
  - a patch thicker than 4.5 mm, or a rim of more than 0.6 mm, is left between the union and a Femto's mask.

  The manifest's `solids` entry of the part says why.
- **With fewer than four outlines,** as always in a re-scan, which has no arm camera, no view can be left out for a
  check. The search is then made from eight random starts side by side. The best result is taken only where no other
  one that fits about as well (score within 0.1) lies more than 3 mm from it: what two pictures do not hold differs
  there. The limits on patch and rim stay, and a result with a solid at the least thickness allowed (2.4 mm) counts for
  nothing.
- **An object with a dented outline goes to the solids first,** and to the box fit only when they are refused: every
  shape that fit knows is convex. A dent is background that a Femto saw inside the convex hull of the outline, at least
  20 % of the outline. The T has 23-26 %, the ball with pegs 41-75 %, every convex object in the scans at most 12 %. A
  box whose mask had a fault of that size in one Femto (a bite, a hole or a stray strip; 29 made-up cases, 17 of them
  with the arm camera's outlines) was refused by the solids every time and got its box fit.
- **Where the solids run.** In a warm server as many dented objects as it has fit workers are searched there, while the
  build fits the others; the rest follow in the build itself. The result does not depend on the order or on who runs it.
- **Result on 2026-12-20:** T 50.4 x 50.2 x 10.8 mm (it was 56.3 x 54.3 x 21.2); ball 37.0 mm (it was 40.3). Both were
  taken in all three random starts of the final code: the T 49.9 to 50.9 mm long and 10.3 to 10.8 mm thick, the ball
  37.0 to 37.2 mm. The ball with its pegs stands up to 2.1 mm too low.
- **Result from its still recording alone,** which is what a re-scan sees, over six random starts: the T was taken in
  all six, 49.4 to 50.3 x 49.8 to 51.1 x 10.6 to 11.5 mm (it was 64.3 x 53.7 x 21.9). The ball with its pegs was taken
  in four, 36.5 mm each time (it was 55.9). In the other two the best result was right as well, but another one that
  fitted about as well lay 5.5 and 3.8 mm from it, so the hull stayed.
- **Blind test** on made-up objects of known shape, 24 a run, with the second run's seed written down before.
  - First version: 10 taken, 5 of them right and 5 wrong, 14 refused. Of the wrong ones two were not made of boxes and
    balls (4.7 and 5.3 mm off in one size), two had lost a small box, and one had a box floating above another.
  - With the thickness, rim and one-piece checks: 8 taken, 7 right and 1 wrong, 16 refused. The wrong one lost a small
    ball under the object and is 5.7 mm short there, but still nearer the truth than its hull (surface 1.0 / 1.2 mm
    against 2.0 / 6.8 mm, median / 95 %). None of the refused ones would have been right, in either run.
- **Blind test with two pictures,** 24 fresh objects a run. Nothing taken was further from the truth than its hull.
  - Eight starts: 4 taken, 3 right and 1 wrong (it lost an end); 20 refused, 3 of which would have been right.
  - Results of the least thickness not counted: 5 taken, 3 right and 2 wrong (one 6.1 mm too tall, one 12 mm too long at
    one end); 19 refused, again 3 of which would have been right.
- **Time:** 4 s an object in a re-scan, 6 to 9 s in a full scan, most of it beside the other objects' fits (item 7).

**5. Paint (`texture.py`).** No mesh changes through any of this.
- **Each picture where it is sharp.** A Femto's picture now counts 3.0 times an arm-camera frame's, not 1.4: the arm
  camera is nearer, but coarser and less surely placed. A hole in a Femto's mask, such as a label, is painted where that
  camera's depth agrees with the shape to 25 mm.
- **Sides nobody saw are plain.** An object with 60 % of its seen paint near one colour takes that colour there (teal
  box, cube, cardboard box). Otherwise each row takes its most common seen colour (books); before, a label ran round the
  box as a stripe. On a union a texel takes the middle colour of the nearest seen ones facing its way.
- **A side seen too flat is not seen.** A picture paints an object's side only from more than 10° above its plane, and
  the arm camera paints none that all pictures together see less than a quarter of. Before, a strip along the edge of
  the teal box's hidden side was painted from a grazing view, and its colours spread over the whole side.
- **Arm-camera paint that its gain takes past white** no longer paints an object. It left white patches on the top book.
- **No object colours on the table.** Within 30 mm of an object the arm camera no longer paints the table. Dark specks
  near the objects on 2026-12-20: 70 → 3 mm². Specks further away stay (236 mm²).
- **White tape stays white.** The rule that makes the table matte had greyed it. Brightness of 255, on 2026-12-20, 12-15
  and 12-03: 111 → 239, 146 → 236 and 172 → 236 (in the pictures 234, 225 and 245). Very small or soft marks stay grey.
  (Since amendment 22, item 10, the table's detail is taken picture by picture and stays down to 2 %.)
- **No step where two cameras' paint meets (`level_seams`).** The step is measured where both see the surface and faded
  out over 15 mm. It does nothing where they share no texel or differ by more than a quarter of the full scale. Steps,
  of 255: cardboard box 14.7 → 1.8, teal box 18.8 → 2.9, T 19 → 6.
- **Own colour on 2026-12-20:** teal box 91.5 % (goal 86 %; its label and print count as foreign), ball 95.3 % (goal
  95 %), T 91.7 % (goal 92 %: missed by 0.3). Foreign colour on the three books together: 0.7 % (it was 0.6; goal at
  most 1).

**6. A pale colour in bright light keeps its name (`naming.py`).** The teal box of 2026-12-03 was called "white flat
box": its median colour (208, 247, 240) has a saturation of only 0.16. White, grey and black now also need the three
channels to lie close together. All other names in the scans stayed.

**7. Before and after,** in mm, from the final code. One build a scene, random start 0. Surface: seen sides, scan to
reference after the best move, median / 95 %.

| Scene | Object | Size before | Size after | Reference | Surface before | Surface after |
|---|---|---|---|---|---|---|
| 12-20 | Teal box | 124.7 x 74.6 x 27.7 | 133.8 x 74.8 x 28.0 | 136.2 x 76.0 x 27.1 | 0.3 / 5.7 | 0.4 / 1.2 |
| | White T | 56.3 x 54.3 x 21.2 | 50.4 x 50.2 x 10.8 | 49.9 x 49.7 x 10.3 | 1.6 / 4.4 | 0.2 / 1.0 |
| | Ball; width x height with its pegs | 40.3; 59.6 x 61.2 | 37.0; 58.5 x 58.6 | 36.9; 60.3 x 60.3 | 1.2 / 4.6 | 0.1 / 0.4 |
| | Top book | 219.7 x 148.5 x 31.1 | the same | 219.4 x 150.2 x 30 | 0.5 / 3.1 | the same |
| | Middle book | 216.4 x 145.9 x 30.0 | the same (missed) | 219.4 x 150.2 x 30 | 0.3 / 1.6 | the same |
| | Bottom book | 220.9 x 148.7 x 23.4 | the same | 222 x 150.7 x 20.5 | 1.4 / 3.0 | the same |
| 12-15 | Teal box | 143.0 x 76.5 x 24.2 | 134.1 x 76.0 x 26.2 | 136.2 x 76.0 x 27.1 | 1.5 / 4.2 | 0.4 / 1.1 |
| 12-03 | Teal box | 138.9 x 83.3 x 29.5 | 133.8 x 75.2 x 27.7 | 136.2 x 76.0 x 27.1 | 1.1 / 3.6 | 0.3 / 1.2 |
| | Cardboard box | 199.0 x 238.6 x 75.8 | 209.5 x 208.8 x 71.2 | 217.5 x 213 x 67 | 4.3 / 12.2 | 2.0 / 4.1 |
| | Purple cube | 34.1 x 40.5 x 31.6 | 33.4 x 32.3 x 33.4 | 33.3 | 0.9 / 3.5 | 0.1 / 0.7 |
| 12-20, its still alone, as in a re-scan | Teal box | 124.2 x 71.3 x 28.1 | 135.9 x 76.2 x 29.0 | 136.2 x 76.0 x 27.1 | 0.5 / 6.0 | 0.7 / 0.9 |
| | White T | 64.3 x 53.7 x 21.9 | 50.3 x 50.8 x 11.1 | 49.9 x 49.7 x 10.3 | 2.0 / 5.4 | 0.4 / 0.8 |
| | Ball; width x height with its pegs | 55.9; 60.3 x 61.1 | 36.5; 59.1 x 59.1 | 36.9; 60.3 x 60.3 | 1.5 / 8.1 | 0.2 / 0.4 |
| 12-15, the still and the whole scan | Teal box | 143.1 x 77.5 x 24.0 | 133.5 x 76.7 x 28.7 | 136.2 x 76.0 x 27.1 | 1.6 / 4.5 | 0.8 / 1.4 |
| | Ball; width x height with its pegs | 55.9; 62.3 x 52.8 | the same (missed) | 36.9; 60.3 x 60.3 | 3.0 / 12.4 | the same |

**Build time** on the 5090 in seconds, medians, the code before and after this amendment in turns (2026-12-26). Nobody
else used the GPU, except in one of the three rounds of the 12-15 re-scan, which is not the median:

| | 12-20 | 12-15, still and whole scan | 12-03 |
|---|---|---|---|
| Full scan the robot's way: a new server, two fit workers (2 rounds) | 47.4 → 41.3 | 34.7 → 40.0 | not measured |
| Full scan, a new server with one fit worker (1 round) | 46.4 → 49.1 | 37.5 → 41.1 | not measured |
| Full scan from the command line, without a server (1 build each) | 46.6 → 55.6 | 40.3 → 49.7 | 44.7 → 52.6 |
| Re-scan from the still alone, the session's server, one fit worker (3 rounds) | 21.2 → 21.5 | 18.7 → 20.0 | not measured |

- **What costs:** the size of a box (items 2 and 3), 1 s for a small one, 2 s for the teal box with 17 outlines, 5 s for
  the stack of 2026-12-15, where it changes nothing; and the solids, 4 to 9 s an object.
- **What saves:** a dented object no longer gets a box fit that is then thrown away (about 5 s each), and the fit
  workers of a warm server search the solids while the build fits the other objects. Without a server all of it runs one
  after the other.

**8. What is still wrong.**
- **The middle book is 4.3 mm too narrow** and 3.0 mm short (2.2 to 3.4 mm over three random starts), and its worst
  outline stays at 0.84, under the gate of 0.85. The segmenter leaves its dark lower board out of the mask (about 2 mm),
  and its round spine is drawn with sharp edges (about 2 mm).
- **The bottom book is 2.9 mm too thick:** its foot is held on the table.
- **2026-12-15: the three books are one part,** because they lie almost parallel (amendment 9, item 5). It stands about
  15 mm to the side, mostly from the 2° between that day's cameras; the masks also leave out the black spines.
- **2026-12-15: the ball and the T are painted flat on the books.** The arm stands in front of both in the left Femto.
  In the right one, only 172 of 334 and 72 of 171 depth pixels hold a value. The disk, about 4 mm thick, is painted on
  the table. The cup stands outside the workspace and stays measured surface.
- **A re-scan often keeps the rough hull of an object that is no single box.** Two pictures hold less, and the check of
  item 4 refuses more shapes than it would have to: on the still of 2026-12-20 the ball with its pegs in two of six
  random starts. From the still and the whole scan of 2026-12-15 the ball keeps its hull (55.9 mm for 36.9): the arm
  camera's frames are left out that day.
- **The kind of a box stays wrong where the outlines cannot tell:** on 18 of the 48 made-up boxes of item 2.
- **The teal box comes out about 2 mm short on all three days,** within the limit. Whether that is the method or the
  reference (uncertain by 2 mm) only a ruler can tell.
- **Places on 2026-12-03 can only be judged to 14 mm (cardboard box), 8 mm (teal box) and 2.4 mm (cube),** the
  references' own uncertainty that day.
- **Boxes stand on their support, not where the outlines want them.** Those ask for 3.8 mm lower on 2026-12-20 and 7.7
  mm on 2026-12-15, which costs 0.02-0.03 of outline score.
- **The cameras' poses depend on the random start.** On 2026-12-20 one of three starts puts the two Femtos 1.1° apart at
  two of the three places where the board lay, over that check's limit of 1°; the other two starts stay under 0.9°. The
  code before this amendment does the same, its poses are equal byte for byte. The sizes hold (within 1 mm between the
  starts, the pegs' span within 3 mm), but the ball's outline falls from 0.90 to 0.87.
- **A scan with large boxes takes longer than before,** the whole one of 2026-12-15 by 5.3 s the robot's way; the aim
  was 4 s. About 3 s of that go into finding out which kind of box the stack is, which idle fit workers could do
  meanwhile.
- **The numbers come from the scenes the build was developed on.** Only the made-up objects of items 2 to 4 are
  independent.

**9. Tried and left out.**
- **Carving the hull with distances instead of votes:** 25.6 mm for the 10.3 mm T, even with perfect outlines.
- **Choosing the segmenter's surest mask for the cube:** its mask improved (IoU 0.929 → 0.965), but the cube stayed 40
  mm long and the cardboard box got about 1 mm worse.
- **Reading the outline from the picture at sub-pixel:** the cube's worst edge over six starts went from 8.4 to 4.6 mm
  off, not to 3. Item 3 reads the creases between the faces as well, and lets the cameras turn.
- **Aligning the two Femtos on the objects:** four ways, all of which would make 2026-12-03 worse. The pose error of
  2026-12-20, 0.5°, moves a size by 1 mm at most.
- **Keeping what stands in front of the robot:** harmless, but it gave the ball and the T of 2026-12-15 no part, for the
  missing depth of item 8.
- **Painting 2026-12-03's hidden cable from the arm camera:** the pictures fit to 1.8 mm, but one seam jumps by 18 mm
  (limit about 10).
- **Not trying the other kind of box where the fitted one is far off:** it saves a second in a re-scan, but it would
  have lost the right kind on one of 120 made-up boxes.
- **The middle book:** seven ways without a gain. Edges rounded by 4 mm repair most sizes, but take the top book's
  surface from 3.1 to 4.3 mm.


## Amendment 11 (2026-12-26): wires as round tubes, from the colour pictures

The user asked for the scene's wires, and whether the depth maps were not precise enough to detect them. They are not, for
most wires, and until now a cable was smeared paint on the table, broken off, and doubled where it stands off it. This
amendment adds a step to the build (`robot/recon/`) that finds cables in the colour pictures and puts them into the scan as
round tubes. The scan file's format, the objects, the calibration and the headset stay as they are; `--no-wires` builds the
scan as before.

Since amendment 16 every wire that a camera shows gets a tube, also in a re-scan, and items 3 to 5 work differently.

Recordings only; nothing ran on the robot or the headset. Spike numbers, not in `results/`, so not citable.

**1. No depth camera sees most of the wires.** A black cable of about 5 mm on the table, 2026-12-03: the right Femto Bolt, 75
cm away, measures the table there as if it were empty (80 frames averaged, error 0.2 mm); the arm camera, 26 cm away, at
most 0.4 mm of height. In colour the same cable is 5 px wide in the Femto and 12 to 13 px in the arm camera. Depth has a
light wire in the air, 8.5 mm wide for 5.6. So path and thickness come from the colour pictures alone.

**2. The step works beside the fit (`wirestep.py`).** It is a process of its own, started with the build and given its pictures
and poses when the objects are found. The build waits for the fit anyway, and that machine has cores to spare. Whatever goes
wrong in it costs the scan its wires, never the scan: the build then warns and goes on.

**3. Lines in each picture (`wirelines.py`).** A wire is a strip darker, brighter or of another colour than BOTH its sides.
- Strips of about 2 to 15 px are found at three widths and linked over crossings, glints and lost pixels where their ends look
  at each other. Cuts across each line then give its middle to a fraction of a pixel, its width and its colour. The bright
  line along a glossy cable belongs to it, and so do the thin dark rim beyond that glint and the lit and the shaded side of a
  coloured one. (Without the rim 2026-12-03's cable was 3.6 mm thick instead of 4.4.)
- It doesn't know what a wire is. Shadows, the table's seams, tape edges and print are strips too; item 5 tells them apart.
- Looked at: the space 0.2 m high over the table, without the robot and without the objects' outlines.

**4. The arm camera's pictures are first laid on each other by their lines (`wirelay.py`), where their poses are too bad.** On
2026-12-20 they are 30 to 50 mm off along the table, each its own way, and a cable that lies there is as many parallel lines.
(Since amendment 16 `armplace.py` places them, and `wirelay.py` is gone.)
- What lies on the table keeps its shape from picture to picture. Each picture is shifted and turned along the table until its
  lines run where six others (at most half of them) have theirs. Groups of three were not enough: they kept a second copy of
  the same cable beside the first. Then all are moved together until the lines they share run on the fixed cameras' pictures,
  counting only what those cameras' depth shows as bare table: what stands in the air has no place on it.
- **When it does nothing:** the poses are good enough if 40 % of the lines lie on those of two other pictures, after what lies
  there by chance is taken off (2026-12-03: 79 %, 2026-12-20: 20 %).
- **When it refuses:** the six best places are looked at closely, and the next best one, 12 mm or more away, fits the fixed
  cameras' pictures at least 80 % as well as the best. The arm's pictures then count for nothing, because their common error
  is as large. So they do when fewer than three of them show lines on the table: nobody can tell then who is right.
- `armfix.py` (amendment 9) corrects the same pictures for the objects by one common error of the joints. That is not enough
  here: each picture keeps about 10 mm of its own.

**5. The curves (`wires.py`).** One curve per wire, in all pictures at once.
- **Heights.** Every point of a line in one picture lies somewhere on its ray. A height between 1 mm and 15 cm is chosen for
  each, smooth along the line, at which the other pictures have a line of that colour and direction too: the other fixed
  camera, and the best 70 % of the 14 arm pictures that show most of it. Only what the other fixed camera or two arm pictures
  confirm is kept. What no fixed camera shows starts from the arm picture that shows most of it.
- **One fit** then moves the curves (cubic splines, a control point every 17.5 mm) and the arm camera's poses until every line
  runs through its curve. Distances count across a line only. A wire is never below the table, and lies on it unless its lines
  say otherwise. Only curves that a fixed camera sees move the poses.
- **Joined:** pieces in one place (7 mm), and ends that look at each other within 4 cm, if colour and width agree.
- **Seams:** what runs straight for 20 cm at the table's height in one picture and is there in others too. They hold the poses
  and are then left out, in every picture, with a second straight line less than 6 mm beside them.
- **No wire:** thinner than 3 mm (print, pen lines and the dark rims of flat things look 1.5 to 2.9 mm thick); shorter than
  8 cm; lying with no table beside it (a line on a page or on tape); a shadow (along the table beside a standing wire, for one
  direction of light). A curve that turns back on itself is cut there.
- **Chance:** enough lines in enough pictures always meet somewhere. So 40 % of the arm's pictures that look at a curve must
  show it, 60 % where there is print about. And a curve is refused that is more than a quarter longer than its lines (the fit
  stretched it from one wire to another), or that comes down to the table nowhere (nothing there would hold it).
- **A pattern** (a cloth, a grid: more than 150,000 line points or 600 control points) ends the step at once, without wires.
- **Classes:** *measured* where pictures from directions at least 12 degrees apart show it, one of them a fixed camera's, or
  three arm pictures. *Completed*: a gap of up to 4 cm. *Assumed*: seen from one direction only, unsure by more than 3 mm
  along the table, or seen by the two fixed cameras alone where a line could belong to either of two wires; it lies on the
  table then. A height nobody can tell is laid on the table when the wire's sure parts are under 25 mm, and left out when they
  are not.

**6. In the scan (`wirestep.py`).**
- One part, `wires`, of kind `wire`: tubes with ten sides, a ring every 6 mm, closed ends, and a small texture of its own, so
  that no other part's texture moves. The scan is drawn unlit, so the texture carries the shade that makes a tube round.
  Classes per vertex as everywhere: measured, completed, assumed.
- **The paint behind a wire goes.** In every camera's picture the pixels that show a wire with a tube no longer paint the table
  or anything behind it, so its flat picture and its doubles are gone; another camera paints that place, or the fill does. Where
  no tube stands, the paint stays as it was.
- What the depth cameras did see of a wire (slivers of mesh within 4 mm of a tube) goes too: the tube stands there.
- The objects' meshes stay as they are, vertex for vertex.

**7. What came out.** Measured with `docs/metrics.md` §12, Wires, against lines traced by eye before any result existed. Median
/ 95 %; the limits were set before the first result.

| | 2026-12-03 | 2026-12-20 | Limit |
|---|---|---|---|
| Tubes | one, 585 mm | two, 351 and 191 mm | |
| Of these measured / completed / assumed | 407 / 12 / 165 mm | 414 / 35 / 94 mm | |
| Thickness; read in the pictures | 4.4 mm; 4.4 to 4.7 | 3.7 mm; 3.8 to 4.0 | within 1 mm |
| Middle line over the table | 2 to 14 mm | 2 to 3 mm, it lies | lying: one radius, within 2 mm |
| Beside the wire, left Femto's picture | hidden by the robot | 0.5 / 0.9 px | 1.5 / 4 px |
| Beside the wire, right Femto's picture | 0.7 / 1.3 px | 7.8 / 9.6 px: missed | 1.5 / 4 px |
| Beside the wire in 8 arm pictures the build does not use, each shifted once | 0.2-1.7 / 0.6-9.1 mm: 6 and 4 of the 8 are within | 0.4-2.4 / 2.8-19 mm: 4 and 1 of the 8 are within | 1.5 / 4 mm |
| Two halves of the arm's pictures apart | 0.7 / 4.3 mm | 0.4 / 1.9 mm where both have it: 210 mm, 335 mm | 2 / 5 mm |
| Covered, of what two directions see | 100 % | 62 % of the lying cable | 90 %; aim 70 % |
| Tube without a wire in the Femtos' pictures | none | none | 20 mm |
| Added to the scan | 57 kB, 1,980 triangles | 53 kB, 1,860 triangles | 500 kB, 30,000 |

- **2026-12-03:** the one black cable of that table, from beside the robot to behind the white column. Its last piece, which
  rises to the robot's plug, is missing.
- **2026-12-20:** only the thin black cable that lies on the table. A gap of 4 cm stays open where it crosses the table's seam.
- **No tube:** the whole scan of 2026-12-15, 2026-12-18, and the two re-scans. These scans are the same as without the step.
- **A re-scan has no tubes.** It has only the Femtos' two pictures, and those hardly share a piece of a cable. The wires are
  flat paint again after it, until the next full scan.
- **The objects** are the same in every scan, vertex for vertex, with the step and without it.
- **Built again with other random starts,** which move the Femtos' places and the objects' outlines a little (whole builds;
  a start is an option of the build, 0 unless told otherwise):
  - 2026-12-03, three starts: the cable came out every time, 585 to 590 mm long, 0.7 / 1.3 px beside the wire.
  - 2026-12-20, six starts: 542, 0, 417, 317, 560 and 553 mm, always beside the wire by less than 0.6 / 1.3 px in the left
    Femto's picture. In the second the step refused its own placing of the arm's pictures (item 4: 0.12 m fitted elsewhere,
    0.15 m at the best place), and the cable stayed paint. The gap at the seam was closed twice.
  - No build had a tube without a wire in the Femtos' pictures.
- **Shaken a little** in front of the step (the lines moved, some left out, the Femtos' places changed; nine runs each): both
  cables came out in all nine. With only one of the three shaken, 2026-12-20's came out in 26 of 27 runs. No run had a wrong
  tube.
- **Seen blind** by a reader who knew nothing of the work, real pictures beside both scans: the one with tubes, on both days.

**8. Time.** Seconds on the 5090, medians, without the step (`--no-wires`) and with it in turns, no other build of ours
beside them (2026-12-26):

| | 12-20 | 12-15 | Limit |
|---|---|---|---|
| Full scan the robot's way: a new server, two fit workers (2 rounds) | 41.1 → 41.8 | 39.9 → 40.3 | 3 more |
| Re-scan from the still alone, the session's server, one fit worker (3 rounds) | 21.3 → 21.5 | 19.8 → 19.9 | 1.5 more |
| Full scan from the command line, without a server (2 builds each, before amendment 10 was merged) | 63.5 → 64.0 | not measured | 3 more |

- **The build waits for nothing there.** The curves are ready 5 to 6 s after the objects are found (3 s on 2026-12-03, half a
  second in a re-scan), and the objects' fits beside them take 20 to 24 s (10 s). They take 0.4 s longer than without the
  step (0.1 s): the rest of the difference is the paint and the larger file.
- **Where the fits are shorter than the step, the build waits for the rest.** 2026-12-18 has one thing to fit, in about 3 s, and
  the curves take 6 s although no wire comes out: 2.3 s of waiting, more than the 1 s meant for a scene without wires (19.9 s
  without the step, 23.0 s with it: one build each from the command line, partly side by side). Looking for the lines before
  the objects are found would save a second or two of it; not done.

**9. Limits.**
- **Two kinds of sight.** A height is measured where a fixed camera and the arm camera see the wire. Where the arm camera alone
  sees it, the path is right, but the heights and the arm's common pose error can't be told apart: the wire is laid on the
  table there, *assumed*. From the arm camera alone, 2026-12-03's cable stood 7 px beside its line in the right Femto's
  picture.
- **Whether 2026-12-20's cable comes out hangs on little:** the fixed cameras' pictures share only 15 to 18 cm of line with
  the arm's there, and the next best place fits up to four fifths as well. With other random starts one build in six had no
  tube (item 7). Where the arm's poses are good enough (2026-12-03), nothing has to be placed.
- **2026-12-20's cable stands about 8 mm beside its place at its far end:** there the right Femto shows too little of it to
  hold the arm's pictures, which move as one block. Its form is right.
- **Not solved:** 2026-12-20's standing loops, its blue bundle and the tangle by the power strip stay flat paint. The two
  Femtos don't see the same pieces of them, and the arm's poses are right only for what lies on the table. Their depth doesn't
  help either: inside the scan's space 38 mm of one blue wire have a depth of their own. The left Femto's depth picture ends
  before the bundle, and in the right one's the bundle is one body. (Amendment 14 corrects this: the 38 mm came from the
  step's own conditions, not from the depth, and the hanging blue wires are tubes now.)
- 2026-12-15's wires stay paint too. The place of its arm pictures can't be told (item 4: 0.56 m fitted at the best place,
  0.54 m elsewhere), and of the 2.4 m of wire that the left Femto sees over the table the right one sees 0.37 m, in pieces of
  3 to 12 cm.
- **3 to 16 mm.** Thinner wires stay paint. One close beside others, or close over its own shadow, comes out too thick
  (made-up tables: 9.4 mm for 5.4, 13.5 for 4).
- **White wires come out about a quarter too thin** (made-up tables: 5.7 mm for 8.0, 4.2 for 5.7). Their brightness runs
  out gently into the table's, and the edge is taken at 70 % of the largest contrast, which suits a black cable.
- A wire that comes down to the table nowhere inside the scan stays paint. So does one as bright as the table.
- What could still be taken for a wire: the rim of a low flat thing of the table's own colour, if it looks 3 mm thick or more.
- **Made-up tables drawn fresh and run once with the final code,** the only independent check: six without wires stay without
  a tube. On two with three and five wires, 1.15 m of tube in all, no tube stands where no wire is, and they lie 1.6 and 1.9
  mm beside the wires at the median (limit 1.5; 3.2 and 3.5 mm at 95 %, limit 5). But only 49 and 27 % of what two cameras
  see is covered, the thickness is 1.6 to 2.5 mm short (limit 1), and three wires side by side became one tube of 10 mm.
  Two earlier draws, and the first finished scan of 2026-12-20, had tubes without a wire; the last three rules of item 5's
  "No wire" and "Chance" were made stricter after them.
- Two cables less than 15 mm apart that only the two fixed cameras see can change places for a stretch, by up to 9.5 mm.

**10. Tried and left out.**
- For the pictures' place: twice as many arm pictures (no better: which lines are compared counts, not how many pictures);
  weighing the lines by contrast; moving the runner-up as carefully as the best before comparing them; laying the arm's whole
  picture of the table onto the fixed camera's by its grey values (likeness .11, wrong places); one common error of the wrist
  camera for all pictures (53 to 58 % agreement, not 68), a lag in time, and common errors with up to 27 unknowns.
- For the lines: colour channels weighted less than brightness (fewer false lines, but the blue wires went too).
- For the curves: a Femto's depth along its own line as the second sight (nothing long enough, item 9); cutting a wire's
  shadow out of the wire; a second width beside a shadow; unfolding a curve that runs back on itself (it is cut now); asking
  for a second arm picture wherever only one fixed camera sees a wire (the true wires lost more than the false ones); counting
  pictures for a curve in the air (it let one through; now it has to come down).
- Every rule left in these files was taken out once and stayed because something fell without it: on one of the two scenes
  with a cable or on made-up tables. Not all of them have a unit test. Whoever changes one of these needs the scenes: `SURE`,
  `SEARCH`, the best 70 % of the arm's pictures, two arm pictures at least, the last four rounds of the fit, that only curves
  a fixed camera sees move the poses, that lying is preferred, and that more than 3 mm of doubt means *assumed*.

## Amendment 12 (2026-12-26): books in their real sizes, what stands on them, what stands beside the workspace, and the re-scan's label

After amendment 10 the user named three things: "the middle book is 4 mm too narrow and the bottom one 3 mm too thick"; "15
December: the three books are still one block, the ball and the T are printed flat on the cover, and the cup is missing";
"the teal box's label is smeared and its yellow sticker is missing" after a re-scan. His order: accurate shapes first, paint
second, little more build time. All changes are in the build (`robot/recon/`) and are general rules: nothing in it knows
these books, this ball or this day. The scan file's format stays; the metadata has a new field for things outside the
workspace.

Recordings only; nothing ran on the robot or the headset. Spike numbers, not in `results/`, so not citable.

**1. A book's size comes from its own lines in the pictures (`boards.py`).**
- **Cause.** Size came from the masks. The segmenter leaves a book's dark lower board out, and depth is blurred at a border.
- **How.** From the side a hardcover book is a bright band of paper between two dark boards. The band's borders and the
  sides of every book's outline are read as lines in both fixed cameras' pictures, finer than a pixel. One fit of the whole
  pile takes all sizes from them; the cameras may shift and turn a little in it.
- **When not.** What too few lines hold stays as the masks have it. The answer is refused as a whole when no pages are seen,
  when the lines miss by more than 1 px, when a size would change by more than 12 mm (a thickness by more than 5), or when
  the boards are no hardcover's: 2.2 to 3.8 mm thick and 1.5 to 5 mm over the pages is one.

**2. Books piled parallel come apart by their pages (`piles.py`).**
- **Cause.** `stack.py` splits a pile where its levels are turned against each other. Parallel books have no such step.
- **How.** Tried only where `stack.py` finds nothing. The pile's side faces are laid flat in both pictures. Bars of pages,
  bright and colourless, one above the other with a narrow dark band between them, are books when their boards stick out
  past the pages at the outline. That tells them from a label, a strip of tape or a lid.
- **A wrong cut is worse than none.** Every joint needs its own evidence, and the bars must explain the whole height;
  otherwise the pile stays one block.
- **Made-up books** (`docs/metrics.md` §12): no wrong split in 510 made-up single books and things that are no pile, 160 of
  them with the cameras as badly apart as on 12-15. The price: of 120 parallel piles 92 stay one block and 24 get the right
  number of books; none gets too many. The books found in them are only roughly right: a median error of 1.9 / 3.1 / 1.8 mm
  (length / width / thickness). **With a seed nobody had used before the end one of 80 single things was
  cut wrongly,** a box with a lid (item 9).
- On 40 piles of turned books the median error of an edge went from 1.92 / 3.15 / 1.31 to 1.40 / 2.13 / 0.69 mm (length /
  width / thickness; 92 of 117 books found), with the unused seed from 2.38 / 3.29 / 1.43 to 1.90 / 2.80 / 1.16 mm (99 of
  109). Over all edges of all books found with that seed, turned and parallel, it is 1.8 mm.

**3. The two fixed cameras of 2026-12-15 stood 2.3° and 10 mm wrong to each other (`pair.py`, `level.py`).**
- **Cause.** `pair.py` compares the pictures through the depth, and on a glossy cover that depth is spoiled.
- **How.** Where the old way has too little evidence, a second one starts from the level tops that both cameras see. Each is
  laid flat at its measured height, and small patches of its print vote for one turn and one slide. One clear winner, or
  nothing. Tilt and height stay with the depth of the table. An answer the old way refused because the scene contradicts it
  stays refused.
- **Result.** At points picked by hand, which the build never reads, the miss fell from 17.6-17.8 px to 2.7-3.3 px and the
  turn from 2.32° to 0.66°. **9.8 mm of shift are left,** along the direction that only depth decides. They are the main
  reason for the wrong places of that day (item 8). The cameras of 12-20 and 12-03 are as before; 12-18 is still refused.
- It also closes a point of amendment 13: the panel of 12-15 is looked through at 0.0 % (was 27.9 %) in the full scan. In
  the re-scan it is still not drawn.

**4. The ball, the T and other things on a book** become parts where two pictures hold them.
- **An outline the other camera contradicts is asked for again (`twoviews.py`).** The segmenter had cut off the ball's upper
  pegs and taken in its reflection on the glossy cover. Now each outline is held against the other camera's, and where they
  contradict each other the segmenter is asked again with other boxes. A new outline counts only if both cameras agree on
  it.
- **Things that depth does not show are looked for in the pictures (`standing.py`).** The T is 10 mm thick and half hidden
  in one camera. Two outlines are a candidate when something standing up fills both and something flat would not: print and
  shadow are flat, and a reflection is at another place in each camera. It becomes a part only if solids fit both outlines
  (`solids.py`). Prints are taken out first, so that a row of equal ones is not read as one standing thing, and one top
  gets at most four such things.
- **One more start for the solids:** the largest ball that fits into the hull, with bars to its farthest points. It gives
  the ball its true body with all three seeds; before, with one.

**5. What stands on the table beside the workspace box is a part too (`outside.py`).** The "cup" is a roll of tape. It
stands outside the box, so no version of the scan had it. A cluster of depth on the table out there, 3 to 30 cm high and
wide, is outlined in the one picture that shows it and fitted with an upright round shape, hollow where depth shows
something lower inside its rim, or a box. What neither explains (outline to 0.8 px, depth to 5 mm), such as a dome or an
oval, stays measured surface, and the manifest gives the reason for each (`surroundings.outside`). The part carries
`outside_workspace`, and its back is assumed. The strip of table out there now has the table's tone.

**6. Paint (`build.py`).**
- **The re-scan's label.** The book's first mask held the face of the teal box standing on it. So the box's label got no
  paint, and the book got a strip of the box's colour. A fixed camera now paints an object from its sharp outline, without
  what stands on it.
- **No flat prints and no slivers.** What stood on a book and got no part left its picture on the cover and a thin steep
  scrap of its front standing there. A scrap without a body is no longer kept (`ON_TOP_BODY`), and that thing's pixels no
  longer paint the cover. The place is filled as cover and marked as assumed.
- **No grey strip at an object's foot.** The top book's dark lower board lay in no mask and was filled with one plain
  colour, which looked like a gap between two books. A strip up to 10 px wide between an object's mask and the mask of
  what it stands on now belongs to the upper one, where its shape is drawn and the depth agrees to 15 mm (`LAB_SEAM_PX`,
  `LAB_SEAM_M`). Not for a thing with a sharp outline: that ends at its foot, and in the strip past it the picture
  already mixes in the cover's colour, which stained the feet of the T and the teal box.

**7. The scene watch judged nothing (`watch_detect.py`).** It knew objects by a name they have not had since 2026-12-17. It
goes by their kind now. Its thresholds are still those of 2026-12-16 and too weak (item 9).

**A new step that fails costs only what it adds.** The scan goes on as before that step, with a WARNING in the log and in
the `warnings` of the manifest's scores and of `debug/build_summary.json` (`Build._optional`): a step skipped in silence
has cost a day before.

**8. Before and after,** scan minus reference in mm, the range over seeds 0-2. Uncertainty of the references: top and middle
book ±3 / 2.5 / 1.5 (width / length / thickness), bottom book ±4 / 3 / 2, the roll's sizes ±3 and its place ±5. Limits set
before any new build: 3 mm for a book, 1.5 for the bottom book's thickness.

| Scene | Object, reference | Before | After |
|---|---|---|---|
| 12-20, full scan | Top book, 150.2 x 219.4 x 30.0 | -1.0..-1.8 / +0.3..+1.0 / +0.7..+1.1 | +0.3..+1.2 / +0.7..+0.8 / +0.1..+0.2 |
| | Middle book, the same | -4.3..-4.4 / -2.2..-3.4 / 0..-0.1 | -0.3 / -1.8..-1.9 / -0.5..-0.6 |
| | Bottom book, 150.7 x 222.0 x 20.5 | -1.3..-2.0 / -0.7..-1.2 / +2.9..+3.0 | -1.5..-2.0 / -0.9..-1.2 / **+1.9..+2.0 (missed)** |
| 12-15, full scan | Top book | one block | +1.7..+1.9 / +1.1..+1.2 / +1.5..+1.6 |
| | Middle book | one block | **+3.9..+4.3 / +3.5..+3.6** / -0.3..-0.4 **(missed)** |
| | Bottom book | one block | +1.8..+2.2 / -1.1..-1.3 / **+1.8..+2.0 (missed)** |
| | Ball, 36.9 | 61 x 55 x 53, a hull with its pegs | 36.7..36.8 (its body) |
| | T, 49.9 x 49.7 x 10.3 | no part | 50.7..51.3 x 50.1..50.7 x 11.0..11.3 |
| | Roll, about 84 outer, 76 inner, 49 high | no part | 84.0..85.4, 75.0..75.2, 49.5..49.7 |
| 12-15, re-scan | Top book | one block | -0.6..-0.2 / +0.6..+0.9 / +0.2..+0.3 |
| | Middle book | one block | +0.6..+0.8 / **+3.9..+4.0 (missed)** / -1.0..-1.1 |
| | Bottom book | one block | +2.0..+2.3 / -0.5..-0.6 / **+1.7..+1.8 (missed)** |
| | Ball, T | printed on the cover | **missing:** no part and no print (item 9) |
| | Roll | no part | as in the full scan |

- The re-scan of 12-20 has the same sizes within 1 mm; its bottom book is 2.0 to 2.1 mm too thick (missed). Top and middle
  book are the same book twice, yet differ by 2.5 to 2.7 mm in length there and in the full scan (aim 2: missed).
- **In the full scan of 12-15 the books' own lines were refused** with all three seeds (a height known to 3.2 mm only). Those
  sizes are the pile step's, the middle book's 4 mm among them. In the re-scan the lines were taken.
- **Places on 12-15 are missed.** After one common move of the whole scene the middle book lies 12 mm and the top book
  10 mm from their reference places (themselves sure to 9 mm only), the roll 18 to 19 mm (limit 6; about 12 of it is the
  left camera's remaining pose error). The three books stand right to each other within 1 mm, but of the 15 distances
  between two objects 8 are more than 4 mm wrong, the worst, ball to top book, by 10.5 to 10.7 mm; angles are up to 2.7°
  off (limit 2).
- **The re-scan's label (12-20)** scores 0.99 against the picture, as in the full scan (before 0.40); its shift went from
  2.3 to 0.0 mm, the sticker from 0.04 to 0.96.
- **The teal box of 12-15** is 134.2..134.3 x 74.4..74.6 x 26.1..26.3 (before 133.5 x 76.7 x 28.7; reference 136.2 x 76.0 x
  27.1): nearer in length and height, further off in width.
- **Worse than before:** on 12-20 the bottom book's worst outline, 0.88-0.89 → 0.86-0.87, and the middle book's seen
  surface, 1.69 → 2.56 mm at 95 % (median 0.28 → 0.92); on 12-03 the cube has 1.8 % less paint
  and on 12-20 the ball 1.2 % (limit 1 %: both missed).

**Build time** on the build machine in seconds, nobody else on it, warm, medians of three (full scans: of two):

| | 12-20 | 12-15 |
|---|---|---|
| Re-scan | 21.2 → 22.5 | 19.9 → 19.8 |
| Full scan the robot's way | 41.2 → 43.5 | 40.1 → 37.0 |

**9. What is still wrong or open.**
- **The bottom book is about 2 mm too thick** on both days (limit 1.5: missed). The pictures say 22.5 to 23.7 mm, the
  reference 20.5 ±2. Only a ruler can settle it.
- **The middle book of 12-15 is 4 mm too long,** after a full scan also 4 mm too wide (limit 3: missed).
- **Places on 12-15 are 10 to 19 mm off** (limit 6: missed), item 8. The likely cause is the left camera's pose of that
  day, not the parts' own code.
- **Most parallel piles stay one block** where the pages are not clear in the pictures.
- **The ball and the T are missing in the re-scan of 12-15,** though the full scan has both right. The ball is what one
  notices first, because the right camera sees all of it. But the robot hides it from the left camera, and the surface
  the right one measures fits its outline to 24 % only (overlap; `LONE_FILL` asks for 50), so nothing gives its shape.
  Of the T the robot and the ball hide most. Keeping an object from the last full scan until a camera sees its place
  empty would be a new rule of its own.
- **An empty cover is no proof** that nothing stands on it, since item 6 fills such places.
- **A box can be cut wrongly** (limit: never; missed). With the unused seed one of 11 made-up boxes with a lid came apart
  at the lid's edge; its outer length and width stayed right to 1.5 mm. Of 200 more such boxes none did. A second reader found the same on a box whose frame
  stands out by 2 to 4 mm, such as a drawer box: one part per drawer. Not repaired.
- **Do not rely on the scene watch yet.** It judges objects again, but it missed a roll moved by 12 cm in 4 of 6 checks.
- **The lamps' white glare is painted onto the top book's cover** in the full scan of 12-15: 7 % of the cover is nearly
  white and 11 % washed out, all of it from the left camera (in the re-scan, which the right camera paints, about 1 %).
  The right camera sees most of that place clean, but an object's texel takes the camera that looks at it most squarely
  and from nearest (`texture.bake`), and highlights are left out only on the table (`SPEC_RATIO`, `SPEC_ADD`).
- **The numbers come from the scenes the build was developed on.** Only the made-up books with the unused seed are
  independent of the development.

**10. Tried and left out.**
- **The bottom book's thickness from the pictures:** how far the board stands out and how thick the book is trade against
  each other, about 1 to 2. It came out at 22.3 to 22.4 mm, and the outlines of the lower two books got worse (bottom
  0.82-0.83).
- **The right camera poses alone,** without the other changes: the pile stayed one block, the ball got worse and the T a
  lump.
- **The segmenter's masks for the sizes of a parallel pile:** they join two books or cut one in two.

## Amendment 13 (2026-12-26): a tall fixed thing stands where the real one stands, and what hangs is a part of its own

**1. What was wrong.** The building column came out about 20 cm too long on 2026-12-03 and 2026-12-15. A panel hangs beside
it, 0.47 m over the table, and only its lower edge is inside the workspace box. `obstacles.py` joined that edge with the
column's face, because it compared the two in plan only, and drew every cluster as one box from the table up. The smallest
rectangle round both also turned the box out of the column's face, by about 12° on 2026-12-03. On 2026-12-18 the same rule drew
boxes round the legs of the Femtos' own tripods. Nothing asked whether the cameras look through a box.

**2. The rule now.**
- **Standing or hanging.** Points every 3 cm under a piece of surface are looked up in the fixed cameras' depth: seen past
  (free) or not. A piece with more free than solid under it hangs. Standing and hanging surface never join. A hanging part
  is a box from its own lower edge up, named `..._overhang`, with `bottom_m` in its meta.
- **The box lies along the longest straight face**, not in the smallest rectangle round all points. If only one face is seen,
  its thickness (5 cm, assumed) is grown away from the arm.
- **No box over what a fixed camera looks through.** If a camera sees past more than 5 % of a box, its far side (and a hanging
  one's lower edge) is moved in, in 5 mm steps, while that helps. If more than 15 % stays, it is not drawn. Nor is it if the
  measured points fill less than 70 % of its side: a real face fills 91 % or more, tripod legs 42 to 56 %.
- **Pieces join** only if both stand or both hang, at the same heights, within 8 cm, and the box round both passes that test.

**3. Before and after.** The reference was read before the change from the pictures and the measured depth, on the table. "Looked
through" is the share of a box's pixels whose measured depth lies more than 2 cm behind it, in the worse fixed camera.

| | 2026-12-03 | 2026-12-15 |
|---|---|---|
| column's front end beside the reference | 198 → 4 mm | 210 → 4 mm |
| its face toward the robot, on the table | 8 → 1 mm, 11.7 → 0.8° | 8 → 1 mm, 0.4 → 0.1° |
| the panel's lower edge | none → -1.9 mm | none → +1.5 mm |
| column looked through | 31.5 → 1.8 % | 77.3 → 1.9 % |
| panel looked through | – → 0 % | – → 27.9 % (the left camera 0 %) |

On 2026-12-18 no obstacle is left. The left Femto's tripod is now drawn as one, in its `rig` part; the right one's is not
fitted, and shows only as measured surface in the `surroundings` parts. 2026-12-20 has none, before and after, and its scans
are byte for byte the same. On the other two days every object, the support and the wires keep their shape exactly and their
outline scores. Their paint moves by one level of 255 at the median, because the cameras' brightness is matched on what they
see, and the false box no longer hides it. On 2026-12-15 the table by the column gets its real cables back. The strip of
table outside the workspace box is now painted from what the cameras saw (97 % of it, before 21 %), and looks lighter than
the table inside.

**4. Limits.**
- **The box stands square on the table.** The real column leans against it by 1.5° on 2026-12-03, so there the box is right at
  the table and about 15 mm too long at 0.48 m. On 2026-12-15 it is right at the top and 4 mm too long at the table.
- **The panel of 2026-12-15 is looked through by the right camera** (871 pixels in all). That camera sees the lower edge
  about 1.5 cm higher than the left one: the two camera poses of that day don't agree better. No box fits both.
- The panel's upper lip, from 0.487 m up, stands about 2.5 cm nearer the robot than its lower strip and is not covered. What is
  above the workspace box (0.50 m) is not drawn at all.
- A fixed thing with less than 40 cm² of measured surface is not drawn. The second, shorter scan of 2026-12-15 has 35 cm² of the
  panel, so the panel is missing there. A lower limit lets a tripod leg of 2026-12-18 in, whose largest single leg has 38 cm².
- The back of a box is still assumed. Without fixed cameras' depth everything counts as standing and no box is refused.

## Amendment 14 (2026-12-26): wires that hang in the air, with the depth as a witness

Recordings only; nothing ran on the robot or the headset. Spike numbers, not in `results/`, so not citable. Numbers in item 5
are of 2026-12-20: a full scan, and a re-scan, which has only the two fixed Femtos.

**1. What was wrong.** Amendment 11 left the hanging blue wires as flat paint and said that inside the scan's space only 38 mm
of one have a depth of their own. That is not what the depth can do. Of the blue lines in the right Femto's picture, inside
the scan's box:

| Counted | Length |
|---|---|
| with a depth reading of either Femto | 665 mm |
| ... and no higher than 14.7 cm, the end of the step's list of heights | 376 mm |
| ... and standing alone, 15 mm in front of what is on both sides | 45 mm |

The conditions were the step's own, not limits of the measurement. (The script that gave the 38 mm was not kept; that it asked
these questions is worked out afterwards.) A re-scan had no tubes at all.

**2. The rule now (`hanging` in `wires.py`).** The colour line says where a wire is across the picture, the same camera's depth
says how far away. Only the fixed cameras are used, so it works in a re-scan too, against amendment 11, item 7. Lying cables
still need the arm's pictures. The hanging wires have a fit of their own, and the others stay as they were.
- **What hangs free:** a measured point more than 12 mm over the table and at least 15 mm nearer than all around it, in a window
  of about 37 mm at 60 cm. Not the robot, not an object, inside the scan's box, and no camera looks through it (all its
  readings there more than 30 mm behind).
- **Along a line** one smooth path of distances is taken. It is cut where it would jump to another strand. It starts on
  something that hangs free and may go on where the wire meets others.
- **In the fit** a depth reading counts with 3 mm. A line without depth pulls only weakly. A wire's own depth is as good a
  second witness as a second picture: such a stretch is *measured*.
- **A gap of up to 40 mm** between two ends in one line is closed (*completed*) if each end has only that one partner.
- **Left out,** in this order: thicker than 10 mm (a leg, a bar, several strands), shorter than 40 mm, less than 70 % shown,
  or not standing free on both sides over more than half its length (an edge). Thinner than 3 mm is drawn as 3 mm.
- **A wire that stands on the table and rises** is found by both parts and gets one tube, not two inside each other.
- **If this part fails,** the lying wires stay and the build's `warnings` say so. A camera without depth counts as having none;
  it is not given the other one's.

**3. One wire out of two pieces (`ways`, `bridge`, `tie`).** Where no depth shows what is between two ends, a picture still may.
- **Do they belong together?** One fixed picture's lines must lead from one end to the other. They may break off for up to
  five times their own width where hue and direction agree, without a sharp or a zigzag turn. Neither end may have another
  way to go.
- **How far away is it there?** No depth says. The distance is taken to change as evenly as possible between the two known ends,
  and is pulled to the other fixed picture's line where that runs alongside within 6 px, from less than 12 px beyond a piece on.
- **What is measured:** only the part where that second picture tells the distance. The rest of the stretch is *assumed*.
- **It stays a gap** if the stretch is 0.4 m or longer; if the other camera should see 10 % of it or more and has no line there;
  if a third or less is confirmed; if it bends tighter than 12 mm; or if a camera looks through 5 % of it or more.
- **2026-12-20's two blue loops** become one tube of 547 mm. **201 mm of these are assumed, not measured.** Of the other
  346 mm, about 215 are measured by depth, 126 by both fixed pictures, and 6 are completed. The joining stretch is 327 mm
  long. It lies at most 11.4 mm from a loop worked out separately from the arm camera's pictures, which the build does not
  use here.
- **How often it comes:** with all six random starts tried (0 to 5). The tube is 547 to 571 mm long, 201 to 231 mm of it
  assumed, and at most 12.1 mm from that separate loop. The start moves the left camera's fitted pose by about 0.2 degrees
  and 2 mm.
- **How often it is wrong:** none on the made-up tables as they are, none on 2026-12-18. The harder test cuts known wires at
  random places. On the tables used for choosing the limits 1 of 131 joins was wrong. **On tables not used for that 2 of 94
  were wrong** (four of these tables were kept back to the very end: 2 of 49). All were between strands of one bundle.

**4. Paint.** What shows a wire that has a tube no longer paints the wall and the floor behind it (`room.py`). The place is
filled like its surroundings. A wire without a tube keeps its paint there. (Since amendment 16 nearly every wire has a tube,
black ones in the air too, so little of that paint is left.)

Behind a wire that hangs more than 3 cm in front of the table, a fixed camera's bright sample counts for the table only if
that camera's own depth says that the table is there (`texture.py`). Else it drops out, with the arm frames of unchecked place,
and the table's colour fills the place. The new tubes hide the views that saw the table best, and without this rule something
bright beyond the scan's box was painted flat on the table, as a white patch of 1 to 2 cm.

**5. How good it is.** Every wire was traced by eye before the build, and the limits were fixed before the first result. U and V
are the upper and the lower blue loop, R is a low arch. Places and forms are median / 95 %.

| | Limit | Full scan | Re-scan |
|---|---|---|---|
| place in the right picture, px | 1.5 / 4 | U 1.19 / 2.46, V 1.58 / 14.04 **miss**, R 0.48 / 2.14 | U 0.23 / 1.11, V 1.14 / 1.96, R 0.33 / 6.79 **miss** |
| place in a picture nothing read, px | U 3 / 8, V 6 / 10 | – | U 2.14 / 5.21, V 4.79 / 9.86 |
| ... share of it nearest to its own wire | 0.9 | – | V 0.71 **miss** |
| form in arm pictures nothing read, mm | 3 / 8 | U 0.77 / 4.05, V 0.93 / 5.11 | U 0.32 / 1.28, V 0.29 / 1.29 |
| thickness error, mm (real: 5.6) | 1 | U, V +0.34, R +0.64 | U -1.0, V +0.92, R +0.32 |
| blue covered, of what depth shows | 0.70 | 0.82 of 572 mm | 0.68 of 411 mm **miss** |
| blue covered, of all | – | 0.74 of 1130 mm | 0.51 of 543 mm |
| hanging tubes, mm long | – | 547, 139, 68 | 92, 70, 49, 48, 44, 42 |
| measured / completed / assumed, mm | – | 545 / 12 / 201 | 340 / 5 / 0 |
| tube without a wire; looked through, mm | 20 | 0; 0 | 0; 0 |
| the build waits for the wires, s | 3; 1.5 | 0.00 | 0.00 |

- **The picture nothing read** is the full scan's left one: in the re-scan the arm hides the loops from that camera.
- **V in the full scan:** the median misses by 0.08 px. The 95 % figure is large because the two loops' names cross in the
  joining stretch: against any traced blue line the whole tube is 1.31 / 2.97 px off, in the left picture 0.99 / 3.78
  (at one place 15 px, in the assumed stretch).
- **V in the re-scan** lies nearer to the other loop on part of its length, because the right Femto measures it 3.3 mm too far.
- **R in the re-scan:** the tube runs about 20 mm past the end of the traced line. It is 9 mm thick there, probably two strands.
- **Covered in the re-scan:** the rest has a depth but no colour line.
- **The re-scan's random starts (0 to 2):** V stands with all three, 92, 95 and 109 mm long. Of the blue length that has depth
  0.68, 0.66 and 0.78 are covered (limit 0.70, so two **misses**). With start 1 V came only after a last repair in `join`: a
  middle piece of 9 mm counts now, because two ends can meet in it.
- Two tubes are about 9 mm thick in the re-scan and one in the full scan: probably two strands taken for one.
- **Other scenes:** 2026-12-03 (starts 0 to 2), 2026-12-15 (full scan and re-scan), 2026-12-18, and 2026-12-20 with
  `--no-wires`: every part of the scan is the same as without this amendment, byte for byte. So nothing false came, but
  **2026-12-18's 559 mm of hanging blue wire (157 mm with depth) and 2026-12-15's hanging wires still get no tube.**
- **2026-12-20 otherwise:** only the paint of table, wall and floor differs. In the re-scan about 70 small triangles of the
  surroundings are gone too; they were the wires' own depth points.
- **Four made-up tables, drawn fresh.** They were run once, and once more after that last repair. It changed only the first
  one, from 63 to 50 %: a tube of 620 mm ends after 309 mm there.

  | Table | Off the true wire, mm | Covered, of what has depth |
  |---|---|---|
  | three hanging wires | 0.95 / 4.96 | 50 % |
  | five wires tied in a bundle | 0.98 / 1.91 | 26 % |
  | like 2026-12-03, three hanging wires | none found: three pieces too sparse, one too short | 0 |
  | no wires | no tube, as it should be | – |

  One **miss:** 30 mm of a lying cable's tube (366 mm long) lie more than 10 mm beside the true one, at most 19.9 mm; the limit
  was 20 mm of such a stretch. It comes from amendment 11's part and is the same without this amendment.

  The six tables used while working are no independent check, but the last code has two more **misses** on them. On the one with
  a bundle of five, tubes run on from one strand to another in two places (limit: none). On the one like 2026-12-03, 112 mm of
  a lying tube stand where no wire is. This one too comes from amendment 11's part and is the same without this amendment.
- **A fresh judge, not told which is which,** found the full scan better with the tubes and the re-scan narrowly better
  without them (low confidence): its short pieces look like loose ends, the flat paint like one bundle. `--no-wires` gives the
  earlier re-scan back.
- **Size:** at most 4,500 triangles and 0.13 MB for all wires (limits 30,000 and 0.5 MB).
- **Time**, without → with all wires, medians of three with the machine to itself: a full scan 42.7 → 43.5 s (2026-12-20) and
  36.5 → 36.7 s (2026-12-15), a re-scan 22.6 → 22.4 s and 19.7 → 19.8 s, so no difference that can be measured there. (The full
  scans were timed before that last repair in `join`, which changes one number.) Where nothing becomes a tube the build may
  wait for that answer: 2.4 s on 2026-12-18, 0.4 s more than without this amendment (limit 1).
- **With random start 5 the lying cable of 2026-12-20 does not come at all:** the same without this amendment.

**6. Tried and left out.**
- **The arm's pictures as the witness for the missing stretch:** 276 more lines of code. The loop came out whole with only 5 of
  8 halves of the frames, because those pictures' places scatter by 1.2 degrees and 6 mm from run to run, and one wrong tube of
  191 mm came with it. For the thick black cable it gave 47 mm at the right height and no more.
- **The tied middle of the bundle as a body.** On a band of 130 mm only the right Femto has depth, and it joins the fronts of
  several wires into one surface. Strands laid on it cross the real wires at 58 to 81 degrees in the other picture. A gap is
  better.

**7. What it cannot do.**
- **Black cables have no depth** (measured twice). Hanging ones stay paint.
- **In a re-scan the loops stay in two pieces.** The arm hides them from the left fixed camera, and the right one cannot see the
  turn that joins them.
- **Strands that touch** cannot be told apart: they become one thick tube or none.
- **A gap of up to 40 mm is closed without asking whether a camera looks through it.** The depth camera often reads past a thin
  wire exactly there, so the question would break true joins too. Two wires that end in one line that near become one.
- Wires outside the scan's box are not looked for.

**8. For whoever goes on.**
- **Do not lay recordings of different times on each other.** During the sweep the wires stood still (a whole line within
  0.1 px, the worst piece 0.34 px). An hour later they had moved by 1 to over 6 px.
- **The build's two-angle repair of the arm's pictures (amendment 9) makes them about 3 cm worse beside the robot.** It is
  fitted on objects seen at base angles of -41 to +40 degrees; the bundle is seen at -55 to -59.
- **2026-12-18 has hanging wires too,** though it was taken for a scene without any.

## Amendment 15 (2026-12-27): other rooms and other things, judged against exact truth, and the arm camera's depth

The user: "I want you to make sure this works in different environments and with different objects ... and use the wrist cam with
the depth map for that camera". Until now every rule was made and judged on three days in one lab. Simulated tables, their
cameras matched to ours (another part of this work), give the exact shape of every thing, so a scan can be judged in millimetres
on things and rooms it was not made for.

Recordings and simulated scenes only; nothing ran on the robot. Spike numbers, not in `results/`, so not citable.

**Read this first: what trusts the arm camera most was tested only where its pictures match the fixed cameras', and the lab's own
recording with the arm's depth (2026-12-03) has not one such picture.** That is the rule that takes the arm's surface over theirs (item 8);
with matches it was tested on simulated scenes only, and on 2026-12-03 it never acts. What the arm's depth is worth without matches
was measured apart (item 9). The arm's depth stays off unless it is recorded (`arm_depth=true`), and the first scan with it at the
robot has to be looked at before it is trusted.

**1. The judge (`truthcheck.py`, `docs/metrics.md` section 12).** A thing is *right* when it is a part of its own, every edge of
its tightest box is within 3 mm (2 % of a longer edge), its place within 10 mm and 5 degrees after one common move of the whole
scan, and 95 % of its surface within 5 mm. Written and tested on made-up faults before the first simulated table came, then
frozen. Weak spots: a wide shallow dent opposite an unseen side counts half; a small thing leaning by 4 degrees passes.

**2. The two fixed cameras' place on other tables (`pair.py`, `level.py`, `prim.py`).**
- **What it costs.** On the 28 known tables, before the last repair, with the arm's depth: cameras left within 5 mm of each
  other's true place, 42 % of the things right (58 of 138); 5 to 10 mm off, 7 of 33; more than 10 mm, 3 of 38 (8 %).
- **Cause.** The pictures' matches were asked to lie at two heights. On a table with only flat things they don't, and the cameras
  stayed 4 degrees and 18 mm apart. **Now** each camera's own table gives tilt and height there, the matches turn and shift.
- **Cause.** In the wide mode the filter for stray depth points took neighbours on a slanting ray for stray and left too few
  points on small tops to match. **Now** a point stays when it lies on the line through its neighbours.
- **Cause, found on six tables nobody had worked on.** On four of them this step gave no answer, and the scan was built with
  cameras 1.6 to 3.9 degrees and 13 to 22 mm apart. Older tables had hidden it: the step had been repaired on them.
- **Now** several ways are tried in turn: the pictures alone; with the two tables' tilt and height held; the same from where
  the tables lie on each other; by a level top. With the tables held, 10 matches in 4 places do instead of 20 in 8, but then
  turn and shift must both exceed twice what they change when part of the matches is left out. The depth clouds overrule
  an answer only where the matches are not overwhelming or the two depths lie apart at the matches too. Where the step still
  refuses and the clouds ask for more than 3 degrees or 3 cm (up to 6 and 5), each whole camera moves half (not in a
  re-scan). A re-scan's quick look, whether a camera has moved, needs 20 matches.
- **Result** on those four, before -> now: 1.56 degrees and 18.7 mm -> 0.04 and 8.6; 3.94 / 15.3 -> 0.55 / 1.9; 3.13 / 13.5 ->
  1.97 / 9.8; 3.80 / 21.7 -> 0.43 / 5.1. The other 24 tables and the six real recordings come out as before to the last
  digit. Built whole, the four go from 0 to 6 of 26 right with the arm's depth (0 to 5 without), missing 7 -> 2 (6 -> 3): tables
  that had been worked on, so no fair figure.
- **The goal, half a degree and 5 mm,** is met on 19 of the 28 known tables and on 3 of the last 6 new ones (the target was
  5 of 6: missed).
- **What it cannot do:** a bare table; a print that repeats (a checked cloth). Where the cameras see few marks in common, or
  nothing says how long the line between them is, they stay some 5 to 13 mm wrong. A printed card moved between the two
  cameras' pictures can still mislead it where few points match.

**3. Which clusters are things (`objects.py`).**
- **Structure is what goes on, not what is wide.** "Wider than 45 cm" threw a full table away. **Now** a cluster is structure when it
  goes on past the table's edge, where a camera could see the ground beside the table, or up to the top of the scanned space.
  A wrongly placed camera's table is one too, where the two tables stood too far apart to be brought together (2026-12-18).
- **Beside the table** nothing says how far a thing goes on: there "wider than 45 cm" still means furniture (a chair, another table).
- **When not:** a thing that juts out more than 5 cm over an edge stays measured surface.

**4. Low things: a plate, a thin book, a phone (`low.py`).**
- **Cause.** The height map takes nothing under 2 cm (large flat things: 6 mm), because the table itself is measured 2 to 5 mm too high
  beside things: the depth alone can't tell a low thing from the table's own waves.
- **How.** The depth says where to look: what stands 4 mm over the ground right around it. The segmenter is asked there, and its
  outline is a thing when the surface steps down along three quarters of it. A print has an outline and no step, a fault of the
  depth a step and no outline. Where the robot cuts an outline, only the rest is asked.
- **When not:** under 4 mm (a magazine), on top of another thing, and on a table that holds nothing higher. A plate comes out as a flat
  disc: its inside is not modelled. A low thing's outline is no word against a cable (it cut a real one in two).
- **On the real scenes** it finds one thing on 3 and 20 December that the scan did not have: the round plastic cap of the table's
  cable hole. On 3 December the roll of tape beside the robot, which the scan of before left out, is now a part too: the
  measured surface with its hole, roughly drawn (71 x 73 x 32 mm with the arm's depth; nobody has measured the roll).

**5. Things that touch or stand on each other (`divide.py`).** The pictures say how many there are (the segmenter's masks in both
views), the depth says where one ends. It replaces the older cut by masks, which in 28 of the 35 builds where it acted cut one
box in two.
- **A flat board under or beside taller things** was cut out as "the bridge between them". **Now** the region is remembered where that
  bridge is as large as a flat thing, and the pictures are asked about all of it.
- **One outline over two things** (a bin and the carton beside it, the segmenter's score 0.84) made them one, although it was surer
  of each (0.99, 0.98). **Now** an outline over all of it decides only if no surer ones fill the cluster together.
- **A border that nothing could be judged by** counted as one: far from a wide depth camera a cube of 33 mm shows 14 depth points
  on its top, all at the edge of its front, where points were left out, and at two of six random starts it came out as two
  things (2026-12-03 without the arm's depth). **Now** such points count too, and a border that even they can't judge is none.
- **A thing without ground of its own** (a pen on a book) is on the other one or part of it, never a thing beside it.
- **When not:** two tins on top of each other, two equal boxes side by side without a gap, two tall things that hide each other.
  Where two cameras look from opposite sides, one's "bottle with cap" can be linked to the other's cap, and the bottle's body
  becomes a thing of its own.

**6. Hollow and round things (`hollow.py`, `turned.py`).**
- **Hollow:** a mug, bowl, open box or roll of tape is one part, open at the top: the rim's inner border is found in the depth, the
  outside is the fitted solid, the turned body, the outlines' hull or the rim carried down, whichever the held-out depth likes
  best. A ring needs a second camera as witness. Handles are missing.
- **Round:** the fit knew boxes, a cylinder and a superquadric; a ball came out 5 to 8 mm too small, a bottle had no shoulder. **Now**
  one body of 16 radii along an axis, standing or lying, is solved from both outlines and all depth. It is taken where every
  outline (90 % of it within 1.5 px) and every camera's depth (90 % within 4 mm) say so and the fitted shape does not pass
  the same test. No box turned round, on 16 tables and six real scenes.

**7. Box or rounded body (`heldout.true_size`).** A box bent out of shape by depth that lies some mm off comes out as a rounded
body, 20 to 30 mm too large. It is a box again where its edges in the pictures, or its outlines, give it a size and the rounded
body, solved to its very best by the outlines alone, is not better (2026-12-03: parcel 242 x 244 mm -> 209 x 208, photographs
217 +- 6 x 213 +- 7). An outline that shares less than half with the fitted box is not that thing's and gives it no size.
- **What only one fixed camera shows whole** (a quarter of all things: the other one's picture ends there, or the arm stands in
  front). One outline gives no size, as near and small looks like far and large. Such a box came out 4 to 7 mm too wide with the
  arm's depth, and without it stayed raw surface, 10 to 30 mm too wide. **Now** the arm camera's outlines are the second
  witness: up to five pictures from near by, each drawn again finely around that one thing, each free to move as far as its place
  is uncertain (`armplace.py` says how far). One that contradicts the others is left out. A raw surface that is kept as a
  part loses the ring of table around its foot, some 10 mm wide.
- **When not:** where the arm's place is not known from its pictures (then as before), and a thing that is no box.
- **Where it stands (`heldout.stand`).** The size step lets each outline and the box's foot move, so that an error of a camera or of
  the support does not end up in the size, and gave the thing neither: it stayed where the fit had put it with another size, on
  2026-12-03 every box 0.5 to 1.4 mm too high for both pictures (in the scan of before too). **Now** a thing of settled size goes
  where both fixed cameras' outlines show it: level by at most 8 mm, down by at most 8 mm and never up off its support, when the
  outlines' share gains 0.003 and no view loses that. Size, turn and edges stay.
- **Where it could mislead at the robot.** It believes the stated uncertainty of the arm's place; two of the arm's outlines that are
  wrong in the same way give a wrong size; and the ring's cut can take a low, thin end that the outline misses (one torch lost
  13 mm of its length so). What it gains was measured on simulated pictures only.

**8. The arm camera's place, and its depth (`armplace.py`, `armdepth.py`).**
- **Where it stood** is solved from its pictures all along the sweep, tied to each other and to the fixed cameras' (amendment 16). At
  the joints' readings it lies 20 to 60 mm off on most simulated tables; solved, 2 to 7 mm (medians). On the real 2026-12-20 the
  same correction appears, 3.1 degrees of yaw and 5.4 of shoulder.
- **In a scan without the arm's depth too.** Until now one constant correction was tried there, and on 13 of 16 tables the arm's
  pictures were thrown away. **Now** the solve is asked first, and the constant correction where that has no answer or
  contradicts the fixed cameras. It moves the camera, not the arm's joints.
- **What it uncovered.** A thing made of two bodies (a ball on a box, `solids.py`) is judged by each fixed camera in turn while that
  one is left out of the fit. Its outline was allowed to move by some px, its depth only along its rays. On 2026-12-15, where the two
  fixed cameras put the same things 8 mm apart, the depth so spoke against the right ball and for a hull 8 mm too wide. **Now** the
  depth may move to where it fits best too: it tells a part that is missing or too much, no size and no place.
- **Its depth, frame by frame:** a frame agrees with the fixed cameras' surface, disagrees, or shows nothing that says where it is
  sideways. Only frames that agree are used. A value counts by how well the camera saw the surface, not by its number of frames.
- **Two rules of the first version came from one recording and were wrong elsewhere.** A whole recording was left out when it lay more
  than 3 mm off the fixed cameras' upright faces: that fired on four of six tables nobody had worked on. And where both see a
  surface well and differ by more than 4 mm, the fixed cameras' value stayed.
- **Measured on 15 tables against the true faces:** the arm's depth is 0.7 to 1.8 mm off (one table 3.3), on the refused ones too;
  there the fixed cameras' own faces stood 3.8 to 4.4 mm too far back. Where the two differ by more than 4 mm, error to the truth,
  fixed cameras -> arm: level surfaces 1.6 -> 0.9 mm, upright faces 2.4 -> 1.1 mm (medians; the arm better on 9 and 12 of the
  tables, worse on 4 and 3).
- **Why it should hold for real cameras:** the fixed ones measure the time light takes, from 0.9 m, and read paper 2 to 5 mm, plastic
  and glaze up to 15 mm too far; one of their pixels is 2 to 4 mm wide. The arm's camera measures by a pattern, from 0.3 m, and has
  neither fault.
- **Now** the arm's surface wins where it sees well and its pictures are tied to those of **every** fixed camera (one alone agrees with
  itself also where it stands wrong), and the limit of 3 mm is gone there. It then wins from three good frames on, also where a
  fixed camera sees the place well too; the build's log names each such place and how far the two differ.
  **Without such matches everything stays as it was:** then the faces are the only witness of where the arm stood.
- Where the arm's depth was recorded and refused, its pictures are asked for its places all the same, as in a scan without depth.
- **A box's height** comes from the arm's depth too, each picture against the table it sees itself: 2 to 4 mm too high before, under
  1 mm now.
- **What the arm's pictures may paint.** They now count on days on which the scan of before left them out (2026-12-15), and sides
  that hardly any fixed camera sees came out worse by them: the lamps' glare, half a print and the dark screen behind the
  column, in patches. The arm passes the column at 11 to 17 cm, where 5 mm of error are 11 pixels. **Now** the arm's camera
  paints a side of a thing or of an obstacle only where the fixed cameras see at least a quarter of it, and a side of a box or a
  union of solids only if it is also at least 6 cm wide: that is twice the distance by which its pictures put a neighbour's edge
  onto a side. The rest gets the thing's own plain colour, as before this amendment. Shapes don't change. What it costs on
  simulated tables: page stripes of one book and the stripes on one side of a can, which only the arm had seen.

**9. What came out.** Simulated tables, random start 0. *Within 10 mm* (20 mm): a part of its own with every side within that.
**Tables nobody had worked on first:** five or six at a time, each group scored once, with the state of its day; only the last
row is the state offered here. Scan of before -> that state, with / without the arm's depth:

| Group | Things | right | missing | every side within 10 mm | within 20 mm |
|---|---|---|---|---|---|
| first | 50 | 1 / 1 -> 4 / 3 | 22 / 29 -> 21 / 26 | 2 / 4 -> 8 / 13 | 4 / 8 -> 16 / 17 |
| second | 44 | 3 / 2 -> 7 / 6 | 13 / 12 -> 6 / 8 | 7 / 6 -> 17 / 16 | 11 / 13 -> 27 / 24 |
| third | 45 | 2 / 2 -> 11 / 10 | 8 / 10 -> 2 / 5 | 8 / 6 -> 25 / 22 | 14 / 13 -> 30 / 28 |
| fourth | 40 | 0 / 1 -> 3 / 2 | 10 / 10 -> 7 / 6 | 6 / 7 -> 13 / 15 | 13 / 15 -> 23 / 23 |
| last | 41 | 2 / 0 -> 16 / 10 | 5 / 6 -> 2 / 4 | 5 / 5 -> 22 / 23 | 11 / 15 -> 27 / 30 |

**The number to expect in another room lies between the last two rows:** 3 of 40 and 16 of 41 right with the arm's depth. The
last group is easier for the cameras' places: the arm camera's pictures share no point with 1 of its 12 fixed cameras, against
3 of 12 in the fourth group and 3 of 8 on our own four days. The last row's figures are to be expected only where the two
fixed cameras see marks in common. The aim was half of the things right: missed.

- **The last group against targets written before its scans were read:** at least 13 of 41 right (16: met), at most 3 missing
  (2: met), 28 with every side within 20 mm (27: missed by one), every build to its end (met).
- **Its 25 wrong things** (with the arm's depth): 11 have every side within 20 mm, 12 are further off, 2 are missing.
- **By kind, the same group:** boxes, books, bottles, vases and a ball, 15 of 25 right; mugs, an open box, rolls of tape,
  brackets, mallets, torches and a screwdriver, 1 of 14; a plate and a pouch, 0 of 2.
- Parts that are no thing there: 5 -> 5 with the arm's depth, 7 -> 10 without.

How well simulated tables stand for real ones is known for one table only: on the real 2026-12-20 all 54 edges are right, on its
simulated copy 39 (ADR 0039 amendment 2).

**On the 28 tables that had been worked on** (the first four groups and five earlier ones, 209 things), the same state, scan of
before -> now, with / without the arm's depth: right 13 / 15 -> 74 / 64, missing 56 / 66 -> 9 / 25, joined to a neighbour or in
pieces 34 / 31 -> 16 / 8, every side within 10 mm 35 / 34 -> 123 / 115 and within 20 mm 55 / 61 -> 153 / 142, parts that are no
thing 32 / 27 -> 7 / 21 (without the arm's depth mostly scraps).

**Without matches between the arm's pictures and the fixed cameras'**, the state of 2026-12-03 (0 of 165 pictures). These simulated
tables made matching too easy: 145 to 177 of 181 pictures match there and every fixed camera finds some, while 3 of our 8 real ones
find none (ADR 0039 amendment 2 has the cause, half of it repaired; the tables of the last two groups are made after that). 22
tables, 169 things, with the matching switched off, measured before the last repairs:

| | right | missing | joined or in pieces | every side within 10 mm | within 20 mm |
|---|---|---|---|---|---|
| arm's depth, matches | 62 | 7 | 13 | 99 | 122 |
| arm's depth, no matches | 58 | 11 | 14 | 91 | 111 |
| no arm's depth, no matches | 47 | 28 | 5 | 85 | 108 |

- **So the arm's depth is used where it was recorded, matches or not:** without them 16 things become right by it and 5 wrong. On
  three of the 22 tables no frame then agrees with the fixed cameras, and it is left out. On 2026-12-03 (three random
  starts) the parcel has its size in all three with it and in two without (item 10); the cube's sides are off by 1.2 mm with it and by
  1.6 without, the teal box's by 1.1 and 0.9.
- On the six tables of the third group alone 14 are right and 4 missing without matches, 11 and 2 with them: three things of 45
  are chance.
- **A scan without the arm's depth whose pictures match nothing is the scan that never asks them:** 0.000 % of the values differ, on
  five of these tables (against a build with that step switched off) and on 2026-12-18 (against the scan before this change).

- **The real scenes:** error of the sizes against rulers and photographs, scan of before -> now, one start. 2026-12-20: standing
  height of the ball 1.8 -> 0.1 mm, its width 1.8 -> 1.1; white T (mean of three sides) 0.5 -> 0.2; teal box 1.5 -> 1.4; the books
  as they were. 2026-12-15: the arm's pictures are used for the first time; every side within 0.3 mm of before. 2026-12-03:
  item 10.
- **A miss: the re-scan of 2026-12-20 is worse on the teal box** than the scan of before: width 0.2 -> 2.0 mm off (now too
  narrow), length 0.3 -> 1.3, thickness 1.9 -> 2.2 (limit: 0.5 mm more than before). Its other things are as before.
- **The outlines** (share of the thing's own outline in its worst view; limit: 0.01 less than before). On 2026-12-20 one start
  misses it: the teal box 0.956 -> 0.933, the white T 0.932 -> 0.921. The mean of three random starts holds it: the teal box
  0.948 -> 0.946 (single builds 0.936 to 0.956 before, 0.933 to 0.955 now), the white T 0.926 -> 0.922. No thing of
  2026-12-15 or 12-03 lost more than 0.001 (one start).
- **Time** on the build machine, alone, wires included, scan of before -> now. A full scan as at the robot, the first build of its own
  server: 43.1 -> 42.4 s (2026-12-20), 36.6 -> 39.5 s (2026-12-15), with the arm's depth (2026-12-03) 47.2 -> 49.4 s. A re-scan in a
  session's server: 22.5 -> 23.9 and 19.7 -> 20.8 s. The first complete version took 58.0, 51.4 and 79.9 s; item 12 says what brought
  them back. **More things take longer:** a full scan of a made-up table with 18 things tight together, timed before the last
  repairs, 43.3 -> 74.9 s without the arm's depth and 68.5 s with it. The scan of before finds 1 of its 17 fair things there,
  this one 11.

**10. What it cannot do.**
- **2026-12-03 is a little further from its sizes than in the scan of before,** which joined the arm's depth unchecked. Mean error of the
  three sides over three random starts: the cube 0.5 -> 1.2 mm (its size is known to 1.5), the parcel 5.5 -> 5.9 (known to 4 to 7), the
  teal box 1.2 -> 1.1. The limit was 0.3 mm for each: a miss by the cube and the parcel. The outlines hold (worst view, one start:
  cube 0.921 -> 0.938, parcel 0.908 -> 0.916, teal box 0.965 -> 0.965).
- **The same day without the arm's depth** (as a scan is recorded unless one asks for it), the same three starts: the parcel was 25
  to 34 mm too long and too wide in all three before, now in one; mean error of its sides 21.3 -> 11.3 mm, of the cube's 1.6 ->
  1.6, of the teal box's 0.9 -> 0.9.
- **Kinds that come out wrong.** Over the 34 tables (the 28 known and the last six, with the arm's depth) none of these is right:
  mugs 0 of 15 (the handle is missing: 11 are 15 mm or more too short), bowls 0 of 8, plates 0 of 9, rolls of tape 0 of 12 (9 are
  9 mm or more too large in a side), mallets 0 of 9, torches 0 of 10, brackets 0 of 9, screwdrivers 0 of 5.
  (Amendment 17 changes this for plates, bowls, rolls, torches and two mallets, not for mugs, brackets and screwdrivers.)
- Two equal things that touch without a gap; a crowd of 17 things on one table (with the arm's depth 7 joined to a neighbour,
  without it 6 missing).
- Things under 4 mm, a plate's inside, a thin thing that only one camera shows.
- A thing that no camera sees well stays the raw surface.
- The table behind the robot is painted in two shades with a saw-toothed edge: as before.
- **With the arm's depth the bare table of 2026-12-03 has light, torn patches** between the cube and the robot, which neither the scan
  of before nor ours without the arm's depth shows. They come from the arm's pictures. Likely cause, not measured: the lamps' glare
  where fewer than three pictures see the table, so that no majority can tell it is glare.

**11. A step that the scan can do without never ends it.** The arm's depth and its places, low, standing and touching things, the rims,
the turned bodies, the sizes by outlines and the ring's cut each undo what they changed when they fail, and leave a warning in the
scan, which goes on as before that step. Shown by letting each of the 18 fail once on a simulated table (the arm's depth after it
had done its work), and four of them together: every scan came to its end, with its warning. Not optional, so an error there
still ends the scan: the fit itself, the one constant correction of the arm's readings, and a graphics card that no longer answers.

**12. The time, and what changes with it.** Nothing here changes what is worked out, except in the last digits.
- **A new server compiled its code for the graphics card inside its first scan,** 10 to 22 s of it, once more for each number and kind of
  shapes. **Now** all kinds of shape share one kernel, and the server makes its eight kernels and loads its networks before it takes
  a scan. It is ready 7 s after its start instead of 3 (28 s the first time on a machine), and holds some 0.9 GB more of the card
  while it waits. In a full scan the cameras record longer than that. A re-scan without a session's server may wait some 4 s for it,
  and its build is 5 to 7 s shorter.
- **The fit's workers take the hulls too.** Each has its own queue, the longest pieces go first, and what no worker has begun when it is
  wanted the build does itself.
- **Of the two box types whose size the outlines solve, the one that can only lose is not solved to its end:** the same answer.
- **Where two box types fit equally well the last digits decide,** and such a box can come out 1 to 2 mm different from the version
  before (the teal box of 2026-12-20's re-scan did). Before and after, on the 16 known tables, with / without the arm's depth: 85 of
  114 / 75 of 108 things have every side the same to 0.1 mm and 107 / 99 to 2 mm, and 51 -> 53 / 46 -> 47 are right. On the real days
  the books, the ball and the T stay the same to 0.01 mm.
- **Tried:** the arm camera's places beside the fusion, in a process of their own: slower, the card is full there.

**13. Tried and left out.**
- Lengths from the arm's pictures as they are, each arm picture's sideways place as an unknown of the fit (15 right -> 13 of 30),
  arm pictures for the judge.
- One filter against stray points for the surface itself that fits the wide mode: far more good points, but a real scene lost
  parts, because later steps then chose differently.
- Every clear overhang as a sign of a thing's end; asking the segmenter again in each piece's own crop.
- For 18 December's table: "another camera looks through it": no clean limit (0.44 there, real things up to 0.24).
- The arm's frames that could not be checked, at 0.3 of the weight and only where no fixed camera sees: on 2026-12-03 two objects
  ran into one and a third was lost.

## Amendment 16 (2026-12-27): nearly every wire a person sees, as a tube

The user looked at the scan of 2026-12-20 and found that most of the wires were not built. That is so: 26 % of the wire
pixels in the right Femto's picture and 36 % in the left one's stood as a tube. The rest was flat paint. (All from recordings;
nothing ran on the robot or the headset. Spike numbers, not in `results/`, so not citable.)

**1. What was wrong with the rules.** A wire got a tube only where its distance was measured, by two directions or by its own
depth. Gaps were closed up to 4 cm, a few longer ones with a witness, and a black wire in the air never got a tube. The figures
of amendments 11 and 14 also counted mostly what the step could measure, not what a person sees. The rule now:
- **Every wire that any camera shows should get a tube** (item 6 says which do not). Its path comes from the pictures, its
  distance from the best source there is, and what is estimated is marked `assumed`.
- **A tube where no wire is weighs more than a missing one.**

**2. How it goes now.** Still in a process beside the fit (`wirestep.py`), and a failure still costs the scan only its wires.
- **Lines in each picture (`wirelines.py`):** strips that differ from both their sides in brightness or colour, at six widths,
  one line for each strand, carried on over what crosses it. Shadows, seams and print are such strips too.
- **Is it a wire? (`sam.py`, `wires.py`)** The segmentation model, which the build has loaded for the objects anyway, is asked
  with 4, 3 and 1 points on each stretch of a line what lies there. A few fitted numbers turn its answers and the line's own
  look into odds. They were fitted without 2026-12-20, and there is a second set for when the model gives no answer.
- **Whole cables (`wires.py`):** lines that go on in each other are joined first, because a long cable is easier to judge
  and to place than its pieces. Joins are limited by how tightly a cable can bend, not by an angle. Where a picture can't
  show the gap (something stands before it, or the picture ends), the join may turn by 1 radian there at most: a cable goes
  on behind a thing, not back again. When the finished wires are joined once more, an end that fits two others nearly as
  well stays an end: two tubes that stop are better than one that jumps to another cable. In the shade of a bundle a line
  breaks, so a measured bit under 8 cm that would not stand by itself still goes on with a cable that surely stays.
- **Distance, measured (`wiredepth.py`):** for each point of a line 640 distances are compared at once: what the other fixed
  picture and the arm's pictures show there, what the depth camera measured on the wire, what lies behind. The cheapest
  smooth course wins. A line without readings of its own is drawn towards the distance of a line in the other picture that has
  them and runs along it. Wires on the table that only the arm's pictures show come from `wirelie.py`.
  A glossy table gives the depth camera patches of false distance, 0.36 to 0.50 m on 2026-12-15, and a line that crosses one
  used to take it for its own. So a line's own readings are dropped when most of them belong to such a patch: the same
  distance is found beside all lines within 35 px. A wire is narrow, so it has no such surroundings.
- **Distance, estimated (`_estimate` in `wires.py`):** an unknown stretch under 20 cm between two known ends goes straight
  on. Otherwise the wire comes down onto what lies behind it and stays there. An end that would not get down there keeps its
  distance, so it hangs at a guessed one. Up to 0.9 m from the camera a guess also stops at what the depth camera reads
  between its far apart points where the scan has no mesh of it, if that patch is larger than 60 x 60 px. Smaller ones are
  false readings of a glossy table. A cable that comes out up to 1 cm deep in the table is lifted onto it, whole, also across
  holes of up to 6 cm in the table's readings (`_laid`). An unmeasured line whose end lies over a near thing lies on what is
  behind that thing, not at its height. And a line that goes past another cable's guessed end, or across it, does not take that
  end's distance.
- **What is not measured is taken back where a camera says that no cable is there:** where a fixed picture shows the place
  empty, and up to 2 cm of a guess beside it that turn by more than 1 radian (they led there); where a depth camera reads
  only what lies behind a blue cable (of black, grey and white ones its silence says nothing); and where the course goes
  over from one cable to another. Close to the robot's outline, which can be too small, a place on the table counts as empty
  only where the depth camera has readings. A guessed bit of more than 5 cm that turns also goes where a picture that shows the
  rest of that cable shows no line. This last rule is less certain than the others: it got its form from the measurements
  (2026-12-15, 2026-12-18 and the re-scan of 2026-12-20).
- **The choice:** whole cables are judged again. A short one (up to 35 cm) that only one fixed picture shows, hardly measured
  and only just passing, stays only if other wires run beside it or the depth camera looks past it (`borne`): else it is as
  well an edge or a print. Each wire is kept once, and every wire is moved a little until it runs through its lines in all
  pictures. Cables of one kind get one colour, and one width where theirs is within a quarter of it. A coloured one takes it
  even when it looks up to half too wide: strands side by side look like one. Where only one fixed picture shows a wire, its
  measured part moves by half the change of width.
- **No cable, no tube (`no_wires` in `wirestep.py`, when the objects are built).** The edges, seams and prints of things look
  like wires, so two rules ask once more. (1) A tube goes out when at least three quarters of it lie on one built object, or at
  most 4 px beside it, in every fixed picture it was found in. It stays when it runs clear inside the object's outline with the
  same surface on both its sides, as a cable before a box does. (2) If no wire is left that is judged sure and at least 10 cm
  long, none stands. One that only the arm's pictures show never counts as sure. **The price:** a table whose only cable is
  short, hard to see or seen by the arm alone gets no tube at all. No table here is like that, so nobody knows how often it is.
- **No guess inside a built thing (`kept_out` in `wirestep.py`).** A guessed stretch more than 3 mm deep inside an object or
  obstacle comes towards the camera whose picture shows the cable, along that picture's rays, until it is clear of the thing:
  in that picture it looks the same. Where no picture shows it, it takes the shortest of 12 ways round the thing, never below
  it, and at most 1.6 times as long. If there is no such way, the cable ends there. Measured points never move. This runs when
  the wires are taken in, and once more when the surroundings are built.
- **Paint:** what shows a wire that has a tube no longer paints what is behind it. Each picture of the arm is moved a little
  onto the finished wires where that fits better, so that its paint meets them.
- **The build waits up to 120 s for the wires,** against a process that hangs. Alone it hardly waits. Beside other builds on
  the same machine the step once took 43 s; the limit was 20 s then, and that scan came without its wires.
- **A full graphics card** (it is shared) once took every wire out of a scan without a word. Now the build asks again when
  the fits are done, six times at most, ten seconds apart. If the model never answers, the scan has no cables and a warning
  says so. If only the arm's pictures could not be placed, the fixed ones still give wires; a warning says some may be missing.
  Who starts the scan reads it in the terminal, the run's log and the manifest (`scores.warnings`). **The headset doesn't show
  it.**

**3. The arm camera's places (`armplace.py`).** They are solved from its own pictures all along the sweep, all together, and
tied to the fixed cameras' pictures. This replaces `wirelay.py`, which is gone. The same module places the arm's depth and
serves the objects; that part is in amendment 15.
- **How good:** the pictures fit each other to 0.35 px, and at the wires they lie 2 to 4 mm beside what the fixed cameras see
  (measured on the first version, 2026-12-20). On two made-up tables the camera is 5.1 / 6.3 and 5.3 / 6.9 mm off (median /
  90 %). On repeating patterns (a chequered cloth) a doubtful tie has no vote on whether the fixed cameras contradict each
  other.
- **The focal length of the arm's depth camera,** solved together with the places, **is corrected by 2 % at most.** On 26
  made-up tables, where nothing needs correcting, it came out 0.7 % off on average and 1.8 % at most. The three sweeps of
  2026-12-03 say -0.38, -0.08 and +2.17 %, and a board of known size, recorded on 2026-12-20, says -0.24 % (give or take
  0.29): nothing says that the camera's own calibration is wrong. On a made-up copy of 2026-12-03 it came out at +3 %,
  because the fixed cameras read the table too low, and a box grew by 20 mm. So a solve that asks for more is done again with
  the camera's own.
- **Unconfirmed places:** the arm's pictures count for wires only where its depth or the fixed cameras' pictures have confirmed
  where that camera stood. Otherwise the fixed pictures alone say where a wire is.

**4. What came out.** All wire pixels were marked by eye in both fixed pictures, and the limits set, before the first result.
"Stands" is the share of them with a tube, "on a wire" the share of the tubes that lies on one (`docs/metrics.md`, "Wires").
Where nothing else is said it is measured on whole builds of the last state, before → now.

**First, what to expect of a table the scan has not seen:**
- **2026-12-15, the day nobody worked on until 2026-12-28, 16:56:** read before that, 0.67 (left picture) and 0.79 (right) of
  the wires stood, where none did before. 0.86 and 0.94 of the tubes lay on a wire. Then the day was opened to repair the
  guesses in the air (item 2). Now 0.66 and 0.85 stand and 0.86 and 0.96 lie on a wire, but **that is no independent figure any
  more**. In the left picture the tubes lie about 3 px beside the wires, because the two fixed cameras are 8 mm apart that day;
  that is most of what does not "stand" there.
- **Made-up tables nobody had opened before, first reading (six, two of them with cables): missed.** 0.94 of one table's
  cables stood and 0.66 of the other's (0.51 without the arm's depth). The measured part was 9 to 12 mm off (median; 108 to
  164 at 95 %), the estimated part 27 to 39 mm (63 to 144). The cause: the two fixed cameras stood about 4 degrees apart, and
  no step put that right. Amendment 15 repairs it, so these two no longer count as unseen.
- **Second reading, after that repair: six more tables nobody had opened, read once.** Four have no cable: no tube, before and
  now. Two have three cables each. Before → now (read before the two repairs of 2026-12-28), error in space, median / 95 %, mm:

  | Table | Covered, of what a fixed camera shows (limit 0.80) | Measured (limit 3 / 8) | Estimated (limit 10 / 30) |
  |---|---|---|---|
  | third, with the arm's depth or without | 0.47 → 0.90 | 3.8 / 7.8 → 3.6 / 18.1 **miss** | 4.0 / 29.6 → 7.1 / 115 **miss** |
  | fourth, with the arm's depth | 0 → 0.83 | none → 3.9 / 5.3 **miss** | none → 3.8 / 4.6 |
  | fourth, without | 0 → 0.83 | none → 3.9 / 5.5 **miss** | none → 3.5 / 4.6 |

  What is missing is the thinnest cable: 59 % of one 4.4 mm thick stands, and nothing of one of 3.2 mm. On the third table one
  tube has a wrong end of 7 cm. Its two fixed cameras stay 2.8 degrees and 13 mm apart: their pictures share too little to
  go by, so the scan leaves them as they are and says so in its log.
- **The truth for the lab lies between the two readings:** 1 of the second group's 12 fixed cameras has too little on the
  table to go by, 3 of the first group's 12, and 3 of 8 on our own days.
- **The first two tables with the repair (worked on, no independent figure):** 0.95 and 0.74 (**miss**) stand, 0.99 of the
  second without the arm's depth. Measured 1.8 / 109 and 3.5 / 135 mm (3.6 / 125 without), all **misses**; estimated 21 / 55
  and 121 / 206, both **misses** (1.8 / 8.3 without).
- **On a table with cables a wrong tube beside them is still common.** Of six made-up ones (these four and two known ones,
  where measured tubes are 0.9 to 1.3 mm off at the median) three have one, 8 to 10 cm long and 9.5 to 13 cm from every cable,
  and a fourth has the wrong end of 7 cm. With the arm's depth one has another of 13 cm, 16 cm from every cable.
- **On a table without a cable there is none:** 0 on 30 made-up ones, with the arm's depth and without, eight of them read once,
  and 0 on the one re-scan. On the 22 known ones the scan before drew 2 on two tables with it, and 6 on three without. All
  30 and the re-scan were built again after the two repairs of 2026-12-28 (guesses in the air, guesses inside things): 0 again,
  with the arm's depth and without.
- **One known table is worse on the ruler and better to look at.** On it the covered share falls from 0.80 to 0.74 with the
  arm's depth and from 0.79 to 0.73 without. 24 cm of the one tube for its cable bundle were guessed inside the column, where no
  camera could see them. Now they stand before the column, in full view of the right camera. But there they are 12 mm instead of
  8 from the nearest true cable (median; at most 28 instead of 18), so the cables at the back of the bundle no longer count as
  covered.

**What a judge saw, and what is still wrong.** An AI agent, no person, that knew nothing of the work got the photos and both
scans of each day, the one before this amendment and this one, as A and B in random order, without being told which is which:
both fixed cameras, close-ups of the cables, two side views. It chose the new one every time. Wrong in the new ones:
- **2026-12-20, full scan ("by far"):** the lower blue bundle is in short pieces with loose ends, the loops are open at the
  bottom, two strands came as one thick one. The black hanging cable has loose ends, the black one by the cable hole a gap,
  where its upper piece runs off along the black box. From the side a blue one makes a sharp zigzag.
- **Its re-scan ("by far on the table; the hanging part is poor in both"):** the hanging blue cables are three separate
  pieces in the air, a black bar goes through them, the black loop is an open "C", the black cable stops at the table's edge.
- **2026-12-15 ("clearly, but with invented and wrong pieces"):** from the right, a thick straight blue bar and a much too thick
  blue "Y" in the air; a blue stub on the big loop, whose left side is twice too thick; three hooks; two black cables partly
  pale grey; two loose black sticks by the table. **The bar, the "Y", the stub and a sharp peak are gone since** (item 2). The
  two sticks are still there (item 6).
- **2026-12-03, as recorded by default ("clearly, but not by far"):** the column's cable stands twice on its upper bend (7 cm
  of the left picture) and ends in a small curl in the air. The table's cable has a small kink at the edge.

**A second judge, for the two repairs of 2026-12-28.** Again an AI agent that did not know which build was which. It compared
the state before them with the state after. 2026-12-15 is "clearly" better in the left photo, "by far" in the right one and in
one side view, and about equal in the other. About 9 pieces in the air became about 5. One place was slightly better before: a
short true piece of the black cable to the cabinet. On 2026-12-20, full scan and re-scan, it saw no difference.

**Then all real days.** None of them is independent now: 2026-12-15 was until 2026-12-28, 16:56, and its column shows the state
after the repairs made on it. The others were looked at while the code was written. 2026-12-03 stands here twice, because a scan
is recorded without the arm's depth unless one asks for it. 2026-12-18 is missing: its calibration file was wrong, and its
figures follow from a build with the right one.

| | Limit | 2026-12-15, full scan | 2026-12-20, full scan | 2026-12-20, re-scan | 2026-12-03, as recorded by default | 2026-12-03, with the arm's depth |
|---|---|---|---|---|---|---|
| stands, left | 0.85; 0.70 on 12-15 and 12-03 | 0 → 0.66 **miss** | 0.36 → 0.88 | 0.02 → 0.83 **miss** | 0 → 0.88 | 0 → 0.91 |
| stands, right | the same | 0 → 0.85 | 0.26 → 0.84 **miss** | 0.23 → 0.83 **miss** | 0.995 → 0.98 | 0.995 → 1.00 |
| on a wire, now | 0.95 | 0.86 **miss** / 0.96 | 0.98 / 0.98 | 0.92 **miss** / 0.96 | 1.00 / 1.00 | 1.00 / 1.00 |
| longest run beside a wire, now, mm (0: none over 30) | 30 | 100 **miss** / 73 **miss** | 38 **miss** / 0 | 0 / 0 | 0 / 0 | 0 / 0 |
| tube on a seam, shadow or mirror image, now, mm | 10 | 0 / 0 | 0 / 5 | – | 0 / 0 | 0 / 0 |
| area on a wire, now | 0.90 | 0.67 **miss** / 0.92 | 0.95 / 0.95 | 0.82 **miss** / 0.93 | 0.96 / 0.996 | 0.96 / 1.00 |
| still flat paint, left | 0.05 on 12-20 | 0.13 → 0.01 | 0.03 → 0 | 0.01 → 0 | 0.22 → 0.16 | 0.22 → 0.08 |
| still flat paint, right | 0.05 on 12-20 | 0.37 → 0.03 | 0.14 → 0.02 | 0.14 → 0.01 | 0 → 0 | **0 → 0.02, worse** |
| wire paint on the table's top, cm² | 15, full scan of 12-20 | 148.4 → 15.7 | 43.7 → 12.5 | 51.1 → 17.6 | 8.4 → 6.1 | 8.4 → 7.9 |
| tubes | – | 0 → 25 | 5 → 28 | 6 → 21 | 1 → 3 | 1 → 4 |
| their length, m | – | 0 → 6.57 | 1.30 → 6.43 | 0.34 → 3.92 | 0.58 → 0.76 | 0.58 → 1.18 |
| estimated part of it, now | – | 44 % | 45 % | 29 % | 62 % | 54 % |
| loose ends in the air, of all ends now | 0 on 12-20 | 0 → 9 of 50 | 6 → 31 of 56 **miss** | 12 → 14 of 42 **miss** | 0 → 1 of 6 | 0 → 1 of 8 |
| stood before and is lost, cm | – | 0 | 28 | 0 | 17 | 7 |
| blue stands, now | – | 0.73 / 0.91 | 0.88 / 0.94 | 0.84 / 0.90 | – | – |
| black stands, now | 0.75 on 12-20 | 0.54 / 0.59 | 0.88 / 0.72 **miss** | 0.73 **miss** / 0.74 **miss** | 0.88 / 0.98 | 0.91 / 1.00 |
| white stands, now, right | – | 0.56 | 0.84 | 0.94 | – | – |
| the three blue cables that hung as tubes before, mm off in space on the same points | 1 more than before | – | 1.8 / 2.7 / 2.6 → 2.7 / 3.5 / 3.5 | 1.9 / 3.3 / 1.7 → 2.6 / 2.4 / 2.5 | – | – |
| wire looked through, right picture, mm | 0 | – | 0 → 127 **miss** | 0 → 0 | – | – |

- **2026-12-03, as recorded by default,** has its long cable in both pictures now, a hair less in the right one (0.995 → 0.985).
- **Guessed in the air** (`docs/metrics.md`, "Wires"), before the two repairs of 2026-12-28 → now, on whole builds. Beyond a
  cable's last known end: 2026-12-15 1256 → 988 mm, 2026-12-18 852 → 764 mm. Between two known stretches: 248 → 316 mm, so
  more, and 68 → 68 mm. **2026-12-20's full scan did not change:** 1320 and 208 mm are still guessed in the air, 0.57 m of it in
  one black cable that only the right camera sees.
- **What the two repairs changed in the pictures.** 2026-12-15's right one gained (0.79 → 0.85), its left one lost a little
  (0.672 → 0.658). Its longest run beside a wire in the left picture grew from 65 to 100 mm. It is the same 33 px of the
  picture, but longer in space, because that tube now goes over the cup and not through it. 2026-12-03 as recorded by default
  gained on the left (0.83 → 0.88).
- **With other random numbers,** three more builds each, made before the two repairs of 2026-12-28. 2026-12-20: 0.85 to 0.91
  stand on the left, 0.82 to 0.85 on the right (limit 0.85: one and three **misses**); on a wire on the right are 0.93 to 0.98
  (limit 0.95: two **misses**). Worse than with the scan's own numbers: in two of the three a guessed end of a black cable, 9
  and 12 cm long, lies beside the wires at the foot of the hanging bundle, with a measured piece of 4 to 5 cm; on the left a
  measured piece of that length does in all three. The hanging blue cables lie up to 4 mm farther off. The count of jumps is 2,
  3 and 2. Looked at: five are the one cable with two names and two traces that touch. In one start two tubes go on through the
  strap into a strand that is traced as another cable; that part is estimated, because no picture shows which strand goes on
  where. 2026-12-03 with the arm's depth: 0.88 to 0.92 and 0.93 to 1.00, nothing beside a wire.
- **The last repairs made worse,** against that morning's build: 2026-12-03 with the arm's depth, left picture, 0.98 → 0.91
  (27 px at the black panel's edge are gone); 2026-12-20, the arm's fourth picture 0.83 → 0.77, black in its second 0.80 →
  0.73.
- **No cable jumps to another one** in these scans. The count says 1 for each scan of 2026-12-20: one cable, traced under two
  names.
- **Not all of that wire paint is wire.** The count takes every dark or blue picture on the table: 2.8 of the re-scan's
  17.6 cm² are the shadow at the edge of the grey cap, a real thing that is no part of the re-scan and keeps its picture on
  the table.
- **Wire looked through:** the 127 mm are 97 mm of a real black cable that was never traced, and a measured tip of 30 mm. With
  the other random numbers it is 244 to 259 mm, that same cable being 97 to 101 of them. Among the cables kept for a re-scan
  (item 7) the 127 mm fall to 0. In one of the arm's pictures the marks still count 306 mm there, because their own alignment
  of that picture is off by 3.6 degrees and 17 mm; without it 192 mm fall to 0. The marks stay frozen.
- **Wires inside things: 0 mm now on all six real builds.** Before the rule of item 2, 50 mm of the column's cable ran inside
  the column on 2026-12-03 as recorded by default and 62 mm with the arm's depth, and 58 mm of one cable inside the grey
  cylinder on 2026-12-15, all of it estimated. On the made-up table with the bundle at the column it was 244 mm with the arm's
  depth and 246 without; 38 mm are left both ways, and those are measured.
- **What the rules against wrong tubes cost,** since the first complete version of 2026-12-27: 2026-12-20's left picture went
  from 0.91 to 0.88. 2026-12-15's right one went from 0.84 to 0.79, and is at 0.85 since the two repairs of 2026-12-28. The
  re-scan gained 0.01 on the left and 0.02 on the right.
- **Time.** Amendment 15, item 9, has it for both amendments together. This one alone took 4.1 s in a full scan on
  2026-12-27 (43.0 → 47.1 s on 2026-12-20, limit 3: a **miss**) and 1.1 s in a re-scan (limit 1.5). Since then the solving
  takes a third of the time (14.5 → 4.3 s), and the build waits for the wires on none of these days. What is left is mostly
  the model's questions, 1.4 to 3 s of the graphics card. They stay: a wrong tube is worse than a second.
- **Place in the fixed pictures,** 2026-12-20, measured stretches, median / 95 %: left 0.80 / 4.78 px, right 0.50 / 3.64 px
  (limit 1.5 / 4, so the left one's 95 % **misses**). Size of all wires: 22,280 triangles (limit 60,000).
- **Five of the arm's pictures** were marked too; the scan has read them. 0.78, 0.86, 0.86, 0.77 and 0.89 of their wires stand
  (limit 0.85: two **misses**), and 0.92, 0.96, 0.92, 0.89 and 0.99 of the tubes are on a wire (limit 0.95: three **misses**).
  In four of them the long cable on the table runs 86 to 117 mm beside the real one (limit 30: four **misses**). None lies on a
  seam or shadow. Each picture was first moved once, by at most 2.4 mm and 0.4 degrees, to fit best. A run that read neither
  them nor their neighbours was made on an earlier state only: 0.69, 0.82, 0.77, 0.75 and 0.92 stood, 0.89 to 0.97 on a wire.
- **Strands** counted at three places of each fixed picture, tubes / wires, 2026-12-20: left 7/7, 5/5, 3/6, right 5/5, 5/5, 5/5
  (limit: within 2, so the third **misses**). Re-scan: left 1/7, 1/5, 4/6, right 4/5, 4/5, 4/5. The first two **miss**: the
  robot stands before most of the left ones.
- **The two scans of 2026-12-20 against each other:** 45 % of the full scan's tubes have one of the re-scan within 8 mm, 73 %
  the other way round (limit 85 %, a **miss**; part of it is what the robot hides in the re-scan).
- **Made-up tables with known wires.** They were used while working, so they are no independent check. Error in space, median /
  95 %, mm; covered: of what a picture shows. The sixth one of this set has no wires and gets no tube.

  | Table | Measured (limit 3 / 8) | Estimated (limit 10 / 30) | Covered (limit 0.80) |
  |---|---|---|---|
  | 1 | 1.6 / 200 **miss** | 265 / 791 **miss** | 0.47 **miss** |
  | 2 | 2.0 / 26 **miss** | 17 / 219 **miss** | 0.57 **miss** |
  | 3 | 4.7 / 29 **miss** | 12 / 121 **miss** | 0.51 **miss** |
  | 4 | 0.8 / 4.3 | 28 / 106 **miss** | 0.84 |
  | 5 | 0.9 / 5.1 | 24 / 167 **miss** | 0.65 **miss** |

  On table 3 the rules against guesses in the air cost a guess of 304 mm that was right by chance: 0.31 instead of 0.32 of its
  hanging wires that a picture shows are covered, and 0.30 instead of 0.32 of all of them.

  **So an estimated stretch looks right from the cameras and can be centimetres off in depth,** on table 1 decimetres.

**5. Tried and left out.**
- **A height searched for each piece by itself:** right in the picture it came from, from the side a heap of sticks.
- **14 hand-set terms for "is this a wire", or the line's look alone:** 0.83 to 0.96 on unseen scenes (1: every wire ranks above
  every other line), with the model's answers 0.95 to 1.00.
- **Joins limited by the angle between two ends:** the round loop stayed open.
- **Other orders of the work, none clearly faster than the one kept (+4.1 s):** placing the arm's pictures beside the fit +13.5 s,
  the question before the objects +5.2, beside the fit +4.1, the pictures prepared for it during pairing and registration +4.0.
- **A thin cable's own line beside a wide dark one:** it found the thin black cable beside the tripod, but doubled glossy
  cables. In whole scans 2026-12-20's right picture went from 0.83 to 0.81 and 2026-12-03's left one from 0.98 to 0.84.
- **Telling touching strands apart by the grey stripe between them:** a single glossy cable has the same stripe.
- **Moving a stretch that a camera looks through, instead of cutting it:** of 30 such points 12 have no clear place within 30 mm
  and 13 only one 28 mm off, with five or six kinks. So it is cut, which costs 0.016 of the left picture of 2026-12-20.
- **Cutting off every cable past the table's edge** where the scan has built nothing under it (it would take the two black
  sticks of 2026-12-15, item 6): 2026-12-20 would fall from 0.882 to 0.857 on the left and from 0.844 to 0.807 on the right.
- **Removing every guessed end that only keeps its last distance:** 2026-12-03 would fall from 0.831 to 0.654 on the left, and
  2026-12-20 to 0.827 and 0.807.
- **One width for black cables as well:** five black tubes became a quarter to a third thinner than measured. Of 13 black,
  grey and white lines of known width none had been read over 0.1 mm too wide; of 23 coloured ones 4 were over 1 mm too wide.

**6. What it cannot do.**
- **About half of the length is estimated,** 54 to 62 % on 2026-12-03, 29 % in the re-scan. On 2026-12-20 four short tubes
  of 35 to 78 mm are guessed from end to end. The tangle beside the robot is assumed to lie on the table.
- **Two black sticks float beside the table on 2026-12-15.** This is known. Only the right camera sees these cables. They lie on
  a real surface past the table's edge that the scan does not build, so in the scan nothing is under them.
- **A measured piece inside a thing stays where it is.** There are 38 mm of it on one made-up table and 68 mm on another, there
  only with the arm's depth.
- **A wire that only the arm's pictures show** gets a tube only if it lies on the table, is bent and longer than 12 cm, and is
  within 0.85 m of the robot's foot. What is straight on a table is taken for an edge.
- **Strands that touch are read as one:** several black ones beside the wheel are missing. At loose ends the wire really goes on.
- **A re-scan** sees only what the robot leaves free. Of the full scan's cables it keeps those that its own pictures show
  unchanged, with what the robot hides of them (item 7).
- **"No cable, no tube" can cost a table its only cable** (item 2). And beside a sure cable, a line on a thing the scan has not
  built can still get a tube. The limits were found on made-up tables.
- **Wrong on 2026-12-20, seen from the arm:** the long cable's run beside the real one (item 4) is where it leaves the table
  towards the next bench. All of that is estimated. In both fixed pictures it looks right.

**7. A re-scan takes over the last full scan's cables (`wirekeep.py`, added 2026-12-29).** A full scan is a still of the two
fixed cameras and a sweep of the arm's. A re-scan is the still alone, so it sees less, and it lost the blue loops.
- **What is kept.** A full scan writes its cables, as they stand in the end, into the folder of `--pair-dir`, one file for each
  calibration, with both fixed cameras' grey pictures, the robot's masks, the depth and the cameras' places. Left out is what a
  depth camera looks through or the arm's pictures deny: about 0.6 of 6.4 m on 2026-12-20, 0.5 of 6.6 m on 2026-12-15, 0.2 of
  1.2 m on 2026-12-03 (with the arm's depth). The next full scan replaces the file; if its cable step fails, the old one stays.
- **Does it still lie there?** The fixed cameras stand still, so an unmoved cable looks the same at the same pixels. Each
  camera's old and new picture are compared across the cable, 17 px wide, every 4 mm, over 8 cm (correlation at least 0.97).
  - Unchanged somewhere and changed nowhere: the cable comes along whole, with the parts the robot hides. That is the last state
    anybody knows. A gap of less than 10 cm that the full scan had not stored is closed by a straight, assumed piece.
  - Changed over 2 cm or more: the whole cable is dropped. Changed over less: that bit is dropped, and a hidden piece comes along
    only up to 20 cm between two unchanged stretches, up to 8 cm beside one. The same holds where something stood before the
    cable at the full scan and is gone now, as nothing can be compared there.
  - Hidden from end to end: it stays out.
- **What the re-scan takes:** only stretches where it has no cable of its own, and no cable stands twice. A black cable gives no
  depth, so a still alone lays it onto the floor behind it, up to 24 cm too far, and calls it sure. In the photo it is on the
  same line as the full scan's right one. There the re-scan's own stretch gives way to it, unless both cameras show it and most
  of it is measured. It also stays where a kept cable lies beside it in space, or where none would come in its place: that left
  holes of 2 to 3 cm. The arm's sweep pictures, which a re-scan doesn't have, were asked which is right: of the own ones that one
  camera shows or that are assumed, 6 of 6 clear cases were wrong; of those both cameras measured 1 was right, 1 wrong, 2 alike.
- **Where the two meet:** if one ends because the other goes on, the guessed end is moved along its camera's rays until they
  touch. A hole of up to 2 cm inside a cable that comes along whole is closed, also where another one crosses it, but not where
  another one ends. A piece of up to 5 cm with a loose end stays out, and one of up to 20 cm with two, if its cable was stored in
  pieces.
- **What it brings.** Share of the visible wires that stands as a tube, and of the tubes that is on a wire, left / right picture.
  Item 4 shows the re-scan before this. A loose end is new if the full scan has no end within 2 cm of it.

  | Re-scan | Stands, before → now | On a wire, before → now | Tubes, before → now | Loose in the air, of all ends | New ones |
  |---|---|---|---|---|---|
  | 2026-12-20 | 0.829 / 0.835 → 0.829 / 0.890 | 0.918 / 0.963 → 0.918 / 0.960 | 21 (3.92 m) → 26 (4.94 m) | 14 of 42 → 11 of 52 | 8 → 4 |
  | 2026-12-15 | 0.329 / 0.706 → 0.553 / 0.777 | 0.698 / 0.951 → 0.803 / 0.992 | 18 (3.70 m) → 30 (5.57 m) | 4 of 36 → 9 of 60 | 2 → 2 |
  | 2026-12-03 | 0.861 / 0.882 → 0.855 / 0.882 | 1 / 1 → 1 / 1 | 2 (0.64 m) → 3 (0.94 m) | 0 of 4 → 0 of 6 | 0 → 0 |
  | 2026-12-03, a later take | 0.861 / 0.882 → 0.851 / 0.997 | 1 / 1 → 1 / 1 | 2 (0.64 m) → 4 (0.66 m) | 0 of 4 → 0 of 8 | 0 → 0 |

  **The first three rows are the best case:** the full scan had used the same still that the re-scan is made of. Only the fourth
  is a still that the full scan never saw. The left pictures of 2026-12-20 and 2026-12-15 still miss item 4's limits. Full scans
  are unchanged. Time, for this step alone: 0.15 s in a re-scan (on the RTX 5090's machine, with other jobs beside it), 0.03 s in
  a full scan. No whole re-scan was timed again.
- **What it took to get there:** the first version took only the parts of a cable that the robot leaves free. On 2026-12-15 21 of
  66 ends then hung in the air, 12 of them new. The pictures that the shares above are counted in don't show that; from the side
  it is the first thing one sees. What hangs loose now hangs loose in the full scan too, up to the new ones in the table: above
  all the two black sticks beside the table on 2026-12-15 (item 6) and the short black pieces at the power strip. They come along,
  so on that day the share of loose ends is higher than before (15 % instead of 11 %).
- **What a judge said** who did not know which was which (the fourth blind look, at the photos, both pictures and views from the
  side, against the re-scan before all this): the new one is better on all three days. By far on 2026-12-15, where both blue loops
  and the black one now stand; clearly on 2026-12-20, where the hanging blue cable is no longer three floating pieces; a little on
  2026-12-03's later take. He saw the state before the last repair, and named a hook and pale lumps at the foot of 2026-12-20's
  blue cables and a gap above 2026-12-15's loops. The hook and the gap are gone since. The lumps are the full scan's (item 8).
- **Moved cables:** on two simulated tables (six re-scans; cables 10 and 20 mm aside, bent at one end, taken away) 0 mm of a
  moved one came along. In five of them the full scan had 0.4 to 1.6 m of tube at the old place; in the sixth it had none, so
  that one shows nothing. **No real cable has been moved for this test yet** (item 8 lists the recordings).
- **Unmoved for real:** between two recordings of 2026-12-20, a minute apart, no cable of the full scan was moved. The pictures
  show 4.56 of its 6.04 m as they lay, and 1.81 m came along. For that both scans must start from the same correction of the
  tripods' places, which the pair folder keeps. While each made its own, their pictures were compared at different pixels, and
  every cable was dropped.
- **Moved in the computer,** against the recordings of three days: 5 to 200 mm aside, never kept where a camera sees it. One end
  bent away by 20 mm: where a camera sees it, at most 1.7 % of the length is kept and more than 6 mm wrong. Not moved: 77 to
  94 % counts as unmoved, the rest is dropped to be safe.
- **Moved only where nobody sees it: then the re-scan shows the old place.** That is the price of a whole cable. On two simulated
  tables 16 to 21 cm of a cable were moved by up to 40 mm behind the robot. On one 32 mm of tube then stand where the cable no
  longer is, all that the full scan had there; on the other none, as its full scan had none. In the computer, one end bent by
  20 mm: up to 256 mm wrong, at most 7 % of the length; with the robot elsewhere up to 416 mm, at most 10 %.
- **The one case it can't see although a camera shows the cable:** moved exactly towards or away from the only camera that sees
  it, about 1 in 100 of all directions. The worst day still keeps 44 % of the length at 10 mm, 21 % at 20 mm and 9 % at 50 mm.
- **A full scan's mistakes come along too,** also in its hidden parts. On one simulated table where nothing was moved the re-scan
  has 1638 mm of tube right and 863 mm more than 6 mm beside the cable, just as its full scan (1634 and 862). Without the
  taking over it had 1452 and 491. Of the 559 mm that came along there 373 are wrong.
- **Not shown:** the arm's pictures can correct where the fixed cameras stand (amendment 18). No table with cables got such a
  correction, so nobody has seen this part work together with it.
- **A bumped camera** is noticed by its picture's corners, from half a pixel or a quarter of a degree on (8 of 8 tries). Then its
  picture is not asked, and 32 to 100 % of what is kept is left. A bump of about 0.1 degree was missed on one camera. With one
  camera bumped, at most 2.5 % of a bent cable is kept where the other sees it.
- **Other light** (twice or half as bright, one lamp off) let no moved cable through, and of a bent one no more than the same
  light. A sharp shadow or a new thing beside a cable can drop it. With the robot elsewhere (14 places) 27 to 71 % is kept at the
  worst place, 66 to 85 % on average, and of a bent cable at most 4.0 % where a camera sees it. The aim was 3 %.
- **Tried and left out:** comparing each cable's place with the new picture's lines (it kept only 7 to 44 % of unmoved cables,
  and loosened up to 15.7 % of moved ones); the kept one always wins (2026-12-20's left picture falls from 0.829 to 0.783); the
  own one always wins (wrong loops stay); closing gaps of up to 13 cm (the straight piece was up to 21 mm beside the cable).
  **Not done:** no recording was made for this (item 8 lists them).

**8. For whoever goes on.**
- **The marked pictures were made by eye before any build of this code, and are frozen.** Do not mend them to fit a scan.
- **First what the judges would repair next** (items 4 and 7), all of it in the full scan already: on 2026-12-20 the gap and the
  chopped, doubled pieces under the blue loops; on 2026-12-15 the star of short, cut blue ends at the cabinet's foot and the
  loose end of the big blue loop.
- **Then what hangs loose:** a re-scan's loose ends are now nearly all the full scan's. So repair them there, first the two black
  sticks beside the table on 2026-12-15 (item 6).
- **The recordings to make when somebody is at the robot again:**
  - one full scan;
  - two re-scans with nothing touched;
  - then one re-scan for each of these: one cable moved by 5 mm, by 10 mm, by 20 mm and by 50 mm; one cable moved at one end
    only; one pulled along itself; one taken away.
- **Then the distances:** more of the estimated half measured, first where the long cable leaves the table (item 6).
- **And show the scan's own warnings on the headset** (item 2). It shows only the calibration's.

## Amendment 17 (2026-12-28): round, hollow and open things

Amendment 15 left whole kinds of things with none right: plates, bowls, rolls of tape, torches, mallets, mugs, brackets,
screwdrivers (its item 10). This one gives round and open things a shape of their own kind instead of a box or a hull. Recordings
and simulated tables only; nothing ran on the robot. Spike numbers, not in `results/`, so not citable.

**1. What you notice.** On the 28 made-up tables the rules were made on (the fair figures are in item 7), 209 things that count
(`docs/metrics.md` section 12), with / without the arm camera's depth:
- **Right: 74 -> 101 / 64 -> 68.** 27 / 6 things came right, 0 / 2 were lost. Every side within 20 mm: 153 -> 160 / 142 -> 143.
  Missing: 9 -> 9 / 25 -> 25. Joined to a neighbour or in pieces: 16 -> 16 / 8 -> 8.
- **Most of the gain needs the arm's depth,** which is off unless recorded with `arm_depth=true` and was never tried at the robot.
  Without it no bowl and no roll of tape is right, and two things were lost: a can is now 6 mm too high, a cup 7 mm too low.

| kind | things | right, with the arm's depth | right, without it |
|---|---|---|---|
| plates | 8 | 0 -> 6 | 0 -> 1 |
| rolls of tape | 9 | 0 -> 5 | 0 -> 0 |
| bowls | 8 | 0 -> 3 | 0 -> 0 |
| torches | 7 | 0 -> 3 | 0 -> 2 |
| cups | 14 | 3 -> 7 | 2 -> 1 |
| mallets | 6 | 0 -> 2 | 1 -> 2 |
| balls | 14 | 7 -> 9 | 5 -> 6 |
| mugs, brackets, screwdrivers | 25 | 0 -> 0 | 0 -> 0 |
| cans, bottles, vases | 40 | 21 -> 23 | 17 -> 17 |
| boxes, books | 71 | 42 -> 42 | 38 -> 38 |
| open boxes, a tray, a pouch | 7 | 1 -> 1 | 1 -> 1 |

**2. Plates, bowls and rolls of tape (`dish.py`, new).** A plate's dip is so shallow that a solid disc passed the tests. A roll's
hole shows in its outlines, so no solid passed and the hull stayed, too large.
- **Now** such a thing is one turned body with its inside. The width comes from the outlines (each picture may shift a little),
  the height from the depth at the rim plus 1.5 mm, the inside from each camera's own depth over the distance from the middle.
- **It is believed only** where the outlines are round, the inside rises to the rim in at least 65 % of the directions seen, and
  two cameras agree where it lies. The arm's depth counts as one camera and is asked first. Where the hole's bottom is the table
  and the top at least 10 mm wide it is a ring, else a dish with a wall of 2 to 12 mm.

**3. The arm looks into hollow things (`hollow.py`).** The fixed cameras look in at a slant and see a thin rim too low.
- **Now** the arm's depth pictures from 15 to 60 cm say how high the rim is, and where three of them see a surface 20 mm or more
  below it over a quarter of the opening, the thing is not left filled. Heights are taken over the table beside the thing in the
  same picture, so an error in the arm's place does no harm.

**4. Turned bodies by the arm's outlines (`turned.py`).** Two fixed outlines often leave open how thick a lying torch is.
- **Now** four to eight of the arm's outlines are fitted too. Each may be moved by at most 3 to 12 pixels, so they say what size
  and form a thing has, not where it is. This works without the arm's depth.
- Such a body is taken only where half of the arm's outlines have at least 70 % of their border on it, and where it is better than
  what was kept by 0.05 over all pictures and in no fixed camera's outline worse by more than 0.05.
- It can also replace a box that agrees with the fixed cameras, if it is worse in none of their depths by more than 0.05.

**5. Things of two bodies, a mallet for one (`solids.py`).**
- **The limits were too narrow for true shapes.** The thickest patch that only the shape or only the outline covers may now be 6.5
  mm instead of 4.5, the rim 1.3 mm instead of 0.6. On 124 good outlines of true shapes 94 % and 96 % lie within.
- A level top stands at the height the arm's depth measured. An end hidden in the other body no longer counts against a size.

**6. The lab's own days, and the time.**
- **The lab's own days** (2026-12-03, -15, -18, -20, a re-scan): of 84 measured sizes in 5 scans none changed. Of 36 outlines 2
  fit better, by 0.03 at most, and 0 worse: the white cup of 2026-12-15 twice, as cables in front of it are gone (amendment 16).
- **The time,** same recording and machine, before -> now: full scans 49.5 -> 50.0, 39.7 -> 39.9, 42.6 -> 42.8 s, re-scans 20.8 ->
  21.4, 23.6 -> 24.2 s. The limits (2 s and 1 s more) are held; made-up tables were not timed.

**7. The fair test: six made-up tables that nobody had opened.**
- **The target, written before anything of them was opened, is missed in five of its six numbers.** Of 45 things, with / without
  the arm's depth: right 13 / 10 (wanted at least 20 / 14), missing 4 / 6 (at most 3 / 6), every side within 20 mm 30 / 29 (at
  least 31 / 30). Of the bowls, rolls and torches 2 of 7 are right with it; a third was wanted.
- The scan before amendment 15 has 1 / 1 right, 13 / 8 missing and 12 / 14 within 20 mm. Nothing it has right is lost, and there
  is no wall, column or cable that isn't there. The state just before this amendment has 11 / 10 right, so this amendment adds
  little there; without the depth it wins a ball and loses a bowl.
- **Where it fails:** on two of the six tables (16 things, none right) the two fixed cameras' pictures have too few points in
  common (1 and 4). The cameras then stay where the recording puts them, 19 and 16 mm apart as seen from the arm, and for that
  reason the arm's depth is left out. The other four have 13 / 10 of 29 right. Of the three groups made for such tests this is the
  one where the arm's pictures match the fixed cameras' the most easily.

**8. What it cannot do.** Right with / without the arm's depth; the other figures are with it.
- **Mugs have no handle:** 0 / 0 of 14 right. 8 are 19 to 25 mm too short and right to 5 mm in width and height.
- **Brackets:** 0 / 0 of 7 right, 4 missing (before: 3). **Screwdrivers:** 0 / 0 of 4, 1 missing. **Mallets:** 2 / 2 of 6.
- **Books and boxes:** 42 / 38 of 71 right, as many as before. They are the largest group that is wrong (29 things); 25 of these
  are parts of their own and more than 3 mm off in length or width, 17 of them too large.
- A plate, bowl or roll that only one camera sees into keeps its old shape. Balls, plates, bowls, rolls and cups that are within
  10 mm come out 1.3 mm too narrow in the median.

**9. Tried and left out.**
- **A handle for mugs,** from the outlines, and from a bent bar looked for in the edges of two pictures from two sides: 5 of 14
  mugs got their length to within 5 mm, and none of 91 round things without a handle got one. But only 1 of the 14 came right, and
  of six with the *true* handle on our bodies 2: the bodies are off as well. It took 365 lines.

**10. What comes next; none of it is built.** Before all of it: look at the robot's first scan with the arm's depth.
- **The fixed cameras' places where `pair.py` finds too few points in common** (item 7). There 95 to 141 of the arm's pictures
  match each fixed camera, so they could put the cameras right. (Built in amendment 18, items 1 to 5.)
- **Then flat things.** Of 23 sides of books, boards and boxes that are 3 to 12 mm wrong, 10 have right outlines and the fit went
  elsewhere. With the arm's outlines beside the fixed cameras', up to 17 of the 23 would be right and 1 of 63 right ones wrong (an
  upper bound from saved outlines). **Then the mugs,** body and handle.
  (The flat things were tried and that number did not hold: no thing on new tables came right. Amendment 18, item 7.)

## Amendment 18 (2026-12-29): the arm camera puts the fixed cameras right, and a last try for things no shape fits

Amendment 17 failed on tables where the two fixed cameras' pictures have too little in common. This closes part of that gap. It
also gives things that no shape fits a last try, and has two steps that failed, two repairs and a new fair test. Recordings and
simulated tables only; nothing ran on the robot. Spike numbers, not in `results/`, so not citable. "With / without" means with /
without the arm camera's depth. "Right" is as in `docs/metrics.md` section 12.

**1. What it does.** The scan needs to know where each fixed camera stands. It starts from the recording's file and corrects it by
comparing the two cameras' pictures (`pair.py`). Where these share too few points, it mostly kept the file, right or wrong.
- Now it asks the arm camera, which saw the table from many sides. Its pictures share points with both fixed cameras, so one
  calculation gives the place of all three. The depth of the table then sets height and tilt, and each fixed camera takes half of
  the correction.
- The answer is kept for re-scans, which have no arm pictures. A later full scan ignores it and asks again.

**2. When it moves nothing.** It is asked only with exactly two fixed cameras whose own comparison was refused, or whose places
turn out to contradict each other (item 5a). The file stays when
- there are no arm pictures and no kept answer, or a fixed camera has under 1000 depth points;
- fewer than 4 arm pictures share enough points with a fixed camera, or a fixed camera shares fewer than 30 places with them;
- the correction is over 6 degrees or 50 mm, more than a calibration is ever off;
- it is under 1.5 degrees and under 8 mm. That is twice the step's own error (0.75 degrees and 4 mm, the median of 24 simulated
  tables), so a file that is about right normally stays;
- the arm's drawn outline then lies more than 4.3 pixels off in a fixed camera's picture, and further off than before.

If the calculation itself fails, the file stays too. After any "no", the older rule still holds: when the two depth pictures ask
for more than 3 degrees, both cameras are moved by that.

**3. What it brings.** There are 34 known tables: 28 used for building, and the six of amendment 17's test. Six of them ask for it.
- It moves the cameras on three. Their error against the true places falls from 1.91 degrees and 7.9 mm to 0.60 and 5.4, from 1.04
  and 14.3 to 0.95 and 3.6, and from 3.13 and 13.5 to 0.94 and 3.9.
- As a check it was also run on 27 tables where the two pictures agree on an answer and the scan doesn't ask it. It would have
  moved the cameras on 21, and on all 21 they came nearer to their true places in mm. The worst was still 11.2 mm off.
- On the six of amendment 17's test, right things go 13 -> 21 with and 10 -> 15 without the arm's depth, of 45. All of it is on the
  two tables where nothing was right: now 8 / 5 of their 16. Over all 34 tables it is 7 more with and 5 more without.
- One right thing is lost with the arm's depth: a bottle of 243 mm, 3.95 mm too short before and 4.87 now; 4.86 is allowed.
- On the other three nothing moves: one file is right, one correction is refused (item 4), and on one the right camera shares no
  point with the arm's pictures. That last file is wrong by 2.8 degrees and 12.9 mm, and stays wrong.
- The lab's five recordings of 15, 18 and 20 December get the same camera places as before, to the last digit. On 3 December too
  few arm pictures match, and the file stays. So **no real recording has shown yet that the step helps.**

**4. What isn't understood.** On one table the file is right (0.33 degrees, 2.4 mm), yet the step asks for 2.2 degrees and 19 mm.
Its own error estimate looks as good as elsewhere. The cause is unknown. Only the arm's outline stops it (0.95 -> 5.6 pixels).
- The outline may only refuse; it can't place a camera. When the cameras were moved until it fitted best, one camera's outline came
  down from 11 to 1 pixel while its place got worse, 3.3 -> 5.0 mm.
- So a wrong answer of about 10 mm that doesn't make the outline worse could pass.

**5. Re-scans and time.** A re-scan of a corrected table with the kept answer has 2 of 9 things right, and 0 of 9 without it.
- Where the two cameras don't contradict each other, the step isn't asked and costs nothing. 3 December, where it is
  asked and declines, takes 49.8 -> 50.2 s. A corrected table took 66.6 -> 84.9 s, 4 s of that for the cameras; most of the rest
  goes to fitting more things.

**5a. Where the two cameras contradict each other (added 2026-12-31).** On two simulated tables the comparison gave an answer that
was wrong. The cameras then contradicted each other, and the build left the arm camera out. Joining the arm's depth measures this on
every full scan anyway: how far apart the two put the same things as seen from the arm. Over 15 mm, the arm's pictures are now asked.
- The question starts from where the comparison left the cameras. If the answer is taken, the build registers, fuses and joins the
  arm's depth a second time. If not, everything stays as the first pass left it.
- After the move the two must be under 15 mm apart and under half of before. The checks of item 2 hold too.
- On the two tables the cameras' error against the true places falls from 3.32 degrees and 28.0 mm to 0.64 and 4.2, and from 0.92
  and 18.4 to 0.69 and 5.3. The arm camera is used again on both.
- **The things gain less than the places.** Right things go from 2 to 5 of 13, but two that were right are lost: a vase, whose turned
  shape is no longer taken, and a tin, now 5.3 mm too narrow. A post that belongs to the room also became an object.
- The builds took 80 -> 115 s and 84 -> 119 s. Asking and the second pass are 18 and 23 s of that. The rest is mostly fitting.
- Only these two of 92 known tables contradict themselves so. A first version asked at other signs of doubt (an uncertain comparison,
  an arm's outline that is off). It asked on 24 tables for the same two answers, so it was dropped.
- A scan without the arm's depth finds a contradiction only later, when it places the arm's pictures. Nothing is asked there.

**6. A last try for things that no shape fitted.** Such a thing was kept as the raw measured surface: open at the back, and often
too small or too large. Now a box, a turned body, or a few solids joined together is tried once more for it.
- **The judge is a camera that was left out.** The shape and the raw surface are both made again without one camera, and each must
  foretell what that camera saw. The cameras take turns; the arm camera counts as one. What a surface was built from can't judge
  it, because a raw surface always fits what it was made from, right or wrong.
- **The limits.** At least two cameras judge. In each, the outlines must overlap by 0.60. On average the shape must overlap by
  0.02 more than the raw surface and have a depth error 5 % smaller. No camera may speak clearly against it, and it may not leave
  many of the thing's own points over 10 mm away.
- **Open things stay open.** A camera that looked into an opening saw its inside, and so speaks against a closed shape.
- **What it brings.** With the arm's depth 8 more things come right on the 28 tables used for building (this step alone, on saved
  inputs). On the six of amendment 17's test it is 4 more with and 3 more without, of 45, measured before items 1 to 5 were
  joined. Nothing right is lost. Four things that were wrong before got a wrong shape. For new tables see item 10.
- **What it costs.** The lab's days and two normal tables stay within 0.4 s. Four crowded tables take 67.9 -> 76.4 s, 80.0 -> 88.5,
  84.3 -> 89.0 and 66.5 -> 67.2. The goal was at most 10 s for the worst (met) and about 5 for the middle one (missed, 8.5). It
  was joined all the same: right shapes come first, and normal tables pay nothing.

**7. What failed. Neither is joined.**
- **Sides of boxes and books by the arm's outlines.** Amendment 17 hoped for up to 17 of 23 wrong sides. On the known tables 8 of
  18 wrong things came right and none was lost, but one of its conditions had been read off those tables. On the six of amendment
  17's test it changed 8 things with and 8 without the arm's depth. None came right, and one right thing was lost: an open box of
  161 x 133 mm. Its length went from 161.5 to 158.6 mm, and the step for hollow things then chose an outside 9 and 11 mm too big.
- **Leaving the depth where the pictures put it.** Once the cameras' places are known, a later step (`register`) still slides and
  turns the two depth clouds onto each other. Letting it set only height and tilt brings the depth cameras nearer to their true
  places on seven of nine tables (on one 14.9 -> 2.4 mm). But right things fall from 28 to 24 of 49 on six tables with the arm's
  depth, and rise only from 7 to 8 of 21 on three without it. Doing it only after the arm's answer touches one table (1.95 degrees
  and 8.3 mm -> 0.41 and 2.6) and leaves one right thing fewer both ways. So the step stays as it was.
- The reason was looked at on one table only. There each fixed camera reads the things about 8 mm too far along its own line of
  sight, but the table right. At the true places the two clouds of one thing lie 9 to 17 mm apart, and the slide partly hides that.
  This comes from the simulated camera, not from the scan. It draws for every thing, by its material, how much too far it reads:
  1.5 to 4.5 mm for paper and card, 5 to 15 mm for everything else, from three real things each. Later measurements of the real
  cameras are lower, and for books they have the opposite sign. Tables from 41 on agree with those. Tables 10 to 40 are harsher
  than the real camera, and seven of the nine tables where the slide happens are among them. So the step is to be judged again on
  the newer tables, and no fixed number goes into the scan.

**8. Two repairs.**
- **A full graphics card could end a build** ("illegal memory access", 3 of 1516 builds). The drawing library's request for memory
  failed, the scan didn't recognise that error, and the next drawing broke the whole process. Now the scan gives back its spare
  memory and draws the picture once more from a fresh start. A build that the card still ends is repeated once in a new process
  and says so in its first line. Two builds with the error made on purpose, one cold and one in the warm server, repeated
  themselves and gave the same parts as an undisturbed build. Not shown: a card that is really full. After such an error the warm
  server ends, so the next re-scan may start cold.
- **A heap became one hollow thing.** A rim was looked for only at the highest tops, so one cup made a heap of five things one
  hollow thing. Now, when more of the heap lies outside the rim than inside, it is asked whether it is several things. This came
  out of the worst table of the new test (item 10), after that test was read. There right things go 3 -> 4 of 11 with the arm's
  depth and things joined with a neighbour 5 -> 2; without it 6 stay right. It acts in none of the other 70 finished builds and
  not on the lab's days. On this table the arm's depth still does harm (4 right against 6), and a small rim can still make a joined
  piece hollow.

**9. A known weakness: round things come out too low.** Median error of the height with / without the arm's depth, over 46 builds
each: cup -2.1 / -3.0 mm, bowl -1.4 / -6.2, vase -1.7 / -1.4, ball -0.8 / -2.2, bottle -0.3 / -2.0. Boxes and books are within 0.8.
The turned body ends in a sharp edge, but real rims are rounded. Seen from above, it meets the rim's outline only by ending early.
Boxes solve for that rounding. Letting turned bodies solve for it too was tried twice and is not joined. It brought the cups' mean
error over length, width and height from 1.96 mm to 0.99 and 1.37, but other fits slid with it: of 83 things on 27 tables the first
try won two and lost four, the second won one and lost five. The missing width has another cause. The outlines cut out of the
pictures end 0.1 to 0.8 pixels inside a round thing's true edge, by a different amount for each kind, so no fixed number is added.
Next to try: solve the sharp body as today, then free only its edge and its length, and keep that only where the outlines get better.

**10. The fair test: six new simulated tables, 44 things, opened once.** With / without the arm's depth:

| The scan | right | missing | joined with a neighbour | every side within 10 mm | within 20 mm |
|---|---|---|---|---|---|
| before amendment 15 | 4 / 2 | 5 / 9 | 6 / 2 | 9 / 13 | 20 / 23 |
| amendment 17 | 9 / 4 | 1 / 1 | 0 / 0 | 20 / 20 | 31 / 30 |
| and the cameras put right (items 1 to 5) | 16 / 10 | 1 / 2 | 5 / 1 | 30 / 27 | 32 / 32 |
| and the last try (item 6) | 17 / 11 | 1 / 2 | 5 / 1 | 31 / 28 | 33 / 33 |

- **The targets, both written before anybody opened a table.** Without the last try 16 / 11: met exactly with the arm's depth,
  **missed by one without it.** With the last try 18 / 13: **missed by one and by two.**
- The last try wins one thing both ways, a mallet: 16, 32 and 12 mm too large before, now under 2 mm on every side.
- Lost against amendment 17: with the arm's depth one case on the table with the heap, 26 mm too long and 16 too wide (22 and 13
  after the heap's repair). Without it nothing.
- **What this means:** on a table nobody has seen, about 4 of 10 things are right (to about 3 mm) and 7 of 10 have every side
  within 10 mm. Without the arm's depth, which is how a scan is recorded unless you ask for it, it is 1 of 4 and 6 of 10.
- The heap's repair (item 8) came later and is not in these rows. These six tables are known now; the next test needs new ones.

**11. The joined state on what was known before.**
- **The 34 known tables, 254 things.** With the arm's depth 114 of them were right with amendment 17, and 130 are now: 17 won, one lost
  (the bottle of item 3). Missing 13 -> 10, every side within 10 mm 158 -> 175.

  | tables | things | right before | right now |
  |---|---|---|---|
  | the five pilot tables | 30 | 21 | 21 |
  | 10 to 40 | 139 | 61 | 66 |
  | 41 to 46 | 40 | 19 | 20 |
  | 53 to 58 | 45 | 13 | 23 |

  Where the cameras stay as they are, 15 things changed, each of them a thing, or a piece of one, that no shape had fitted before:
  9 are right now, the other 6 were wrong and still are. Without the arm's depth 21 of the 34 tables are built,
  among them the three where the cameras move: 44 -> 53 of 169 right, none lost. Missing 26 -> 24, every side within 10 mm
  85 -> 96.
- **The lab's days.** All six recordings, and 3 December also without the arm's depth, come out the same as with amendment 17, vertex
  for vertex. One more day of the lab was kept aside and checked separately: also the same, with 2 of 6 things right in the full scan
  and 2 and 0 of 6 in its two re-scans. **So none of the gain on simulated tables has shown on a real recording yet.**
- **Things that lie on each other.** On the 46 simulated tables built so far this happens 21 times, always with two things. 19 of these
  pairs come out as two things with the arm's depth, 17 without. The lab's three books come out as three in all four recordings. But
  only one of the pairs is nearly flush (two tins, steps of 4 mm at the sides), and it comes out as one block. The day kept aside
  shows the same fault: of a stack that is nearly flush, two layers become one. Amendment 19 takes this up, together with flat
  letters.

## Amendment 19 (2026-12-29): flat letters, and things that lie nearly flush on each other

Amendment 18 left two kinds of things open. A flat letter was never found, and a stack whose sides are nearly flush came out
as one block. This amendment finds some of the letters, parts such stacks where a camera shows the seam, and fits all their
levels together. Simulated tables and recordings only; nothing ran on the robot. Spike numbers, not in `results/`, so not
citable. "With / without" means with / without the arm camera's depth, "still" a re-scan from a still picture alone. "Right"
is as in `docs/metrics.md` section 12; for the size it asks every side within 3 mm or 2 %. "Main" is the main branch since
29 December, with amendments 15 and 16.

**1. The tables, and what the repairs bring together.** Twelve new made-up tables have stacks, letters and round things. Six
were opened to build on (65, 66, 67, 69, 74, 75: "the open six"). The other six stayed closed for the test in item 8.
- Before the repairs, right on the open six were 16 of 45 with, 8 of 45 without and 2 of 36 still (one table has no still).
  Every nearly flush stack was one block, and every flat letter was missing.
- **With all three repairs 19 of 45 are right with, 11 of 45 without and 4 of 36 still.** Joined with a neighbour 12 -> 3,
  10 -> 1 and 12 -> 7, missing 4 -> 1, 5 -> 2 and 10 -> 8, every side within 10 mm 21 -> 30, 20 -> 30 and 8 -> 14. One right
  thing is lost (item 4). The repairs were built on these tables, so item 8 is the test that counts.
- On the tables known before nothing changes, with the arm's depth: every thing is as it was, 20 of 40 right on 41 to 46, 23
  of 45 on 53 to 58 and 3 of 7 on a pilot table. Four of these 13 tables were built with the final state, the other nine with
  its first version (item 6). On saved inputs the final rule leaves those nine as they were too. Without the arm's depth they
  were not built again.

**2. Flat letters (`low.py`).** A low thing had to be 5 cm wide at its widest place. A letter's stroke is 1 to 2 cm wide,
which reads as 2.8 to 5.4 cm on the scan's grid.
- **Now 2 cm on the grid is enough.** That is the least along which the step down at a thing's edge can be measured. Under 5
  cm wide, a thing may be no longer than 15 cm, so that a cable isn't taken for one.
- Such a slim thing is looked at last, and it hides nothing in the fits of the things beside it. So those stay the same,
  vertex for vertex.
- **What it brings:** eight letters, each scanned in three ways, are 24 cases, all missing before. Now 5 are right, 7 have a
  part of their own that is 5 to 19 mm wrong on its worst side, and **12 are still missing.** Nothing right was lost. The
  counts of right things elsewhere in this amendment include only letters 12 mm high or more.
- **What it can't do:** find a letter that no fixed camera outlines, or one that has grown together with the thing beside it.
- A low thing's raw surface can stand up to 10 mm too tall, because outlines seen from the side don't bound its top.

**3. The seam between things that lie flush (`divide.py`).** The lower thing shows no top, so the depth had nothing to part
them by. And one camera's answer "this is one thing" ended every question, even when that camera saw only the top one.
- **The first cutting of touching things is the same as in amendment 18.** One camera's "one thing" still forbids every cut.
  On 336 saved questions (198 with the arm's depth, 138 of re-scans, open things among them) every cut came out the same.
- **New: what stays in one piece is asked for joints.** A joint is where, in one camera's picture, two sure outlines of the
  segmentation model (SAM) lie one above the other, at most 12 mm apart in height, and the depth shows a real border between
  them. It makes the piece a stack with levels. One camera that sees the side is enough, whatever the other one says.
- The largest outlines that together hold 90 % of what a camera sees of the piece are its layers. What is left over is a
  detail of one of them, such as a label.
- **No joint where the lower thing stands beside the upper one.** Seen from above, most points of a lower thing that shows no
  top may not lie more than 12 mm outside the upper thing. Else it is an open bin or a round thing in front of a taller one.
- SAM is asked a few questions first. The pictures are asked in full where no camera then says "one thing", as before, and now
  also where an answer hints at several things. On the known tables that is 177 of 337 pictures with the arm's depth instead
  of 66, and 134 of 243 in re-scans instead of 46. On the lab's six recordings it is 26 of 38 instead of 12.
- **What it brings** (this step alone, on saved inputs of the known tables): of 27 touching groups that really are several
  things, 18 are parted or given a joint with the arm's depth, 15 before. In re-scans it is 7 of 19, 5 before. Single things cut
  in two are 1 of 140 and 2 of 116, the same ones as before, and no single thing gets a joint.
- **What it can't do:** find a seam that no camera shows, or one that the few questions give no hint of when a camera has
  said "one thing". A lower thing that shows no top and stands out further than 12 mm stays joined with the upper one,
  and so does a level less than 10 mm thick.

**4. The levels' sizes, all solved together (`levels.py`, new).** A joint is read on the sides of two things. Where one stands
out further than the other, the joint's height is wrong by that difference, here up to 7 mm. And every level was given the
sides of one common block.
- **Now** the sides, turns and joints of all levels are solved together, until what each level shows in the cameras, hidden by
  those above it, matches SAM's sure outlines.
- **It is used only if** these outlines tell every level from the others, and every outline then overlaps by more than 0.75
  and the worst one fits better than before. Otherwise the levels go to the older step for stacks, which starts from the
  joints as cut.
- **What it brings:** on the practice stacks that pass, heights come within about 3 mm, even from joints that are 5 mm wrong.
  The worst in a whole build was 4.4 mm.
- **What it can't do:** find sides that nobody sees (the lowest level stays 5 to 13 mm too small), or help a level without an
  outline of its own. It also makes boxes of round tins: their worst height error went from 1.0 to 3.1 mm on saved inputs.
- **What was right before and is lost:** one carton on table 66, with the arm's depth. It was 2.5 mm too short and is 3.8 now;
  3.7 are allowed. The cause wasn't looked for.

**5. How much hangs on the chosen numbers.** What other values do.
- **The joint's distance (12 mm).** At 6 mm five of the nine true joints are lost; at 20 and 24 mm nothing changes. It is also
  how far a lower thing without a top may stand out. In the true stacks half of its points lie at most 10 mm outside, which is
  not far from the limit, and only two known cases show that it is needed: an open bin (114 mm) and a screwdriver in a re-scan.
- **The share of a cluster that counts as a hint (0.2), and the hint's score (0.6):** at 0.1 and 0.4, and at 0.5 and 0.7, every
  cut and joint is the same. Only the number of pictures asked in full changes (115 to 222 instead of 177).
- **In the levels' fit three numbers are sensitive:** how well an outline must fit (`SAME`), how much of a level it must hold
  (`HOLDS`), and how much of the outline must be the levels' (`OWN`). Halved, a level can come out 10 to 20 mm wrong. They
  were set on the few stacks they are judged on, so **only the closed tables of item 8 judge them fairly.** `TRUST`, `EDGE`
  and `LIKE` hardly matter. `YAW` and `TOP` were not varied.

**6. Tried and left out.**
- **Joints in the first cutting too.** This was the first version of item 3, and it was withdrawn. "One thing" forbade only
  cuts between things that this camera sees both of. It won three right things on two tables (a torch on 53, a carton and a
  sponge on 74) and **lost five on two others:** a vase and a torch on 55, where a vase behind an open bin was taken for a
  stack, and two boxes and a tin on a pilot table. On table 45 it cut a cloth with a sponge on it into two wrong pieces.
- **Ending a low thing at its measured points,** against the 10 mm of item 2: without the arm's depth those points read plates
  7 to 13 mm too low.
- **A rule for letters that are too tall:** it would act on one letter only.
- **Solids for the letters that end as a raw surface.** The last try (amendment 18, item 6) already looks for them. On the
  two letters looked at, 6 to 30 % of the measured points lie outside what it finds, and 5 % is allowed.
- **A check that the last try's solids are in one piece:** it would lose a mallet that is right today.
- **A left-out picture as judge of one thing or two:** do two solids foretell it better than one? Single things gained as much
  from two solids as stacks did, so it can't tell them apart.
- **Letting a weak outline take back a camera's "one thing":** it cut a whole mallet in two in the first cutting. A weak
  outline is only a hint now: it makes SAM be asked in full and decides nothing.

**7. The lab's days, and the time.**
- Four of the lab's six recordings (15 and 20 December) show the same stack of three books, and the older step already parts
  it. The new one asks each book again and finds nothing more, so the new fit isn't used on any of the six. **All six come out
  the same as with amendment 18, vertex for vertex.**
- One more day of the lab was kept aside. It has a nearly flush stack of which two layers were one (amendment 18, item 11).
  **They still are,** as one block of 48.8 mm. It is the only real stack of this kind that nobody had built on. Every thing of
  that day has the same size as before: right are 2 of 6 in the full scan, and 2 and 0 of 6 in its two re-scans.
- **So no real recording has shown yet that these steps help.**
- **Time as at the robot** (warm server, one build each, no other build beside it), main -> now: 3 December 49.0 -> 50.5 s, 20
  December 42.4 -> 43.5 s, its re-scan 23.1 -> 23.5 s. The limits were 2 s more for a full scan and 1 s for a re-scan. The new
  questions take 0.6 s of it on 20 December and 0.5 s in the re-scan. The re-scan was timed without the full scan's cables,
  which add 0.15 s (amendment 16, item 7).
- **A crowded table takes longer:** table 66 59.2 -> 69.0 s. The fit takes 7.0 s of that, as it has more things to fit, and the
  new questions 1.7 s.

**8. The fair test: six new simulated tables, opened once.** The target, written before anybody opened a table, then the
scans, with / without the arm's depth:

| The scan | right | missing | joined with a neighbour | every side within 10 mm | within 20 mm |
|---|---|---|---|---|---|
| the target, in % of the things | at least 40 / 22 | at most 7 / 10 | at most 13 / 15 | at least 60 / 50 | at least 70 / 60 |
| main (amendments 15 and 16) | 12 / 8 of 39 | 3 / 3 | 10 / 11 | 17 / 15 | 22 / 22 |
| amendment 17 | 11 / 7 | 3 / 3 | 10 / 11 | 17 / 15 | 22 / 22 |
| amendments 18 and 19 | 15 / 9 | 2 / 2 | 6 / 6 | 23 / 21 | 27 / 26 |
| the same in % | 38 / 23 | 5 / 5 | 15 / 15 | 59 / 54 | 69 / 67 |

The target for the right things has a second half: with the arm's depth at least twice as many as main, and without it not
fewer than amendment 17.

- **With the arm's depth the target is missed.** Right things, joined things and both columns of sides are short by one thing
  each. And 15 is 1.25 times main's 12, not twice: main does better on these tables than we had reckoned.
- **Without it one target is missed:** 6 things are joined, 5 were allowed. The others are met.
- **Won and lost against main.** With the arm's depth five things are won and two lost: a book 5.1 mm too short, and a tin 3.5
  mm too short where 3 are allowed. Without it three are won and two lost: a board, and a cup 9.8 mm too low.
- **The stacks.** Main left four stacks, with seven seams, as one block each. Three seams are found, the same three with and
  without the arm's depth: the only one in a pair of cartons (both right now with the arm's depth, one without it), and one of
  two in two stacks of three. In a third stack of three, all books, none is found. So the step does less here than on the
  tables it was built on: with the arm's depth 10 joined things became 6, there (65, 66, 69, 74) 12 became 3.
- **On one table none of the ten things is right in any row,** because its two fixed cameras stay where the recording puts them, 2.0
  degrees and 15.9 mm apart. The right one shares four points with the left one and none with the arm's pictures, so no picture
  can put it right (amendment 18, item 2). The build's log says so; nothing warns the user yet. On the other five tables the
  cameras end 0.5 to 6 mm apart, and 15 / 9 of 29 things are right there, main's 12 / 8.
- **What this means:** on a table nobody has seen, about 4 of 10 things are right with the arm's depth and 1 of 4 without it, as
  in the test of amendment 18. 6 and 5 of 10 have every side within 10 mm. These six tables are known now; the next test needs
  new ones.

**9. What holds the scan back.** On 60 things of 8 newer tables the truth was put in for one thing at a time. Right are 29 as
it is, 28 with exact camera places, 31 with exact depth, 32 with exact outlines, and 44 with all three. So no single one of
them is what holds it back.

**10. What comes next; none of it is built.**
- A scan whose camera places no picture could check says so to the user (item 8).
- A re-scan takes over the full scan's shape of a thing whose pictures haven't changed, as it already does with cables.
- Letters whose height only the arm's depth tells.
- Round tins in a stack.
- Stacks that are still one block, in whole or in part: on three of the six tables of item 8, and on the lab's day kept aside.
- Boxes and books that are 3 to 7 mm too large.

## Amendment 20 (2026-12-29): the scan goes on while it is used, and a re-scan keeps what hasn't changed

A scan was made once, and after that the table had to stay as it was. Somebody who works in a simulation of the scan has to
hear what has changed on the real table. So the two fixed cameras now go on looking after the scan (`teleop_recon/live/`),
and a re-scan keeps everything that hasn't changed (`keep.py`). Simulated tables and recordings only; nothing ran on the
robot. Spike numbers, not in `results/`, so not citable. `docs/metrics.md` section 12, "The live scan", defines the figures.
The state is that of 30 December.

**1. The live scan.** `python -m teleop_recon live` takes a finished scan and writes a report for every pair of pictures,
about five a second.
- Each object of the scan is `there`, `moved`, `gone`, `hidden` or `unsure`. It has left its place only when that place is
  measured empty twice in a row. What stands in front of it only hides it.
- `moved` comes with the new place (`pose`), the error it may have, and `other_poses`: the other ends that fit as well. What
  can't be decided is `unsure` or `gone`, without a place. (Since 2026-12-31 `gone` waits for the search: ADR 0041, section 10.)
- What the scan doesn't have is `new`: at once as a rough hull, later as a finished part.
- Only objects are followed, not the table, walls or cables. The arm's camera is not used.
- **The worst case is a wrong place, and a `moved` or `gone` of a thing nobody touched.** A refusal costs nothing. So every
  rule below prefers `unsure`.

**2. The tables.** Twelve simulated tables were scanned and recorded again twice each after a change. In these 24 recordings
42 things of the scan were moved, turned or slid, 8 were taken away and 9 came. 65, 66, 67, 69, 74 and 75 were there while it
was built. 77 to 82 were opened once it stood, on 29 December; the repairs since then were made with them, so they are known
tables now. Six more, 83 to 88, were opened once on 30 December, with the code as it is now, and count as known from then on.
- *Right* is a place within 10 mm and 5 degrees. *Right with the others* means that `pose` or one of `other_poses` is.
- 7 of the 42 were only turned half round in place and fill the same space as before. All 7 stay `there`: seen from outside
  nothing changed. They are counted on their own; the other 35 stand elsewhere or otherwise than before.

**3. The fair figures: tables seen for the first time.**
- **77 to 82, on 29 December: of 21 changed things 7 right with the others (4 by `pose` alone) and 5 wrong.** 4 were refused.
  5 stayed `there`, 4 of them turned in place. Of 4 things taken away 3 were told `gone`. No false `moved` or `gone`.
- **83 to 88, on 30 December, in real time: of 18 things that stand elsewhere or otherwise 10 right with the others (5 by `pose`
  alone), 5 wrong, 3 refused.** The replay: 10 (6), 5 and 3, with the same five wrong. Two more were turned half round in place
  and stayed `there`.
  - The wrong ones: a stand 20 mm and half a turn off (the scan has it without its foot plate), a cloth 14 to 18 mm and half a
    turn, a tape measure 8 to 10 mm, a screwdriver 170 degrees, and a ball in the right place but turned by 36 degrees. None
    was more than twice as far off as it claimed.
  - 3 of 4 things taken away were told `gone`. **The fourth, a phone, was told `moved`, 588 mm away:** another thing was
    taken for it.
  - Nothing that nobody touched was told `moved` or `gone`, also not in 12 untouched recordings (3018 pairs). But one part of
    the scan that is no thing of its own was told `gone`: a third of it lies in a tape that was moved.
  - 4 of 5 new things were told; a ball was missed. 10 false `new` ones, 1 of them without `could_be`, for 2 s.
  - **All five targets set the evening before were missed:** no false `moved` or `gone` (missed by one); at most 1 wrong (5
    were); all taken away and all new told; a wrong start does no harm (item 7); the re-scan (item 9).
- **Against 77 to 82 a little more is right and as much is wrong:** 10 of 18 instead of 7 of 17, and 5 wrong each time. What
  the repairs gained on the known tables shows only weakly on new ones.

**4. The known tables, with the code as it is now.** The 35 things that stand elsewhere or otherwise:

| | right with the others | right by `pose` | wrong | refused | still `there` |
|---|---|---|---|---|---|
| in real time | 24 | 20 | 4 | 5 | 2 |
| replay, every search waited for | 25 | 16 | 4 | 4 | 2 |

- Of 8 things taken away 7 were told `gone`, in both. The eighth, a plate (75), stays `unsure`.
- No false `moved` or `gone` in either. The replay also had 31 recordings of tables nobody touched (7966 pairs): none there.
- In real time a cup (77) was 13.2 mm off and claimed 6.4 mm.

**5. What was wrong, and the rule now.**
- **Two things could be told into the same spot.** Now a thing has one place and a place one thing. What is found just over
  another thing stands on it.
- **A camera's own body hid what that camera sees,** and so did the arm for what lies far behind it, right beside its outline.
  Neither does any more.
- **A mug scanned without its handle was told half a turn wrong, without a doubt.** Its measured side is round; only its guessed
  back was not, and the guess decided the turn. Now the turn of such a thing is said to be unseen (`free_axis`). In the counts
  such a thing is right by the tilt of its axis alone.
- **A box stood on its end was not found.** Its rounded edges counted as faces to rest on, and crowded out the end. Now a face
  counts only if the thing doesn't tip from it when tilted by 6 degrees.
- **One look decided, and the depth's noise decides what one look finds.** Now a place is told once a second look, at later
  pictures, finds it too. If the two disagree, a third decides. Until then the thing is `unsure`. The first answer comes about
  0.4 s later (median), at most 2.6 s in the runs measured.
- **A round plate that nobody touched was told `moved`** in 1 of 6 runs in real time. Now a turn within what the search itself
  says it can't tell is no move.
- **A new thing was taken for a missing one, and the other way round.** What is longer or flatter than a missing thing is not
  that thing. A small patch may be a piece of a larger missing one, and says so (`could_be`).
- **The same thing stood in the scan twice,** as a slice inside another part. Such a slice is one part with the other now. The
  known tables had 5 of these, 1 is left.

**6. Two runs of the same code end differently.** The graphics card is not the cause: 181 questions asked twice gave the same
answers to 3e-6. The cause is which pictures are looked at when the machine is busy. One run that waited for every answer was
compared with two whose answers came one to four pictures late: 5 of 50 things ended differently. Wrong places were 4, 4 and 3;
without the last rules (the round side, the second look, the uncertain turn) 5, 6 and 5. **The second look made fewer wrong
places, but it did not make the runs more alike.** So replay and real time are both given above.

**7. Which end is which, and a start from the simulation.** Many boxes fit from both ends. A reader takes, of `pose` and
`other_poses`, the one nearest to its own copy. Without a start `pose` alone is often the wrong end. A program can also
hand on where its simulation has the things (`--starts`). A start is one more first guess for a thing that has left its place,
never a reason to look.
- With a start at the true place (replay) 23 of the 35 are right by `pose` alone instead of 16. With the others it stays at 25,
  and at 4 wrong.
- **With a start at a wrong place one more place is wrong: 5 instead of 4** (a sponge on 75, half a turn off). 24 are right.
- On 83 to 88 5 were wrong without a start, 6 with a right one, 6 with a poor one and 5 with a neighbour's place. **So a start
  helps to choose the end, and does not make wrong places fewer.**

**8. New things (`new.py`, `finish.py`).** In real time all 9 things that came were told, each without
`could_be`. So was one moved thing the scan doesn't have.
- 18 other `new` ones were false. 17 of them always named a known thing they could be; one, a moved screwdriver (78), did not in
  82 of its 96 reports.
- With `--pair-dir` a new thing also gets a finished part. On 29 December 3 of 5 on the first six tables did, after 34, 37 and
  65 seconds, while the reports went on. **None of the three was right:** a board in two halves, a bottle 3.9 mm too low, a
  cloth 10.5 mm too short. A build of the whole recording had the same faults. Not measured again.

**9. A re-scan keeps what hasn't changed (`keep.py`).** A re-scan has only a still of the two fixed cameras, so what it
builds itself is poorer than what the full scan built. Now what still stands keeps its shape and paint, what moved takes them
along to its new place, and only the rest is built. Of a moved thing's ends that look alike, the depth of the still decides;
before, the one that had turned least was taken.

Things right after a change, in every way (size, surface, place and turn):

| tables | re-scan before `keep.py` | 29 December, evening | now | their full scans |
|---|---|---|---|---|
| 83 to 88, seen for the first time | 7 of 86 | - | 19 of 86 | 24 of 88 |
| 77 to 82 | 23 of 82 | 40 of 82 | 38 of 82 | 40 of 84 |
| 65 to 75 | 17 of 87 | 33 of 87 | 33 of 87 | 38 of 90 |

- **It is no better than the full scan under it, and on new tables a little poorer.** The last rules made it no better either: 71 of 169 on the
  known tables, 73 the evening before.
- None of the 9 new things on the known tables is right.
- All 8 things taken away on the known tables are gone. On 83 to 88 the phone that was taken away still stands in the re-scan.
  Nothing that was put elsewhere there is left at its old place.
- A re-scan takes 18 s alone on the machine; before it were 38 s. A full scan takes 60 s.

**10. A full scan is as it was,** except for the things scanned twice (item 5). Before that rule every array of every part was
the same to the last bit as without the live scan, on five recordings of the lab and two of the simulated tables.

**11. What is still wrong or open.**
- **Wrong places: 5 of 18 on tables seen for the first time** (item 3), spread over four tables.
- **On the known tables 4 places are wrong.** In replay all 4 are on table 77, 10 to 16 mm off: a bottle in both
  recordings, a carton and a cup. That scan has its cameras 5.5 to 6.8 mm out of place. In real time one bottle is refused
  instead, and a sponge on 75 is half a turn wrong.
- **Three things are refused because the scan has their shape wrong,** by 10 to 65 mm: a carton (69) and a torch (74, both
  recordings).
- Heights: of the 28 places that are right or wrong in real time, the middle of the thing is 0.9 mm too high or low in the
  median, at most 8.5 mm (the carton on 77). Of several ends the nearest is counted.
- A letter that lies on something flat is pulled down to the table. A box turned by 10 degrees in place counts as near its old
  place.
- A thing taken away can stay `unsure` (item 4) or be told `moved` when another thing is taken for it (item 3).
- A moved thing can show up as `new` without `could_be` (item 8).
- **The full scan's shapes are the limit.** On 83 to 88 12 of 44 things were right in every way; on 77 to 82 it was about half.
  The worst edge of a thing was 7.2 mm off in the median, and more than 20 mm for 8 of 42. All four long screwdrivers were cut
  short (by 18 to 137 mm), both angle brackets had lost their flat foot plate (78 and 85 mm of it), a plate was 110 mm too long.
  2 things were missing.
- There is no live camera source yet (amendment 21 adds one), and nothing has run at the robot.

## Amendment 21 (2026-12-30): the live scan looks through the two Femtos themselves

Amendment 20's live scan reads recordings. At the robot `femtod` (amendment 5) holds both Femtos, and hands on only their
colour while it runs. Now it hands on their depth too, and the live scan reads it (`teleop_recon live --source`). It is checked
against femtod's replay of recordings; nothing ran on the robot.

**1. A depth tap that is asked** (`docs/femtod-protocol.md` section 9). One more socket per camera, `depth-<label>.sock`: a
subscription and a flow of its own, as section 4 wants. The colour tap, the headset's video and the poses are unchanged.
- A message is one depth picture with the colour picture that femtod pairs with it, and their times by the recordings' rule.
- **The reader asks for every picture and gets the newest.** A tap that sends by itself fills the buffers of ssh and TCP with
  old pictures as soon as the network is slower than the cameras. Here at most one picture per camera is under way.
- The reader can ask for the picture nearest to a moment. The two Femtos aren't synchronised, their pictures lie up to 0.1 s
  apart, and this way a pair is of the same moment over a slow network too.
- Depth is packed with RVL ([rvl]), lossless. On stills of three days a picture takes 104 to 114 KB instead of 524 KB in
  `wfov_binned`, and 152 to 159 KB instead of 737 KB in NFOV (PNG: 128 to 192 KB). With the camera's own JPEG, about 100 KB,
  both cameras at 5 pictures a second need about 2.1 MB/s; unpacked they would need 6.2.

**2. Nothing new runs on the robot.** ssh forwards a Unix socket by itself, so the live scan starts one ssh with both sockets,
and a new one when it ends. The joints come from RobotHost's joint observer (ADR 0018), over UDP as for the scene watch.
That observer has one place: while the live scan runs, the scene watch gets no joints.

**3. When a picture is handed on** (`teleop_recon/live/source.py`). `Loop.step` gets the same `Shot`s as from a recording. A picture
becomes one only if
- it is newer than the last one, and not older than 3 s;
- its size is the calibration's, and it unpacks to exactly that many pixels;
- the arm's joints were read just before and just after it.

Otherwise the live scan writes nothing: silence, never a guess. When one camera stops, the reports go on with the other. The
robot's clock is read from the times in every answer; when it starts anew (the robot was switched off), the live scan ends
with an error, for its reports can't go back in time.

**4. What else was looked at.**

| way | why not |
|---|---|
| the colour tap's form, which sends by itself | old pictures pile up behind a slow network |
| a program on the robot that sends pairs over ssh or its own TCP port | one more thing to deploy and watch, and ssh does it already; the port would have no login |
| a depth mode of ADR 0014's UDP wire | about 150 datagrams a picture, and one lost loses the picture |
| the still's tar (`docs/femtod-protocol.md` section 8) | a job with files on the robot for every pair, one at a time |
| PNG, or `ssh -C` | larger, and more work for the robot's computer |

**5. How it is checked.** femtod's replay can now play a recording as it was, with its own times (`--replay-pace recorded`).
1. The same recording through femtod and from the disk gives the same reports, picture by picture.
2. The time from a picture to its report, over a network between two machines, and the bytes a second.
3. One camera stops, the link breaks, the network slows to 10 Mbit/s, pictures come late or twice, the joints stop: no false
   `moved`, `gone` or `new`, no old picture reported as new, and it goes on by itself.

**6. What came of it** (30 December; `robot/recon/tests/source_rig.py`, recordings replayed by femtod: changed tables of the Isaac twin,
and the lab's own of 20 December).
- *Same answers: passed.* On three changed tables 107 of 110, 110 and 108 lists of pictures were the same as from the disk, and
  for those every state, place and new thing was the same. The first pair comes as two single pictures. In the lab it was 99 of 101
  (the still) and 399 of 401 (the sweep of the arm), again with the same answers.
- *The lab, where nobody touched anything: no false `moved`, `gone` or `new`,* in 101 and 401 reports from the disk, as many through
  femtod with every picture, and 99, 99, 399 and 398 in real time (each twice). These ran before the last line of the repair below.
  - While the arm was in front, at most 2 of the 7 things were not `there` at once. One thing was `hidden` three times, for 0.4 to
    2.2 s. The other, a small part right at the robot, was `unsure` for at most 0.8 s at a time. In the first report in which the arm
    no longer covered a thing it was `there` again (looked at in one of the two real-time runs).
  - The sweep is 110 s long, but its joints were recorded for only 80 s of it. Only those 80 s are compared; for the rest the live
    scan wrote nothing, as it should.
- *When it goes wrong: passed in the last run of each of two tables.* Nine faults each, no false report. A picture was at most 2.75 s old,
  and both cameras were back within 1.5 s of a fault's end, 2.6 s after ten seconds without joints.
  - **Before that a moved thing was `new` for 0.2 to 4 s, until it was found,** with `could_be` naming it. It had nothing to do with the
    faults: three of the first table's five undisturbed runs before the repair had it too. The search takes one thing at a time, and with three things to
    find on a busy machine it needed longer than the 3 s for which a missing thing is waited for. Now what could be a thing isn't `new`
    while the search for that thing hasn't answered. The price: a thing that is new and looks like a missing one is told later.
  - **A part of the scan with no true thing beside it is told `gone` in most runs and `moved` in some.** Five undisturbed runs and the
    last three with faults say `gone`. An undisturbed run and one with faults, both with earlier code, and one more with faults, whose
    code differs from today's only by the repair above, say `moved`: each time about the same place, some 13 cm away, with 23 to
    25 mm of error claimed. So the faults are not the cause. A new screwdriver lies near that place and was probably taken for the part.
    `judge` now takes several undisturbed runs, and only what none of them says counts as the faults' doing; what is untrue counts
    as before. **Nothing was repaired: it can happen again.**
- *In time:* on one machine, from a picture to its report, 0.50 to 0.57 s on the twin's tables (medians; 95 %: 0.58 to 0.79 s) and
  **0.68 to 0.74 s in the lab** (0.78 to 0.95 s), 0.40 s of it before the picture reaches femtod (as the recordings have it). The lab's
  0.2 s more are a wait for colour: the colour pictures are stamped 3 to 4 ms before the depth, and femtod waits for one at or after it, so
  for the next. The longest time without a report was 0.6 s. 1.8 to 2.6 MB/s. The machine was shared with other jobs.
- *Between two machines:* femtod played a recording on one, the live scan ran on a laptop, by its own ssh over a link with a round trip
  of about 90 ms, for more than five minutes. 0.71 s from a picture to its report (median; 95 %: 0.88 s), 1.7 MB/s, never more than
  0.71 s without a report, no false `moved` or `gone`. After the table was changed two moved boxes were `new` for up to 2.4 s, with
  `could_be` naming them, until they were found; that run had not the repair above.
  - The link held for 10 s, and ssh ended for 10 s: the first report came 1.0 and 3.0 s after the cut, both cameras were back after 1.8
    and 3.7 s. Nothing false was said, and no old picture came as a new one.
  - **On the same laptop with its processor overloaded** a report took 1.5 s (median). A moved box was called `gone`, and neither of the two
    was found within 40 s. The live scan needs a machine that has nothing else to do.
- *The robot's computer:* packing a picture takes about 0.8 ms on a desktop processor, 1.1 ms in NFOV. For the Jetson that is
  estimated, not measured: 6 to 12 ms, and about a tenth of a core for both cameras. `depth_tap_cost_us` will say it there.

## Amendment 22 (2026-12-31): blades and foot plates, things that touch, round things, what a thing stands on, the table's paint

The full scan's shapes were the limit after amendment 20. So the causes of what was wrong on known simulated tables were
counted, and the largest ones worked on. Four repairs of the shapes are in (items 1 to 4), and one of the fixed cameras' places
(item 5). The table's paint is repaired too (item 10). One more repair and two rules of the live scan are not in (items 7 and 8).
*Right* means: every edge within 3 mm or 2 %, the middle within 10 mm, turned by at most 5 degrees, and 95 % of the seen surface
within 5 mm. Simulated tables and recordings of the lab; nothing ran at the robot. Spike numbers, not in `results/`, so not citable.

**1. Thin parts of thick things (`thinparts.py`).** A screwdriver's blade or an angle bracket's foot plate is a strip of 4 to 9
pixels. No depth camera measures it and the outlines were cut to the thick part, so the scan built a grip without its blade.
SAM's largest mask for a point of the thick part holds the thin one in nearly every picture. Where 70 % of the pictures that
see a place have it in that mask, at a height no print explains, and SAM asked from there answers with the same thing, the
place becomes a solid of its own. A grip with one thin end becomes one round body, lying. The part has to raise the agreement
with the masks (IoU) by 0.08, or the thing stays as it was. On 20 known tables 65 things were right before and 72 after (five
screwdrivers, two brackets), none lost, no false part. How thick a thin part is no picture says: as thick as it is wide, 8 mm
at most. A flat print in the thing's own colour is told from a foot only by the thing's shape.

**2. Things that touch (`divide.py`, `hollow.py`).** Of 43 things that were missing, joined or in pieces about 31 touched a
neighbour, and one picture that showed "one thing" stopped every cut. Now a picture speaks only for what it shows
(`divide.heard`): a piece that lies more than 10 mm outside the outline there stays what the other picture says. A cup's rim
speaks for the region only when at most 10 cm2 lie outside it. Of ten such things on three tables five came back, and four of
these are right.
A piece that its picture's end cuts off shows no outline of a thing, only that one goes on there. So it belongs to what the other
picture shows at its place (more than half of it no further than 10 mm from that, seen from above), unless a real border or two
heights of top part them. On one of the third unseen ten tables (item 6) a picture ended inside a bowl and showed 6 cm2 of its rim.
With no surface in common with the bowl's bottom in the other picture, that strip became a third thing, and the bowl and the
notebook beside it were cut wrongly.

**3. Round and hollow things (`dish.py`, `turned.py`).** Eleven of them had a right body that was made and then refused. A dish
or ring is now also made from one camera's depth, if that shows an inside deeper than 15 mm, alike to 2 mm in 80 % of the
directions, and no other camera sees the thing level; and from three cameras that see the same inside. A fitted shape with
round ends gives way to a turned body that is better by 5 % and worse in no fixed camera. Eight of the eleven came right on kept
states of the build, seven of them in full builds too.
The limits were chosen on these same tables. The 15 mm are the first suspect on new ones: a glossy top reads up to 13 mm too far.

**4. What a thing stands on (`rests.py`, `turned.py`).** Some parts ended in the air. A thing close beside a board or a bowl was
taken to stand on it: its lower part was never looked for, and its shape ended at the board's height. Now it is put down, with its
lower part, where its middle lies outside the top that the depth cameras saw and depth of it is found lower down. A thing flush
with the edge of what it stands on hides that top too; it stays, because a straight side of the lower one goes on under it. What
stands on a kept part of a re-scan stays as well. Two more causes had the same effect. A level of a stack whose lower neighbour no
fixed camera shows now reaches down past it. And a turned body that ends more than 2.5 mm over its ground, because its foot is
dark or hidden, is fitted again, standing; a lying one keeps its first fit where standing it would make it more than 2 mm higher
or wider. Counted against items 1 to 3 alone; *hanging* is a part whose middle of mass lies outside its own feet, and *drop* and
*tip* are what parts would do at the first step of a simulation:

| 25 simulated tables each | things | right | hanging | drop | tip |
|---|---|---|---|---|---|
| unseen (nobody had opened them; counted once) | 186 | 82 to 83 (2 won, 1 lost) | 20 to 14 | 13 to 8 | 7 to 6 |
| known (used while building it) | 178 | 93 to 97 (none lost) | 10 to 6 | 6 to 3 | 4 to 3 |

No false part came on the unseen tables, and it acted on 4 of them. So it is about parts that hang, much less about sizes.
It moves nothing off a base measured lower than 15.2 mm: the side of such a base shows too little to tell a thing beside it from
one flush with its edge, and things flush on bases of 12 to 14 mm would have sunk. What stands beside so low a base ends in the
air as before.
What rises over the top of a thing that carries others, where another thing stands beside it, belongs to that other thing, whichever
of the two is made first (`build.py`). Before, a folded cloth that was made before the bottle beside it kept the bottle's front as a
nameless piece of its own and came out 112 mm too high (item 6).

**5. Two fixed cameras that contradict each other (how it works: amendment 18, item 5a).** On 2 of 92 known simulated tables the two
fixed cameras put the same thing 28.0 and 18.4 mm apart, although their pictures had been compared. The scan then used no depth and
no pictures of the arm camera at all. Now the arm's pictures are asked, and the two cameras put the same thing 4.2 and 5.3 mm apart.
Right things go from 2 to 5 of 13, by itself and together with items 1 to 4. What it costs:
- **Two things that were right are lost,** a vase and a tin, and a post that belongs to the room becomes an object.
- **It missed its limit for the time.** Such a scan takes about 35 s longer (80 -> 115 s and 84 -> 119 s); 25 s were allowed. It is
  in all the same, because without it the arm camera is lost for the whole scan, and because no other scan is changed or slower.
- Both tables were used while building it, and no other table shows this fault. So nothing says yet how it does on a new one.

**6. All together.** Things right without items 1 to 5, and with them. *The two rules* are the ends of items 2 and 4. Item 10
changes no shape, so it changes nothing here:

| Simulated tables | things | before | items 1 to 3 | items 1 to 4 | all five | and the two rules |
|---|---|---|---|---|---|---|
| a fourth ten, unseen for everything here | 68 | 26 | not counted | not counted | not counted | 29 |
| a third ten, unseen for all five | 65 | 24 | not counted | not counted | 26 | 29 |
| ten more, unseen for items 1 to 3 | 73 | 26 | 28 | not counted | not counted | 28 |
| ten that were unseen for items 1 to 3 | 69 | 20 | 20 | 21 | 24 | 24 |
| the 35 that items 1 to 3 were made on | 265 | 118 | 134 | 138 | 138 | 139 |

- **On new tables the gain is small.** Only the first count of a group that was still unseen says what to expect there. Over the
  four groups of ten these first counts add up to 96 right things before and 103 after, of 275. On the tables the repairs were made
  on it was 118 before and 139 after, of 265. Item 4 was built on half of the tables in the last two rows, and item 5 on two of the
  first unseen ten. In that ten, things wrongly joined with another went from 4 to 2.
- **The fourth ten, the only one counted once with everything, won 3 things and lost none.** They are two screwdrivers that had no
  blade (91 and 108 mm too short) and a roll of tape. Parts that hang went from 5 to 4. Three things are missing as before, none is
  joined to another, and nothing false is new.
- **The third ten, counted once with all five items, won 5 things and lost 3,** and 7 parts hung instead of 6. All three losses
  were on one table. A notebook was lost to the strip of a bowl's rim (item 2). With the same wrong cut two parts tipped, and a
  near tie between two shapes of a small bin (their losses 0.5 % apart) went the wrong way. A cloth was lost to the front of the
  bottle beside it (item 4).
- **The two rules were made from that table,** so in the last column only the fourth ten's figure is one for unseen tables. With
  the rules all three are right again. They were then checked on the 65 tables of the other four rows. 16 were built again whole,
  that table and the second ten among them; on the other 49 the rules have nothing to act on, or decide the same on kept inputs.
  Outside that one table one more thing came right, and none was lost. In all, 188 of the 472 things on these 65 tables were right
  before the items and 220 are now: 36 won and 4 lost, two of the four being the price of item 5. Of 41 parts that hung 28 are
  left, and no table has more of them than before.
- In the lab's five recordings (three days, two of them re-scans) all shapes, sizes and places come out as before, to the last
  digit, with everything here. Only the table's paint differs (item 10). So for shapes the repairs neither help nor harm there.
- Build time, alone on an RTX 5090: the full scan of 2026-12-20 takes 45.7 s with everything (46.3 s before, the mean of two runs
  each). With items 1 to 4 its re-scan took 25.1 s (25.1 s before), that of 2026-12-15 22.3 s (22.1 s). Item 5 isn't asked on any of
  the five. On 23 simulated tables with more things on them the changed steps of items 1 to 4 take 2 s more in the middle and 18 s
  at most, in builds of about 180 s beside other runs.
- Beside the items: a full graphics card is now also known by the text that PyTorch leaves when the driver's files are newer than
  the loaded driver (`device.py`). It wasn't, and such a scan came out without any cable. Now the cables are asked for again after
  the fits, or the build ends without a scan and says why.

**7. Tried and left out: the arm's outline as a second witness for where the fixed cameras stand.** Where the matches'
correction left that outline over its limit, one solve took both cameras' places from the matches, the table and the outline.
The outline came under 1.7 pixels on all six tables. But in full builds 3 of the 8 things it was meant for came right, and 5
others were lost. An outline about 5 pixels off was seen where the two cameras stood 8 to 20 mm wrong to each other and where
it was 3 mm, so it can't say when to act. Sliding the cameras by 0.5 mm changed 1 or 2 things a table: which single things are
right there is mostly chance.

**8. Two rules of the live scan are left out too.** They had to bring fewer wrong places than 4 on the known tables and 5 on
83 to 88, and both numbers stayed. One of them does take away the only false `moved`: no thing is told `moved` to a place more
than 15 mm further above everything known there than it stood in the scan.

**9. What is still wrong.** Open boxes: 2 of 10 were right before this, and five came out 6 to 17 mm too big on both sides, with
walls of 6 to 12 mm; probably one cause, not looked into. A thing in an open box, one beside a low base (item 4) or on something
wrongly taken for a platform, a flush pile that both pictures show as one, a foot plate without any depth, a ball whose fitted
shape is nearly as good as the body.
The table itself: the scan's goes past the true edge, on fifteen known simulated tables by 7 to 40 mm (median about 20), and near
the arm it can also end too early. On a plain dark table item 10's paint can show dark patches on that rim. Amendment 23 is about that.

**10. The table's paint (`support_detail` and `matte_support` in `texture.py`).** The table is painted in its median colour, plus
the detail that stands out from it. That detail was taken from the blend of all pictures, against the blend's own median. Where one
picture's footprint, exposure or glare ends the blend has a step, and the step stayed on the table as a smear. To keep those down
all detail fainter than a tenth was dropped, and seams and wood grain with it. Now each picture's detail is taken against its own
surroundings and blended after that. That leaves no step, and only detail under 2 % is dropped. What a fixed camera sees more
strongly than the blend is kept as it sees it. Light detail where two fixed cameras look is kept only if both have it, because a
lamp's reflection is seen by one. No shape and no other part's paint changes. Against the fixed cameras' photos, where these show
bare table:

| Scans | detail the photos don't have, cm2 | detail that is missing, cm2 |
|---|---|---|
| the lab's three full scans | 117 to 15 | 302 to 196 |
| the lab's two re-scans | 29 to 9 | 151 to 101 |
| four simulated tables with a pattern | 32 to 41 | 1946 to 242 |

- The table's seam shows .68, .93 and .55 of its contrast on the full scans of 2026-12-03, 12-15 and 12-20; before .28, .59, .51.
- **The photos that judge are also those that paint, so these figures are partly so by construction.** Counted over the whole table
  without photos, what is more than 10 % off the table's colour is 62, 28 and 12 % less on the three full scans.
- On the patterned tables there is slightly more detail that the photos don't have.
- Smears at the cables, the arm's base and the table's edge stay.
- It took 0.1 to 0.6 s more a scan, on one thread of a laptop.

## Amendment 23 (2026-12-31): the table ends where the real one does

Amendment 22 left this open (its item 9). The scan's table was cut out along the robot's workspace box in steps of 10 mm, with loose
scraps beside it. The simulation's table was the hull of the table and of everything on it, and went past the real edge by up to
48 mm on the tables counted here. Now the table ends at its own straight sides, where a camera sees them. Simulated tables and
recordings of the lab; nothing ran at the robot. Spike numbers, not in `results/`, so not citable.

**1. Each side is found for itself (`tablesides.py`).** A fixed camera's depth picture says where a side is: the table's plane ends
there and the rays go on below it. Its colour picture says exactly where, by the step of light along that line, if there is one
clear step. No corner, no right angle and no rectangle is assumed, and what isn't straight (a round table, a cloth's hem) is no
side. A side must be seen over at least 0.20 m. Two cameras that see the same side give its middle, and the scan file says how far
apart they were. If two cameras are more than 10 mm apart, or one camera's depth and colour are, there is no side: better "not
seen" than wrong.

**2. The table ends there (`tableoutline.py`).** The cells of 10 mm still decide what is table and what stands on it; only the edge is
new. The cells are cut, or filled up, along the found lines, up to the corner where two of them meet. The table goes on past the
workspace box if a found side closes it there, or an edge measured over at least 0.15 m. Where nobody saw an end:

- The table stops at the box, in one straight cut.
- If something stands past that cut, or within 20 mm of it, the table goes on to 20 mm past its foot, over the whole side. What
  stands there keeps its table.
- A found side runs straight on over the stretch that no camera saw, up to the corner or the cut. It doesn't where a camera looked
  through that place, or measured the table past the line or its end before it.

The scan file says for every piece of the edge which of these it is: `found`, `measured` or `not_seen`, and for the last two rules
the reason too (`docs/recon-scan-format.md`). If this step fails, the build goes on with the old table and says so.

**3. The simulation gets the same edge (`physics.table_pieces`),** in as many convex pieces as that takes (26 at most so far), and no
longer the hull of everything. So a thing falls where the scan's table ends.

**4. The judge (`truthcheck.py`, `docs/metrics.md`)** now measures the outline too: every 5 mm along each true side, how far past or
short of it the scan's table ends, and the same for the simulation's table.

**5. What it brought, on 20 simulated tables** (105 to 124) that nobody had looked at for this, counted once. A side counts when a
fixed camera sees at least 0.30 m of it:

| | before | after | asked |
|---|---|---|---|
| sides within 3 mm of the true edge all along, of 38 | 0 | 5 | 8 of 10 |
| within 5 mm | 1 | 16 | |
| within 10 mm | 6 | 25 | |
| a side's largest distance from the true edge, median | 21.4 mm | 6.6 mm | |
| tables whose simulation goes at most 5 mm past the edge, of 20 | 0 | 10 | 18 |
| the simulation's farthest point past the edge, median | 21.9 mm | 5.4 mm | |
| the same, worst table | 48.3 mm | 38.8 mm | |
| the simulation's table past the edge, all 20 | 3724 cm2 | 1090 cm2 | |
| the true table that the simulation lacks, all 20 | 879 cm2 | 1007 cm2 | |

- **Both limits are missed.** The edge is much better than it was, but not exact.
- **Seven sides now end too early** along half or more of their length, by 6 to 9 mm at their worst and one by 13; before they were
  about right or went past the edge. They are on tables 105 and 107 (-y), and 107, 109 (the 13 mm), 112, 116 and 124 (+y). A thing
  put on that rim stands partly over the edge in the simulation.
- On no table does the simulation go further past the edge than before. Five sides have a largest distance that is more than 3 mm
  worse. On each it is one single place, in the last 15 mm before the end of the workspace box, where the table is now cut straight.
- The things are untouched: 57 right before and after, all 130 sizes and places the same. 133 of 134 things stand on the
  simulation's table before and after.
- **The next gain lies in the cameras' places, not in the finder.** On 21 other tables (14 of them used to work it out) 13 of 43
  sides came within 3 mm with the fixed cameras where the calibration puts them, and 30 with their true places. For the 20 tables
  above that was not tested.
- **The last two rules of item 2 came after this count.** Replayed on the saved inputs of the same 20 tables they change two: on 116
  one place at the end of the box goes from 30 to 5 mm off, and on 122 the simulation's table past the edge grows from 118 to
  121 cm2. Nothing gets worse by more than 1 mm. On 17 other tables the rule for what stands past the cut acts on four. On 30, 40
  and 48 the simulation's farthest point stays (11, 20 and 9 mm); **on 80 it goes 45 mm past the edge instead of 41,** at a side
  that was not found.

**The lab's table, three recorded scans** (2026-12-03, 12-15 and 12-20). The steps and scraps are gone, and the 44 other parts have
the same shapes and places. Two sides each were found on 12-15 and 12-20, and one on 12-03, which neither colour picture shows.

- On the four sides of 12-15 and 12-20 the drawn edge was held against the edge in both fixed cameras' photos, at 24 places. **17 lie
  within 2 pixels of it; asked were all.** Four are 2 to 5 mm off. Three are 7.5 to 9 mm off: the +y side of 12-15 lies on the edge
  in the left camera's photo, which alone gave it, and that far beside the edge in the right camera's.
- On 12-15 a cup stands 15 cm past the box, where nobody saw the table end. With the cut alone it had no table under it and fell in
  the simulation (958 mm in 5 s). With the rule for what stands there it stays (0.01 mm), as it did before this amendment.

**Time:** a re-scan took 25.8 s instead of 25.3 (the middle of three builds each; single ones differ by up to 2.6 s). That was
measured before the last two rules. On a laptop they take 0.1 to 0.25 s more where a thing asks for more table, otherwise nothing.

**6. What is still wrong.**

- Where no camera saw a side, the table ends at the box or just past what stands there, though the real one may go on or end before.
- A hole in the table is not cut in the simulation.
- A side that one camera alone finds has no witness, and its `sd_mm` is too small. If that camera's colour picture is shifted
  against its depth by 15 mm, the finder can take the table's lower edge for the upper one, and doesn't notice.

## Amendment 24 (2027-01-01): a ball is fitted as a ball, cups and cans come nearer to their height, and some mugs get their handle

On 96 simulated tables each of the 40 mugs was built without its handle, about 20 mm too short, and balls, bowls, cups and cans came
out 1 to 5 mm too small or too low. This repairs most of it for balls, cups, cans and vases, and for some of the handles. A repair for
bowls and plates was tried and taken out again. Simulated tables with exact truth and recordings of the lab; nothing ran at the robot
or on the headset. Spike numbers, not in `results/`, so not citable.

**1. A ball is fitted as a ball (`ball.py`).** Seen from above, a ball's top lies on no camera's outline. The radii of a turned body
are free there, so it ended 1 to 4 mm under the real top, even with faultless pictures. Now a sphere that stands on its plane is
tried first. It is taken where every camera's depth lies on it, one outline does, and it explains both at most 1.6 times as badly as
the free body. Most eggs keep their own shape: with faultless pictures 1 of 16 made-up eggs that were 5 % off round became a ball,
and 1 of 16 that were 10 % off.

**2. A standing round body has a real edge (`turned.with_edge`).** A turned body's ends were sharp, and no real edge is. Seen from
above, a rounded edge shows the outline of a sharp one that lies about 1 mm lower, so cups, cans and vases came out that much too low.
Their foot hung 0.5 to 2 mm over what they stand on. Edge and foot are now put right once the shape is chosen.

**3. A mug gets its handle (`handle.py`).** A round body that is fitted to outlines with a handle in them swallows it: too wide, too
low, or no round body at all. So each standing thing over 40 mm is fitted once more without what lies beside the body at one side,
and what is left over is explained by one bent bar with both ends on the wall. The bar stays only where all of this holds:

- Two pictures show it from directions at least 15 degrees apart, or an outline and a fixed camera's depth do.
- No more than half as many pictures should show it and don't.
- The fixed cameras' depth fits the whole better than what was there before.
- Their outlines do so too, or what was there is a raw shape that they fit badly (under 0.90) and they lose no more than 0.10.
  Without this rule a box and a toy of the lab, both well fitted, became a round body with a bar, because real depth liked that
  better. Two simulated tables had the same fault; it was noticed there only after the lab's recordings had shown it.

The simulation gets the bar in pieces of its own (8 at most), so that the room between bar and wall stays open.

**4. Tried and taken out: the size of dishes from outlines.** A bowl's or a plate's height comes from the depth of its rim, and a thin rim
fills no depth pixel, so bowls end about 2 mm too low. Height and width from the two fixed cameras' outlines brought that to 0.7 mm.
But on all 73 tables it won four things (three bowls and a roll of tape) and lost five (three plates, a bowl and a roll of tape).
In the cases looked at, the arm's outlines no longer agreed with the new size, and the thing fell back to another shape. Built again
without it, none of the five is lost, and bowls and plates are as they were.

**5. What it brought.** Worked out on the tables with even numbers, counted on those with odd ones, and then on 20 tables that nobody
had looked at for this. Of the first two only tables that hold a mug, a ball, a bowl or a cup were built:

| tables | things | right before -> after | won | lost | missing or joined |
|---|---|---|---|---|---|
| 24 with even numbers | 176 | 83 -> 91 | 8 | 0 | 10 -> 10 |
| 29 with odd numbers | 238 | 115 -> 120 | 5 | 0 | 21 -> 21 |
| the last 20 | 141 | 57 -> 58 | 2 | 1 | 12 -> 12 |

| kind | wrong before -> after, 53 tables | the last 20 | middle height error (mm), 53 tables |
|---|---|---|---|
| ball | 17 -> 12 of 31 | 6 -> 4 of 6 | -1.5 -> -1.3 |
| cup | 15 -> 11 of 24 | 5 -> 5 of 9 | -1.7 -> -0.7 |
| vase | 9 -> 8 of 20 | 2 -> 2 of 2 | -1.5 -> -0.6 |
| can | 11 -> 11 of 30 | 5 -> 6 of 14 | -0.7 -> -0.5 |
| bowl | 15 -> 15 of 22 | 5 -> 5 of 9 | -1.8 -> -1.8 |
| mug | 31 -> 28 of 31 | 9 -> 9 of 9 | -0.6 -> -1.2 |

The other kinds are as before.

**The last 20 tables said no to the change as it was first.** Three lines were written down before that count: at least 9 more right,
at most 2 lost, no more missing or joined. With the new size of dishes still in, it gave 57 -> 58 right of 141, 4 won and 3 lost, so
two of the three lines were missed. That is why the dishes' part was taken out. The figures above are of the smaller change, built
and counted again, so for the last 20 they are no fresh test. 16 tables on which the dishes' part had never acted were not built again.

- Balls: fewer wrong on all three sets, none lost.
- Edge and foot: 4 cups and 1 vase more right on the 53 tables, none on the last 20 (middle height error of the cups there -1.5 -> -1.2 mm).
- Handles: 7 of 31 mugs on the 53 tables got one, and their length is now right within 3 mm; 3 of the 7 are right in everything. On the
  last 20 tables 1 of 9 mugs got one, at the wrong side, and none came out right.

**The lab's recordings** (2026-12-03, 12-15 and 12-20): each object's outline score is as before on all three, and nothing got a handle.

**Time:** with a warm server on a quiet machine, one round on two recordings, with the dishes' part still in: 44.3 -> 46.0 s and
41.7 -> 43.1 s for a whole table, all of it in the fits. That is 1.4 to 1.7 s more, above the second that was allowed.

**6. What is still wrong.**

- Most mugs still have no handle, because an outline leaves it out or too few pictures show it.
- The one handle of the last 20 tables sits at the wrong side: that mug is 23 mm too short and 15 mm too wide.
- The rule about the outlines took one right handle away again (overlap 0.988, with the handle 0.958). One limit for all, a loss of a
  tenth, would have kept it and still stopped the four false ones. That was seen after the counts, so it is not changed here.
- Two mugs with a handle end 6 and 7 mm too low, because their outline leaves their inside out.
- Bowls still end about 2 mm too low.
- One tin of the last 20 tables came out 3.7 mm too high. The scan's table plane lies 1 to 2 mm too low there, and the tin's foot now
  goes down to it. Before, the tin floated 2 mm over that plane and had its right height by luck.
- The limits of the handle were set on the tables with even numbers.
