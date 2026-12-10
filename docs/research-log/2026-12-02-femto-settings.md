<!-- Research for docs/adr/0040 amendment 2 (the Femto Bolts' settings for reconstruction). Offline only: the robot was not
touched. Scripts: the PC's ~/work/femto-settings-scratch/exp/ (copy on the GPU machine in ~/scratch/femto-settings/code/);
outputs in ~/scratch/femto-settings/out/. Nothing is in results/, so no figure here is citable yet. -->
# The Femto Bolts' settings for reconstruction: research and offline trials (2026-12-02)

**The question.** What makes the two Femto Bolts give the cleanest and most complete depth for scene reconstruction, on
the robot's Jetson Nano with Orbbec SDK v1.10.37 and camera firmware 1.0.9? The cameras record today in NFOV unbinned
640×576 at 5 fps, with the device's default settings and no post-processing of our own.

**How this was answered.** By research (the sources below), by reading the SDK's own code where it is open (OrbbecSDK v2,
Apache-2.0, for the Femto Bolt's property table and recommended filters; the robot runs v1, whose headers were checked
for the same ids), and by trials on the 2026-12-01 recordings (part 2). Anything that changes what the depth engine
measures (mode, binning, sync, warm-up) cannot be emulated from recorded depth. Those settings wait for the robot (part 3).

## 1. What the device and the SDK offer

| Setting | What it does on the Femto Bolt | Effect on reconstruction data | Source |
|---|---|---|---|
| NFOV unbinned (today) | 640×576, 75°×65°, 0.5–3.86 m, 12.8 ms exposure, 5/15/25/30 fps | about 2 mm a pixel at 1 m. A hexagonal illumination mask leaves about 17% of every frame invalid | [ms-hw], [ob-hw], P0 as built |
| NFOV 2×2 binned | 320×288, the same field of view; the depth engine bins in software; 0.5–5.46 m | **lower noise**: 0.50 / 0.58 / 0.98 mm at 0.8 / 1.5 / 3 m against unbinned's 0.61 / 0.89 / 1.78 (white wall, image centre). More signal per pixel, so fewer low-signal holes are expected, though not measured. Half the resolution: about 4 mm a pixel at 1 m, still finer than a 5 mm voxel | [ms-hw], [tol] Table 2 |
| WFOV 2×2 binned | 512×512, 120°×120°, 0.25–2.88 m, 12.8 ms | **the whole workspace in view**, down to 0.25 m. Noise near NFOV unbinned's up to 1.5 m (0.55 / 0.87 mm), then 2.16 mm at 3 m. About 4.3 px a degree, like NFOV binned. A circular mask, not a hexagon | [ms-hw], [tol] |
| WFOV unbinned | 1024×1024, 120°×120°, 0.25–2.21 m, 20.3 ms, 5 or 15 fps only | NFOV unbinned's angular resolution over 120°, but **the noisiest mode**: 0.85 / 1.54 / 8.14 mm at 0.8 / 1.5 / 3 m. The 20.3 ms exposure blurs a moving arm more. 2.8 times NFOV's pixels, so more USB, depth-engine work and disk | [ms-hw], [tol] |
| Frame rate | Every mode's exposure is fixed (9 laser pulses of 125 µs with 1450 or 2390 µs idle). The rate changes only how often a frame is taken | **per-frame noise does not depend on fps.** More frames give more to average and finer time sampling, at a proportional cost in USB, CPU and disk | [ms-hw] (raw timing), [ms-sync] |
| Depth exposure, gain, laser power | **Not adjustable.** The SDK registers `TOF_EXPOSURE_TIME` read-only and aliases depth and IR exposure to it. No laser property is registered for the Femto Bolt | nothing to tune | [ob-v2-bolt] |
| The SDK's soft filter | `OB_PROP_DEPTH_SOFT_FILTER_BOOL` (24), `..._MAX_DIFF_INT` (40), `..._MAX_SPECKLE_SIZE_INT` (41). **On by default** (our SDK log: `FrameSoftFilter: maxdiff:300, maxSpeckleSize:25`). Host-side, inside the SDK, before the frame reaches us. Orbbec's ROS 2 launch file for the Femto Bolt also defaults `enable_soft_filter` to true | It removes small islands of depth that differ from all their neighbours by more than `maxDiff`. What it removed cannot be recovered offline. Our frames confirm it is on (part 2.1) | SDK logs of 2026-12-01; [ob-ros2-bolt]; [ob-v2-bolt] |
| The SDK's post-processing filters | Recommended for the Femto Bolt, **all disabled by default**, all host-side: decimation; spatial advanced (magnitude 1, alpha 0.5, diff 5, radius 1); temporal (diff scale 0.1, weight 0.4); hole filling (farthest); threshold. Noise-removal and edge-noise-removal filters exist in the SDK, but are not on the Femto Bolt's list | Part 2. Orbbec says of hole filling that it "may introduce false data and is generally not recommended" | [ob-v2-strategy], [ob-filters] |
| Passive IR | `OB_PROP_SWITCH_IR_MODE_INT`: illuminators off, 1024×1024, 1.6 ms | no depth. Useful only for calibration under ambient NIR, and for checking interference | [ms-hw], [ob-depth], [ob-v2-bolt] |
| Device temperature | `OB_STRUCT_DEVICE_TEMPERATURE` is readable (sensor, laser, board) | the warm-up can be watched, not guessed | [ob-v2-bolt]; the v1 header has the same struct |
| Warm-up | Depth drifts by about +2 mm until stable: 40–60 min ([tol], whose sections disagree on the figure) or 35 min ([lp]) | small next to multipath, but it biases A/B comparisons and multi-session fusion. Warm up before a recording that matters; repeat the first A/B setting last | [tol] §4.1, [lp] §IV-A |
| Hardware sync | 8-pin sync cable to RJ45 into a sync hub (star: Primary In, Secondary Cam 1–8), T568B cables under 10 m. Modes free-run, standalone, primary and secondary; `depthDelayUs` is supported | removes the 0–100 ms offset between the cameras (P0 as built) | [ob-sync], [ob-v2-bolt] |
| Interference | Overlapping depth cameras must offset their captures by **≥ 160 µs**, so that each laser pulse falls in the other camera's idle time | none when staggered. Without sync the two cameras' frames drift through each other every 40 s, so interference, if any, comes and goes | [ms-sync], [ob-sync] |
| Start order | Start the secondaries first and the primary last. A secondary delivers nothing until it is triggered | a recorder must start them in that order, and fail loudly when a secondary gets no trigger | [ms-sync], [ob-sync] |
| Colour exposure | Set colour exposure manually when synced: auto exposure changes the timing | sync holds, and the texture stays consistent | [ms-sync], [ob-sync] |
| USB memory (Linux) | usbfs defaults to 16 MB per controller, which is "usually enough to support a single" device. Microsoft suggests 32 MB or more for several devices, Orbbec 128 MB | dropped frames at higher rates or with more cameras | [ms-sync], [ob-sync] |
| Ambient conditions | 10–25 °C; keep the cooling channel clear | — | [ms-hw] |
| Incidence angle | HILO's table: invalid ≤ 1.1% below 65°, 3.2% at 65–70°, 7% at 75–80°, 25% at 80–85°. Noise also rises with the angle | **mount so the main surfaces are seen at under about 60°**: look down on the table, not across it | ADR 0039 (HILO), [tol] |
| Distance | Noise grows with distance (ADR 0039: σ² = 0.117² + 0.554² Z²/(ρ cos i) mm²) | 0.6–1.2 m for the work area | ADR 0039, [tol] |
| Multipath | Concave corners give invalid pixels or a bias (10–30 mm at the box/table corner here). A higher modulation frequency and the engine's invalidation only partly mitigate it. Mixed pixels at edges are worse in motion | mask or down-weight the corner bands in fusion. Do not aim a camera along a wall into a corner | [ms-depth], [ob-depth], P0 as built |
| Reflectivity | Dark surfaces are noisier. Mirror-like surfaces read farther and noisier; porous or translucent ones shift the distance | the glossy black bench loses depth at grazing angles | [tol] §4.4 |
| Flying pixels | Mixed foreground/background returns at edges. Statistical outlier removal removes real points too. Evidence from several views (free space) separates them better | an edge filter per frame, and free-space carving in fusion | [tol] §4.7, [wang24] |
| Calibration of the set | The Femto Bolt's factory calibration is reliable between devices (Depthkit, 10-camera rigs). Microsoft cross-calibrates a set with a board (the green-screen sample) | factory intrinsics and depth-to-colour; board plus ICP for camera to camera (P0 as built) | [depthkit], [ms-sync] |

**What the device does not offer.** Depth exposure, laser power, gain and depth precision levels are not adjustable on the
Femto Bolt. Its depth comes from Microsoft's closed depth engine, which the SDK loads on the host (on the Jetson, through
OpenGL). Raw phase is not exposed through the normal streams, so multipath cannot be corrected before depth (ADR 0040,
"Depth refinement models").

## Sources

- [ms-hw] Microsoft, "Azure Kinect DK hardware specifications" (depth modes, raw timing, ambient conditions).
  <https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/hardware-specification>
- [ms-depth] Microsoft, "Azure Kinect DK depth camera" (invalidation, multipath, mixed pixels).
  <https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/depth-camera>
- [ms-sync] Microsoft, "Synchronize multiple Azure Kinect DK devices" (160 µs, pulse timing, start order, exposure, USB
  memory, calibration). <https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/multi-camera-sync>
- [ob-hw] Orbbec, "Femto Bolt Hardware Specifications".
  <https://doc.orbbec.com/documentation/Orbbec%20Femto%20Bolt%20Documentation/Femto%20Bolt%20Hardware%20Specifications>
- [ob-depth] Orbbec, "Depth Camera (Femto Bolt)".
  <https://doc.orbbec.com/documentation/Orbbec%20Femto%20Bolt%20Documentation/Depth%20Camera%20(Femto%20Bolt)>
- [ob-sync] Orbbec, "Synchronize Multiple Femto Bolt Devices" (hub, cables, 160 µs, pins, trigger, usbfs 128 MB).
  <https://doc.orbbec.com/documentation/Orbbec%20Femto%20Bolt%20Documentation/Synchronize%20Multiple%20Femto%20Bolt%20Devices>
- [ob-filters] Orbbec, "Detailed Filter Reference" (Gemini 330 documentation; the same SDK filter library): parameter
  meanings and ranges, hole filling "generally not recommended".
  <https://doc.orbbec.com/documentation/Orbbec%20Gemini%20330%20Series%20Documentation/Detailed%20Filter%20Reference>
- [ob-v2-bolt] OrbbecSDK v2 (Apache-2.0), `src/device/femtobolt/FemtoBoltDevice.cpp`: the Femto Bolt's property table
  (soft filter rw, temperature r, TOF exposure r, sync modes free-run/standalone/primary/secondary, depth delay supported).
  <https://github.com/orbbec/OrbbecSDK_v2/blob/main/src/device/femtobolt/FemtoBoltDevice.cpp>
- [ob-v2-strategy] OrbbecSDK v2, `src/device/component/recommended_post_filters/FemtoMegaPostFilterStrategy.cpp`: the
  Femto Mega/Bolt recommended depth filters and their defaults, all disabled.
  <https://github.com/orbbec/OrbbecSDK_v2/blob/main/src/device/component/recommended_post_filters/FemtoMegaPostFilterStrategy.cpp>
- [ob-ros2-bolt] OrbbecSDK_ROS2, `orbbec_camera/launch/femto_bolt.launch.py` (`enable_soft_filter` true,
  `soft_filter_max_diff`, `soft_filter_speckle_size`) and `ob_camera_node.cpp` (properties 24, 40, 41).
  <https://github.com/orbbec/OrbbecSDK_ROS2>
- [tol] M. Tölgyessy, M. Dekan, Ľ. Chovanec, P. Hubinský, "Evaluation of the Azure Kinect and Its Comparison to Kinect V1
  and Kinect V2", Sensors 21(2):413, 2021. <https://doi.org/10.3390/s21020413>
- [lp] Lopez Paredes et al., IEEE Sensors Journal, 2023 (warm-up 35 min; as cited in ADR 0039).
  <https://doi.org/10.1109/JSEN.2023.3273165>
- [wang24] Wang et al., "Self-Annotated 3D Geometric Learning for Smeared Points Removal", WACV 2024 (Azure Kinect;
  multi-view evidence against flying pixels).
  <https://openaccess.thecvf.com/content/WACV2024/papers/Wang_Self-Annotated_3D_Geometric_Learning_for_Smeared_Points_Removal_WACV_2024_paper.pdf>
- [depthkit] Depthkit, "New Depth Camera: Orbbec Femto Bolt unlocks unprecedented quality" (factory calibration
  reliability, star sync). <https://www.depthkit.tv/posts/new-depth-camera-support-orbbec-femto-bolt>

## 2. Offline trials on the 2026-12-01 recordings

**Set-up.** scene1-still (95 s, 5 fps, NFOV unbinned, both cameras), with v2's refined camera poses and robot masks
(`~/scratch/recon-v2-geo/work/`, read only). Each host-side filter was emulated in numpy/OpenCV from its published
parameters (the SDK's own code is closed; `fs_common.py` says which open algorithm stands in for each) and applied per
frame to a 24 s window (120 frames). Scores, all against the **raw** data:
- holes in the work zone (lit, not robot, not known to be beyond 2 m);
- temporal noise per pixel;
- flying pixels (a pixel with a neighbour nearer and another farther by more than max(15 mm, 1.5% of depth));
- cross-camera agreement (each filtered frame moved into the other camera and compared with that camera's raw 476-frame
  median);
- **the reconstruction itself**: a TSDF (5 mm voxels, 2 cm truncation, weight ≥ 3) of 40 filtered frames of one camera,
  ray-cast into the other camera (leave one camera out). Floaters are surfaces more than 20 mm in front of what the other
  camera measured: it saw through them. Fused table rms is both cameras' TSDF against the table plane.

Scripts: `filters_eval.py`, `holes_causes.py`, `causes2.py`, `near_holes.py`, `interference.py`, `soft_filter_id.py`.

### 2.1 The SDK's soft filter is on in our recordings

Re-applying a speckle filter (OpenCV `filterSpeckles`, the algorithm the parameter names describe) to 12 recorded frames
per camera removes 1–2 pixels a frame at 25 px and any `maxDiff` ≥ 150 mm, and at any size ≤ 50 px with 300 mm. Stricter
settings start to bite only below about 50 mm or above 100 px: 20 mm removes 369–1,081 px a frame (0.2–0.5% of the valid
pixels). So the frames are consistent with `FrameSoftFilter` (25 px, 300 mm) having run. What it removed cannot be
measured from them; one recording with it off (`FEMTO_SOFT_FILTER=off`) can.

### 2.2 The near work zone is already almost complete

| | left | right |
|---|---|---|
| Whole frame invalid | 42.7% | 48.3% |
| Lit (returns depth in ≥ 2% of frames) | 61.4% | 53.8% |
| Robot (v2's mask, with its margin) | 24.1% | 28.3% |
| **Near work zone (≤ 1.5 m, lit, not robot): invalid share of frames** | **1.27%** | **1.82%** |
| … persistent holes (valid < 60% of frames) | 1.35% | 2.0% |
| **The table** | **0.11%** | **0.16%** |
| Table incidence: median; share over 60°, 70°, 80° | 49°; 29%, 6.6%, 0.5% | 51°; 24%, 1.8%, 0.3% |

The "41% invalid" of P0 is the hexagonal illumination mask, the robot and the room beyond range. The holes left near the
work area are object silhouettes, the robot's black cables and the far shelving's edges (`Downloads/femto-settings/
holes_scene1.jpg`). Of the persistent holes in the wider work zone (lit, not robot, not known to be beyond 2 m, so
the far shelving included), only 6% (left) and 18% (right) have a weak IR return. The rest had signal and were invalidated
by the depth engine (mixed edges, multipath). So **completeness is limited by field
of view, occlusion and range, not by holes**: the levers are the wide mode and more viewpoints (the wrist scan), not
filters. Binning, which adds signal, can only recover the few weak-signal holes.

### 2.3 Which per-frame filters help the reconstruction

Left / right camera, or left→right / right→left:

| Filter (emulated) | Invalid in work zone | Flying ‰ | Noise 0.8–1.2 m (mm) | Cross-camera within 10 mm | TSDF leave-one-out within 10 mm | LOO σ (mm) | LOO floaters | Fused table rms (mm) |
|---|---|---|---|---|---|---|---|---|
| raw (the SDK's soft filter on) | 10.0 / 4.5% | 4.5 / 1.8 | 2.28 / 1.74 | 82.6 / 78.8% | 80.9 / 83.7% | 4.67 / 3.36 | 10.9 / 0.61% | 6.37 |
| stricter speckle (100 px, 50 mm) | 10.1 / 4.5% | 4.5 / 1.8 | same | same | same | same | same | 6.37 |
| stricter speckle (200 px, 20 mm) | 11.7 / 4.9% | 3.8 / 1.4 | same | 82.7 / 78.9% | 81.0 / 83.7% | 4.66 / 3.35 | 10.8 / 0.43% | 6.37 |
| **edge filter** (a jump over max(20 mm, 2%) to a neighbour: both sides, 1 px) | 10.9 / 5.0% | **0.4 / 0.3** | 2.27 / 1.73 | 83.0 / 79.0% | **81.8 / 83.9%** | 4.56 / 3.35 | **9.7 / 0.38%** | 6.36 |
| edge filter, far side only | 10.5 / 4.8% | 0.6 / 0.4 | 2.27 / 1.73 | 82.8 / 78.9% | 81.3 / 83.9% | 4.62 / 3.35 | 10.3 / 0.49% | 6.36 |
| grazing cut (normal more than 80° from the ray) | 17.9 / 11.4% | 0 / 0 | 2.21 / 1.69 | 84.0 / 79.5% | 82.5 / 84.1% | 4.41 / 3.27 | 9.1 / 0.16% | 6.30 |
| edge filter + grazing cut 80° | 18.1 / 11.5% | 0 / 0 | 2.21 / 1.69 | 84.2 / 79.6% | 82.7 / 84.2% | 4.38 / 3.26 | 9.0 / 0.11% | 6.30 |
| spatial (the SDK's Femto default: α 0.5, δ 5 mm, 1 pass) | 10.0 / 4.5% | 5.1 / 2.3 | 2.41 / 1.96 | 82.6 / 78.5% | 80.8 / 83.9% | 4.87 / 3.32 | 11.1 / 0.63% | 6.42 |
| spatial, strong (δ 20 mm, 2 passes) | 10.0 / 4.5% | 2.4 / 1.0 | 1.10 / 0.83 | 82.3 / 78.3% | 80.5 / 83.4% | 5.10 / 3.58 | 11.3 / 0.68% | 6.46 |
| spatial with its hole radius 1 (fills 47 / 61% of holes) | 5.3 / 1.7% | 5.3 / 2.5 | 2.41 / 1.96 | 81.5 / 77.7% | 79.7 / 83.5% | 5.05 / 3.37 | 11.7 / 1.14% | 6.46 |
| temporal (the SDK's Femto default: 0.1, 0.4) | 10.0 / 4.5% | 4.7 / 1.9 | **1.12 / 0.85** | 83.1 / 79.4% | 81.0 / 84.0% | 4.62 / 3.34 | 11.1 / 0.61% | 6.43 |
| hole filling, farthest (fills 93 / 99% of holes) | 0.7 / 0.0% | 5.0 / 2.0 | 2.28 / 1.74 | 82.1 / 78.4% | 80.8 / 83.6% | 4.70 / 3.39 | 11.0 / 0.82% | 6.40 |
| decimation 2× (median) | 10.0 / 4.4% | 19.2 / 8.6 | 2.02 / 1.57 | 82.8 / 79.0% | 78.7 / 81.1% | 5.81 / 4.39 | 10.6 / 0.87% | 6.45 |

**The filled pixels alone** (hole filling, against the other camera's raw median): 44–46% within 10 mm, robust σ 15–17 mm,
and only 34–39% within 50 mm at all. Measured pixels: 79–83%, 4.1–4.5 mm and 69–90%. Nearest-neighbour filling is no
better.

What the table says:
- **Filters that remove bad pixels help a little; filters that smooth or fill do not.** The edge filter takes out 83–91% of
  the flying pixels, cuts the leave-one-out floaters by 11% (left) and 38% (right), and raises within-10 mm by 0.9 and 0.2
  points. It costs half of the valid pixels within 2 px of a depth step.
- **A grazing cut at 80° does a little more for accuracy, but it costs coverage** (27.3 → 25.6% of the other camera's
  pixels). Fusion should down-weight by incidence instead of cutting, as v2's fusion does.
- **Smoothing does not help a TSDF that averages 40 frames.** The temporal filter halves per-frame noise but leaves the
  fused result unchanged. The edge-preserving spatial filter adds flicker on slanted surfaces, where its 5 mm threshold
  flips from frame to frame, and slightly worsens σ and the table.
- **Hole filling invents depth: never for measured geometry** (ADR 0040, "completion is dangerous"). Nor does the spatial
  filter's hole radius.
- **Halving the resolution (decimation)** costs 2 points of within-10 mm and about 1 mm of σ at 5 mm voxels. The binned
  mode bins raw signal, so it is not the same thing (its noise is lower), but it pays this resolution cost too.
- **So: record raw and filter in the pipeline.** Every host filter here is reproducible offline from raw frames. The
  SDK's soft filter is not, because it runs before the frame reaches us.

### 2.4 The two free-running Femto Bolts do interfere, a little

Their capture times drift through each other (the right camera is 0.5% fast), so in scene1 73 frames per camera have the
other camera's exposure within 13 ms (an overlap of the 12.8 ms exposures). For each frame: its mean deviation from the
per-pixel temporal median on stable pixels within 1.5 m.

| | left | right |
|---|---|---|
| Median deviation, frames ≥ 30 ms apart | 0.936 mm | 1.010 mm |
| Overlapping frames above the apart frames' 99th percentile | **11 of 73** (apart frames: 4 of 308) | **13 of 73** (apart frames: 4 of 307) |
| Worst overlapping frame | +82% (1.71 mm); invalid 0.55% against 0.24% | +26% (1.27 mm); invalid 0.44% against 0.29% |
| The 10 noisiest frames | 10 within ±10 ms | 9 within ±12 ms |

So about one overlapping frame in six is hit (consistent with the 125 µs laser pulses coinciding only at some offsets):
about 2–3% of all frames, each noisier by up to a few tenths of a millimetre on average. **Hardware sync with a ≥ 160 µs
depth delay removes it.** Until then, fusion can drop frames whose |Δt| to the other camera is under 13 ms (global
timestamps), or gate frames by their deviation from the running median. This answers P0's open interference item for
Femto against Femto, from data already recorded. A direct one-camera-at-a-time check is in the run-sheet.

## 3. What only the robot can answer

Mode (binned and wide against NFOV unbinned: noise, holes and coverage on our scene), the soft filter off, the Jetson's
load at 15 fps and in WFOV unbinned (CPU, USB, disk, drops), the warm-up curve (now logged as the device temperature),
hardware sync once the cables are in the hub, and the SDK's own filters against these emulations. The A/B list is in
`docs/recon-capture-runsheet.md`, part A, and `robot/femto/depth_quality.py` scores it.
