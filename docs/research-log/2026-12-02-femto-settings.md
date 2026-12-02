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
