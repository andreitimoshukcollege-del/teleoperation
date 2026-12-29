# 39. A Femto Bolt depth model for the twin's cameras

## Status

Proposed (2026-11-25), branch `femto-depth`, from `v2-views` (c3503b9). Amended 2026-12-01 (branch `femto-tune`, amendment
1 below) after a first twin check: the model refitted against the twin's own takes, a CPU-only geometry `warp`
(`femto-warp`, now the recommended model), and `depth_stats.py --categories` as the take-level check. Amended 2026-12-27 (branch
`cam-match`, amendment 2 below): depth and colour of all three cameras fitted to our own recordings, and made-up recordings of
the table scan with their exact truth.

**Why it exists.** The JetRover's real third-person cameras are two Orbbec Femto Bolts (`left` and `right`, docs/adr/0014
amendment 4). Their depth is not recorded yet: they need DC power, and the adapters are on order. Models trained on the
twin's depth should transfer to theirs. The twin records exact depth (ADR 0032 decision 5), and a time-of-flight camera
records something quite different: its own pose and lens, a hexagon of illumination, noise, smoothing, holes at edges and at
grazing angles, and millimetre steps. This ADR adds, opt-in, a recorded stream of that depth for chosen cameras, beside the
exact depth and without changing it. It is a new sensor model in the recorded data, so it needs an ADR (CLAUDE.md, "Where
new code goes"). It adds no `Contracts/` interface and no predictor: nothing on the headset or in Core reads it.

## Context

- **The device.** The Femto Bolt carries Microsoft's Azure Kinect 1-megapixel ToF depth module. It runs the same depth
  engine (on the host) and the same depth modes ("identical operating modes and performance": Orbbec's comparison page).
  So Azure Kinect evaluations apply to it. Its colour camera differs: 80° × 51° at 16:9, against the Azure Kinect's 90° × 59°.
- **The mode we will record.** `just femto-record` (robot/femto/femto_record.cpp) records NFOV unbinned, 640×576 Y16 in
  mm, raw (distorted), with Orbbec's calibration.json (intrinsics, distortion, `depth_to_color` extrinsic).
- **The twin.** `third-left` and `third-right` are the Femto Bolts' analogs: fixed in the room, 640×360, 69°, about 1 m
  from the work area. The safety datasets must not change, and every existing stream must stay byte-identical with the
  model off.
- **No real Femto depth exists yet.** This ADR works from published specifications, papers and a public dataset, and says
  how our own recordings replace each number.

## Evidence

### Published figures

| Figure | Value | Source |
|---|---|---|
| Depth modes | NFOV unbinned 640×576, 75°×65°, 0.5–3.86 m, 12.8 ms exposure; NFOV 2×2 binned (software) 320×288, 0.5–5.46 m; WFOV 2×2 binned 512×512, 120°×120°, 0.25–2.88 m; WFOV unbinned 1024×1024, 0.25–2.21 m, 20.3 ms, ≤15 fps (Femto ≤25); passive IR 1024×1024, 1.6 ms | [Microsoft, hardware specification][ms-hw]; [Orbbec, Femto Bolt hardware specifications][ob-hw] |
| Frame rates | 5, 15, 25, 30 fps (Femto Bolt; the Azure Kinect has no 25) | [ob-hw] |
| Range conditions | 15–95% reflectivity at 850 nm, 2.2 µW/cm²/nm ambient; "depth may be provided outside the operating range… depends on an object's reflectivity" | [ms-hw], [ob-hw] |
| Systematic error | typical < 11 mm + 0.1% of distance, excluding multipath (the mean over many frames minus ground truth) | [ms-hw], [Microsoft, depth camera][ms-depth] |
| Random error | standard deviation ≤ 17 mm (temporal, on a static scene) | [ms-hw], [ms-depth] |
| Invalid pixels | value 0. Causes: outside the active illumination mask (a hexagon in NFOV), saturated IR, low IR signal, filter outlier, multipath (corners, and mixed foreground/background at edges; more at edges in fast motion) | [ms-depth]; [Orbbec, depth camera][ob-depth] |
| Pixel, illuminators | 3.5 µm ToF pixel, per-pixel gain selection; two NIR lasers (NFOV, WFOV) | [ms-depth] |
| Depth vs colour camera | the depth camera is tilted 6° down from the colour camera; the NFOV illuminator is not tilted | [Microsoft, coordinate systems][ms-coord] |
| Factory extrinsic (one Azure Kinect) | depth → colour translation (−31.97, −1.94, 4.25) mm, rotation 6.03° about x | `TestCalibration.json` in the [Azure Kinect SDK][ms-sdk] (MIT) |
| Factory extrinsics (two more units) | (−32.29, −2.64, 4.37) mm, 5.1°; (−32.06, −2.19, 5.54) mm, 5.6° | HILO's `cam_params_arc*.json` ([HILO][hilo]) |
| Depth intrinsics (one unit, NFOV unbinned) | fx 515.99, fy 515.49, cx 326.75, cy 326.09 (the principal point 38 px below centre); radial k1 −0.3435, k2 0.2326 | [hilo] |
| Depth-to-colour alignment error | Femto Bolt max < 4 px, mean < 2 px (Azure Kinect < 15.05 / 7.8) | [Orbbec, comparison][ob-cmp] |
| Temporal noise, NFOV unbinned, white wall, centre | 0.61 mm at 0.8 m, 0.89 at 1.5 m, 1.78 at 3.0 m (binned: 0.50, 0.58, 0.98) | [Tölgyessy et al. 2021][tol], Table 2 |
| Warm-up | about +2 mm drift until stable; 40–60 min (Tölgyessy); 35 min ([Lopez Paredes et al. 2023][lp]) | [tol] §4.1, [lp] §IV-A |
| Accuracy and precision | error ≤ 3 mm, σ < 3 mm and rising linearly with distance (0.5–3 m) | [lp] §IV-B; [Song 2021][song] |
| Reflectivity | less reflective materials have higher σ; mirror-like foil reads farther and noisier; porous or translucent materials shift the distance | [tol] §4.4 |
| Flying pixels | present at the edges of a panel at 1.5 m; "inaccurately placed outside the actual object" | [tol] §4.7, [lp] §IV-E, [song] §5.6 |

### Sample data and what it shows

**The data.** [HILO][hilo] (Song, Li, Banerjee, Banerjee, 2025; zenodo 15263380; **CC BY 4.0**). It has 144 tabletop
scenes of 10 everyday objects on a turntable, from two wrist-mounted Azure Kinects at about 0.4–0.9 m. Its `depth_raw` is
the device's NFOV-unbinned output, unaltered: 640×576 16-bit mm, with the hexagon. 162 frames of 6 scenes, all 8 arcs, were
read out of the 39 GB zip by HTTP range requests (61 MB, with the object masks and calibration). They sit in
`~/scratch/agent-femto-depth/data/hilo/` on the GPU machine, treated as untrusted (only PNG and JSON were decoded, with
`python -I`). Also fetched there, CC BY on Zenodo: the PDFs of [lp] (7937972) and [song] (5665338). Microsoft's office sample
recordings were not used: their licence is not stated. No Femto Bolt recording with a licence was found.

**Measured** (`~/scratch/agent-femto-depth/tools/hilo_*.py`; repeated with the repo's `robot/isaac/depth_stats.py`):

| Quantity | HILO raw depth |
|---|---|
| Illuminated (valid in any frame) | 82.5% of the raw image: a hexagon whose top and bottom are the sensor's edges. In undistorted coordinates it spans x −0.72…0.69 and y −0.72…0.54 (about 70°×64°) |
| Invalid inside it | 1.7% a frame (p10 0.8%, p90 3.0%); the table 1.1%; object interiors 0.05% |
| Table invalid by incidence | ≤ 1.1% below 65°; 3.2% at 65–70°, 1.6% at 70–75°, 7.0% at 75–80°, 25% at 80–85° (a lower bound: wholly invalid patches drop out of the region measured) |
| Table invalid by signal cos i / Z² (m⁻²) | < 1.4% at ≥ 0.5; 4% at 0.25; 7.7% at 0.18; 17% at 0.125 |
| Near the object outline | table side, 1–4 px: 28, 21, 11, 7% (5% baseline further out); object side, 1 px: 3.7%. Below objects, where they stand on the table (no depth step): 9.5% at 1 px, against 29–36% at the sides and top. Left and right are alike: no visible illumination shadow |
| Steps (row and column transitions between stable pixels) | 40–100 mm: gap 5.8 px, 0.22 invalid and 3.4 flying px each; 100–300 mm: 6.3 px, 0.77 and 3.4; over 300 mm: 6.3 px, 3.3 and 0.7. Small steps are smoothed into ramps; big ones are invalidated |
| Per-pixel noise on the table (< 60°) | σ 1.08, 1.16 and 1.49 mm at 0.4–0.7, 0.7–1.0 and 1.0–1.3 m, spatially correlated: ρ 0.73, 0.46, 0.22, 0.05 at 1–4 px (a 4-px box gives 0.75, 0.5, 0.25, 0). The engine smooths over about 4 px |
| Quantisation | 1 mm (96% of integer values occupied) |
| Range | valid depth down to 0.20 m (0.1st percentile 202 mm, 1st 230 mm): NFOV unbinned gives depth well inside its 0.5 m "operating range" |
| PNG size | 121 KB a frame |

The spatial σ (≈1.1 mm at 0.8 m) is about twice Tölgyessy's temporal σ (0.55 mm with quantisation removed). So about 0.7–0.9
mm of a frame's roughness is static for a given view: an intensity-related bias that ToF sensors show, and texture. The
model keeps the two apart.

## Decision

1. **A depth model, `teleop_isaac/depth_model.py`** (pure numpy and OpenCV, no Isaac), with its parameters in a model file
   (`robot/isaac/depth_models/*.json`, format `teleop-depth-model` version 1). Opt-in: `renderer.py --depth-model FILE`,
   `just isaac-jetrover-host ... depth_model=femto-nfov`. Without it the renderer makes no extra camera, adds no stream,
   record or file, and keeps its encode pool as it was.
2. **The depth sensor's own view** (geometry `sensor`). For each named camera fixed in the room, Isaac renders a second
   camera at the depth sensor's pose: the colour camera's pose composed with the SDK's depth-to-colour extrinsic (the depth
   sensor at t, its axes R's columns; 32 mm to the colour camera's left, 6° down). It moves with the camera's per-take
   jitter.
   - **The render:** a centred pinhole at 0.86 × the raw focal length (443.8 px), 646×644, which covers the raw image's
     undistorted extent.
   - **The raw grid:** it is resampled onto the device's raw 640×576 grid through the rational distortion, nearest pixel,
     so no depth is ever blended.
   - **So `depth_femto` is the kind of image `femto-record` writes:** its intrinsics (OpenCV convention, pixel centres at
     integers), its lens distortion, its hexagon.
   - **Geometry `same`** applies the model to a camera's own exact depth and pinhole instead: no extra render, no offset or
     distortion. It is also offered for the view cameras (ADR 0038 V).
3. **The model, per pixel, in order:**
   1. **The engine's smoothing.** A centred 3-tap box (`blurPx` 3) over pixels of the same surface. It is blended out where
      the 5-px window spans more than `mixMm` 250 mm (logistic width 20 mm). Small steps become ramps of flying depths; big
      steps stay sharp.
   2. **Invalidation (0),** each cause an independent draw:
      - outside the illumination polygon (HILO's hexagon in undistorted coordinates), out of [0.2, 5.46] m, or no hit;
      - **steps:** a pixel whose window spans more than 40 mm is invalid with probability g(span) on the far side (`bg`
        1.0) and none on the near side (`fg` 0), g a logistic at 300 mm, 30 mm wide. Next to nothing (the room is an HDRI
        at infinity), the near side is kept;
      - **low signal:** a = ρ cos i / Z² through a logistic in ln a, 50% at a = 0.0036 (width 0.35). That is 5% at the
        spec's limit (ρ 0.15 at 3.86 m), so at the twin's 1 m only near-black surfaces at grazing incidence drop out,
        matching HILO's 0.05% on objects. ρ comes from the visible luminance, linear, mapped to 0.15–0.9 (a proxy: NIR
        reflectance is not colour);
      - **grazing:** a logistic at 86.2°, 3.4° wide (HILO's table);
      - **dropouts:** 0.05% of pixels.
      - Incidence comes from the depth's own normals, each tangent taken towards the neighbour nearer in depth, so a
        silhouette pixel gets its own surface's slope, not the step's.
   3. **Systematic error, per take and camera:** an offset (sd 2 mm: device spread and warm-up), a scale (sd 0.1%: the
      spec's 0.1% of distance) and a smooth field (4 slow waves, sd 1 mm).
   4. **Random error:**
      - **per frame:** σ² = σ0² + σ1² Z²/(ρ cos i), with σ0 0.117 and σ1 0.554 mm/m. That is Tölgyessy's NFOV-unbinned
        temporal σ, quantisation removed, least-squares at ρ 0.9;
      - **static per take:** 0.7 mm;
      - **both** are white noise box-filtered over 4×4 px and normalised: HILO's correlation.
   5. **Quantisation** to 1 mm.
   - **Determinism.** Every draw comes from `SeedSequence([tag, BK seed, change, sha256(camera)[:8], frame])`. A take's
     modelled depth is a pure function of its exact depth (the tests check it).
4. **The edge numbers are fitted** (`robot/isaac/depth_fit.py`), not guessed.
   - **The scenes:** HILO-like tabletops (boxes, upright cylinders, a floor 0.75 m below), ray-cast through the twin's own
     render-to-raw path.
   - **The fit:** a coordinate descent over `blurPx`, `windowPx`, `bg`, `fg`, `r50Mm`, `rWidthMm`, `mixMm` and
     `mixWidthMm`, fitted to HILO's step statistics and outline profile. Its loss fell from 98 (first guess) to 1.65.
   - **The bug it exposed:** central-difference normals at silhouettes invalidated 42% of objects' outline pixels, against
     HILO's 3.7%. It was fixed (item 3).
5. **Recorded** (trainer/contract/SESSION_FORMAT.md):
   - **the streams:** `<camera>.depth_femto`, a 16-bit PNG in mm with 0 invalid. Optionally `<camera>.depth_femto_aligned`,
     the same depth warped into the colour camera as the SDK's depth-to-colour transform does (a z-buffered 2×2 splat). With
     the model's `views`, also `view<k>.depth_femto`;
   - **`FM`,** one per stream in each preamble: the image's camera model with its distortion and pixel-centre convention,
     its pose in `CM`'s frame, the model's sha256, and the take's offset and scale;
   - **`isaac/depth_model.json`:** the model as read;
   - **an `FD` reason:** `<camera>.depth_femto-no-image`;
   - **`recordEvery`** (default 1; 2 is the Femto's 15 fps) thins the stream.
   - **What stays unchanged:** `CM`, the exact `depth`, every other stream and record. Every reader keys on `CM` cameras or
     named streams and passes over unknown tags. `test_depth_model_readers.py` builds the same LeRobot episode, camera
     sidecars and visibility from a take with and without the model.
6. **Shipped model files:**
   - `femto-nfov` (the default): NFOV unbinned behind `third-left` and `third-right`;
   - `femto-binned`: NFOV 2×2 binned, 320×288, a quarter of the render;
   - `femto-same`: no extra render, plus every view camera.
   Until our devices are recorded, the camera model and distortion are HILO unit A's, the extrinsic is Microsoft's test
   unit's (MIT), and the hexagon is HILO unit A's. `python -m teleop_isaac.depth_model --from-calibration calibration.json`
   writes a model file from `femto-record`'s calibration (Orbbec's K, k1–k6 and p1–p2, `depth_to_color`).

### The model against HILO

The same statistics (`depth_stats.summarise`), on HILO's 162 frames and on the model over 24 HILO-like synthetic scenes:

| | HILO raw | femto-nfov model | exact depth |
|---|---|---|---|
| Steps 40–100 mm: gap, invalid and flying px | 5.8, 0.26, 3.3 | 3.5, 0.45, 2.2 | 2.3, 0, 1.1 |
| Steps 100–300 mm | 6.3, 0.80, 3.3 | 5.9, 0.70, 4.0 | 2.6, 0, 0.7 |
| Steps over 300 mm | 6.2, 3.2, 0.66 | 6.1, 3.4, 0.87 | 2.1, 0, 0.1 |
| Per-pixel σ on the plane; ρ at lags 1–4 | 1.05 mm; 0.72, 0.43, 0.20, 0.04 | 1.17 mm; 0.69, 0.46, 0.23, 0.01 | 0.52 mm (rounding and resampling staircase) |
| Quantisation | 1 mm | 1 mm | 1 mm |
| Outline, table side 1/2/3 px, object side 1 px (minus HILO's 5% baseline) | 23, 16, 6; 3.7% | 18, 18, 7; 6.8% | — |
| Invalid in the lit region | 2.7% (p90 4.0%) | 9.1% (p10 1.1%, p90 27%: the synthetic scenes include a far floor at grazing incidence) | 1.5% (no hit) |
| PNG a frame | 121 KB | 166 KB | — |

**Where it falls short:**
- Small steps are narrower than HILO's (3.5 against 5.8 px). HILO's objects are curved, so part of its ramps is geometry.
- Grazing faces lose pixels one by one where a real engine probably loses patches.
- The 14% coarser render leaves a ~0.5 mm staircase on slanted surfaces, under the noise.

### Not modelled

- multipath at concave corners: HILO's contact lines show 5–8% extra invalid pixels within 2 px;
- saturation of specular or retroreflective surfaces (the `signal.saturation` slot is off);
- NIR reflectance apart from colour;
- motion widening edge invalidation;
- warm-up drift over a take;
- the room: the HDRI is at infinity, so it gives 0 where a real wall would give depth;
- WFOV modes;
- a camera on the arm with geometry `sensor` (refused).

## Cost (estimated offline; not measured on a twin)

- **GPU.** ADR 0038 V estimates about 4 ms of GPU per 640×360 camera per twin frame, about 12% of the 5090 at 30 fps.
  A `femto-nfov` depth render is 646×644, 1.8 times the pixels: about 7 ms, about 22% a sensor, about 43% for the two.
  - **One twin alone** (about 32–40% today) would run at about 75–83%: 30 fps is plausible.
  - **Both twins** (63–80% today) would go well over 100%. So `femto-nfov` runs on one twin with the other stopped.
  - **`femto-binned`:** 323×322, about 5% a sensor, about +11% a twin. Both twins at +22% would reach 85–102%:
    borderline.
  - **`femto-same`:** no GPU.
  - Render-product overheads may make the costs less than proportional to pixels; the twin check measures them.
- **CPU.** About 21 ms a camera-frame on one thread (Ryzen 9 9950X3D, numpy 2.2, OpenCV 4.12). It runs on the encode pool
  (4 threads), off the render thread, which sustained 60 two-camera frames a second: about 1.3 cores at 30 fps. On the
  render thread: two extra read-backs (646×644 float and RGB) and copies, an estimated 2–3 ms. PNG encoding, about 3 ms a
  frame.
- **Disk.** 120–170 KB a frame: 13–18 GB an hour a camera at 30 fps, so 26–36 GB an hour for two, on top of a twin's
  about 10 GB an hour. `recordEvery: 2` halves it. 166 GB were free on 2026-11-25.

## The twin check (needs the coordinator's slot and the user's go; the branch must be on GitHub)

1. **Frame rate, one twin, the other stopped.** About 2 minutes each of
   `just isaac-jetrover-host jetrover-mixed auto 0 true none -1 <model>` for `none`, `femto-same`, `femto-binned` and
   `femto-nfov`, each with a short take recorded.
   - Read `[render] N fps` and the render/read ms in the 5 s reports.
   - **Pass:** at least 29.5 fps and no `encoder-behind` `FD`.
   - Then, if `femto-binned` passes, twin 0 with it beside twin 1 without.
2. **A short check, 4 takes, `build=false`,** on that twin with `femto-nfov`. Then on the GPU machine:
   - ~~`robot/isaac/verify_session.py <take>`~~ (amendment 1: it reads FR3 takes only and refuses a JetRover take with
     "not a serial-chain profile"; the take-level check is `depth_stats.py --categories`, below);
   - `python3 robot/isaac/depth_stats.py --take <take> --camera third-left` (and `third-right`). **Pass:**
     - `planeInBase` medianZ within 5 mm of the table top (−0.196 m on jetrover-mixed): the pose, extrinsic and distortion
       chain is right;
     - in-lit invalid share 1–10%;
     - per-pixel σ 0.8–1.6 mm;
     - quantisation 1 mm;
   - for the user, a contact sheet of exact and `depth_femto` frames.
3. **What to look for on the sheet:**
   - the hexagon, with its corners black;
   - thin black rims on the far side of every object against the table or floor, and none on the near side;
   - small steps (clutter, a lid) softened, not cut out;
   - the HDRI room black;
   - the table near-uniformly valid, with a few holes only where it is seen nearly edge-on;
   - a faint mottled texture of about 1 mm;
   - `depth_femto` shifted a few centimetres relative to the exact depth (the 32 mm baseline, the 6° tilt, the lens).

## Validating against our own Femto Bolts once they are powered

1. **Record.** `just femto-record` a still tabletop (the table, boxes, a cylinder, a dark object and a shiny one) at
   0.6–1.5 m, 10 s at 30 fps from both cameras, then 10 s with something moving.
2. **Their own geometry.** `python -m teleop_isaac.depth_model --from-calibration <rec>/left/calibration.json >
   depth_models/femto-left.json` (and right). This replaces K, the distortion and the extrinsic. The rest stays.
3. **Measure.** `python3 robot/isaac/depth_stats.py <rec>/left/depth --calibration <rec>/left/calibration.json --still`.
   It gives:
   - the temporal σ by depth: refit `sigma0Mm` and `sigma1MmPerM`;
   - the plane σ and ρ: `staticMm` is the spatial minus the temporal σ in quadrature, and `kernelPx` the correlation;
   - the step statistics: replace `depth_fit.TARGET` and rerun `depth_fit.py`;
   - the in-lit invalid share;
   - `litPolygonTan`: the new `illumination.polygonTan`.
4. **Compare.** Run the same statistics on a twin take recorded with the refitted model, and compare number for number.
   Once the Femto Bolts are calibrated to the robot's base (ADR 0014 amendment 4, "Not done"), place the twin's cameras
   there, so like views are compared.

## Alternatives considered

- **The model on the colour camera's own depth only (`same`).** It is free, but it has the wrong pose, field of view,
  lens and baseline: the occlusion rims a model learns from would be in the wrong places. It is kept as the cheap option.
- **An undistorted pinhole depth stream.** It is simpler for readers, but the engine works in sensor pixels and our real
  data will be raw. Recording raw lets the validation compare raw against raw, and readers can undistort with `FM`.
- **Per-pixel independent noise.** HILO's ρ at 1 px is 0.73; independent noise would look wrong at a glance.
- **Physically simulating the ToF signal** (phases, multipath, the actual filters). The depth engine is closed, and
  nothing here could validate it.

[ms-hw]: https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/hardware-specification
[ms-depth]: https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/depth-camera
[ms-coord]: https://learn.microsoft.com/en-us/previous-versions/azure/kinect-dk/coordinate-systems
[ms-sdk]: https://github.com/microsoft/Azure-Kinect-Sensor-SDK/blob/develop/src/csharp/Tests/UnitTests/TestCalibration.json
[ob-hw]: https://doc.orbbec.com/documentation/Orbbec%20Femto%20Bolt%20Documentation/Femto%20Bolt%20Hardware%20Specifications
[ob-depth]: https://doc.orbbec.com/documentation/Orbbec%20Femto%20Bolt%20Documentation/Depth%20Camera%20(Femto%20Bolt)
[ob-cmp]: https://doc.orbbec.com/documentation/Orbbec%20Femto%20Bolt%20Documentation/Femto%20Bolt%20Comparison%20with%20Azure%20Kinect%20DK
[tol]: https://doi.org/10.3390/s21020413
[lp]: https://doi.org/10.1109/JSEN.2023.3273165
[song]: https://doi.org/10.5281/zenodo.5665338
[hilo]: https://doi.org/10.5281/zenodo.15263380

## Amendment 1 (2026-12-01): refit on the twin's takes, `femto-warp`, the take-level check

### The first twin check

One twin, quiet machine, takes 20261125T183522Z-take321 to 183738Z-take324 (`jetrover-mixed`, `femto-nfov`):

- **Frame rate:** none 30.0, `femto-same` 29.9 (pass), `femto-binned` 28.9 and `femto-nfov` 24.3 with `encoder-behind`
  frames (both fail the 29.5 bar).
- **depth_stats:** table plane within 3.2 mm, 1 mm steps and σ 1.10–1.39 mm all passed, but the in-lit invalid share was
  7.4–14.3% against the 1–10% target and HILO's 1.7%.
- **The check itself:** `verify_session.py` reads FR3 takes only, so it could not be the check.

### Where the invalid pixels came from

`depth_stats.take_categories` warps each take's exact depth, mask and colour into the depth sensor's raw grid
(`depth_model.warp_to_raw`), so every raw pixel says what it sees. It can then rerun a model on that exact depth with each
cause counted (`--model`). Across the 8 camera-takes:

- **The empty room, not the model.** 87% of the in-lit invalid pixels are pixels where the exact depth hit nothing. The
  room is an HDRI at infinity: the arm, sweeping in front of it, lights pixels that are empty in the other frames. 64–91%
  of them were the arm in another frame. HILO's turntable scenes have no such pixels, and a real room's walls would give
  depth there. So the figure to hold against a real camera is **the invalid share among lit pixels with a hit**.
- **The rules under-fired at small and medium steps.** HILO's outline profile was re-measured on the table plane only. The
  first fit's 28/21/11% counted the turntable's gap ring and anything else next to an object. On the table plane, by the
  depth step at the outline (`depth_stats.outline_by_step`; HILO's local floor of 2.5% taken off):
  - 40–100 mm: 3.4% and 3.6% at 1 and 2 px;
  - 100–300 mm: 15.8, 11.3, 4.8 and 2.1% at 1–4 px;
  - over 300 mm: 56, 54, 20 and 10%;
  - under 40 mm (objects standing on the table): 6.5 and 3.5% at 1–2 px. That is contact multipath, still not modelled.

  The first rule was a logistic in the window's range at 300 mm, 30 mm wide. It gave 0.8% at 40–100 mm and 5.4% at
  100–300 mm on the twin's outlines.
- **No isolated losses in HILO.** HILO's table has no isolated invalid pixel: of 6.8 M table pixels whose 15 × 15
  neighbourhood is otherwise all plane, none is invalid. Every invalid table pixel lies in a feature (the gap ring, the far
  edge, beside objects). The first model's 0.05% dropouts and per-pixel grazing draws scattered single holes over the
  twin's table (the contact sheet's speckle).
- **A resampling artefact.** Incidence taken on a grid resampled from a coarser one reads repeated pixels as flat. It is
  now taken on the grid the depth comes from (the render, or the colour camera's), then resampled.

### What changed

- **The step rule** (model files with `s50Mm`; files without it keep the first rule):
  - a pixel with a hit nearer by more than `jumpMinMm` within Chebyshev distance d ≤ `windowPx`//2 is lost with
    probability `bg` · g(step) · f(d);
  - g is a logistic in ln(step), 50% at `s50Mm`, width `sWidth`;
  - f(d) = L((`reachPx` − d)/`reachWidthPx`) / L((`reachPx` − 1)/`reachWidthPx`), capped at 1;
  - the near side (a farther hit or nothing within 1 px) is lost with probability `fg` · g;
  - refitted by `depth_fit.py`: 8 synthetic scenes plus 24 frames of the four takes' warped exact depth, against HILO's
    outline-by-step profile and the step statistics. The result: `s50Mm` 450, `sWidth` 0.55, `reachPx` 3, `reachWidthPx`
    1, `windowPx` 5, `bg` 0.9, `fg` 0, `blurPx` 3, `mixMm` 250, `mixWidthMm` 20.
- **Patches** (`patchPx` 4; 2 binned): the signal, grazing and dropout rules draw from one normal field correlated over
  about 4 px (coarse noise, upsampled bilinearly and renormalised) instead of independent uniforms, so the same share of
  pixels is lost, but in clumps. `dropout` 0.
- **Geometry `warp`** (`femto-warp.json`):
  - each third-person camera's own exact depth and colour are moved on the CPU into its depth sensor: back-projected,
    carried through the extrinsic and the lens, and splatted onto raw pixel centres within 0.62 px, the nearest winning;
  - holes take their farther neighbour;
  - no extra render and no extra read-back: the render thread does what it does for `femto-same`;
  - the cost of it: the depth sensor sees 65° up and down against the colour camera's 42°, so the raw image's top and
    bottom bands are 0, and the resampling is nearest-source, as the sensor geometry's is nearest-pixel. On a slanted
    table it is within 1.5 mm in the median (the tests);
  - `FM` geometry `warp` carries the raw grid and the depth sensor's pose, as `sensor` does.
- **Cheaper arithmetic, same model:**
  - incidence from cached per-grid terms (with P = z r, cos = |z J| / (|m| |r|));
  - uniform white noise under the 4 × 4 box (normal to within kurtosis −0.075);
  - reflectance by one grey lookup (BT.601 grey of the encoded values, linearised; it was a linear-luminance mix);
  - sparse logistics, and one edge draw per step pixel.

  Draws differ from the first model, so the 2026-11-25 takes are not reproduced bit for bit; their model files still
  parse and run.

### Before and after, per category

Below, "recorded" is the takes' own `depth_femto` (first model, geometry sensor). The other two columns are reruns on the
same takes' warped exact depth, every 15th frame, 8 camera-takes pooled (means, with the range over camera-takes):

| Category | HILO raw | Recorded (first model) | First model, rerun | Refit `femto-warp` |
|---|---|---|---|---|
| In-lit invalid, all | 1.7% (p90 3.0%) | 14.9% (10.3–20.8) | 12.2% | 12.1% (8.3–17.1) |
| … of which no hit (the HDRI room) | 0 | 13.1% | 11.2% | 11.1% |
| **In-lit invalid among hits** | 1.7% | 2.4% (1.8–3.2) | 1.2% | **1.05%** (0.78–1.47) |
| Ground (table, mat, clutter), ≥ 5 px from objects | 1.1% (all in features; clean table 0.00%) | 0.22% | 0.15% | 0.10% |
| Object interiors | 0.05% | 0.46% | 0.45% | 0.54% (0.04–1.36) |
| Arm interior | — | 1.4% | 0.80% | 0.88% |
| Outline 1/2 px, 40–100 mm | 3.4 / 3.6% | 0.8 / 0.3% | 0.2 / 0.2% | 2.3 / 2.0% |
| Outline 1/2/3/4 px, 100–300 mm | 15.8 / 11.3 / 4.8 / 2.1% | 5.4 / 3.5 / 1.5 / 0.5% | 8.0 / 5.9 / 1.3 / 0.3% | **14.8 / 12.1 / 2.8 / 0.4%** |
| Outline 1/2/3/4 px, over 300 mm | 56 / 54 / 20 / 10% | 70 / 53 / 11 / 0.5% | 68 / 55 / 3 / 0.5% | 41 / 33 / 5 / 0.1% |
| Object side, 1 px | 3.7% | 12.4% | 4.7% | 4.6% |
| Ground by incidence: < 65° / 65–70° / 70–75° | ≤ 1.1% / 3.2% / 1.6% (with features) | ≤ 0.3% / 0.6% / 1.2% | ≤ 0.2% / 0.4% / 1.0% | ≤ 0.14% / 0.35% / 1.0% |
| Cause shares among hits (rerun): edge / grazing / signal / dropout | — | — | 0.52 / 0.57 / 0.05 / 0.04% | 0.46 / 0.56 / 0.05 / 0% |

Notes on the table:
- **Recorded against the rerun.** The recorded frames lose more than the rerun (2.4 against 1.2% among hits, 12% against
  5% one pixel inside objects). The labels come from the warp, and the depth sensor's own render draws silhouettes up to a
  pixel apart from it, so a recorded far-side rim pixel is often labelled object. The reruns compare like with like.
- **Outlines over 300 mm.** The refit lands under HILO's profile on the twin's own outlines (41/33% against 56/54%). The fit
  pooled the synthetic scenes, whose big steps are bigger; there are 3,300 such outline pixels in the four takes.
- **Object interiors.** These stay above HILO's 0.05%. HILO's objects are white convex toys; the twin's planks, rods and
  posts are often seen edge-on, and grazing takes them.
- **The step statistics** (gap, invalid and flying px per transition) on the fit's frames: 4.7, 0.46, 2.3 (40–100 mm); 6.0,
  0.92, 3.2 (100–300); 5.8, 2.6, 0.8 (over 300). HILO's: 5.8, 0.22, 3.4; 6.3, 0.77, 3.4; 6.3, 3.3, 0.7.

### Speed

CPU per camera-frame, measured offline on the GPU machine with Isaac's numpy 2.3 under the batch's load (load average
about 20; the first model in the same minute for comparison):

| | First model | Refit |
|---|---|---|
| `femto-nfov` (sensor; resample, model) | 17.9 ms | 12.1 ms |
| `femto-warp` (warp, model) | — | 15.1 ms (the warp 5.4 ms) |
| `femto-same` (640×360) | about 11 ms (scaled) | 6.4 ms |
| `femto-binned` | 4.4 ms | 3.4 ms |
| PNG | 1.6 ms | 1.6 ms |

- **What limits `femto-nfov`.** The twin's 5 s reports show a recording frame at 28.7–29.7 ms of the 33.3 ms budget (render
  about 20 ms, reads 6.6 ms for 9 annotators). `femto-nfov` adds two render products and four read-backs (depth and colour
  per sensor) on the render thread. That is what took it to 24.3 fps and `femto-binned`, at a quarter of the pixels, to
  28.9 fps. The encode pool's CPU (cut by a third here) is not the limit.
- **`femto-warp` adds nothing on the render thread or the GPU** beyond `femto-same` (one copy of the depth it already read).
  Its encode-pool load is 2 × (15.1 + 1.6) ≈ 33 ms a frame, against about 25 ms for `femto-same` as checked. Estimated
  ≥ 29.5 fps on one twin and the same on each of two.
- **`femto-nfov` and `femto-binned` estimated unchanged** (24–26 and about 29 fps).
- **Recommended default: `femto-warp`.** `femto-nfov` stays for one twin when the full hexagon matters and 30 fps does not.

### The take-level check

```
python3 robot/isaac/depth_stats.py --categories <take>... --camera both [--every 10] [--model FILE] [--out FILE]
```

- **What it reports:** each camera-take's categories as above, and the pooled figures.
- **When it exits 1:** a category is outside HILO's range:
  - in-lit invalid among hits 0.5–5%;
  - ground ≤ 3%;
  - object interiors ≤ 1.5%;
  - outlines at 1 px, 100–300 mm 4–35%, over 300 mm 30–85% (each judged once there are 200 such pixels).
- **With the plane, noise and quantisation checks of `depth_stats.py --take`,** it replaces `verify_session.py` for
  JetRover takes. On the four takes: the recorded frames pass, the first model rerun passes and `femto-warp` rerun passes.

### Not changed

- the noise, quantisation, systematic error, signal and grazing numbers;
- the room (still an HDRI at infinity);
- contact multipath (HILO: 6.5 and 3.5% extra at 1–2 px where objects stand on the table);
- reflectance apart from colour.

The plane, σ and quantisation checks passed before and are untouched by the refit. They are to be confirmed on new
takes.

## Amendment 2 (2026-12-27): cameras fitted to our own recordings, and made-up recordings for the table scan

Branch `cam-match`. New code beside the live twin: `robot/isaac/scan_set.py`, `robot/isaac/scan_ruler.py` and the package
`robot/isaac/scan_sets/`. The twin, its scenes and goldens and its `depth_models/` are unchanged.

### Why

The table scan (docs/adr/0040) was developed on one table in one room. Whether it works with other things and in other rooms
can only be seen on recordings whose truth is known, and there was nobody at the lab to make any. The model above was fitted
to a public data set of another camera, for training data. The scan lives on things that data set does not show: what the
depth does at the edge of a book, how sharp and how grainy a picture is, how far a calibration is off on an ordinary day. So
this amendment adds models of our three cameras (two Femto Bolts in both depth modes, and the DaBai DCW on the arm; depth and
colour), fitted to our own recordings, and a generator that turns a scene description into a recording the **unchanged** scan
reads, with the exact truth beside it.

### Decisions

1. **Made offline, from a description.** `scan_set.py make scenes/<name>.json` writes the scan's own file format (`rec/`,
   `takes/`, `calib.json`) and a folder `truth/` that the scan never reads. No twin, no RobotHost, no graphics card. The arm
   moves as it did in a real sweep, and every picture's time comes from that recording's index files, so arrival delays,
   jitter and the drift between the clocks are real ones.
2. **Exact depth comes from rays cast at the truth's own meshes,** not from Isaac's depth picture: no lag behind the robot, no
   resampling, and what the cameras see is what the truth says, by construction. The colour is drawn from the same rays.
3. **One file of numbers per sensor, fitted to our recordings.** `femto.py`: a pixel gathers light from a patch, so edges read
   as neither side, bright things spread over dark ones, dark ones go missing. `arm_dcw.py`: a projector between two infrared
   cameras, so near things throw a shadow to the left, rims are lost, and there is a hole where the table mirrors the
   projector. `colour.py`: exposure, white balance, shutter, lens, contrast curve, sharpening, grain, JPEG.
4. **The limits were written down before the fits** (`limits.json`, `limits-arm.json`, `limits-colour-*.json`), from how much
   two real recordings of ours differ. A made-up camera passes when it keeps at least as large a share of its figures as two
   real recordings of different days keep, and no figure is over twice its limit (docs/metrics.md section 10). It is judged on
   recordings that were not used for the fit.
5. **The scan is told wrong places, as on a real day.** `errors.py` has the sizes the scan itself measured: the two Femtos 4.1
   degrees and 22 mm apart on 20 December, 2.4 and 18 on 15 December. The arm camera's 32 mm sit in **how the camera is
   mounted on the wrist**, not in the joints: with the joints as read, the arm's outline lies within 2.7 to 5.1 px in the
   fixed pictures; with the two joints turned as the scan's correction turns them, 5.2 to 7.0 px. (The scan's correction by
   two joint angles still brings the camera to within 4.5 mm, which is what it is for.)
6. **Two real tables are copied:** the things with the sizes the reference photographs give them (docs/adr/0040), at the
   places measured that day, painted with the colours of the real pictures. A copy is the only way to hold a made-up picture
   against a real one pixel by pixel, and to ask whether the scan makes the same mistakes on both. The paint is made of lab
   pictures and is not in the repository; without it a copy can't be made elsewhere.
7. **Other tables are drawn from a seed** (`mixed.py`) or written by hand; `scan_set.py` refuses a scene in which something
   sinks into what carries it, floats, or would fall over. A set is never changed once it is in use: a table made again with a
   better camera model gets a new name (`practice-10r`).

### How near the made-up cameras are to ours

Share of the figures that keep their limits, median of four random draws; in brackets the figures over twice their limit.

| Camera | Recording | In the fit? | Keeps | Needed | Two real ones: one evening / other days | |
|---|---|---|---|---|---|---|
| Femto depth, narrow (69 to 92 figures) | 20 December, still | yes | 88 % (0) | 83 % | 91 / 82 % | pass |
| | 20 December, second still | same evening | 89 % (0) | | | pass |
| | 20 December, printed board | same evening | 74 % (0) | | | MISS |
| | 1 December | no | 75 % (3) | | | MISS |
| Femto depth, wide (40 to 82 figures) | 15 December, still | yes | 90 % (0) | 87 % | 98 / 87 % | pass |
| | 15 December, second | same evening | 82 % (0) | | | MISS |
| | 3 December, three recordings | no | 60, 59, 60 % (7 each) | | | MISS |
| Arm depth (66 figures) | 20 and 3 December | yes | 94, 92 % (0) | 80 % | 92 / 67 % | pass |
| | 20 December, another | no | 83 % (3 to 4) | | | MISS |
| | 3 December, two others | no | 81 % (1), 73 % (0) | | | MISS |
| Femto colour (66 to 68 figures) | 20 December | last tuning | 83 % (0) | 80 % | 96-100 / 69-94 % | pass |
| | 18 December | no | 86 % (3) | | | MISS |
| | 3 December, three recordings | no | 73 % (0), 68 % (5), 77 % (2) | | | MISS |
| Arm colour (30 to 36 figures) | 20 December, sweep | last tuning | 83 % (0) | 75 % | - | pass |
| | 20 December, printed board | last tuning | 70 % (0) | | | MISS |
| | 18 December | no | 91 % (0) | | | pass |

A row passes when it keeps the needed share and no figure is over twice its limit. 20 December's colour was once kept closed, but
was used for the last tuning, so it is no test any more. The arm depth's rows are of an earlier run; its code is unchanged
since. The three rows of 3 December's wide depth hold a copy of that table against the real one, and miss mostly at edges. The
made-up table of 15 December, held against the same three recordings, keeps 85, 85 and 87 % of 46 figures, none over twice.

**So: on the evenings they were fitted to, the made-up cameras hold the bar in 7 of 11 rows, on other days in 1 of 11.** They
are near our cameras on those evenings, and on another day not yet as near as two of our own days are to each other. The
misses are many small ones, not one cause: each Femto's white balance moves by 5 to 11 % between two recordings of one
evening; on 3 December the exposure took 19 to 60 seconds to settle, the made-up one takes 5; surfaces of single materials
read 2 to 15 mm too far by amounts that differ between the two cameras. That is why a made-up table can now have an evening of
its own (below).

### What the scan's own tools make of the copy of 20 December

The scan's outline finder, its matching between pictures and its wire finder, unchanged, on the real pictures and on the
copy's. The limits were fixed before the run.

| Tool | Real | Copy | |
|---|---|---|---|
| outlines, left / right camera: overlap with the thing's true outline | .92 / .93 | .95 / .94 | pass; the lower quarter misses in both cameras |
| matches between the two Femtos | 106 | 129 | pass |
| arm pictures that match the fixed ones | 42 % | 56 % | pass |
| blue cable found, left / right | 50 / 62 % | 47 / 62 % | pass |
| the blue cable's contrast, left / right | 29 / 26 | 17 / 24 | left MISS |
| dark cables found, left / right | 89 / 61 % | 95 / 78 % | right MISS |
| light cable, right | 39 % | 27 % | no limit was set (newer finder: 78 / 12 %) |
| lines found on the plain table, left / right | 134 / 182 | 71 / 78 | left just passes, right MISS |
| outlines in the arm's pictures: overlap, how sure, how many | .77, .90, 119 | .96, .96, 77 | MISS |

Of the .18 between .77 and .96, at least .07 is the ruler's own: nobody knows exactly where the arm stood on the real day, and
when each thing's outline may slide by itself the real pictures reach .85. The other .10 is unexplained.

### The scan on the copies and on the real days

Sizes are measured along each thing's own axes and held against the reference photographs (uncertainty 1 to 3 mm; docs/adr/0040);
three random starts each. (`truthcheck` measures an upright box: a book that leans by one degree gets 3 to 4 mm taller in it. The
copies' things lean by 0.5 to 2.7 degrees, as the references placed them.)

**20 December** (narrow mode; the arm's depth was not recorded that evening):

| | Real | Copy |
|---|---|---|
| the two Femtos, found apart by | 3.9 to 4.1 deg, 21.8 to 22.0 mm | 4.0 deg, 23.6 mm (true: 0.24 deg and 1.4 mm from that) |
| matching points, before and after | 11.1 to 11.3 px, 0.4 px | 11.8 px, 0.2 px |
| arm camera, before and after its correction | 31.9 to 32.4 mm, 4.2 to 4.5 mm | 32.3 to 32.8 mm, 5.4 to 5.5 mm; at one start of three it is left out |
| the correction itself (yaw, shoulder) | +3.1, +5.3 to +5.4 deg | +3.2, +5.2 deg |
| edges within 3 mm | 54 of 54 | 39 of 54 |
| edge by edge, copy's error against the real day's | | within 2 mm for 11 of 18, within 5 for 14, median 1.7 mm |
| false or doubled things | none | none |

What is wrong on the copy only: the white T (6 to 11 mm too big along its three edges at two starts, right at the start that
leaves the arm camera out), the lowest book's width (-9 mm, real -1.5), the middle book (width -3.4 mm, real -0.3; length -3.2,
real -1.9). The first comes from the copy's arm pictures, the second probably from the book's sides, which the paint has 40 of
255 levels too dark in the left picture (not tested).

**3 December** (wide mode, with the arm's depth):

The Femtos stood behind the robot that day, and it is the only real scan that has the arm's depth. Built with `scan-general` at
117a9b07 (docs/adr/0040), which reads that depth; the older scan does not. **This copy is not like the real day, and nobody
uses it.**

| | Real | Copy | Copy, ties switched off |
|---|---|---|---|
| random starts | 3 | 3 | 1 |
| the two Femtos against each other | refused, places kept | the same | the same |
| the arm's depth | joined | joined | joined |
| arm pictures that share points with a fixed camera's ("tied") | **0 of 165** | **165 of 165** | 0 |
| the arm's yaw and shoulder as found (true on the copy: 0.68, 0.04 deg) | 0.68, 0.04 deg | 0.82, -0.04 deg | 1.34, 0.62 deg |
| its focal length as found (true on the copy: 0) | +0.7 % | +3.0 % | +2.3 % |
| edges right (3 mm; the cardboard box, known less well, 9, 10 and 7 mm) | 27 of 27 | 8 of 21; no cube at two starts | 5 of 9 |
| the same without the arm's depth, one start | 7 of 9 | 2 of 9 | |

Its pictures match too easily: on the real day not one of the arm's pictures finds points of a Femto's picture again, on the
copy each one does, and the scan goes another way. The cause was found afterwards and half of it repaired ("How easily the arm's
pictures match", below); the numbers here are from before the repair. With the ties switched off the teal box comes out as on
the real day, each edge within 1.2 mm of it. The cardboard box does not: it is 20 to 29 mm too big then, and just as much
without the arm's depth; it is ragged and has a corner cut off. Probably its outline follows a border in the copy's paint (not
tested).

A first copy was further off still, for two reasons worth knowing. **How a depth camera leans on a given day has to be measured
through the made-up camera** (its reading of the copy against the real reading), because the sensor model tilts the table a
little by itself; measured against the known table, the lean came out 0.64 degrees too steep in both cameras. And the reference
of that day's cardboard box stands too far from the cameras, by 31 mm in both depth pictures and about 20 in the right colour
picture, and 8 mm below the table. The copy has the box where the depth has it.

### What the copies prove, and what they do not

- **Places: yes, on 20 December.** How far the cameras are told wrong, how many points match, what the scan's corrections
  find and what is left after them come out as on the real day.
- **Sizes: only half.** The copy of 20 December is harder on the scan than the real table: on the real day
  all 54 edges are right, on the copy 39, so all 15 wrong ones are faults of the copy alone. So a fault seen only on made-up
  tables has to be looked at in the pictures before the scan is changed for it, and a count of right things on made-up tables is
  not a forecast for the lab. The copy of 3 December says nothing about sizes yet.
- **How easily pictures match: on 20 December yes, on 3 December no** (next section). A step of the scan that lives on points
  shared by the arm's and the fixed cameras' pictures has to be tried with those points switched off too.
- **The real side is no fresh test either.** The scan was developed on these very tables; 54 of 54 shows that it was finished
  there, not that it works elsewhere.
- **Nothing here shows the made-up rooms to be like real rooms.** Only our lab's table could be compared.

### How easily the arm's pictures match

The scan places the arm's camera partly by points that its pictures share with a fixed camera's picture; from 8 shared points on
a picture is *tied*. How many are tied, as the scan itself counts them:

| | To either | To the left | To the right |
|---|---|---|---|
| 3 December | 0 of 165 | 0 | 0 |
| 15 December | 172 of 179 | 160 | 129 |
| 18 December | 139 of 171 | 0 | 139 |
| 20 December | 140 of 181 | 140 | 107 |
| 26 made-up tables, before the repair | 145 to 177 of 181 | 93 to 175 | 104 to 152 |

So most of our own days match easily too. What the made-up tables lacked is the camera that finds nothing: 3 of our 8. The limits
were written down before anything was repaired (`scan_sets/limits-ties.json`): no camera over 95 % of the pictures, a quarter to
a half of the cameras of a group of tables without a tie, and a copy within 20 points of its day.

**The cause** was faint paint. The made-up table and the plain things were uneven by 2.5 % at every size, and all cameras saw the
same unevenness. The arm's picture of our bare table and a Femto's hang together by 0.12 to 0.25, which is hardly more than
chance (0.11 to 0.14); the made-up ones did by 0.66 to 0.71. In the copies one camera's grain and compression had been painted
onto the table too, and the copy of 3 December had neither the grain nor the blur of that day's arm camera. Now a plain surface is
at most as uneven as ours (0.3 % at 16 to 32 mm, less below), with a few scratches and spots; a copy keeps only marks that two
cameras show; and a scene can have that day's grain and blur.

| Tied to either (left / right) | Before | After | Real day |
|---|---|---|---|
| copy of 20 December, of 181 | 165 (164 / 140) | 163 (162 / 136) | 140 (140 / 107) |
| copy of 3 December, of 165 | 165 (163 / 106) | **43 (43 / 0)** | 0 |
| practice-10 made again for a trial, of 181 | 177 (175 / 149) | 155 (141 / 138) | - |
| practice-23 made again for a trial, of 181 | 159 (159 / 104) | 155 (145 / 72) | - |

**Half repaired, then.** The copy of 20 December keeps its limit, as it did before. The copy of 3 December still ties 43 pictures
where the day ties none. On practice-10, which was meant to have none, the outlines of its things are enough to hold on to. The
copies lost a little as well: a white strip on the real table is gone from both, and a round mark from the one of 3 December.

Three groups of six tables were made after the repair, drawn the same way with other seeds:

| Group | Cameras that tie nothing | Most pictures one camera ties | Limits (3 to 6 of 12; 95 %) |
|---|---|---|---|
| `practice-41` to `practice-46` | 3 of 12 | 165 of 181 (91 %) | kept, the first one just so |
| `practice-47` to `practice-52` | 1 of 12 | 175 of 181 (97 %) | **both missed** |
| `practice-53` to `practice-58` | 0 of 12 | 175 of 181 (97 %) | **both missed** |

Over the three, 4 of 36 cameras tie nothing, against 3 of our own 8: made-up tables still match more easily than our days. What a table
ties can't be ordered in advance yet: of the six that were to tie nothing one does, one ties with one camera and four with both.

**A fourth group, `practice-59` to `practice-64`, was chosen by its ties.** Tables that are hard for the arm camera were wanted for a test:
at least two of the six with a fixed camera that ties nothing (fewer than 4 pictures), and at least 3 such cameras of 12. The six were
drawn like the others; then one of the two plain tables at a time was drawn again with the next seed that keeps the group's evenings
wide enough, and it took the place only if more cameras then tied nothing. Nothing but the ties was looked at. In the first six no
camera tied nothing. Nine more tables were made and counted (three for `practice-61`, six for `practice-64`), and one took a place. The
time set for it then ran out with **1 of 12** cameras, on one table: **the limit was missed.** Over all 15 tables counted it is 1 camera
of 30. The ties were counted without the step that lines up the two fixed cameras first, so that nobody knows yet how that step does
on these tables. On 11 recordings with known counts, four real days among them, leaving it out changed no camera from tying nothing to
tying or back, and moved the other counts by up to 27 of 181 pictures. Because the group was chosen, its share says nothing about how
easily a made-up table ties.

**A fifth group, `practice-65` to `practice-76`, has what the first 46 lacked.** On the real table the scan made one block of two books
that lie nearly flush. And no table had a flat thing whose outline is neither a rectangle nor round. So of these twelve, six have a
stack of three flat things (books, boxes or both), two have a pair (tins, small boxes), and six have two flat letters of different
shape (T, L, U). In a pile every side
of the upper thing stands 1 to 8 mm further out or in than the side below it, turned by at most 3 degrees; two of the three in a stack
have the same colour. The rule for what counts in the score is unchanged, and it has two consequences here: a layer in the middle of a
stack shows only its sides, so the layers are drawn thick enough for these to be at least half of its top and sides, and of the two
letters only the one over 12 mm can count. Everything else is drawn as before. Half of the group (68, 70 to 73 and 76) was kept unseen
for a fair test. That test opened it on 2026-12-29 (ADR 0040, amendment 19, item 8), so no table of this group is unseen any more.

### An evening of its own for a made-up table

The models' files hold one fitted evening, and our days differ from each other by more than that. So `scan_sets/evening.json`
lists 31 numbers of the models (13 of the Femtos' depth, 12 of their colour, 6 of the arm camera's colour), each with the range our
own days span and the days that set its ends. `"evening": "drawn"` draws them with the table's seed, and `"errors": "evening"`
draws how far the cameras are told wrong; both stand in `truth.json`. A scene without them, the copies included, is made as before.

The test was written down before anything was drawn (docs/metrics.md section 10): does each real recording lie inside what the
drawn evenings span, as well as the other real days would hold it, and do the evenings span no more than 1.5 times what our days
do? Share of the figures inside:

| Camera | Recording (UTC) | Fitted evening, 4 draws | 4 drawn evenings | All drawn evenings | Needed | |
|---|---|---|---|---|---|---|
| Femto depth, narrow (10 evenings) | 20 December, 21:19 | 68 % | 78 % | 86 % | 90 % | MISS |
| | 20 December, 21:40 | 70 % | 82 % | 91 % | 90 % | pass |
| | 18 December | 63 % | 76 % | 87 % | 88 % | MISS |
| | 1 December | 54 % | 74 % | 77 % | 76 % | pass |
| Femto depth, wide (10) | 15 December, two recordings | 67, 63 % | 81, 83 % | 88, 90 % | 72, 67 % | pass |
| | 3 December, three | 32 % | 50, 52, 52 % | 60 % | 62, 65, 65 % | MISS |
| Femto colour (8) | 20 December, 21:40 and 21:19 | 70, 64 % | 86, 82 % | 88, 85 % | 78, 66 % | pass |
| | 18 December | 75 % | 90 % | 94 % | 90 % | pass |
| | 15 December | 71 % | 84 % | 93 % | 90 % | pass |
| | 3 December, three | 57, 51, 58 % | 82, 73, 79 % | 88, 84, 85 % | 82, 78, 88 % | pass, pass, MISS |
| | 1 December | 70 % | 81 % | 87 % | 90 % | MISS |
| Arm colour (8) | 18 December | 79 % | 88 % | 94 % | 75 % | pass |
| | 20 December | 44 % | 83 % | 83 % | 75 % | pass |
| | 3 December, two | 13, 7 % | 45, 43 % | 52, 50 % | 75 % | MISS |

12 of 21 recordings pass, against 1 of 21 with the fitted evening. Three things to keep in mind. The ranges were set from the same
days that they are tested on, so this shows that our days fit in, not that the next one will. More evenings hold more by number
alone; with four, as many as the fitted evening had, 7 of 21 pass. And some figures are drawn too widely: 12 of 92 in the narrow
mode, 3 to 5 in the wide one, 2 to 4 of the Femtos' colour, but **17 and 22 of about 35 of the arm camera's colour**, so its
pictures differ more from table to table than our three days show.

### What stays different

- **Where our pictures share nothing, made-up ones still share something:** 43 of 165 on the copy of 3 December (above).
- **The table's strong fine marks.** Its steepest brightness steps (99th percentile of the gradient) are 17.7 on the real day
  and 10.4 on the copy in the left picture, 17.8 and 11.8 in the right one, 4.4 to 22.0 and 1.5 to 12.3 in seven of the arm's
  pictures. So the copy gives about half as many false lines on the plain table.
- **The robot in the depth picture.** The copy loses fewer readings along the robot's rim than the real cameras, and none inside
  it, where the real ones lose some.
- **Cables and background.** The copy's black cables have gaps, the white cable on the arm is missing, and the lower part of the
  backdrop is plain.
- **What no drawn evening reaches:** an exposure that takes 19 to 60 seconds to settle, as on 3 December (at most 7 here); the left
  Femto's contrast in the middle tones (0.56 to 0.61, ours 0.78 to 0.95); the steps of the compression's blocks, too high on every
  day; 3 December's arm pictures, whose grain hangs together along the rows (0.77) and hardly down the columns (0.18), while the
  made-up grain is alike both ways; and that day's wide depth at the right-hand edge of high steps, much cleaner than the model's.
  The white balance is drawn once for a recording and then stands still.

### Not done

- **A copy of 3 December that behaves like that day.** After the repair its scan was run only as far as the count of the ties.
- **Evenings of the arm camera's depth.** It is the same on every table. And the test of the evenings is a script beside the data;
  it belongs into `scan_ruler.py`.
- **Isaac's own colour pictures** (path-traced rooms) under the same camera models. The colour here is drawn by the ray caster:
  each surface's own colour under soft light from above, one lamp with a hard shadow and, where asked for, soft far lights that
  shine on glossy things. No light is thrown from one thing onto another.
- **Scanned household things.** The user allowed about 100 objects of Google Research's collection *Google Scanned Objects*
  (Creative Commons Attribution 4.0). None is downloaded or used yet. When they come, only the fetch script and the list of names
  go into the repository, and every document that shows or scores them names Google Research and the licence.
- **The set `heldout`** (tables that only the final scoring sees) and a blind test in which somebody who is told nothing has to
  tell real crops from made-up ones.

### Alternatives considered

- **The twin's own cameras** (this ADR's first model on Isaac's depth). They are made for training data at 30 frames a second;
  the exact depth lags the robot, the lens is resampled, and one Isaac run at a time is allowed on the shared machine. For a scan
  that is judged in millimetres the truth has to be exact.
- **Recording in the live twin.** The arm would have to drive every sweep in real time, and the twin's world does not hold loose
  cables, open boxes or things that lean on each other.
- **A network that makes rendered pictures look real.** It would have to be trained, which the scan's rules exclude, and nobody
  could say afterwards where an edge truly is.
