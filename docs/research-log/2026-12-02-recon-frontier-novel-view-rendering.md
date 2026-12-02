<!-- Copied from ~/work/recon-frontier/C/NOTES-for-ADR.md (direction C of the 2026-12-02 frontier reconstruction research, ADR 0040). Results and media: the user's Downloads/recon-frontier/; nothing in results/, so no figure here is citable yet. -->
# Direction C: novel-view rendering for the headset. Notes for ADR 0040

Agent run of 2026-12-01/02. Throwaway research code, not repo code. Scripts: `~/work/recon-frontier/C/` (PC), copied to
`~/scratch/agent-recon-C/code/` on the GPU machine (RTX 5090). Outputs: `~/scratch/agent-recon-C/out/` there.
Deliverables: `C:\Users\andre\Downloads\recon-frontier\C-rendering\` (README, sheets, fly-through, splat files).
Directions A (feed-forward geometry) and B (object completion) are other agents' work and were not run here.

## 1. What was measured, on what

- **Data: scene1-still (20261201T233329Z) only, two Femto Bolts.** The DaBai never saw this static scene: its only
  recording that evening is the calibration session, where a person moves the board box through the view the whole
  time (checked frame by frame). So "three fixed views" is two for this scene. Leave-one-camera-out is
  **one training view, test on the other camera, ~60° and ~0.5 m away**: the hardest sparse-view case there is.
  About half of the held-out camera's workspace was never seen by the training camera (50% for L→R, 55% for R→L).
- **Inputs per camera:**
  - colour: median of 31 frames, undistorted to a 960x540 pinhole;
  - depth: the spike's 476-frame median, flying pixels dropped, re-projected into that pinhole with a z-buffer;
  - poses: in the left depth camera's frame, from the factory depth→colour extrinsics and the spike's ICP-refined
    left↔right pose.
- **Region** (where every number is computed): the ADR's evaluation idea on real data.
  - Kept: pixels whose held-out Femto depth lies 2 cm below to 45 cm above the table, within 0.75 m of the table centre,
    more than 0.45 m from the camera.
  - Removed: the robot (the green arm's convex hull, plus the chassis and screen at the image bottom, dilated 15 px).
  - It covers 15-16% of the image: the table, the box with the board, and the far table edge.
- **Seen / unseen split:**
  - "seen" = held-out pixels whose 3D point the training camera also measured, within 2 cm in its depth;
  - `psnr_seen` / `lpips_seen` score reconstruction;
  - the unseen half scores completion, where any fill beats black. So `psnr` over the whole region rewards *any* fill,
    even a wrong one (see the random-init splat below).
- **Metrics:**
  - PSNR on the raw colours, plus `psnr_cc` after a per-channel affine colour fit, because the two Femtos expose
    differently;
  - SSIM and LPIPS (AlexNet), masked to the region;
  - depth: the method's expected depth against the held-out Femto depth (`recon_cross_depth_error_mm` of ADR §9), with
    median, p90, share within 10 mm, and coverage.
- **Spread:**
  - one scene, two directions, and seeds for the splat (§3). No take-level spread exists yet;
  - a difference of about 1 dB or 0.02 LPIPS between splat variants is inside what I would call noise here.

## 2. Ranked shortlist (research, Dec 2026)

Ranked for our case: 2-4 fixed, calibrated RGB-D cameras, metric depth, wide baseline. The operator looks from where
no camera is, and a real-time headset is the eventual consumer.

1. **Per-scene Gaussian splats initialised and supervised by the Femto depth (gsplat).**
   - Licence: gsplat Apache-2.0. Implemented.
   - Uses everything we have (metric poses, metric depth), so it has no scale ambiguity.
   - Trains in about 1 min for 1-2 views on a 5090 and renders in about 1-5 ms per 960x540 or 1920x1920 view
     (150-350 k splats).
   - The sparse-view literature (FSGS, DNGaussian, CoR-GS, DropGaussian, NexusGS, D²GS, 2025-26) mostly exists to
     recover the geometry that depth priors give: we have measured depth, so its value is mostly in the regularisers.
     Random background and SH degree 0 were tried here; dropout-style regularisers are cheap to add.
2. **Difix (NVIDIA, CVPR 2025): single-step diffusion repair of splat renders, with a reference view.**
   - Implemented, both as a post-render enhancer and Difix3D+-style distillation into the splat.
   - Licence: weights non-commercial. NVIDIA License, plus the Stability AI Community License of the SD-Turbo base.
   - **Fixer** (Nov 2025, Cosmos-Predict 0.6B) is the commercially licensed successor (NVIDIA Open Model License). It is
     ungated, but it ships as a Docker image and we have no Docker on the 5090. It would run under Apptainer on
     Explorer (not done).
   - Difix fixes artefacts. **It does not fill holes**: on a black disocclusion it invents dark texture (seen on the
     TSDF render).
3. **Camera-conditioned generative NVS for the unseen parts.** Implemented: ViewCrafter-sparse (Apache-2.0) and
   Stable Virtual Camera (SEVA, Stability AI Non-Commercial; gated, needed the user's acceptance).
   - **GEN3C** (NVIDIA, Cosmos 7B, 3D-cache-conditioned, NVIDIA Open Model License; access OK) and **Lyra** (GEN3C
     self-distilled into 3DGS) are the strongest open members of this family. They are the next to try, on an H200:
     29 GB of weights and the Cosmos stack. Not run.
   - Voyager (Tencent; RGB-D world model; licence excludes the EU, UK and South Korea; 86 GB) and TrajectoryCrafter
     (CogVideoX licence) are alternatives.
   - All of them hallucinate: see §3.
4. **Feed-forward splats (pixelSplat → MVSplat → DepthSplat → NoPoSplat → AnySplat; 2025-26 follow-ups GeoForward,
   GrapeSplat, ZipSplat).**
   - DepthSplat (MIT; weights MIT, ungated) and AnySplat (MIT) are ready to run.
   - Not run. They are trained on RealEstate10K/DL3DV with small baselines, and for 2 views 60° apart they would at best
     match what depth-initialised splats give us in 1 minute, without our metric depth.
   - They become interesting only for *live* updates (sub-second, no per-scene optimisation). DepthSplat can take
     posed images, so that is where to try it.
5. **Dynamic/4D splats for the moving arm (4DGS, Deformable 3DGS, dynamic 2DGS).** Not worth it for the robot body.
   - We know the arm exactly (URDF and joint states, spike base fit with a 5 mm median).
   - The right design is the ADR's: mask the arm out of the static reconstruction and draw it from the URDF at the
     measured or predicted joint angles. That also lets the latency stack predict it.
   - 4D splats would only matter for *objects* the arm moves, which needs per-object handling (direction B), not a
     4D field.

## 3. Results: leave one camera out (scene1-still, held-out camera, region = workspace minus robot)

Left→right / right→left. `cov` = share of region pixels drawn. Depth = median |error| on seen pixels. Higher PSNR is
better, lower LPIPS is better.

| method | cov % | PSNR seen | PSNR all | PSNR cc | LPIPS | LPIPS seen | depth seen mm |
|---|---|---|---|---|---|---|---|
| B2 TSDF mesh, 5 mm (baseline) | 54 / 54 | 14.3 / 14.4 | 8.2 / 9.4 | 11.3 / 10.5 | 0.302 / 0.301 | 0.321 / 0.417 | **2.7 / 1.7** |
| TSDF + Difix | 66 / 69 | 13.9 / 14.5 | 8.4 / 9.8 | 17.4 / 15.2 | 0.277 / 0.254 | 0.271 / 0.309 | – |
| splat, RGB only, depth-initialised | 66 / 88 | 16.3 / 16.2 | 9.6 / 11.7 | 15.1 / 15.0 | 0.277 / 0.243 | 0.222 / 0.322 | 11.6 / 11.8 |
| **splat, depth-supervised (gs_d)** | 64 / 87 | **17.5 / 17.5** | 9.5 / 12.6 | 13.8 / 15.1 | 0.271 / 0.246 | 0.210 / 0.332 | 5.8 / 12.5 |
| gs_d, SH degree 0 | 64 / 85 | 17.9 / 17.7 | 9.7 / 12.3 | 13.7 / 14.9 | 0.268 / 0.242 | 0.202 / 0.314 | 10.0 / 12.2 |
| gs_d, depth weight 10 | 65 / 84 | 17.5 / 16.3 | 9.5 / 12.1 | 14.6 / 14.9 | 0.272 / 0.252 | 0.211 / 0.348 | 5.2 / 13.3 |
| gs_d, random background | 83 / 90 | 15.4 / 16.0 | 13.2 / 12.2 | 17.8 / 14.7 | 0.248 / 0.250 | 0.243 / 0.328 | 29.5 / 2.6 |
| splat, random init, RGB only (classic 3DGS) | 91 / 87 | 14.9 / 12.9 | 15.6 / 12.2 | 18.5 / 14.1 | 0.277 / 0.314 | 0.350 / 0.618 | 343 / 254 |
| **gs_d + Difix (post-render, ref = training view)** | 78 / 92 | 16.1 / 17.1 | 9.5 / 13.9 | 18.2 / 15.8 | **0.253 / 0.189** | **0.191 / 0.158** | – |
| gs_d + Difix3D+ distillation (pseudo-views, unbalanced) | 71 / 89 | 18.7 / 17.1 | 11.8 / 14.0 | 15.8 / 15.9 | 0.232 / 0.191 | 0.162 / 0.195 | 56.6 / 6.3 |
| ViewCrafter-sparse on TSDF renders | 57 / 99 | 12.6 / 13.5 | 8.2 / 11.1 | 14.3 / 14.4 | 0.302 / 0.249 | 0.296 / 0.335 | – |
| Stable Virtual Camera (poses, no depth) | 100 / 100 | 12.0 / 11.9 | 12.5 / 10.9 | 18.1 / 14.4 | 0.279 / 0.326 | 0.382 / 0.631 | – |

| gs_d + Difix3D+ distillation, real/pseudo balanced 50:50 | 70 / 89 | 18.6 / 17.7 | 12.4 / 14.0 | 15.9 / 15.8 | 0.221 / 0.190 | 0.165 / 0.180 | 38.8 / 15.4 |

**Seed spread** (gs_d, seeds 0/1/2):
- PSNR seen: 17.4-17.5 (L→R) and 17.5-17.8 (R→L);
- LPIPS: 0.268-0.271 and 0.244-0.247;
- depth seen: 5.4-5.8 and 12.5-13.0 mm.

So differences below about 0.3 dB, 0.005 LPIPS or 1 mm between splat runs are noise. The variant differences above
(about 1-3 dB) are larger than that. They are still one scene: a take-level spread does not exist yet.

What the table says:

- **Where a camera saw, the depth-supervised splat beats the TSDF mesh on appearance by about 3 dB PSNR and 0.1 LPIPS
  (L→R).** That gain is view-dependent colour, sub-voxel detail and no 5 mm voxel blur.
- **The TSDF stays far better on geometry: 1.7-2.7 mm against 6-12 mm.**
  - The splat's expected depth smears at edges and floaters.
  - So the geometry the latency stack consumes should stay the TSDF (ADR decision 1 holds). The splat is an
    appearance layer on top of it.
  - Depth supervision halves the splat's depth error for L→R (11.6 → 5.8 mm) without costing appearance. It did
    nothing for R→L.
- **Never initialise from random points.**
  - Classic 3DGS from a random cloud gets the best "PSNR all": it smears grey over the unseen half, which beats black.
  - Its geometry is 25-35 cm off and its seen-region LPIPS is the worst of all.
  - So the whole-region metric must never be read alone; ADR §9 should report seen and unseen separately.
- **Difix makes renders look better (LPIPS 0.27 → 0.25 and 0.25 → 0.19) at a slight PSNR cost.**
  - Distilling its repairs back into the splat keeps most of the gain in a plain splat that renders in real time:
    LPIPS seen 0.16-0.20, PSNR seen +1.2 dB for L→R.
  - **The distillation costs geometry.** The first run trained mostly on pseudo-views (40 of 41 sampled frames) and its
    L→R depth drifted to 57 mm.
  - With real and pseudo views balanced 50:50, the appearance gain stays (LPIPS 0.221 / 0.190, PSNR seen 18.6 / 17.7),
    but depth is still worse than without distillation: 38.8 / 15.4 mm against 5.8 / 12.5 mm. Diffusion-repaired
    pseudo-views pull splats off the measured surface.
  - So a distilled splat is a display asset only. Its depth must never feed the latency stack or collision logic.
- **The generative models fill the unseen half, and they hallucinate.**
  - SEVA (poses only, no depth) gets the scale wrong from a single image. Its L→R view is not the right camera's view
    at all: the robot is gone and the box has moved. This is the scale ambiguity of a depth-free model.
  - ViewCrafter conditioned on our metric TSDF renders keeps the measured parts in place.
  - But ViewCrafter repaints the robot arm in poses it never had, mid-trajectory, and invents windows on the left
    camera's side where there are lab benches. For R→L it copied the window from the right camera's view.
  - For L→R it largely returned the black holes at the held-out pose. The sparse checkpoint treats the last frames
    like given views.
  - Neither beats the splat on the seen region. On the unseen half they beat black, as any fill does.
  - Whether the fill is *right* (e.g. the far table edge) is mixed: plausible textures, wrong objects.

## 4. Far from the cameras (the VR path)

- The path is an orbit at 0.8 m around the table centre, 0.45-0.65 m above the table (seated to standing head), looking
  at the box. The left camera is at azimuth 0° and the right at 44°.
- Rendered from both cameras: TSDF, splat, and each with Difix, as a 240-frame fly-through. SEVA ran on 20 path poses
  from both cameras. ViewCrafter ran on two 25-frame clips, from each camera to the far side.
- **Observed** (media/flythrough.mp4, generative_far.jpg):
  - Within about 30° of a camera, the splat looks like the camera image and the TSDF looks like a voxel mesh.
  - Beyond about 60° both fall apart: the back of the box, the far side of the arm and everything behind objects is
    missing (TSDF) or smeared streaks (splat). Difix cleans streaks but cannot invent the unseen side.
  - The generative models produce a complete-looking scene there, but not this scene's geometry.
    - SEVA (20 path views from both cameras) keeps the lab's style. It moves the robot to different places and poses
      around the table, and at 216-288° it invents a second board-topped box.
    - ViewCrafter keeps the TSDF's measured parts. It adds objects that do not exist (a black monitor or tablet,
      gadgets on the table) and redraws the arm in new poses.
    - At the far end of its clip (frame 24) it again returns the bare TSDF holes.
- So for an operator who walks around, **two cameras do not support free viewpoints**. Either the viewpoint is limited
  to about ±30-45° around the camera arc, or more cameras are needed (the third-person views of ADR 0032 amendment 3
  have four in the twin), or the unseen is drawn as unseen.

## 5. Speed, size, bandwidth (RTX 5090, shared with other agents)

- **Splat training:** 50-150 s per scene for 6000 iterations; < 0.5 GB of GPU memory for 1-2 views at 960x540.
- **Splat rendering (gsplat, forward only):** 0.7-1.2 ms per 960x540 or 1920x1920 view when the GPU is free, about
  5 ms when shared. 150-350 k splats.
- **Splat size:** 352 k splats (both cameras, SH degree 1) = 36.6 MB PLY.
  - Quantised (fp16 positions, 8-bit attributes) and zlib-compressed: 7.7 MB, 22 B per splat.
  - The TSDF mesh: 198 k vertices, 368 k triangles, 14.9 MB PLY, 7.0 MB zlib.
  - Both are one-off downloads for a static scene, not a stream. Changes would need per-block updates, as the ADR plans
    for the mesh.
- **Difix:** 0.65-1.3 s per 1024x576 image on the shared 5090 (diffusers 0.25, fp32, single step), 12.4 GB peak.
  - That is offline only, not per frame.
  - Fixer claims 26-88 ms per image on data-centre GPUs: still a PC-side enhancer at best, never on the headset.
- **ViewCrafter:** 90-117 s per 25-frame clip at 1024x576, 18.7 GB peak.
- **SEVA:** 107-114 s for 12 targets, 576x1024 (OOM on the shared 5090 when other agents held 18 GB).
- Generative NVS is therefore an offline tool: building pseudo-views to distil into a splat, or filling a static
  backdrop. It is not a live renderer.

## 6. The headset rendering question

- **State of the art (Dec 2026):**
  - Neither Unity nor Android XR renders splats natively.
  - aras-p's UnityGaussianSplatting (MIT) remains the base of most Unity work. Its author plans no development; it
    needs compute shaders and GPU sorting, and mobile "may or may not work".
  - **SplatXR** (Princeton, UIST 2026, MIT, Unity UPM package) is the first maintained toolkit aimed at standalone XR.
    Its authors report holding 72 fps with 50-100 k splats on a standalone Quest 3, and 59 fps at 200 k. Unity 2022.3+
    (tested on 6.2).
  - Community Quest 3 forks of aras-p exist (Vulkan/OpenXR multiview, built-in pipeline), but they are untested
    packages.
  - Meta's Spatial SDK draws one splat object of ≤ 150 k splats (Quest only).
  - Google documents URP + Vulkan as the Android XR path. Galaxy XR (Snapdragon XR2+ Gen 2) is in Quest 3's class or a
    little above, so expect SplatXR-like budgets: **about 100-200 k splats at 72-90 Hz**, if its URP/Vulkan path works
    on Android XR at all. That is unverified; nobody has published a Galaxy XR splat benchmark I could find.
- **Our scene needs 150-350 k splats at the quality measured above.** That is at or over that budget before the twin's
  world, the arm and the video panel take their share.
- **Recommendation:** keep the ADR's decision 1. The headset gets the **vertex-coloured TSDF mesh** (URP renders it
  natively and the depth is millimetre-true), with the **camera video** for appearance. Splats stay a P3 experiment,
  gated on two things:
  - a measured Galaxy XR frame time with SplatXR on a pruned 100-200 k-splat scene;
  - a perceptual win over the mesh at the viewpoints operators actually use.

  An intermediate, cheaper option is to bake the splat's appearance into the mesh: project the splat renders onto the
  mesh as a texture or per-vertex colour. That gives most of the seen-region appearance gain (the +3 dB comes from
  colour, not geometry) at mesh cost. This is worth trying before shipping any splat renderer.

## 7. Recommendation for ADR 0040

1. **L6 (per-scene 3DGS from B2's surface) is worth keeping as the appearance upper bound.** Make it concrete: gsplat,
   initialised from the fused depth points, depth-supervised, SH degree 0-1. Report seen and unseen separately, because
   whole-region PSNR rewards any fill (random-init 3DGS "wins" it with 30 cm geometry errors).
2. **Add a "repair" family (Difix/Fixer) to decision 8** as an offline enhancer and distillation step, never a live
   renderer. Prefer Fixer for licence reasons (Difix weights are non-commercial).
3. **Generative NVS (GEN3C/Lyra/ViewCrafter/SEVA) must be labelled as hallucination wherever it is shown.** It moved
   the robot arm and invented windows here. ADR 0040 already says that unobserved geometry is tagged and never drawn
   like measured geometry: extend that to appearance. A filled-in image is not evidence. If used at all, use it offline
   to make a backdrop for the unseen far field, drawn visibly differently.
4. **The real limit is coverage, not the renderer:** two cameras 60° apart leave about half the workspace unseen from
   the other camera's viewpoint. More cameras, or bounded viewpoints, buy more than any model here.
5. **Headset:** the mesh plus video stays the P3 plan. Splats only after a Galaxy XR measurement (§6). Bake splat
   appearance into the mesh as the low-risk middle step.
6. **Moving arm:** never reconstruct it. Mask it and draw the URDF at the joint states (decision 2). No 4D splats.
7. **Licences to record in manifests:**
   - gsplat Apache-2.0;
   - Difix code and weights non-commercial (NVIDIA License, plus the Stability AI Community License for the base);
   - Fixer: NVIDIA Open Model License (commercial OK);
   - ViewCrafter code Apache-2.0, sparse weights Apache-2.0 (model card), built on DynamiCrafter;
   - SEVA: Stability AI Non-Commercial, and it loads the SD 2.1 VAE, whose stabilityai repository is gone from Hugging
     Face (I used the sd2-community mirror: same sha256 as four other mirrors);
   - GEN3C/Lyra: NVIDIA Open Model License;
   - DepthSplat and AnySplat: MIT.

## 8. Caveats

- One static scene, two cameras, real data with no ground truth beyond the held-out camera itself.
- **Exposure differs between the cameras.** That is why `psnr_cc` is reported; absolute PSNRs are low for every method.
- **The region mask is approximate:** the robot hull is dilated generously and the chassis is cut by a band.
- Methods differ in what they are given:
  - SEVA gets no depth;
  - ViewCrafter gets our TSDF renders, not its own DUSt3R cloud. Its DUSt3R front end was bypassed, as was xformers
    (replaced by torch SDPA).
- Splat render times are forward-only gsplat on a desktop GPU, not a headset.
- The cameras were not hardware-synced, but the scene is static, so this does not matter here.
