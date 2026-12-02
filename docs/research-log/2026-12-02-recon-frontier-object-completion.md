<!-- Copied from ~/work/recon-frontier/B/NOTES-for-ADR.md (direction B of the 2026-12-02 frontier reconstruction research, ADR 0040). Results and media: the user's Downloads/recon-frontier/; nothing in results/, so no figure here is citable yet. -->
# Direction B: object-level amodal 3D completion — notes for ADR 0040

(Throwaway research, not repo code. Scripts: PC `~/work/recon-frontier/B/` (copy on the 5090 in
`~/scratch/agent-recon-B/code/`); venv, weights and outputs on the 5090 in `~/scratch/agent-recon-B/`; deliverables in
`Downloads/recon-frontier/B-objects/`. Nothing written to `results/`; no number here is citable yet.)

## 1. Survey: what exists (checked 2026-12-01)

### Segmentation / tracking (input to everything below)
| Model | What | Licence | Notes for us |
|---|---|---|---|
| SAM 3 (Meta, Nov 2025) | text/exemplar-prompted concept segmentation + video tracking | SAM License (custom) | the natural front end; **HF repo gated, access not granted yet** (`facebook/sam3`) |
| Grounding DINO (IDEA) + SAM 2.1 (Meta) | text -> boxes -> masks ("Grounded-SAM 2") | Apache-2.0 / Apache-2.0 | **used here**; both in `transformers`, no compiled ops; 0.2–0.9 s per image on the 5090 |
| SAM 2.1 video predictor | mask tracking through a take | Apache-2.0 | the per-frame path for moving objects (not needed for static scenes) |

### Image / multi-view -> 3D object generators
| Model | Input | Partial-geometry conditioning | Metric scale | Licence | Memory / speed |
|---|---|---|---|---|---|
| **SAM 3D Objects** (Meta, Nov 2025; encoder weights 2026-06) | image + mask (+ optional pointmap: `InferencePipelinePointMap`) | **yes: a pointmap** (MoGe by default; ours could be the Femto's metric depth) | predicts layout (R, t, s) in the camera frame; with a metric pointmap the layout is metric | SAM License (custom) | README: ≥ 32 GB VRAM; **gated, not granted** |
| **Hunyuan3D-Omni** (Tencent, Sep 2025; Hunyuan3D 2.1 base, 3.3 B) | image + one control: point cloud / voxel / bbox / skeleton | **yes: a point cloud** (trained with complete, depth-projected and scanned clouds) | no: normalised unit cube; we place it with a known similarity (below) | Tencent Hunyuan 3D Omni Community Licence: **not valid in the EU, UK, South Korea**; > 1 M MAU needs a licence | 8.3 GB peak, 26–30 s / object (50 steps, octree 384) |
| **TripoSG** (VAST, 2025) | image | no | no | MIT | 5.5–6.3 GB, 8–16 s / object |
| TRELLIS (MSR) / TRELLIS.2 (Dec 2025, 4 B) | image(s) | no (TRELLIS has a multi-image mode) | no | MIT (deps vary) | TRELLIS.2: ≥ 24 GB; needs spconv/flash-attn/nvdiffrast/cumesh builds (no nvcc on the 5090 box) |
| Pixal3D (Tencent ARC, SIGGRAPH 2026; TRELLIS.2 backbone) | image(s), pixel-aligned back-projection | no | no | custom "pixal3d-license" | TRELLIS.2-class |
| Amodal3R (ICCV 2025; TRELLIS-based) | image + visible/occluded mask | no (occlusion-aware 2D) | no | repo LICENSE (unnamed) | TRELLIS-class |
| Hunyuan3D 2.1 | image | no | no | Tencent community (as Omni) | ~10 GB shape |
| SPAR3D (Stability) | image -> point cloud -> mesh (editable cloud stage) | indirectly (its point stage could be replaced by ours) | no | Stability AI Community | ~10 GB |
| InstantMesh, TripoSR | image | no | no | Apache-2.0 / MIT | older, lower quality |
| Hi3D v1.0 (Oct 2026) | coarse mesh + reference image -> refined geometry | **coarse mesh** (e.g. our primitive or TSDF chunk) | keeps the coarse mesh's frame | Hi3D Open License | not tried |

### Point-cloud and scene completion
- Object point-cloud completion: PoinTr/AdaPoinTr (MIT), SeedFormer, diffusion completers (PVD, DiffComplete),
  zero-shot with 3D generative priors (GenPC 2025, ComPC 2024), ScaleBlind (2026: completion under unknown scale),
  MAGE (2026: view-guided). Category-trained ones do not generalise to arbitrary lab objects; the zero-shot ones are
  essentially "generator + registration", i.e. what this pipeline does.
- Scene-level from RGB-D: SceneComplete (MIT/Brown, RA-L): VLM + Grounded-SAM + inpainting + InstantMesh +
  FoundationPose per object, single RGB-D view, GraspNet-1B IoU 0.39 vs 0.14 without completion — the closest prior
  pipeline to ours. Gen3DSR, Deep Prior Assembly, CAST, MIDI: single-image scene composition (non-metric).
  AnchorComplete (arXiv 2611.03228, Nov 2026): TRELLIS.2 conditioned on partial points, metric-scale windows, scene
  meshes; code not stated.
- CAD / asset retrieval: for the twin the exact meshes exist; for the real lab a retrieval-from-library step
  (Objaverse/YCB/Poly Haven) + 7-DoF fit is the robust alternative for known object sets.

## 2. Shortlist (ranked, after measuring)

1. **Support-aware primitive (cuboid / upright cylinder on the table)** — not a frontier model, but the bar every
   generator must clear. Real: 85% of the back within 10 mm, 5 mm median; twin 87% / 6 mm; < 0.1 s; no licence.
   Fails on anything not box- or can-shaped (kettle 41%, bowl 67%, parcel with flaps 58%) and over-fills (violation
   11-18%).
2. **Hunyuan3D-Omni with our partial cloud as its point control** (`omni-point`) — best generator: twin 90% held-out /
   86% back within 10 mm, 4% free-space violation, 9 mm extent error; best on the kettle (56%). Metric for free: we
   choose its normalised frame (Y = table normal, Z = the footprint side facing the camera, unit cube from the partial
   cloud), so the output maps back to metres by a known similarity, no registration. Weaknesses: on the real box from the
   right camera it widened the unseen side by ~60 mm (violation 28% on real); 8.3 GB, 26–60 s. Licence: Tencent community
   (not EU/UK/KR).
3. **Hunyuan3D-Omni with the primitive's box as bbox control** (`omni-bbox`) — the most reliable on real boxes (scene1:
   96% of the back, extents within 7 mm) because the aspect ratio comes from measurement; worse than `omni-point` on
   non-boxes (kettle 14%).
4. **SAM 3D Objects with our metric pointmap** — best-looking shapes and fastest (5–6 s, 19–21 GB on an H200), and its
   layout is metric when given our pointmap, but the layout is ~8 mm off at the visible surface and hallucinates volume
   (violation 40–49% direct). With our source-camera fit on top: real 63% back / 3% violation, twin 69% / 27%. Without our
   pointmap (its default MoGe) the placement is 14–20 cm off: **metric depth is what makes it usable**. Licence: SAM
   License (custom).
5. **TripoSG** (MIT) image-only + 7-DoF fit — plausible shapes, but the fit is ill-posed without depth conditioning
   (wrong aspect ratio, local minima): real 28%, twin 35% of the back; per-axis scaling fixes the surface but stretches
   unseen axes by 12–35 cm.
Not run: TRELLIS/TRELLIS.2/Pixal3D/Amodal3R (image-only, need source builds the 5090 box cannot do without nvcc; no
partial-geometry input, so they would land with TripoSG); Hi3D (refines a coarse mesh: a natural second stage after
the primitive or TSDF, worth a look); AnchorComplete (scene-level partial-point TRELLIS.2; code not released).

## 3. What was run (and where)
- Data: real `20261201T233329Z-scene1-still` (static median, spike's ICP-refined pose, table plane) and the arm take's
  static median (`20261201T235841Z-arm-take`, its refined pose, URDF arm via the spike's base fit); twin takes 439, 407,
  425 (first frame, third-left/third-right; exact depth and masks as input — an oracle, labelled so).
- 5090 (`~/scratch/agent-recon-B/`): G-SAM2, SAM 3 (transformers 5 side-by-side), TripoSG, Hunyuan3D-Omni; diso stubbed
  (no nvcc), skimage marching cubes. Explorer H200 (`/projects/world-models/timoshuk.a/recon-B/`): SAM 3D Objects in a
  conda-forge-only env (torch 2.5.1+cu121, pytorch3d/gsplat built for sm_90, kaolin 0.17, flash-attn); weights copied
  from the 5090 through the PC (the HF token stays on the 5090).
- Protocol: generate from one camera, score in the other (held-out pts ≤ 10 mm; the subset the source never measured;
  free-space violation in the held-out camera; extents vs a two-camera cuboid). Numbers: Downloads/recon-frontier/
  B-objects/eval/summary.md.

## 4. Findings that matter for the ADR
1. **Completion beats no completion by a lot, and the back is where it shows**: partial clouds explain 8% (real) / 32%
   (twin) of the held-out camera's unseen-by-source points; primitive or Omni 80–87%.
2. **Conditioning on our metric geometry is the deciding feature, not the generator's image quality.** Every generator
   that takes our depth (Omni point/bbox, SAM 3D pointmap) beats image-only TripoSG by 30–50 points; SAM 3D without our
   depth is 14–20 cm off. Image-only generators need a 7-DoF fit whose scale and aspect ratio are ill-posed.
3. **Frame canonicalisation matters**: generators are trained in axis-aligned unit cubes; giving Omni a camera-facing
   frame made the box 114 mm too wide; aligning to the footprint rectangle fixed it. The primitive is a useful prior for
   the frame and the bbox.
4. **On box/can-like objects a primitive is as good as any generator**; generators earn their cost on non-primitive
   objects (kettle, parcel flaps) and even there reach only 40–75% of the back within 10 mm. Expect centimetres, not
   millimetres, on unseen surfaces.
5. **Hallucinated volume is real and must be scored**: free-space violation in the held-out camera ranges 2–49%;
   SAM 3D direct is worst. A free-space test against every camera's depth (carving) should reject or trim completions.
6. **Segmentation**: SAM 3 follows the concept ("cardboard box" excludes the ChArUco sheet on the box, IoU 0.75 vs G-SAM2);
   for geometry an instance prompt (box/point) or SAM 2-style masks are safer; the robot is removed by kinematics, never
   by text.
7. **Cost**: 5–60 s per object on a 5090/H200: offline or on-change only, never per frame. A static object is completed
   once and re-used until free-space carving says it moved.

## 5. Recommendation for ADR 0040
- Add **object-level completion as a separate, tagged layer on top of B2**, not inside the TSDF: per object, a
  support-aware primitive by default; a depth-conditioned generator (Hunyuan3D-Omni point control today; SAM 3D Objects
  with our pointmap as the alternative once its placement is refined) for objects the primitive explains poorly
  (residual of the visible points to the primitive > a threshold).
- Always condition on our metric partial geometry and place in a frame we choose (table normal up, footprint-aligned);
  refine against the source camera's depth with a free-space term; reject completions that violate any camera's free
  space by more than a threshold.
- Never draw completed surface like measured surface (violet/hatched), never feed it to collision checks as fact.
- Metrics for §9: `recon_completion_heldout_le10mm`, `recon_completion_unseen_le10mm`, `recon_completion_freespace_violation`,
  `recon_completion_extent_err_mm`, plus Chamfer/F-score to the twin's exact meshes (not done here: the assets are USD;
  a mesh export from the twin would make that one script).
- Licences go in the manifest: Tencent community licence (territory-limited) for Omni, SAM License for SAM 3/3D,
  MIT for TripoSG, Apache-2.0 for G-SAM2.

## 6. Open items
- Chamfer/F-score against exact twin meshes; twin inputs with ADR 0039's `depth_femto` instead of exact depth; the
  twin's segmentation from our G-SAM2 instead of its masks.
- SAM 3D Objects with its own layout post-optimisation (`with_layout_postprocess=True`) instead of our fit; multi-view
  conditioning (both cameras) for any of the generators — the obvious next win, not tried.
- More real objects seen by both Femtos (only one box was; the arm take's box scored lower for every method).
- The 5090's disk was at 99–100% during the run (other agents); 12 GB of unused Omni EMA weights and the 13 GB SAM 3D
  copy were deleted from my scratch to keep it alive.
