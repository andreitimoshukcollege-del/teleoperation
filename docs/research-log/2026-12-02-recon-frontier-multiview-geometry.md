<!-- Copied from ~/work/recon-frontier/A/NOTES-for-ADR.md (direction A of the 2026-12-02 frontier reconstruction research, ADR 0040). Results and media: the user's Downloads/recon-frontier/; nothing in results/, so no figure here is citable yet. -->
# Direction A: feed-forward multi-view geometry models — notes for ADR 0040

Throwaway trial on the 2026-12-01 real recordings (scene1-still, arm take with take005's DaBai frames). Nothing is in
`results/`, so none of it is citable. Full numbers: `Downloads/recon-frontier/A-multiview/README.txt` and `summary.txt`;
every score in `eval/*.json`. Scripts are here (`~/work/recon-frontier/A/`), with a copy on the GPU machine in
`~/scratch/agent-recon-A/src/`. Venv, weights and raw outputs are in `~/scratch/agent-recon-A/`.

## What was run

Models, with their licences on 2026-12-01 (NC = non-commercial only):

| Model | Code licence | Weights licence |
|---|---|---|
| Pi3X | BSD-3 | CC BY-NC 4.0 |
| Depth Anything 3, NESTED-GIANT-LARGE-1.1 and GIANT-1.1 | Apache-2.0 | CC BY-NC 4.0 |
| MapAnything, both weight sets | Apache-2.0 | `map-anything` CC BY-NC; `map-anything-apache` Apache-2.0 |
| VGGT-1B | VGGT licence | NC (VGGT-1B-Commercial needs a form) |

Not run:
- **VGGT-Omega:** gated, and the token was refused.
- **WorldMirror 2.0:** its priors API fits our case, but its licence is unverified and it needs FlashAttention and gsplat
  builds.
- **MASt3R, DUSt3R and Pow3R:** CC BY-NC-SA, and pairwise.
- **The streaming models** (CUT3R, G-CUT3R, Spann3R, StreamVGGT): built for long sequences.
- **AMB3R, VPGGT, MEOW and Foundation4D:** too new or unreleased.

Everything fits the RTX 5090 (5–14 GB for 2–24 views at 640×360).

**Protocol.** Each view is a 640×360 colour pinhole. Truth is the Femto depth: scene1's 476-frame median, or the arm
take's frame. Poses come from the spike's ICP-refined calibration. The prior configurations were: images only, plus
intrinsics, plus depth, plus poses, and camera X's depth withheld. The model's world is tied to ours at its reference
view. "Scaled" means one scale fitted to Femto depth on the views that carried a depth prior, never on the camera being
scored. The scores are:
- leave-one-camera-out depth, split into the part the other camera also saw and the part only X saw (completion);
- the hybrid of raw depth plus model completion;
- relative pose against the calibration;
- table and box planes;
- 1 cm voxel recall, new voxels, and new voxels that sit in space a Femto saw through;
- a photometric check of the DaBai pose;
- runtime.

## Findings (numbers)

1. **Metric scale from images is unusable.** The "metric" models are off by +35% (MapAnything-Apache), +58% (Pi3X),
   +65% (DA3-nested) and +104% (MapAnything-NC). Scale must come from the Femto depth (one median ratio) or from the
   calibrated baseline.
   - Pi3X's metric output stays 14–31% off even when it is given metric depth or poses. It normalises the priors
     internally, and its metric head never sees the factor.
2. **Relative pose from two 62°/50 cm views, images only.**
   - Pi3X, DA3, VGGT and MapAnything-NC: 0.6–1.6° rotation and 0.6–1.6° translation direction.
   - MapAnything-Apache: 10°.
   - With both depths and no poses: 0.8°/0.8° (MapAnything-NC: |t| ratio 1.06).
   - This is 3–6× the board calibration's budget (0.25° / 3 mm), and stable over the arm take's 8 steps (≤ 0.3°
     spread). A coarse cross-check or ICP seed, not a calibration.
3. **A model does not keep the depth it is given.** On the camera's own pixels, within 10 mm:

   | Method | left / right |
   |---|---|
   | raw floor (3×3 splat) | 93–96% |
   | MapAnything | 19–48% |
   | Pi3X | 46 / 88% |

   Measured depth must not be replaced by model output.
4. **Depth for a camera whose depth is withheld (the colour-only case) is where the models earn something.**
   - **Right camera, given the left depth and both poses.**
     - Pi3X (scaled): 65.5% within 10 mm, σ 9.3 mm, 98.9% of the right's measured pixels covered.
     - DA3-nested, given poses only and no depth at all: 68.9%, σ 8.4 mm.
     - Raw left rendered into the right: 56.7% over 52.7% of pixels.
     - On pixels no other camera saw: 67% within 10 mm, median −2 to −6 mm, p90 20–31 mm.
     - Hybrid (raw where it reaches, model elsewhere): 61–62% over 97–99.5% of pixels.
   - **Left camera, the same setup:** Pi3X 39.9%, DA3 43.5%, raw 63.6% over 56%; the hybrids reach 46–55% over 95–97%.
     The left view holds more of the metal arm, the glossy bench and far background, so the gain depends on the view.
   - **MapAnything-NC:** 37–40%. **MapAnything-Apache:** 19–28%.
5. **Plausibility of completion.** New voxels make up 10–25% of a model's output. The share of them that sits in space a
   Femto saw through:

   | Inputs | in free space |
   |---|---|
   | with depth priors | 2–4% |
   | images or poses only | 10–25% |
   | MapAnything-Apache | 35% |

   A free-space filter against the Femto depth is mandatory before showing completion.
6. **Planes.** Model tables are flatter than raw (4–6 mm rms against 6.3 mm) but sit 10–30 mm off the measured plane
   after the scale fit. DA3 with poses is the exception, at +3 mm.
7. **The DaBai.**
   - Every model puts it 6.5–6.8° from the board pose, and the models agree with one another to 0.2–0.8°.
   - The photometric check (Femto cloud drawn into the DaBai) favours the board pose: gradient NCC 0.236 against
     0.15–0.21.
   - So the models share a bias on that wide-angle, provisionally calibrated camera. Agreement between models is not
     evidence; use them to register the DaBai only with a photometric or board check.
8. **The moving arm.**
   - Feeding all 8 steps at once does not help the arm. These models assume a static scene. With the right camera's
     depth withheld, Pi3X gets the arm pixels within 10 mm 48% of the time jointly, 65% per step (3 views), against
     57% for raw left→right.
   - Per-step inference (3 views) runs at 2–12 Hz on the 5090 (VGGT 77 ms, Pi3X about 130–160 ms). Timings are upper
     bounds: the GPU was shared.

## Recommendation for ADR 0040

- **P1 (twin benchmark).**
  - **Do not adopt a feed-forward model as the reconstruction.** On measured surfaces it is worse than B2's raw-depth
    fusion in every test.
  - **Add an ablation `B2+FF`.** B2 unchanged, plus feed-forward completion only where no Femto measured.
    - Scale comes from the Femto depth (median ratio on measured pixels) and poses from the calibration.
    - A free-space carve against every Femto's depth is applied first.
    - Completion is tagged unobserved and scored separately, the same rule the depth-refinement section set for
      `B2+fill`.
  - **Candidates for that ablation:** Pi3X (it takes K, poses and depth) and DA3-nested (poses only; best metric
    behaviour when posed). Both are NC.
  - **Scoring on the twin.** On the twin, completion can be scored against true depth. Here it could only be checked
    where the held-out camera happened to measure.
- **Image-only cameras (the DaBai, and the Femto colour margins).** Pi3X or DA3 depth anchored as above is the
  candidate source, competing with PromptDA/MoGe-2 from the depth-refinement section. It is multi-view, so it is
  consistent with the Femto geometry. It needs the DaBai's intrinsics fixed first: the shared 6.5° pose bias points at
  them.
- **Per-session extrinsic check (P0's ICP check).** A feed-forward relative pose (≤ 1.6°, about 20 mm at our baseline)
  can be a third, independent cross-check that flags gross moves. ICP against the static background stays the
  refinement.
- **Licences (open question 8).** The models that worked are all NC: Pi3X, DA3 nested/giant, MapAnything-NC and
  VGGT-1B. The Apache options either failed here (MapAnything-Apache) or are monocular or untested multi-view
  (DA3-BASE/SMALL, DA3METRIC-LARGE). If commercial use matters, test DA3-BASE (Apache, pose-conditioned) next.
- **Watch list for P2.**
  - VGGT-Omega: needs gated access.
  - WorldMirror 2.0: priors; check its licence.
  - G-CUT3R and VPGGT: depth and pose priors into the streaming/VGGT families.
  - Fine-tuning Pi3X's depth branch on twin data with exact depth, so that it keeps the given depth (finding 3) and
    learns the scale. That is a P2 learned method in decision 8's sense.
- **Re-run on hardware-synced recordings, with the DaBai recalibrated.** The arm-take numbers here mix 0–90 ms of
  unsynced motion.

## Caveats

- No ground truth: the held-out Femto's own depth, with its multipath, is the reference.
- One scene and one take.
- Timings were taken on a GPU another job held at about 99%.
- The DaBai's intrinsics and pose are provisional.
