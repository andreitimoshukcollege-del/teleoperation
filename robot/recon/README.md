# robot/recon: the scene scan

Builds the static scan of the scene around the robot that the Galaxy XR app loads at run time
(docs/adr/0040 amendment 3). One scan per session: recordings and a calibration go in, one scan file
(`.tscan`, version 1, docs/recon-scan-format.md) comes out. Runs on the GPU machine. Nothing here talks
to the robot or the headset. The scan reaches the headset through `just push-galaxy-scene`.

## Commands

```bash
python -m teleop_recon build --recording DIR [--recording DIR ...] --calib FILE --out scan.tscan \
    [--environment NAME] [--debug-dir DIR] [--cameras wrist] [--allow-failed-calib --calib-note TEXT]
python -m teleop_recon evaluate --scan scan.tscan --recording DIR --calib FILE --out DIR [--outlines FILE]
python -m teleop_recon twin-calib --take TAKE --out calib.json
```

- `build`: a recording is a `femto_record` folder: one folder per camera, plus `joints.txt` when the
  arm is still. The joints come from the take's `robothost.jlog`, passed with `--joints` or found under
  `--takes-root`. The calibration is a teleop-recon-calib file, described in CALIBRATION.md.
  - `--cameras wrist` builds from the wrist camera alone (item 5, the wrist-only fallback). The output
    is the same file.
  - A calibration whose checks failed is refused unless you pass `--allow-failed-calib`. The manifest
    then records the failed checks and your `--calib-note`s.
- `evaluate`: scores a scan against the recordings and writes `metrics.json` and images:
  - side-by-side and object views;
  - per-object mask IoU per fixed view, with SAM 2.1 masks of the real frames. SAM is prompted with the scan's own
    outline, so this reference moves with the scan and an object the scan lacks costs nothing;
  - with `--outlines outlines/<date>.json`, the same against fixed outlines of the real objects instead (no SAM), under
    `outlines` in `metrics.json`, and the gate follows them. Each real object is matched to one part (the summed median
    IoU as large as it can be); one without a part scores 0; parts left over are listed. A view counts when at least half
    of the real outline, and 40 px of it, are free of the robot. `outline_px` and `outline_p95_px` are the distance
    between the two outlines (mean of both directions; the larger 95th percentile), for information, not a gate.
    `objects/sheet_<name>.jpg` shows each object real and scanned side by side;
  - the arm outline in px;
  - an orbit.

  It exits 1 when a gate figure is missed.
- `twin-calib`: writes a calibration file from an Isaac twin take's own camera records. These are the
  `CM` and static `VW` lines (ADR 0038 V), the twin's ground truth. Pass the take itself to `build`
  as a `--recording`: its frames come from the `isaac/*.frames` sidecars, and its joints from the `VQ`
  records.

## What the build does

The build's stages are listed in `teleop_recon/build.py`'s docstring:

1. load
2. fuse (TSDF, with the robot masked out by kinematics)
3. plates
4. keyframes
5. mesh and support planes
6. objects (clusters above the support, then SAM 2.1 masks)
7. fit (rounded box, superquadric or tapered cylinder, each kept only if it passes the held-out test)
8. texture (one atlas)
9. export

The build uses no scene priors: no table rectangle, no object sizes, places or colours. Each part is
tagged measured, completed or mixed. The manifest carries:

- the scan id, environment, robot and build time;
- the recordings and cameras;
- the calibration, with its checks;
- the parts and their scores;
- `recon_scan_build_s` by stage.

## Environment

- **GPU machine:** run `just recon-setup` to create `~/envs/teleop-recon`. It holds CUDA 12.8 torch,
  open3d, transformers for SAM 2.1 and nvdiffrast, about 8.5 GB in all. SAM 2.1's weights
  (`facebook/sam2.1-hiera-large`) come from `$HF_HOME`.
- **Tests:** run `just recon-test`. These are the CPU tests on synthetic scenes plus the scan file's
  golden. `just recon-setup local` makes their venv (requirements-test.txt). CI runs the same tests
  as the suite "recon".

Pretrained models only: the build never trains or fine-tunes one.
