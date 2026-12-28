# robot/recon: the scene scan

Builds the static scan of the scene around the robot that the Galaxy XR app loads at run time
(docs/adr/0040 amendment 3). One scan per session: recordings and a calibration go in, one scan file
(`.tscan`, version 1, docs/recon-scan-format.md) comes out. Runs on the GPU machine. Nothing here talks
to the robot or the headset. The scan reaches the headset through `just push-galaxy-scene`.

## Commands

```bash
python -m teleop_recon build --recording DIR [--recording DIR ...] --calib FILE --out scan.tscan \
    [--environment NAME] [--debug-dir DIR] [--cameras wrist] [--pair-dir DIR] \
    [--allow-failed-calib --calib-note TEXT]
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
  - `--pair-dir DIR` keeps what the first build with a calibration found between the two Femtos, and later builds with
    the same calibration (re-scans) use it (CALIBRATION.md, "The build corrects what it can see"). `recon-run.sh` sets it.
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

`just recon-scan arm_depth=true` also records the arm camera's depth map while the arm sweeps (`front/` in the sweep's
folder; off by default). The two side pictures on the headset stand still meanwhile and there is more data to copy. It has
not been run at the robot yet; more in docs/recon-scan-delivery.md, "PC side".

## What the build does

In order (each stage's time is in the manifest under its name; docs/adr/0040 amendments 3, 9 to 13 and 15):

1. load
2. plates (each Femto's robot-free median picture)
3. pair (the two Femtos' poses corrected against each other, or left alone with the reason; `pair.py`,
   and, where that has too little evidence, for example with only flat things on the table, the same matches with tilt and
   height held by both cameras' depth of the table; then `level.py`: the print on level tops that both cameras see, laid
   flat at its measured height, gives the turn and the slide), then register (what is left between their depths)
4. fuse (TSDF, with the robot masked out by kinematics)
   - arm depth, where a recording has the arm camera's depth map: lined up with the Femtos' surface (`armplace.py`), each
     frame judged, and what the Femtos confirm joined with their surface (`armdepth.py`); `--no-arm-depth` builds as if
     there were none. The log and `arm_depth` in the scores say what was used, what was refused and why
5. keyframes (the arm camera's slow frames)
6. mesh and support planes
7. arm camera (its frames checked against the Femtos and corrected together; wrong ones left out; `armfix.py`)
8. objects (clusters above the support, then SAM 2.1 masks; a leg of a camera's own tripod is dropped). SAM loads and
   encodes the pictures on a thread of its own while stages 4 to 7 run (`sam.Ahead`). In the same step:
   - `stack.py`: a stack turned level against level is split;
   - `piles.py`: parallel books are split by their pages in the pictures, or stay one block where these are not clear;
   - `sharp.py`: sharper masks for small objects;
   - `twoviews.py`: an outline that the other camera contradicts is asked for again;
   - `standing.py`: what stands on another object and has no depth is looked for in the two pictures
9. fit (rounded box, superquadric or tapered cylinder, each kept only if it passes the held-out test and the sharp
   outlines don't prefer the visual hull, `hull.py`). The books of a pile take their sizes from the lines of their boards
   and pages in the pictures (`boards.py`). A box then takes its last size from the Femtos' pictures, not from
   depth: from its outlines where they hold it (`true_size` in `heldout.py`), and from its straight edges where enough
   of them are read (`creases.py`). An object that kept its hull is built from rounded boxes and balls where that passes
   its checks (`solids.py`); with the two Femtos alone (a re-scan) the check is that nine searches agree. An object
   whose outline has a dent, which no single shape has, goes there first and gets the box fit only where that is refused
10. wires (in a process of its own beside the fit, `wirestep.py`; `--no-wires` leaves them out). Every wire that a camera
    shows gets a round tube, in a re-scan too. No depth camera sees most of them, so the path comes from the colour pictures
    and the distance from the best source there is:
    - `wirelines.py`: lines in each picture, one for each strand;
    - `sam.py`: the segmentation model's answer to what lies under each line; it helps to tell a wire from a shadow or seam;
    - `wiredepth.py`: the distances, from the other fixed picture, the Femtos' depth and the arm camera's pictures;
      `wirelie.py`: wires on the table that only the arm's pictures show;
    - `wires.py`: whole cables, which of them stay, and their course, width and colour. What no second witness places goes
      straight on or lies on what is behind it, and is marked assumed;
    - `armplace.py`: where the arm camera stood. Its pictures count only where its depth or step 7 confirmed that. At the end
      each is moved a little onto the finished wires where that fits better, so that the paint meets them
11. texture (one atlas; an arm-camera frame paints an object only where its mask and its drawn outline agree, and the
    table only away from objects; sides nobody saw get a plain colour; steps of brightness between two cameras' paint
    are levelled; what shows a cable with a tube does not paint what is behind it; `texture.py`). What stands on a book
    and is no part does not paint the cover: the place is filled and marked assumed.
    The surroundings are made in this step as well. What stands on the table just outside the workspace box, and what an
    upright round or a box explains, becomes an object part of its own (`outside.py`)
12. export

Times on the build machine, alone, 2026-12-26: a warm re-scan 20 s (the scene of 12-15) and 22.5 s (12-20); a full scan the
robot's way 37.0 s and 43.5 s (it was 40.1 and 41.2 s). More in docs/recon-scan-delivery.md, "PC side".

The build uses no scene priors: no table rectangle, no object sizes, places or colours. Each part is
tagged measured, completed or mixed. The manifest carries:

- the scan id, environment, robot and build time;
- the recordings and cameras;
- the calibration, with its checks and the build's notes on it (`build_notes`);
- the corrections of the cameras' poses (`registration`);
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
