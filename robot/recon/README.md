# robot/recon: the scene scan

Builds the static scan of the scene around the robot that the Galaxy XR app loads at run time
(docs/adr/0040 amendment 3). One scan per session: recordings and a calibration go in, one scan file
(`.tscan`, version 1, docs/recon-scan-format.md) comes out. Runs on the GPU machine. Nothing here talks
to the robot or the headset. The scan reaches the headset through `just push-galaxy-scene`.

## Commands

```bash
python -m teleop_recon build --recording DIR [--recording DIR ...] --calib FILE --out scan.tscan \
    [--environment NAME] [--debug-dir DIR] [--cameras wrist] [--pair-dir DIR] [--keep-state FILE] \
    [--allow-failed-calib --calib-note TEXT]
python -m teleop_recon evaluate --scan scan.tscan --recording DIR --calib FILE --out DIR [--outlines FILE]
python -m teleop_recon twin-calib --take TAKE --out calib.json
python -m teleop_recon live --scan scan.tscan --calib FILE --before DIR --recording DIR --out live.jsonl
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
    A full scan also leaves its cables there, with the fixed cameras' pictures, and a re-scan takes over those that its own
    pictures show unchanged, with what the robot hides of them (`wirekeep.py`; ADR 0040, amendment 16, item 7).
  - `--keep-state FILE` also keeps what the build knew when its fits were done (cut-outs, masks, pictures, depth), which a
    second pass over the finished scan needs (`second/state.py`). The scan is the same with and without it, and a failure
    is a warning in the log. A re-scan that takes things over from the scan before it keeps nothing and says so: it has no
    masks of them.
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
- `live`: says what stands where on a table that was scanned. See "The live scan" below.

`just recon-scan arm_depth=true` also records the arm camera's depth map while the arm sweeps (`front/` in the sweep's
folder; off by default). The two side pictures on the headset stand still meanwhile and there is more data to copy. It has
not been run at the robot yet; more in docs/recon-scan-delivery.md, "PC side".

`just recon-second` runs the optional second pass over the last scan on the GPU machine and delivers the new scan if something
became better. `keep_state=true` for `just recon-scan` and `just recon-rescan` keeps what it needs (docs/recon-scan-delivery.md,
"The second pass").

## What the build does

In order (each stage's time is in the manifest under its name; docs/adr/0040 amendments 3, 9 to 13, 15, 17 to 19 and 22):

1. load
2. plates (each Femto's robot-free median picture)
3. pair (the two Femtos' poses corrected against each other, or left alone with the reason; `pair.py`,
   and, where that has too little evidence, for example with only flat things on the table, the same matches with tilt and
   height held by both cameras' depth of the table; then `level.py`: the print on level tops that both cameras see, laid
   flat at its measured height, gives the turn and the slide), then register (what is left between their depths). A bare
   table and a print that repeats (a checked cloth) give no answer: the poses stay as calibrated.
   - Where pair is refused, a full scan asks the arm camera's pictures (amendment 18). The log then says `corrected after all,
     half each (the arm camera's pictures ask for ...)`, and re-scans use the same correction until the next full scan
   - It also asks them where pair did answer, but "arm depth" then finds that the two Femtos put the same things more than 15 mm
     apart as seen from the arm. If the answer is taken, register, fuse and arm depth run a second time with the new places. If
     pair had moved the Femtos already, the log says `corrected again`
   - If it says `the arm camera's pictures change nothing (...)`, the reason is in the brackets. The poses stay as calibrated,
     unless the depth clouds then ask for more than 3 degrees (`corrected after all ... the depth clouds ask for`). If a Femto
     was bumped, calibrate and scan again; otherwise put a few things with print where both Femtos and the arm see them, and
     scan again
4. fuse (TSDF, with the robot masked out by kinematics)
   - arm depth, where a recording has the arm camera's depth map: where the arm camera stood is solved from its pictures
     along the sweep, tied to the Femtos' (`armplace.py`), each depth frame is judged, and those that agree with the Femtos
     are joined with their surface (`armdepth.py`). Where the two differ by more than 4 mm the arm camera's surface wins if
     its pictures are tied to those of every Femto, else the Femtos'. **That rule was tested on simulated scenes only; in
     the lab's one recording with the arm's depth (2026-12-03) no picture is tied, so it never acted there** (docs/adr/0040
     amendment 15): look at the first scan with it. `--no-arm-depth` builds as if there were none. The log and `arm_depth`
     in the scores say what was used, what was refused and why
5. keyframes (the arm camera's slow frames)
6. mesh and support planes
7. arm camera (its frames checked against the Femtos; wrong ones left out; `armfix.py`). They stand where the pictures all
   along the sweep say (`armplace.py`), with the arm's depth or without; where these have no answer or contradict the
   Femtos, one constant correction of the joints is tried instead
8. objects (clusters above the support, then SAM 2.1 masks; what goes on past the table's edge or to the top of the
   scanned space is structure, not an object; a leg of a camera's own tripod is dropped). SAM loads and encodes the
   pictures on a thread of its own while stages 4 to 7 run (`sam.Ahead`). In the same step:
   - `hollow.py`: the walls of a mug, bowl, open box or roll are one thing with an opening;
   - `divide.py`: things that touch, or stand on each other, are divided where the pictures show several and the depth
     shows where one ends. What stays in one piece is then asked for joints: things that lie nearly flush, the lower one
     without a visible top. A seam that one camera shows is enough and makes them levels of a stack (the log: `one thing on
     another at [...] mm`), unless the lower one stands beside the upper one;
   - `low.py`: things from 4 mm to 2 cm high (a plate, a phone, a thin book): the depth says where to ask SAM, and an
     outline counts if the surface steps down along it. A slim one (under 5 cm wide, a flat letter) may be no longer than
     15 cm, and hides nothing from the fits of the things beside it;
   - `stack.py`: a stack turned level against level is split;
   - `levels.py`: the levels of a nearly flush stack get their sides, turns and heights, all solved together from SAM's
     outlines. Where these don't tell every level from the others, or don't fit in the end, `stack.py` adjusts them instead;
   - `rests.py`: a thing close beside a board or a bowl, first taken to stand on it, is put down on what that one stands on,
     with its lower part: its middle lies outside the top that the depth cameras saw, and there is depth of it lower down.
     One flush with the edge of what it stands on stays there (that one's side goes on under it), as does one on a kept part
     or beside a base lower than about 15 mm.
     In step 9 a level of a stack reaches down past a lower one that no fixed camera shows, instead of ending over it;
   - `piles.py`: parallel books are split by their pages in the pictures, or stay one block where these are not clear;
   - `sharp.py`: sharper masks for small objects;
   - `twoviews.py`: an outline that the other camera contradicts is asked for again;
   - `standing.py`: what stands on another object and has no depth is looked for in the two pictures
9. fit (rounded box, superquadric or tapered cylinder, each kept only if it passes the held-out test and the sharp
   outlines don't prefer the visual hull, `hull.py`). What is round about an axis and passes none of them becomes a
   sphere on its plane where the cameras show one (`ball.py`), else a turned body (`turned.py`: a bottle, a can, a lying
   torch; where the fixed cameras leave its size open the arm's outlines help). One that ends more than 2.5 mm over what it
   stands on, because its foot is dark or hidden, is fitted again, standing (a lying one only where that does not make it
   higher or wider than its pictures). And
   a hollow thing gets its opening back (`hollow.py`; the arm's depth says how high its rim is and whether it is open). A plate,
   a bowl or a roll of tape then becomes one round body with its inside, where two cameras see that inside or one sees it deep
   and even all round (`dish.py`). What sticks out at one side of a standing round thing becomes its handle, one bent bar
   with the room behind it open, where two views show it (`handle.py`). A thin part that depth and outlines had cut off, a
   screwdriver's blade or a bracket's foot plate, is added where SAM's masks of the whole thing agree on it
   (`thinparts.py`). The books
   of a pile take their sizes from the lines of their boards and pages in the pictures (`boards.py`). The levels of a nearly
   flush stack keep the sizes that step 8 gave them. A box then takes its
   last size from the Femtos' pictures, not from depth: from its outlines where they hold it (`true_size` in
   `heldout.py`; where only one Femto shows it whole, up to five near outlines of the arm camera are the second witness),
   and from its straight edges where enough of them are read (`creases.py`). Any fitted shape then moves the last
   millimetres to where both Femtos' outlines show it (`stand` in `heldout.py`). An object that kept its hull is built from
   rounded boxes and balls where that passes its checks (`solids.py`); with the two Femtos alone (a re-scan) the check is
   that nine searches agree. An object whose outline has a dent, which no single shape has, goes there first and gets the
   box fit only where that is refused. An object with a single outline that no shape explains stays the measured surface,
   without the ring of table around its foot. What is still a raw surface then gets a last try (`lasttry.py`): a box, a turned
   body or a few solids take its place where they foretell the picture and depth of a camera that was left out better than the
   raw surface does. The log says `last try:` and the shape, or `the raw surface stays`. A crowded table can take up to about
   9 s longer for it
10. wires (in a process of its own beside the fit, `wirestep.py`; `--no-wires` leaves them out). Nearly every wire that a camera
    shows gets a round tube, in a re-scan too. No depth camera sees most of them, so the path comes from the colour pictures
    and the distance from the best source there is:
    - `wirelines.py`: lines in each picture, one for each strand;
    - `sam.py`: the segmentation model's answer to what lies under each line; it helps to tell a wire from a shadow or seam;
    - `wiredepth.py`: the distances, from the other fixed picture, the Femtos' depth and the arm camera's pictures;
      `wirelie.py`: wires on the table that only the arm's pictures show;
    - `wires.py`: whole cables, which of them stay, and their course, width and colour. What no second witness places goes
      straight on, comes down onto what is behind it or keeps its distance, and is marked assumed (a short gap: completed);
    - `kept_out` in `wirestep.py`, when the objects are built and again after the surroundings: what is only guessed of a cable
      does not run inside a built thing. It goes before or round it, or the cable ends there; what is measured stays;
    - `no_wires` in `wirestep.py`, when the objects are built: a tube that lies on a built thing as its edge or print does goes
      out, and none stands when no wire of at least 10 cm is sure (so a table whose only cable is short, hard to see or seen
      by the arm camera alone gets none);
    - `armplace.py`: where the arm camera stood. Its pictures count only where its depth or step 7 confirmed that. At the end
      each is moved a little onto the finished wires where that fits better, so that the paint meets them
11. texture (one atlas; an arm-camera frame paints an object only where its mask and its drawn outline agree, and only on
    sides that the fixed cameras see a quarter of and, on a fitted shape, that are 6 cm wide or more; it paints the
    table only away from objects; sides nobody saw get a plain colour; steps of brightness between two cameras' paint
    are levelled; what shows a cable with a tube does not paint what is behind it; `texture.py`). What stands on a book
    and is no part does not paint the cover: the place is filled and marked assumed.
    The surroundings are made in this step as well. What stands on the table just outside the workspace box, and what an
    upright round or a box explains, becomes an object part of its own (`outside.py`)
12. export

A step the scan can do without (the arm camera's depth and its places, low and touching things, openings, turned bodies, the last
sizes, the wires) does not end it: when it fails, the scan goes on as before that step and says so in its warnings.

Times on the build machine, alone, 2026-12-28: a warm re-scan 20.8 s (the scene of 12-15) and 23.7 s (12-20); a full scan the
robot's way 39.4 s and 42.4 s, with the arm's depth 48.7 s (12-03). Before amendments 15 and 16 of ADR 0040: 19.8, 22.7,
36.7, 43.3 and 47.6 s. More in docs/recon-scan-delivery.md, "PC side".

The build uses no scene priors: no table rectangle, no object sizes, places or colours. Each part is
tagged measured, completed or mixed. The manifest carries:

- the scan id, environment, robot and build time;
- the recordings and cameras;
- the calibration, with its checks and the build's notes on it (`build_notes`);
- the corrections of the cameras' poses (`registration`);
- the parts and their scores;
- `recon_scan_build_s` by stage.

## The second pass (optional)

After a finished scan one more command can go over the things that the scan itself doubts. A pretrained network, SAM 3D
Objects (source, licence and versions: `shape_net/README.md`), builds each of them again as a whole body from one picture. The
pass fits those bodies to all cameras and puts one in the old part's place only where the pictures speak for it. Nothing calls
it by itself, and without it a scan is what it was. Why it is built like this: docs/adr/0042.

```bash
python -m teleop_recon build ... --out scan.tscan --keep-state scan.state
python -m teleop_recon second --scan scan.tscan --state scan.state --net <folder of the network>
```

For a scan made with the recipes, `just recon-second` does this on the GPU machine and delivers the result.

**When to use it.** When a thing in a finished scan looks wrong: a ring that became a block, an open box without its inside.
It can't bring back a thing that the scan doesn't have. On simulated tables it made far more things right than it
lost. Its use on real tables isn't shown yet (below), so it stays off unless asked for.

**What it needs.** The network, installed on the GPU machine, and 22 GB of free GPU memory. And what the build knew: the file
of `--keep-state` (at most 2.5 s and 3 to 23 MB a scan). Use it with the version that wrote it: no version is checked, and a
state that can't be read ends the pass with an error. A re-scan that takes things over from the scan before it keeps no state,
so it can't have a second pass. Open only states that you made yourself: reading one can run code.

**When it declines.** It runs only when at least 4 of the arm camera's pictures share points with a fixed camera's. Otherwise
nothing says for sure where the arm stood. Then, and for a scan made without a sweep of the arm, it declines before the network
is loaded, leaves the file as it is, says why (also in the headset's status line) and ends with exit code 0. The summary
(`--json`) has it as `declined`.

**What it does.**

1. Every part has a score: how badly it explains the cameras' outlines and depths. Over 0.685 it is doubted.
2. The network gets one or two pictures of each doubted part and makes two bodies from each.
3. Each body is fitted to all cameras: place, turn and size.
4. Only the body with the largest gain can take the part's place, and only when all of this holds:
   - the score falls by more than 0.135;
   - another body of the same part has the same size: every edge within twice 3 mm, or twice 2 % where that is more;
   - at least 3 of 4 depth pictures are explained better by it than by the part;
   - it reaches no more than 10 mm under the table.
5. The new part keeps its name and its place in the file, and gets new paint and new solid pieces. Every other part stays as
   it was to the byte, except a rough neighbour that had taken a piece of the thing's surface: it loses that piece.

**How long.** 2 to 3 s when nothing is doubted; then the scan stays as it is. Otherwise one to four minutes: 78 to 195 s on
the eight unseen tables where something was doubted, 102 s in the middle, with at most 20 GB of the GPU's memory. The
network loads in 13 s and needs about 6 s a body. `--wait` is how long it waits for a busy GPU; then it ends with exit code 75.

**How good it is.** Counted on simulated tables. *Right*: every edge within 3 mm or 2 %, and limits for place, turn and surface.

- Ten tables that nobody had looked at, 68 things, counted once: 29 -> 34 right, 5 won, none lost. Within 10 mm 50 -> 53,
  missing 3 -> 2, none joined with another. Every limit set before that count held.
- Known tables, the bodies and fits taken from an earlier run: ten with 73 things 28 -> 33 right, none lost; 25 with 178
  things 92 -> 107, none lost (the choice was made on these); 25 with 186 things 82 -> 93, 13 won and 2 lost. The whole
  command gave the same on the ten, but one mug that was wrong before came out worse.
- All these counts had the arm camera's depth. The robot's usual scan records none, and is less exact without it: on those ten
  known tables 17 of 73 things were right instead of 28. The pass made that 20, 3 won and none lost.
- **On the lab's own recordings it has changed nothing yet, so its use on real tables isn't shown.** Of five,
  three decline: one of 3 December, where the arm's pictures shared no points with a fixed camera's and the first version
  made two boxes worse, and two made without a sweep. On the other two nothing is doubted.

**What it gets wrong.**

- Two things that touch can become one body, and then the operator can't lift one of them. No rule looks for this.
- A body can stand some mm too high or too deep (one hung 4.8 mm over the table), or reach into the thing beside it.
- Only the sides that a camera saw are painted from pictures. The rest gets one plain colour. Pale backs, seams and dark
  ragged patches were seen.
- The same pictures don't always give the same body: on another GPU 3 of 92 were more than 1 mm off (at 95 % of it).
- It has never run with the robot or the headset.

**How to go back.** The first scan stays beside the new one as `scan.first.tscan`. With `--out` the new scan goes to that file
and the first one isn't touched. A pass that fails or is stopped leaves no half-written scan. With `--work DIR` it keeps its
finished bodies, and the same call goes on there. A scan has one second pass.

## The live scan

After a scan the two Femtos go on looking at the table. The live scan says, with every pair of their pictures, which things of
the scan are still there, which have moved and where to, and what is new (ADR 0040, amendment 20). It writes a report that
another program reads; it changes neither the scan nor what the headset shows.

```bash
# from recordings
python -m teleop_recon live --scan scan.tscan --calib FILE --before DIR --recording DIR [--recording DIR ...] \
    --out live.jsonl [--takes-root DIR] [--real-time] [--pair-dir DIR] [--starts FILE]
# from the robot's two Femtos, until Ctrl+C
python -m teleop_recon live --scan scan.tscan --calib FILE --before DIR --source USER@HOST \
    --out live.jsonl [--joints HOST[:PORT]] [--rate HZ] [--pair-dir DIR] [--every-picture] [--source-log FILE]
```

| Option | Meaning |
|---|---|
| `--scan` | the scan file to follow |
| `--calib` | the calibration the scan was built with |
| `--before` | the recording of the still the scan was made from: what the cameras saw then |
| `--recording` | what they see afterwards; may be given more than once. Either this or `--source` |
| `--source` | the cameras as they are now: `user@host`, or `user@host:DIR` when `femtod`'s run directory isn't the usual one. A folder with its sockets works too, on the robot itself or for a test |
| `--out` | the report, `live.jsonl`; a file that is there is overwritten |
| `--takes-root` | where the recordings' takes are, for their joint states; without it, a recording needs them in its folder, as for `build` |
| `--real-time` | the pictures come at the pace they were taken, and searches run beside the reports, as they would with cameras. Without it every search is waited for, and the same recording gives the same states and places |
| `--joints` | with `--source`: where RobotHost sends the joint states. Without it, port 6010 of the source's host; a folder as source needs it |
| `--rate` | with `--source`: ask the cameras for at most this many pictures a second, 5 unless given. The link to the robot carries them |
| `--every-picture` | with `--source`, for checks: no picture is left out and every search is waited for, so the reports fall behind |
| `--source-log` | with `--source`, for measuring: when each picture was taken, came and was reported, a JSON line per report |
| `--pair-dir` | the folder the full scan's build got as `--pair-dir` (`recon-run.sh`: `pairs` under its runs). New things then get finished parts |
| `--starts` | a file with where a simulation has the things, as a first guess of the search; not needed. It has to be there at the start and may grow while it is read: each line counts from then on (docs/recon-live-format.md, "Starts") |

**Where the pictures come from.** From `femto_record` recordings, as for `build` (`just femto-record`, `just femto-pull`), or
with `--source` from the robot's two Femtos. It runs on the GPU machine, in the build's environment. `just recon-live
scan=scan.tscan calib=FILE before=DIR out=live.jsonl` looks the robot up and runs it from the cameras.

**From the cameras.** Not yet run at the robot. It ran against the real `femtod` program playing a recording, also with
`femtod` on one machine and the live scan on another (`tests/source_rig.py`, `serve` and `over`). It needs:
- `femtod` running on the robot with its depth tap (docs/femtod-protocol.md, section 9), and an ssh key for the robot. The
  live scan keeps one ssh connection to it, with `RECON_SSH_OPTS`, and only reads;
- RobotHost running, for the joints: without them the arm can't be taken out of a picture. RobotHost has one place for a joint
  observer. When another one takes it, the live scan waits 10 s before it asks again.

**When it says nothing.** No new report means that the live scan doesn't know, never that nothing changed. A picture that is
old, broken or without its joint states is dropped, not reported. With one camera away the other's pictures go on alone.
stderr says once what is missing, and once that it is back; the last line counts what was dropped. A lost link, service or
RobotHost is asked for again until it is there. Only a restart of the robot ends the live scan, with a message and exit 1: its
clock starts anew, and the old times mean nothing.

**What it writes.**
- `live.jsonl`: one report per pair of pictures (docs/recon-live-format.md).
- With `--pair-dir`, a small scan file beside it for each finished new thing (`new1_<name>.tscan`).
- At the end, one line: the number of reports, the time per report and each thing's last state. It exits 1 when there was no
  pair of pictures.

**A thing that left its place** is `unsure` as long as something says that it may only stand elsewhere: new surface that the search
hasn't looked at twice yet, or the simulation, with `--starts`. It is `gone` once nothing says so any more, at the latest 8 s after it
left or the simulation last carried it. A new thing that is moved keeps its number: it is `unsure` until something of its shape has
come to rest (ADR 0041, section 10; docs/recon-live-format.md).

**When the pictures come slowly,** as on a busy machine, everything is told later. In simulated runs with a picture every 1.6 to
3.4 s (median) a thing that was taken left the simulation after 9 to 20 s and a new one came after 8 to 32 s, once after 56 s. Where the
longest waits for a picture were 9 to 20 s, the simulation was wrong at the end: the taken thing was still in it, a moved one stayed
`unsure` at its old place, and in two of six a new one stayed where it was before its push. At any speed a thin new thing within 15 mm of
a known one, where no camera ever saw the place empty, is taken for a side of that one (ADR 0041, section 10; not in `results/`).

**How fast.** Spike numbers from simulated tables, not in `results/`, so not citable (ADR 0040, amendment 20):
- about five reports a second;
- a moved thing is `unsure` until a second look finds the same place: about 0.4 s more (median), at most 2.6 s in the runs
  measured;
- a finished part of a new thing after 34 to 65 s, measured on 29 December. The reports go on meanwhile.

**What to expect.** A place is *right* within 10 mm and 5 degrees. *Right with the others* means that `pose` or one of
`other_poses` is. The words are those of docs/metrics.md, "The live scan"; more figures are in amendment 20.
- **On six tables seen for the first time (83 to 88, 30 December, in real time), of 18 things put elsewhere or otherwise 10
  were right with the others (5 by `pose` alone), 5 wrong and 3 refused.** Of 4 things taken away 3 were told `gone`, and one
  was told `moved`, 588 mm away. Of 5 new things 4 were told. No thing that nobody touched was told `moved` or `gone`, but one
  part of the scan was that is no thing of its own. These figures missed every target set for them.
- On six others (77 to 82, 29 December, before the last repairs) 7 of 17 were right with the others and 5 wrong.
- On the twelve tables it was repaired with, which flatter it, 35 things stood elsewhere or otherwise than before. In real
  time 24 were right with the others (20 by `pose` alone), 4 wrong, 5 refused, and 2 stayed `there`. With every search
  waited for: 25 (16), 4, 4 and 2. Nothing that stood still was told `moved` or `gone`.

**What it can't do.**
- **A given place can be wrong.** On tables seen for the first time 5 of 18 were: by 8 to 20 mm, by half a turn, or both,
  and a ball only by its turn. On the known tables one was more than twice as far off as it claimed.
- **It often gives no place.** Then the thing is `unsure`: 3 of the 18, and 5 of the 35 on the known tables, there mostly
  because the scan has the thing's shape wrong.
- **`pose` alone is often the wrong end.** A reader has to look at `other_poses`.
- **A thing turned half round in place, so that it fills the same space, stays `there`.** So can a small move: under about
  6 mm, or a turn no larger than the search itself may be off.
- **A round thing's turn about its own axis isn't seen.** The report says so with `free_axis`, also for a mug whose handle the
  scan lacks.
- **A thing taken away can stay `unsure`** (1 of 8 on the known tables), **or be told `moved`** when another thing is taken for
  it (1 of 4 on 83 to 88).
- **`new` can be false.** Most false ones say which known thing they could be (`could_be`), not all.
- **The finished parts of new things were not right** in the test: none of three (a board in two halves, a bottle and a
  cloth too low or too short). A build of the whole recording had the same faults.
- **Two runs of the same recording with `--real-time` can end differently,** because a busy machine looks at other pictures.
- **Only the scan's objects are followed,** not the table, walls or cables, and new things only on the table. The arm's
  camera is not used.
- **A camera that was moved** makes every thing `unsure`, as far as it is noticed. Scan again.
- **Nothing of it has run at the robot.** It was tested on recordings and simulated tables only.

**A re-scan keeps what hasn't changed** (`keep.py`). A full scan with `--pair-dir` leaves there its file and what each Femto
saw. A later re-scan with the same calibration runs the same check: what still stands keeps its shape and paint, what moved
takes them along, and only the rest is built. It takes 18 s alone on the machine (before: 38 s), a full scan 60 s. On
tables seen for the first time 19 of 86 things were right after a change, in the full scans under it 24 of 88. More in
amendment 20.

### The first day at the robot

None of these steps has been run with the live scan. Lines marked (code) are taken from the code and were never seen from the
robot. Go on only when a step gave what it should. `just` takes the arguments of the first two recipes by place, not by name.

1. **Deploy femtod:** `just deploy-femtod`. Only with the user's yes, and with nobody's hands near the arm. It moves nothing by
   itself. It builds on the robot, then restarts `teleop-femtod`: the two side cameras' video stops for some seconds.
   RobotHost, the ROS nodes and the arm camera's sender are left alone.
   - Should print, at the end (code): `<version> pid <pid>:` and a line per camera, `left   streaming  depth 5.0 fps, colour ...`.
   - `error: a femto-record recording is running on the robot`: wait until it ends.
   - `error: femtod did not answer within 30 s`: read `journalctl -u teleop-femtod` on the robot.
   - A camera that isn't `streaming` yet: wait half a minute and go to step 2.
2. **Look at it:** `just femto-status`, then `just femto-status 20 true` for all fields as JSON.
   - Should print (code): `active` for the three units, and `streaming` with a depth rate near 5 fps for both cameras. The depth
     tap is only in the JSON: `depth_tap_clients` 0, `depth_tap_sent` 0, `depth_tap_unstamped` 0, `depth_tap_cost_us` null.
   - No `depth_tap_...` fields: the old femtod still runs. Back to step 1.
   - A camera not `streaming`: its line gives the reason; check its cable and power.
3. **A fresh scan:** `just recon-scan`. **It moves the arm** (parks it, then sweeps the arm camera): only with the user's yes and a
   clear workspace. Later the same day `just recon-rescan` is enough; it moves nothing. Nobody at the table, and afterwards
   touch neither the table nor the Femtos, and leave the arm still.
   - Should print, among others: `still recordings/depth/<name>` (with more behind it), `session calibration: <file>` and
     `scan: <run folder>/scan.tscan (<n> bytes)`. These are step 4's `before=`, `calib=` and `scan=`. A re-scan uses the session
     calibration that is there.
   - It fails: the last lines and `run.log` in the run folder say why (docs/recon-scan-delivery.md, section 8).
4. **Nothing touched, 5 minutes:** on a machine with a GPU and the recon environment, which also has the three files:

   ```bash
   just recon-live scan=RUN/scan.tscan calib=CALIB before=recordings/depth/NAME out=live.jsonl log=source.jsonl   # Ctrl+C ends it
   python3 - live.jsonl <<'EOF'
   import collections, json, sys
   n = both = 0; said = collections.Counter()
   for line in open(sys.argv[1]):
       r = json.loads(line); n += 1; both += len([a for a in r["picture_age_ms"].values() if a is not None]) == 2
       said.update(t["part"] + " " + t["state"] for t in r["things"] if t["state"] in ("moved", "gone"))
       said.update("new %d" % x["new_id"] for x in r["new"])
   print(n, "reports,", both, "with both cameras; said:", dict(said) or "nothing moved, gone or new")
   EOF
   ```
   - Should print: `joints: read`, and `left: back after ...` and `right: back after ...` if it had said `no pictures` at the start.
     After Ctrl+C, `source: N pairs and M single pictures handed on; dropped: ...` and `N reports, ...`. The count should say
     nearly all reports with both cameras, and `nothing moved, gone or new`. Any other word there is a false statement: keep the
     two files and the still, and stop here.
   - `link: ssh ended with ...` (code): no login. On the GPU machine the robot's name may not be found and its key is another
     one: give `host=ADDRESS` and `RECON_SSH_OPTS="-i KEYFILE"`.
   - `left: no pictures for ...` that stays: femtod or its depth tap; step 2.
   - `joints: no joint frames from ...`: RobotHost isn't running, or runs without its observer port.
   - **RobotHost has one place for a joint observer.** While the live scan runs, the scene watch (`just recon-watch`) gets no
     joints, and it doesn't start again by itself: stop it before, start it by hand afterwards.
   - While it runs, `just femto-status 20 true`: `depth_tap_clients` 1 per camera, `depth_tap_sent` rising, `depth_tap_unstamped`
     0. Write down `depth_tap_cost_us`.
   - femtod's CPU share isn't in its status: `just femtod-soak 2 0 0` (two minutes, no stills, no records) prints
     `cpu_pct_mean`, in per cent of one core. Run it once with the live scan and once without.
   - The operator's video, with and without the live scan, no headset connected (the probe takes the picture from it):
     `just camera-probe 20 0 "" auto 6008 6108` for the left camera, `6009 6109` for the right one. Compare the frames a second
     and `interval between frame arrivals`.
5. **Move one thing:** with step 4 running and nobody commanding the arm, push a box by a measured distance, for example 100 mm
   along a ruler, without turning it, and take the hand away.
   - Should give in `live.jsonl`: the box `moved`, with `pose` about that far from its old place (compare with `error_mm`), and
     everything else unchanged. It may be `unsure` or `gone` first. `pose` moves the scanned mesh; for a push without a turn its
     last column is the distance.
   - It stays `gone`, or a `new` thing stands there: a miss. Keep the files.
6. **Real faults,** one at a time, with step 4 running and nothing touched. After each, count again: still nothing `moved`,
   `gone` or `new`.
   - A Femto's USB cable out for 10 s: `left: no pictures for 1.0 s`, reports go on with the other camera, then
     `left: back after ... s`. How long femtod needs to open the camera again was never measured with this reader. Not back
     after a minute: step 2.
   - This machine's network off for 10 s: both cameras `no pictures`, no report, then both back, with no old picture reported.
   - The joints stopped: take the observer's place for 10 s, from another terminal: `PYTHONPATH=robot/recon python3 -m teleop_recon
     robot-link --udp-host ADDRESS observe --seconds 10`. The live scan says `joints: another observer took the slot` (code) and
     makes no report; it asks again after 10 s and says `joints: read`. Don't stop RobotHost for this.

## Environment

- **GPU machine:** run `just recon-setup` to create `~/envs/teleop-recon`. It holds CUDA 12.8 torch,
  open3d, transformers for SAM 2.1 and nvdiffrast, about 8.5 GB in all. SAM 2.1's weights
  (`facebook/sam2.1-hiera-large`) come from `$HF_HOME`.
- **Tests:** run `just recon-test`. These are the CPU tests on synthetic scenes plus the scan file's
  golden. `just recon-setup local` makes their venv (requirements-test.txt). CI runs the same tests
  as the suite "recon".

Pretrained models only: the build never trains or fine-tunes one.
