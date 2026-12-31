# robot/isaac: the FR3 Duo in Isaac Sim

The Isaac bridge (docs/adr/0031) is the FR3 Duo with physics. It runs in Isaac Sim on the GPU machine,
behind a RobotHost there. The headset and the Eval verbs drive it exactly as they drive the simulated
host or, later, the real robot (docs/adr/0030). Its sessions say `"source": "isaac"`, and they are
never the robot's.

```
headset ──UDP joint port──> RobotHost (--backend arm-server) ──Unix datagram socket──> bridge ──> Isaac Sim (PhysX 1 kHz)
                                                                                         │ tap (copies, never blocks)
headset / lab screens <──UDP 6003 (head), 6007 (third person)── renderer (a second Kit, visual only, 30 fps) <──┘
```

## Running it

The GPU machine needs our own Isaac Sim, installed once: `just isaac-setup`, then `just isaac-check`.
Push the commit you want to run, then:

```bash
just isaac-host                       # Isaac and RobotHost on the GPU machine, with the bench scene; Enter stops both
just isaac-host fr3-duo-bench 7       # the same, layouts from seed 7 (just takes arguments by position)
just isaac-host none                  # the arms alone, no table or obstacles
just isaac-stop                       # stop them from any terminal (RobotHost closes its recording first)
just fr3-teleop-probe 0.08 3 franka-replay false <GPU machine>   # drive it headless from here
just push-galaxy-fr3-config <GPU machine>                        # point the headset at it
just fr3-world-probe <GPU machine> 7 true                        # the world through RobotHost: seed 7's poses, then NEW LAYOUT
just camera-probe 10 0 "" <GPU machine> 6003 6004                # the right wrist's feed (6007: the left wrist's; 6008, 6009: third-person left, right)
just isaac-host fr3-duo-bench auto false                         # without the renderer and its feeds
```

`isaac-host` refuses while a training run of ours, or another Isaac host of ours, is going. Other
people's GPU jobs no longer stop it (2026-11-02): it says how much of the GPU they hold, since sharing it
can make physics steps late. The bridge's log is `~/logs/isaac/bridge.log` on that machine (what lives where there:
docs/gpu-machine.md).

## Two JetRover twins at once (docs/adr/0037 amendment 7)

The JetRover's twin (`just isaac-jetrover-host`, docs/adr/0034) can run twice on the GPU machine, so two safety batches
record at once:

```bash
just isaac-twins-up 2                          # twins 0 and 1, one after the other, in the background there
just isaac-safety-batch-twins 25 1             # 25 rounds on each (seeds 1 and 1001) at once, then one dataset of both
just isaac-status                              # each twin: its processes, joint port, recording, renderer fps
just isaac-twins-down                          # both (just isaac-stop all)
```

Or one at a time: `just isaac-jetrover-host jetrover-bench auto 1` (a terminal; `... auto 1 true` in the background),
`just isaac-safety-batch 25 1001 all false 1-3 1`, `just isaac-stop 1`, and `just isaac-safety-build 0,1` for one dataset
from both batches' kept takes. Twin 1's ports are twin 0's plus 100 (joint 6102, feeds 6103, 6108, 6109; the renderer's
`--feed-port-offset 100`), and its takes go to `~/data/takes/jetrover-isaac-twin1`. What lives where:
docs/gpu-machine.md. Both twins run the same checkout, so starting one at another commit than the other refuses.

## The world (docs/adr/0031 amendment 2)

With a scene (`core/Scenes/<scene>.json`, default `fr3-duo-bench`), `world.py` puts the file's surfaces in
the stage as static colliders, its fixed obstacles as kinematic bodies and its movable ones as dynamic bodies
with their mass, which fall and which an arm can knock over (ADR 0031 amendment 4), on the session layer, so the
robot's USD is never changed. RobotHost decides where objects go, from seeded layouts, and asks with PLACE;
the bridge applies or refuses each one by RobotHost's own rules (`StaticWorld`), plus a PhysX overlap query
against the arms: `overlaps-arm`, and `arm-touching` for a move from the headset. After each Welcome it
sends WORLD_INFO, the scene file's sha256 (RobotHost runs only a world whose file is byte-identical to
its own), and every 20 ms WORLD, the objects' poses as PhysX has them.

- **The robot's fixed bodies ignore the surfaces.** The mount, both arms' `link0` and the head stand in
  the bench, and their contact with it fought the base's pin and threw both arms off their targets.
  Every moving link, the hands included, collides with the table, the bench and the obstacles.
- **Each arm joint pushes no harder than the profile's effort** (87 or 12 Nm; Isaac's import already
  had these), so an arm driven into an obstacle stalls against it, and what it measures (`QS`) falls
  short of what was commanded (`AO`).
- **Isaac does not report contacts yet** (`WC` is never written behind it).
- **A pool** (docs/adr/0037 decision 3, `jetrover-bench`): each layout puts a few of the file's objects on the table and
  sends the rest with PLACE cause `park`. The bridge stands those on its hidden shelf, the one the resize variants rest on
  (5 m below the floor, 17 m out, past every camera's far plane), and reports them with `FLAG_PARKED`; the renderer hides
  them too. A pool's objects start parked, and no rule counts a parked one as in the way. A pool with `sizeMin`/`sizeMax`
  also draws a size per resizable object per take (amendment 2), changed while it is parked.
- **Real objects** (docs/adr/0037 decision 4): `just isaac-ycb-fetch` (once) puts the 21 YCB objects NVIDIA converts in
  `~/isaacsim/assets/ycb/` (`teleop_isaac.ycb`), with each one's standing rotation and size, mass and friction. A scene
  object of shape `mesh` names one (`"asset": "ycb/025_mug"`); `world.py` references it, stood up and centred on its box,
  with a convex decomposition collider. Real objects keep their size: they get no resize bodies.
- **Fixtures and materials** (docs/adr/0037 amendment 5):
  - `just isaac-models-survey <categories>` measures Poly Haven's models and `just isaac-models-fetch` fetches the ones the
    scene names (`polyhaven/<id>`, into `~/isaacsim/assets/polyhaven/`, texture paths pointed at their own folder). The
    fixtures stand in the pool's `fixedRegions` (the table's wings).
  - `just isaac-materials-fetch` fetches the PBR textures the simple shapes wear per take and the table-top ones, and makes
    four Poly Haven lacks (a cutting mat, kraft paper, cardboard, white paper: `teleop_isaac.materials`, from a seed). Each
    shows at its real size (since 2026-11-23, docs/adr/0038 "A, appearance"): a textured box, the table and the bench become
    meshes with texture coordinates in metres (`renderer.box_mesh`), and a cylinder is projected in its own object space,
    which is metres. (A box projected in object space had been a unit cube: every side as many tiles as any other.)
- **Surfaces and flat clutter** (docs/adr/0037, its own section): the table and the bench each draw a look per take from the
  scene's `materials.looks` (`LK`), and `teleop_isaac.clutter` lays flat clutter on the table (papers, a cutting mat,
  cables, a plastic bag; `CL`, mask id 15). The renderer alone draws it: nothing is taller than 6 mm, which no accepted arm
  pose can touch, so the bridge, the planner and the contact labels never see it.
- **Raised clutter** (docs/adr/0037, its own section): desk clutter tall enough for the arm to hit (a roll of tape, scissors,
  pliers, two screwdrivers, a phone, a pen) is scene objects of `jetrover-bench` (ids 60-65, `"clutter": true`): movable
  bodies the bridge collides with and the contact labels see. RobotHost stands 1-3 a take, after every other object,
  anywhere in the placement region, each as its own rectangle at its heading, and `world.py`'s rules take it the same way.
  The tools are scans (Poly Haven's, by `just isaac-models-fetch`, and YCB's scissors); the phone and the pen are boxes that
  wear looks by name (`materials.objects`, `LK`).
- **Contacts and clearance, the JetRover twin** (docs/adr/0036 amendment 1, docs/adr/0038 decision 4): its bridge reports the
  arm's touches as `WC`, an object by its id and any surface (the table, the bench, the floor) as object 0, the table.
  `just isaac-clearance-geometry <scene>` (`teleop_isaac/clearance_geometry.py`, Isaac's Python without Kit) writes what PhysX
  collides with to `~/isaacsim/assets/clearance`: the links' boxes as the URDF importer made them, and each mesh asset as
  convex pieces (CoACD at PhysX's convex-decomposition budget). The safety build's per-frame clearance reads it
  (`teleop_lerobot.clearance`). Run it again after a scene names a new asset.

`just isaac-scene-check` (`scene_check.py`) runs the real bridge with the scene and talks to it as RobotHost
would. It checks WORLD_INFO, WORLD at 50 ± 5 Hz, placements applied and refused, and the left hand
driven into a post: it must stall more than 0.05 rad short, while the same motion without the post
tracks within 0.01 rad. It also checks `arm-touching` and `overlaps-arm` while the hand rests on the
post, and late steps of at most 1/s. On 2026-11-02 the hand stalled 0.256 rad short, the free motion
tracked exactly (0.000 rad), and there were no late steps in 16 s.

### A scan of the real table as the world (`--scan`)

`jetrover_bridge.py --scan <file.tscan>` takes the place of `--scene`: the table, the floor and everything on it come from a
scan (docs/recon-scan-format.md) that carries physics blocks, the ready-made collision pieces, masses and friction. A scan without
them is refused with the command that adds them. `scan_world.py` builds it; the bridge works out no shapes of its own.
- **The start.** The arm starts where it stood when the picture was taken. Gravity is along the scan's table normal, for the arm too.
- **On the wire** nothing is new. WORLD_INFO carries the sha256 of the whole file and the ids of the movable things; an id is the
  part's place in the file from 0, plus 1. CONTACTS names the table and the floor as object 0 and a fixed part by its own id.
- **RESET.** PLACE of object 0 with cause RESET puts everything back in one physics step, under one PLACED of object 0. It is
  refused with `arm-touching` while a finger touches a thing and with `overlaps-arm` where the arm is in a thing's place.
- **Friction** is the file's for the things and the table, and 0.6/0.5 (`PAD_FRICTION`) for the gripper's fingers. It is set while
  the world is built and read back from the engine once at the start; the bridge stops when the engine has another value.
- **Its 5 s line** also says whether physics keeps up: the real-time factor, the longest and the mean step, how far the simulated
  clock was behind at worst and is now, and how much time was given up (more than 50 steps behind is not caught up).
- **`behind real time from … to …`** is printed when it has caught up again after 5 ms or more: how much was given up, what a step
  took in physics, the contact report and the rest against the steps on time, and whether the thread computed or waited (`pace.py`).
- **One core.** With `--scan` PhysX has no worker threads: it steps on the bridge's own thread, no slower for a table's few things, and
  the bridge needs one core to itself. When other jobs use every core it loses time all the same.
- **A thing let go by the hand** (an edit with the headset's cause) keeps its place on the table and its turn, but not its height:
  it goes to the lowest free height from the table up, so onto whatever is there (`ScanModel.set_down`). It is refused only against
  the arm, or with a pose that is no pose. The log says the height and what working it out cost.
- **`--feedback physics`** (default `servo`) reports the arm's joints as physics has them at the very step of each WORLD: a STATE with
  the same sensed time on the world's socket, and the relay's feedback in the same step.

`python scan_world_check.py <scan.tscan>...` (Isaac's Python, from this folder) runs the real bridge with each scan: everything
stands still for 5 s, the arm pushes a thing 30 mm or more, RESET is refused against a finger and then puts everything back;
at last a thing is moved by hand from under what stands on it, which only falls, and RESET puts all back. It
fails when a thing is more than 0.5 mm from its place in the first frame after a RESET, when no finger was on a thing at any RESET,
and when the bridge gave up more than 50 ms in a minute. It wants the machine to itself, and prints how busy that was (`machine_load`).

`scan_chain_check.sh <scan.tscan> <empty folder>` (`just isaac-scan-check`) checks the whole chain with RobotHost and a stand-in for the
headset. `scan_chain_plan.py` works out hand paths beside the table's things; `Teleop.Eval scan-probe` drives them live through the app's own
clutch and IK (`OperatorHand.cs`: the app's settings, in that one place), and RobotHost judges every command as it does the app's. It
asks for one thing pushed 30 mm. Where no thing is in a hand's reach its last line is NOTHING TO PUSH (exit 3), no pass and no fail.
With `EVERY_THING=1` it pushes every thing it can, with RESET between, and `things.json` says what came of each
(`docs/metrics.md`, section 12, "pushable things").

`python scan_correct_check.py <scan.tscan>...` does the same for corrections (CORRECT, docs/adr/0041 section 10): batches worked out
from the scan's own pieces, at rest and with the arm swinging, held to the limits in `docs/metrics.md` section 10, and a RESET that must
put every thing where its last correction set it. `--plan-only`
prints the batches without Isaac.

`python scan_add_check.py <scan.tscan>...` adds new things to the running table (ADD_THING, section 11), one of them onto another and one
while a thing falls, exchanges a shape, takes them away, resets, and holds the same limits and that of the pause.

`python scan_beside_check.py <tables> <inputs.json> <out> --live "<command>" --tables a,b` runs the live scan itself beside the bridge, on
recorded pictures at their own pace, and writes `table.txt` (figures: docs/metrics.md section 13); `<command>` starts the scan's Python, and
`inputs.json` names each table's calibration and recordings. `scan_film.py` takes the same arguments and makes one session to look at.

`second_table.sh` is a second simulated world that plays the robot and its real table (docs/adr/0041 section 8); `scan_host.sh` starts it with
`--beside twin`. `second_table_scan.py` puts its things where they truly stood and changes their masses and friction, `second_table_cameras.py`
draws what the two fixed cameras see, and `second_table_check.py` holds the live scan against it. `beside_measure.py` makes the runs of
`docs/metrics.md` section 14, which `Teleop.Eval beside-score` counts. `beside_drive_check.py` needs no Isaac: two RobotHosts with a stand-in
for each arm, and the robot's record must be the same with the copy there, without it, and with the copy killed in the middle.

## The renderer and the feeds (docs/adr/0032 decisions 2 and 3)

`renderer.py` is a second, headless Kit process beside the bridge, on cores 8–23 while the bridge has 2–5. Its log is
`~/logs/isaac/renderer.log`. It works like this:
- **The stage.** It opens the bridge's converted robot USD with the `Physics` variant at `none`, so nothing steps.
- **The scene.** It builds the scene file's surfaces, objects and lights as visuals, through `world.py`'s
  `build(physics=False)`.
- **Posing.** The bridge copies every state and world message to it (`--tap`, never blocking; drops are counted in the
  bridge's last line). Each frame it poses the robot from the newest state (`kinematics.local_motion`) and the objects from
  the newest WORLD.
- **The cameras.** It renders the scene file's cameras at 30 fps: two third-person ones and one on each wrist (ADR 0032
  amendment 3), a wrist camera as a child of its hand's prim, so it moves with the hand. JPEG encoding runs on one thread per camera, and a
  frame is dropped rather than queued when its encoder is behind.
- **The feeds.** Each camera goes out on ADR 0014's wire (`camwire.py`, `camfeed.py`) to whoever subscribed: the right wrist
  on 6003, the left wrist on 6007 (the headset's two displays), the third-person cameras on 6008 and 6009. A frame is encoded only while someone is subscribed.
- **The capture stamp.** `captureTicks` is the sensed time of the state the frame shows, on RobotHost's CLOCK_MONOTONIC.
  The image read after posing frame k shows frame k − lag. The lag is measured at start-up with a cube on the table, with
  the objects hidden; on 2026-11-02 it was 2 frames in 100% of 87 samples.

- **The 5 s report** in its log gives the frame rate, then where each frame's time went (`tap`, `pose`, `render`, `read`,
  `frame`, and `change` when the room changed; median/longest in ms) and how often Python's garbage collector ran, with its
  longest pause. The heap as it stands once the scene is built is frozen out of later collections (`--no-gc-freeze` keeps
  it in).

If the renderer fails to start, `isaac-host` says so and runs the robot without feeds. `isaac-stop` stops it with the rest.
ADR 0032 amendment 1 holds the 2026-11-02 numbers: both feeds at 29.4–29.5 fps from the PC, no incomplete frames, and
0.05 late steps a second on the bridge.

## Backdrops and recording (docs/adr/0032 decisions 4–6)

```bash
just isaac-backdrops-fetch 2000      # once: Open Images V7 validation, CC BY 2.0 only, into ~/isaacsim/backdrops/
just isaac-backdrops-status          # how many, their licences, any whose sha256 no longer matches
just isaac-record-check              # against a running isaac-host: drive, record, check one session end to end
just isaac-edit-check                # against isaac-host fr3-duo-bench 7: headset moves applied and refused (an arm, off the table)
```

- **The backdrop.** The renderer puts a random image on a mat over the table top and another on a screen beyond the table.
  The pair is `backdrops.pick(images, seed, change)`: change 0 at start-up, then one more after each recorded session.
  - Downloads are untrusted data: a JPEG of at most 20 MB, decoded and at least 256 px a side, stored under its own sha256.
  - Without images, the table is plain and there is no screen.
- **The room** (docs/adr/0037 decision 2), for a scene with an `environment` (`jetrover-bench` since 2026-11-15, which has
  no backdrops): the dome light shows a Poly Haven indoor HDRI, a 360° photograph of a real room, so what the cameras see
  beyond the table and the light on it come from one photo.

  ```bash
  just isaac-environments-fetch      # once: every indoor HDRI (CC0, ~300, 2K, ~2 GB) into ~/isaacsim/assets/hdri/
  just isaac-environments-status     # how many, their licences, the spread of their brightness, any whose sha256 no longer matches
  ```

  - The room is `environments.pick(hdris, seed, change)`, at the same changes as the backdrop: every room once before any
    comes back, turned by a random yaw.
  - The dome's intensity starts at the scene's `meanRadiance` over the room's mean luminance (the rooms' own brightness
    spans 16x). That alone left a white studio twice as bright in the image as a dim store, so the renderer then meters
    the first still camera's image and corrects the dome toward `targetBrightness`, as a camera's auto-exposure would.
    Each other camera (the wrist's) then meters its own image and keeps that gain for the session: the dome sets the
    light, each camera its own exposure.
  - After a change the renderer re-renders the pose, unrecorded, until the image holds still (5-7 frames on the 5090),
    and again after each metering step.
  - The floor is not drawn (the room's own floor shows); it still catches a falling object in the bridge.
  - Each session records `EN` and `isaac/environment.json`, the attribution of every room shown.
  - Without rooms, the dome is plain.
- **Each take's look** (docs/adr/0038 "A, appearance"), for a scene with an `appearance` section (`teleop_isaac.appearance`;
  a scene without one renders exactly as before). At every change, before the room settles:
  - every scanned object's colour (brightness, desaturation, a slight tint), through OmniPBR's albedo inputs (YCB) or two
    MaterialX nodes in front of the base colour (Poly Haven); recorded as `OA`;
  - the light: the dome's colour temperature, the metering's target, and a key light the section adds, from a drawn
    direction, strength, size and colour (`LT`);
  - every camera moved by up to a few millimetres or centimetres and turned by up to a degree or two in its own frame
    (`CJ`); `CM` records the pose each camera then has.

  A session that opens while a change is under way waits for it, so its records describe its frames.
- **Recording.** While RobotHost's control file (`~/data/sessions/fr3_duo-isaac/.active`) names a session, the renderer writes
  into it `isaac.jlog` and `isaac/<camera>.<stream>.frames`:
  - head colour (JPEG 92), depth (16-bit PNG, mm) and masks (16-bit PNG, stable ids);
  - third-person colour;
  - `isaac/backdrops.json`, the attribution of every image shown (and `isaac/environment.json`, every room's).
  RobotHost waits up to 60 s for the trailer, checks the `FS` lines and hashes `isaac/`. The renderer records only when its
  start-up render lag agreed in ≥ 99.5% of samples, and stops below 20 GB free. The records are in
  `trainer/contract/SESSION_FORMAT.md`.
- **`isaac-record-check`** drives 40 s of seeded joint-space moves with `chain-drive --as-headset`, so that RobotHost
  records them. It waits for the session to complete, then runs `verify_session.py` on the GPU machine. ADR 0032
  amendment 2 holds the 2026-11-03 numbers: 100% of frames stamped with a `QS` state, depth p99 0.5 mm, and each hand's
  point in its mask in 100% of 61 frames.
- **Cost:** about 10 GB an hour of recording.

## Recording scenarios from the headset (docs/adr/0033)

For the person recording, on the headset:

1. **Choose the scenario** with `< PREV` and `NEXT >` on the bench's left wing, behind the power button. NEXT's label
   names the chosen one.
2. **Start a take** by pressing RECORD. It turns into `STOP ● mm:ss`, with the scenario and take number. Do the scenario,
   with the robot on.
3. **Save the take** by pressing STOP. A take that went wrong can be set aside with DISCARD LAST once it is stopped. It is
   moved, never deleted.

**Where the takes go:** on the GPU machine, under `/home/andrei/data/takes/fr3_duo-isaac/<scenario>/<UTC>-take<n>/`, one
folder per take.
- Each take holds:
  - `robothost.jlog`, the robot's truth and commands;
  - `isaac.jlog`, plus `isaac/` with the four cameras' colour, depth and masks;
  - `session.json`, which names the scenario and the take;
  - `files.sha256`. A take is complete once this is written, a few seconds after STOP.
- Another account reads them once `just isaac-share-scenarios <account>` has run (default `seaqueue-cheng`). That account
  can also edit the list, `/home/andrei/data/takes/fr3_duo-isaac/scenarios.txt`:
  - one scenario per line, `name | what to do`;
  - the headset shows the new list within a few seconds.
- `just isaac-scenarios` lists what has been recorded.

**A take stops by itself** when the headset is silent for 10 s, after 30 min, or when the disk is nearly full (below
21 GB). The button's label says so.

## The render check

`just isaac-render-check` (`render_check.py`, docs/adr/0032 phase P0) measures what the cameras' design
rests on, and prints one `RESULT` line:
1. **The bridge alone** for 20 s.
2. **A separate renderer with the bridge beside it,** the two pinned to separate cores. The renderer is a
   visual-only copy of the robot, posed from joint angles about its URDF axes, with the table, the
   backdrop surfaces and the head and third-person cameras.
3. **The head camera rendered inside the bridge's physics loop.**

It exits non-zero if any number is missing, or if the separate renderer misses a criterion:
- the bridge's late steps stay at most 2× its rate alone, or 1/s;
- at least 29.5 fps;
- a render lag that is stable in at least 99.5% of frames;
- depth p99 under 3 mm;
- projection p99 under 3 px.

The bridge runs from the pushed commit. Sample frames stay on that machine, in
`~/isaacsim/render-check/latest`. ADR 0032 holds the 2026-11-02 numbers.

## What is pinned, and how

| Copy | Of | Pinned by |
|---|---|---|
| `teleop_isaac/wire.py` | RobotHost's `ArmServer/ArmServerWire.cs` | `golden/arm-server-wire-v1.json`, written by the C# tests (`just gen-arm-server-golden`) |
| `teleop_isaac/shaper.py` | Core's `JointTrajectoryShaper` (via the trainer's copy, as text) | `golden/joint-shaper-v1.json`, the trainer's golden; an Eval test holds the two equal (`just gen-trainer-golden` refreshes both) |
| `teleop_isaac/scene.py` | Core's `WorldScene` reader, and its rests (docs/adr/0037 amendment 6) | `core/Scenes/testdata/vectors.json`, `golden/scene-fr3-duo-bench.json` and `golden/scene-rests-jetrover-bench.json` (`just gen-isaac-goldens`) |
| `teleop_isaac/kinematics.py` | Core's FK | `golden/fr3-duo-fk-v1.json` (`just gen-isaac-goldens`) |
| `teleop_isaac/world.py`'s rules | RobotHost's `StaticWorld` (a placement on the rest nearest its rotation) | `tests/test_world.py`, including Core's frozen seed-1 layout |
| `teleop_isaac/camwire.py`, `camfeed.py` | ADR 0014's `CameraChunkCodec`, `CameraSubscribeCodec`, `FramePacer`, `CameraStreamer` | `golden/camera-wire-v1.json`, written by `CameraWireGoldenTests` (`just gen-camera-wire-golden`) |

`just isaac-bridge-test` runs those checks. They are plain Python and need no Isaac. Change a copy
and its original together, or the tests fail.

## What stands in for the robot

These are all bridge arguments, and the Welcome's description records them in each session's log:
- **Position drives** of 16000 Nm/rad and 250 Nm·s/rad on the arm joints (about 20 Hz tracking),
  and 2000 N/m and 100 N·s/m on the fingers. They play Franka's internal controller.
- **No gravity on the arms' own links.** The real FR3 compensates its own weight. Only the robot's
  links: the scene's movable objects feel gravity.
- **PhysX at 1 kHz on the CPU,** with 8 solver iterations and no results written back to USD. That
  setting is what makes 1 kHz affordable (docs/adr/0031 amendment).

## Made-up recordings of the table scan (docs/adr/0039 amendment 2)

`scan_set.py` turns the description of a scene into a recording of the table scan (docs/adr/0040), with the exact truth
beside it. The unchanged scan builds from it, so a change of the scan can be tried on tables and rooms nobody could record.
The cameras are fitted to our two Femto Bolts and the DaBai DCW on the arm; the amendment says how near they come, and where not.

It runs in the scan's own Python (`robot/recon/requirements.txt`: numpy, OpenCV, Open3D, Pillow), without Isaac and without a
graphics card. A scene takes 5 to 6 minutes with 8 processes and about 0.5 GB. **It needs files that are not in the
repository:** a real recording lends its times and the arm's movement.

| Variable | Folder |
|---|---|
| `DATA` | the real recordings: `rec/` and `takes/` with their index files and logs |
| `SETS` | where scenes are written, and `real/` with the index of the arm's depth pictures (without it: `--no-arm-depth`) |
| `SCAN_REAL` | only for copies of real tables: their shapes and paint (else `$SETS/assets/real`) |

### A new scene

1. **Describe it.** Metres in the robot's base frame, sizes in millimetres; a field nobody knows is refused. This is a whole one:

```json
{
 "scene": "desk-01", "set": "desk", "seed": 4711, "tags": ["example"],
 "sweep": "real-20261220", "femto_mode": "wfov_binned",
 "cameras": {"places": "1220", "move_mm": 20, "turn_deg": 1}, "errors": "1220",
 "table": {"size_m": [1.4, 0.8, 0.04], "at": [0.1, 0.0], "yaw_deg": 0, "top_z": -0.197,
           "look": {"kind": "wood", "colour": [0.6, 0.5, 0.4], "gloss": "matt"}},
 "room": {"floor_below_m": 0.75, "floor": {"kind": "speckle", "colour": [0.4, 0.4, 0.42], "gloss": "matt"}, "things": [
  {"name": "wall-east", "asset": "made/slab", "kind": "wall", "size_mm": [60, 5000, 2600], "at": [1.8, 0.0],
   "look": {"kind": "plain", "colour": [0.7, 0.7, 0.66], "gloss": "matt"}},
  {"name": "wire-1", "asset": "made/cable", "kind": "cable", "size_mm": [6], "look": {"kind": "plain", "colour": [0.1, 0.2, 0.7], "gloss": "satin"},
   "path_m": [[0.25, 0.3, -0.194], [0.3, 0.05, -0.194], [0.5, 0.02, -0.194], [0.6, 0.15, -0.194]]}]},
 "light": {"lamp": [0.4, 0.8, 1.7], "lamp_share": 0.4, "level": 0.9},
 "objects": [
  {"name": "book-1", "asset": "made/book", "size_mm": [210, 150, 24], "at": [0.36, -0.12], "yaw_deg": 20,
   "look": {"kind": "print", "colour": [0.2, 0.35, 0.6], "gloss": "satin"}},
  {"name": "cup-1", "asset": "made/cup", "size_mm": [80, 80, 95], "at": [0.36, -0.12], "yaw_deg": 0, "on": "book-1",
   "look": {"kind": "stripes", "colour": [0.8, 0.3, 0.2], "gloss": "satin"}},
  {"name": "box-1", "asset": "made/box", "size_mm": [120, 70, 50], "at": [0.4, 0.2], "yaw_deg": -30,
   "look": {"kind": "label", "colour": [0.85, 0.8, 0.7], "gloss": "matt"}}
 ]
}
```

2. **Check it.** Does anything sink, float or fall, and how near does the arm come? `make` refuses a scene that fails, and one
   in which the arm comes within 10 mm of an object.
3. **Make it.** `--thin 4` writes every fourth picture, for a try-out; `--perfect` leaves out all errors, to check the geometry.

```bash
cd robot/isaac
python scan_set.py gaps desk-01.json
python scan_set.py make desk-01.json --out "$SETS" --procs 8 --generator "$(git rev-parse --short HEAD)"
```

```
$SETS/desk/desk-01/
  rec/<time>-scan-still/    left/ right/ (color/ depth/ ir/, index files, calibration.json), joints.txt, summary.json
  rec/<time>-scan-sweep/    the same, and front/ with the arm camera's depth
  takes/<time>-take001/     robothost.jlog, camera.jlog, camera/ (the arm camera's colour)
  calib.json                where the scan is TOLD the cameras are
  truth/                    truth.json, objects/*.npz, static/*.npz, surface.npz, frames.npz: the scan never reads it
  look/                     one picture per camera, to look at
```

4. **Build the scan from it** and score it (from `robot/recon`; docs/metrics.md section 12 defines the figures; `truthcheck`
   comes with the branch `scan-general`):

```bash
S=$SETS/desk/desk-01
python -m teleop_recon build --recording $S/rec/*-scan-still --recording $S/rec/*-scan-sweep \
    --takes-root $S/takes --calib $S/calib.json --out desk-01.tscan
python -m teleop_recon.truthcheck desk-01.tscan --truth $S/truth
```

**Many ordinary tables:** `python scan_set.py mix practice-40 --count 6 --seed 40` draws six descriptions into
`scan_sets/scenes/`, `practice-40` to `practice-45`. A name without a path is looked up there. With `--evenings` every table gets
an evening of its own (below), and of six tables two are rich in print, two plain and two in between; two of them get three
cables each.

`python scan_set.py mix practice-65 --count 12 --seed 4652 --evenings --flush` draws twelve tables of which six have a stack of three flat
things that lie nearly flush, two a flush pair, six two flat letters (T, L, U) and six three cables (`scan_sets/flush.py`).

**Cables** are things of the *room*, not objects: `made/cable`, kind `cable`, with their thickness and the line `path_m` of
their middle. `scan_sets/compose.py` has `lay` (over whatever lies on the table) and `hang` (a slack cable between two points),
which return such a line.

**A new kind of thing** is a recipe in `scan_sets/shapes.py` (`MADE`: box, book, mug, bottle, tray, screwdriver, ...), which
returns closed meshes with their looks. Things that come as files need a reader in `scan_sets/scene.py` (`ASSETS`).

### What can be chosen

- **What the scan is told wrongly** (`errors`, `scan_sets/errors.py`; sizes vary by 20 %, directions come from the seed):

| Profile | Two Femtos | Arm camera's mount | Joints |
|---|---|---|---|
| `none` | 0 | 0 | 0 |
| `board` (just calibrated) | 0.3 deg, 2.5 mm | 1.5 deg, 2 mm | 0.5 deg |
| `1215` | 2.4 deg, 18 mm | 5.5 deg, 5 mm | 0.7 deg |
| `1220` | 4.1 deg, 22 mm | 5.5 deg, 5 mm | 0.7 deg |
| `1220-shift` | 4.1 deg, 22 mm | 3 deg, 15 mm | 1.0 deg |
| `evening` | drawn: 0.3 to 4.1 deg, 2.5 to 22 mm; one evening in four one of their colour cameras 4 to 15 px off | drawn: 1.5 to 5.5 deg, 2 to 38.5 mm | drawn: 0.5 to 1.0 deg |

  `real-1220` and `real-1203` are not drawn: they are those days' own errors, for the copies.
- **An evening of its own** `"evening": "drawn"`: the cameras behave a little differently from day to day (white balance, how long
  the exposure takes to settle, grain, focus, how a table bends in the depth picture, ...). The table's seed draws those numbers
  from the range our own days span (`scan_sets/evening.json`: what each does, its range, and which days set its ends), and
  `truth.json` says what was drawn. `{"blur": 1.2, "noise": {"left": 0.9}}` gives some of them itself. Without the entry the
  cameras are as on the evening they were fitted to. How far the cameras are told wrong is not part of it: that is `"errors":
  "evening"`.
- **Depth mode** `femto_mode`: `wfov_binned` (wide, the scan's default) or `nfov_unbinned` (narrow).
- **Camera places** `cameras.places`: `1203`, `1215`, `1218`, `1220` or `floor-tripods`, moved by up to `move_mm` and `turn_deg`.
- **Sweep**: `real-20261220` (a still, a sweep and its take) or `real-20261203` (three sweeps, no still).
- **Light** `light`: the lamp's place and share, `level`, `exposure_stops`, `white` (red and blue over the usual balance), `dim`
  (0 as on 18 December, 1 as on 20 December), `sheen` (soft far lights that shine on glossy things), `arm_grain`
  and `arm_soft_px` (the arm camera's pictures as grainy and as blurred as on 3 December). No light is thrown from one thing onto
  another.

### A copy of a real table

`scenes/copy-1220.json` and `copy-1203.json` name things `real/<table>/<thing>`: shapes with the reference photographs' sizes,
painted by `scan_sets/paint.py` with the colours of that day's pictures. Those are pictures of the lab, so they stay out of the
repository, and a copy can't be made without them. Make one with `--as-measured`: it says what floats by a millimetre, and goes on.
`copy-1203` does not behave like its real day yet (the amendment says how), so nothing should be tuned on it.

### Is a made-up camera like the real one?

`scan_ruler.py` measures a recording, real or made up, and compares two tables of figures (docs/metrics.md section 10):

```bash
python scan_ruler.py measure REAL --cameras CALIB.json --out real.json            # add --arm, --colour, or both
python scan_ruler.py measure $S/rec/*-scan-still --truth $S/truth --out made.json
python scan_ruler.py yardstick --out y.json real.json real2.json                  # how much two real ones differ
python scan_ruler.py compare real.json made.json --yardstick y.json --limits scan_sets/limits.json   # exit 1: a miss
```

**Before a changed camera model is trusted:** write the limits down first, fit on some recordings, and judge on others that the
fit never saw, with several seeds. It passes when it keeps as large a share of the limits as two real recordings of different
days, and nothing is over twice its limit. For tables with evenings of their own the question is the other way round: does each
real day lie inside what the drawn evenings span, and do they span no more than our days do (docs/metrics.md section 10)? **A set in use is never changed:** a table made again gets a new name (`practice-10r`).

### Where things come from

- Made by recipe (`shapes.py`): nothing to fetch.
- Poly Haven's models and textures (CC0): the twin's recipes above fetch them; `ASSETS` has no reader for them yet.
- *Google Scanned Objects* by Google Research (CC-BY 4.0): allowed for about 100 objects, none used yet. Whatever shows or scores
  one names Google Research and the licence.

Objects and pictures never go into the repository, only fetch scripts and lists of names.
