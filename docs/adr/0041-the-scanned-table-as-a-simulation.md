# 0041: The scanned table as a simulation the operator works in

## Status

Proposed, 2026-12-29; as of 2026-12-30. Built: practice in the scanned table (phase 1), the live correction
of it (the corrector in Core, new and vanished things, the live scan running beside the simulation), and beside the robot
(phase 2), which ran whole with a second simulated table as the robot and never with the robot. The live scan reads
recordings or the robot's two depth cameras (`live=robot`); the second has never run at the robot. Checked without a
headset and in the editor, never yet on a headset. Not built: the twin experiment (phase 4). Trials with throw-away code
gave the figures marked as theirs.

## In short

- The scan of the robot's table (ADR 0040) becomes a world with physics in Isaac Sim: **the copy**.
- The headset draws the scan's own meshes where the copy has them. The operator can push, knock over and grasp them.
- First product: practice in the scanned table. It needs no robot and no new message to the headset.
- Second: beside the robot. The headset sends each command to the robot and to the copy; the copy answers at once.
- The robot never depends on the copy. If the copy stops, the headset goes back to the predicted arm and says so.
- The two fixed cameras keep looking at the real table. A new Core algorithm decides which differences to correct.
- It never pulls a thing the arm touches or holds, and it ignores pictures older than what the operator just did.
- A person comes first: a hand, the arm and RESET never wait for a correction. In practice what a person changed stays.
- An experiment with two simulated worlds decides how things are corrected, and shows from which delay it pays.
- Seven points at the end need the user's decision.

**Words.** *The copy*: the simulated table with the simulated arm. *The real table*, *the robot*: those in the lab.
*Thing*: a part of the scan that can move (kind `object`). *Report*: what the live scan says after one pair of pictures.
*The copy's host*, *the robot's host*: the two RobotHost processes. *Command delay*: how much later the robot does what
the operator commands than the copy does. *Starting value*: a number we chose, to be changed by measurements.

## Context

**What fails today.** The headset draws a still scan. The arm passes through it, a pushed cup stays where it was, and a
lifted block stays on the table. The predictors cannot repair that. They predict the arm from its joints and commands
(ADR 0025), and none of them sees an object. So none can say that a cup will be pushed or that a grasp will slip. The
operator learns it from the delayed video. One measured hop had round trips of 83 ms (median) and 312 ms (90th
percentile; ADR 0035, Context).

**What is known of the real table.** The robot reports only its own body (ADR 0018). The things' places come from the
scan, once. With this ADR they also come from a live scan, aimed at two reports a second or more. How well and how fast
it finds a known thing (trial B, 2026-12-29: twelve simulated tables after moves, 25 things that had changed):

- All 4 things taken away were noticed. Of the 21 others 6 were placed right (median 4.7 mm and 0.6 degrees) and 2 at
  the right place but the wrong way round. 4 were wrong by 12 to 23 mm, 5 were called `unsure`, and 4 that had been
  turned end for end were still called `there`.
- In 4946 pairs of pictures of untouched tables nothing was said to have moved. Some of them were used to set the rules.
- The finder alone placed 12 of the 21 right. The loop around it loses half of them, and that is repaired next.

**What a scan gives physics** (165 things in 23 scans, counted 2026-12-29):

- 137 of 165 meshes are closed. There is no mass and no friction anywhere.
- One convex hull is right for a box (volume ratio 1.00), and wrong for hollow things (0.21), dishes (0.26) and things
  made of several solids (0.64).
- Things on the table lie between 8 mm under and 3 mm over its plane (median 0). Stacked things overlap by 1.5 to 2.9 mm
  on real scans, neighbours by up to 30 mm on simulated ones. `stands_on` was wrong for 1 of 13.
- On unseen simulated tables 15 of 39 things have every edge within 3 mm, 27 of 39 within 20 mm. Two are missing.

The idea is known as model-mediated teleoperation: the operator works on a local model, and the delayed truth corrects
it. "Sources" keeps what the papers show apart from what we infer.

## Decision

### 1. The scan file is the scene

- Isaac's bridge, RobotHost and the headset load the same `.tscan` file (`docs/recon-scan-format.md`).
- **Identity is its sha256.** The bridge announces it (WORLD_INFO), and it stands in the world status `0x87` and in the
  offered scan `0x8F`. A side that sees another number does not show the copy.
- **Physics stands in the scan's manifest,** so no second file can disagree. A block `physics` holds its version, the
  table's plane and outline, and the default friction. For each thing, `part_meta[name].physics` holds: movable or not,
  mass and its origin, centre of mass, friction, what it stands on, collision pieces, and the `start` offset.
- The binary format stays version 1. Core keeps the manifest as a string, and its reader skips keys it doesn't know.
- The scan's build writes the blocks as its last step. A new tool adds them to older scans, as a new file with a new
  sha. A scan without them is refused as a world, with a text that says which command to run.
- **One odd thing never costs the whole table.** A thing that gives no usable piece (a sheet of paper, a sliver, a
  mesh with a fault) gets its box, at least 2 mm thick, and its notes say so. The bridge's reader stays strict.
- **The collision pieces are stored, not computed at loading:** boxes or convex hulls in the thing's own frame. Cutting
  a mesh takes time and may differ between versions. Isaac, the overlap check and the tests must see the same shapes.
- **A thing's own frame:** the origin is the middle of the part's bounding box in the file's table, the axes are
  those of `base_link`. So "at that point, not turned" means "as scanned". One new helper, in C# and in Python with a
  shared test vector, turns the live scan's "as scanned to now" into such a pose and back. It needs no JSON, because the
  box is in the binary table.
- **The `start` offset:** a body may start up to 2 mm from its scanned place. The offset is taken out of the reported
  pose, so an untouched thing is drawn exactly as scanned. Where 2 mm are not enough, the collision piece gets smaller,
  never the drawn mesh.

**The pieces decide whether a table stands still** (2026-12-29: 3 lab days and 19 simulated tables, 5 s untouched, 1 ms
steps; "still" = within 2 mm and 1 degree of the start; the first three rows are trial A1's):

| how the things become bodies | all 165 | lab days | stacked | simulated |
|---|---|---|---|---|
| PhysX cuts every mesh itself, nothing moved | 84 (51 %) | 9 of 19 | 2 of 23 | 75 of 146 |
| our own pieces, fitted to the kind of shape | 97 (59 %) | 10 of 19 | 10 of 23 | 87 of 146 |
| the same, *parted* before the start | 155 (94 %) | 19 of 19 | 19 of 23 | 136 of 146 |
| what the build now writes, *prop* where a thing would tip | **163 (99 %)** | **19 of 19** | 23 of 23 | 144 of 146 |

We take the last row (`robot/recon/teleop_recon/physics.py`, commit 39cf95db). *Fitted*: a box, slices of a turned body,
wedges of a ring or dish; any other mesh is cut by planes into at most 24 convex pieces. The trial cut those with CoACD,
which follows the mesh more closely (95 % of the surface within 2.8 mm, ours 4.0 mm; medians of 37 things), but the
scan's build then needs one more tool. *Parted*: every foot is cut flat on what it stands on, nothing is inside anything
else, and the drawn thing moves by at most 1.5 mm. *Prop*: a wider foot that is not drawn (11 of the 165 things), and
where that is not enough, the centre of mass is moved over the foot (one of them, by 2.5 mm). The two that still move
turn against each other by 7 degrees; the scan had them 23.5 mm inside each other. PhysX's sleeping hides that, so the
last row was counted with no body allowed to sleep. Friction from 0.3 to 0.9 and other solver settings changed next to
nothing.

**On tables nobody had looked at** (made-up, each set opened once) the bridge took all but one of 20 tables; that one has
since been repaired (slices 0.13 mm thin are no longer written). 73 of 76 things stood still in the first set (the other three
shifted 2.1 to 4.1 mm, none fell), 88 of 89 in the second. The one that fell is a wrong shape of the scan: a thin upright
slice inside a second thing.

### 2. Ids

- A thing's id is one byte, as today: its part's place in the file's table, counted from 1. A scan whose things come
  later than place 199 is refused.
- Ids 200 to 254 are for things that appear later, given in order and never used twice in a session.
- Today's limit of 32 things stays, those that appear later included; the largest scan so far has 13.
- Part names are for people. They change from scan to scan and never identify a thing over time. Within one file a name
  does point to one place, and so the host can read the reports.

### 3. Isaac loads the scan as its world

- The bridge (`robot/isaac/teleop_isaac/jetrover_bridge.py`) gets `--scan <file>` beside `--scene <file>`. The bench
  scene of the safety datasets (ADR 0038) stays as it is.
- The stage's frame stays `base_link`. **Gravity points along the table's normal** (`scores.support` in the manifest),
  not along -z. On the lab's days the table leans by 1.5 to 1.9 degrees, enough to make round things roll.
- **Fixed:** the table as a slab cut to its outline, the floor, and tall fixed parts (`obstacle`) as boxes.
- **Movable:** every `object` not marked fixed. Mass is closed volume times an assumed density. Friction has defaults.
- **Drawn but not solid** at first: cables, tripods, surroundings. Half of the cables' length is assumed, and a stiff
  cable would be worse than none.
- **The arm starts** in the pose in which the scan's still picture was taken (`check_points` in the manifest). The real
  arm stood there, so nothing is in its way.
- **RESET** puts every thing at its **home** (section 10) in one physics step, all speeds zero: **back to the real table as it
  is best known**. Without a live scan every home is the thing's place in the scan. The arm stays where it is. In practice RESET
  is also taken while motion is on, because practising means doing the same thing again and again. It is refused, with the
  reason, while a finger touches a thing, and when a home is where the arm stands. On the bridge's wire it is PLACE of object 0
  with the cause RESET, answered by one PLACED of object 0. The first world after it has everything there, 4 to 20 ms after
  the request.
- The only layout is the scan. NEW LAYOUT is refused with a text.
- **Things that overlap are parted slowly:** no body is pushed apart faster than 0.1 m/s. Without that limit a ring exactly as
  wide inside as the can it stood round (30 mm) was thrown into a spin (up to 99 rad/s). With it the ring turns 0.1 to 0.5
  degrees in all.

**What the arm can do with it.** Trial A2: 38 attempts on six tables with the twin's own arm and gripper, in Isaac only.

| task | worked | what else happened |
|---|---|---|
| push by about 50 mm | 15 of 15 | three things that stood on a stack fell off it |
| knock over | 6 of 9 | two slid instead, by 84 and 121 mm; one had fallen over before the arm came |
| grasp, lift, put back | 13 of 14 | lifted 89 to 97 mm, no slip while held; the 14th is that same fallen thing |

- **Every thing must also stand alone.** One thing stood only because its neighbours held it. Without them it fell over
  at its own place. So each thing is tested alone when the blocks are made, and gets a wider foot if it falls.
- **A wrong guess of mass or friction does little on the table.** With a quarter or four times the mass, or a friction
  of 0.3 or 0.9 in place of 0.55, a pushed thing ended at most 7 mm elsewhere. But friction decides whether a thing at
  the limit slides or tips over.
- **A fall from a stack can't be foretold.** The same attempt, repeated with nothing changed, ended up to 35 mm
  elsewhere when a thing was pushed off a stack, and up to 116 mm when it was knocked over on one. One box that only
  slid on the table ended up to 16 mm elsewhere after a new start of Isaac; the cause is not known. No better guess
  helps there. Only the scan that keeps running can say where such a thing lies.
- **Known flaw:** a finger can sink into a thin, light thing. It was 4 mm inside the standing letter T while the T
  tipped over. Not repaired yet.
- **Time:** with a scan, PhysX steps on the bridge's own thread. A step of 1 ms takes 0.35 to 0.45 ms on average (single
  ones up to 7 ms, and it catches up), so **one core of its own is enough**. With other programs on all 32 cores of the
  machine it ran at 0.92 of real time; with Isaac's own worker threads that was 0.53 to 0.69, and pushes failed. At 0.92
  the operator sees everything in the simulation, the arm too, move 8 % slower and answer up to 50 ms later. What is
  more than 50 ms behind is given up, so the delay doesn't grow, and the poses still come 50 times a second.
- One run had lost 250 ms with nothing else on the machine. While a push kept the things awake, PhysX also reported
  their contacts with the table, about 95 pairs, and reading them in Python took 0.4 ms of each step. Now only the arm's
  links ask for the report. The bridge writes in its log when it falls behind, and whether it computed or waited.
- A scan is read and built in 0.1 to 0.4 s, and the first world comes 5 to 9 s after the bridge's start.

### 4. RobotHost serves it

- RobotHost gets `--scan <file>` in place of `--scene`. Core's decoder reads the file, and the host reads the manifest
  with .NET's JSON. Core stays without JSON.
- World frames `0x86`, status `0x87` and the scan port stay as they are. **Practice alone needs no change on the wire.**
  A world frame carries no flags. So RobotHost sends a thing that is switched off 5 m under the table, where every headset takes
  it for parked, and records it there. The corrector gets the simulation's own report, with the flag and the old pose.
- With a live scan it also takes `--live-reports <file | unix:socket>`, `--corrector at-rest`, `--command-delay-ms` (500) and
  `--own-changes` (section 10). Then the headset also gets `0x94`, `0x97` and `0x98` (section 12), and the bridge's wire CORRECT and CORRECTED.
- The PC relay for a headset at home must also pass the scan port, 6006. Its default ports leave it out.

### 5. The headset moves the scan's own parts

- Each part of a scan already is its own object with its own mesh and material. A new component in `unity/Teleop.Bridge`
  places it from the world frames, only while the sha in `0x87` is the loaded scan's. No new mesh, no extra draw call.
- **The practice objects fixed at build time** (from `core/Scenes/jetrover-bench.json`) need no removal:
  `SerialChainWorldTwin` hides them when the host's scene is another one. They stay for the bench scene.
- **Four effects in `ReconScene.shader` are computed in world space** and would be wrong on a moving part: the hatching
  of completed surfaces (it would swim), the box outside which the bench is not drawn, the ghosts' ceiling and rim, and
  the boxes kept clear round the controls. Each moves into the part's own space or is off for a moved part.
- When frames stop, today's objects keep their last place and nothing says so. In this mode the headset says "simulation
  stopped" after 0.5 s (starting value).
- **A part counts as moved from 2 mm or 1 degree on.** Below that it is drawn exactly as scanned. A moved part is never
  cut away: beside a button or the scene card it is drawn faint instead.
- **RESET is the button that says NEW LAYOUT with the bench scene.** While a scan is the world it says RESET, and under it
  "back to the real table".
- **Before the start, the headset marks what the arm can push:** a small teal mark over each such thing, and "SIMULATION: 5/14
  IN REACH". The marks go when the robot is on. A thing more than 15 mm from its scanned place has none, and then no count is
  said. `ScanReach` (`Teleop.RobotArm`) answers, once for each scan on a worker thread, from the arm's limits,
  collision model and sag, the lowest wrist the app allows, and a push of 30 mm. It agrees with the plans of the chain test on
  305 of 306 things of 39 tables, but it was fitted on those same tables. On the PC a table takes at most 0.5 s; on the headset
  it is not measured.
- **A thing taken up is not gone.** When the live scan says that a thing is `gone` (section 10), the thing leaves the simulation:
  nothing collides with it and no hand takes it. The headset goes on drawing it faintly (30 % of its pixels) where it last
  stood, with "taken up" over it, until it is in the simulation again or 10 s have passed. No message was added for this. If the
  live scan gives it up and finds it later under a new number, the headset cannot know that both are the same, and the faint one
  stays its 10 s.
- **In practice, things can also be moved by hand.** EDIT OBJECTS (`0x85`) does that for the bench's objects today. For
  a scanned thing the see-through copy in the hand is the part's own mesh. The thing is set down where it is put: on
  the table, or on top of what already stands there. The simulator alone decides the height, because it alone knows
  the bodies that stand there now, and whether one thing stays on another is left to the physics. An arm in the way is
  still refused. Built so: the lowest free height from the table up, worked out in 2 to 7 ms on the lab's machine. A thing
  that was added while running (section 11) can't be moved by hand yet. An
  open thing that the physics has as one closed hull therefore carries on its rim what is let go over it. Beside the
  robot all this is off: there only the arm moves things.
- A thing is taken where the ray meets its own box, turned as it lies, plus 5 mm. The bench's objects have a sphere for
  that, and a book's sphere would cover the toy beside it. The table, the wires and the room can't be taken, and the
  robot's motion must be off. The copy in the hand floats upright at the height where the thing was taken. The solid
  thing moves when the simulation has answered. When it refuses, or gives no answer, the thing stays, and the SIMULATION
  label says why for 3 s; the same for a refused RESET.

### 6. One clock and one moment for arm and things

- The copy's poses are stamped on the clock of the copy's host; the bridge shares it, on the same machine. The headset
  converts them with the `ClockSync` of its link to that host. Today it only puts world frames in order.
- **Arm and things are drawn from the same physics step.** Today the simulated arm reports as the real servos do: six
  reads of 3.5 ms, published at the end of the cycle, sent every 20 ms. Things are stamped at the step itself. A held
  thing would run 20 to 40 ms ahead of the jaws, 4 to 8 mm at 0.2 m/s.
- So in this mode the bridge reports the physics' own joint angles (new flag `--feedback physics`). How the servos
  follow commands stays emulated (ADR 0034), and the wire doesn't change.
- At first the newest complete pair of arm and things is drawn. Drawing between two pairs costs about 20 ms. It comes
  behind a setting and is measured before it becomes the default.

### 7. The solid arm is the copy's arm

- What touches and holds things must be drawn where the physics had it. So in this mode the solid arm is the copy's
  reported arm, not the learned joint predictor's (ADR 0025), which stays the default everywhere else.
- **The copy is the prediction here:** it has the robot's fitted servos and hears the commands at once.
- Beside the real robot, a faint arm shows the robot's newest reported pose. The gap between the two arms is the delay.
- **Practice from home:** the copy in the lab answers one round trip later, and its arm with it. Today's third arm,
  which shows the command, still follows the hand at once. The predictor's arm stays one setting away
  (`ScanWorldUsesPredictor`). It hides the delay, but it reaches a thing before the thing moves (open question 2).
  The faint measured arm of today is hidden in practice: it would stand exactly where the solid one does.
- The experiment scores the copy's arm against the learned predictor, from logs, with `joint_prediction_error_deg`.

### 8. Beside the robot, the headset sends every command twice

```
 headset ── commands, short way ───> copy's host <── poses, joints ──> Isaac: the copy
    │                                     ^
    │                                     └── reports + robot's joints ── live scan <── two fixed cameras
    └────── commands, delayed way ──> robot's host ──> robot
```

- Both hosts get the same bytes, sequence number and capture time. Each link has its own `ClockSync`, keep-alive and
  disturbance settings. `CommandFan` gives each command to the robot's link first, then to the copy's, and swallows what
  the copy's throws.
- **The robot never depends on the copy.** No command to the robot passes through it, and nothing it says changes one.
  If it stops, the headset goes back to the predicted arm and says so. The things stay where the simulation last had them.
- **The robot's state wins.** When the robot is off, stopped or in fault, the headset stops commanding the copy
  too and shows the robot's reason. A robot that refused OFF still holds its arm: the copy stays, and the label says why.
- The mode is offered only after the copy's arm stands at the robot's joints, which come with the reports. If the real arm later
  stands elsewhere, or isn't measured, the label says so (section 12).
- **The copy hides the delay between itself and the robot, and no more.** In the lab it stands beside the operator and
  the delay to the robot is emulated. From home, a copy on the lab's machine is as far away as the robot and hides
  nothing. Only a copy at home would. It would need no renderer there, but that is not tried (open question 1).

### 9. The live scan reports, the copy's host decides

The live scan only says what it measures. One report holds:

- the scan's sha256, a counter, and the age of each camera's picture;
- **the picture's time** on the robot's clock and on its own machine's clock, and the robot's joints at that time;
- **every thing, every time**, by its part name: `there`, `moved`, `gone`, `hidden` or `unsure`; the pose "as scanned to
  now" with one-sigma errors (empty when not seen); the free axis of a round thing, about which its turn cannot be seen;
  how much of it was seen; whether it still moves;
- `other_poses` of a thing: all poses that fit equally well when nobody can see which end is which;
- **new things**: an id, up to 500 points, a rough hull at once, later a finished scan file with one part. `could_be`
  names the missing known things it could be. A finished new thing moves to the end of the things, in one report, and
  keeps its id. One that is moved keeps its id too: `unsure` while it is looked for, then its new points and the move there;
- whether a person or a hand is over the table, and where.

It runs on the copy's machine, so its clock is the clock of the copy's host. It already follows the robot's clock, to
take the arm out of the pictures. So the copy's host needs no clock sync with the robot. The live scan holds the one
slot of the robot's observer port; Watch (ADR 0040) uses that slot today, so the two cannot run together.

One command starts all three (`just isaac-scan-host <scan> live=recording|robot`, docs/scan-sim-practice.md): the simulation, RobotHost and
the live scan, whose pictures come from two recordings of the table (`robot/isaac/scan_live_beside.py`) or from the robot's two
fixed cameras (`robot/isaac/scan_live_cameras.py`, ADR 0040 amendment 21). If the live scan ends by itself, the simulation goes on and
the headset says so (section 12); if the simulation or RobotHost ends, the live scan is stopped. This ran with recordings,
and with a program in the cameras' place; never at the robot.

Reports arrive as JSON lines over a local socket, pinned by a golden file that both languages read. When a network is
emulated, they pass the same delay as everything else from the robot's side: the cameras stand there.

**Deciding is a pure algorithm in Core.** It is a new question, so it has a contract of its own, `ISceneCorrector`
(`Teleop.Core.Contracts`: no I/O, no clock, no allocation per call), and a folder, `Correction/`. It hears the copy's things
(pose, touched, held, at rest, what each stands on), the reports with their times on the copy's host's clock, that the arm
moved, that a finished shape came, what became of each decision, and RESET. It answers with corrections: place, take away,
bring back, add, let go or mark; those with one batch number are carried out in one physics step.

- A table `SceneCorrectors` in `Registry/Registries.cs`: `none`; `snap` (every report at once, the baseline that shows what goes
  wrong); `at-rest` (section 10). Each has unit tests, an allocation test and a benchmark row, and `verify` runs it twice.
- RobotHost turns the JSON lines into these structs and carries out the decisions.
- Placing while the arm drives is otherwise refused (`Busy`). A correction has its own message, CORRECT, which is allowed
  while driving and places several things in one step.

### 10. The rules of a correction (`at-rest`)

**A person comes first.** A correction never makes a hand's move, the arm's push or RESET wait, and none of them fails as
"busy" because of one; the correction waits. The host sends a hand's move at once, the bridge carries out what it gets in order,
and the later move wins. RESET drops every decision and correction under way. A thing held in the hand is not taken out of it:
its correction comes after it is let go. Reason: the operator cannot see why a button does nothing, and a correction can be made
again.

**A late picture must not drag a thing back** to where it was before the operator moved it. One condition prevents that:

> **A report counts for a thing only if its picture was taken later than the copy's last change of this thing (moved,
> touched, held, let go) + the command delay + a margin of 0.2 s.**

- Both sides are then at rest after the same commands. An upper bound of the command delay is enough: a setting, 500 ms.
  The headset knows the true round trip and can send it later.
- **While a thing is touched or held,** the change that counts is the *beginning* of the touch, or of the lift if that came
  later. Otherwise its last change would always be "now" and a failed grasp could not be noticed. Such a report never pulls the
  thing.
- Correcting a thing in motion would need the robot to say which command it had carried out at the picture's time. No message
  carries that, and this version doesn't try.

**Homes, and what RESET does.** Every thing has a home, the last known place of the real one: at first its place in the scan.
A correction that was carried out moves the home there; a move by the arm or a hand never does. RESET goes back to the homes: a
thing taken away stays away, a new one stays. (Before, RESET went back to the scan, and the live scan then set everything again
a second later.) The bridge and the corrector each keep the homes. After a thing was taken away, what stood on it has its home
in the air until a report places it.

**What a person changed stays** (`--own-changes keep-until-real-moves`, the default). What a person changed by arm or hand, and
what that knocked on, stays until RESET or until the real thing is seen away from its last known real place, or gone (`unsure`
and `hidden` change nothing). Reason: in practice the real table never makes the same move, so setting it back would undo the
practice every few seconds; before this rule that happened 1.2 to 1.4 s after a push or a move. With
`--own-changes set-back-to-real`, for running beside the robot, the robot makes the same moves, so what differs is an error of
the simulation and is set right once the arm has left. "Knocked on" is judged by distance and time (within 0.4 m and 1 s of a
thing a person moved), because the corrector hears no contacts between things. A recorded session says which setting held.
**This is the default, not a law** (open question 7).

What else happens depends on the thing in the copy (all numbers are starting values):

- **Free and at rest:** corrected when two reports in a row agree, neither says it moves, and the difference is above the dead
  zone: the larger of 3 sigma and 3 mm / 2 degrees. A small difference of a thing that a report has already placed needs five
  reports. At most one correction of a thing in 0.5 s. A thing that settled within 4 mm and 4 degrees of the reported pose is
  left as it is.
- **Touched or moving:** nothing. A difference above 20 mm for 2 s is marked; the headset does not draw the mark yet.
- **Held** (only `set-back-to-real`): never pulled in the hand. If the real thing is seen lying still while the copy lifts it,
  the real grasp failed: the copy lets go and the thing goes where it is seen. Letting go is decided but not yet carried out.
  If the robot holds what the copy lost, nothing is put into the jaws (open question 3).
- **`gone`** in three reports over at least 1 s: the thing is switched off (section 5), once nothing stands on it. It comes back
  if it is seen. The live scan says `gone` only after it has looked for the thing (below).
- **`hidden` or `unsure`:** nothing.
- **A person or a hand over the table:** nothing is corrected at all.
- **New:** added at rest when for 3 s no report said it could be a known one that is missing, and half of the reports of that
  time showed it. **Rather late than a thing nobody put there.** A rule that adds it after 8 s all the same is built
  (`ClaimedNewWaitSeconds`) and off: over 24 recorded made-up tables it brought new things right from 7 to 8 and missing from 2
  to 1, but things that aren't there from 5 to 13. Finished parts of new things don't work in the live scan yet, so the first
  version shows the hull. An added thing that the reports no longer name is taken away after three reports over 1 s.

**A refused or failed change is not asked again** until a later report says something new about that thing, or another thing
near it was set or moved. Exceptions: what the arm was in the way of is asked once more after the arm has moved, "busy" after a
pause that grows from 0.5 s to 8 s, and a new thing whose file was not built yet when the file comes. (Before, one run asked 75
times for each new thing.)

**A moved thing stays in the copy until it is found** (2026-12-31). Before, the live scan said `gone` as soon as it saw through a
thing's old place, and only then looked for the new one. So a thing that was knocked over, pushed or moved by hand was out of the
copy until it was found, and the operator could drive through something that was really there. In six
runs of one story (a driven arm and a person at a simulated table) 13 of 30 moved things were out of the copy for more than 0.5 s,
for up to 14 s, and one of them for good. Now:

- **A thing whose old place is empty is `unsure`,** and so stays where the copy has it, while something says that it may only stand
  elsewhere: new surface that fewer than two searches have looked at since it stands still, or the simulation, if one feeds its places
  back (`--starts`): it carries the thing, or has it where no camera can see now.
- **It is `gone` at once** when nothing says so. Any new surface holds that back for 1.8 s, one with at least a quarter of the thing's
  pixels until two searches have looked at it in vain, and nothing for more than 8 s after the thing went missing or the simulation
  last carried it. The simulation can only keep a thing `unsure`, never make it `there` or `moved`.
- After a search in vain the next one comes 0.4 s later if there is something it hasn't seen, not after 1 to 8 s.
- **A new thing** (section 11) that is moved keeps its number. It is `unsure` until something of its shape has come to rest; then one
  correction puts it there. It leaves the list 1.5 s after the last moment at which something could still be it, and after 12 s in any
  case; while a person is at the table it waits. What is put down after that, or has another shape, is another thing.
- **A missing thing is not found in a new one.** A place for it that lies in a new thing (more than 35 % of that one would be inside
  it) is refused, if the new thing already stood there a second before the missing one was last seen in its place; the search then counts
  as one in vain. Standing on a new thing or against it is no reason to refuse. A thing that only made a step isn't refused: the strip of
  it that shows beside its old place may have been listed as new.
- **One look takes nothing off the list.** While a known thing's place rests on one look only, what is measured where it is drawn says
  nothing against a new thing at the same spot, also when it is seen through or hidden there: the new one stays in the list, as `unsure`
  while most of what is seen of it is there, under its number, until a second look decides.
- **The price:** a thing that was really taken away stays in the copy longer than before: by up to 1.8 s if anything new stands on the
  table, by up to 8 s if that may be the thing and never comes to rest, or if the copy has the thing where the arm hides the place, and
  as long as the copy carries it. A new thing leaves about 1.5 s later, and up to 12 s later while something of its size moves or is in
  the gripper, or the arm hides a place nearby.
- **Measured** in three runs of that story with this change (seeds 1 to 3): 1 of 14 moved things was out of the copy for more than
  0.5 s (0.67 s), nothing stood there twice, and the thing that was taken away left the copy 3.7 to 5.3 s after it left the table (in
  the six runs before: 2.4 to 3.4 s, once 13.5 s). On the recorded pictures of one of those six, `gone` came 5.0 s later than before.
- **Why the two rules about new things:** three runs without them lost 1 of 15 moved things, for good. One look had found a missing
  block in a new thing of about its size, and the new thing left the list. With that false find forced on the recorded pictures of two
  runs, the new thing now stays in the list.
- **A thing that is found in the air has no place** (2026-12-31). A place more than 25 mm over the table counts only if the thing stands
  on something: lowered onto the table it would be hidden in that. If the cameras see through it there, somebody is carrying it, so it
  is searched again and doesn't count as searched in vain. Reason: a block in the gripper was placed in the air, and was `unsure` from
  the moment it was set down. A second look that finds it more than 12 mm higher or lower than the first doesn't confirm a place either,
  however unsure the looks are of its turn: it was on its way down,
  and is looked at again without the longer wait after a wrong place.
- **A wrong place is let go.** Where a thing was placed, the pixels that never had a depth of it count as well: measured more than 25 mm
  behind it they say that it isn't there, measured on it that it is. Reason: a place where the thing never was has hardly any other
  pixels, so nothing said that it was empty. Where the scan has the thing they don't count: a thing that depth can't see would be `gone`.
- **An unsure thing that is seen in its place holds nothing back.** If at least 70 % of what is measured where it stands fits it, a new
  thing elsewhere isn't marked as possibly that one (`could_be`). Only what lies right beside it is, because it may be a strip of the
  thing itself after a small step. Reason: a thing can stay `unsure` for long, and RobotHost doesn't add what may be a known one.
- **One stray pixel is no part of a new thing.** What lies over a gap of more than 30 mm in height within a group is dropped when it is
  less than 2 % of the points or lies mostly beside the arm's pixels. Reason: a single pixel of the arm made a pushed thing of 78 mm
  come back 320 mm tall and under another number: the one moved thing that was out of the copy for 0.67 s. A tall thing whose middle is
  hidden keeps its top.
- **A much too large outline is replaced.** When as much of a new thing is seen as before and its hull is more than 1.4 times smaller, the
  later outline takes the place of the earlier one, under the same number. Before, only a better seen one did.
- **A look without a steady reading is no look** (2027-01-01). A place that one look found is given up after two more looks in vain. A look
  counts only if at least 30 % of what the cameras can see there of the thing has a reading that the picture before had too. Otherwise it
  says nothing for the place and nothing against it, and the thing is looked for again. Reason: a block that had been brought back and
  stood free was told `gone`, once for good: the pictures came so far apart that the search was given none of their readings. The operator
  would have seen it vanish from the copy.
- **A camera's picture before confirms the next one, however slowly they come.** Before, two readings more than 1 s apart never
  confirmed each other. With slower pictures no place was ever seen empty, and no new thing ever came. Now both are told, only later.
  The longer a picture takes, the more can have been moved and put back in between unseen.
- **With slow pictures a missing thing is looked for first.** One search goes with each picture. Things that seemed to have made a small
  step kept taking the turns, and a block that stood free again was told `gone` before its second look. With pictures more than 1 s
  apart a missing thing now goes before those.
- **A new thing that one picture lacks doesn't start again.** With pictures more than 1 s apart it may be missing for 2.5 times the time
  between them, not for 1 s: the picture after the one without it isn't confirmed either. Only a test needs this; it changed nothing in
  the recorded pictures below.
- **A thing isn't `gone` while something new stands where the simulation has it.** That may well be the thing itself. Reason: in one
  recording the time for the search was over before it had found a block that stood in plain view, and the block was out of the copy for 6 s.
- **A side of a known thing that the scan never saw is no new thing.** What stood in front of a known thing when the table was scanned hid
  a side of it, and the scan's shape ends too early there. When the front one was taken away between two pictures, that side was told as a
  new thing and stayed in the copy. Now new surface within 15 mm of a known thing that stands belongs to that thing, if more than half of
  it lies where the scan saw something nearer and no camera has seen deeper in two pictures running.
- **Figures** (simulated runs of one story; not in `results/`, so not citable). Six runs with the rules of 2026-12-31 (seeds 1 to 3, then
  the new seeds 4 to 6): every new thing came into the copy, 5.0 to 12.7 s after it was put down, and was 77 to 78 mm high after its push
  (really 81). In the three runs before, one never came and one grew to 321 mm. With seeds 2 and 4 a block that stood free was told `gone`
  and left the copy, which led to the rules of 2027-01-01. With those:
  - **Three new runs, seeds 7 to 9, each once:** at the end everything stands in the copy in its place, and nothing that stood was ever out
    of it. The new thing came after 5.4 to 7.1 s and was 77 to 78 mm high, the one that was taken left after 2.3 to 2.8 s.
  - **Seed 7 again with slow pictures** (1.2 to 3.8 s apart): right as well, only later. The new thing came after 12.9 s, the one that
    was taken left after 16.2 s.
  - **The recorded pictures of fifteen runs,** replayed, one of them also with the picture times of a slower run: all 16 replays
    right, every thing at most 9 mm from its place.
  - **Six of those runs thinned on purpose,** each to two speeds, with a picture every 1.6 to 3.4 s (median): in none of the twelve
    replays did a thing that stands leave the copy for more than 0.5 s, or a thing come into it that was never on the table. Six end
    right; there two pictures were never more than 6.2 s apart. The thing that was taken left after 9 to 20 s, and the new one came after
    8 to 32 s. In the other six the longest waits for a picture were 9 to 20 s, and at the end the copy is wrong in two or three things:
    the one that was taken still stands in it, a block that was moved by 13 cm stands at its old place, marked as not known, and the new
    thing came 12 to 56 s after it stood, or is still where it was before its push, 46 mm off.
- **Still open.**
  - Beside the arm a new thing can be missing from the list for 1 to 1.8 s (in one replay, before this change too). By the code, one
    that was pushed can be listed at both places for up to 1.5 s, or up to 12 s while the arm hides one of them. No run showed that.
  - With slow pictures it can take up to a minute until a new thing is in the copy: 56 s in one replay, with up to 20 s between two
    pictures.
  - With pictures more than 2 s apart a step of 2 cm stays `unsure`, if the cameras can't see the old place empty. A new thing that is
    pushed, and that one picture then lacks, leaves the list for three pictures and comes back under a new number (both seen in tests).
  - A thin new thing within 15 mm of a known one, where no camera ever saw the place empty, is taken for a side of that one.
  - None of this has run with a headset or at the robot.

How a correction is carried out:

- **In two steps.** The body is put right at once, so the physics is right. The picture eases from the old place to the new one
  through one of Core's reconcilers (today the time-budgeted blend), one instance for each thing, so the ease is an experiment
  axis we already have. Only corrections are smoothed, never ordinary motion. The thing pulses.
- **The headset learns of it by a counter for each thing,** in the message tag `0x94`. It names the world frame from which the
  counter holds, goes out before that frame and is repeated.
- **Seating.** The bridge has the pieces, so it moves the reported pose along the table's normal, by at most 8 mm, until the
  thing neither overlaps nor hovers (3 mm at first; right reports on 24 recorded tables were up to 7.6 mm off in height). It
  refuses when nothing is under it, it would tip, or it would be more than 2 mm inside something.
- **Stacks** are one batch, from the bottom up, in one physics step: all or nothing, with the thing that stopped it named. A
  thing on a corrected one that has no report of its own is carried along; one that a person put there goes along and keeps its
  home. On a lab table 22 of 22 batches went through, at rest and with the arm swinging; the physics loop waits at most 22 ms
  for the check.
- A round thing keeps the copy's own turn about its free axis. Of several poses that fit equally well (`other_poses`), the one
  nearest to the copy's own is taken.
- **The copy's arm is not corrected.** If the experiment shows that this matters, its joint targets get an offset, in an
  amendment.

### 11. New and vanished things while the simulation runs

**It works without a restart.** A trial (A4, 2026-12-29, one repeat of each, 12 bodies) added, removed and reshaped bodies in
the running physics. Stop, rebuild and restore paused 250 ms; adding between two steps paused 4 to 40 ms. It found a trap: when
PhysX reads in an added body it puts *every other* rigid body back to its written start pose.

- **Add.** The thing is built on a stage of its own and copied in between two physics steps. **The cure for the trap is part of
  this decision:** read the poses and speeds of all bodies, copy the new one in, let PhysX take the change, write them back. The
  list of bodies is made from the stage, never kept by hand. Five one-piece hulls added on six real recordings stood within
  0.78 mm and the others moved 0.04 mm at most. It is not tried on a full, stacked table; if it fails there, bodies are made
  before the start and filled while switched off (not built).
- **The pause.** The simulation stood still for 19 to 42 ms for one piece and 112 to 123 ms for 32. Now the file is read and the
  body built a little in each turn of the loop (about 2 ms, or one piece). The longest turn, over 4 repeats on each of 2 tables
  on a loaded machine: at most 9.3 ms for one piece, 17.8 ms for nine. **Not met for 32
  pieces, the most a thing may have:** 24 to 36 ms, where 20 are allowed. The arm then stood still for 55 to 78 ms, once, and the
  simulation let that time go. What is sent meanwhile, a hand's move and RESET too, waits for those turns and is then carried out in the
  order sent.
- **Take away.** The body is switched off, never deleted: deleting a body that a view holds breaks all views.
- **Rough hull to finished part.** RobotHost sends the finished shape under the same id with a higher revision. The bridge adds it as
  a whole new body and switches the rough one off for good, between the same two steps; a thing that is away stays away.
  (Exchanging the pieces under the same body stopped the whole bridge: the views hold them.) Each shape has its own
  offset from the point the reports speak of, so what was right stays where it is. While the thing moves or is touched it asks
  again each second; a shape refused five times for its place, or whose file is missing or wrong, is given up and the rough one
  stays. The headset keeps the old shape until the new file is there (at most 10 s) and changes shape and place in the same
  picture. The bridge's side ran in Isaac on two tables without losing a view
  (`scan_add_check.py`; a thing that never comes to rest, like a can in a ring just as wide, keeps its rough shape); RobotHost's request from a report only with a made-up
  simulation, because no live scan run so far builds finished shapes.

**To the headset.** The message tag `0x97` lists the extra parts: id, revision, flags, size, sha256. The flags say that the thing
is in the simulation now (bit 0), or that it is not and only its outline is drawn (bit 1); neither: it is gone. More than
six come in several messages, merged by id: a part goes only when an entry says that it isn't there. Each is a small `.tscan`
with one part, the rough hull too, sent through the scan port, whose chunks already name their file by that key. After id 254
new things are logged and left out.

**How it looks.** The rough hull is solid and has the colours the cameras saw: each reported point may carry one, and each spot of
the hull takes the nearest point's. Before, its file said that all of it was assumed, and the headset drew it see-through as it
does everything assumed. Without colours it is turquoise. It is made once, from the points of the moment the thing was added. In the
recordings the cameras' pictures are too dark, then too bright, for about five seconds after they start; a thing added in that
time keeps such colours until its finished shape comes.

**"new?": a thing that may be a known one that is missing.** Its entry has a `could_be`, so the corrector leaves it out of the
simulation. RobotHost sends the headset its outline all the same: seen, but not claimed.

- It stands where the live scan has it, in the robot's base frame, with "new?" over it. No hand can take it, the arm goes
  through it, and it has no mark of reach.
- It comes once reports have named the thing for 0.5 s. At most 8 are there at once.
- It goes at once when a thing it could be is found to have moved to within 5 cm of it, and 0.8 s after the last report that has
  it; 2 s while a person is in the picture or no report comes.
- When the thing is surely new, the corrector adds it as any other (after 3 s without a `could_be`). The outline goes in the
  picture in which the solid thing comes. If the simulation refuses the thing, the outline stays as long as the reports have it.
- An outline ends where everything see-through of the scan ends: 30 cm over the bench. Over the right console only its rim is
  drawn, and in front of a console's card it is faint, so that the card can be read.

The 0.5 s are counted on the recorded reports of the live scan for 24 made-up tables, with 18 entries that had a `could_be`. An
outline "at nothing" is one with none of its points within 15 mm of a true surface:

| wait | outlines shown | at a known thing that was moved | at a new thing | at nothing |
|---|---|---|---|---|
| 0.5 s | 17 | 17 | 0 | 0 |
| 1 s | 16 | 16 | 0 | 0 |
| 2 s | 11 | 11 | 0 | 0 |
| 3 s | 9 | 9 | 0 | 0 |

So on those tables every "new?" stood at a known thing that had been moved. How it does at a truly new thing is not measured.
The live scan has never run from the robot's own cameras (`--source`), and nobody has seen the outline in a headset.

**What came of new things** (made-up tables; a new thing is right when its middle is within 10 mm of the true one):

- Recorded reports in the simulation: 5 of 5 right, 6.4 to 7.7 mm off, there 4.3 to 4.6 s after the change. An earlier "0 of 5"
  compared the thing's lowest point with a middle.
- The live scan really running, six tables: 4 of 6 right, 5.1 to 7.7 mm off, after 4.4 to 5.3 s, and they stood still (moved at
  most 0.82 mm). The other two, a bar and a mug, never appear, because each could be a known thing the live scan is unsure
  about. One table got one thing nobody put there. Of 9 moved things in the same runs 4 ended right, 4 stayed at the old place
  and 1 was wrong.
- The same on the finished state: 4 of 6 right, 5.1 to 7.7 mm off, after 4.3 to 5.3 s; the same two are missing and
  the same one is there that nobody put down. Of the 9 moved things 5 ended right, 3 stayed at the old place, 1 was turned wrong.
  Things nobody touched moved at most 0.04 mm.

**A whole new scan** (RE-SCAN) is a new world with a new sha. The bridge builds it, all sides switch together, and the arm stays
where it is. During live correction this is the exception.

### 12. What the operator sees

Built:

- **A label that cannot be switched off:** "SIMULATION" (before the start with the count of section 5), "SIMULATION STOPPED"
  when the frames stop, or for 3 s the reason of a refusal. While the robot is commanded beside the copy it reads "REAL ROBOT +
  SIMULATION" (2027-01-01).
- **Beside the robot, where the real arm is** (2027-01-01): red "THE REAL ARM IS ELSEWHERE: LOOK AT THE FAINT ARM" when one of its
  joints stands still more than 10 degrees from the copy's for 2 s plus the measured round trip (at most 5 s of it), until it is
  near or moves again; "THE REAL ARM IS NOT SHOWN: NO MEASUREMENT" while its joints are not measured. Words only: what is
  commanded and drawn stays the same.
- A corrected or newly added thing pulses yellow, as changed parts do today. A thing taken up is faint for 10 s (section 5).
- A new thing is solid in its own colours. One that may be a known thing that is missing is an outline with "new?" over it
  (section 11).

- **How old the last look at the real table is,** in a second label above "SIMULATION" that cannot be switched off either:
  "LAST LOOK AT THE REAL TABLE 0.4 S AGO", white, amber from 2 s, red from 5 s. Before the first report it reads "LIVE SCAN
  STARTING"; after 5 s without a report, or when the live scan's connection closes, "LIVE SCAN STOPPED: THE REAL TABLE MAY HAVE
  CHANGED". The age is that of the newest pictures. It goes on counting by the headset's own clock when RobotHost falls silent,
  leaves out the message's time through the network, and gets a new text at most twice a second. Without a live scan, and while
  the scan drawn is no simulation, there is no label.
- **A thing whose real place isn't known now is grey under dark stripes:** solid, most of its colour gone, so that a white
  thing changes too. That is so when for 2 s every
  report called it only `hidden` or `unsure`; the first that says `there`, `moved` or `gone` ends it at once. A thing moved in
  practice (by hand or by the arm, more than 15 mm or 5 degrees from its last known real place) isn't grey, for its real place is
  not what the operator looks at. When the live scan stops nothing turns grey for it; what was grey stays so. The yellow
  pulse, a thing in the hand and a thing taken up look as they do without it.

RobotHost decides both and sends them in the message `0x98` (`docs/recon-scan-delivery.md`, section 7), only with
`--live-reports`. The limits (2 s, 5 s, 15 mm, 5 degrees) are starting values. Tested from the reports' lines through RobotHost to
the label's words and the grey things; how it looks was checked in the editor, not on a headset.

Built with phase 2 and checked in the editor, not on a headset:

- The outline for a large difference (section 10), the faint robot arm (section 7), and a label while a person or a hand is over
  the table (`0x98` says whether one is). The robot's colour video is meant to stay one press away; nobody has looked at it in
  this mode.

### 13. What is recorded

- **By the copy's host:** the scan file (2 to 5 MB) with its sha, commands, joints, poses (`WO` lines), contacts, every
  report as it came, the corrector's settings, and every correction (thing, from, to, why, report number). Each line of the
  reports' and the corrections' files says which `own_changes` held.
- **By the robot's host:** its session, as today. Both carry the headset's session id, and the headset's link traces
  (ADR 0035) tie the two clocks.
- **What was shown** is replayed from the poses, the corrections and the headset's frame times: exact to the 0.1 mm and
  0.05 degrees below which `WO` lines leave a motion out (`WorldHost`).
- **The corrector** is replayed from its inputs: exact, checked by running it twice, as `verify` does. Its inputs
  are recorded as it got them, because `WO` lines are not enough for this.
- **The physics** is not exact. A paced run doesn't repeat bit for bit, so a new physics run is a new run.

## The twin experiment

**The question.** Does a copy with physics, corrected by a live scan, show the operator what will really happen better
than what we have today? At which delay does it pay?

- **World R plays the real table.** It differs from the scan as reality would: masses from half to double, other
  friction, other servo parameters, some things placed off by the scan's own measured errors. It also has events nobody
  commanded: a thing moved by a hand, taken away or added. **World C is the copy,** built from the scan.
- **Both step on one virtual clock,** not in real time, so no machine's load decides the result. That such a run repeats
  exactly is checked first. If it doesn't, each condition is run several times and the spread is reported.
- World R hears each command after the profile's uplink delay (Core's `NetworkProfileCatalog`). A report comes back
  after the picture's age, the live scan's work and the downlink delay.
- **The corrector and the ease are Core's,** not copies in Python. At each step the run asks a small command of
  `Teleop.Eval`, line by line, which corrections to make and what would be shown.
- **The fixed cameras** are mostly an error model with a seeded generator, fitted to what the live scan measures on
  simulated tables with exact truth. For a few runs they are the real live scan on rendered depth pictures.

**Not built, not run.** A first look at its question came with phase 2's runs, in real time and with the delays above 0
re-timed, not run (`docs/metrics.md` section 14, `seen.md`). Over the 20 s after a thing began to move, median of the cases,
for a delay of 0 to 800 ms each way: after a push of the arm the copy stood 6 to 10 mm from the truth of that same moment, with or without
correction, and the newest place the live scan alone had reported 20 to 22 mm. After a move by hand the corrected copy
(31 to 35 mm) was no better than that newest place (30 to 34 mm), and the uncorrected copy stayed 77 mm off. The delay itself
changed none of these by more than 4 mm: what the live scan is unsure of, and the seconds it needs, weigh more.
Compared instead with the table that his next command will meet (`on-arrival`, `results/2026-12-30-scan-beside-on-arrival/`,
not in git), in the first 3 s after a push the copy stood 5 mm off without correction and 7 mm with it at every delay, the newest
reported place 34 mm, and a perfect look that is only late 0 to 16 mm: at 800 ms the corrected copy was nearer than even that
look in 21 of 30 events and farther in 8, at 300 ms in 10 and 12, at 100 ms in 0 and 17. After a move by hand the copy brought
nothing there either (in the first 3 s nearer than the newest reported place in 3 of 18 events and farther in 2, over 20 s in 5
and 2), and after a push the corrections did not help (over 20 s 2 of 13 cases better, 3 worse).

What exists is the offline bench of the corrector (`Teleop.Eval scene-correct`) and the checks of
phase 3. The experiment runs with `--own-changes set-back-to-real`: world R makes the same moves as world C.

| condition | what is shown |
|---|---|
| 1 | today: the still scan with the learned arm |
| 2 | corrections without physics: things drawn where they were last reported |
| 3 | physics without corrections |
| 4 | both |
| 5 | both, with a perfect observer: exact poses, no working time, the same network. The upper bound |

Then the correctors, and the reconcilers, are compared inside condition 4.

- **Operators are scripted.** First the same commands in every condition: push, knock over, grasp, carry, put down. Then
  a script that acts on *what is shown*, because only then can a wrong picture cost a task.
- **Delays:** the four named profiles, from `lan`, the lab's own small delay, to `300ms-60j-2loss-bursty`.
- **Events nobody commanded are scored apart.** There a correction is worth something without any delay: today's picture
  simply stays wrong.
- **What it decides:** which corrector and which ease are used, and from which delay on correction pays. If even the
  perfect observer shows no clear gain over condition 1 at 150 ms and more, the user sees the figures and decides how to
  go on. What "clear" means is written down before the runs.
- **Last, a check in real time** with both twins of the GPU machine, twin 0 as the copy and twin 1 as the robot: does
  the paced system behave like the virtual one?
- Logs are scored by `Teleop.Eval`, written to `results/` with a manifest, and judged by the repo's three judges.

## Metrics

`docs/metrics.md`, sections 12 and 13, define what is measured today: `thing_position_error_mm`, `thing_rotation_error_deg`,
`scene_agreement_share` (every thing within 10 mm and 10 degrees), `change_notice_s`, `false_correction_count` (a correction of
a thing that stood right just before) and the figures of the checks in Isaac. The bench has no person in it and refuses nothing,
and it counts what a person changed as wrong.

The twin experiment adds the comparison **at the same command**: the best display shows what the commands given so far *will*
do, so the shown pose at time t is compared with the real pose at t + the command delay of that moment. Percentiles over time and
things, never a mean. It also needs `held_mismatch_s` (the copy holds something and the real gripper doesn't, or the reverse),
defined when first emitted. Correction cost keeps the names of section 5 of `docs/metrics.md`, per thing; prediction error and
correction cost are reported together.

## Phases, each with a gate

1. **Practice in the scanned table.** The physics blocks, Isaac and RobotHost serve them, RESET, the headset draws it, things
   moved by hand, the recipes, the practice app (`just build-galaxy-sim`).
   *Gate:* on the lab's days and ten simulated tables at least 95 % of the things stay within 2 mm and 1 degree over 5 s
   untouched; push, knock over and grasp work; the whole chain is checked without a headset. **Not passed.** All parts are
   built; nothing was tried on a headset. The last closed test (six made-up tables nobody had opened): loads 6 of 6, nothing
   moves by itself 47 of 47 things, RESET 2 of 2, real time 6 of 6, push 2 of 4 (one thing falls over instead of sliding, one
   slides 29.8 mm where 30 are asked; on the two other tables nothing is in the arm's reach). An earlier set failed because the
   test planned pushes that RobotHost's collision check refuses. Knocking over and grasping were shown by the trial only.

2. **Beside the robot,** first with the second twin as the robot.
   *Gate:* the robot's host gets the same bytes with the copy on, off, and killed in the middle. The fallback shows
   within 0.5 s. **Passed without the robot;** `beside=robot` was never tried and has no test:
   - Two real RobotHosts, a stand-in for each arm (`robot/isaac/beside_drive_check.py`): the robot's record has the same 566 of
     566 commands, byte for byte, with the same outcomes and joint targets, with the copy on, off and killed. In the editor the
     fallback showed after 0.32 s.
   - The whole chain with a second simulated table as the robot: 25 runs on three made-up tables
     (`robot/isaac/beside_measure.py`, `docs/metrics.md` section 14, `results/2026-12-30-scan-beside/`; the folder is not in git).
     The robot's arm trailed the copy's by 30 ms under `lan` and by 310 ms under `150ms-20j-0.5loss` (median).
   - After a push of the arm a thing stood 9 mm apart in the two worlds (median at rest; one in ten more than 16 mm under `lan`
     and more than 51 mm under the slow profile). Of 59 pushed things 28 were within 10 mm and 10 degrees all along, 5 came there
     within 10 s and 26 never did: the live scan repairs little of what a push leaves.
   - Of 40 things that moved when a hand moved something on the second table, 28 ended right; the thing the hand had meant, in 25
     of 34 cases, 3 to 15 s after it came to rest. With the live scan off, 0 of 17.
   - **20 of the 54 corrections made the gap larger:** 8 took away a thing that stood elsewhere on the second table, 9 brought it
     nearer but turned it more, 3 did neither. None was of a thing nobody had moved, and none came while the arm touched it.
3. **Correction:** the corrector in Core, the messages `0x94`, `0x97` and `0x98`, the live scan beside the simulation.
   *Gate:* ten untouched minutes give no correction. A moved thing is right within 3 s. No touched or held thing is ever moved.
   Two runs decide alike. The cure of section 11 holds on a full, stacked table, or the fallback is built. **Not passed:**
   - Met: 0 corrections in ten still minutes with the live scan running.
   - **Not met: 3 s.** With the live scan running on ten made-up tables, 11 of 17 moved things were right, after 2.4 to 8.1 s,
     with no false correction. A thing the live scan stays unsure about is never set right.
   - Not tried: the full, stacked table.
   - The bench, 24 recorded made-up tables, `at-rest` (`results/scene-correct/20261230T095040Z/`, with manifests; the folder
     is not in git): moved 18 right, 6 wrong, 18 at the old place; taken away 7 gone, 1 there; new 7 right, 2 missing, 5 that
     aren't there; still things 116 of 116; 0 false corrections; 50 corrections; median notice 3.2 s. `snap`: 4 false
     corrections, 75 corrections. With `--still`: 0 corrections.
   - A person's change beside the running live scan (`robot/isaac/scan_chain_check.sh --beside`): (a) a push of 30 mm or more,
     (b) a move by hand is placed where the hand let go (2 mm, 1 degree), (c) both stay for 10 s, (d) RESET is accepted at once
     and everything is within 0.5 mm of its home, (e) nothing is set again in the 10 s after. Before the repair the push of
     one table moved its thing 0.0 mm and the hand's move was refused as busy. The check also found that a thing the live scan had
     taken away was still drawn solid at its old place, because RobotHost dropped the flag (repaired, section 4). In (c) the pushed
     thing counts from half a second into the arm's way back: a box leans on the gripper until then and lies down as it is let go
     (allowed there: 5 mm, 5 degrees). Of ten made-up tables with a change only three
     have both a push and a move by hand. table-75a and table-77b: all of (a) to (e); pushed 62.9 and 51.2 mm, RESET within 0.32 mm
     and answered in 31 ms at most. table-78a: (b), (d), (e) and the hand's half of (c); its push slides the thing only 14 to 18 mm.
   - RESET after corrections, things taken away and new things, on one made-up table, eight times: every thing within 0.5 mm
     and 0.9 degrees of its home in the first picture. On a second one, with a pile, one flat box was 0.57 and 0.68 mm off in two
     of four.

4. **The twin experiment.** *Gate:* results with manifests, judged. An amendment to this ADR names the corrector, the
   ease and the delay from which correction pays.
5. **The headset app,** built and checked in the editor, with a short list of what only the user can try. Then with the
   robot, with the user there. *Gate:* the user has worked through the list.

## Not decided here (out of scope)

- Correcting things while they move, and correcting the copy's arm.
- Using the copy to limit or change the robot's commands. That is autonomy and needs its own ADR.
- Cables that can be touched; things that bend, pour or open; the FR3 Duo and the Quest app.

## Risks

- **The operator trusts a wrong picture.** The label, the age of the last look and the faint arm are there for that.
- **The scan's shapes are not good enough.** On unseen tables 12 of 39 things are more than 20 mm off or missing. A
  grasp in the copy then says little about the real one.
- **Mass and friction are guesses,** so a push ends elsewhere. World R's spread measures how much.
- **The arm hides the thing it works on,** so reports are missing where they are needed most.
- **A bad table plane tilts gravity.** A scan made with the wrong camera calibration had a plane 18.2 degrees off. With
  the right one the same table leans by 1.6 degrees. A plane more than 5 degrees off is refused.
- **Extra parts arrive slowly.** While commands arrive, the scan port sends 2 Mbit/s: 1 MB takes about 4 s.
- **The simulated cameras may be kinder than the real ones.** A good result in phase 4 is no proof for the lab.
- **A change is missed or comes late** where the live scan is unsure: the box that moved on one made-up table is never set
  right, and two of six new things never appear.
- **Nobody has worn a headset with any of this.**

## Alternatives considered

- **A video of Isaac on the headset.** The picture would lag behind the head.
- **Physics in the headset (Unity's).** It alone would hide the delay from home without a second machine. But it is a
  second physics to fit and check, the user asked for Isaac, and the safety work already fits Isaac's servos. It stays
  the fallback if a copy at home is wanted and Isaac doesn't run there.
- **A second file with the physics.** It could disagree with the scan.
- **A bench scene JSON made from the scan.** A second description of the same table, with another identity.
- **A relay that splits the commands.** The headset must reach the robot with nothing in between.
- **Correcting with every report as it comes.** Late pictures drag things back. Kept as the baseline `snap`.
- **Springs that pull a body toward the report.** They push other things and never settle against friction.
- **Restarting Isaac for a new thing.** Even stop, rebuild and restore paused 250 ms and disturbed the joint speeds.
- **A whole re-scan as the correction.** It takes about 23 s.
- **A learned world model in place of Isaac.** Nothing here stops one later: it would be another copy behind the same
  contract, with this experiment as the baseline to beat.

## Consequences

Core gets one new question (`Correction/`) and no knowledge of Isaac, files or JSON. Sessions hold objects, commands and
corrections in one place. These documents change:

| document | phase | what |
|---|---|---|
| `docs/recon-scan-format.md` | 1 | the `physics` blocks and the thing's own frame |
| `docs/recon-scan-delivery.md` | 1, 3 | the scan as a world, port 6006; several files on offer, `0x94`, `0x97`, `0x98` |
| `CLAUDE.md`, "Direction, not yet architecture" | 1, 3 | no longer true: no real environment is modelled, no contract |
| `robot/README.md`, `unity/CLAUDE.md` | 1, 2 | the recipes; the second link |
| `trainer/contract/SESSION_FORMAT.md` | 1, 3 | the scan as a session's world; reports and corrections |
| ADR 0025, ADR 0031 | 1, 3 | pointers here: who draws the arm; the new `PlaceCause` and the batch |
| `docs/metrics.md` | 3, 4 | sections 12 and 13; the experiment's metrics with the change that first emits them |

## Sources

Full entries, with their conditions: `docs/literature/predictive-display.md`, sections 6.2 and 6.4. The earlier plan:
`docs/proposals/2026-09-29-learned-model-mediated-teleoperation.md`.

- **Mitra and Niemeyer, "Model-mediated Telemanipulation", 2008** (abstract only, read 2026-09-16)
  <https://api.crossref.org/works/10.1177/0278364907084590>. *Shows:* a simple local model, felt without lag, on one
  axis at a 4 s round trip. *We infer:* a local copy can bridge a delay. For a whole table that is unproven.
- **Willaert, Van Brussel and Niemeyer, "Stability of Model-Mediated Teleoperation", 2012** (read 2026-09-16)
  <https://lirias.kuleuven.be/retrieve/1ad073f5-f797-4e9a-bb01-529b8d0126d3>. *Shows:* jumps of the model faded in over
  500 ms and out over 300 ms, behind a dead band of 4 mm; one axis, by force, at 150 ms. *We infer:* a dead zone and an
  ease are the right parts. Their numbers don't transfer.
- **Bejczy, Kim and Venema, "The phantom robot", 1990** (abstract only, read 2026-09-16)
  <https://ntrs.nasa.gov/citations/19910050529>. *Shows:* a drawn arm that moves at once helps in free motion, in a
  preliminary tapping test. *We infer:* operators can read two arms, one ahead and one true. Contact stays open.
- **Black et al., "Visual-Haptic Model Mediated Teleoperation for Remote Ultrasound", 2025** (abstract only)
  <https://arxiv.org/abs/2502.07922>. *Shows:* adding a visual model made up for round trips of up to 1000 ms, with 15
  operators. *We infer:* the visual part is worth building. Their task was not loose things on a table.

## Open questions for the user

1. **Where does the copy run when you work from home?** On the lab's machine it hides none of the internet's delay. It
   would have to run on a machine at home. The physics needs one core there and nothing is rendered, so a laptop might
   do. But nobody has tried Isaac on it, and the laptop would be slower while it runs. *Recommendation:* practice from
   home with the copy in the lab. Try one at home only after phase 4 says it pays, and only with your yes.
2. **Is the solid arm the simulation's and the faint one the robot's?** The solid arm then touches what you see it
   touch, but it is ahead of the robot. When you practise from home it answers your hand one round trip late; the arm
   that shows your command doesn't. *Recommendation:* yes, and try the predictor's arm once from home to compare.
3. **What happens when only one gripper holds the thing?** *Recommendation:* if the robot lost it, the copy lets go too
   and tells you. If the copy lost it, it only tells you and puts nothing back into its jaws.
4. **What do the things weigh?** For now it is guessed from their size. A kitchen scale would settle it.
   *Recommendation:* start with the guess, and weigh the lab's usual things on the next visit.
5. **May cables be drawn but not solid?** The arm passes through them in the copy, but not in reality.
   *Recommendation:* yes for the first version, with a note in the headset when the mode starts.
6. **May the built-in practice objects vanish while a scan is the world?** They come back with the bench scene.
   *Recommendation:* yes. Two sets of objects on one table would confuse.
7. **Should what you changed stay while the live scan runs?** Today it stays until RESET or until the real thing moves.
   *Recommendation:* keep that for practice, and `set-back-to-real` beside the robot.
