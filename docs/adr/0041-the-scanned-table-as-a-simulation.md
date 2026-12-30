# 0041: The scanned table as a simulation the operator works in

## Status

Proposed, 2026-12-29. Built so far, not merged: practice in the scanned table (phase 1), things moved by hand included,
checked without a headset and in the editor, never yet on the headset. The rest is a plan. Trials with throw-away code
gave the figures marked as theirs.

## In short

- The scan of the robot's table (ADR 0040) becomes a world with physics in Isaac Sim: **the copy**.
- The headset draws the scan's own meshes where the copy has them. The operator can push, knock over and grasp them.
- First product: practice in the scanned table. It needs no robot and no new message to the headset.
- Second: beside the robot. The headset sends each command to the robot and to the copy; the copy answers at once.
- The robot never depends on the copy. If the copy stops, the headset goes back to today's view and says so.
- The two fixed cameras keep looking at the real table. A new Core algorithm decides which differences to correct.
- It never pulls a thing the arm touches or holds, and it ignores pictures older than what the operator just did.
- An experiment with two simulated worlds decides how things are corrected, and shows from which delay it pays.
- Six points at the end need the user's decision.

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

**On ten tables that nobody had looked at** (the gate of phase 1, opened once, at commit 079e332e) 73 of 76 things stood
still (96 %). The other three shifted by 2.1, 2.1 and 4.1 mm; none fell. The bridge itself took nine of the ten tables,
and 63 of the 64 things on them stood still. It refused the tenth because of two slices of a box, 0.13 mm thin. Such
slices are no longer written: with that repair (commit 9931a196) the bridge took the tenth table too, and all 12 things
on it stood still. That is a check of the repair, not a second gate. These ten tables count as seen from now on.

**On ten more unseen tables** (the closed test of phase 1, opened once, at commit 3c4598a5) the bridge took all ten and
kept real time, and 88 of 89 things stood still (99 %). The one that fell is a wrong shape: a thin upright slice, 6 mm
inside a second thing of the same colour and height, on a foot of 14 by 17 mm under 76 mm of height. What the arm did on
these tables is in the phases, below.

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
- **RESET** puts every thing back as scanned in one physics step, all speeds zero. The arm stays where it is. Today the
  host takes it only while motion is off (`WorldHost`). In practice it is taken while motion is on too, because
  practising means doing the same thing again and again. It is refused, with the reason, while a finger touches a thing,
  and when a thing would come back where the arm stands. On the bridge's wire it is PLACE of object 0 with the cause
  RESET, answered by one PLACED of object 0. The first world after it has everything back, 4 to 20 ms after the request.
- There is one layout, "as scanned". NEW LAYOUT is refused with a text.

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
- World frames `0x86`, status `0x87` and the scan port stay as they are. **Practice needs no change on the wire.**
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
- **RESET is the button that says NEW LAYOUT with the bench scene.** While a scan is the world it says RESET.
- **In practice, things can also be moved by hand.** EDIT OBJECTS (`0x85`) does that for the bench's objects today. For
  a scanned thing the see-through copy in the hand is the part's own mesh. The thing is set down where it is put: on
  the table, or on top of what already stands there. The simulator alone decides the height, because it alone knows
  the bodies that stand there now, and whether one thing stays on another is left to the physics. An arm in the way is
  still refused. Built so: the lowest free height from the table up, worked out in 2 to 7 ms on the lab's machine. An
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
  disturbance settings. `JetRoverOperatorBridge` holds one host today. Its link classes take transport and clock from
  outside, so a second one is new wiring, not a new protocol.
- **The robot never depends on the copy.** No command to the robot passes through it, and nothing it says changes one.
  If it stops, the headset falls back to today's view (still scan, predicted arm) and says so.
- **The robot's state wins.** When the robot is off, stopped, refused or in fault, the headset stops commanding the copy
  too and shows the robot's reason.
- The mode is offered only after the copy's arm stands at the robot's joints, which come with the reports.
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
  keeps its id;
- whether a person or a hand is over the table, and where.

It runs on the copy's machine, so its clock is the clock of the copy's host. It already follows the robot's clock, to
take the arm out of the pictures. So the copy's host needs no clock sync with the robot. The live scan holds the one
slot of the robot's observer port; Watch (ADR 0040) uses that slot today, so the two cannot run together.

Reports arrive as JSON lines over a local socket, pinned by a golden file that both languages read. When a network is
emulated, they pass the same delay as everything else from the robot's side: the cameras stand there.

**Deciding is a pure algorithm in Core.** It is a new question, so it gets a new contract and a new folder,
`Correction/`. The sketch fixes what goes in and out; the small types are new and their names are free:

```csharp
public interface ISceneCorrector   // Teleop.Core.Contracts: no I/O, no clock, no allocation per call
{
    // The copy's things: pose, touched, held, at rest, what each one stands on.
    void ObserveCopy(long sensedTicks, ReadOnlySpan<CopyThing> things);

    // One report, its times already on the copy's host's clock.
    void ObserveReport(in SceneReport report, ReadOnlySpan<ReportedThing> things);

    // Place, TakeAway, Add, LetGo or Mark. Things with one batch number are placed in one physics step.
    bool TryDecide(long nowTicks, Span<SceneCorrection> output, out int count);

    // What became of a decision: applied, or refused because the place is taken.
    void ObserveOutcome(in SceneCorrection correction, bool applied, long nowTicks);

    void Reset();
}
```

- Buffers are made in the constructor. A new table `SceneCorrectors` in `Registry/Registries.cs` is filled by hand:
  `none`; `snap` (every report at once, the baseline that shows what goes wrong); `at-rest` (section 10). Each entry has
  unit tests, an allocation test and a benchmark row, and `verify` runs it twice.
- RobotHost turns the JSON lines into these structs and carries out the decisions.
- Placing while the arm drives is refused today (`Busy`). A correction gets its own `PlaceCause` on the bridge's wire
  and is allowed while driving. The wire also learns to place several things in one step.

### 10. The rules of a correction (`at-rest`)

The danger is a late picture that drags a thing back to where it was before the operator moved it. One condition
prevents that:

> **A report counts for a thing only if its picture was taken later than the copy's last change of this thing (moved,
> touched, held, let go) + the command delay + a margin of 0.2 s.**

- Both sides are then at rest after the same commands. An upper bound of the command delay is enough: a setting, 500 ms
  at first. The headset knows the true round trip and can send it later.
- **While a thing is touched or held,** the change that counts is the *beginning* of the touch, or of the lift if that
  came later. Otherwise its last change would always be "now", no report would count, and a failed grasp could not be
  noticed. Such a report never pulls the thing. It leads to a mark, or to letting go (below).
- Correcting a thing in motion would need the robot to say which command it had carried out at the picture's time. No
  message carries that, and the first version doesn't try.

What happens depends on the thing in the copy (all numbers are starting values):

- **Free and at rest:** corrected when two reports in a row agree, neither says it moves, and the difference is above
  the dead zone: the larger of 3 sigma and 3 mm / 2 degrees. At most one correction of a thing in 0.5 s.
- **Touched or moving:** nothing. If the difference stays above 20 mm for 2 s, an outline shows where the real one was
  last seen.
- **Held:** never pulled in the hand. If the real thing is seen lying still while the copy lifts it, the real grasp
  failed: the copy lets go, the thing goes where it is seen, and the operator is told. If the robot holds what the copy
  lost, the operator is told and nothing is put into the jaws (open question 3).
- **`gone`** in three reports over at least 1 s: fades out. The body is parked and comes back if the thing is seen.
- **`hidden` or `unsure`:** nothing. Only the age of its last look grows.
- **New:** added when two reports in a row show it at rest at the same place; first the rough hull, later the finished
  part (section 11). It waits, for at most 3 s, while a thing the operator has moved hasn't been seen again since: the
  new one could be that thing. While a missing thing that it `could_be` is still shown, it isn't added at all; the
  missing thing gets a mark "roughly here" there. Trial B showed the need: in two runs over its twelve tables a moved
  thing that hadn't been found yet was reported as new 11 times. A thing the full scan has missed comes in the same way.
  Finished parts of new things don't work yet (0 of 2), so the first version plans with the hull only.

How a correction is carried out:

- **In two steps.** The body is put right at once, so the physics is right. The picture eases from the old place to the
  new one through one of Core's reconcilers (`IReconciler<Pose>`), one instance for each thing. So the ease is an
  experiment axis we already have. `Observe` is called only for corrections, so ordinary motion is never smoothed. The
  reconciler's own tolerance must lie below the dead zone, or small corrections would jump.
- **The headset learns of it by a counter for each thing,** in a new message, tag `0x94`. It names the world frame from
  which the counter holds, goes out before that frame, and is repeated, so a lost message loses no correction.
- **Seating.** The bridge has the pieces, so it moves the reported pose along the table's normal, by at most 8 mm, until
  the thing neither overlaps nor hovers. (It was 3 mm at first: that refused things whose reported place was right within 3 mm across
  the table and whose height was not; right reports on 24 recorded tables were up to 7.6 mm off in height.) If the arm or another thing is in the place, the correction waits.
- **Stacks** are corrected as one batch, from the bottom up, in one physics step. A thing on a corrected one that has no
  report of its own is carried along.
- A round thing keeps the copy's own turn about its free axis. Of several poses that fit equally well (`other_poses`),
  the one nearest to the copy's own is taken.
- **The copy's arm is not corrected.** Its difference from the robot's joints at rest is recorded, and shown above 3
  degrees. If the experiment shows that it matters, the copy's joint targets get an offset, in an amendment.

### 11. New and vanished things while the simulation runs

**It works without a restart** (trial A4, 2026-12-29: the bridge's physics at 1 kHz, the arm holding a pose, 12 bodies).
**Every figure is from one repeat:** no median, no worst case. An ordinary step took 0.36 ms in one run and 0.56 ms in a
second one, while other jobs ran.

| what | longest pause | the other bodies |
|---|---|---|
| add a thing of 1 / 8 / 32 pieces, prim by prim | 5.4 / 10.4 / 40 ms | all put back to their written places |
| the same, copied in from a stage beside it | 3.5 / 4.5 / 8.5 ms | the same: by 18 mm; one in flight by 109 mm |
| **the same, with the cure below** | 6.3 / 12.3 / 13.9 ms | nobody moves (within 0.01 mm) |
| switch a body off / on | 0.8 / 0.65 ms | nobody moves |
| **exchange the pieces under one body** (1 to 8) | 7 to 12 ms | nobody moves |
| bodies made beforehand, filled while parked (8 / 32) | 18 / 19 ms | nobody moves |
| stop, rebuild, play, restore | 250 ms | places kept, joint speeds off by 0.02 rad/s |

- **Add.** The thing is built on a stage of its own and copied in with `Sdf.CopySpec` between two physics steps. The
  pause is shorter than one 20 ms world message. The thing is solid at once: the arm pushed one 108 mm.
- **The trap.** When PhysX reads in an added body, even a fixed one, it puts *every other* rigid body back to its
  written start pose with zero speed. Everything the operator has moved would jump home. The arm isn't affected.
- **The cure is part of this decision.** Between two steps: read the poses and speeds of all bodies, copy the new one
  in, let PhysX take the change (`flush_changes`), write them back. A body missing from the list is put back without a
  word, so the list is made from the stage, never kept by hand.
- **Take away.** The body is switched off through the shared view, and on again when the thing comes back. It is not
  deleted: deleting a body that a view holds breaks all views, and the next step raises an error.
- **Rough hull to finished part.** The pieces under the same body are exchanged. It keeps its pose and speed, and no
  cure is needed. Changing the points of an existing piece does *not* work: PhysX keeps the old shape and says nothing.
- **The fallback.** The cure is not tried on a full, stacked table. If it fails there, a fixed number of bodies is made
  before the start and filled while they are switched off.

**To the headset.** A new message, tag `0x97`, lists up to six extra parts (what the joint port's 256 bytes
hold): id, revision, whether it is there now, size, sha256. More than six come in several messages, merged by id: a part
goes only when an entry says that it isn't there. Each is a small `.tscan` with one part, the rough hull too. They come through the scan port, whose chunks
already name their file by that key. Today `ReconScanServer` serves only the one file on offer, so server and headset
must learn to handle several. The finished part takes over the hull's id with a crossfade.

**A whole new scan** (RE-SCAN) is a new world with a new sha. The bridge builds it, all sides switch together, and the
arm stays where it is. During live correction this is the exception.

### 12. What the operator sees

- **A label that cannot be switched off.** In practice "SIMULATION"; beside the robot "SIMULATION - last look at the
  real table 0.4 s ago". It is amber above 2 s and red above 5 s, and says why when that is known.
- A corrected thing pulses yellow, as changed parts do today. A thing not seen for 10 s turns grey.
- The outline for a large difference (section 10), the faint robot arm (section 7), and warnings when the copy's frames
  or the reports stop. The robot's colour video stays one press away.
- **A person or a hand over the table is no thing.** The label says that one is there, and nothing near it is corrected.

### 13. What is recorded

- **By the copy's host:** the scan file (2 to 5 MB) with its sha, commands, joints, poses (`WO` lines), contacts, every
  report as it came, the corrector's settings, and every correction (thing, from, to, why, report number).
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

Proposed as a new section of `docs/metrics.md`; the change that first emits them adds them there. The best display shows
what the commands given so far *will* do. So the shown pose at time t is compared with the real pose at t + the command
delay of that moment. Below this is "at the same command".

- **`thing_position_error_mm`, `thing_rotation_error_deg`:** per thing, at the same command. Percentiles over time and
  things, never a mean. A round thing's turn about its free axis doesn't count.
- **`scene_agreement_share`:** share of the time in which *every* thing is within 10 mm and 10 degrees. A missing or
  extra thing counts as disagreement.
- **`held_mismatch_s`:** time in which the copy holds something and the real gripper doesn't, or the reverse.
- **`change_notice_s`:** from an event nobody commanded to the moment it is shown within 10 mm.
- **`false_correction_count`:** corrections that made the error larger by more than 3 mm.
- Correction cost keeps the names of section 5, per thing. All reconcilers write the same names, so each instance gets a
  sink that adds the thing's id. Task success and time are those of section 6. Prediction error and correction cost are
  reported together (section 8).

## Phases, each with a gate

1. **Practice in the scanned table.** (a) The physics blocks in the manifest; (b) Isaac loads them, RESET; (c) RobotHost
   serves it, RESET with motion on; (d) the headset draws it; (e) things moved by hand; (f) recipe, checks, documents,
   a video; (g) the practice app (`just build-galaxy-sim`), checked in the editor, so that it can be tried from home.
   *Gate:* on the lab's days and ten simulated tables at least 95 % of the things stay within 2 mm and 1 degree over 5 s
   untouched. Push, knock over and grasp work. The whole chain is checked without a headset. *So far:* all
   parts are built; nothing was tried on the headset, and the app's own build is still to come. **The gate is not
   passed.** In the closed test (section 1) the whole chain passed on one of ten tables. On eight, RobotHost's own
   collision check refused every push that the test had planned: 113 of 121 before the finger reached the thing, most of
   them while the arm crossed the front of the robot's chassis. On one no way to a thing was found. The simulator alone,
   without that check, was pushed on nine of the ten, and RESET met its limits on eight of those nine (the ninth missed
   0.1 mm by 0.024 mm). So the test's way for the arm has to be repaired, on known tables, and then ten new ones are
   needed. The headset's own arm control plans around the chassis; how that feels here is untried. On the lab's tables
   the chain passes for 15 and 20 December; for 3 December no planned push is allowed. The twin's own check
   (`scan_world_check.py`) passes on five of six known tables. The sixth has one box 23.5 mm inside another, which
   creeps by 0.3 mm right after RESET. Knocking over and grasping were shown by the trial only (6 of 9, 13 of 14), not
   by the checks that are built.
2. **Beside the robot,** first with the second twin as the robot.
   *Gate:* the robot's host gets the same bytes with the copy on, off, and killed in the middle. The fallback shows
   within 0.5 s.
3. **Correction, offline:** the corrector in Core against report files with exact truth, and the messages `0x94` and
   `0x97`. Both tags are free on every wire. But `core/Teleop.RobotArm.Tests/Operator/ReconSideChannelTests.cs:158` uses
   `0x94` as its example of a tag nobody knows, so the same change gives that test another one.
   *Gate:* ten untouched minutes give no correction. A moved thing is right within 3 s. No touched or held thing is ever
   moved. Two runs decide alike. The cure of section 11 holds on a full, stacked table, or the fallback is built.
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
| `docs/recon-scan-delivery.md` | 1, 3 | the scan as a world, port 6006; several files on offer, `0x94`, `0x97` |
| `CLAUDE.md`, "Direction, not yet architecture" | 1, 3 | no longer true: no real environment is modelled, no contract |
| `robot/README.md`, `unity/CLAUDE.md` | 1, 2 | the recipes; the second link |
| `trainer/contract/SESSION_FORMAT.md` | 1, 3 | the scan as a session's world; reports and corrections |
| ADR 0025, ADR 0031 | 1, 3 | pointers here: who draws the arm; the new `PlaceCause` and the batch |
| `docs/metrics.md` | 3 or 4 | the metrics above, with the change that first emits them |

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
