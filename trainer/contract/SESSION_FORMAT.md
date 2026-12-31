# Session format, versions 1 and 2

What the robot records (docs/adr/0021 decision 3), and what the simulator writes, so that a simulated
session and a recorded one travel the same path. Version 1 is the JetRover's and everything below
describes it; version 2 is a serial-chain robot's (the FR3 Duo, docs/adr/0027 decision 6) and is
described in its own section at the end, as what differs from version 1. Written by RobotHost (C#), by the ROS driver
(Python) and by `armpred/sim`; read by `armpred/contract/session.py`; checked by
`armpred check-session` (`just recording-check`).

## A session is a directory

`recordings/jetrover/<UTC>-<label>/` (gitignored; archived to a GitHub Release). A session RobotHost
opened itself (docs/adr/0023 decision 4) is `<UTC>-auto/`, or `<UTC>-auto-<n>/` when one second holds
two; its `label` is still `auto`.

| File | Written by | Required |
|---|---|---|
| `session.json` | `just record-start`, completed by `just record-stop`; for an automatic session, RobotHost (both steps) | yes |
| `robothost.jlog` | RobotHost | yes |
| `driver.jlog` | the ROS driver (`jetrover_arm_control/session_log.py`) | yes |
| `robothost.<n>.jlog`, `driver.<n>.jlog` | the same writer, after it restarted during the session (n = 2, 3, ...) | no; not read |
| `marks.jlog` | `just record-mark` | no |
| `operator.jlog` | `joint-drive` (later, the Bridge) | no |
| `latents.jlog` | the simulator only | sim only |
| `camera.jlog`, `camera/` | `Teleop.CameraHost`, on the real robot ("The robot's camera" below) | no |
| `files.sha256` | `just record-stop`, or RobotHost for an automatic session (`sha256sum` format) | yes, for a packed session |

**A log that exists is never truncated.** A writer that restarts while the control file still names
the session leaves `<writer>.jlog` as it was (cut off, without a trailer: the session fails the check)
and writes a complete file of its own, `<writer>.2.jlog`. Readers read only `<writer>.jlog`; the
segments keep what was recorded after the restart, for a person to look at.

**Automatic sessions** are marked on the robot, not in the session: while `~/recordings/.active-auto`
holds the same directory as the control file `~/recordings/.active`, RobotHost opened that session
and closes and completes it. In the session they are recognised by `label` and `motion` `auto`.

## `session.json`

```json
{
  "format": "jetrover-session",
  "version": 1,
  "id": "20261021T153000Z-teleop-2p5-none",
  "source": "robot",
  "label": "teleop-2p5-none",
  "startedUtc": "2026-10-21T15:30:00Z",
  "stoppedUtc": "2026-10-21T15:40:03Z",
  "conditions": {
    "speedSliderRadPerSec": 2.5,
    "load": { "kind": "none", "payloadGrams": 0 },
    "network": { "uplinkProfile": "lan", "uplinkSeed": 0, "addedDelayMs": 0 },
    "motion": "teleop",
    "operator": "A"
  },
  "builds": {
    "robothost": { "sha": "<git sha>", "dirty": false },
    "driver": { "sha": "<git sha>", "dirty": false }
  },
  "robotProfileSha256": "<sha256 of the jetrover.json RobotHost loaded>",
  "notes": ""
}
```

- `source` is `robot` or `sim`.
- `conditions.speedSliderRadPerSec` is a number, or `"varied"` when it was moved during the session,
  or `"unknown"` in an automatic session whose commands carried no speed (readers treat it as
  `varied`: not a number).
  Since 2026-10-25 `just record-stop` takes it from the speed the session's joint commands carried
  (the headset's slider rides in each command's speed field), not from what `record-start` was told;
  a difference is noted in `notes`. `just recording-set-slider` corrects a session stopped before then.
- `conditions.load.kind` is `none`, `payload` or `hand`, or `unknown` in an automatic session, whose
  `payloadGrams` is then `null`. `armpred sysid` uses only `none`.
- `conditions.network.uplinkProfile` is a profile name from Core's catalog. `lan` means the robot
  impaired nothing. `schedule` comes with `uplinkSchedule` (docs/adr/0021 decision 13). `varied`, in
  an automatic session, means RobotHost's own impairment changed during it; its `UP` records say
  when. `addedDelayMs` (the headset's added delay) is `null` in an automatic session: the robot does
  not know it.
- `conditions.motion` is `teleop`, `joint-drive:<script>`, `stop-latency` (`just stop-latency`'s one-joint swings that stop
  dead, docs/adr/0038 workstream R; `conditions.operator` is then `stop-latency`), `auto` (an automatic session), or
  `scenario:<name>` (a take from the headset's RECORD button, docs/adr/0033). A take's `label` is
  `scenario-<name>`, and it has a `scenario` object: `name`, `take` (its number, counting up per
  scenario) and `description` (what `scenarios.txt` says to do). Takes are in the scenarios folder
  (`~/data/takes/<robot>-<source>/<name>/<UTC>-take<n>/`), not with the automatic sessions, and are otherwise
  automatic sessions: opened, completed and recorded by RobotHost the same way.
- `conditions.operator` is a name, `joint-drive@robot`, or, in an automatic session, `headset <ip:port>`
  (the joint-command sender, which only a headset can be since 2026-10-26: RobotHost records only a
  sender that sends the headset heartbeat, docs/adr/0023 decision 4). Automatic sessions recorded
  before then say `auto <ip:port>`. A take says `headset <ip:port>` when its sender sent the headset
  heartbeat within the automatic recorder's window, and `tool <ip:port>` otherwise: a take a tool
  recorded (`joint-drive --take`, `just isaac-jetrover-take`), driven by a script, not a person. Takes
  recorded before 2026-11-14 say `headset` whoever started them.
- These values were added without a version change: they are new values of existing fields, and
  every reader already handles them (`trainer/tests/test_contract.py`).
- `conditions` describe the session for stratification and splits. **A model never sees them.**

## Lines

Every `.jlog` file is ASCII text with LF line endings, one record per line, fields separated by `|`.

- **Header, the first line:** `JSES|1|<writer>|<ticksPerSecond>|<clock>|<sessionId>`.
  - `writer` is `robothost`, `driver`, `marks`, `operator` or `latents`.
  - `ticksPerSecond` is the unit of every timestamp in the file: 1000000000 on the Jetson.
  - `clock` is `CLOCK_MONOTONIC` for everything written on the Jetson, which RobotHost (`Stopwatch`)
    and the driver (`time.monotonic_ns`) share. `operator.jlog` uses the operator's own clock and
    says so.
- **Trailer, the last line:** `END|<records>|<dropped>|<sha256>`.
  - `records` counts the record lines between the header and the trailer.
  - `dropped` counts records the writer discarded because its ring was full. A session with any
    drop fails the check.
  - `sha256` is 64 lowercase hex digits: SHA-256 over every byte of the file before the trailer
    line, the header included, each line's `\n` included. (SHA-256, not a hand-rolled hash: the
    driver writes in Python on a Jetson Nano, and `hashlib` hashes in C outside the GIL, so logging
    cannot steal time from the driver thread it records.)
  - A file with no trailer was cut off (the writer died) and fails the check.
- **Inside a field,** a list is `;`-separated items whose parts are `:`-separated, e.g.
  `1:0.123:2.5;2:-0.4:2.5`.
- **Numbers:** integers in decimal; floats in round-trip form, invariant culture (`.` decimal
  point): C# `float.ToString("R")` / `double.ToString("R")`, Python `repr(float)`. An empty field
  is absent.
- Records in a file are in the order they were written, which is time order per writer. `JC` is
  written when the plant takes the command, so it is in `tDeliver` order; its `t` can go back in time
  when a robot-side uplink impairment reorders commands.

## RobotHost records (`robothost.jlog`)

All times are RobotHost `Stopwatch` ticks on the Jetson (`CLOCK_MONOTONIC`, ns).

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `KA` | `t` `opTicks` `opTps` | A keepalive arrived at `t`. `opTicks`/`opTps` are the operator stamp and rate it carried |
| `JC` | `t` `tDeliver` `seq` `captureTicks` `outcome` `targets` | A joint command arrived at the socket at `t` and reached the plant at `tDeliver` (equal unless the uplink is impaired on the robot). `captureTicks` is on the sender's clock. `outcome` is `A` accepted, `S` stale (capture not newer than the last accepted), `R` refused (the pose would collide, ADR 0020, or since the 2026-11 bug hunt the servo path to it from where the arm is measured would, so on the JetRover whether a command is refused depends on the measured pose; or, since 2026-11-13, the command was malformed: a value not finite, or a motor named twice), `P` ignored because the arm was parking or relaxed (ADR 0023 decision 5, since 2026-10-26; it reached no plant), `H` held by RobotHost's optional command gate (docs/adr/0038 N, since 2026-11-24; off by default, and only a command the plant would otherwise have sent reaches it, the clamped one after a clamp; its `GH` says why), `C` clamped (docs/adr/0020 amendment 2026-11-24, the JetRover's default since then, `HK` `clamp`): the command failed the collision check, and the farthest point toward it on the joint-space line from the measured pose that passes the same check was sent instead; its `RO` has the clamped targets and a `JK` follows with how far along. Since the clamp, `R` from the collision check means nothing on that line passed either (the arm holds the last target it took); with `HK` `refuse`, or in a session without `HK`, `R` is every command that failed the check. `targets` is `motor:angleRad:speedRadPerSec;...` as decoded: what the sender asked for, never the clamped targets |
| `RO` | `t` `targets` | Targets sent to the relay: `motor:pulse:pulsesPerSecond;...` (the pulse as sent, a float). One for every joint command sent, `A` or `C` (the clamped targets), written as the plant sends it, so just before that command's `JC`; RobotHost's own park waypoints (`PK`) have theirs too |
| `JK` | `t` `seq` `alpha` | Joint command `seq` was clamped (its `JC` has outcome `C`; docs/adr/0020 amendment 2026-11-24): the targets sent (the `RO` before the `JC`) are the point `alpha`, a float in (0, 1), of the way along the joint-space line from the measured pose to the command, for every joint the collision check covers (base yaw, proximal, distal, wrist, wrist roll); the gripper's opening and every speed are the command's. The line starts at the measured pose (feedback, else the last target) put into the collision model's joint ranges. `alpha` is a multiple of 1/256 (bisection) or of 1/16 (the grid, when the line is not monotone). `t` is when the command reached the plant (`JC`'s `tDeliver`). One per `JC` `C`, never for another outcome: a clamped command the command gate then held is `JC` `H` with its `GH` and no `JK` |
| `RI` | `t` `entries` | A relay feedback datagram taken by the plant: `motor:valid:pulse;...`, `valid` 0 or 1 |
| `FR` | `t` `seq` `robotSendTicks` `sensedTicks` `echoOperatorTicks` `echoRobotRecvTicks` `joints` | A joint-state frame sent, decoded from the bytes that went out. `joints` is `motor:flags:value;...` |
| `SS` | `t` `endpoint` | The joint-state stream's subscriber: written at the start of every session while one is subscribed, then when it changes |
| `JS` | `t` `endpoint` | The joint-command sender: written at the start of every session while one is commanding, or at the session's first command, then when it changes (the staleness check restarted) |
| `UP` | `t` `profile` `seed` | The robot-side uplink impairment, at the start of every session when it is not `none` (since 2026-10-26), then whenever it changes (`profile` `none` is off): from then on, `JC`'s `tDeliver` is when that Core profile released the command, `t` when the socket was read. Keepalives go through it too. A schedule (ADR 0021 decision 13) writes one `UP` per change; a simulated session's trainer-only segments name themselves (`param:...`, `queue:...`, `outage:...`) and its `latents.jlog` `LP uplink_schedule` holds their parameters |
| `OM` | `t` `kind` `mode` `endpoint` | The operator message's sender (docs/adr/0018 §9): its client `kind` (`headset`, or `tool`) and motion `mode` (`on`, `paused`, `off`; the headset's ROBOT buttons), written at the start of every session while one is heard, then when any of the three changes. Since 2026-10-26 |
| `PQ` | `t` `seq` `request` `opTicks` | An arm-power request arrived (docs/adr/0023 decision 5): `request` `relax` (park, then torque off) or `hold` (torque on), `?<n>` for an unknown one; `opTicks` on the sender's clock. Heartbeats (no request) are not written |
| `PS` | `t` `state` `reason` | The arm-power state after a change, `holding`, `parking` or `relaxed`, and why: `none`, `no-rest-pose`, `path-collides`, `park-timed-out`, `board-not-answering`, `no-collision-model`, `unknown-request` or `hold-requested`. A refused relax is `holding` with its reason. From `parking` to `relaxed` or `holding`, no joint command reached the plant: those that arrived are `JC` with outcome `P` |
| `PK` | `t` `targets` | A park waypoint given to the plant (its relay output is the `RO` that follows): `motor:angleRad:speedRadPerSec;...`, the arm joints only |
| `AD` | `t` `driver` `joints` | Who moves the simulated arm from here on, only with RobotHost's `--follow-robot on` (a simulated table beside the robot): `headset`, `robot` (it goes where the live scan reports the real arm; `joints` is `motor:value;...` as the stretch begins, rad or the gripper's 0..1) or `nobody`. Also at the start of a session, then without `joints`. A stretch of `robot` has `RO` lines without a `JC` |
| `TQ` | `t` `on` | A torque switch sent to the relay for every servo: `1` on, `0` off. Nothing confirms it; with the servo board silent it reaches no servo |
| `TK` | `t` `course` `round` `task` `phase` `purpose` `level` `score` `disturbed` | The headset's training course (docs/adr/0024), written when its label changes and at the start of every session while a round is going. `course` is the course's seed, `round` counts from 1 within it. `task` `reach`, `trace`, `shuttle` or `none`; `phase` `idle` (announced, or stopped), `active`, `suspended` (the robot not ready: nothing counts) or `done` (the final `score`); `purpose` `train` or `test` (held out: never train on it); `level` the round's speed in rad/s, or `varied`; `score` targets reached, touches, or percent of time on the trace's bead; `disturbed` `1` when the headset's network disturbance or added delay was on during the round (not a real-network measurement) |
| `SE` | `t` `index` `drawn` `kind` `object` `finalS` `contactS` `endS` `clearS` | An event of a scripted take (docs/adr/0036 amendment 5), sent by `joint-drive` on the joint port as its arm leaves free movement for the event's object, and written when it arrives (`t`). `index` counts the take's events from 1; `drawn` is how many the take drew (it may plan fewer: a later event that finds no approach, or would make the take too long, is left out). `kind` is `stop` (an approach that stops 1-3 cm short, `stop_before_collision`), `touch` (`collide_and_recover`) or `knock` (`collide_with_obstacle`); `object` is the scene object's id. The four times are seconds after `t`, as planned: the final approach begins, the first contact (for a stop, its closest approach; `NaN` when none was planned), the event ends (a stop's stillness or a touch's moment in contact; a knock's lift away) and free movement takes over again. One record an event (the tool sends each a few times; RobotHost writes one per sequence). After a knock the next event is planned only once the objects have settled, so its record comes later in the take than the others'. A plan, not a measurement: what touched what is `WC` |
| `MV` | `t` `index` `count` `kind` `object` `offsetMm` `gapMm` `startS` `contactS` `closestS` `endS` | One planned move of a `mixed` take (docs/adr/0038 decision 1), sent by `joint-drive` on the joint port as the move begins (a move begun before the take started is sent as the take starts) and written when it arrives (`t`). `index` counts the take's moves from 1 in the order they begin; `count` is how many the take planned (a replay sends its source's). `kind` is `free` (a move to a point: a goal drawn without regard to the layout, or where an aim or a pass starts from), `aim` (a reach at a point on an object's surface, from a drawn direction and height), `pass` (a sweep whose path crosses an object), `pause` (the hand kept still, the clutch held) or `reverse` (back the way the hand came: a pull back after a move, or back-and-forth strokes), or one of the **accidents** (docs/adr/0038 "M, motion": moves the planner would not make, for a robot-side safety check that must catch them): `jerk` (a sudden fast 5-15 cm in a random direction leaning the way the hand was going, during whatever it was doing, then back toward where it was going), `overshoot` (fast 3-10 cm past the move's target, then back to it), `wrong-way` (the move starts 3-8 cm the wrong way, 90-180 degrees off its line, then turns to its target), `slip` (partway through a move, a sudden 2-6 cm drop or slip on along the way, then corrected) or `rush` (the move's last 10 cm at full speed). An accident has its own record over the move it came in, which keeps its own record and kind: its `startS` is the accident's onset (for `overshoot` and `wrong-way` the move's own start) and its `endS` when the hand has recovered (the recovery's last submovement ends). On an `aim` or a `pass` it carries that move's `object` and `offsetMm`, and `gapMm`, `contactS` and `closestS` over its own span; elsewhere 0 and `NaN`. Accidents are drawn without regard to the layout (in free space, in the quiet start and the tail, on aims alike) and some are placed near objects, on a `free` move to a point a few cm off one; their commands keep to the arm's joint limits and the servos' top speed (3.84 rad/s) rather than people's speed caps For `aim` and `pass`, `object` is the scene object's id, and the two clearances are by the collision model with the twin's links (the finger pads where each tick's commanded gripper holds them) against the object's own shape (`core/Scenes/*.shapes.json`; its box when it has none), in mm, above 0 short of the object and below 0 into it, at most as deep as the model measures (the shape's widest inner radius below its top, or the box's smallest half size, less 0.5 mm): `offsetMm` is what the move was aimed at, the clearance at the aim point of its path (an aim's end, the closest point of a pass) before the hand's own error, drawn from one continuous range; `gapMm` is the smallest clearance over every tick of the move as planned. For the other kinds `object` is 0 and `offsetMm`, `gapMm`, `contactS` and `closestS` are `NaN`. The four times are seconds after `t`, as planned: the move begins (0, or below 0 for a move begun before it was sent), its first tick in contact with the object by the model (`NaN` when the plan does not touch it), its closest approach, and its end (its last submovement's end; the next move begins before it, as a hand's overlapping submovements do). Moves of a layout-blind kind may still meet an object: only physics says what touched what (`WC`). Readers keep a `kind` they do not know as its string. One record a move (the tool sends each a few times; RobotHost writes one per sequence). Metadata, never a label |
| `RP` | `t` `group` `role` `edit` | A `mixed` take's replay group (docs/adr/0038 decision 2), sent by `joint-drive` once the take has started, and written when it arrives (`t`); every take of the script has one. `group` names the source take: `joint-drive`'s `--seed` for it, a decimal number, the same in each of its replays (unique in a batch, and across a batch's twins, whose seeds differ). `role` is `source` (the take as planned, on the layout RobotHost drew) or `replay` (the source's commanded joint stream sent again, the same commands at the same times from the same start pose, with no re-planning, on the source's layout restored and changed by one edit). `edit` is `none` (a source), `remove:<id>` (that object taken off the table, parked), `shift:<id>:<dx>:<dy>` (that object moved on the table by dx, dy metres, arm base frame: since 2026-11-23 away from the source's path, until the path keeps 5 mm from it, when the source's arm touched it or came within 1 cm of it, or toward the path, until the path goes 3 mm into it, when the arm passed within 5 cm of it; before, along the approach of the move that came closest to it) `move:<id>:<x>:<y>:<yawRad>` (that object stood elsewhere in reach: at x, y metres, arm base frame, turned to yaw radians, on the rest it had; since 2026-11-23 off the path, 2 cm clear of it, for an object the arm touched or came within 1 cm of, or onto it, where the arm passed low enough to go 3 mm into it, for one it passed within 5 cm of; nothing farther from the path is edited, and `remove` takes only an object the arm touched or came within 1 cm of, or one the source moved) or `add:<id>:<x>:<y>:<yawRad>` (since 2026-11-23: that object stood in the arm's way, at x, y metres, arm base frame, turned to yaw radians, its footprint centred under where the source's arm passed lower over the table than the object is tall less 15 mm, outside the source's first 1.5 s and last 1.0 s, so the replay's arm meets it: a safe take's unsafe twin. One of the layout's objects on the table that the source neither touched nor came within 1 cm of, moved there, on the rest it had; else one the layout left out, stood there upright. Of a group's first two replays, one is an `add` whenever a spot for one exists), numbers in round-trip form. Where the objects actually stood is `WO`; how the edit went is `WE` (op `park`, `move`, or `unpark` for an `add` of an object the layout left out). Splits keep a group together |

| `HD` | `t` `lagMs` `jitterMs` `lossPercent` `addedDelayMs` `seed`, then optionally `handMinCutoffHz` `handPositionBeta` `handRotationBeta` `handDerivativeCutoffHz` | The headset's own network disturbance on the joint link (both ways; `lagMs` `NaN` for a named profile or trace) and its added delay on the robot's state reports (its view only). Written when they change, and at the start of every session while anything is on or the hand filter is reported. Any non-zero (or `NaN`) `lagMs`, `jitterMs`, `lossPercent` or `addedDelayMs` makes the session not a real-network measurement: `armpred check-session` fails it, so it is never packed for training. RobotHost also sets `conditions.network.headsetDisturbed` in `session.json` when it completes an automatic session. The four hand fields, added 2026-11-01 (docs/adr/0029 amendment 7), are the One Euro filter the FR3 headset puts on the palms before they drive the arms: its cutoff for a still hand (Hz), how fast the cutoff rises with the hand's speed (Hz per m/s) and turning (Hz per rad/s), and its speed estimate's cutoff (Hz). `handMinCutoffHz` 0 means raw hands. Without these fields, the headset did not report a hand filter (the JetRover's, or an older build). They are not a disturbance. Absent in sessions recorded before 2026-10-27 or with an older headset |
| `HK` | `t` `start` `onFail` `version` | The JetRover's collision check (docs/adr/0020 and its amendment of 2026-11-24), at the start of every session RobotHost records since 2026-11-24 (the twin's and the robot's alike; not the FR3 Duo's). `start` is `measured`: the servo path is judged from the arm's measured pose. `onFail` is `clamp` (a command that fails is replaced by the farthest passing point toward it, `JC` `C` and `JK`; held only when none passes) or `refuse` (`--host-check-onfail refuse`: dropped, `JC` `R`). `version` is `1`. A session without `HK` refused |
| `GC` | `t` `check` `deadlineMs` `failMode` | RobotHost's command gate is on (docs/adr/0038 N, since 2026-11-24; off by default, and then none of `GC`, `GH`, `GT` occurs): written at the start of every session. `check` is `socket:<path>` (a check process on the robot's machine, asked over a Unix datagram socket) or `table:<clearanceMm>:<tableTopZ>` (the example: hold a command whose wrist would be within that many mm of a table top at that height, metres, in the arm's frame); `deadlineMs` how long it waits for the check; `failMode` `open` (no answer in time lets the command through) or `closed` (no answer holds it) |
| `GH` | `t` `seq` `reason` | The command gate held joint command `seq` (its `JC` has outcome `H`): the arm keeps the last target it took. `reason` is the check's word (letters, digits and `._:-`, at most 48), `held` when it gave none, or `no-answer` when a fail-closed gate heard nothing in time. RobotHost's own park is never put to the gate |
| `GT` | `t` `seq` `waitedUs` | The gate's check did not answer joint command `seq` within the deadline (or could not be asked); RobotHost waited `waitedUs` microseconds. Fail-open, the command went on; fail-closed, a `GH` follows |

Readers ignore the tags they do not use; `OM`, `PQ`, `PS`, `PK`, `TQ`, `TK`, `HD`, `SE`, `MV`, `RP`, `GC`, `GH`, `GT`, `HK`, `JK` and `AD` (and `JC`'s outcomes `H` and `C`) were added without a version
change, and a session with them reads and checks as before (`trainer/tests/test_contract.py`).

## Driver records (`driver.jlog`)

All times are `time.monotonic_ns()` on the Jetson.

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `RD` | `tReq` `tResp` `motor` `pulse` | One position read. `tReq` is just before the bus request, after the write-settle wait; `tResp` is when it returned. `pulse` is empty when the servo did not answer (a miss; `tResp` is then the end of the timeout) |
| `WR` | `t` `durationMs` `positions` | One board move packet, written at `t`. `durationMs` is the encoded `int(duration * 1000)`. `positions` is `motor:pulse;...` |
| `CI` | `t` `targets` | A command array reached the gate: `motor:pulse:pulsesPerSecond;...` (the pulse after `int()` and the 0..1000 clamp) |
| `GP` | `t` `motor` `pulse` | The gate kept a target pending: the servo was in its cooldown |
| `GD` | `t` `motor` `pulse` | The gate dropped a target: within the deadband of the last one written |
| `CY` | `t` `tEnd` | One feedback cycle (all reads) ran from `t` to `tEnd` |
| `BV` | `t` `millivolts` | A battery report |
| `TQ` | `t` `on` | The torque topic switched every servo (1, 2, 3, 4, 5 and 10): `1` on, `0` off, written after the board packets went out (docs/adr/0023 decision 5, since 2026-10-26). Pending targets were dropped with it |

## Operator records (`operator.jlog`)

On the operator's own clock (the header says `OPERATOR`). Written by the simulator, and by
`joint-drive` and (later) the Bridge.

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `OC` | `t` `seq` `captureTicks` `targets` | The headset sent joint command `seq` at `t`, stamped `captureTicks`, with `targets` `motor:angleRad:speedRadPerSec;...`: every command, whether or not it reached the robot. A `JC` with the same `seq` is its arrival |

## Marks (`marks.jlog`)

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `MK` | `t` `text` | A marker from `just record-mark`, on the Jetson's `CLOCK_MONOTONIC`. `text` has no `\|` |

## Latents (`latents.jlog`, simulated sessions only)

The simulator's hidden values. **Never a model input**: they stratify results and feed oracles.

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `LP` | `key` `value` | A session-wide parameter (e.g. `uplinkBaseDelayNs`, `batteryStartMv`) |
| `LJ` | `t` `motor` `speedScale` `lagSeconds` `loadNm` `stalled` | One joint's hidden state from `t` on, written when it changes |
| `EV` | `t` `kind` `detail` | An event: `slider` (detail: rad/s), `payload` (grams), `hand-on`, `hand-off`, `uplink` (profile), `board-silent`, `board-back` |

## The truth

The truth for motor `m` is its successful `RD` reads, never the frames:
- **value:** `(pulse - zeroPulse) / pulsesPerRadian - zeroOffsetRadians(m)`, with the robot profile's
  numbers (on the JetRover: `zeroPulse` 500, `pulsesPerRadian` 1000 per 240°, and the profile's
  per-joint `zeroOffsetRadians`). For the gripper (motor 10, read since 2026-10-25): its open..closed
  fraction `(pulse - gripperOpenPulse) / (gripperClosedPulse - gripperOpenPulse)`, clamped to 0..1, as
  RobotHost reports it (on the JetRover: 116 and 645);
- **time:** `(tReq + tResp) / 2`.

## Version 2: a serial-chain robot (the FR3 Duo)

Written by the serial-chain RobotHost (docs/adr/0027 decision 5), today only against the simulated arm
(`just fr3-sim-host`, `just fr3-sim-record`), and by the trainer's FR3 simulator (`armpred/sim/fr3.py`,
`source: sim`). `armpred/contract/session.py` reads it (docs/adr/0028): `QS` becomes the truth reads, at
the profile's width (16 on the FR3 Duo), and the view synthesis takes their values as they are.

**The directory** is `recordings/fr3-sim/<UTC>-<label>/` for the simulated arm (`<UTC>-auto/` for a
session RobotHost opened itself). Its files:

| File | Written by | Required |
|---|---|---|
| `session.json` | `just fr3-sim-record`, or RobotHost for an automatic session | yes |
| `robot-profile.json` | the same: a copy of the serial-chain profile RobotHost ran | yes |
| `robothost.jlog` | RobotHost | yes |
| `operator.jlog` | `chain-drive` (`just fr3-sim-record`); later the Bridge | no |
| `files.sha256` | the same as `session.json` | yes, for a packed session |

There is no `driver.jlog`: there is no driver. The arm's state comes from the backend into RobotHost,
which records it (`QS` below). A future real-time arm server hands RobotHost the same state over its
socket, so the session layout does not change when the robot arrives.

**`session.json`** is version 1's, except:
- `"format": "teleop-session"` and `"version": 2`;
- `source` is `robot`, `sim-host` (the simulated arm, `Fr3SimBackend`), `isaac` (the FR3 Duo in
  Isaac Sim behind RobotHost, docs/adr/0031), `arm-server-sim` (the real arm server's simulate mode,
  docs/adr/0030) or `sim` (the trainer's simulator). In a `sim-host` or `isaac` session the operator's
  commands are real and the arm is not, so it is never reported as the robot's. Readers treat any
  source but `robot` as not the robot;
- `robotProfile` names the profile (`fr3-duo`), and `robotProfileSha256` hashes `robot-profile.json`;
- `builds` has no `driver`.

**Lines** are version 1's (header, trailer, fields, numbers). The header's `clock` is the host's
monotonic clock (`Stopwatch`; `ticksPerSecond` 10000000 on Windows, 1000000000 on Linux).

**`robothost.jlog`** keeps every robot-agnostic record of version 1 with the same fields: `KA`, `JC`,
`FR`, `SS`, `JS`, `UP`, `OM`, `TK`, `HD`, and `PQ`, which is recorded and refused, because a serial-chain
robot has no arm power yet. `JC`'s `outcome` is `A` or `S`. Its targets are `motor:value:speed`:
radians for an arm joint, the 0..1 opening fraction for a hand. The speed is ignored, because the
shaper's limits set the speed. The relay records (`RO`, `RI`, `TQ`, `PK`, `PS`) do not occur. Added:

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `AO` | `t` `targets` | The targets an accepted command sent the arm backend, after the soft-limit clamp: `motor:value;...` |
| `QS` | `t` `sensed` `joints` | The arm's measured state: `motor:value;...` for every motor (radians; a hand's 0..1 fraction), measured at `sensed`, written at `t`. Every 4 ms of the backend's own 1 ms steps, so `sensed` is evenly spaced even when `t` is not. From the simulated arm it is the tracked position without the reading noise |

**The truth** for motor `m` is its `QS` values at their `sensed` times, never the frames. No unit
conversion and no zero offsets: the values are the profile's joint coordinates.

### The world beside the arms (docs/adr/0031 amendment 2)

When RobotHost runs with `--scene` (`just isaac-host`, `just fr3-sim-host`, both by default with
`core/Scenes/fr3-duo-bench.json`), there are objects beside the arms: a work table and obstacles
from the scene file, placed by RobotHost from seeded layouts. In Isaac they collide with the arms, and a
movable one (scene file version 2, ADR 0031 amendment 4) is a dynamic body an arm can push or knock over,
so between placements `WO` follows it wherever physics takes it; beside the simulated arm (`sim-host`)
nothing collides and nothing moves. Simulated sessions only: the real robot has no world.
Such a session has in addition:

- **`scene.json`**: a byte-for-byte copy of the scene file RobotHost ran, hashed in `files.sha256`.
- **`session.json`'s `scene`**: `{"name", "file": "scene.json", "sha256", "seed"}`. The sha256 is the
  file's, and the seed is the one layout 1 was drawn from (layout *n* uses `seed + n − 1`).
- A session on a **scanned table** (ADR 0041, `--scan`) has **`world.tscan`** in place of `scene.json`: the scan file itself,
  whole, hashed the same way; `scene.file` names it, `scene.name` is the scan's id, and the seed is 0 (nothing is drawn: every
  thing starts where it was scanned). A thing's id is its place in the file's table plus 1, and its pose is its bounding box's
  middle with the turn since the scan. A reset of everything is one `WP` with id 0.
  When RobotHost follows the live scan (`--live-reports`), two files more, both in the checksums and both one JSON object a line:
  **`live.jsonl`**, every report as it came, with `arrived_ticks`, `shift_ticks` (what makes its picture's time a tick of this
  machine) and `report` (its number here) before its own keys, or `{"arrived_ticks", "bad": why, "line"}` for one that counted for
  nothing; and **`corrections.jsonl`**, one line per thing of every decision: `ticks` (decided) and `answered_ticks`, `corrector`,
  `report`, `id`, `part`, `kind`, `reason`, `batch` (one batch is carried out whole or not at all), `asked` and `got` as
  `[x, y, z, qw, qx, qy, qz]` (`got`: where it stands after the answer, also after a refusal; null when the simulation was not
  asked), `outcome`, `why` (the simulation's own word) and `stopped_by` (the thing the refusal is about, or null).
- **`session.json`'s `armServer`** (any session behind an arm server, scene or not): `{"kind",
  "description"}`, the server's own account of itself: Isaac's version, the physics rate, drive gains and
  efforts, and the scene it built.

**`robothost.jlog`** gains these records. Poses are `x:y:z:qw:qx:qy:qz` in the robot's base frame (metres,
Z up, the profile's frame); `sensed` is on the host's clock, like `QS.sensed`.

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `WL` | `t` `layout` `seed` [`ids`] | A new layout was drawn: at start, on NEW LAYOUT, or on a reset. Also written once when a session opens, for the layout in force. For a scene whose objects are a pool (docs/adr/0037 decision 3, `jetrover-bench` since 2026-11-15), `ids` (`id;id;...`, file order) are the objects the layout put on the table; the others are parked. A layout object the backend gives no spot after its redraws is parked too, and `WL` is written again. So it is when an `unpark` edit stands a parked object on the table (a replay's `add`, since 2026-11-23: `ids` then list it while it stands there) and when reset-layout parks it again. A pool with `sizeMin` and `sizeMax` (docs/adr/0037 amendment 2) also draws each movable object's size: every object is parked (`WP` `park`), resized on the shelf (`WZ`), and the drawn ones placed |
| `WP` | `t` `request` `cause` `id` `pose` `outcome` | A placement settled. `cause`: `layout`, `headset`, `reset` or `park` (a pool's object left out of the layout, stood on the bridge's hidden shelf whatever pose was asked: 5 m below the floor and 17 m out, beyond every camera and arm). `outcome`: `applied`, `overlaps-arm`, `overlaps-object`, `outside-region`, `unknown-object`, `not-movable`, `arm-touching`, `busy`, `invalid-pose` or `timed-out`. `pose` is where the object is now, which for anything but `applied` is where it already was |
| `WO` | `t` `sensed` `revision` `objects` | Where every object was: `id:pose;...`, a parked one at its shelf pose (z about −5 m). Written when a session opens, when any object moves more than 0.1 mm or 0.05°, and otherwise once a second. `revision` counts the placements the backend has applied |
| `WF` | `t` `snapshot` `sensed` `parts` | A world frame sent to the headset (50 Hz): the snapshot it carried and when that was sensed |
| `WE` | `t` `sequence` `op` `id` `pose` `outcome` | An edit from the headset, or from `joint-drive`. `op`: `move`, `new-layout`, `reset-object`, `reset-layout`, `resize` (whose pose's x is the asked size factor, docs/adr/0034 amendment 6), `park` (one object off the table for a replay, stood on the shelf as a layout's parked objects are until a reset brings it back; only `joint-drive` sends it, docs/adr/0038 decision 2, since 2026-11-22) or `unpark` (one object the layout left out stood on the table at the pose for a replay's `add`, placed as a reset places one and listed in `WL` until reset-layout parks it again; only one the headset may move; only `joint-drive` sends it, since 2026-11-23). Written `pending` when it arrives, then again with its outcome |
| `WZ` | `t` `revision` `id:factor;...` | Every object's size factor on the scene file's size, as the backend reports it (docs/adr/0034 amendment 6): in the preamble and on change. Absent before 2026-11-08: every object at its file size. A `WP` with cause `resize` is a resize's answer |
| `WC` | `t` `sensed` `contacts` | Contacts between the arms and objects, `arm:link:object:forceN;...` (object 0 is the table); empty when they end. Only when the arm server reports them: the Isaac JetRover bridge does since 2026-11-14 (docs/adr/0036 amendment 1), sent the physics step the touching (link, object) pairs change and every 20 steps while one lasts. There `arm` is 0, `link` the index of the link in the URDF's `<link>` order (`robot/jetrover/urdf/jetrover.urdf`; 255 for a body naming none), `object` the scene object's id, and `sensed` CLOCK_MONOTONIC at that step, the clock the renderer stamps frames' `stateSensed` with. Since docs/adr/0038 (2026-11-22) a link touching any scene surface (the table, the bench beside it, the floor) is reported too, as object 0, by the same rule as an object (a contact point within 1 mm, or an impulse; docs/adr/0036 amendment 4); one link on two surfaces is one entry, their forces summed. The robot's base never is: PhysX filters it against the surfaces. Before that, contacts with the table were not reported. Contacts between objects are not reported |

**A mixed pool's layouts** (docs/adr/0038 decision 3; `core/Scenes/jetrover-mixed.json` and its held-out family
`jetrover-mixed-holdout.json`, since 2026-11-22). No new record. Each object of the scene file (`scene.json`) has a `role`:
`obstacle` (0-3 a layout, centred anywhere over the arm's reachable band, `reachMin`-`reachMax` m from the base's axis within
`reachBearing` rad of straight ahead), `stand` (a box an obstacle is raised on), `plank` (a box held up on its `supports`, the
ids of one or two boxes of role `support` under its ends: an overhang), or `distractor` (2-6 a layout, in `distractorRegions`,
its footprint no nearer the base's axis than `distractorReach`, beyond every pose of the arm). Read with it:
- `WL` lists every object on the table, stands, planks and supports too.
- `WO` poses are where the objects stand: an obstacle on a stand, or a plank, has its centre above the table (`z` more than
  1 mm over half its height above the table top); the stand under an obstacle is the `stand` whose top its bottom sits on.
- `WZ` factors apply to every axis of the file's `size`, and in a mixed pool they are drawn for each object with `steps`
  (boxes and cylinders, fixed ones too: posts, stands, planks, supports); scans keep their size (factor 1).
- The layout is therefore the scene file (by its sha256), the `WL` seed and ids, the `WZ` factors and the first `WO`.
- A part of a stand or of a plank's supports that the backend refuses leaves the layout with its whole group (`WP` `park`,
  `WL` written again); a lone obstacle or distractor is redrawn first, as in any pool.

**Objects are not the truth for the arm.** An arm stopped by an obstacle shows up as `QS` falling short
of `AO`, never in the joint records themselves.

### Isaac's rendered frames (docs/adr/0032 decisions 5 and 6)

Behind `just isaac-host`, Isaac's renderer follows the same control file and writes the session's frames. RobotHost waits
for its trailer (`--auto-record-writer isaac:60`), checks its `FS` lines, and lists every file under `isaac/` in
`files.sha256`, so `sha256sum -c` covers the frames. A session from it has, in addition:

| File | What |
|---|---|
| `isaac.jlog` | the renderer's log: a `JSES` header (writer `isaac`, CLOCK_MONOTONIC nanoseconds, RobotHost's clock), the records below, an `FS` line per file under `isaac/`, an `END` trailer (records, drops, sha256 of every line before it). A second renderer in the same session continues in `isaac.2.jlog`, with `.2` sidecars |
| `isaac/<camera>.<stream>.frames` | the frames: `TFRM`, uint16 version 1, uint16 0, then records, each a uint32 little-endian length and that many bytes |
| `isaac/backdrops.json` | every backdrop image the session showed: sha256, Open Images id, licence (CC BY 2.0), author, title, pages (an empty list for a scene with no backdrops) |
| `isaac/depth_model.json` | for a renderer run with a depth model (docs/adr/0039, since 2026-11-25; `--depth-model`): the model in force, as read (`spec`), its file name (`source`) and the sha256 of its canonical JSON that `FM` names |
| `isaac/views.json` | for a renderer run with view cameras (docs/adr/0038 "V, views", since 2026-11-25; `--views`): the views spec in force, as read (`spec`), its file name (`source`) and the sha256 of its canonical JSON that `VS` names. A spec may hold out a region of viewing directions (since 2026-11-25, docs/adr/0038 V, "Views in safety batches"): `spec.heldOut` is `{"azimuthDeg": [a0, a1], "elevationDeg": [e0, e1]}` and `spec.split` is `train` (no view's direction in it: `safety.json`) or `test` (every view's direction in it: `safety-holdout.json`). A view is in the region when its `VW` draw's azimuth and elevation satisfy (azimuth − a0) mod 360 ≤ a1 − a0 and e0 ≤ elevation ≤ e1 (`teleop_isaac.views.split_of`); a spec without `heldOut` (`recon`) makes no such promise, and its views can fall anywhere. No record changed for it |
| `isaac/environment.json` | for a scene with an `environment` (docs/adr/0037 decision 2): every HDRI room the session showed, with its Poly Haven id, name, sha256, authors, licence (CC0), pages and mean luminance, the scene's `meanRadiance`, and every texture its shapes, surfaces and clutter wore (`textures`: id, class, name, authors, licence, page, real size, `source`; one `teleop_isaac.materials` made itself, from a seed, has no page and says so in its `source`) |

The streams are the scene file's `cameras[].record`. For `fr3-duo-bench` (docs/adr/0032 amendment 3) there are four
cameras, two third-person ones that stand still (`third-left`, `third-right`) and one on each wrist (`wrist-left`,
`wrist-right`), each recording `rgb`, `depth` and `mask`, so 12 streams (`third-left.rgb`, ..., `wrist-right.mask`).
Sessions from before 2026-11-04 have `head.rgb`, `head.depth`, `head.mask` and `third.rgb`.
- **`rgb`** is a JPEG at the camera's `recordQuality` (92).
- **`depth`** is a 16-bit PNG of the distance to the image plane in millimetres, with 0 where nothing was hit.
- **`mask`** is a 16-bit PNG of stable ids (`ID`).

With view cameras (docs/adr/0038 "V, views"), the streams also include `view<k>.rgb`, `view<k>.depth` and `view<k>.mask` for
`view0`, `view1`, ..., in the same encodings and with the same mask ids. A view camera is not a `CM` camera: it has `VW`, and
`VP` when it moves. A reader that knows only `CM` skips the views' parts of `VF` and the `VS`, `VW` and `VP` records.
The safety datasets' builder (`robot/lerobot`, `teleop_lerobot safety-build`) is such a reader unless asked `--views`: then
it reads the last `VS` and that change's `VW`, and a moving camera's pose at a recorded frame from that frame's `VP`, and takes
each view's streams from the same `VF` as the `CM` cameras' (robot/lerobot/README.md).

With a depth model (docs/adr/0039, `--depth-model`), the streams also include `<camera>.depth_femto` for each camera the model
names (`third-left`, `third-right` with the shipped `femto-nfov`), and with its `views` option `view<k>.depth_femto`: the depth
an Orbbec Femto Bolt would record there, a 16-bit PNG in millimetres with 0 where the sensor gives nothing (out of range, no
return, outside its illumination, or invalidated at an edge, at low signal, at grazing incidence or by a dropout). Its image
is its own camera's, described by an `FM` record, not `CM`'s: for the model's geometry `sensor` the depth sensor's raw image
(its own pose, 32 mm from the colour camera, its own intrinsics and lens distortion), for geometry `same` the camera's own
pinhole. `<camera>.depth_femto_aligned`, when the model asks for it, is the same depth warped into the colour camera's image
(`CM`'s intrinsics and pose; Z in the colour camera's frame), as the Femto's SDK aligns depth to colour. The exact `depth`
stream is recorded as before and unchanged. A reader that knows only `CM` skips these parts of `VF` and the `FM` records.

**Depth and masks are privileged simulator labels:** never a model input that a real robot could supply.

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `IV` | `isaacVersion` `fps` `recordEvery` `renderLag` `lagAgreement` `lagSamples` | The renderer: its rate, every how many frames it records, and its render lag in frames as measured at start-up (it records only when the lag agreed in ≥ 99.5% of samples) |
| `RX` | `renderer` `antiAliasing` `subframes` `motionBlur` [`samplesPerPixel`] | How the frames were rendered (since 2026-11-14, docs/adr/0036 amendments 1 and 2): Isaac's renderer, its anti-aliasing (3 DLSS, 4 DLAA), how many times each pose was rendered before it was read, 1 if motion blur was left on, and since 2026-11-15 the real-time path tracer's samples a pixel. The settings are set once the stage has loaded and checked. Before 2026-11-15 an `antiAliasing` of 0 was asked for and not kept: those frames are DLSS Performance. Absent before 2026-11-14: Isaac's defaults, DLSS Performance and one render a frame, which smear a moving camera's frames |
| `SC` | `scene` `sha256` | The scene file it built (the same file as `scene.json`) |
| `CM` | `camera` `width` `height` `fx` `fy` `cx` `cy` `near` `far` `x` `y` `z` `qw` `qx` `qy` `qz` `mount` `streams` `poseFrame` | One per camera. A pinhole with no distortion, pixel centres at +0.5. The pose is the USD camera's: it looks along its −z with +y up, so a point projects to `u = cx + fx·x_c/(−z_c)`, `v = cy − fy·y_c/(−z_c)`. `mount` is the URDF link it is fixed to, or empty for a camera fixed in the room. `poseFrame` says what the pose is in: `base`, the robot's base frame; or `mount`, the mount link's URDF frame, for a camera that moves with the arm (a wrist camera), whose pose at a frame is that link's forward kinematics at the frame's `QS` state times this pose. Absent (sessions before 2026-11-04): `base`. For a scene file with an `appearance` section that moves the cameras (docs/adr/0038 "A, appearance", since 2026-11-23), the pose is the one the session's frames were rendered from: the scene file's, moved by the change's jitter (`CJ`) |
| `ID` | `id:label;...` | The masks' stable ids: 1 `left_arm`, 2 `left_hand`, 3 `right_arm`, 4 `right_hand`, 5 `head`, 6 `mount`, 10 `table`, 11 `bench`, 12 `floor`, 13 `mat`, 14 `screen`, 15 `clutter` (since 2026-11-17: every piece of the flat clutter on the table, `CL`), and `100 + n` for scene object `n`. 0 is anything unlabelled |
| `BK` | `t` `change` `seed` `images` | The backdrop shown from now on: change 0 at the renderer's start, then one per session it closes. `images` is `surface:sha256:imageId;...`, one per mat and screen of the scene file's `backdrops` in its order (`mat`, `floor`, `far`, `back`, `left`, `right` for `fr3-duo-bench`), drawn by `backdrops.pick(images, seed, change, count)`. Sessions before 2026-11-04 have `matSha256` `matImageId` `screenSha256` `screenImageId` instead |
| `EN` | `t` `change` `seed` `hdri` `sha256` `yawDeg` `intensity` `settleFrames` `brightness` `gains` | The room shown from now on, for a scene with an `environment` (docs/adr/0037 decision 2, since 2026-11-15): the same `change` and `seed` as `BK`, the HDRI's Poly Haven id and file sha256 (its attribution is in `environment.json`), its turn about the vertical in degrees, and the dome light's intensity. That intensity starts at the scene's `meanRadiance` over the HDRI's mean luminance; with a `targetBrightness`, the renderer then meters the first still camera's image and corrects it toward that, as a camera's auto-exposure would (at most 3 steps, within 0.25-4x of the start). Then how many frames it rendered, unrecorded, before the room had settled, and the metering camera's mean brightness (0-255) at the end. `gains` is each camera's own exposure, `camera:gain;...` in linear light: every camera but the metering one meters its own image the same way when the room changes (the arm at rest between takes) and keeps that gain for the session (0.25-4, applied to the 8-bit colour through a table in linear light; depth and masks are untouched), as a camera with its own auto-exposure, locked per take, would. Drawn by `environments.pick(hdris, seed, change, yawDeg)`. Empty `hdri` when no rooms were fetched: a plain dome |
| `MT` | `change` `materials` | The real material each simple shape wears from now on (docs/adr/0037 amendment 5, since 2026-11-16), `id:texture;...`: a Poly Haven texture id from `teleop_isaac.materials`, drawn with the room at each change. The textures' attribution is in `environment.json` (`textures`) |
| `LK` | `change` `looks` | The look each surface, and each simple shape the scene gives looks, wears from now on (docs/adr/0037 "Surfaces and flat clutter", since 2026-11-17), `name:look;...`: a surface's id (`table`, `bench`) or an object's name, and one of the scene file's `materials.looks` (a texture with its desaturation, tint and roughness; for a surface the file gives one texture, that texture's id). Drawn at each change by the looks' weights, a surface's from `random.Random("teleop-surface:<seed>:<change>:<surface>")`, an object's from `"teleop-object-look:<seed>:<change>:<name>"`, with `BK`'s seed. A look whose texture was not fetched is left out of the draw. The textures' attribution is in `environment.json` |
| `CL` | `change` `pieces` | The flat clutter on the table from now on (the same section, since 2026-11-17), `kind:x:y:yaw;...`, one per piece in the order they went down: a sheet's or bag's centre and turn, a cable's midpoint along its length and its direction there, in m and rad (0 to 2 pi) in the robot's base frame. Drawn by `teleop_isaac.clutter.draw(clutter, seed, change)`, a pure function of the scene file's `clutter` section, `BK`'s seed and the change, which also gives each piece's full shape (a stack's sheets, a cable's curve, a bag's wrinkles). The renderer alone draws it, nothing taller than 6 mm, which no accepted arm pose can touch: no body in the bridge, nothing in `WO`, `WC` or the planner. Its mask id is 15 `clutter`. Absent for a scene with no `clutter`; empty when nothing went down |
| `LT` | `change` `domeKelvin` `exposure` `key` | The light from this change on (docs/adr/0038 "A, appearance", since 2026-11-23), for a scene file whose `appearance` section has `lighting`: the colour temperature in kelvin of every light the scene file lists (the HDRI dome), empty when the section does not vary it (the light stays white); the brightness (0-255) the metering aimed for instead of the environment's `targetBrightness` (empty: that target; `EN`'s `brightness` is what it reached); and the key light the section adds, `azimuthDeg:elevationDeg:intensity:kelvin:angleDeg`: where it shines from in the robot's base frame (azimuth from +x toward +y, elevation above the horizon), its intensity in the light's own units (the drawn multiple of the environment's `meanRadiance`), its colour temperature (empty: white) and its angular size in degrees; empty when there is none. Drawn by `teleop_isaac.appearance.lighting` from `BK`'s seed and the change. Absent without that section |
| `CJ` | `change` `jitters` | Every camera's offset from the pose the scene file gives it, from this change on (the same section's `cameras`): `camera:dx:dy:dz:pitchDeg:yawDeg:rollDeg;...` in `CM` order. A shift in metres along the camera's own x (right), y (up) and z (backward; a USD camera looks along its -z), then a turn in degrees about its x (tilt), then its y (pan), then its z (roll), each about the axis as the turns before left it. `CM` already holds the pose that results (a mounted camera's in its mount link's frame, where the same offset gives the same pose in the room), so this record is for analysis. Drawn by `teleop_isaac.appearance.camera_jitter` from `BK`'s seed, the change and the camera's id. Absent without that section |
| `OA` | `change` `objects` | Each scanned object's colour from this change on (the same section's `objects`): `id:method:brightness:desaturation:r:g:b;...` by object id. Its albedo is mixed toward its own luminance by `desaturation`, then multiplied by the tint `r g b` (a slight colour cast whose Rec. 709 luminance is 1) and by `brightness`. `method` is the network that was changed: `omnipbr` (OmniPBR's `albedo_desaturation`, `diffuse_tint` and `albedo_brightness`: the YCB objects), `mtlx` (two MaterialX nodes in front of the surface's `base_color`, `ND_saturate_color3` then `ND_multiply_color3`: the Poly Haven models) or `preview` (a UsdPreviewSurface's colour texture `scale`, which takes no desaturation, so the record says 0). Drawn by `teleop_isaac.appearance.object_colour` from `BK`'s seed, the change and the object's id. Simple shapes keep their looks (`LK`). Absent without that section |
| `VS` | `change` `seed` `sha256` `count` | The view cameras in force from this change (docs/adr/0038 "V, views", since 2026-11-25): for a renderer run with a views spec (`--views`, or the scene file's Isaac-only `views` section), the same `change` and `seed` as `BK`, the sha256 of the spec's canonical JSON (the spec is `isaac/views.json`) and how many cameras. Written at each change and in every session's preamble. Absent without views |
| `VW` | `change` `camera` `width` `height` `fx` `fy` `cx` `cy` `near` `far` `x` `y` `z` `qw` `qx` `qy` `qz` `streams` `mode` `draw` `gain` `motion` `broken` | One view camera (`view0`, `view1`, ...) from this change on, after `VS`. The intrinsics and the pose are as `CM`'s: a pinhole with no distortion, pixel centres at +0.5, and the USD camera's pose (looking along its −z with +y up) in the robot's base frame. `streams` as `CM`'s. `mode` is `static` (the pose holds for the session), `moving` (the pose is the centre of its loop; each frame's pose is in `VP`) or `fixed` (since 2026-11-25: a camera the spec places itself, static, the same every session unless the spec gives it a small per-take jitter; its `draw` azimuth, elevation and distance are derived from where it stands and the look-at point it was given, and `attempts` is 0). `draw` is what `teleop_isaac.views.draw` drew from `BK`'s seed, the change and the camera's index: `hfovDeg:azimuthDeg:elevationDeg:distanceM:rollDeg:tx:ty:tz:attempts`. The camera stands `distanceM` from the look-at point `t` at that azimuth (from +x toward +y) and elevation, rolled `rollDeg` about its optical axis. `attempts` counts the candidates drawn until one passed every rule, or is −1 when none did and the one that broke the fewest was kept. `gain` is the camera's own exposure gain, as `EN`'s `gains`. `motion` is empty for a static camera; for a moving one it is `periodS:azAmpDeg:elAmpDeg:distAmpM:targetAmpM:phi1:phi2:phi3:phi4`: its azimuth, elevation and look-at point vary by sin(ωt+phi), and its distance by sin(2ωt+phi3), with ω = 2π/periodS and t the render frames since the change over `IV`'s fps. `broken` lists the view rules a fixed camera breaks, `rule;...` (`body`, `arm`, `surface`, `floor`, `ceiling`, `walls`, `in_frame`, `visible`, `cover`, `separation`): a warning only, since a fixed camera is never moved; empty for every other camera, which passed them all (absent in records from before 2026-11-25: empty). Absent without views |
| `FM` | `camera` `stream` `geometry` `width` `height` `fx` `fy` `cx` `cy` `pixelCentre` `distortion` `minM` `maxM` `x` `y` `z` `qw` `qx` `qy` `qz` `poseFrame` `sha256` `offsetMm` `scale` | One per modelled depth stream (docs/adr/0039, since 2026-11-25), in every session's preamble, for a renderer run with `--depth-model`: the camera it belongs to (a `CM` camera, or `view<k>` with the model's `views` option) and the stream (`depth_femto` or `depth_femto_aligned`). `geometry` is `sensor` (rendered from the Femto's depth sensor: its pose is the camera's `CM` pose composed with the model's depth-to-colour extrinsic), `warp` (since 2026-12-01: the camera's own exact depth moved on the CPU into the depth sensor's pose and raw grid, as `sensor`'s pose and camera model; raw pixels outside the colour camera's view are 0), `same` (the camera's own exact depth: `CM`'s or `VW`'s intrinsics and pose) or `aligned` (the sensor's depth warped into the colour camera: `CM`'s intrinsics and pose). The camera model is OpenCV's: `fx` `fy` `cx` `cy` in pixels with pixel centres at `pixelCentre` (0: integer coordinates, the device's own convention, for `sensor` and `warp`; 0.5, as `CM`, otherwise) and `distortion` OpenCV's rational model `k1:k2:k3:k4:k5:k6:p1:p2` (empty: none). `minM` `maxM` are the mode's hard range. The pose is as `CM`'s (a USD camera looking along its −z with +y up) in `poseFrame`'s frame (`base`, or `mount` for a camera on a link; a view camera's is its `VW` pose, moved by `VP` when it moves). `sha256` names the model (`isaac/depth_model.json`). `offsetMm` and `scale` are this take's systematic error for the camera (depth is the exact depth times 1 + `scale`, plus `offsetMm`, plus a smooth field and noise), drawn from `BK`'s seed, the change and the camera. Absent without a depth model |
| `VP` | `frame` `stateSensed` `poses` | Each moving view camera's pose at recorded frame `frame`, `camera:x:y:z:qw:qx:qy:qz;...` (as `VW`'s), written just before its `VF` with the same `stateSensed`. This is the pose set lag − 1 render frames before the frame was read: Isaac applies a camera's transform one frame sooner than the posed links. Absent when no view camera moves |
| `OL` | `sensed` `revision` `objects` | Where the objects are, `id:x:y:z:qw:qx:qy:qz;...`, at the start and whenever the world's revision changes |
| `VF` | `t` `frame` `stateSensed` `flags` `parts` | One recorded frame. `stateSensed` is the `sensed` of the `QS` state the frame shows, so frames join the arm's truth exactly. `flags` holds `B` while a new backdrop or room may still be settling (the render lag after a swap). `parts` lists `stream:offset:length;...` into the sidecars, the offset being the payload's first byte |
| `FD` | `t` `frame` `reason` | A frame not recorded (`writer-behind`, `encoder-behind`, `<camera>-no-image`), or since 2026-11-25 one stream of it (`<camera>.depth_femto-no-image`: the depth sensor's render was not there; the frame's other streams were recorded) |
| `RH` | `t` `fps` `stateAgeMs` `firstSkipped` `lastSkipped` `recordSkipped` `skipped` | Renderer health, every 5 s. `skipped` is every camera's feed frames skipped, `n;n;...` in `CM` order (absent before 2026-11-04); `firstSkipped` and `lastSkipped` are its first and last |
| `ML` | `t` `frame` `why` `inView` `missing` `relabelled` `unlabelledPx` | The renderer's mask check (docs/adr/0038 "A, appearance", masks; since 2026-11-24). It covers 6 recorded frames from the take's start (`why` is `take`), an unpark (`unpark`), a resize (`resize`) or a relabel (`recheck`), joined with `+` when one window restarted another. `inView` lists the objects on the table whose centre a still camera sees with nothing nearer in its depth there, `n;n;...`. `missing` lists those with no pixel of their id (`100 + n`) in any mask over the window. `relabelled` lists those whose label the renderer then cleared and set again (once a take each). `unlabelledPx` is each mask camera's pixels a frame drawn with no stable id, `camera:px;...`: Isaac's UNLABELLED, or a label `ID` does not name, which means a lost object label or a robot part with no mask class. An object in `missing` has 0 in its frames' masks until its relabel shows. Absent before 2026-11-24 |
| `ER` | `t` `reason` | Why the session's frames ended early (a nearly full disk: below 20 GB free, an I/O error) |
| `FS` | `file` `bytes` `sha256` | One per file under `isaac/`, written before the trailer |

**The JetRover in Isaac** (docs/adr/0034) records version-1 sessions (`session.json` version 1) with `source: isaac`. The
bridge stands in for the driver, and since 2026-11-09 it writes the session's `driver.jlog` too: its emulated reads,
cycles, commands and moves (docs/adr/0035 N4). Its renderer writes the same `isaac.jlog`, with three cameras
(`third-left`, `third-right`, `wrist`, the wrist's `mount` `wrist_link`; `gripper_link` before docs/adr/0034 amendment 10), mask ids 7 `arm` and 8 `hand` instead of the
FR3's sided ones, and one more record, because a JetRover session has no `QS` to join. Since 2026-11-15 (docs/adr/0037 P1)
`jetrover-bench` has no backdrops: its table and bench were a plain grey, a grey laminate from 2026-11-16 and a look drawn
per take from 2026-11-17 (`LK`), with flat clutter on the table (`CL`, mask id 15); the room around them is an HDRI (`EN`,
`environment.json`) and the floor is not drawn, so no frame has the `floor`, `mat` or `screen` mask ids, and depth is 0
wherever a ray reaches the room. Since 2026-11-21 (docs/adr/0037 "Raised clutter") its pool also holds desk clutter the arm can
hit, ids 60-65 (a roll of tape, scissors, pliers, two screwdrivers, a phone, a pen): scene objects like the others, in `WL`,
`WO`, `WC` and `SZ` and masked as `100 + n`, the phone's and the pen's looks in `LK`. The JetRover's own records:

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `SZ` | `revision` `sizes` | Every scene object's size factor on the scene file's size, `[[id, factor], ...]` (docs/adr/0034 amendment 6): in the preamble and whenever the bridge reports a change. 1 is the file's size; a shape's every dimension is multiplied by it |
| `VQ` | `frame` `stateSensed` `values` | The joint values frame `frame` was posed with, `joint:value;...` by URDF joint name, sorted, radians (each gripper finger in metres), written just before its `VF`, with the same `stateSensed`. For the JetRover that stamp is the bridge's time (CLOCK_MONOTONIC, RobotHost's clock on the same machine) of the physics state it posed, not of a relay reading: the readings RobotHost records (`RI`) trail the physics by up to a driver cycle (20 ms) |

**A frame whose `stateSensed` has no `QS`** comes from the session's last tenth of a second or so. That is after RobotHost
closed the session and before the renderer noticed; skip it. `just isaac-record-check` measures how many there are (0.4%
of the frames of a 73 s session on 2026-11-03, with the control file read every 0.5 s; it is read every 0.1 s since).

### The robot's camera (docs/adr/0014 amendment 3)

On the real JetRover, `Teleop.CameraHost` follows the same control file and records the camera. RobotHost waits for its
trailer (`--auto-record-writer camera:30`), checks its `FS` lines and lists `camera/` in `files.sha256`. Frames go only
into takes (a `session.json` with a `scenario`, docs/adr/0033), unless CameraHost runs with `--record-frames all`. Any
other session gets a `camera.jlog` with a header and a trailer and nothing between. A session with frames has, in
addition:

| File | What |
|---|---|
| `camera.jlog` | CameraHost's log: a `JSES` header (writer `camera`, CLOCK_MONOTONIC nanoseconds, RobotHost's clock), the records below, an `FS` line per file under `camera/`, an `END` trailer. After a restart in the same session, `camera.2.jlog` with `.2` sidecars |
| `camera/front.rgb.frames` | the frames, as `isaac/`'s sidecars (`TFRM`, uint16 version 1, uint16 0, then uint32 little-endian length-prefixed records): each the camera's own MJPEG frame, unchanged |

| Tag | Fields after the tag | Meaning |
|---|---|---|
| `CM` | `camera` `width` `height` | The camera, `front`, and its frame size. No intrinsics or pose: none are calibrated |
| `VF` | `t` `frame` `stateSensed` `flags` `parts` | One recorded frame, as `isaac.jlog`'s. `t` is when it was queued for writing. `stateSensed` is the frame's `captureTicks`: the V4L2 start of exposure on CLOCK_MONOTONIC (docs/adr/0014 §4). `flags` is empty. `parts` is `front.rgb:offset:length` |
| `FD` | `t` `frame` `reason` | A frame not recorded: `writer-behind` (the disk fell behind), or `unstamped` (no capture stamp on CLOCK_MONOTONIC, so nothing could join it). It was still streamed |
| `ER` | `t` `reason` | Why the session's frames ended early (the disk below its floor, an I/O error) |
| `FS` | `file` `bytes` `sha256` | One per file under `camera/`, written before the trailer |

## Versioning

Readers reject an unknown version. A change adds a version, and the reader keeps reading every
version a recording still uses.
