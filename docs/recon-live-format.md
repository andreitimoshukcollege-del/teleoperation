# The live scan's report, version 1 (`live.jsonl`)

The live scan (ADR 0040 amendment 20) says of each thing of a scan file whether it is still where the scan has it, with every
pair of pictures of the two fixed Femtos. It writes one JSON object per line, one line per pair. A program that follows the
real table reads these lines, for example a simulation of the scan.

**The report only says what was measured.** It never says what to show. Where the pictures don't tell, it says so.

| Side | Code |
|---|---|
| format, writer, reader | `robot/recon/teleop_recon/live/report.py` (`check`, `Writer`, `read`) |
| the run that writes it | `python -m teleop_recon live` (`robot/recon/README.md`, "The live scan") |
| the scan whose parts it names | a `.tscan` file, docs/recon-scan-format.md |

`Writer` checks every line before it writes it, and `read` checks every line it reads. A line that breaks a rule raises
`ReportError`. Each line is flushed as it is written. A reader that follows the file takes a line only when its newline is
there.

## An example

One line of a run on a simulated table, spread over several lines here and cut down: three of its things, and the new
thing's points and hull replaced by a small tetrahedron.

```json
{"format": "teleop-live-scan", "version": 1,
 "scan_sha256": "f1bf4779fdf688053e43a4dff56e1b5a0d482e3d3d76e7dc64a7c6543534a837", "n": 210,
 "picture_time": 4410140706848, "picture_time_local": 4410140706848,
 "joints": [[1, 0.0168], [2, 1.5876], [3, -1.4095], [4, -2.0064], [5, 0.0922], [10, 0.0057]],
 "person": false,
 "picture_age_ms": {"left": 83.9, "right": 117.5},
 "report_time": 4410224656301,
 "things": [
   {"part": "brown_box", "state": "gone", "pose": null, "other_poses": [], "error_mm": null, "error_deg": null,
    "free_axis": null, "seen": 0.0, "moving": false, "new_id": null, "built": null},
   {"part": "blue_box", "state": "there", "pose": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]], "other_poses": [],
    "error_mm": 3.0, "error_deg": 1.0, "free_axis": null, "seen": 0.698, "moving": false, "new_id": null, "built": null},
   {"part": "brown_box_2", "state": "moved",
    "pose": [[0.887233,0.4612508,0.0080829,-0.0571099],[0.4612839,-0.8872483,-0.0027631,0.2497794],
             [0.005897,0.0061801,-0.9999635,-0.3681697],[0,0,0,1]],
    "other_poses": [[[-0.8992742,-0.437384,-0.0010763,0.7756804],[-0.4373652,0.8992067,0.0117911,0.2089856],
                     [-0.0041894,0.0110742,-0.9999299,-0.3654876],[0,0,0,1]]],
    "error_mm": 24.94, "error_deg": 1.37, "free_axis": null, "seen": 0.953, "moving": false, "new_id": null, "built": null}],
 "new": [
   {"new_id": 3,
    "points": [[0.3865,0.19,-0.17],[0.54715,0.2,-0.17],[0.47,0.14399,-0.175],[0.47,0.2,-0.16467]],
    "hull": {"vertices": [[0.3865,0.19,-0.17],[0.54715,0.2,-0.17],[0.47,0.14399,-0.175],[0.47,0.2,-0.16467]],
             "faces": [[0,1,2],[0,3,1],[0,2,3],[1,3,2]]},
    "built": null, "could_be": ["brown_box"]}]}
```

## Frame, units, clocks

- **Places** are in the scan's `base_link`, metres: x forward, y left, z up (docs/recon-scan-format.md). The fixed cameras
  stand where the scan put them (its `registration`).
- **A pose** is a 4x4 matrix, a list of four rows. It moves the part's mesh, as its scan file has it, to where the thing is
  seen: `p_now = R p_scan + t`. It is not a pose of the thing's middle.
- **Times** are whole nanoseconds on the robot's monotonic clock, the one of the joint states.
- **All numbers are finite.** There is no NaN.

## A report's fields

| Field | Meaning |
|---|---|
| `format`, `version` | `"teleop-live-scan"`, 1 |
| `scan_sha256` | of the `.tscan` file whose parts the report names. Compare it with the file you have loaded |
| `n` | the report's number: 0, 1, 2, ... in this file |
| `picture_time` | ns, when the pictures were taken; the later of the two. It never goes back |
| `picture_time_local` | ns, the same moment on the monotonic clock of the machine that runs the live scan. With `--source` the live scan measures the robot's clock against its own for it, over the network; from a recording it equals `picture_time` |
| `joints` | `[[motor id, value], ...]`: the arm's joints of the newest picture, with which the arm was taken out of the pictures. Radians; motor 10, the gripper, 0 to 1 |
| `person` | true while something that is neither the robot nor a thing is over the table: it comes in from beyond the table's edge, or it keeps moving |
| `picture_age_ms` | per camera id, how old its picture was when the report left, ms; `null`: no picture of that camera in this pair |
| `report_time` | ns, when the report left. With `--source` it is the robot's clock at that moment, as the live scan measures it; in a replay it is `picture_time` plus the time this step took |
| `things` | every known thing, below |
| `new` | what stands there that the scan doesn't have, below |

### `things`

First every part of kind `object` of the scan, always all of them, in the file's order. After them the new things that got a
finished part, in the order they got it. A thing is never dropped from the list. Other parts (table, wires, room) are not
followed.

| Field | Meaning |
|---|---|
| `part` | the part's name in its scan file |
| `state` | `there`, `moved`, `gone`, `hidden` or `unsure`, below |
| `pose` | 4x4. The identity for `there`, the new place for `moved`, else `null` |
| `other_poses` | for `moved`: where nobody can see which end is which, every other end that one of the looks at it left open; `[]` without doubt, and always `[]` otherwise |
| `error_mm` | one sigma, mm, of the place of the thing's middle. `null` without a pose |
| `error_deg` | one sigma, degrees, of its turn. `null` without a pose. Of a ball it is over 90: its turn isn't seen |
| `free_axis` | for `moved` and a thing whose turn round an axis nobody can see: `{"point": [x,y,z], "direction": [x,y,z]}` at the new place, `direction` of length 1. Else `null`. A thing whose measured side is round has one too, such as a mug whose handle the scan lacks: `pose` is then turned round the axis as little as can be, and that turn says nothing |
| `seen` | 0 to 1: the share of the surface the cameras would see that they measure now, as before or as empty |
| `moving` | true: its place was set in this report, or more than a tenth of its pixels changed since the last picture |
| `new_id` | `null` for the scan's own; a new thing with a finished part keeps its number |
| `built` | `null` for the scan's own; `{"file": ..., "sha256": ...}`: the scan file of a new thing's part, beside `live.jsonl` |

### The states, and what a reader may do

| State | What was measured | A reader may |
|---|---|---|
| `there` | it is where the scan file has it | keep it at its scanned place |
| `moved` | it was found at another place, and a second look at later pictures found it there too. It is said for as long as the thing lies there and can be told | put it at `pose`, or at the one of `other_poses` that fits its own copy best |
| `gone` | its place was seen empty twice running, and no new place is known | take it away from its scanned place. Where it is now isn't said |
| `hidden` | the arm or another thing is in front of most of it | leave it where it has it |
| `unsure` | it can't be told. Also a thing whose place was seen empty and whose new place only one look has found so far | leave it where it has it |

- **While `moving` is true, correct nothing.** The real thing may still be on its way.
- **A moved thing that gets hidden is `hidden`, without a pose.** The pose comes back when it can be told again.
- **If a camera looks as if it was bumped,** every thing is `unsure` in that report.
- **A place that one look found is not told yet.** The thing is `unsure` until a second look finds it there too; if the two
  disagree, a third decides. That takes about 0.4 s (median), at most 2.6 s in the runs measured.
- **Without `--real-time` a place is searched for at once,** so a moved thing may be `unsure` and then `moved`, and never
  `gone`.

### `other_poses`

- Look at them. A reader takes, of `pose` and these, the one nearest to its own copy of the thing.
- `error_mm` and `error_deg` are those of the right one of all of them, as the later look claims them. A reader that ignores
  the list is misled.
- Without a start (below) `pose` is the one of them that is turned least from the scan. With a start it is the one turned
  nearest to it.
- Two different places that fit alike are never listed. The thing then has no place.

## `new`

What stands on the table and isn't a part of the scan. It is listed once it has stood still for at least three pairs of
pictures. It is at least about 12 mm long or wide and 10 mm high. One that could be a thing that has just gone missing waits
about 3 s for its number, and longer while the search for that thing hasn't answered yet: it looks for one thing after the other.

| Field | Meaning |
|---|---|
| `new_id` | 1, 2, ...: the same number as long as the thing is listed. A number is not used again |
| `points` | at most 500 points of it, `base_link` |
| `colours` | may be missing. As many `[r, g, b]` as `points`, whole numbers 0 to 255, sRGB, red first: each point's colour in the colour picture of the camera that saw it, or its nearest neighbour's where that camera's colour picture doesn't show it, or shows something in front of it. Missing when no colour picture was there. A camera that has just started, or a lamp, makes a picture too dark or too bright: of the pictures so far, the one whose light is nearest to that of the pictures the scan was made from gives the colours, so they can change from one report to the next. |
| `hull` | `{"vertices": [[x,y,z], ...], "faces": [[i,j,k], ...]}`: a closed convex mesh round the points, down to what the thing stands on. Faces turn outward; indices start at 0. It is at least a few mm thick |
| `could_be` | names of known things that are missing (`gone` or `unsure`) and could be this one; `[]`: none. A small patch names every larger one, because it may be a piece of it. With names, wait: it may be one of those things, lying somewhere else |
| `built` | `null`. A finished part is not given here: the thing moves to `things` |
| `state` | not there while the thing stands where its points are. `"unsure"`: it is no longer there and is looked for. Its points and hull are then those of where it stood, it has no pose, and `could_be` is `[]` |
| `pose` | only of a thing that was moved since it was listed. 4x4: the move from where it stood **before its first move** to where its points and hull are now |
| `other_poses`, `error_mm`, `error_deg`, `free_axis` | with `pose`, all of them, and not without it: as in `things` |

- **The shape may change** while the number stays, when the thing is seen better.
- **An entry may be missing for a while,** above all while a person is over it, and come back with the same number.
- **A thing that is pushed or moved keeps its number.** It is `unsure` from the second report that no longer sees it at its
  place, until something of its shape has come to rest (about a second after it does). Leave it where you have it until then,
  also when a person's hand is over it. The next entry without `state` has its new points and hull, and the `pose` with its turn.
- **An entry ends** when the thing is taken away, or when it turns out to be a known thing. Taken away: 1.5 s after the last
  moment at which it could still be somewhere, that is, something of about its size is in motion, in the gripper or not yet
  listed, or the arm hides a place for it nearby. It is never looked for longer than 12 s, not counting a person at the table.
- What is put down after that, or has another shape, is another thing with another number.

### A finished part

With `--pair-dir` the live scan builds a finished part of a new thing that could not be a known one, while the reports go on.
Then, in one report, it leaves `new` and stands in `things`:

- `new_id` keeps its number, `built` names its scan file and `pose` moves the mesh of **that** file, so at first it is
  `there`;
- `part` is `new<number>_<name the build gave it>`, and the file is the part's name plus `.tscan`;
- two things that touch were one entry of `new`. They may become two parts: the first keeps the number, the other gets one
  that `new` never showed. Take the number from `new_id`, not from the name;
- it stays in `things` for good. If it is taken away it becomes `gone`, like any thing.

## Starts: where a simulation has the things (`--starts`)

A reader that has a copy of the table can tell the search where it has each thing. `--starts FILE` takes a file with one JSON
line per moment:

```json
{"time": 4410000000000, "poses": {"brown_box_2": [[1,0,0,0],[0,1,0,0],[0,0,1,0],[0,0,0,1]]}}
```

- `time`: ns on the pictures' clock. The newest line that is not later than the pictures counts.
- `poses`: per part name, a 4x4 like `pose` above.
- A start is used only for a thing that has left its place, as one more first guess of the search. It is never a reason to
  look, and it has to win by its fit.
- The file may grow while the live scan runs: the program that has the copy goes on writing lines, and flushes each. It has to be
  there when the live scan starts; it may be empty then. In one process, call `Loop.step(shots, starts)` with a dictionary
  (`live/run.py`) instead.
- Without starts everything works as described.

## What is guaranteed, and what isn't

`check` guarantees of every line it accepts:

- the report's own fields are all there, and no thing's name is there twice;
- a thing of the line before is never missing. With the scan's part names (`read(path, parts)`), all of them are listed, in
  the file's order;
- `n` counts up by one, `picture_time` never goes back, and one file speaks of one scan;
- only `there` and `moved` carry a pose and errors, and `there` carries the identity;
- every pose is a rotation and a translation;
- a new thing is `unsure` without a pose, or has a pose with all that belongs to it, or neither;
- no `new_id` is there twice, and every hull is closed, convex and not flat.

**Not guaranteed:**

- **That a state or a place is right.** The errors are claims, one sigma. What was measured is in ADR 0040 amendment 20.
- **The errors of `there`** are not from a fit: they are always 3 mm and 1 degree.
- **A move of less than about 6 mm** may still be `there`, and so may a turn on the spot of less than three times the error
  that the search claims for it.
- **A thing turned by 180 degrees on the spot that looks alike from both ends** stays `there`, with an empty `other_poses`.
- **`moving` false** doesn't mean that a `hidden` or `gone` thing rests.
- **A thing in `new`** may be a known one, or nothing at all.
- **A new thing with a `pose`** may be another one of the same shape that was put down while the first was looked for.

## Old lines and changes

Lines written early on 29 December 2026 may lack `other_poses`, `new_id` and `could_be`; lines from before 30 December 2026
lack `colours`. In lines from before 31 December 2026 no new thing has `state` or `pose`: one that was moved left the list and came
back under another number. A reader that doesn't know the two still has the right points and hull of every entry without `state`. A change that a version 1 reader
would misread raises `version`. Change `report.py` and this file together.
