# Correction

Implementations of `Contracts/ISceneCorrector.cs` (docs/adr/0041 sections 9 to 11). Beside the simulated copy of the table a
live scan watches the real one. A corrector decides **when one of its reports changes the copy, and how.** The live scan only
measures and can be wrong; the simulation only says whether a thing can stand somewhere.

## Implemented

| Name | File | Notes |
|---|---|---|
| `none` | `NoneSceneCorrector.cs` | never corrects: shows how far the two tables drift apart |
| `snap` | `SnapSceneCorrector.cs` | every report at once. The baseline that shows what goes wrong; breaks clauses 1 and 2 of the contract on purpose, so don't make it cleverer |
| `at-rest` | `AtRestSceneCorrector.cs` | corrects a thing that lies still in both worlds, after two reports in a row that agree; stacks in one batch; never pulls a touched or held thing. All its numbers stand at the top of the file. What a person changed stays (`KeepUntilRealMoves`, RobotHost's default) or is set back (`SetBackToReal`, beside the robot) |

**Benchmark row:** `Teleop.Eval scene-correct --correctors none,snap,at-rest` (definitions: `docs/metrics.md` section 13). It
plays recorded reports without a simulation: nothing is refused, falls or settles there. Quote figures only from its folder
in `results/`.

`CorrectionMath.cs` is not a corrector: it holds what they share.

## Homes, and what a person changed

- **A thing's home is the last known place of the real one:** first where the scan found it, then wherever a correction set it or
  brought it back. The simulation keeps the same homes, and RESET goes there. What was taken away stays away, what was added stays.
  `Reset` drops every decision in flight; an answer that comes later changes nothing.
- **With `KeepUntilRealMoves`** a thing that moved while the arm or a hand was at it, or within 1 s and 0.4 m of one that did,
  is a person's change. Its reports are compared with its home, not with the copy, so it stays until the real one is reported
  somewhere else or gone. `Unsure` and `Hidden` never end that. Knocked on is judged by time and distance: Core hears no
  contacts between things.
- What the simulation shifts with no person behind it is put right with either value.
- **`KeptAlong`** is a rider that a person put on a thing being corrected: it goes along, and its home stays where it was.

## Rules here

- A batch number runs on over `Reset`, so an outcome that comes late is never taken for a newer decision's.
- A new corrector follows `/new-impl`: file, `SceneCorrectors` entry, tests, and `verify` runs it twice by itself.

## What `at-rest` does where docs/adr/0041 is silent

- **A thing that a report placed is placed again for a small difference** only after five reports in a row outside the dead
  zone. With two, the reports' own noise moved it every few seconds (a test holds this).
- **How a placed thing settles is not corrected.** While it lies within 4 mm and 4 degrees of the pose a report gave it, and
  nobody has touched it since, reports are compared with that pose and not with where it came to rest.
- **A new thing is added only when for three seconds no report said it could be a known one that is missing,** and at least
  half of the reports of that time showed it. Missing means without a place in the report, whether the copy still shows the
  thing or not. So a new thing that looks like one taken away for good is never added: wanted, a false one is worse.
- **What a correction added and the reports no longer name is taken away,** after three reports over one second without a
  person. The live scan keeps a new thing on its list while the arm hides it (`live/new.py`, `_taken` counts only pixels
  that are not the robot's), so absence means it was withdrawn. If that changes there, this rule must go.
- **A longest wait for a new thing that could be a missing one** exists as a setting (`ClaimedNewWaitSeconds`) and is off.
  With 8 s, the 24 recorded tables gain one right new thing (7 to 8 of 9) and get eight more false ones (5 to 13).
- **One mark for one change:** the first new thing that could be the missing one keeps the mark until no report has shown it
  for a second. Asked until there is nothing more, at one moment, it gives at most two decisions per thing (a test holds this).
- The dead zone's sigma is that of the *difference*: the error of the report the copy's pose came from is added in quadrature.
- **`There` while the copy's thing still stands where the scan found it** is agreement, whatever the pose in the report says.
- The corrector's own correction counts as a change of the copy too, so the next one comes after the delay and the margin.
- **A held thing counts as lifted** (only `SetBackToReal`; in practice nothing is ever let go of) when it is 20 mm from where it was grasped; only pictures later than that, plus the delay,
  can tell of a failed grasp. The contract doesn't say who holds it, so a thing carried by a hand on the headset is let go too.
- **A refused or failed change** is asked again only when something is new: a later report of this thing that differs from the
  refused one by more than the dead zone or in its state, another thing near it that was set or has moved since, or the file of
  a new thing that has come (`ObserveShape`). After "the arm is there" it waits until the arm has moved (`ObserveArmMoved`);
  after "busy" it asks again with growing pauses, 0.5 s to 8 s. Two things that have changed places still block each other:
  both are refused once, and both get a mark.
- What something stands on is not taken away before that is gone or has moved.
- `Hidden` neither ends nor lengthens a series of `Gone`; `Unsure` ends it.
- The height is taken from the report like the rest of the place; seating it is the simulation's part.
