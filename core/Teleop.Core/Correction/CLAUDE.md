# Correction

Implementations of `Contracts/ISceneCorrector.cs` (docs/adr/0041 sections 9 to 11). Beside the simulated copy of the table a
live scan watches the real one. A corrector decides **when one of its reports changes the copy, and how.** The live scan only
measures and can be wrong; the simulation only says whether a thing can stand somewhere.

## Implemented

| Name | File | Notes |
|---|---|---|
| `none` | `NoneSceneCorrector.cs` | never corrects: shows how far the two tables drift apart |
| `snap` | `SnapSceneCorrector.cs` | every report at once. The baseline that shows what goes wrong; breaks clauses 1 and 2 of the contract on purpose, so don't make it cleverer |
| `at-rest` | `AtRestSceneCorrector.cs` | corrects a thing that lies still in both worlds, after two reports in a row that agree; stacks in one batch; never pulls a touched or held thing. All its numbers stand at the top of the file |

**Benchmark row:** not measured yet. No figure for any of the three exists, so none may be quoted.

`CorrectionMath.cs` is not a corrector: it holds what they share.

## Rules here

- A batch number runs on over `Reset`, so an outcome that comes late is never taken for a newer decision's.
- A new corrector follows `/new-impl`: file, `SceneCorrectors` entry, tests, and `verify` runs it twice by itself.

## What `at-rest` does where docs/adr/0041 is silent

- **A thing that a report placed is placed again for a small difference** only after five reports in a row outside the dead
  zone. With two, the reports' own noise moved it every few seconds (a test holds this).
- The dead zone's sigma is that of the *difference*: the error of the report the copy's pose came from is added in quadrature.
- **`There` while the copy's thing still stands where the scan found it** is agreement, whatever the pose in the report says.
- The corrector's own correction counts as a change of the copy too, so the next one comes after the delay and the margin.
- **A held thing counts as lifted** when it is 20 mm from where it was grasped; only pictures later than that, plus the delay,
  can tell of a failed grasp. The contract doesn't say who holds it, so a thing carried by a hand on the headset is let go too.
- **A refused pose** is tried again only after another thing of the copy has come to rest somewhere else. Two things that
  have changed places block each other: both are refused, and both get a mark.
- What something stands on is not taken away before that is gone or has moved.
- `Hidden` neither ends nor lengthens a series of `Gone`; `Unsure` ends it.
- The height is taken from the report like the rest of the place; seating it is the simulation's part.
