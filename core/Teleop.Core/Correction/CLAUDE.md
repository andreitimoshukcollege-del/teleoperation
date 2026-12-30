# Correction

Implementations of `Contracts/ISceneCorrector.cs` (docs/adr/0041 sections 9 to 11). Beside the simulated copy of the table a
live scan watches the real one. A corrector decides **when one of its reports changes the copy, and how.** The live scan only
measures and can be wrong; the simulation only says whether a thing can stand somewhere.

## Implemented

| Name | File | Notes |
|---|---|---|
| `none` | `NoneSceneCorrector.cs` | never corrects: shows how far the two tables drift apart |
| `snap` | `SnapSceneCorrector.cs` | every report at once. The baseline that shows what goes wrong; breaks clauses 1 and 2 of the contract on purpose, so don't make it cleverer |

`CorrectionMath.cs` is not a corrector: it holds what they share.

## Rules here

- A batch number runs on over `Reset`, so an outcome that comes late is never taken for a newer decision's.
- A new corrector follows `/new-impl`: file, `SceneCorrectors` entry, tests, and `verify` runs it twice by itself.
