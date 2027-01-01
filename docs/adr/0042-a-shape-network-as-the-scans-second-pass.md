# 0042: A shape network as the scan's second pass

## Status

Accepted by the user, 2026-12-31 ("yes build the network in as an optional second pass"). Written before the code was joined,
and brought up to date the same evening, when the choice had become stricter and the pass had learned to decline. Counted on
simulated tables; also run on five recordings of the lab, never in a session with the robot. The figures come from trials, not
from `results/`, so none is citable.

## In short

- After a finished scan (ADR 0040), one command may go over **the things the scan itself doubts**.
- SAM 3D Objects, a pretrained network from Meta ([source](https://github.com/facebookresearch/sam-3d-objects)), builds each
  of them again from a picture. We fit its bodies to our cameras.
- A new body replaces the old part only when it explains the pictures clearly better and a second body has the same size.
  Every other thing keeps its bytes, with one exception: a rough neighbour loses the pieces of its surface that are the new
  body's own.
- It runs only when asked for. Without it every scan is byte for byte what it was.
- It declines when the arm camera's pictures share no points with a fixed camera's.
- With an older, simpler choice 28 -> 33 of 73 things were right on ten simulated tables nobody had looked at. None was lost.
- With today's choice, on ten other tables nobody had looked at, 29 -> 34 of 68 things were right. None was lost, and every
  limit set before that count held.
- On the lab's own recordings it has changed nothing yet. So its use on real tables isn't shown.
- Those counts had the arm camera's depth, which the robot's usual scan doesn't record. Without it the scan is less exact: on the
  first ten tables 17 of 73 things were right instead of 28. The pass made that 20 and lost none.
- Its worst fault: two things that touch can become one body.

**Words.** *Right* is as in ADR 0040, amendment 22: every edge within 3 mm or 2 %, and limits for place, turn and surface.
*Part*: one thing in the scan file. *Body*: a closed shape the network made. *Score*: how badly a part explains the cameras'
outlines and depths. It needs no truth, and lower is better.

## Context

Our own repairs win much on the tables they were made on and little on new ones (ADR 0040, amendment 22, item 6). What is
often missing is the kind of shape, such as a ring or an open box, and not a better view. A pretrained network knows many kinds.

ADR 0040 ("What this decides", 2 December) already allowed such a network where our simple shapes fit poorly, given our own
measured depth. It also ruled that measured depth stays the geometry. Both still hold: here a body is only a proposal, and the
cameras' pictures and depths decide.

**The first count, with the older choice** (the best body, when the score falls by more than 0.135). Ten simulated tables that
nobody had opened, 73 things, each program counted once:

| | right | every edge within 10 mm | missing | joined with another |
|---|---|---|---|---|
| the scan before the repairs of amendment 22 | 26 | 48 | 6 | 4 |
| with that amendment's items 1 to 3 | 28 | 50 | 5 | 4 |
| the same, and then the network | 33 | 54 | 2 | 10 |

- **Two of the three limits set before the count were missed.** Seven more right than the first row, where eight were asked;
  and 12 things missing or joined, where at most 5 were allowed. So the user decided, with these figures.
- These bodies came from a university cluster. With bodies the same network made on the lab's own graphics card, the count was
  33 of 73 again and none lost (55 within 10 mm). By then the tables were open, so this shows that the machine doesn't matter,
  not a second result on unseen tables.
- "None lost" is no promise. On 25 known tables that choice won 14 things and lost 3 (82 to 93 right, of 186).
- **On the lab's own things no gain is shown.** Of ten tried, three got a new body, with the older choice. One came out
  whole. One became 81 mm high where the photo suggests about 50. One became 222 x 222 mm; it measures 203 x 205, and the scan
  had 210 x 209.

**The choice became stricter** on the evening of 31 December, because of the things lost.

- 36 rules were tried on 25 known tables (the even half). The best one was written down, and then counted once on 25 others
  (the odd half). It asks for a second body of the same size, and for most of the depth pictures. So the even half flatters
  it.
- It was made after the first count. So for it those ten tables are known ones, and "nobody had looked" doesn't hold.
- Counted with the bodies and fits of an earlier run:

| tables | right before -> after | won | lost |
|---|---|---|---|
| the ten of the first count, 73 things | 28 -> 33 | 5 | 0 |
| even half, 25 tables, 178 things | 92 -> 107 | 15 | 0 |
| odd half, 25 tables, 186 things | 82 -> 93 | 13 | 2 |

- The whole command, from the recordings to the new file, ran on the ten with the older choice: 28 -> 33 right, none lost, 50 ->
  54 within 10 mm, 5 -> 2 missing, 4 -> 10 joined. 19 things were doubted and 15 replaced. Today's choice replaces nine of them.
- With today's choice, on the code joined with `main`, the whole command gave 28 -> 33 right on them too: 5 won, none lost, 50 ->
  54 within 10 mm, still 5 missing and 4 joined, 3 -> 4 hanging. Four of the nine replaced things still aren't right. One of them,
  a mug, got worse: 20.5 mm too short instead of 9 mm too long, 12.8 mm off its place instead of 3.2, and turned wrongly.

**The count of today's pass.** Ten other simulated tables that nobody had opened, 68 things, from the recordings to the new
file, counted once. The limits were set before.

| | before | after | limit |
|---|---|---|---|
| right | 29 | 34 | at least 31 |
| right before and lost | | 0 | at most 1 |
| every edge within 10 mm | 50 | 53 | at least 50 |
| missing | 3 | 2 | at most 3 |
| joined with another | 0 | 0 | at most 3 |
| hanging over the table | 4 | 4 | at most 4 |
| parts where there is no thing | 2 | 2 | at most 2 |

- Eight parts on six tables were replaced. Five things became right: a stand, a cup, a tin, a roll of tape, and a vase that had been
  three parts.
- Two others changed and still aren't right. A mallet's size got better (9.6 -> 4.9 mm off at most) and its place worse (3.8 -> 6.1
  mm). A bowl's place got better (14.8 -> 3.7 mm), but it is now up to 6.6 mm too small. The eighth is a post, which isn't counted.
- On two tables nothing was doubted, on two nothing was replaced.

**Without the arm camera's depth**, as the robot's usual scan is recorded, on the first ten tables (known by now):

| | before | after |
|---|---|---|
| right | 17 | 20 |
| right before and lost | | 0 |
| every edge within 10 mm | 46 | 51 |
| missing | 4 | 4 |
| joined with another | 2 | 2 |
| hanging over the table | 2 | 0 |

- 14 parts were replaced and three things became right. Most of the others came closer, but not all: an open box got 5 mm too low,
  and a book moved from 10.5 to 14.0 mm off.
- One table was declined, because nothing showed that the arm's pictures share points with a fixed camera's.

**A table of the lab showed a fault.** On the recording of 3 December 2026 the first version made the width of two boxes worse:
one went from 5.3 mm too narrow to 10.5 mm too wide, the other from 0.8 mm too narrow to 4.2 mm too wide. The stricter choice
left the first as it was and still took the second.

- **The cause.** That day the arm camera's pictures shared no points with either fixed camera's. So the arm was placed by
  surfaces alone, and nothing says for sure where it stood. With such pictures the pass took wrong bodies.
- **The rule.** The pass now declines such a scan, and one made without a sweep of the arm (Decision, 1). So it runs only where
  it was counted. **This rule was chosen after that day had failed.** On the simulated tables it declines almost never: of the
  25 of the even half, one shared no points.
- **The lab's five recordings with today's pass.** Three decline: 3 December, and two made without a sweep. On the other two, of
  15 and 20 December, nothing is doubted, and the file stays as it is to the byte.

## Decision

### 1. When it runs

After a finished scan and only on request. The first scan is there after about 45 seconds as before, can be used at once, and
is kept.

It runs only when the arm camera's pictures share points with at least one fixed camera's: at least 4 pictures, the scan's own
limit (`armplace.LEAST`). Otherwise, and when the scan was made without a sweep of the arm, it declines before the network is
loaded. It leaves the file as it is, says why, also in the headset's status line, and ends with exit code 0. The summary
(`--json`) has it as `declined`.

### 2. How it decides

1. **Doubt.** Every part gets its score. Over 0.685 it is doubted. No other part gets a new shape.
2. **Pictures.** One or two pictures for each doubted part, in which its whole outline is seen, with our measured depth.
3. **Bodies.** The network runs with two seeds a picture, so there are two to four bodies for each part.
4. **Fit.** Each body is fitted to all cameras: place, turn and size.
5. **Choice.** Only the body with the largest gain is looked at. It replaces the part when all of this holds:
   - the score falls by more than 0.135;
   - another body of the same part is within 2 tolerances of it at every edge (a tolerance is 3 mm, or 2 % where that is
     more);
   - it explains at least 3 of 4 depth pictures better than the part does;
   - it reaches no more than 10 mm under the table.
6. **Order.** The largest gain goes first. The others are then asked again beside what stands by then.

0.685 and 0.135 were fixed before the first count and have stayed. The other limits came after it. A change to any of them
needs a new count on unseen tables.

### 3. How it is cut

- **The build** keeps what it knew in one file, on request, right after its fit. The pass needs nothing else but the scan.
  A re-scan that takes things over from the scan before it keeps no such file, so it can't have a second pass.
- **`teleop_recon/second/`** holds the pass: that file, the case, the score, the pictures, the fit, the paint and writing,
  and the command.
- **`robot/recon/shape_net/`** is a separate program in its own environment. A folder of inputs goes in, bodies come out. So
  another network can take its place, and the scan's own environment stays as it is.
- **The graphics card is shared.** The pass waits until 22 GB are free and says that it waits.
- **It never leaves a half-written scan.** If anything fails or is stopped, the first scan stands. After a pass that worked it
  stays beside the new one.

### 4. Only pretrained

We never train or fine-tune it. Neither its code nor its weights are in this repo. Its licence (the SAM License) lets us use,
change and pass it on with the licence attached. Publications must name it. Military, weapons, nuclear and espionage uses are
forbidden. Whoever installs it has to accept that licence.

## What it costs

Measured on an RTX 5090:

- 19 to 20 GB of the card's memory, and 25 GB of disk.
- 13 s to load the network, then 6.3 s a body in the middle, with two to four bodies for each doubted thing.
- 1 to 56 s a table for the fit, on 8 processor cores.
- 2 to 3 s for a whole pass when nothing is doubted. Otherwise 78 to 195 s on the unseen tables of today's count, 102 s in the
  middle. With the older choice, on the first ten, 252 s at most.
- At most 2.5 s and 3 to 23 MB a scan for what the build keeps.

## What it can't do

- **Touching things.** With the older choice, things joined with another went from 4 to 10 on the ten tables, by three pairs.
  None of the six was right before, and in each pair the second thing was missing already. But as one body the operator can't
  lift one of them. Today's choice refuses those three bodies for another reason: no second body has their size. No rule looks
  for joined things. We found none that takes such a pair back without taking a right thing too.
- **Standing exactly.** One body hung 4.8 mm over the table. Only the table counts as "under": a body that reaches into
  another thing is taken, and one reached 18 mm into its neighbour with the older choice.
- **Paint what no camera saw.** Those sides get one plain colour. Pale backs, seams and dark ragged patches were seen.
- **What the scan doesn't doubt.** A wrong part with a good score stays wrong.
- **What the scan lost altogether.** This was tried on nine such things: six bodies had every edge within 10 mm, one was right.
- **Repeat itself exactly.** Tenths of a millimetre in the bodies can change which of a thing's bodies wins, because they are
  often equally good. That happened in 9 of 16 cases on one set and in 1 of 18 on the ten tables. The count there stayed the same.
  Of 92 bodies made on two machines three were further apart than 1 mm (at 95 % of the surface), the worst 21.9 mm.

## Rejected

- **Training our own network.** We use pretrained ones only.
- **Only on the university's cluster.** Jobs wait in queues, and pictures of the lab would leave the lab.
- **The network for every thing.** It is worse where the scan is already right.
- **Inside the build.** A scan must be there after about 45 seconds, and both need the card's memory.
- **For things the scan lost.** One right of nine is too few.
- **Asking also that the body beats the old part moved to its own best place.** It held on the lab's table, but on the even
  half it won only 10 things of the 15.
- **Judging only with the arm's depth pictures whose place sideways was checked** (263 of 399 on 3 December were not). It was
  built (956c3f15) and taken back (729935e8): the second box still got 4.8 mm too wide, and it changes every score.

## Open

- Whether it helps on real tables. Until that is shown it stays off unless asked for.
- How to keep touching things apart.
- How good it is on unseen tables without the arm camera's depth. It was counted on known ones only.
- It was never tried with the robot or with the headset.
- A later quick re-scan doesn't know yet that a part came from the network.
