# 0042: A shape network as the scan's second pass

## Status

Accepted by the user, 2026-12-31 ("yes build the network in as an optional second pass"). Written before the code was joined.
Counted on simulated tables only; it has never run in a session with the robot. The figures come from trials, not from
`results/`, so none is citable.

## In short

- After a finished scan (ADR 0040), one command may go over **the things the scan itself doubts**.
- SAM 3D Objects, a pretrained network from Meta ([source](https://github.com/facebookresearch/sam-3d-objects)), builds each
  of them again from a picture. We fit its bodies to our cameras.
- A new body replaces the old part only when it explains the pictures clearly better. Every other thing keeps its bytes, with one
  exception: a rough neighbour loses the pieces of its surface that are the new body's own.
- It runs only when asked for. Without it every scan is byte for byte what it was.
- On ten simulated tables nobody had looked at, 33 of 73 things were right with it and 26 without. None was lost.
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

**The count.** Ten simulated tables that nobody had opened, 73 things, each program counted once:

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
- "None lost" is no promise. On 25 known tables it won 14 things and lost 3 (82 to 93 right, of 186).
- **On the lab's own things no gain is shown.** Of ten tried, three got a new body. A charger came out whole. A roll of tape
  became 81 mm high where the photo suggests about 50. A box became 222 x 222 mm; it measures 203 x 205, and the scan had
  210 x 209.

## Decision

### 1. When it runs

After a finished scan and only on request. The first scan is there after about 45 seconds as before, can be used at once, and
is kept.

### 2. How it decides

1. **Doubt.** Every part gets its score. Over 0.685 it is doubted. No other part gets a new shape.
2. **Pictures.** One or two pictures for each doubted part, in which its whole outline is seen, with our measured depth.
3. **Bodies.** The network runs with two seeds a picture, so there are two to four bodies for each part.
4. **Fit.** Each body is fitted to all cameras: place, turn and size.
5. **Choice.** The best body replaces the part only when the score falls by more than 0.135.

Both limits were fixed before the count, and they are not tuned afterwards. A change to them needs a new count on unseen tables.

### 3. How it is cut

- **The build** keeps what it knew in one file, on request, right after its fit. The pass needs nothing else but the scan.
- **`teleop_recon/second/`** holds the pass: that file, the case, the score, the pictures, the fit, the paint and writing,
  and the command.
- **`robot/recon/shape_net/`** is a separate program in its own environment. A folder of inputs goes in, bodies come out. So
  another network can take its place, and the scan's own environment stays as it is.
- **The graphics card is shared.** The pass waits until 22 GB are free and says that it waits.
- **It never leaves a half-written scan.** If anything fails, the first scan stands.

### 4. Only pretrained

We never train or fine-tune it. Neither its code nor its weights are in this repo. Its licence (the SAM License) lets us use,
change and pass it on with the licence attached. Publications must name it. Military, weapons, nuclear and espionage uses are
forbidden. Whoever installs it has to accept that licence.

## What it costs

Measured on an RTX 5090:

- 19 to 20 GB of the card's memory, and 25 GB of disk.
- 13 s to load the network, then 6.3 s a body, with two to four bodies for each doubted thing.
- 1 to 56 s a table for the fit, on 8 processor cores.

How long a whole pass takes is measured when the command stands. That figure will be in the scan's document, not here.

## What it can't do

- **Touching things.** Things joined with another went from 4 to 10. No thing that was right was lost by it.
- **What the scan doesn't doubt.** A wrong part with a good score stays wrong.
- **What the scan lost altogether.** This was tried on nine such things: six bodies had every edge within 10 mm, one was right.
- **Repeat itself exactly.** Tenths of a millimetre in the bodies can change which of a thing's bodies wins, because they are
  often equally good. That happened in 9 of 16 cases on one set and in 1 of 18 on the ten tables. The count there stayed the same.

## Rejected

- **Training our own network.** We use pretrained ones only.
- **Only on the university's cluster.** Jobs wait in queues, and pictures of the lab would leave the lab.
- **The network for every thing.** It is worse where the scan is already right.
- **Inside the build.** A scan must be there after about 45 seconds, and both need the card's memory.
- **For things the scan lost.** One right of nine is too few.

## Open

- Whether to recommend it. The count on ten more unseen tables decides that. The network was tried on older scans only, before the
  later items of ADR 0040's amendment 22; what it adds to today's scan is not known before that count.
- How to keep touching things apart.
- A later quick re-scan doesn't know yet that a part came from the network.
