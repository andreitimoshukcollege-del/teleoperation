# Practising in a scanned table from home

The lab's machine simulates a table that was scanned earlier (docs/adr/0041); the headset draws it and drives the simulated arm. No
real robot takes part. **Not tried yet: the headset itself.** `just isaac-scan-host`, `isaac-scan-stop` and `isaac-scan-check` have
run from the PC (29 December 2026); the check has a program in the headset's place.

You need: the PC on the lab's VPN and on the same Wi-Fi as the headset, the headset on USB for steps 1 and 4, the commit you use on
GitHub, and a scan file **with physics blocks** (an older scan gets them with `just recon-physics scan.tscan scan-physics.tscan`).

## Once

1. The app, with Unity closed: `just build-galaxy-sim`, then `just install-galaxy sim`. It is "Teleop JetRover Sim", beside the robot's app.
2. The PC's firewall: `just isaac-relay-firewall` prints one command; run it in an admin PowerShell. **Also when you did this before
   29 December 2026:** the scan's port, 6006, is new in it.

## Each time

3. The lab's machine, from the PC: `just isaac-scan-host scan-physics.tscan`. It ends with "up: the scan is simulated and served". Then, in a
   second terminal that stays open: `just isaac-relay`. It starts by naming the PC's Wi-Fi address and the command of step 4 (the one
   for the sim app).
4. The headset: `just push-galaxy-config <the PC's Wi-Fi address> true false sim`, then close the app and start it again.
   Only needed again when the address changes. Don't leave out `sim`: without it the robot's app is changed.

In the lab, leave out `just isaac-relay` and give step 4 the lab machine's address on the headset's network.

## What you should see

- The relay prints "headset at ..." for 6002 and 6006, then a line of counts every 5 seconds, up and down.
- The scan arrives (a few MB: some seconds), its card says SIMULATION, and things move when the arm pushes them.
- **Before you switch the robot on,** small teal marks stand over the things the arm can push, and the label says how many
  ("SIMULATION: 5/14 IN REACH"). The marks go when the robot is on.
- Robot on, then pinch to drive, as always. The camera displays stay empty: no cameras run.
- **A low thing can be pushed only with the gripper pointing steeply down:** the wrist never goes more than 5 cm under the
  arm's base. With the gripper nearly level the fingers pass over it.
- With the robot **off** you can move a thing with your own hand (switched on, a pinch drives the arm): point at it, pinch, drag its
  see-through copy, let go. It comes down upright as it was scanned, on the table or on top of what stands there, and may tip or fall if it
  does not stand well; what stood on it falls.
- An open thing (a cup, a bin) is often closed in the simulation: what you let go over it then stays on its rim instead of falling in.
- The button that is NEW LAYOUT elsewhere is RESET here, "back to the real table": every thing goes to where the real one was last
  known to be (without a live scan, where it was scanned), also with the robot on. It is refused, and says why, while the arm is where a
  thing has to go: move the arm away and press again.
- When the simulation refuses a move or RESET, the thing stays and the SIMULATION label says why for 3 seconds, for example THE ARM IS
  IN THE WAY.

## Practice while the live scan looks on

The same command starts the live scan too. It goes on looking at the real table, and what changes there is put right in the simulation.
It has run with recordings of made-up tables only: **never with a headset, and never with the robot's own cameras.**

**Needed once:** the scan build's Python on the lab's machine (`just recon-setup gpu`). If yours lives elsewhere, put
`RECON_GPU_ENV=<file to source>` before the command, as for `just recon-scan`; write it from the home folder there, without `~/`, which this PC's
shell would turn into its own.

**With recordings** (to see that it works; no robot). `from` is the run folder that made the scan, `after` a still of the same table
after something was moved. Both are folders on the lab's machine; without a `/` at the start they are counted from the home folder there:

    just isaac-scan-host scan-physics.tscan live=recording from=<run folder> after=<still of the changed table>

It shows the untouched table for 10 seconds, then the changed one until you stop it.

**With the robot's two fixed cameras** (never run at the robot; the command says so too):

    just isaac-scan-host scan-physics.tscan live=robot

You collect no files as long as the scan's run is still in `~/analysis/recon-runs` on the lab's machine, where `just recon-scan` leaves it (the last
six are kept). Otherwise add `from=<run folder>`; it needs three things in it: `rec/<the still the scan was made from>`, `out/calib.json`
(or `calib.json`) and `takes/`. A calibration other than the scan's own is refused. On the robot: its camera service with depth (`just femtod-status`,
`just deploy-femtod`) and RobotHost, for the arm's joints. The lab's machine needs an ssh key for the robot. The scene watch must not
run at the same time: RobotHost gives the joints to one listener.

**What it prints.** First what it found, or what is missing (then nothing was started). Then a line for each thing it waits for: Isaac Sim loading the
table (given up after 3 minutes), the live scan loading (3 minutes), its first look at the table (90 seconds), each with how long is normal, and
every so often how far it is. The last line begins with "ready after". If anything fails, it says what, and stops
what it had started.

**While it runs.** `just isaac-status` has a line for each of the three. If the live scan stops by itself, the simulation goes on; that line then
says when it stopped and why, and so does `~/isaacsim/scan-host/live.log`. To have it back, stop everything and start again. If the simulation
or RobotHost stops, the live scan is stopped too.

**Stop:** `just isaac-scan-stop`, as always. It ends all three.

What you would see in the headset:

- **What you change stays,** also what your push knocked on, until you press RESET or the real thing itself moves. (RobotHost's
  `--own-changes keep-until-real-moves`, the default; `set-back-to-real` puts it back to where the real one is.)
- **What changes on the real table is put right,** a few seconds later (2 to 8 in the runs), and the thing pulses yellow. It never
  takes a thing out of your hand: that waits until you let go. Your move, your push and RESET are never refused because of it.
- **A thing taken up** from the real table: it goes from the simulation at once, and stays faint at its old place with "taken up" over
  it, for 10 seconds or until it is found.
- **A new thing** comes as a rough shape in the colours the cameras saw (after 4 to 5 seconds in the runs). One that may be a thing the
  live scan has lost sight of is only an outline with "new?" over it: you see it, but the arm and the other things go through it.
- **How old all this is:** a second label, above SIMULATION, says "LAST LOOK AT THE REAL TABLE 0.4 S AGO". It turns amber from 2 seconds and
  red from 5. "LIVE SCAN STOPPED: THE REAL TABLE MAY HAVE CHANGED" means what it says; the simulation goes on.
- **A thing in grey with dark stripes:** for 2 seconds or more the live scan couldn't tell where the real one is (hidden, or it isn't sure).
- You can't move an added thing by hand yet.

## Beside the robot

Your hand is to drive the real robot and its simulated copy at the same time, and the live scan keeps the copy like the real table. This
section is about the two worlds on the lab's machine. **It has never run with the robot, and never with a headset. It has run whole with two
simulated tables and a script in the place of the headset.** Until somebody is at the robot, a second simulated table plays it.

What to expect, from 25 such runs on three tables:

- The solid arm is ahead of the faint one by the network's delay there and back, and hardly more: 0.03 s on the lab's network, 0.31 s with
  150 ms each way.
- After a push a thing stands about 1 cm beside the real one, now and then 5 cm and more, and the live scan seldom repairs that. Don't trust
  its place to the centimetre.
- A thing that somebody moves on the real table is in its right place after 3 to 15 seconds in three of four cases. Until it is found, it
  stays where the copy had it. The others stay wrong, or vanish after some seconds though they are still there.

**With a second simulated table as the robot:**

    just isaac-scan-host scan-physics.tscan live=robot beside=twin set=<folder of the made-up table> seed=1 data=<folder of the recordings>

`set` is the folder of the made-up table that the scan was built from, and `data` the recordings its pictures borrow their background from; both
are on the lab's machine. The head of `robot/isaac/second_table.sh` says what must be in them. Another `seed` lays the things out differently.
`from=<run folder>` is needed as with `live=robot`, when the scan's run is no longer where `just recon-scan` left it.

One command starts, in this order:

1. **The second table:** another simulation with its own arm, which plays the robot and the real table, and draws what the two side cameras would see.
2. **The copy:** the simulation of "Each time".
3. **The live scan.** It looks at the second table's pictures and reads the second arm's joints, and puts the copy right.

The last line begins with "ready after" and names what the headset needs: two hosts, one as its robot and one as the copy. Here both are the lab's
machine; the second table's ports are 100 higher. If a part doesn't come up, everything started before it is stopped again.

**The headset for this:** the robot's app, with the second table in the robot's place. `false` keeps it from looking for the real robot:

    just push-galaxy-config <GPU machine>:6100 true false robot copy=<GPU machine>

**What the copy does then:**

- **Its arm goes where the robot's arm is** as long as no headset commands it: at first, and again half a second after the last command. It goes
  through the same collision check as your commands, at the arm's normal speed. Your first command ends that at once. If the way is refused,
  `host.log` says so once, and it tries again when the robot has moved. Without news of the robot's joints for 2 seconds it stays where it is.
- **It is as near as the simulated servos come:** they give way a little under the arm's weight. In the check the elbow stayed 1.6 degrees low,
  the same as after a headset's command to the same place.
- **What you change in the copy alone is put back** to where the real thing is (`--own-changes set-back-to-real`).
- **A thing that is touched or moving in the copy is not put right.** If it is more than 2 cm from the real one for 2 seconds, the headset is told
  where the real one is, and the app draws an outline there.

**While it runs:** `just isaac-status` has the second table's lines too; they begin with "beside:". If the second table or the live scan stops, the
copy goes on and the status says what is gone. To have it back, stop everything and start again. `just isaac-scan-stop` ends both worlds.

**What is only simulated:** with `beside=twin`, everything. The robot, its table, its camera pictures and its joints all come from the second
simulation. What works here can still fail with the real cameras, whose live scan has never run at the robot.

**With the robot itself,** `beside=robot` leaves out the second table and looks at the robot's cameras, as `live=robot` does. **It was never
tried, not even without moving anything.** Nothing on the lab's machine sends the robot a command: only the headset does. Go through "The first day in
the lab" below first.

## The first day in the lab

**Only made-up tables have been through this, with programs in the place of the robot and of the headset.** Every step below is a first time.
Stop at the first one that doesn't give what it should, and keep its files. The sim app commands only the simulated arm; the real one
moves in step 1 and must then stay still.

1. **The live scan alone:** "The first day at the robot" in `robot/recon/README.md`, steps 1 to 5: the camera service, a fresh scan (it moves the
   arm), five minutes with nothing touched, one box pushed. Go on only if nothing that stood still was called moved.
2. **The simulation alone:** `just recon-physics scan.tscan scan-physics.tscan`, then steps 3 and 4 of "Each time", without `just isaac-relay`.
   Look: does the scan lie on the real table? Do the arm's pushes look right? Is it smooth? RESET puts everything back.
3. **Both:** `just isaac-scan-stop`, stop the scene watch, then `just isaac-scan-host scan-physics.tscan live=robot`. Note the seconds it
   says at "ready after" (38 with a program in the cameras' place). Two minutes with nothing touched: the label stays white, nothing pulses,
   no thing turns grey that both cameras see, no "new?".
4. **Move one box** 10 cm on the real table and take your hand away. It pulses yellow and stands at the new place. Count the seconds (2 to 8 in
   the runs), and compare the place with the real one.
5. **Take it away,** then put it back: gone after a few seconds with "taken up", back a few seconds after you put it down.
6. **Put something new** on the table: it comes in its own colours. With another thing missing at that moment it may be only "new?".
7. **Pull one side camera's USB cable** for 10 seconds: the simulation goes on, what only that camera sees turns grey, and it recovers by itself.
   Read `~/isaacsim/scan-host/live.log`.
8. **Push things with the arm, then RESET:** each goes to where the real one stands now, not to where it was scanned.

Write down for each step what you saw and the time: the session's files (below) have the rest.

## Stop

Enter in the relay's terminal, then `just isaac-scan-stop`. It stops only what step 3 started. `just isaac-status` shows what
runs. What you did is in `~/data/sessions/jetrover-isaac-scan` on the lab's machine, with the scan in each session.

## What will most likely go wrong

1. **Nothing arrives in the headset.** No "headset at" line in the relay: the firewall (step 2), the wrong address (step 4), or
   PC and headset on different Wi-Fis. A "headset at" line but 0 down: the VPN, or step 3 is not up.
2. **`just isaac-scan-host` refuses.** "taken": a twin runs on the same ports (`just isaac-status`; ask before you stop one, others use that
   machine). "already running": `just isaac-scan-stop` first. No physics blocks: `just recon-physics`. Not on GitHub: push the commit.
3. **The scan is there but nothing moves, or no SIMULATION on the card.** The app is older than this mode (step 1), or the simulation stopped
   (SIMULATION STOPPED): `just isaac-scan-stop`, then step 3 again. Its logs: `~/isaacsim/scan-host/bridge.log` and `host.log` there.
4. **A change on the real table is not put right** (with the live scan). Often the thing turns grey: the live scan isn't sure about it. On 24
   recorded changes of made-up tables 21 of 42 moved things ended at the right place, 17 stayed at the old one and 4 ended wrong; of 9 new
   things 8 came, and 3 more that weren't there. None of the 116 things nobody touched was moved.

To check everything but the headset: `just isaac-scan-check scan-physics.tscan`, about 3 minutes, last line PASS or FAIL,
or NOTHING TO PUSH (exit 3) when none of the table's things is in the arm's reach (the rest was then checked, the push not).
