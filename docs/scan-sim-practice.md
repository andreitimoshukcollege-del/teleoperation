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
- **A new thing** comes as a rough shape and stands still (after 4 to 5 seconds in the runs). One that could be a thing the live
  scan has lost sight of is not shown.
- You can't move an added thing by hand yet.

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
4. **A change on the real table is not put right** (with the live scan). It is unsure about that thing; nothing says so yet. Two of six
   new things never appeared in the runs, and of nine moved ones five stayed at the old place or ended wrong.

To check everything but the headset: `just isaac-scan-check scan-physics.tscan`, about 3 minutes, last line PASS or FAIL,
or NOTHING TO PUSH (exit 3) when none of the table's things is in the arm's reach (the rest was then checked, the push not).
