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
- Robot on, then pinch to drive, as always. The camera displays stay empty: no cameras run.
- With the robot **off** you can move a thing with your own hand (switched on, a pinch drives the arm): point at it, pinch, drag its
  see-through copy, let go. It comes down upright as it was scanned, on the table or on top of what stands there, and may tip or fall if it
  does not stand well; what stood on it falls.
- An open thing (a cup, a bin) is often closed in the simulation: what you let go over it then stays on its rim instead of falling in.
- The button that is NEW LAYOUT elsewhere is RESET here: everything goes back to where it was scanned, also with the robot on. It is
  refused, and says why, while the arm is where a thing has to go: move the arm away and press again.
- When the simulation refuses a move or RESET, the thing stays and the SIMULATION label says why for 3 seconds, for example THE ARM IS
  IN THE WAY.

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

To check everything but the headset: `just isaac-scan-check scan-physics.tscan`, about 3 minutes, last line PASS or FAIL,
or NOTHING TO PUSH when none of the table's things is in the arm's reach (the rest was then checked, the push not).
