# The first day back at the robot

**MOVES** means that the real arm moves. None of this has been tried at the robot yet. Type arguments exactly as shown.

## 1. Before anything moves
- **One person stands at the robot's power switch. It is the only immediate stop, and the arm then drops.** Letting go, PAUSE and ROBOT OFF act only after the servo move already sent: by calculation up to 3 s for 90° at the slowest speed, 0.5 s at the fastest.
- **Never turn the arm more than 60° to the right:** the building column is there. Mind the left camera's tripod too. No check knows either.
- **One program commands the arm at a time.** Close the headset app before any PC command that moves it. `just robot-off` does not hold against an app that is ON.
- **Close the app before you restart the robot, its board or RobotHost.** Otherwise the arm goes to the marker as soon as the robot is back.
- From PAUSED, the big button means ON, not OFF.
- **Ctrl+C does not stop a park.** `just robot-on` in a second terminal does. A sweep or `joint-drive` stops with **Enter** in its own terminal.

In every terminal (without the first line no scan gets built; or make the default environment, 8.5 GB: `just recon-setup gpu`):

    export RECON_GPU_ENV=scratch/recon-fast/venv/bin/activate
    export FEMTO_USBFS_MB=128 FEMTO_CLUSTER=false SCAN_YAW_MIN=-40
    MOUNT=0.0955,-0.0027,0.0344,0.63

Look first; nothing moves:

    just robot-status; just robot-disk
    just robot-battery          # well above 11 V
    just joint-probe 3          # all five joints answer
    just robothost-logs         # note the commit it runs: your way back

## 2. Deploy, with the app closed
**a. RobotHost.** Brings park repairs and the re-scan block; a late "on" no longer undoes OFF. Restarts only itself; the arm stays as it is, holding or limp.

    just deploy-robothost auto jetson "$(just --evaluate default_operator_host)" "" "" "" true "$(just --evaluate jetrover_rest_pose_deg)" "" 5:3

`5:3` lets it record with 5 GB free, not 8. Way back: the same from a checkout of the noted commit.

**b. Always after it. MOVES:** the arm stiffens, parks slowly, goes limp and sags a few degrees onto its support. A restarted RobotHost takes a limp arm for a holding one; this clears it.

    just robot-on && just robot-off      # ends with "relaxed"

**c. The cameras,** for the live scan. Restarts only the camera programs; the arm stays. Way back: as in a.

    just deploy-femtod
    just deploy-camerahost-femto femtod 1280x720
    just femto-status 20 true   # both cameras deliver

**Not** `deploy-robot` or `deploy-ros`: nothing changed there, and the shoulder can sag.

**d. The headset.** Its app has the old joint zeros. Close Unity.

    just build-galaxy && just install-galaxy
    just push-galaxy-config auto

Signature refused? Save the app's logs, uninstall, install again.

## 3. The waiting measurements
App closed, arm at rest. Place both tripods outside the arm's reach; repeat until the pictures fit:

    just femto-record view 5 5 5 false nfov_unbinned false

Don't touch the tripods again. Lay the board in six places, one recording each (`board1` to `board6`); leave it in the sixth:

    just femto-record board1 15 5 5 false nfov_unbinned false

Then two terminals; start the second after three `started` in the first. **MOVES:** about a minute of slow poses, then home. Stop: **Enter** in the second.

    just femto-record cal 120 5 5 false nfov_unbinned true
    just scan-take recon-handeye handeye 0.4 300 15 0.36,0 $MOUNT

Calibrate and check; nothing moves:

    just robot-take-fetch recon-handeye
    just recon-scan from=recordings/depth/<time>-board6,recordings/depth/<time>-cal,recordings/takes/recon-handeye/<take> deliver=false
    just femto-board-check ~/recon-session/calib.json recordings/depth/*-board[1-6]

**Two scans of the same table.** Board away, things up to 15 cm tall on the table; touch nothing in between.

    just recon-scan arm_depth=true
    just recon-scan

**MOVES, each time, after you type `yes`:** it parks, waits about 20 s, then sweeps for about 70 s, at most 40° right and 60° left, 20 cm over the table. Stop: **Enter**. You should see "the arm is back at home", then the scan's path.

More: `wrist-depth-capture-runsheet.md`, branch `wrist-depth-runsheet`.

## 4. First drive, without the copy
The arm must not lie on its support: from there the first move is up to 120°, unchecked. After a scan it stands at home, holding. If not, app closed, 35 cm in front of it free (**MOVES** to home, wrist up by 145°, about 20 s; stop: **Enter**):

    just joint-drive waypoints 0.5 0.1 1

1. Start the app. Motion is still OFF.
2. ARM SPEED slider to the slowest, 0.5 rad/s. It starts at 3.8.
3. The marker starts about 48° to the right of the gripper, towards the column. Pinch and bring it to the real gripper.
4. Only then ROBOT ON. **MOVES:** the arm goes to the marker at once.
5. Small moves. Let go. PAUSE. ROBOT OFF (**MOVES:** it parks and goes limp). Anything unexpected: power switch.

## 5. Then with the copy
Close the app. If the arm has parked, lift it as in section 4. Your commit must be on GitHub.

    just isaac-scan-host ~/recon-session/runs/<run>/scan.tscan live=robot beside=robot
    just push-galaxy-config auto true true robot copy=<GPU machine's address>

Wait for "ready after"; only the simulated arm moves. Then start the app and do steps 2 to 5 above. Solid arm: the simulation. Faint amber arm: the real one, as measured. Label: "REAL ROBOT + SIMULATION".

| You see | It means | Do |
|---|---|---|
| The faint arm stays behind; after 2 s, red, "THE REAL ARM IS ELSEWHERE" | RobotHost refused the move, or something blocks the arm | Let go, marker back to the faint arm. If it touches something: power switch |
| "ITS SERVO BOARD IS SILENT" (after about 3 s) | the board stopped | close the app, hold the arm, power-cycle |
| "ROBOT NOT ANSWERING" (1 s) | the link is gone | let go, close the app |
| "SIMULATION LOST" | the real robot goes on | as in section 4, or ROBOT OFF |
| "ROBOT NOT OFF" and a reason | the torque is still on | stay clear; OFF again |
| One joint of the faint arm never moves | that servo doesn't answer | ROBOT OFF |

## 6. End
ROBOT OFF (**MOVES** to rest), close the app. If the arm still holds: `just robot-off` (**MOVES**). Then:

    just isaac-scan-stop
    just push-galaxy-config auto   # takes the copy out of the app
    just fetch-recordings
