# Jetson systemd units

Four services that make the robot side come up on its own after any Jetson boot/reboot, so it's
already reachable by the time you open Unity or run `just move-arm`/etc. — no manual SSH launch
step required (see root `README.md`'s JetRover section for the full picture).

| Unit | Runs |
|---|---|
| `teleop-robothost.service` | `Teleop.RobotHost` via `/home/jetson/robothost-run.sh` (a stable wrapper `just deploy-robothost` regenerates on every deploy — see that recipe) |
| `jetrover-relay.service` | `teleop_relay`'s `relay_node`, from `~/teleop_ros_current` (`robot/ros`, which `just deploy-ros` builds and installs) |
| `jetrover-arm-control.service` | `jetrover_arm_control`'s `robot_controller_manager`, from the same |
| `teleop-camerahost.service` | `Teleop.CameraHost serve`, the camera frame sender (docs/adr/0014), via `/home/jetson/camerahost-run.sh`, which `just deploy-camerahost` regenerates |
| `teleop-camerahost-left.service`, `teleop-camerahost-right.service` | the two Femto Bolts' colour senders, UDP 6008 and 6009 (docs/adr/0014 amendments 4 and 8), via `/home/jetson/camerahost-left-run.sh` and `-right-run.sh`; `just deploy-camerahost-femto` installs the units and regenerates the wrappers (see below) |

All four: `Restart=on-failure`, `RestartSec=2`, `WantedBy=multi-user.target` (enabled = starts on
boot). The two ROS units explicitly `source` both required setup scripts inside `ExecStart`, since
systemd bypasses `.bashrc` entirely — do not rely on the Jetson's own `.bashrc` here, it currently
sources a different, stale path from an unrelated earlier project.

## Installing (one-time per Jetson, or after a fresh flash)

**The two ROS units are installed by `just deploy-ros`,** which also builds the workspace they
source. On a fresh Jetson, run it before the step below, and leave the two ROS units out of the copy.
The steps below are for `teleop-robothost.service`.

```bash
scp robot/systemd/*.service jetson@<jetson-ip>:/tmp/
ssh jetson@<jetson-ip>
sudo cp /tmp/teleop-robothost.service /tmp/jetrover-relay.service /tmp/jetrover-arm-control.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now teleop-robothost jetrover-relay jetrover-arm-control
systemctl status teleop-robothost jetrover-relay jetrover-arm-control --no-pager
```

`teleop-robothost.service` won't start cleanly the very first time until `/home/jetson/robothost-run.sh`
exists — run `just deploy-robothost` once first (it creates/overwrites that script on every deploy
regardless of whether the service unit is installed yet).

Or from a dev machine in one shot: `just robot-status` (checks all three) after running the above.

### The camera sender

`teleop-camerahost.service` is independent of the other three: a camera fault cannot stop arm
control, and the arm stack does not need the camera. Install it on its own, from a dev machine:

```bash
just deploy-camerahost              # publishes, copies, writes ~/camerahost-run.sh
just install-camerahost-service     # copies the unit, enables it, starts it
```

`deploy-camerahost` restarts the service when it is installed and says so when it is not, so the
order above also works on a Jetson that has never had it. `journalctl -u teleop-camerahost` shows a
`[net] streaming to ...` line whenever a viewer subscribes and a `[stats]` line every 10 s.

### femtod, the Femto Bolt service

`teleop-femtod.service` runs `femto_record_v1 --serve` (robot/femto/femto_record.cpp; the protocol is
`docs/femtod-protocol.md`): it holds both Femto Bolts through the Orbbec SDK, keeps a ring of recent
frames for stills, records on request, and hands the colour to CameraHost's left and right senders
through its taps. It is ordered `Before=` those senders (ordering only: they fall back to V4L2 when it
is absent) and depends on nothing else, like the camera sender.

It runs as **root**: the SDK opens the cameras' USB devices directly and its udev rules are not known
to be installed on the Jetson, and the crash clean-up re-enumerates cameras through sysfs. Recordings
are chowned to the config's `user` (jetson); the sockets in `/run/teleop-femtod/` are 0660, group
jetson. `Restart=on-failure`, `RestartSec=1`. After a crash or a kill (not after a clean stop) its
`ExecStopPost`, `teleop-femtod-stop-post.sh` (installed as `/home/jetson/femto/femtod-stop-post.sh`),
sets the cameras back to standalone sync when the config uses hardware sync and re-enumerates a camera
the SDK left without its V4L2 nodes, as `femto-record.sh`'s EXIT trap does.

```bash
just deploy-femtod                  # builds on the Jetson, writes the config if absent, installs and (re)starts the unit
just femto-status                   # systemctl state and femtoctl status
just femtod-soak 60                 # an hour of stills and records, then the status and the journal's errors
```

`just femto-record` stops femtod together with the senders when it is active and always starts it
again (the same EXIT trap and systemd timer).

### The Femto Bolts' senders

`teleop-camerahost-left` and `-right` run `Teleop.CameraHost serve --device femtod:<side>`: each reads its
camera's colour from femtod's tap (docs/femtod-protocol.md) and opens the camera's own V4L2 node, by its USB
port's stable `/dev/v4l/by-path/` name (1.4.3 is left, 1.4.2 right), only while femtod's control socket has
been silent past the fallback timeout (10 s); it asks femtod's status every 2 s while on V4L2 and goes back to
the tap at the first answer. Their names are fixed: `robot/femto/femto-record.sh` stops and starts them by
name around a manual recording. They order after `teleop-femtod` but do not require it.

```bash
just camerahost-femto-preview        # prints the wrappers and units; contacts nothing
just deploy-camerahost-femto         # femtod's tap, V4L2 fallback (NOT YET RUN AGAINST THE ROBOT)
just deploy-camerahost-femto v4l2    # the way back: plain V4L2; refuses while teleop-femtod runs, starts or is enabled
just deploy-camerahost-femto v4l2 1280x720 30 10 true   # ... stopping and disabling teleop-femtod first
```

Before replacing anything the deploy prints the existing units, drop-ins and run scripts and copies them to
`~/camerahost-femto-backup/<stamp>/`, with a `restore.sh` that puts them back (written, never run by the
deploy). `restore.sh` puts the files back, then the app symlink, then teleop-femtod as it was (stopping it again if
this deploy re-enabled it), and restarts the senders last. The deploy refuses while a manual recording
(`femto-record.sh`, its `femto-restore-*` timer) holds the cameras. The app goes to `~/camerahost_femto_current`,
beside the DaBai's `~/camerahost_current`. The on-robot half is `camerahost-femto-install.sh`, sent with the
bundle; `just camerahost-femto-install-test` runs it, and the `restore.sh` it writes, against a fake systemctl.

## Why this replaced manual `nohup`/SSH launches

Every prior JetRover hardware session in this repo's history started these three processes by
hand over SSH after every reboot — easy to forget a step, and easy for one to silently not be
running without anyone noticing until something didn't move. `Restart=on-failure` also means a
crash (not just a reboot) self-heals without a human present.
