#!/usr/bin/env bash
# The scene scan's pipeline on the PC (docs/recon-scan-delivery.md section 8), run by the recon-* recipes:
#
#   recon-run.sh scan    [key=value ...]   just recon-scan: plan approval, D1 wait, Femto still + wrist sweep, copy to
#                                          the GPU machine, calibrate, build, deliver
#   recon-run.sh rescan  [key=value ...]   just recon-rescan: a Femto still only (no arm motion), built with the
#                                          session's calibration, delivered
#   recon-run.sh deliver FILE              just recon-deliver: to the robot's ~/recon/ (and the Galaxy XR on USB)
#   recon-run.sh second  [key=value ...]   just recon-second: the optional second pass over the last scan (the things it
#                                          doubts, built again by a shape network), delivered when it replaced something
#
# Every stage writes the robot's pipeline.json first (python -m teleop_recon robot-link status), so the headset shows
# it. One run at a time: flock on $RECON_SESSION_DIR/.run.lock; a second run exits 75 and writes nothing.
#
# The Femtos: when the robot's resident service femtod answers (docs/femtod-protocol.md), the re-scan's still is one
# `femtoctl still ... --tar` (rescan_still.py on the robot, which also checks the arm against robothost.json's arm
# block) streamed robot -> PC -> GPU machine in one pipe, and the full scan records through `femtoctl record`; the
# camera senders keep streaming. When it does not answer, femto-record runs as before (senders stopped meanwhile).
# The GPU machine is prepared (run folder, code, calibration) while the cameras record. Each run opens one ssh
# connection per host and shares it (ControlPath in a per-run folder, closed at the end).
#
# key=value (all optional):
#   from=<still>[,<sweep>[,<take>]]  build from recordings already made instead of capturing (headless runs): local
#                                    femto-record folders (copied to the GPU machine) or gpu:<path> (already there).
#                                    scan takes still,sweep[,take] (the take: a folder holding robothost.jlog, needed
#                                    when the sweep has none); rescan takes the still alone. No preview, D1 or capture
#   auto=watch why=<text>            an automatic run (Watch): pipeline.json "auto": true on every stage, why as the
#                                    first stage's text
#   calib=<file>                     rescan: this calibration instead of $RECON_SESSION_DIR/calib.json (gpu:<path> ok)
#   speed= seconds= object_height_cm= camera_mount=   scan-preview / scan-take's (0.4, 300, 15; the mount defaults to
#                                    the wrist camera's measured pose in teleop_recon/calib/data/jetrover-robot.json)
#   frames=70 stride=1 pre_max_s=0 depth_fps=5   the re-scan's still through femtod: N frames, every K-th, of which up to
#                                    pre_max_s seconds may come from before the request when the arm was already still
#                                    (rescan_still.py checks robothost.json's arm block over the whole span: the depth
#                                    motion check misses slow motion, so pre-request frames need the joints).
#                                    depth_fps is femtod's configured rate, used for the ETA only. Session defaults:
#                                    RECON_RESCAN_FRAMES, RECON_RESCAN_STRIDE, RECON_RESCAN_PRE_MAX_S, RECON_DEPTH_FPS
#   color_frames=40                  the re-scan's still streams only the colour frames the build reads: its plate takes
#                                    this many (teleop_recon/build.py PLATE_FRAMES; the scan is the same byte for byte),
#                                    so 70 frames send ~18 % fewer bytes (about 2 s on the lab VPN). The PC's copy in
#                                    recordings/depth/ has those alone (the robot's femtod copy is deleted as before).
#                                    0 streams every colour frame. Session default RECON_RESCAN_COLOR_FRAMES
#   still_s= sweep_s=110 depth_mode=wfov_binned   femto-record's (the fallback; still_s also the full scan's femtod
#                                    still); still_s defaults to 20 (scan) or 14 (rescan, 70 frames at 5 fps). Depth is
#                                    wfov_binned, femtod's mode (ADR 0040 amendment 5)
#   environment=<name>               the place, shown on the headset (default $RECON_ENVIRONMENT, else "lab")
#   deliver=true|false               false: build only, keep the scan in the run folder
#   park=true|false                  scan: true (default) parks the arm at its rest pose before the still (ROBOT ON,
#                                    then ROBOT OFF: out of the Femtos' view, torque off); false leaves it where it is.
#                                    recon-rescan never moves the arm
#   arm_depth=true|false             scan, with a capture: true also records the arm camera's depth map during the sweep
#                                    (front/ in the sweep's folder). femtod does not know that camera, so the sweep goes
#                                    through femto-record (dabai=depth) even when femtod answers, and the two Femtos'
#                                    video stands still meanwhile. Little or no such depth: a note, never a failed scan.
#                                    Default false, for a session RECON_ARM_DEPTH. Not run at the robot yet
#   keep_state=true|false            scan, rescan: true also keeps what the build knew (out/scan.state in the run's folder on
#                                    the GPU machine), so that a second pass needs no build of its own. Default false, for a
#                                    session RECON_KEEP_STATE
#   run=<name or path>               second: this run on the GPU machine instead of the last one with a finished scan
#   net=<folder or command>          second: the shape network on the GPU machine (robot/recon/shape_net/README.md), ~ being
#                                    the home there. For a session RECON_SHAPE_NET. Without one the verb exits 2
#
# Environment: RECON_ROBOT_HOST (user@host or local:DIR; default jetson@ the robot, looked up), RECON_ROBOT_DIR
# (~/recon), RECON_SESSION_DIR (~/recon-session), GPU_HOST, RECON_GPU_ENV (a file to source on the GPU machine for the
# build's Python; default ~/envs/teleop-recon/bin/activate), RECON_GPU_RUNS (analysis/recon-runs, under the GPU account's
# home), RECON_GPU_KEEP (6 runs kept there), RECON_GPU_MIN_FREE_MIB (10000), RECON_GPU_WAIT_S (300),
# RECON_COPY_MAX_GB (4), RECON_D1_WAIT_S (180), RECON_SCENARIO (recon-scan), RECON_PUSH_USB (true),
# RECON_CALIB_MAX_AGE_H (12), RECON_STILL_MOVE_DEG (1: how far a joint may read during a still), SCAN_YAW_MIN (passed
# to the plan), RECON_FEMTOD (auto | false: never ask femtod),
# RECON_FEMTOCTL (femtoctl.py on the robot, ~/femto/femtoctl.py), RECON_FEMTOD_DIR (the still's folder on the robot,
# /dev/shm/femtod), RECON_FEMTOD_RUN_DIR (femtod's run directory on the robot, femtoctl's default /run/teleop-femtod;
# for a test host), RECON_WARM (auto | off: the build's warm server, when the code has teleop_recon/warm.py: the
# session's from just recon-warm, else the run's own), RECON_GPU_SKIP (the recordings' folders left off the GPU
# machine's copy, "ir aligned sdk-log"; empty: everything), RECON_KEEP_RUNS (20 run folders kept here, at least 1),
# RECON_FEMTOD_SLACK_S (60: how long a femtod record may run past its seconds before it counts as hung),
# RECON_ROBOT_SCENARIOS (the takes on the robot, /home/jetson/recordings/scenarios; for a test host), RECON_ARM_DEPTH
# (false: arm_depth's default), FEMTO_USBFS_MB (with arm_depth: the robot's USB memory during the sweep, default 128),
# RECON_KEEP_STATE (false: keep_state's default), RECON_SHAPE_NET (net's default).
#
# Exit: 0 delivered (or built, deliver=false), 1 failed (pipeline.json says why), 2 usage, 75 another run holds the lock.
# second: 0 also when nothing was replaced, 2 also when the run can't have a second pass, 75 also when the graphics card
# stayed busy. After anything but 0 the first scan stays the delivered one.
set -uo pipefail

kind=${1:-}; shift || true
case "$kind" in scan|rescan|deliver|second) ;; *) sed -n '2,14p' "$0" >&2; exit 2 ;; esac

REPO=$(cd "$(dirname "$0")/../.." && pwd)
cd "$REPO"
SESSION=${RECON_SESSION_DIR:-$HOME/recon-session}; SESSION=${SESSION/#\~/$HOME}
export RECON_SESSION_DIR=$SESSION
GPU=${GPU_HOST:-andrei@10.188.58.168}
GPU_RUNS=${RECON_GPU_RUNS:-analysis/recon-runs}
SCENARIO=${RECON_SCENARIO:-recon-scan}
FEMTOD=${RECON_FEMTOD:-auto}
FEMTOCTL=${RECON_FEMTOCTL:-}
FEMTOD_RUN_DIR=${RECON_FEMTOD_RUN_DIR:-}
WARM_MODE=${RECON_WARM:-auto}
GPU_SKIP=${RECON_GPU_SKIP-ir aligned sdk-log}

# ---- arguments ----
FROM="" AUTO="" WHY="" CALIB_ARG="" SPEED=0.4 SECONDS_=300 OBJ_CM=15 MOUNT="" STILL_S="" SWEEP_S=110
DEPTH_MODE=wfov_binned ENVIRONMENT=${RECON_ENVIRONMENT:-lab} DELIVER=true FILE="" PARK=true ARM_DEPTH="" KEEP_STATE="" WANT="" NET=${RECON_SHAPE_NET:-}
# The re-scan still's defaults (~/work/rescan-swarm/defaults.md, 2026-12-17: only N >= 70 passes the accuracy gate at
# 5 fps, stride buys nothing, pre-request frames stay off until the robot's rate study): settable per run, or for a
# session through the environment (just recon-serve passes it on to every re-scan).
FRAMES=${RECON_RESCAN_FRAMES:-70} STRIDE=${RECON_RESCAN_STRIDE:-1} PRE_MAX_S=${RECON_RESCAN_PRE_MAX_S:-0} DEPTH_FPS=${RECON_DEPTH_FPS:-5}
# The build's PLATE_FRAMES (robot/recon/tests pins the two equal): a re-scan's plate reads that many colour frames.
COLOR_FRAMES=${RECON_RESCAN_COLOR_FRAMES:-40}
for a in "$@"; do
    case "$a" in
        from=*) FROM=${a#from=} ;; auto=*) AUTO=${a#auto=} ;; why=*) WHY=${a#why=} ;; calib=*) CALIB_ARG=${a#calib=} ;;
        speed=*) SPEED=${a#speed=} ;; seconds=*) SECONDS_=${a#seconds=} ;; object_height_cm=*) OBJ_CM=${a#object_height_cm=} ;;
        camera_mount=*) MOUNT=${a#camera_mount=} ;; still_s=*) STILL_S=${a#still_s=} ;; sweep_s=*) SWEEP_S=${a#sweep_s=} ;;
        depth_mode=*) DEPTH_MODE=${a#depth_mode=} ;; environment=*) ENVIRONMENT=${a#environment=} ;;
        deliver=*) DELIVER=${a#deliver=} ;; file=*) FILE=${a#file=} ;; park=*) PARK=${a#park=} ;;
        frames=*) FRAMES=${a#frames=} ;; stride=*) STRIDE=${a#stride=} ;; pre_max_s=*) PRE_MAX_S=${a#pre_max_s=} ;;
        color_frames=*) COLOR_FRAMES=${a#color_frames=} ;;
        depth_fps=*) DEPTH_FPS=${a#depth_fps=} ;;
        arm_depth=*) ARM_DEPTH=${a#arm_depth=}
            [ "$kind" = scan ] || { echo "error: arm_depth is the full scan's (just recon-scan): a $kind never moves the arm" >&2; exit 2; }
            case "$ARM_DEPTH" in true|false) ;; *) echo "error: arm_depth is true or false" >&2; exit 2 ;; esac ;;
        keep_state=*) KEEP_STATE=${a#keep_state=}
            case "$kind" in scan|rescan) ;; *) echo "error: keep_state is for a build (just recon-scan, just recon-rescan)" >&2; exit 2 ;; esac
            case "$KEEP_STATE" in true|false) ;; *) echo "error: keep_state is true or false" >&2; exit 2 ;; esac ;;
        run=*|net=*)
            [ "$kind" = second ] || { echo "error: ${a%%=*} is the second pass's (just recon-second)" >&2; exit 2; }
            case "$a" in run=*) WANT=${a#run=} ;; *) NET=${a#net=} ;; esac ;;
        *=*) echo "error: unknown argument '$a'" >&2; exit 2 ;;
        *) if [ "$kind" = deliver ] && [ -z "$FILE" ]; then FILE=$a; else echo "error: arguments are key=value, got '$a'" >&2; exit 2; fi ;;
    esac
done
case "$AUTO" in ""|watch) ;; *) echo "error: auto is watch (or absent), got '$AUTO'" >&2; exit 2 ;; esac
[ -n "$STILL_S" ] || { [ "$kind" = rescan ] && STILL_S=14 || STILL_S=20; }
# The Femto Bolts take about 5.2 s from femto-record's start to both streaming (2026-12-17); the camera senders are
# stopped meanwhile, so the fallback capture's ETA (the headset's "back in") counts it.
FEMTO_START_S=${RECON_FEMTO_START_S:-6}
case "$FEMTO_START_S" in ""|*[!0-9]*) echo "error: RECON_FEMTO_START_S is whole seconds" >&2; exit 2 ;; esac
case "$DELIVER" in true|false) ;; *) echo "error: deliver is true or false" >&2; exit 2 ;; esac
case "$PARK" in true|false) ;; *) echo "error: park is true or false" >&2; exit 2 ;; esac
case "${RECON_ARM_DEPTH:-false}" in true|false) ;; *) echo "error: RECON_ARM_DEPTH is true or false" >&2; exit 2 ;; esac
[ "$ARM_DEPTH" = true ] && [ -n "$FROM" ] && echo "arm_depth=true changes nothing with from=: the recordings are already made"
ARM_DEPTH=${ARM_DEPTH:-${RECON_ARM_DEPTH:-false}}
case "${RECON_KEEP_STATE:-false}" in true|false) ;; *) echo "error: RECON_KEEP_STATE is true or false" >&2; exit 2 ;; esac
KEEP_STATE=${KEEP_STATE:-${RECON_KEEP_STATE:-false}}
for v in "$SPEED" "$SECONDS_" "$OBJ_CM" "$STILL_S" "$SWEEP_S" "$PRE_MAX_S" "$DEPTH_FPS"; do case "$v" in ""|*[!0-9.]*) echo "error: speed, seconds, object_height_cm, still_s, sweep_s, pre_max_s and depth_fps are numbers" >&2; exit 2 ;; esac; done
case "$DEPTH_FPS" in 0|0.|0.0*|.*) echo "error: depth_fps is a rate above 0 (5, 15, 30)" >&2; exit 2 ;; esac
for v in "$FRAMES" "$STRIDE"; do case "$v" in ""|*[!0-9]*|0*) echo "error: frames and stride are whole numbers from 1" >&2; exit 2 ;; esac; done
case "$COLOR_FRAMES" in 0) ;; ""|*[!0-9]*|0*) echo "error: color_frames is a whole number (0: every colour frame)" >&2; exit 2 ;; esac
case "$ENVIRONMENT" in *[!A-Za-z0-9._-]*|"") echo "error: environment is letters, digits, . _ -" >&2; exit 2 ;; esac
case "$FEMTOD" in auto|false) ;; *) echo "error: RECON_FEMTOD is auto or false" >&2; exit 2 ;; esac
case "$WARM_MODE" in auto) ;; off|false) WARM_MODE=off ;; *) echo "error: RECON_WARM is auto or off" >&2; exit 2 ;; esac
case "$FEMTOCTL$FEMTOD_RUN_DIR" in *[!A-Za-z0-9._/~-]*) echo "error: RECON_FEMTOCTL and RECON_FEMTOD_RUN_DIR are plain paths" >&2; exit 2 ;; esac
[ "$kind" = deliver ] && [ -z "$FILE" ] && { echo "error: recon-deliver takes a scan file" >&2; exit 2; }
if [ "$kind" = second ]; then
    [ -n "$NET" ] || { echo "error: the second pass needs the shape network: net=<its folder on the GPU machine>, or RECON_SHAPE_NET. How to install it: robot/recon/shape_net/README.md" >&2; exit 2; }
    case "$NET" in "$HOME"/*) NET="~/${NET#"$HOME"/}" ;; esac   # an unquoted ~ became this PC's home: the network is under the GPU account's
    case "$WANT" in *[!A-Za-z0-9._/~-]*) echo "error: run is a run's name or its path on the GPU machine" >&2; exit 2 ;; esac
fi
# The scan plan's camera mount: the wrist camera's measured colour pose in the robot calibration (x,y,z m in the wrist
# link, its axis's pitch below the link in degrees), unless camera_mount= gives one. scan-preview's own default is the
# twin's mount (20.6 deg down), about 20 deg off the real camera since it went back parallel to the gripper (2026-12-20).
if [ "$kind" = scan ] && [ -z "$MOUNT" ]; then
    MOUNT=$(python3 -c 'import json, math, sys
X = json.load(open(sys.argv[1]))["cameras"]["wrist"]["streams"]["color"]["pose"]["T_link_cam"]
print("%.4f,%.4f,%.4f,%.2f" % (X[0][3], X[1][3], X[2][3], math.degrees(math.asin(-X[2][2]))))' \
        "$REPO/robot/recon/teleop_recon/calib/data/jetrover-robot.json") \
        || { echo "error: no wrist camera mount in robot/recon/teleop_recon/calib/data/jetrover-robot.json" >&2; exit 2; }
fi

# ---- one run at a time (writes nothing when busy) ----
mkdir -p "$SESSION"
exec 9>>"$SESSION/.run.lock"
if ! flock -n 9; then echo "recon: another recon run holds $SESSION/.run.lock: busy (exit 75)" >&2; exit 75; fi

# The run's clock: /proc/uptime in centiseconds (monotonic; read without a fork). Stage marks go to $LRUN/marks.
now_cs() { local u; read -r u _ < /proc/uptime; u=${u/./}; NOW=$(( 10#$u )); }
cs_s() { printf '%d.%02d' $(( $1 / 100 )) $(( $1 % 100 )); }
now_cs; T0C=$NOW
STAMP=$(date -u +%Y%m%dT%H%M%SZ)
LRUN=$SESSION/runs/$STAMP-$kind
mkdir -p "$LRUN"
# tee runs in a session of its own, where Ctrl+C (it reaches the whole process group) does not find it: it must outlive
# the run to carry cleanup's lines, else the first of them would end the run by SIGPIPE before the robot's record is
# stopped and the lock released. (`trap '' INT` before the exec is not enough: bash 5.3 undoes it there.)
exec > >(exec setsid tee -a "$LRUN/run.log" 9>&-) 2>&1
TEE_PID=$!
# Background jobs leave fd 9 (the lock) behind (`9>&-`), and exit ends every one of them; flock -u releases the lock
# even if one survived (a lock belongs to the open file, not to one descriptor of it).
CM=""; ST_PID=""; PREP_PID=""; WARM_PID=""; WARM_ON=0; OBS_PID=""; FPID=""; FTAIL=""; REC_PID=""; REC_LABEL=""; REC_OUT=""; REC_T0=0
kill_tree() { local c; for c in $(pgrep -P "$1" 2>/dev/null); do kill_tree "$c"; done; kill "$1" 2>/dev/null; }
wait_for() { # pid seconds: waits up to that long for a child to end (and reaps it); 1 when it is still running
    local i=0; while kill -0 "$1" 2>/dev/null; do [ $i -ge $(( $2 * 10 )) ] && return 1; sleep 0.1; i=$(( i + 1 )); done
    wait "$1" 2>/dev/null; return 0; }
warm_stop() { # closing fd 8 ends the run's own warm server
    [ -n "$WARM_PID" ] || return 0
    exec 8>&-
    wait_for "$WARM_PID" 15 || { echo "warning: the warm server's ssh did not end within 15 s: stopped" >&2; kill_tree "$WARM_PID"; wait_for "$WARM_PID" 5; }
    WARM_PID=""; WARM_ON=0
}
cleanup() {
    trap '' INT PIPE # every step below is bounded; a second Ctrl+C would leave the robot's record and the lock behind
    kill -0 "$TEE_PID" 2>/dev/null || exec >> "$LRUN/run.log" 2>&1 # tee gone (killed): the log alone
    st_flush
    [ -n "$PREP_PID" ] && kill_tree "$PREP_PID"
    femtod_cleanup
    [ -n "$FPID" ] && kill -0 "$FPID" 2>/dev/null && { echo "  stopping femto-record (the robot restores its camera senders)"; kill_tree "$FPID"; }
    [ -n "$FTAIL" ] && kill "$FTAIL" 2>/dev/null
    [ -n "$OBS_PID" ] && kill_tree "$OBS_PID"
    warm_stop
    if [ -n "$CM" ]; then
        for h in gpu robot; do [ -S "$CM/$h" ] && ssh -o ControlPath="$CM/$h" -O exit x >/dev/null 2>&1; done
        rm -f "$CM"/*.starting "$CM/hold"; rmdir "$CM" 2>/dev/null
    fi
    arm_left
    flock -u 9
    exec 1>&- 2>&-; wait_for "$TEE_PID" 10 # not `wait`: after a Ctrl+C bash has forgotten this child and would not wait
}
# The last line when the arm moved and is neither at home nor parked limp, by what arm-power and joint-drive printed. Ctrl+C
# ends this script, but RobotHost goes on with a park and the Windows dotnet may go on with a sweep.
CTRL_C=0
arm_left() {
    awk '/^  parking: / || /the arm moves in [0-9]/ { before = out; moved = out = 1 } /^  holding: / { out = moved }
         /before anything moved/ { out = moved = before } /^  relaxed: / || /done: the arm is back at home/ { out = 0 }
         END { exit !out }' "$LRUN/run.log" 2> /dev/null || return 0
    if [ "$CTRL_C" = 1 ]; then echo "THE ARM IS NOT AT HOME and may still be moving (Ctrl+C does not stop a park, nor always a sweep): watch it. Where it stops it holds itself, torque on; just robot-off parks it (it moves)."
    else echo "THE ARM IS NOT AT HOME: it stands where it stopped, with its torque on. just robot-off parks it (it moves)."; fi
}
femtod_cleanup() { :; } # defined below, once the robot's helpers are
trap cleanup EXIT
# Old runs go, the newest RECON_KEEP_RUNS (at least 1) kept and never this one (PRUNE_SH: also the GPU machine's).
PRUNE_SH='k=$KEEP; case $k in ""|*[!0-9]*) echo "prune: KEEP=$k is not a number: nothing pruned" >&2; exit 0 ;; esac
[ "$k" -ge 1 ] || k=1
find "$D" -mindepth 1 -maxdepth 1 -type d -regextype posix-extended -regex ".*/20[0-9]{6}T[0-9]{6}Z-$KINDS" ! -name "$CUR" -printf "%T@ %p\0" \
    | sort -z -r -n | tail -z -n +"$k" | cut -z -d " " -f 2- | xargs -0 -r rm -rf --'
D=$SESSION/runs KEEP=${RECON_KEEP_RUNS:-20} CUR=$(basename "$LRUN") KINDS='[a-z]+' bash -c "$PRUNE_SH"
echo "recon $kind $STAMP: run folder $LRUN"

# ---- shared ssh connections: one per host for the run, opened in the background, closed at exit ----
# Clients never become masters (ControlMaster=no): a master that one of them forked would hold its pipes open. Until the
# socket is up a client connects on its own, which is also the fallback when the master cannot start.
CM=$(mktemp -d /tmp/recon-cm.XXXXXX)
ssh_master() { # name host
    : > "$CM/$1.starting"
    ( exec 9>&-; ssh -fN -o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=15 -o StrictHostKeyChecking=accept-new \
          -o ControlMaster=yes -o ControlPath="$CM/$1" -o ControlPersist=60 "$2" < /dev/null > /dev/null 2>> "$LRUN/ssh-master.log"
      rm -f "$CM/$1.starting" ) &
}
cm_wait() { local i=0; while [ -e "$CM/$1.starting" ] && [ ! -S "$CM/$1" ] && [ $i -lt 60 ]; do sleep 0.05; i=$(( i + 1 )); done; }
ssh_master gpu "$GPU"

# ---- the robot ----
if [ -z "${RECON_ROBOT_HOST:-}" ]; then
    if ip=$(just _robot-host "${JETROVER_HOST:-auto}"); then
        export RECON_ROBOT_HOST="jetson@$ip" JETROVER_HOST="$ip"
    else
        echo "warning: the robot was not found: no status reaches the headset and nothing can be delivered" >&2
        export RECON_ROBOT_HOST=""
    fi
fi
ROBOT_DIR=${RECON_ROBOT_DIR:-}
ROBOT_SCENARIOS=${RECON_ROBOT_SCENARIOS:-/home/jetson/recordings/scenarios}
RSSH=(-o BatchMode=yes -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15
      -o ControlMaster=no -o ControlPath="$CM/robot")
case "$RECON_ROBOT_HOST" in
    local:*) ;;
    *@*) export JETROVER_HOST=${JETROVER_HOST:-${RECON_ROBOT_HOST#*@}}
         ssh_master robot "$RECON_ROBOT_HOST"
         export RECON_SSH_OPTS="${RECON_SSH_OPTS:-} -o ControlMaster=no -o ControlPath=$CM/robot" ;;
esac
echo "robot: ${RECON_ROBOT_HOST:-none}  GPU machine: $GPU  session: $SESSION"
rl() { ( cd "$REPO/robot/recon" && PYTHONPATH="$PWD" python3 -m teleop_recon robot-link "$@" ); }
robot_ssh() { cm_wait robot; ssh "${RSSH[@]}" "$RECON_ROBOT_HOST" "$@"; }
q() { printf '%q' "$1"; }
qa() { local a s=""; for a in "$@"; do s+=" $(q "$a")"; done; printf '%s' "$s"; }
# Bounded calls: timeout_s 0 is none. --foreground keeps Ctrl+C reaching the command (timeout would otherwise move it
# out of the terminal's process group); a command still running TMO_KILL_S after the TERM gets KILL.
TMO_KILL_S=5
robot_ssh_t() { cm_wait robot; timeout --foreground -k $TMO_KILL_S "$1" ssh "${RSSH[@]}" "$RECON_ROBOT_HOST" "${@:2}"; }
robot_py_t() { # timeout_s script args...: a script of robot/recon/ run by the robot's python3 (local:DIR runs it here)
    local t=$1 s=$REPO/robot/recon/$2; shift 2
    case "$RECON_ROBOT_HOST" in
        local:*) RECON_DIR=${RECON_ROBOT_HOST#local:} timeout --foreground -k $TMO_KILL_S "$t" python3 - "$@" < "$s" ;;
        *) robot_ssh_t "$t" "python3 -$(qa "$@")" < "$s" ;;
    esac
}
robot_py() { robot_py_t 0 "$@"; }
femtoctl_cmd() { # ~ is left for the robot's shell
    printf 'python3 %s' "${FEMTOCTL:-~/femto/femtoctl.py}"; [ -z "$FEMTOD_RUN_DIR" ] || printf ' --run-dir %s' "$FEMTOD_RUN_DIR"; }

# ---- status, timings, failure ----
NOCAL=(); WARN=0; STAGE=""; FIRST_TEXT=$WHY; NOTES=()
[ "$AUTO" = watch ] && AUTOF=(--auto) || AUTOF=(--no-auto)
mark() { now_cs; echo "$1 $2 $NOW" >> "$LRUN/marks"; } # name start|end
remote() { echo "$1 $2" >> "$LRUN/remote"; }       # a duration measured on the robot's or the GPU machine's clock
# Status goes out asynchronously: st() leaves its arguments in $ST_DIR/req (atomic mv), and one writer sends the newest
# (a request not yet sent is replaced by a newer one). The elapsed time is taken when st() is called. Exit flushes it.
ST_DIR=$LRUN/.status
mkdir -p "$ST_DIR"
st_writer() {
    local args
    while :; do
        if [ -f "$ST_DIR/req" ] && mv -f "$ST_DIR/req" "$ST_DIR/cur" 2>/dev/null; then
            mapfile -d '' -t args < "$ST_DIR/cur"
            rl status "${args[@]}" > /dev/null || echo "warning: pipeline.json not written (${args[1]:-})" >&2
        elif [ -e "$ST_DIR/stop" ]; then
            return 0
        else
            sleep 0.05
        fi
    done
}
st_flush() { [ -n "$ST_PID" ] || return 0; : > "$ST_DIR/stop"; wait "$ST_PID" 2>/dev/null; ST_PID=""; }
st() { # state reason text eta [flags...]
    local state=$1 reason=$2 text=$3 eta=$4; shift 4
    if [ -n "$FIRST_TEXT" ]; then text=$FIRST_TEXT; FIRST_TEXT=""; fi
    local w=(--no-warning); [ "$WARN" = 1 ] && w=(--warning)
    [ -n "$RECON_ROBOT_HOST" ] || return 0
    now_cs
    printf '%s\0' --state "$state" --reason "$reason" --text "$text" --elapsed "$(( (NOW - T0C) / 100 ))" --eta "$eta" \
        "${AUTOF[@]}" "${w[@]}" "$@" > "$ST_DIR/req.$BASHPID" && mv -f "$ST_DIR/req.$BASHPID" "$ST_DIR/req"
}
if [ -n "$RECON_ROBOT_HOST" ]; then st_writer 9>&- & ST_PID=$!; fi
stage() { # name: closes the previous stage
    [ -n "$STAGE" ] && mark "$STAGE" end
    STAGE=$1
    [ -n "$STAGE" ] && { mark "$STAGE" start; echo "--- [$(cs_s $(( NOW - T0C ))) s] $STAGE"; }
}
report() {
    stage ""
    for n in "${NOTES[@]}"; do echo "note: $n"; done
    local b; b=$(grep -ao 'recon_scan_build_s [0-9.]*' "$LRUN/run.log" 2>/dev/null | tail -1) && remote build.recon_scan_build_s "${b##* }"
    now_cs
    { echo "recon $kind $STAMP: timings (s, the PC's monotonic clock from the run's start; dotted names are parts of a stage)"
      printf '  %-22s %8s %8s %8s\n' stage start end took
      [ -f "$LRUN/marks" ] && awk -v t0="$T0C" '
          $2 == "start" && !($1 in s) { o[++n] = $1; s[$1] = $3 } $2 == "end" { e[$1] = $3 }
          END { for (i = 1; i <= n; i++) { k = o[i]
                  if (k in e) printf "  %-22s %8.2f %8.2f %8.2f\n", k, (s[k] - t0) / 100, (e[k] - t0) / 100, (e[k] - s[k]) / 100
                  else printf "  %-22s %8.2f %8s %8s\n", k, (s[k] - t0) / 100, "-", "-" } }' "$LRUN/marks"
      printf '  %-22s %8s %8s %8s\n' total "" "" "$(cs_s $(( NOW - T0C )))"
      if [ -s "$LRUN/remote" ]; then
          echo "  measured on the robot or the GPU machine (s):"
          while read -r k v; do printf '  %-31s %8s\n' "$k" "$v"; done < "$LRUN/remote"
      fi; } | tee "$LRUN/timings.txt"
}
fail() { # reason text
    echo "recon $kind FAILED: $1: $2" >&2
    st failed "$1" "$2" 0
    report; exit 1
}
trap 'CTRL_C=1; fail Cancelled "cancelled at the PC"' INT TERM

# ---- the GPU machine ----
gpu() { cm_wait gpu; ssh -o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=30 -o ControlMaster=no -o ControlPath="$CM/gpu" "$GPU" "$@"; }
# Remote snippets run as `bash -c <snippet>` with their inputs as environment assignments; abs() makes a path under the
# GPU account's home absolute (the build cds into its code, so its paths must be).
ABS_SH='abs() { case $1 in /*) printf %s "$1" ;; "~"|"~/"*) printf %s "$HOME${1#\~}" ;; *) printf %s "$HOME/$1" ;; esac; }'
RUN_SPEC=$GPU_RUNS/$STAMP-$kind
RUN=""; GHOME=""; PASS=""; G_CAL=""
GENV=${RECON_GPU_ENV:-}; GENV=${GENV#\~/}
# The card's free memory over there, by the build's environment ($GENV). free_mib prints MiB: nvidia-smi's figure, else CUDA's
# (2027-01-01: after an update of the driver nvidia-smi fails until the machine restarts, and CUDA still works); nothing when
# neither answers. A card too full for CUDA to start has 0. Python is only started when nvidia-smi gives no number (seconds).
# card_wait waits up to $WAIT_S for $NEED MiB: 8 when the card stays busy, 7 when it can't be asked, 9 when CUDA can't for want
# of the build's environment.
CARD_SH="GENV=$(q "$GENV")"'
free_mib() {
    local f; f=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits 2> /dev/null | grep -m 1 -xE "[0-9]+")
    [ -z "$f" ] || { echo "$f"; return; }
    ( cd && source "${GENV:-envs/teleop-recon/bin/activate}" > /dev/null && timeout 60 python -W ignore -c "
import sys
try:
    import torch
    print(torch.cuda.mem_get_info()[0] >> 20)
except Exception as e:
    if \"out of memory\" not in str(e):
        sys.exit(\"  CUDA: \" + (str(e).strip() or repr(e)).splitlines()[0])
    print(0)" ); }
card_env() { (cd && [ -f "${GENV:-envs/teleop-recon/bin/activate}" ]); }
card_wait() {
    local free t0=$SECONDS said=""
    while :; do free=$(free_mib)
        [ -n "$free" ] || card_env || return 9
        [ -n "$free" ] || { echo "error: neither nvidia-smi nor CUDA says how much of the GPU is free" >&2; return 7; }
        [ "$free" -lt "$NEED" ] || { echo "  GPU: $free MiB free" >&2; return 0; }
        [ $(( SECONDS - t0 )) -lt "$WAIT_S" ] || { echo "error: the GPU stays busy ($free MiB free, $NEED needed)" >&2; return 8; }
        [ -n "$said" ] || echo "  GPU: $free MiB free, waiting for $NEED (shared machine)" >&2
        said=1; sleep 2; done; }
'
CARD_ABS_SH=$CARD_SH$ABS_SH
CARD_MUTE="the GPU machine's card can't be asked for its free memory"
gpu_abs() { case "$1" in /*) echo "$1" ;; *) echo "$GHOME/${1#\~/}" ;; esac; }
# The preparation, in the background from the start: the run folder (rec/ takes/ out/ code/), the build's code (as on
# disk here: robot/recon, the URDF, the profile it masks the arm with), the files staged in $LRUN/gpu-stage/out (the
# calibration), old runs pruned. It prints home=, run=, free_gb=, gpu_free_mib= and, for a calibration, calib= and calib_pass=.
PREP_SH=$CARD_ABS_SH'
set -e
R=$(abs "$R"); mkdir -p "$R/rec" "$R/takes" "$R/out" "$R/code"
tar -C "$R" -xzf -
: > "$R/code/.ready"
D=$(dirname "$R") CUR=$(basename "$R") KINDS="(scan|rescan)" bash -c "$PRUNE_SH"
cd "$(dirname "$R")"
echo "home=$HOME"; echo "run=$R"
echo "free_gb=$(df -BG --output=avail . | tail -1 | tr -dc 0-9)"
echo "gpu_free_mib=$(free_mib 2> /dev/null)"
case $C in "") exit 0 ;; out/*) C=$R/$C ;; *) C=$(abs "$C") ;; esac
echo "calib=$C"
echo "calib_pass=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1])).get(\"pass\"))" "$C" 2>/dev/null || echo unreadable)"'
PREP_ALSO=()   # more of the repo for the GPU machine
gpu_prep_bg() { # calib spec: a GPU path, out/calib.json when staged here, or empty
    local cal=$1 stage_args=()
    [ -d "$LRUN/gpu-stage/out" ] && stage_args=(-C "$LRUN/gpu-stage" out)
    ( mark gpu-prep start
      # tar exit 1 is "a file changed as we read it": the status writer's Python making __pycache__ (excluded) here
      tar -C "$REPO" --exclude=__pycache__ --exclude=.venv --exclude=.pytest_cache --warning=no-file-changed \
          --transform 's,^\(robot\|core\)/,code/\1/,' \
          -czf - robot/recon/teleop_recon robot/jetrover/urdf core/RobotProfiles/jetrover.json "${PREP_ALSO[@]}" "${stage_args[@]}" \
        | gpu "R=$(q "$RUN_SPEC") C=$(q "$cal") KEEP=$(q "${RECON_GPU_KEEP:-6}") PRUNE_SH=$(q "$PRUNE_SH") bash -c $(q "$PREP_SH")" > "$LRUN/gpu-prep.out"
      ps=("${PIPESTATUS[@]}"); rc=${ps[1]}; [ "${ps[0]}" -le 1 ] || rc=1
      mark gpu-prep end; exit $rc ) 9>&- &
    PREP_PID=$!
}
wait_prep() { # 0 when the GPU machine is ready; sets RUN, GHOME, PASS, G_CAL
    if [ -n "$PREP_PID" ]; then
        wait "$PREP_PID"; local rc=$?; PREP_PID=""
        [ $rc = 0 ] || { echo "error: preparing the GPU machine failed (exit $rc)" >&2; return 1; }
        local k v
        while IFS='=' read -r k v; do
            case "$k" in home) GHOME=$v ;; run) RUN=$v ;; calib) G_CAL=$v ;; calib_pass) PASS=$v ;;
                free_gb) echo "  GPU machine: $v GB free" ;; gpu_free_mib) echo "  GPU: ${v:-?} MiB free" ;; esac
        done < "$LRUN/gpu-prep.out"
    fi
    [ -n "$RUN" ] && [ -n "$GHOME" ]
}
# The build's warm server (teleop_recon warm, docs/recon-scan-delivery.md section 8), when the code has it. A session
# server (just recon-warm, which just recon-serve starts) on $GPU_RUNS/warm/warm.sock serves the run when it answers
# and runs this checkout's code; otherwise the run starts its own on $RUN/warm.sock, in the foreground of an attached
# ssh that this script holds through fd 8: closing fd 8 (at exit) ends that ssh's stdin, and the snippet then stops the
# server. It loads torch, CUDA and the networks and makes its code for the graphics card (7 s; 28 s the first time on a
# machine) while the cameras record. It writes $RUN/warm.state: session, run (serving) or none, which the build waits
# for. Measured 2026-12-28 on the 12-15 still: a new server's first build 21.6 s, its later ones 20.8 s (cold, 2026-12-17:
# 39.6 s).
WARM_SH=$ABS_SH'
R=$(abs "$R"); SS=$(abs "$SS"); mkdir -p "$R"
state() { echo "$1" > "$R/warm.state"; }
if [ -n "$GENV" ]; then source "$GENV" || { state none; exit 9; }; elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate; else state none; exit 9; fi
i=0; until [ -e "$R/code/.ready" ]; do sleep 0.1; i=$(( i + 1 )); [ $i -lt 600 ] || { state none; exit 1; }; done
cd "$R/code/robot/recon"
export PYTHONPATH=$PWD PYTHONUNBUFFERED=1
if [ -S "$SS" ] && python -c "import sys; from teleop_recon import warm; r = warm.status(sys.argv[1], 3.0); sys.exit(0 if r and r.get(\"fingerprint\") == warm.fingerprint() else 1)" "$SS"; then
    state session; echo "recon-warm: the session server on $SS serves this run"; cat > /dev/null; exit 0
fi
[ -S "$SS" ] && echo "recon-warm: the session server on $SS runs other code (or does not answer): this run starts its own"
python -m teleop_recon warm serve --sock "$R/warm.sock" --idle-exit-s 300 < /dev/null > "$R/warm.log" 2>&1 & p=$!
tail -n +1 -f --pid=$p "$R/warm.log" &
w=0; until grep -q "serving on" "$R/warm.log"; do kill -0 $p 2> /dev/null || break
    [ $w -lt 1200 ] || { echo "recon-warm: the run'"'"'s server is not serving after 120 s: stopped"; kill $p; break; }
    sleep 0.1; w=$(( w + 1 )); done
if grep -q "serving on" "$R/warm.log"; then state run; else state none; fi
cat > /dev/null
kill $p 2> /dev/null; wait $p'
warm_start() {
    [ "$WARM_MODE" = auto ] && [ -f "$REPO/robot/recon/teleop_recon/warm.py" ] || return 0
    exec 8> >(gpu "R=$(q "$RUN_SPEC") SS=$(q "$GPU_RUNS/warm/warm.sock") GENV=$(q "$GENV") bash -c $(q "$WARM_SH")" > "$LRUN/warm.log" 2>&1 9>&-)
    WARM_PID=$!; WARM_ON=1
    echo "  the build's warm server: the session's, or the run's own (log $LRUN/warm.log)"
}
# The build and the fetch of its scan in one ssh: with a warm server (WARM=1) it waits for $R/warm.state and sends the
# build there (the server waits for GPU memory itself: exit 75); without one it waits for GPU memory (card_wait:
# exit 8 when it stays busy, 7 when it can't be asked) and builds cold. The build's log goes to stderr (the run log), then
# the GPU-side build time, then the scan on stdout. Exit 9: no build environment.
BUILD_SH=$CARD_SH'set -o pipefail
if [ -n "$GENV" ]; then source "$GENV" || exit 9; elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate;
else echo "error: no build environment on the GPU machine: just recon-setup gpu (or RECON_GPU_ENV=<file to source>)" >&2; exit 9; fi
state=none
if [ "$WARM" = 1 ]; then i=0
    until [ -s "$R/warm.state" ] || [ $i -ge 300 ]; do sleep 0.1; i=$(( i + 1 )); done
    state=$(cat "$R/warm.state" 2> /dev/null); fi
case $state in run) export RECON_WARM_SOCK=$R/warm.sock ;; session) export RECON_WARM_SOCK=$SS ;; *) state=none ;; esac
[ "$state" != none ] || card_wait || exit $?
[ -z "$WA" ] || printf "%s\n" "$WA" > "$R/rescan.args"
cd "$R/code/robot/recon" || exit 1
t0=$(date +%s%N)
if [ "$state" = none ]; then PYTHONUNBUFFERED=1 PYTHONPATH=$PWD python -m teleop_recon build "$@" >&2 || exit $?
else PYTHONUNBUFFERED=1 PYTHONPATH=$PWD python -m teleop_recon warm build "$@" >&2 || exit $?; fi
t1=$(date +%s%N); echo "recon-run: gpu build_ms=$(( (t1 - t0) / 1000000 )) warm=$state" >&2
cat "$OUT"'
# --pair-dir: a full scan's build leaves what it found between the two Femtos there, by its calibration's sha256; the
# session's re-scans, which use the same calibration, take it from there, so the scene does not jump between them.
# WARMUP_ARGS: the build args of a re-scan of this run's still and calibration, one per line, written to
# $RUN/rescan.args: the session warm server's warm-up builds (recon-warm.sh) take the newest.
WARMUP_ARGS=""
gpu_build() { # build args... -> $LRUN/scan.tscan (the args name --out "$RUN/out/scan.tscan")
    local rc ms
    mark build.gpu start
    gpu "WA=$(q "$WARMUP_ARGS") GENV=$(q "$GENV") R=$(q "$RUN") SS=$(q "$(gpu_abs "$GPU_RUNS/warm/warm.sock")") OUT=$(q "$RUN/out/scan.tscan") WARM=$WARM_ON NEED=$(( ${RECON_GPU_MIN_FREE_MIB:-10000} )) WAIT_S=$(( ${RECON_GPU_WAIT_S:-300} )) RECON_GPU_MIN_FREE_MIB=$(( ${RECON_GPU_MIN_FREE_MIB:-10000} )) RECON_GPU_WAIT_S=$(( ${RECON_GPU_WAIT_S:-300} )) bash -c $(q "$BUILD_SH") build$(qa "$@")" > "$LRUN/scan.tscan.part"
    rc=$?; mark build.gpu end
    ms=$(grep -ao 'recon-run: gpu build_ms=[0-9]*' "$LRUN/run.log" 2>/dev/null | tail -1) && remote build.python_s "$(cs_s $(( ${ms##*=} / 10 )))"
    [ $rc = 0 ] || return $rc
    [ "$(head -c 4 "$LRUN/scan.tscan.part")" = TSCN ] || { echo "error: the fetched scan is not TSCN" >&2; return 1; }
    mv -f "$LRUN/scan.tscan.part" "$LRUN/scan.tscan"
}
build_failed() { # rc
    case $1 in 8|75) fail BuildFailed "the GPU machine is busy (no free memory)" ;; 7) fail BuildFailed "$CARD_MUTE" ;;
        9) fail BuildFailed "no build environment on the GPU machine" ;;
        *) fail BuildFailed "the scan build failed (see the run log)" ;; esac
}
# A recording for the GPU machine: gpu:<path> as is; a local folder copied (tar over ssh: scp is refused there).
gpu_path() { # src subdir -> prints the GPU path (absolute)
    local src=$1 sub=$2
    case "$src" in
        gpu:*) src=$(gpu_abs "${src#gpu:}"); gpu "test -d $(q "$src")" || { echo "error: no folder $src on the GPU machine" >&2; return 1; }; echo "$src" ;;
        *) src=${src/#\~/$HOME}; [ -d "$src" ] || { echo "error: no folder $src" >&2; return 1; }
           local mb; mb=$(du -sm "$src" | cut -f1)
           [ "$mb" -le $(( ${RECON_COPY_MAX_GB:-4} * 1024 )) ] || { echo "error: $src is $mb MB, over RECON_COPY_MAX_GB" >&2; return 1; }
           local t=$SECONDS
           if [ "$sub" = rec ]; then
               tar -C "$(dirname "$src")" -cf - "$(basename "$src")" | gpu_skip | gpu "tar -C $(q "$RUN/$sub") -xf -" || return 1
           else
               tar -C "$(dirname "$src")" -cf - "$(basename "$src")" | gpu "tar -C $(q "$RUN/$sub") -xf -" || return 1
           fi
           echo "  copied $(basename "$src") ($mb MB) in $(( SECONDS - t )) s" >&2
           echo "$RUN/$sub/$(basename "$src")" ;;
    esac
}
gpu_py() { # python -m teleop_recon <args...> in the run's code, under the build's environment; output streamed
    gpu "set -o pipefail
        if [ -n $(q "$GENV") ]; then source $(q "$GENV"); elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate;
        else echo 'error: no build environment on the GPU machine: just recon-setup gpu (or RECON_GPU_ENV=<file to source>)' >&2; exit 9; fi
        cd $(q "$RUN")/code/robot/recon && PYTHONUNBUFFERED=1 PYTHONPATH=\$PWD python -m teleop_recon$(qa "$@")"
}
gpu_wait_memory() { # the GPU is shared: wait until it has room (card_wait's exit codes)
    gpu "NEED=$(( ${RECON_GPU_MIN_FREE_MIB:-10000} )) WAIT_S=$(( ${RECON_GPU_WAIT_S:-300} )) bash -c $(q "$CARD_SH"card_wait)"
}
# The recordings' streams the build never reads ($RECON_GPU_SKIP, default IR, the SDK's aligned previews and its log:
# 20 % of a still's bytes) stay off the GPU machine's copy; the PC's copy keeps everything. A tar filter on a stream:
# members with one of those names as a folder below the recording's top folder are dropped; concatenated archives
# (rescan_still.py's joints.txt) come out as one.
TAR_SKIP_PY='import sys, tarfile
skip = set(sys.argv[1:])
tin = tarfile.open(fileobj=sys.stdin.buffer, mode="r|", ignore_zeros=True)
tout = tarfile.open(fileobj=sys.stdout.buffer, mode="w|", format=tarfile.PAX_FORMAT)
for m in tin:
    parts = m.name.strip("/").split("/")
    if not skip.intersection(parts[1:] if m.isdir() else parts[1:-1]):
        tout.addfile(m, tin.extractfile(m) if m.isreg() else None)
tout.close()'
gpu_skip() { if [ -n "$GPU_SKIP" ]; then python3 -c "$TAR_SKIP_PY" $GPU_SKIP; else cat; fi; }
# A tar stream into the run's $SUB folder (made if the preparation has not made it yet).
STREAM_SH=$ABS_SH'
R=$(abs "$R"); mkdir -p "$R/$SUB" && exec tar -x -i -C "$R/$SUB"'

# ---- capture helpers ----
newest() { ls -dt $1 2>/dev/null | head -1; }
# The arm's joints for a still: the observer port while the Femtos record (never displaces the headset), checked for
# motion; joint-probe only when no headset holds the joint port (it would take it over). The femtod re-scan reads
# robothost.json's arm block instead (rescan_still.py), so it uses neither.
# The observer starts before the still is requested and runs OBS_MARGIN_S past the still's length; it notes when it
# ended (the run's clock, $LRUN/observe.end), and observe_finish refuses a table that ended before the still did (exit 4):
# the PC's time at femtod's done line, which comes after the still's last frame.
OBS_MARGIN_S=${RECON_OBSERVE_MARGIN_S:-5}
case "$OBS_MARGIN_S" in ""|*[!0-9]*) echo "error: RECON_OBSERVE_MARGIN_S is whole seconds" >&2; exit 2 ;; esac
observe_start() {
    rm -f "$LRUN/joints-observed.txt" "$LRUN/observe.end"
    ( rl observe --seconds "$1" --out "$LRUN/joints-observed.txt" > "$LRUN/observe.log" 2>&1; rc=$?
      now_cs; echo "$NOW" > "$LRUN/observe.end"; exit $rc ) 9>&- &
    OBS_PID=$!
}
observe_stop() { [ -n "$OBS_PID" ] || return 0; kill_tree "$OBS_PID"; wait "$OBS_PID" 2>/dev/null; OBS_PID=""; }
observe_finish() { # still_dir [still_end_cs: the run's clock when the still had ended; checked against the observer's end]
    local still=$1 t_end=${2:-} rc=0
    [ -n "$OBS_PID" ] && { wait "$OBS_PID"; rc=$?; OBS_PID=""; }
    if [ "$rc" = 0 ] && [ -f "$LRUN/joints-observed.txt" ]; then
        # RECON_STILL_MOVE_DEG: how far (max - min) a joint may read during the still (default 1 deg). A held arm's servos
        # hunt a few counts of 0.24 deg (the elbow 1.7 deg over 8 s, 2026-12-18), so a held still needs about 3.
        local moved lim=${RECON_STILL_MOVE_DEG:-1.0027}
        case "$lim" in ""|*[!0-9.]*) echo "error: RECON_STILL_MOVE_DEG is degrees, got '$lim'" >&2; return 1 ;; esac
        moved=$(awk -v lim="$lim" '$1 ~ /^[1-4]$/ && ($5 - $4) * 57.2958 > lim { printf "motor %s moved %.1f deg; ", $1, ($5 - $4) * 57.2958 }' "$LRUN/joints-observed.txt")
        [ -n "$moved" ] && { echo "  $moved" >&2; return 3; }
        if [ -n "$t_end" ]; then
            local o_end; o_end=$(cat "$LRUN/observe.end" 2>/dev/null)
            case "$o_end" in ""|*[!0-9]*) echo "  the joint observer's end is unknown" >&2; return 4 ;; esac
            [ "$o_end" -ge "$t_end" ] || { echo "  the joint observer ended $(cs_s $(( t_end - o_end ))) s before the still did" >&2; return 4; }
        fi
        cp "$LRUN/joints-observed.txt" "$still/joints.txt"; echo "  joints: observer ($(head -1 "$still/joints.txt"))"; return 0
    fi
    echo "  joint observer: $(tail -1 "$LRUN/observe.log")" >&2
    if [ "$(rl robothost --get subscribed 2>/dev/null)" = true ]; then return 2; fi
    just joint-probe 3 > "$still/joints.txt" || return 1
    echo "  joints: joint-probe (no observer)"
}
femto_record_bg() { # label seconds [dabai] -> FPID, FLOG: femto-record in the background, its output shown; waits until
    # both Femto Bolts stream, with dabai=depth the arm's camera too; 1 when it ended before that, 2 when it hung
    local label=$1 secs=$2 dabai=${3:-false} n=2 w=0
    [ "$dabai" = false ] || n=3
    FLOG=$LRUN/femto-$label.log
    FEMTO_CLUSTER=false just femto-record "$label" "$secs" 5 5 false "$DEPTH_MODE" "$dabai" < /dev/null > "$FLOG" 2>&1 9>&- &
    FPID=$!
    tail -n +1 -f --pid=$FPID "$FLOG" 9>&- &
    FTAIL=$!
    until [ "$(grep -c '] started' "$FLOG")" -ge $n ]; do
        kill -0 $FPID 2>/dev/null || { echo "error: the Femtos did not start (see $FLOG)" >&2; return 1; }
        [ $w -ge 120 ] && { kill_tree $FPID; echo "error: the Femtos did not start within 120 s" >&2; return 2; }
        sleep 1; w=$(( w + 1 ))
    done
    echo "  the Femto Bolts stream (after $w s)"
}
still_has_depth() { # still_dir -> 0 when every Femto Bolt in its summary.json wrote depth frames. On 2026-12-20 both
    # recorded colour only (the depth engine refused, retCode 103, with each camera reporting its DC plugged) and
    # femto-record still exited 0, so the scan went on to sweep the arm for a still it could not build from.
    python3 - "$1/summary.json" <<'PY'
import json, sys
try:
    cams = json.load(open(sys.argv[1]))["cameras"]
except (OSError, ValueError, KeyError, TypeError) as e:
    sys.exit(f"error: no frame counts in {sys.argv[1]} ({e})")
femtos = {k: c for k, c in cams.items() if isinstance(c, dict) and c.get("kind", "femto-bolt") == "femto-bolt"}  # no kind: before 12-02
dry = [k for k, c in femtos.items() if not ((c.get("streams") or {}).get("depth") or {}).get("written")]
if not femtos or dry:
    sys.exit("error: no depth from " + (" and ".join(dry) if dry else "any Femto Bolt") + " (colour only)")
PY
}
arm_depth_note() { # sweep_dir -> one line when the arm camera (front) wrote under a third of seconds x fps depth frames
    python3 - "$1/summary.json" <<'PY'
import json, sys
try:
    s = json.load(open(sys.argv[1]))
    want = float(s["seconds"]) * float(s["fps"])
    got = (((s["cameras"].get("front") or {}).get("streams") or {}).get("depth") or {}).get("written") or 0
except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
    print(f"the arm camera's depth is unknown: no frame counts in {sys.argv[1]} ({e})")
else:
    if got < want / 3:
        print(f"the arm camera's depth is {'missing' if not got else 'nearly missing'} in the sweep ({got} of about {want:.0f} frames): "
              "the scan goes on with the Femtos' depth and the arm camera's colour")
PY
}
femto_still() { # label -> sets STILL (local folder): femto-record, the path without femtod; returns 6 when a Femto Bolt recorded no depth
    local label=$1 before rc; before=$(newest "recordings/depth/*-$label")
    femto_record_bg "$label" "$STILL_S" || return 1
    observe_start "$(( ${STILL_S%.*} + OBS_MARGIN_S ))"
    wait $FPID || { echo "error: femto-record failed (see $FLOG)" >&2; return 1; }
    STILL=$(newest "recordings/depth/*-$label")
    [ -n "$STILL" ] && [ "$STILL" != "$before" ] || { echo "error: femto-record left no new recordings/depth/*-$label" >&2; return 1; }
    observe_finish "$STILL"; rc=$?
    still_has_depth "$STILL" || return 6
    return $rc
}
# A femtod still's progress, from rescan_still.py's stderr: shown, logged on the run's clock, turned into status.
still_events() { # scan_text
    local line w name kv
    while IFS= read -r line; do
        now_cs; echo "$(cs_s $(( NOW - T0C ))) $line" >> "$LRUN/still-events.log"
        echo "  $line"
        case "$line" in
            "rescan-still: requested "*) mark still.femtod start ;;
            "rescan-still: accepted "*)
                w=${line#* wait_s=}; w=${w%% *}; w=${w%%.*}; case "$w" in ""|*[!0-9]*) w=0 ;; esac
                case "$line" in *" still="?*) name=${line##* still=}; echo "${name%% *}" > "$LRUN/still.accepted" ;; esac
                st scanning None "$1" $(( w + 2 )) ;;
            # streaming: the tar's first byte (during the capture with a streaming femtoctl); captured: femtod's done line
            "rescan-still: streaming "*) mark still.stream start ;;
            "rescan-still: captured "*)
                mark still.femtod end
                st copying None "sending the still to the GPU machine" 3 ;;
            "rescan-still: done "*)
                mark still.stream end
                for kv in $line; do case "$kv" in
                    still=*) name=${kv#still=}; echo "$name" > "$LRUN/still.name" ;;
                    stream_s=*|tail_s=*|capture_s=*|write_s=*|bytes=*) [ -n "${kv#*=}" ] && remote "robot.${kv%%=*}" "${kv#*=}" ;;
                esac; done ;;
            "rescan-still: error "*still=*)   # a still that broke after its stream began: femtod_still deletes the parts
                name=${line##* still=}; name=${name%% *}; echo "$name" > "$LRUN/still.partial" ;;
        esac
    done
}
# A femtod still, streamed robot -> PC (recordings/depth/, kept as today) and -> GPU machine (rec/) in one pipe.
# Returns rescan_still.py's exit (0 ok, 1 failed, 2 femtod not answering: nothing streamed, 3 the arm moved, 4 no fresh
# arm block: nothing started, 5 no joint sample after the still); on 0 sets STILL and G_STILL (relative until wait_prep).
# Bounded: the wrapper's own watchdog ends a stuck femtod (deleting its partial still on the robot), and the PC ends the
# wrapper RECON_FEMTOD_SLACK_S + 60 s after the still's frames should be in (exit 124: failed, as 1).
femtod_still() { # label scan_text wrapper-args...
    local label=$1 text=$2; shift 2
    local f=$LRUN/fd-$label tpid hpid rc trc ps name tmo
    tmo=$(awk -v n="$FRAMES" -v k="$STRIDE" -v fps="$DEPTH_FPS" -v s="$FD_SLACK_S" 'BEGIN { printf "%d", n * k / fps + s + 60 }')
    rm -f "$f.tar" "$f.err" "$LRUN/still.name" "$LRUN/still.partial" "$LRUN/still.accepted"; mkfifo "$f.tar" "$f.err"
    mkdir -p recordings/depth
    tar -x -i -C recordings/depth < "$f.tar" > "$f.localtar.log" 2>&1 9>&- & tpid=$!
    still_events "$text" < "$f.err" 9>&- & hpid=$!
    local wa=(--label "$label" --depth-fps "$DEPTH_FPS")
    [ -n "$FEMTOCTL" ] && wa+=(--femtoctl "$FEMTOCTL")
    [ -n "${RECON_FEMTOD_DIR:-}" ] && wa+=(--dir "$RECON_FEMTOD_DIR")
    [ -n "$FEMTOD_RUN_DIR" ] && wa+=(--run-dir "$FEMTOD_RUN_DIR")
    case "$RECON_ROBOT_HOST" in local:*) ;; *) [ -n "$ROBOT_DIR" ] && wa+=(--recon-dir "$ROBOT_DIR") ;; esac
    robot_py_t "$tmo" rescan_still.py "${wa[@]}" "$@" 2> "$f.err" | tee "$f.tar" | gpu_skip | gpu "R=$(q "$RUN_SPEC") SUB=rec bash -c $(q "$STREAM_SH")" >&2
    ps=("${PIPESTATUS[@]}")
    wait $tpid; trc=$?
    wait $hpid
    rm -f "$f.tar" "$f.err"
    rc=${ps[0]}
    # The wrapper's exit is the verdict (a broken stream may still look whole to a tar reader). A failure after the stream
    # began (exit 1, a timeout, a signal: anything but 0 and 2-5) leaves part of the still on the PC and the GPU machine:
    # both are deleted (the wrapper deletes the robot's). Exits 3 and 5 come after a whole still, which is kept on the PC
    # and the GPU machine (the run's) to show what the arm or its feedback did; the robot's copy is gone either way.
    [ "$rc" = 124 ] && echo "error: the still's wrapper did not end within $tmo s: stopped" >&2
    case $rc in 0|2|3|4|5) name="" ;; *) name=$(cat "$LRUN/still.partial" 2>/dev/null) || name=""
        [ -n "$name" ] || name=$(cat "$LRUN/still.accepted" 2>/dev/null) || name="" ;; esac
    if [ -n "$name" ]; then
        case $name in */*|.|..) ;; *)
            [ -d "recordings/depth/$name" ] && rm -r -- "recordings/depth/$name"
            gpu "P=$(q "$RUN_SPEC/rec/$name") bash -c $(q "$ABS_SH"'; d=$(abs "$P"); [ ! -d "$d" ] || rm -r -- "$d"')" \
                || echo "warning: the partial still $RUN_SPEC/rec/$name was not deleted on the GPU machine" >&2
            echo "  the still broke after it began streaming: its partial copies ($name) deleted" ;; esac
    fi
    [ "$rc" = 0 ] || return "$rc"
    [ "${ps[1]}" = 0 ] && [ "${ps[2]}" = 0 ] && [ "${ps[3]}" = 0 ] || { echo "error: the still did not reach the GPU machine (tee ${ps[1]}, filter ${ps[2]}, ssh ${ps[3]})" >&2; return 1; }
    [ "$trc" = 0 ] || { echo "error: the PC's copy of the still failed: $(tail -1 "$f.localtar.log")" >&2; return 1; }
    name=$(cat "$LRUN/still.name" 2>/dev/null)
    [ -n "$name" ] && [ -d "recordings/depth/$name" ] || { echo "error: the still's name did not arrive" >&2; return 1; }
    STILL=recordings/depth/$name
    G_STILL=$RUN_SPEC/rec/$name
    echo "  still $STILL ($(du -sm "$STILL" | cut -f1) MB), also on the GPU machine"
}
femtod_up() { # femtod answers on the robot (bounded: a femtod that accepts but never answers counts as down)
    [ "$FEMTOD" = auto ] || return 1
    case "$RECON_ROBOT_HOST" in local:*) timeout --foreground -k $TMO_KILL_S 20 python3 "${FEMTOCTL:-$HOME/femto/femtoctl.py}" ${FEMTOD_RUN_DIR:+--run-dir "$FEMTOD_RUN_DIR"} status > /dev/null 2>&1 ;;
        "") return 1 ;; *) robot_ssh_t 20 "$(femtoctl_cmd) status" > /dev/null 2>&1 ;; esac
}
# The full scan's recordings through femtod: `femtoctl record` on the robot (its final JSON line names the folder), then
# one pipe robot -> PC and -> GPU machine, the robot's copy deleted once the PC holds every file. From the request on,
# REC_LABEL names the record until it is pulled: if the run ends before that (a failure, a timeout, Ctrl+C), exit stops
# it when femtod still runs it and deletes its folder on the robot (femtod_job.py discard, guarded), so no recording is
# left there. Every call is bounded: the record by its seconds + RECON_FEMTOD_SLACK_S (60), the others by their own.
FD_SLACK_S=${RECON_FEMTOD_SLACK_S:-60}
case "$FD_SLACK_S" in ""|*[!0-9]*) echo "error: RECON_FEMTOD_SLACK_S is whole seconds" >&2; exit 2 ;; esac
femtod_job() { # timeout_s accepted|discard label args...
    local t=$1 c=$2 l=$3; shift 3
    local fa=(); [ -n "$FEMTOCTL" ] && fa+=(--femtoctl "$FEMTOCTL"); [ -n "$FEMTOD_RUN_DIR" ] && fa+=(--run-dir "$FEMTOD_RUN_DIR")
    robot_py_t "$t" femtod_job.py "$c" "$l" "${fa[@]}" "$@"
}
# A bound on how long ago this run requested its record (femtod's elapsed_s for it is never more: the PC's clock starts
# before the request leaves); 2 s for rounding. A larger slack took another run's record finished just before for ours.
rec_age_s() { now_cs; echo $(( (NOW - REC_T0) / 100 + 2 )); }
rec_refused() { # femtoctl ended with femtod's refusal (busy, bad_request: no folder): the record was never this run's
    [ -n "$REC_PID" ] && kill -0 "$REC_PID" 2>/dev/null && return 1
    [ -s "$REC_OUT" ] || return 1
    python3 -c 'import json,sys; m=json.loads(open(sys.argv[1]).read().strip().splitlines()[-1]); sys.exit(0 if m.get("ok") is False and "error" in m and not m.get("dir") and m.get("event") != "failed" else 1)' "$REC_OUT" 2>/dev/null
}
femtod_record_bg() { # label seconds out_file -> REC_PID: the record in the background; 0 once femtod has taken it
    local secs=${2%.*}
    REC_LABEL=$1 REC_OUT=$3; now_cs; REC_T0=$NOW
    : > "$3"
    robot_ssh_t $(( ${secs:-0} + FD_SLACK_S )) "$(femtoctl_cmd) record $(q "$1") --seconds $(q "$2") --out-fps 5" > "$3" 2> "$3.err" 9>&- &
    REC_PID=$!
    # femtoctl prints femtod's accepted line only with its final one: femtod's status shows the job instead.
    femtod_job 40 accepted "$1" --within-s "$(rec_age_s)" --timeout-s 15 >> "$LRUN/femtod-job.log" 2>&1; local rc=$?
    tail -1 "$LRUN/femtod-job.log" | sed 's/^/  /'
    if [ $rc != 0 ] || ! { kill -0 "$REC_PID" 2>/dev/null || grep -q '"ok": *true' "$3"; }; then
        wait_for "$REC_PID" 5
        rec_refused && { REC_LABEL=""; REC_PID=""; } # femtod runs someone else's job: nothing of this run's to stop
        echo "error: femtod did not take the record $1 (femtoctl: $(tail -c 300 "$3")$(tail -c 200 "$3.err"))" >&2
        return 1
    fi
}
femtod_record_wait() { # -> 0 when the record ended with its done line (REC_OUT)
    local rc
    wait "$REC_PID"; rc=$?; REC_PID=""
    [ $rc = 0 ] && return 0
    case $rc in 124|137) echo "error: femtoctl record did not end within its seconds + $FD_SLACK_S s" >&2 ;; esac
    return 1
}
femtod_discard() { # [--dir DIR]: this run's record stopped if femtod still runs it, and its folder deleted on the robot
    [ -n "$REC_LABEL" ] || return 0
    femtod_job 90 discard "$REC_LABEL" --within-s "$(rec_age_s)" "$@" 2>&1 | sed 's/^/  /'
    local rc=${PIPESTATUS[0]}
    [ $rc = 0 ] && REC_LABEL=""
    return $rc
}
femtod_cleanup() { # at exit: a record not pulled is stopped and deleted
    [ -n "$REC_LABEL" ] || return 0
    if rec_refused; then echo "  femtod refused the record $REC_LABEL: nothing of this run's on the robot"; REC_LABEL=""; return 0; fi
    local d=""
    [ -s "$REC_OUT" ] && d=$(fd_dir "$REC_OUT" 2>/dev/null)
    echo "  the femtod record $REC_LABEL was not pulled: deleting it on the robot"
    femtod_discard ${d:+--dir "$d"} || echo "warning: the femtod record $REC_LABEL may be left on the robot (see above)" >&2
    if [ -n "$REC_PID" ]; then wait_for "$REC_PID" 10 || { kill_tree "$REC_PID"; wait_for "$REC_PID" 5; }; REC_PID=""; fi
}
fd_dir() { python3 -c 'import json,sys; print(json.loads(open(sys.argv[1]).read().strip().splitlines()[-1])["dir"])' "$1"; }
femtod_pull() { # done_json_file -> prints the local folder; the robot's copy is deleted, whole or not (its disk first)
    local d name n_robot n_pc rc tpid
    d=$(fd_dir "$1") || { echo "error: no done line from femtoctl record: $(tail -c 300 "$1")" >&2; return 1; }
    name=$(basename "$d")
    mkdir -p recordings/depth
    rm -f "$LRUN/pull.tar"; mkfifo "$LRUN/pull.tar"
    tar -x -C recordings/depth < "$LRUN/pull.tar" >&2 9>&- & tpid=$!
    robot_ssh "tar -C $(q "$(dirname "$d")") -cf - $(q "$name")" | tee "$LRUN/pull.tar" | gpu_skip | gpu "R=$(q "$RUN_SPEC") SUB=rec bash -c $(q "$STREAM_SH")" >&2
    rc=$(( PIPESTATUS[0] | PIPESTATUS[1] | PIPESTATUS[2] | PIPESTATUS[3] ))
    wait $tpid || rc=1
    rm -f "$LRUN/pull.tar"
    [ $rc = 0 ] || { echo "error: pulling $d failed" >&2; return 1; }
    n_robot=$(robot_ssh_t 60 "find $(q "$d") -type f | wc -l")
    n_pc=$(find "recordings/depth/$name" -type f | wc -l)
    if [ -z "$n_robot" ] || [ "$n_robot" != "$n_pc" ]; then
        echo "error: $name has ${n_robot:-?} files on the robot, $n_pc here: the robot's copy is deleted anyway (its disk), the PC keeps what arrived" >&2
        femtod_discard --dir "$d" >&2
        return 1
    fi
    femtod_discard --dir "$d" >&2 || echo "warning: $d not deleted on the robot" >&2
    REC_LABEL=""
    echo "recordings/depth/$name"
}

# ---- deliver ----
deliver_scan() { # file
    local f=$1
    [ -n "$RECON_ROBOT_HOST" ] || { echo "error: no robot to deliver to (RECON_ROBOT_HOST)" >&2; return 1; }
    rl deliver "$f" --wait-offer 5 || return 1
    if [ "${RECON_PUSH_USB:-true}" = true ] && just _adb devices 2>/dev/null | awk 'NR > 1 && $2 == "device" { f = 1 } END { exit !f }'; then
        echo "  a headset is on USB: pushing the scan to it too"
        just push-galaxy-scene "$f" robot || echo "warning: push-galaxy-scene failed; the robot offers the scan anyway" >&2
    fi
}

if [ "$kind" = deliver ]; then
    stage deliver
    st delivering None "sending the scan to the robot" 10
    deliver_scan "$FILE" || fail DeliverFailed "delivery to the robot failed"
    st delivered None "scan delivered" 0
    report; exit 0
fi

# ======================================================================== second
# The second pass over a finished run on the GPU machine (docs/recon-scan-delivery.md section 8). It works in a folder of its own inside
# that run's (second/: this checkout's code, and the bodies until a pass has ended well), so it never counts as a run there.
# LOOK_SH: which run, and whether its build's state is there. Exit 2: nothing to do a second pass on, or with.
LOOK_SH=$ABS_SH'
if [ -n "$WANT" ]; then case $WANT in */*) R=$(abs "$WANT") ;; *) R=$(abs "$RUNS")/$WANT ;; esac
    [ -f "$R/out/scan.tscan" ] || { echo "error: no finished scan in $R on the GPU machine" >&2; exit 2; }
else R=$(for f in "$(abs "$RUNS")"/20*Z-{scan,rescan}/out/scan.tscan; do [ ! -f "$f" ] || echo "$f"; done | sort | tail -n 1); R=${R%/out/scan.tscan}
    [ -n "$R" ] || { echo "error: no finished scan in $RUNS on the GPU machine: run just recon-scan first" >&2; exit 2; }; fi
case $NET in *" "*) ;; *) n=$(abs "$NET")
    [ -x "$n/env/bin/python" ] || { [ ! -d "$n" ] && command -v "$NET" > /dev/null; } \
        || { echo "error: there is no shape network at $NET on the GPU machine: robot/recon/shape_net/README.md says how to install it" >&2; exit 2; } ;; esac
rm -rf "$R/second/code"
if [ -f "$R/out/scan.state" ]; then s=yes; else s=no; rm -rf "$R/second"; fi
echo "$s $R"'
# The arguments of that run's build, from its scan's own manifest, each ended by a NUL. Exit 2: building again would not help.
# 3: the pass would decline this scan (gate.py), so it isn't built again for it.
AGAIN_SH='if [ -n "$GENV" ]; then source "$GENV" || exit 9; elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate; else exit 9; fi
cd "$R/second/code/robot/recon" && python -c "
import os, sys
from teleop_recon import scan_file
from teleop_recon.second import gate
run = sys.argv[1]
s = scan_file.load(run + \"/out/scan.tscan\")
m = s.manifest
why = gate.declined(m)
if why:
    sys.exit(print(\"  \" + why, file=sys.stderr) or 3)
kept = (m.get(\"scores\") or {}).get(\"kept\") or {}
n = sum(len(kept.get(k) or ()) for k in (\"there\", \"moved\", \"unseen\"))
if n:
    sys.exit(print(f\"error: this re-scan took {n} things over from the scan before it, and nothing is known of their pictures: a second pass needs a full scan (just recon-scan)\", file=sys.stderr) or 2)
c, recs = m[\"calibration\"], m[\"recordings\"]
gone = [p for p in [*recs, c[\"path\"]] if not os.path.exists(p)]
if gone:
    sys.exit(print(\"error: this run has no state, and it cannot be built again: gone from the GPU machine: \" + \", \".join(gone), file=sys.stderr) or 2)
a = [x for r in recs for x in (\"--recording\", r)] + [\"--calib\", c[\"path\"]]
a += [\"--takes-root\", run + \"/takes\"] if len(recs) > 1 else []
a += [\"--environment\", s.environment, \"--pair-dir\", os.path.dirname(run) + \"/pairs\"]
a += [\"--allow-failed-calib\"] if c[\"allowed_failed\"] else []
# only what this script said: the build adds its own notes again
mine = (\"calibrate exit \", \"the session calibration did not pass\", \"the Femtos\x27 agreement was not shown\")
a += [x for t in c[\"build_notes\"] if t.startswith(mine) for x in (\"--calib-note\", t)]
sys.stdout.write(\"\".join(x + \"\\0\" for x in a))
" "$R"'
# The pass. It ends when this side does: its stdin is held open from here (a dropped ssh alone would leave it on the card for minutes,
# and then change the scan with nobody there). stdout: a tar of the summary and, after a good pass, the scans.
SECOND_SH='exec 3<&0
if [ -n "$GENV" ]; then source "$GENV" || exit 9; elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate; else exit 9; fi
cd "$R/second/code/robot/recon" || exit 1
rm -f "$R/out/second.json"
PYTHONUNBUFFERED=1 PYTHONPATH=$PWD python -m teleop_recon second --scan "$R/out/scan.tscan" --state "$R/out/scan.state" --net "$NET" \
    --work "$R/second/work" --wait "$WAIT_S" --json "$R/out/second.json" < /dev/null >&2 3<&- & p=$!
{ read -r _ <&3; kill $p; } > /dev/null 2>&1 & w=$!
wait $p; rc=$?; kill $w 2> /dev/null
set --; [ ! -f "$R/out/second.json" ] || set -- second.json
if [ $rc = 0 ]; then rm -rf "$R/second/work"; for f in scan.tscan scan.first.tscan; do [ ! -f "$R/out/$f" ] || set -- "$@" $f; done; fi
[ $# = 0 ] || tar -C "$R/out" -cf - "$@" || { [ $rc != 0 ] || rc=1; }
exit $rc'
stays() { # exit code, text: it ended without a new scan, the first one stays the offered one
    echo "recon second: $2"; st idle None "$2" 0; report; exit "$1"; }
DECLINED="no second pass: the arm camera's place isn't known for sure"     # gate.py's reason in the headset's 62 characters
if [ "$kind" = second ]; then
    stage look
    look=$(gpu "RUNS=$(q "$GPU_RUNS") WANT=$(q "$WANT") NET=$(q "$NET") bash -c $(q "$LOOK_SH")"); rc=$?
    case $rc in 0) ;; 2) exit 2 ;; *) fail CopyFailed "the GPU machine is not reachable" ;; esac
    G_RUN=${look#* }
    echo "  the scan: $G_RUN/out/scan.tscan"
    RUN_SPEC=$G_RUN/second PREP_ALSO=(robot/recon/shape_net)
    gpu_prep_bg ""
    if [ "${look%% *}" = no ]; then
        stage build
        wait_prep || fail CopyFailed "the GPU machine is not reachable"
        gpu "R=$(q "$G_RUN") GENV=$(q "$GENV") bash -c $(q "$AGAIN_SH")" > "$LRUN/build.args"; rc=$?
        case $rc in 0) ;; 2) exit 2 ;; 3) stays 0 "$DECLINED" ;; 9) fail BuildFailed "no build environment on the GPU machine" ;;
            *) fail Other "the scan's own record could not be read (see the run log)" ;; esac
        mapfile -d '' -t again < "$LRUN/build.args"
        echo "  this run kept no state (keep_state=true keeps it): its scan is built once more from the same recordings"
        st building None "second pass: building the scan once more" 300
        warm_start
        gpu_build "${again[@]}" --out "$RUN/out/scan.tscan" --keep-state "$RUN/out/scan.state"; rc=$?
        warm_stop   # the network needs most of the card
        case $rc in 0) ;; 8|75) stays 75 "the graphics card is busy: the scan stays as it is" ;; *) build_failed $rc ;; esac
        rm -f "$LRUN/scan.tscan"
        gpu "cd $(q "$RUN/out") && [ -f scan.state ] && mv -f scan.tscan scan.state $(q "$G_RUN/out/")"; rc=$?
        case $rc in 0) ;; 1) stays 2 "the build kept no state: a full scan is needed" ;; *) fail CopyFailed "the GPU machine is not reachable" ;; esac
    fi
    stage second
    st building None "second pass over the scan: it can be used meanwhile" 240
    wait_prep || fail CopyFailed "the GPU machine is not reachable"
    mkfifo "$CM/hold" && exec 7<> "$CM/hold" || fail Other "no pipe in $CM"
    gpu "R=$(q "$G_RUN") NET=$(q "$NET") GENV=$(q "$GENV") WAIT_S=$(( ${RECON_GPU_WAIT_S:-300} )) bash -c $(q "$SECOND_SH")" <&7 > "$LRUN/second.tar"; rc=$?
    exec 7>&-
    [ ! -s "$LRUN/second.tar" ] || tar -C "$LRUN" -xf "$LRUN/second.tar" || fail CopyFailed "the second pass ended, but its result did not arrive: it is in $G_RUN/out on the GPU machine"
    rm -f "$LRUN/second.tar"
    case $rc in 0) ;; 75) stays 75 "the graphics card is busy: the scan stays as it is" ;;
        2) stays 2 "no second pass on this scan: it stays as it is" ;;
        9) fail BuildFailed "no build environment on the GPU machine" ;; *) fail BuildFailed "the second pass failed: the scan stays as it is" ;; esac
    n=$(python3 -c 'import json, sys
s = json.load(open(sys.argv[1]))
if s.get("declined"):
    print("  " + s["declined"], file=sys.stderr)
    sys.exit(print("declined"))
print("  doubted: " + (", ".join("%s (%.2f)" % (d["name"], d["score"]) for d in s["doubted"]) or "nothing"), file=sys.stderr)
for r in s["replaced"]:
    print("  replaced: %s, gain %.3f (%.3f -> %.3f)" % (r["name"], r["gain"], r["before"], r["after"]), file=sys.stderr)
print(len(s["replaced"]))' "$LRUN/second.json") || fail Other "the second pass left no readable summary"
    [ "$n" != declined ] || { rm -f "$LRUN/scan.tscan"; stays 0 "$DECLINED"; }
    [ "$n" != 0 ] || { rm -f "$LRUN/scan.tscan"; stays 0 "second pass: nothing replaced, the scan stays as it is"; }
    for f in scan.tscan scan.first.tscan; do
        [ "$(head -c 4 "$LRUN/$f" 2>/dev/null)" = TSCN ] || fail CopyFailed "the second pass ended, but its result did not arrive: it is in $G_RUN/out on the GPU machine"
    done
    echo "  the new scan: $LRUN/scan.tscan"
    echo "  the first scan: $LRUN/scan.first.tscan (to go back to it: just recon-deliver $LRUN/scan.first.tscan)"
    if [ "$DELIVER" = true ]; then
        stage deliver
        st delivering None "sending the scan to the robot" 10
        deliver_scan "$LRUN/scan.tscan" || fail DeliverFailed "delivery to the robot failed: once more with just recon-deliver $LRUN/scan.tscan"
        now_cs; st delivered None "second pass done ($(( (NOW - T0C) / 100 )) s)" 0
    fi
    report; exit 0
fi

# ======================================================================== rescan
if [ "$kind" = rescan ]; then
    CAL=${CALIB_ARG:-$SESSION/calib.json}
    if [ -z "$CALIB_ARG" ] && ! ( cd robot/recon && PYTHONPATH=$PWD python3 -c 'import sys; from teleop_recon.robot_link import calib_ready; sys.exit(0 if calib_ready() else 1)' ); then
        echo "recon rescan: no session calibration younger than ${RECON_CALIB_MAX_AGE_H:-12} h in $SESSION (D5): run just recon-scan" >&2
        FIRST_TEXT=""; st scan_needed NoSessionCalibration "no session calibration: run a full scan" 0 --no-calibration-ready
        report; exit 1
    fi
    case "$CAL" in
        gpu:*) CAL_SPEC=${CAL#gpu:} ;;
        *) [ -f "$CAL" ] || fail Other "no calibration file $CAL"
           mkdir -p "$LRUN/gpu-stage/out"; cp "$CAL" "$LRUN/gpu-stage/out/calib.json"; CAL_SPEC=out/calib.json ;;
    esac
    gpu_prep_bg "$CAL_SPEC"
    warm_start
    TEXT="recording the scene (Femtos): keep it still"
    G_STILL=""
    if [ -n "$FROM" ]; then
        STILL=$FROM
    else
        stage capture-still
        rc=2
        if [ "$FEMTOD" = auto ]; then
            # The ETA until femtod's accepted line gives wait_s: the frames after the request at 5 fps.
            st scanning None "$TEXT" "$(awk -v n="$FRAMES" -v k="$STRIDE" -v p="$PRE_MAX_S" -v f="$DEPTH_FPS" 'BEGIN { e = n * k / f - p; printf "%d", (e < 0 ? 0 : e) + 3 }')"
            femtod_still rescan-still "$TEXT" --frames "$FRAMES" --stride "$STRIDE" --pre-max-s "$PRE_MAX_S" --color-frames "$COLOR_FRAMES"; rc=$?
            if [ $rc = 4 ]; then
                # RobotHost has no arm block (older, or not running): the PC watches the joints, as femto-record's path does.
                echo "  no fresh arm block in robothost.json: the joint observer checks the still instead (no pre-request frames)"
                observe_start "$(awk -v n="$FRAMES" -v k="$STRIDE" -v f="$DEPTH_FPS" -v m="$OBS_MARGIN_S" 'BEGIN { printf "%d", n * k / f + m }')"
                femtod_still rescan-still "$TEXT" --frames "$FRAMES" --stride "$STRIDE" --pre-max-s 0 --no-arm-check --color-frames "$COLOR_FRAMES"; rc=$?
                now_cs; t_still_end=$NOW
                if [ $rc = 0 ]; then
                    observe_finish "$STILL" "$t_still_end"; orc=$?
                    case $orc in 0) ;; 3) fail CaptureFailed "the arm moved during the re-scan: keep it still" ;;
                        4) fail CaptureFailed "the joint observer ended before the re-scan's still did: the arm is unchecked" ;;
                        2) fail CaptureFailed "no joint observer on RobotHost (redeploy it)" ;; *) fail CaptureFailed "no joints for the still" ;; esac
                    wait_prep || fail CopyFailed "the GPU machine is not reachable"
                    gpu "cat > $(q "$(gpu_abs "$G_STILL")/joints.txt")" < "$STILL/joints.txt" || fail CopyFailed "copying the joints failed"
                else
                    observe_stop
                fi
            fi
            [ $rc = 0 ] && { still_has_depth "$STILL" || rc=6; }
            case $rc in
                0) ;;
                2) echo "  femtod does not answer on the robot: femto-record instead (the camera senders stop meanwhile)"
                   NOTES+=("femtod did not answer: the still came from femto-record") ;;
                3) fail CaptureFailed "the arm moved during the re-scan: keep it still" ;;
                5) fail CaptureFailed "no joint feedback from RobotHost during the re-scan" ;;
                6) fail CaptureFailed "the Femtos recorded no depth: check their 12 V power, then replug them" ;;
                *) fail CaptureFailed "the Femto still failed (femtod)" ;;
            esac
        fi
        if [ $rc = 2 ]; then
            st scanning None "$TEXT" $(( ${STILL_S%.*} + FEMTO_START_S + 2 )) --video-interrupted
            femto_still rescan-still; rc=$?
            case $rc in 0) ;; 3) fail CaptureFailed "the arm moved during the re-scan: keep it still" ;;
                2) fail CaptureFailed "no joint observer on RobotHost (redeploy it)" ;;
                6) fail CaptureFailed "the Femtos recorded no depth: check their 12 V power, then replug them" ;; *) fail CaptureFailed "the Femto still failed" ;; esac
        fi
    fi
    stage copy
    st copying None "copying the still to the GPU machine" 100
    wait_prep || fail CopyFailed "the GPU machine is not reachable"
    if [ -n "$G_STILL" ]; then G_STILL=$(gpu_abs "$G_STILL"); else G_STILL=$(gpu_path "$STILL" rec) || fail CopyFailed "copying the still failed"; fi
    [ -n "$G_CAL" ] || fail CopyFailed "the calibration did not reach the GPU machine"
    case "$PASS" in unreadable|"") fail CopyFailed "the calibration is not readable" ;; esac
    BX=()
    if [ "$PASS" != True ]; then WARN=1; BX=(--allow-failed-calib --calib-note "the session calibration did not pass its checks"); echo "  the session calibration did not pass: built with --allow-failed-calib (Warning)"; fi
    stage build
    st building None "building the scan" 40
    [ "$KEEP_STATE" = false ] || BX+=(--keep-state "$RUN/out/scan.state")
    WARMUP_ARGS=$(printf '%s\n' --recording "$G_STILL" --calib "$G_CAL" --environment "$ENVIRONMENT")
    gpu_build --recording "$G_STILL" --calib "$G_CAL" --environment "$ENVIRONMENT" --out "$RUN/out/scan.tscan" \
        --pair-dir "$(gpu_abs "$GPU_RUNS/pairs")" "${BX[@]}" \
        || build_failed $?
    echo "  scan: $LRUN/scan.tscan ($(stat -c %s "$LRUN/scan.tscan") bytes)"
    if [ "$DELIVER" = true ]; then
        stage deliver
        st delivering None "sending the scan to the robot" 3
        deliver_scan "$LRUN/scan.tscan" || fail DeliverFailed "delivery to the robot failed"
        now_cs; st delivered None "re-scan ready ($(( (NOW - T0C) / 100 )) s)" 0
    fi
    report; exit 0
fi

# ======================================================================== scan
CAL_LAST=""
IFS=, read -r F_STILL F_SWEEP F_TAKE _ <<< "$FROM"
start_over() { # a full scan starts over: the old session calibration no longer stands (D5); it warm-starts calibrate
    [ -f "$SESSION/calib.json" ] && mv -f "$SESSION/calib.json" "$SESSION/calib.prev.json"
    [ -f "$SESSION/calib.prev.json" ] && CAL_LAST=$SESSION/calib.prev.json
    if [ -n "$CAL_LAST" ]; then mkdir -p "$LRUN/gpu-stage/out"; cp "$CAL_LAST" "$LRUN/gpu-stage/out/calib-last.json"; fi
    return 0
}
G_STILL=""; G_SWEEP=""
if [ -n "$FROM" ]; then
    [ -n "$F_STILL" ] && [ -n "$F_SWEEP" ] || { echo "error: from= is <still>,<sweep>[,<take>]" >&2; exit 2; }
    STILL=$F_STILL; SWEEP=$F_SWEEP; TAKE=$F_TAKE
    start_over; NOCAL=(--no-calibration-ready)
    gpu_prep_bg ""
    warm_start
else
    # 1. The plan, for approval: nothing moves before the user says yes.
    stage preview
    just scan-preview scan "$SPEED" "$SECONDS_" "$OBJ_CM" 0.36,0 "$MOUNT" recordings/scan/preview.svg || fail Other "the scan plan failed (see the run log)"
    cp recordings/scan/preview.svg "$LRUN/preview.svg"
    # The build needs its environment on the GPU machine: asked before the arm moves (stdin is the answer's, not ssh's).
    gpu "bash -c $(q "$CARD_SH"'card_env || exit 9')" < /dev/null; rc=$?
    case $rc in 0) ;;
        9) echo "error: no build environment on the GPU machine: just recon-setup gpu (or RECON_GPU_ENV=<file to source>)" >&2
           fail BuildFailed "no build environment on the GPU machine" ;;
        *) fail Other "the GPU machine is not reachable" ;; esac
    echo "The plan is drawn in $LRUN/preview.svg. THE ARM WILL MOVE: someone watching, the space around it clear, the DaBai's cable slack."
    [ "$PARK" = true ] && echo "First it parks at its rest pose (ROBOT OFF) for the Femto still, out of their view; then it sweeps the plan."
    echo "To stop the sweep: press Enter in this terminal; the arm then holds where it is. No check knows the building column on the arm's right or the left Femto's tripod: look at both."
    printf 'Approve this plan and start the scan? Type yes: '; read -r ok
    [ "$ok" = yes ] || { echo "not approved: nothing moved"; report; exit 1; }
    # 2. D1: the headset app must be closed while the arm sweeps.
    stage d1-wait
    sub=$(rl robothost --get subscribed); rc=$?
    [ $rc = 3 ] && fail CaptureFailed "RobotHost is not running"
    if [ "$sub" = true ]; then
        echo "  a headset holds the joint port ($(rl robothost --get subscriber)): waiting up to ${RECON_D1_WAIT_S:-180} s for its app to close"
        st scan_needed CloseHeadsetApp "close the headset app: the arm sweeps" "${RECON_D1_WAIT_S:-180}"
        w=0
        while [ "$(rl robothost --get subscribed 2>/dev/null)" = true ]; do
            [ $w -ge "${RECON_D1_WAIT_S:-180}" ] && fail Cancelled "headset app still open: scan cancelled"
            sleep 1; w=$(( w + 1 ))
        done
        echo "  the headset let go after $w s"
    fi
    # 3. Capture (the GPU machine is prepared meanwhile).
    start_over; NOCAL=()
    gpu_prep_bg ""
    warm_start
    if [ "$PARK" = true ]; then
        # The arm out of the Femtos' view for the still. Drawn into both Femtos' views from the URDF on 2026-12-20, the
        # arm at home hid 15 % of the table around it (heights 0-15 cm) that a Femto saw without it, parked at the rest
        # pose 6 %, and no pose tried did better than 5 % (the shoulder's base in front of the left Femto). ROBOT ON
        # first: a relax request from a relaxed arm changes nothing, and someone may have moved it by hand. RobotHost
        # parks along its own strictly checked path and switches torque off, so the arm cannot creep during the still;
        # the sweep's joint-drive switches it on again and frees the arm from there.
        stage park
        st scanning None "parking the arm out of the cameras' view" 40 --arm-moves --no-calibration-ready
        { just robot-on && just robot-off; } < /dev/null || fail CaptureFailed "the arm could not park at its rest pose (see the run log)"
    fi
    USE_FEMTOD=0; VI=(--video-interrupted)
    if femtod_up; then USE_FEMTOD=1; VI=(); echo "  femtod answers: the still and the sweep record through it (the camera senders keep streaming)"
    else echo "  femtod does not answer: femto-record (the camera senders stop meanwhile)"; fi
    stage capture-still
    st scanning None "recording the scene (Femtos): keep it still" $(( ${STILL_S%.*} + ${SWEEP_S%.*} + 400 )) "${VI[@]}" --no-calibration-ready
    if [ $USE_FEMTOD = 1 ]; then
        observe_start "$(( ${STILL_S%.*} + OBS_MARGIN_S ))"
        femtod_record_bg scan-still "$STILL_S" "$LRUN/femtod-still.json" || { observe_stop; fail CaptureFailed "the Femto still did not start (femtod)"; }
        femtod_record_wait || { observe_stop; fail CaptureFailed "the Femto still failed (femtod: $(tail -c 300 "$LRUN/femtod-still.json"))"; }
        now_cs; T_STILL_END=$NOW
        wait_prep || fail CopyFailed "the GPU machine is not reachable"
        STILL=$(femtod_pull "$LRUN/femtod-still.json") || fail CaptureFailed "fetching the still failed"
        REC_LABEL=""
        G_STILL=$RUN/rec/$(basename "$STILL")
        observe_finish "$STILL" "$T_STILL_END"; rc=$?
        still_has_depth "$STILL" || rc=6
        if [ $rc = 0 ]; then gpu "cat > $(q "$G_STILL/joints.txt")" < "$STILL/joints.txt" || fail CopyFailed "copying the joints failed"; fi
    else
        femto_still scan-still; rc=$?
    fi
    case $rc in 0) ;; 3) fail CaptureFailed "the arm moved during the still: keep it still" ;;
        4) fail CaptureFailed "the joint observer ended before the still did: the arm is unchecked" ;;
        6) fail CaptureFailed "the Femtos recorded no depth: check their 12 V power, then replug them" ;; *) fail CaptureFailed "the Femto still failed" ;; esac
    if [ "$ARM_DEPTH" = true ]; then
        USE_FEMTOD=0; VI=(--video-interrupted)
        echo "  arm_depth=true: the sweep records through femto-record, with the arm camera's depth (the Femtos' senders stop meanwhile)"
    fi
    stage capture-sweep
    st scanning None "the arm sweeps the wrist camera: keep clear" $(( ${SWEEP_S%.*} + 400 )) "${VI[@]}" --arm-moves
    takes_before=$(robot_ssh "ls -d $(q "$ROBOT_SCENARIOS/$SCENARIO")/*-take* 2>/dev/null" | sort)
    before=$(newest "recordings/depth/*-scan-sweep")
    if [ $USE_FEMTOD = 1 ]; then
        femtod_record_bg scan-sweep "$SWEEP_S" "$LRUN/femtod-sweep.json" || fail CaptureFailed "the Femto sweep did not start (femtod)"
    elif [ "$ARM_DEPTH" = true ]; then
        # At the Jetson's 16 MB of USB memory the DaBai's depth fails beside both Femtos (2026-12-02): raised for this recording.
        FEMTO_USBFS_MB=${FEMTO_USBFS_MB:-128} femto_record_bg scan-sweep "$SWEEP_S" depth; rc=$?
        if [ $rc = 1 ]; then
            # One camera that cannot start ends the recorder for all three; the arm has not moved yet: again without it.
            # Not after a hang (2): the recorder on the robot may still hold the cameras.
            NOTES+=("the arm camera's depth did not start (see $LRUN/femto-scan-sweep-depth.log): the sweep was recorded without it")
            ARM_DEPTH=false
            mv -f "$FLOG" "$LRUN/femto-scan-sweep-depth.log"
            before=$(newest "recordings/depth/*-scan-sweep")
            femto_record_bg scan-sweep "$SWEEP_S"; rc=$?
        fi
        [ $rc = 0 ] || fail CaptureFailed "the Femtos did not start"
        fpid=$FPID
    else
        femto_record_bg scan-sweep "$SWEEP_S" || fail CaptureFailed "the Femtos did not start"
        fpid=$FPID
    fi
    if ! just scan-take "$SCENARIO" scan "$SPEED" "$SECONDS_" "$OBJ_CM" 0.36,0 "$MOUNT"; then
        # The femtod record is stopped and deleted at exit (femtod_cleanup); femto-record's is ended here.
        if [ $USE_FEMTOD = 0 ]; then kill_tree $fpid; wait $fpid 2>/dev/null; fi
        [ "$(rl robothost --get subscribed 2>/dev/null)" = true ] && [ "$(rl robothost --get subscriber_kind 2>/dev/null)" = headset ] \
            && fail HeadsetConnected "a headset took the joint port: scan stopped"
        fail CaptureFailed "the arm's sweep failed (see the run log)"
    fi
    st scanning None "saving the recordings" 400 "${VI[@]}"
    if [ $USE_FEMTOD = 1 ]; then
        femtod_record_wait || fail CaptureFailed "the Femto sweep recording failed (femtod: $(tail -c 300 "$LRUN/femtod-sweep.json"))"
        SWEEP=$(femtod_pull "$LRUN/femtod-sweep.json") || fail CaptureFailed "fetching the sweep failed"
        REC_LABEL=""
        G_SWEEP=$RUN/rec/$(basename "$SWEEP")
    else
        wait $fpid || fail CaptureFailed "the Femto sweep recording failed (see $FLOG)"
        SWEEP=$(newest "recordings/depth/*-scan-sweep")
        [ -n "$SWEEP" ] && [ "$SWEEP" != "$before" ] || fail CaptureFailed "femto-record left no new sweep recording"
        if [ "$ARM_DEPTH" = true ]; then note=$(arm_depth_note "$SWEEP"); [ -z "$note" ] || NOTES+=("$note"); fi
    fi
    sleep 3 # RobotHost closes the take once joint-drive has gone
    take=$(comm -13 <(echo "$takes_before") <(robot_ssh "ls -d $(q "$ROBOT_SCENARIOS/$SCENARIO")/*-take* 2>/dev/null" | sort) | tail -1)
    [ -n "$take" ] || fail CaptureFailed "no new take of $SCENARIO on the robot"
    mkdir -p "$LRUN/takes"
    robot_ssh "tar -C $(q "$(dirname "$take")") -cf - $(q "$(basename "$take")")" | tar -C "$LRUN/takes" -xf - \
        || fail CaptureFailed "fetching the take failed"
    TAKE=$LRUN/takes/$(basename "$take")
    echo "  still $STILL, sweep $SWEEP, take $TAKE"
fi

# 4. Copy to the GPU machine (what the capture has not streamed there already).
stage copy
st copying None "copying the recordings to the GPU machine" 360 "${NOCAL[@]}"
wait_prep || fail CopyFailed "the GPU machine is not reachable"
[ -n "$G_STILL" ] || G_STILL=$(gpu_path "$STILL" rec) || fail CopyFailed "copying the still failed"
[ -n "$G_SWEEP" ] || G_SWEEP=$(gpu_path "$SWEEP" rec) || fail CopyFailed "copying the sweep failed"
TAKEARGS=()
if [ -n "$TAKE" ]; then
    G_TAKE=$(gpu_path "$TAKE" takes) || fail CopyFailed "copying the take failed"
    case "$G_TAKE" in "$RUN/takes/"*) ;;
        *) gpu "ln -sfn $(q "$G_TAKE") $(q "$RUN/takes/$(basename "$G_TAKE")")" || fail CopyFailed "linking the take failed"
           G_TAKE=$RUN/takes/$(basename "$G_TAKE") ;;
    esac
    TAKEARGS=(--take "$G_TAKE")
fi
LASTARGS=()
[ -n "$CAL_LAST" ] && LASTARGS=(--last "$RUN/out/calib-last.json")

# 5. Calibrate: 0 pass, 2 a Femto failed or the two are apart (build anyway, Warning), 3 the wrist failed (stop), 4 wrist inconclusive.
stage calibrate
st calibrating None "checking the calibration" 300
gpu_wait_memory; rc=$?
case $rc in 0) ;; 7) fail Other "$CARD_MUTE" ;; 8) fail WristCalibFailed "the GPU machine is busy (no free memory)" ;;
    9) fail BuildFailed "no build environment on the GPU machine" ;; *) fail Other "the GPU machine is not reachable" ;; esac
gpu_py calibrate --recording "$G_SWEEP" "${TAKEARGS[@]}" "${LASTARGS[@]}" --out "$RUN/out/calib.json"; crc=$?
BX=()
case $crc in
    0) echo "  calibration passed" ;;
    2) WARN=1; BX=(--allow-failed-calib --calib-note "calibrate exit 2: a Femto failed its check, or the two are apart"); NOTES+=("Femto calibration failed: built anyway (Warning)") ;;
    3) fail WristCalibFailed "the wrist calibration failed: check the mount" ;;
    4) BX=(--allow-failed-calib --calib-note "calibrate exit 4: the wrist check was inconclusive"); NOTES+=("wrist check inconclusive") ;;  # the file's pass is false then too
    9) fail BuildFailed "no build environment on the GPU machine" ;;
    *) fail Other "the calibration did not run (exit $crc): see the run log" ;;
esac
gpu "cat $(q "$RUN")/out/calib.json" > "$LRUN/calib.json" || fail Other "fetching the calibration failed"
cp "$LRUN/calib.json" "$SESSION/.calib.json.tmp" && mv -f "$SESSION/.calib.json.tmp" "$SESSION/calib.json"
echo "  session calibration: $SESSION/calib.json"
# The two Femtos against each other (calibrate's femto_pair): "apart" came with exit 2; "not shown" is a note only.
PAIR=$(python3 -c 'import json, sys
p = json.load(open(sys.argv[1])).get("femto_pair")
print("%s|%s" % (p["result"], p["why"]) if p else "")' "$LRUN/calib.json") || fail Other "the calibration is not readable"
case $PAIR in
    apart\|*) BX=(--allow-failed-calib --calib-note "calibrate exit 2: the two Femtos are apart: ${PAIR#*|}")
              NOTES+=("the two Femtos are apart, ${PAIR#*|}: check with just femto-board-check") ;;
    "not shown|"*) BX+=(--calib-note "the Femtos' agreement was not shown: ${PAIR#*|}")
              NOTES+=("the Femtos' agreement was not shown (${PAIR#*|}): check with just femto-board-check") ;;
esac

# 6. Build.
stage build
st building None "building the scan" 120 --calibration-ready
[ "$KEEP_STATE" = false ] || BX+=(--keep-state "$RUN/out/scan.state")
WARMUP_ARGS=$(printf '%s\n' --recording "$G_STILL" --calib "$RUN/out/calib.json" --environment "$ENVIRONMENT")
gpu_build --recording "$G_STILL" --recording "$G_SWEEP" --calib "$RUN/out/calib.json" --takes-root "$RUN/takes" \
    --environment "$ENVIRONMENT" --out "$RUN/out/scan.tscan" --pair-dir "$(gpu_abs "$GPU_RUNS/pairs")" "${BX[@]}" \
    || build_failed $?
echo "  scan: $LRUN/scan.tscan ($(stat -c %s "$LRUN/scan.tscan") bytes)"

# 7. Deliver.
if [ "$DELIVER" = true ]; then
    stage deliver
    st delivering None "sending the scan to the robot" 10
    deliver_scan "$LRUN/scan.tscan" || fail DeliverFailed "delivery to the robot failed"
    now_cs; st delivered None "scan ready ($(( (NOW - T0C) / 100 )) s)" 0
fi
report; exit 0
