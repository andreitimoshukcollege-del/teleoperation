#!/usr/bin/env bash
# The scene scan's pipeline on the PC (docs/recon-scan-delivery.md section 8), run by the recon-* recipes:
#
#   recon-run.sh scan    [key=value ...]   just recon-scan: plan approval, D1 wait, Femto still + wrist sweep, copy to
#                                          the GPU machine, calibrate, build, deliver
#   recon-run.sh rescan  [key=value ...]   just recon-rescan: a Femto still only (no arm motion), built with the
#                                          session's calibration, delivered
#   recon-run.sh deliver FILE              just recon-deliver: to the robot's ~/recon/ (and the Galaxy XR on USB)
#
# Every stage writes the robot's pipeline.json first (python -m teleop_recon robot-link status), so the headset shows
# it. One run at a time: flock on $RECON_SESSION_DIR/.run.lock; a second run exits 75 and writes nothing.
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
#   still_s= sweep_s=110 depth_mode=nfov_unbinned     femto-record's; still_s defaults to 20 (scan) or 14 (rescan):
#                                    70 frames at 5 fps, the fewest that keep the build's held-out depth check (it takes
#                                    60 for the median and holds out the rest) and its shape choices; colour settles
#                                    about 5.5 s after the start (2026-12-17 test, look/still-length)
#   environment=<name>               the place, shown on the headset (default $RECON_ENVIRONMENT, else "lab")
#   deliver=true|false               false: build only, keep the scan in the run folder
#   park=true|false                  scan: true (default) parks the arm at its rest pose before the still (ROBOT ON,
#                                    then ROBOT OFF: out of the Femtos' view, torque off); false leaves it where it is.
#                                    recon-rescan never moves the arm
#
# Environment: RECON_ROBOT_HOST (user@host or local:DIR; default jetson@ the robot, looked up), RECON_ROBOT_DIR
# (~/recon), RECON_SESSION_DIR (~/recon-session), GPU_HOST, RECON_GPU_ENV (a file to source on the GPU machine for the
# build's Python; default ~/envs/teleop-recon/bin/activate), RECON_GPU_RUNS (analysis/recon-runs, under the GPU account's
# home), RECON_GPU_KEEP (6 runs kept there), RECON_GPU_MIN_FREE_MIB (10000), RECON_GPU_WAIT_S (300),
# RECON_COPY_MAX_GB (4), RECON_D1_WAIT_S (180), RECON_SCENARIO (recon-scan), RECON_PUSH_USB (true),
# RECON_CALIB_MAX_AGE_H (12), RECON_STILL_MOVE_DEG (1: how far a joint may read during a still), SCAN_YAW_MIN (passed
# to the plan).
#
# Exit: 0 delivered (or built, deliver=false), 1 failed (pipeline.json says why), 2 usage, 75 another run holds the lock.
set -uo pipefail

kind=${1:-}; shift || true
case "$kind" in scan|rescan|deliver) ;; *) sed -n '2,12p' "$0" >&2; exit 2 ;; esac

REPO=$(cd "$(dirname "$0")/../.." && pwd)
cd "$REPO"
SESSION=${RECON_SESSION_DIR:-$HOME/recon-session}; SESSION=${SESSION/#\~/$HOME}
export RECON_SESSION_DIR=$SESSION
GPU=${GPU_HOST:-andrei@10.188.58.168}
GPU_RUNS=${RECON_GPU_RUNS:-analysis/recon-runs}
SCENARIO=${RECON_SCENARIO:-recon-scan}

# ---- arguments ----
FROM="" AUTO="" WHY="" CALIB_ARG="" SPEED=0.4 SECONDS_=300 OBJ_CM=15 MOUNT="" STILL_S="" SWEEP_S=110
DEPTH_MODE=nfov_unbinned ENVIRONMENT=${RECON_ENVIRONMENT:-lab} DELIVER=true FILE="" PARK=true
for a in "$@"; do
    case "$a" in
        from=*) FROM=${a#from=} ;; auto=*) AUTO=${a#auto=} ;; why=*) WHY=${a#why=} ;; calib=*) CALIB_ARG=${a#calib=} ;;
        speed=*) SPEED=${a#speed=} ;; seconds=*) SECONDS_=${a#seconds=} ;; object_height_cm=*) OBJ_CM=${a#object_height_cm=} ;;
        camera_mount=*) MOUNT=${a#camera_mount=} ;; still_s=*) STILL_S=${a#still_s=} ;; sweep_s=*) SWEEP_S=${a#sweep_s=} ;;
        depth_mode=*) DEPTH_MODE=${a#depth_mode=} ;; environment=*) ENVIRONMENT=${a#environment=} ;;
        deliver=*) DELIVER=${a#deliver=} ;; file=*) FILE=${a#file=} ;; park=*) PARK=${a#park=} ;;
        *=*) echo "error: unknown argument '$a'" >&2; exit 2 ;;
        *) if [ "$kind" = deliver ] && [ -z "$FILE" ]; then FILE=$a; else echo "error: arguments are key=value, got '$a'" >&2; exit 2; fi ;;
    esac
done
case "$AUTO" in ""|watch) ;; *) echo "error: auto is watch (or absent), got '$AUTO'" >&2; exit 2 ;; esac
[ -n "$STILL_S" ] || { [ "$kind" = rescan ] && STILL_S=14 || STILL_S=20; }
# The Femto Bolts take about 5.2 s from femto-record's start to both streaming (2026-12-17); the camera senders are
# stopped meanwhile, so the capture's ETA (the headset's "back in") counts it.
FEMTO_START_S=${RECON_FEMTO_START_S:-6}
case "$FEMTO_START_S" in ""|*[!0-9]*) echo "error: RECON_FEMTO_START_S is whole seconds" >&2; exit 2 ;; esac
case "$DELIVER" in true|false) ;; *) echo "error: deliver is true or false" >&2; exit 2 ;; esac
case "$PARK" in true|false) ;; *) echo "error: park is true or false" >&2; exit 2 ;; esac
for v in "$SPEED" "$SECONDS_" "$OBJ_CM" "$STILL_S" "$SWEEP_S"; do case "$v" in ""|*[!0-9.]*) echo "error: speed, seconds, object_height_cm, still_s and sweep_s are numbers" >&2; exit 2 ;; esac; done
case "$ENVIRONMENT" in *[!A-Za-z0-9._-]*|"") echo "error: environment is letters, digits, . _ -" >&2; exit 2 ;; esac
[ "$kind" = deliver ] && [ -z "$FILE" ] && { echo "error: recon-deliver takes a scan file" >&2; exit 2; }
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

T0=$(date +%s); STAMP=$(date -u +%Y%m%dT%H%M%SZ)
LRUN=$SESSION/runs/$STAMP-$kind
mkdir -p "$LRUN"
exec > >(tee -a "$LRUN/run.log") 2>&1
TEE_PID=$!
trap 'exec 1>&- 2>&-; wait $TEE_PID 2>/dev/null' EXIT
ls -dt "$SESSION"/runs/*/ 2>/dev/null | tail -n +"$(( ${RECON_KEEP_RUNS:-20} + 1 ))" | xargs -r rm -rf --
echo "recon $kind $STAMP: run folder $LRUN"

# ---- the robot ----
if [ -z "${RECON_ROBOT_HOST:-}" ]; then
    if ip=$(just _robot-host "${JETROVER_HOST:-auto}"); then
        export RECON_ROBOT_HOST="jetson@$ip" JETROVER_HOST="$ip"
    else
        echo "warning: the robot was not found: no status reaches the headset and nothing can be delivered" >&2
        export RECON_ROBOT_HOST=""
    fi
fi
case "$RECON_ROBOT_HOST" in local:*) ;; *@*) export JETROVER_HOST=${JETROVER_HOST:-${RECON_ROBOT_HOST#*@}} ;; esac
echo "robot: ${RECON_ROBOT_HOST:-none}  GPU machine: $GPU  session: $SESSION"
rl() { ( cd "$REPO/robot/recon" && PYTHONPATH="$PWD" python3 -m teleop_recon robot-link "$@" ); }

# ---- status, timings, failure ----
NOCAL=(); WARN=0; STAGE=""; STAGE_T=$T0; TIMINGS=(); FIRST_TEXT=$WHY; NOTES=()
[ "$AUTO" = watch ] && AUTOF=(--auto) || AUTOF=(--no-auto)
st() { # state reason text eta [flags...]
    local state=$1 reason=$2 text=$3 eta=$4; shift 4
    if [ -n "$FIRST_TEXT" ]; then text=$FIRST_TEXT; FIRST_TEXT=""; fi
    local w=(--no-warning); [ "$WARN" = 1 ] && w=(--warning)
    [ -n "$RECON_ROBOT_HOST" ] || return 0
    rl status --state "$state" --reason "$reason" --text "$text" --elapsed "$(( $(date +%s) - T0 ))" --eta "$eta" \
        "${AUTOF[@]}" "${w[@]}" "$@" >/dev/null || echo "warning: pipeline.json not written ($state)" >&2
}
stage() { # name: closes the previous stage's timing
    local now; now=$(date +%s)
    [ -n "$STAGE" ] && TIMINGS+=("$STAGE $(( now - STAGE_T ))")
    STAGE=$1; STAGE_T=$now
    [ -n "$STAGE" ] && echo "--- [$(( now - T0 )) s] $STAGE"
}
report() {
    stage ""
    for n in "${NOTES[@]}"; do echo "note: $n"; done
    { echo "recon $kind $STAMP: timings (s)"; for t in "${TIMINGS[@]}"; do printf '  %-22s %5s\n' ${t% *} ${t##* }; done
      printf '  %-22s %5s\n' total $(( $(date +%s) - T0 )); } | tee "$LRUN/timings.txt"
}
fail() { # reason text
    echo "recon $kind FAILED: $1: $2" >&2
    st failed "$1" "$2" 0
    report; exit 1
}
trap 'fail Cancelled "cancelled at the PC"' INT TERM

# ---- the GPU machine ----
gpu() { ssh -o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=30 "$GPU" "$@"; }
q() { printf '%q' "$1"; }
RUN=""
GHOME=""
gpu_abs() { case "$1" in /*) echo "$1" ;; *) echo "$GHOME/${1#\~/}" ;; esac; } # the build cds into its code: paths are absolute
gpu_run_dir() {
    GHOME=$(gpu 'echo $HOME') && [ -n "$GHOME" ] || return 1
    GPU_RUNS=$(gpu_abs "$GPU_RUNS")
    RUN=$GPU_RUNS/$STAMP-$kind
    gpu "mkdir -p $(q "$RUN")/rec $(q "$RUN")/takes $(q "$RUN")/out && cd $(q "$GPU_RUNS") && \
         ls -dt 20*Z-scan/ 20*Z-rescan/ 2>/dev/null | tail -n +$(( ${RECON_GPU_KEEP:-6} + 1 )) | xargs -r rm -rf -- && \
         echo free \$(df -BG --output=avail . | tail -1 | tr -dc 0-9) GB" || return 1
}
send_code() { # the build's code, as on disk here (robot/recon, the URDF, the profile it masks the arm with)
    tar -C "$REPO" --exclude=__pycache__ --exclude=.venv --exclude=.pytest_cache -czf - robot/recon/teleop_recon \
        robot/jetrover/urdf core/RobotProfiles/jetrover.json | gpu "mkdir -p $(q "$RUN")/code && tar -C $(q "$RUN")/code -xzf -"
}
# A recording for the GPU machine: gpu:<path> as is; a local folder copied (tar over ssh: scp is refused there).
gpu_path() { # src subdir -> prints the GPU path (relative to home, or absolute)
    local src=$1 sub=$2
    case "$src" in
        gpu:*) src=$(gpu_abs "${src#gpu:}"); gpu "test -d $(q "$src")" || { echo "error: no folder $src on the GPU machine" >&2; return 1; }; echo "$src" ;;
        *) src=${src/#\~/$HOME}; [ -d "$src" ] || { echo "error: no folder $src" >&2; return 1; }
           local mb; mb=$(du -sm "$src" | cut -f1)
           [ "$mb" -le $(( ${RECON_COPY_MAX_GB:-4} * 1024 )) ] || { echo "error: $src is $mb MB, over RECON_COPY_MAX_GB" >&2; return 1; }
           local t=$SECONDS
           tar -C "$(dirname "$src")" -cf - "$(basename "$src")" | gpu "tar -C $(q "$RUN/$sub") -xf -" || return 1
           echo "  copied $(basename "$src") ($mb MB) in $(( SECONDS - t )) s" >&2
           echo "$RUN/$sub/$(basename "$src")" ;;
    esac
}
gpu_py() { # python -m teleop_recon <args...> in the run's code, under the build's environment; output streamed
    local args="" a genv=${RECON_GPU_ENV:-}
    genv=${genv#\~/}
    for a in "$@"; do args+=" $(q "$a")"; done
    gpu "set -o pipefail
        if [ -n $(q "$genv") ]; then source $(q "$genv"); elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate;
        else echo 'error: no build environment on the GPU machine: just recon-setup gpu (or RECON_GPU_ENV=<file to source>)' >&2; exit 9; fi
        cd $(q "$RUN")/code/robot/recon && PYTHONUNBUFFERED=1 PYTHONPATH=\$PWD python -m teleop_recon$args"
}
gpu_wait_memory() { # the GPU is shared: wait until it has room
    local need=${RECON_GPU_MIN_FREE_MIB:-10000} waited=0 free
    while :; do
        free=$(gpu "nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1" | tr -dc 0-9)
        [ -n "$free" ] && [ "$free" -ge "$need" ] && { echo "  GPU: $free MiB free"; return 0; }
        [ "$waited" -ge "${RECON_GPU_WAIT_S:-300}" ] && return 1
        [ "$waited" = 0 ] && echo "  GPU: ${free:-?} MiB free, waiting for $need (shared machine)"
        sleep 10; waited=$(( waited + 10 ))
    done
}

# ---- capture helpers ----
newest() { ls -dt $1 2>/dev/null | head -1; }
# The arm's joints for a still: the observer port while the Femtos record (never displaces the headset), checked for
# motion; joint-probe only when no headset holds the joint port (it would take it over).
OBS_PID=""
observe_start() { rl observe --seconds "$1" --out "$LRUN/joints-observed.txt" > "$LRUN/observe.log" 2>&1 & OBS_PID=$!; }
observe_finish() { # still_dir
    local still=$1 rc=0
    [ -n "$OBS_PID" ] && { wait "$OBS_PID"; rc=$?; }
    if [ "$rc" = 0 ] && [ -f "$LRUN/joints-observed.txt" ]; then
        # RECON_STILL_MOVE_DEG: how far (max - min) a joint may read during the still (default 1 deg). A held arm's servos
        # hunt a few counts of 0.24 deg (the elbow 1.7 deg over 8 s, 2026-12-18), so a held still needs about 3.
        local moved lim=${RECON_STILL_MOVE_DEG:-1.0027}
        case "$lim" in ""|*[!0-9.]*) echo "error: RECON_STILL_MOVE_DEG is degrees, got '$lim'" >&2; return 1 ;; esac
        moved=$(awk -v lim="$lim" '$1 ~ /^[1-4]$/ && ($5 - $4) * 57.2958 > lim { printf "motor %s moved %.1f deg; ", $1, ($5 - $4) * 57.2958 }' "$LRUN/joints-observed.txt")
        [ -n "$moved" ] && { echo "  $moved" >&2; return 3; }
        cp "$LRUN/joints-observed.txt" "$still/joints.txt"; echo "  joints: observer ($(head -1 "$still/joints.txt"))"; return 0
    fi
    echo "  joint observer: $(tail -1 "$LRUN/observe.log")" >&2
    if [ "$(rl robothost --get subscribed 2>/dev/null)" = true ]; then return 2; fi
    just joint-probe 3 > "$still/joints.txt" || return 1
    echo "  joints: joint-probe (no observer)"
}
femto_record_bg() { # label seconds -> FPID, FLOG: femto-record in the background, its output shown; waits until both
    # Femto Bolts stream (or fails)
    local label=$1 secs=$2 w=0
    FLOG=$LRUN/femto-$label.log
    FEMTO_CLUSTER=false just femto-record "$label" "$secs" 5 5 false "$DEPTH_MODE" false < /dev/null > "$FLOG" 2>&1 &
    FPID=$!
    tail -n +1 -f --pid=$FPID "$FLOG" &
    until [ "$(grep -c '] started' "$FLOG")" -ge 2 ]; do
        kill -0 $FPID 2>/dev/null || { echo "error: the Femtos did not start (see $FLOG)" >&2; return 1; }
        [ $w -ge 120 ] && { kill $FPID; echo "error: the Femtos did not start within 120 s" >&2; return 1; }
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
femto_still() { # label -> sets STILL (local folder); returns 4 when a Femto Bolt recorded no depth
    local label=$1 before rc; before=$(newest "recordings/depth/*-$label")
    femto_record_bg "$label" "$STILL_S" || return 1
    observe_start "$STILL_S"
    wait $FPID || { echo "error: femto-record failed (see $FLOG)" >&2; return 1; }
    STILL=$(newest "recordings/depth/*-$label")
    [ -n "$STILL" ] && [ "$STILL" != "$before" ] || { echo "error: femto-record left no new recordings/depth/*-$label" >&2; return 1; }
    observe_finish "$STILL"; rc=$?
    still_has_depth "$STILL" || return 4
    return $rc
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

# ======================================================================== rescan
if [ "$kind" = rescan ]; then
    CAL=${CALIB_ARG:-$SESSION/calib.json}
    if [ -z "$CALIB_ARG" ] && ! ( cd robot/recon && PYTHONPATH=$PWD python3 -c 'import sys; from teleop_recon.robot_link import calib_ready; sys.exit(0 if calib_ready() else 1)' ); then
        echo "recon rescan: no session calibration younger than ${RECON_CALIB_MAX_AGE_H:-12} h in $SESSION (D5): run just recon-scan" >&2
        FIRST_TEXT=""; st scan_needed NoSessionCalibration "no session calibration: run a full scan" 0 --no-calibration-ready
        report; exit 1
    fi
    case "$CAL" in gpu:*) ;; *) [ -f "$CAL" ] || fail Other "no calibration file $CAL" ;; esac
    if [ -n "$FROM" ]; then
        STILL=$FROM
    else
        stage capture-still
        st scanning None "recording the scene (Femtos): keep it still" $(( ${STILL_S%.*} + FEMTO_START_S + 2 )) --video-interrupted
        femto_still rescan-still; rc=$?
        case $rc in 0) ;; 3) fail CaptureFailed "the arm moved during the re-scan: keep it still" ;;
            2) fail CaptureFailed "no joint observer on RobotHost (redeploy it)" ;;
            4) fail CaptureFailed "the Femtos recorded no depth: check their 12 V power, then replug them" ;; *) fail CaptureFailed "the Femto still failed" ;; esac
    fi
    stage copy
    st copying None "copying the still to the GPU machine" 100
    gpu_run_dir || fail CopyFailed "the GPU machine is not reachable"
    send_code || fail CopyFailed "copying the build's code failed"
    G_STILL=$(gpu_path "$STILL" rec) || fail CopyFailed "copying the still failed"
    case "$CAL" in gpu:*) G_CAL=$(gpu_abs "${CAL#gpu:}") ;; *) gpu "cat > $(q "$RUN")/out/calib.json" < "$CAL" || fail CopyFailed "copying the calibration failed"; G_CAL=$RUN/out/calib.json ;; esac
    PASS=$(gpu "python3 -c 'import json,sys; print(json.load(open(sys.argv[1])).get(\"pass\"))' $(q "$G_CAL")") || fail CopyFailed "the calibration is not readable"
    BX=()
    if [ "$PASS" != True ]; then WARN=1; BX=(--allow-failed-calib --calib-note "the session calibration did not pass its checks"); echo "  the session calibration did not pass: built with --allow-failed-calib (Warning)"; fi
    stage build
    st building None "building the scan" 40
    gpu_wait_memory || fail BuildFailed "the GPU machine is busy (no free memory)"
    gpu_py build --recording "$G_STILL" --calib "$G_CAL" --environment "$ENVIRONMENT" --out "$RUN/out/scan.tscan" "${BX[@]}" \
        || fail BuildFailed "the scan build failed (see the run log)"
    gpu "cat $(q "$RUN")/out/scan.tscan" > "$LRUN/scan.tscan" && [ "$(head -c 4 "$LRUN/scan.tscan")" = TSCN ] || fail BuildFailed "fetching the scan failed"
    echo "  scan: $LRUN/scan.tscan ($(stat -c %s "$LRUN/scan.tscan") bytes)"
    if [ "$DELIVER" = true ]; then
        stage deliver
        st delivering None "sending the scan to the robot" 10
        deliver_scan "$LRUN/scan.tscan" || fail DeliverFailed "delivery to the robot failed"
        st delivered None "re-scan ready ($(( $(date +%s) - T0 )) s)" 0
    fi
    report; exit 0
fi

# ======================================================================== scan
CAL_LAST=""
IFS=, read -r F_STILL F_SWEEP F_TAKE _ <<< "$FROM"
start_over() { # a full scan starts over: the old session calibration no longer stands (D5); it warm-starts calibrate
    [ -f "$SESSION/calib.json" ] && mv -f "$SESSION/calib.json" "$SESSION/calib.prev.json"
    [ -f "$SESSION/calib.prev.json" ] && CAL_LAST=$SESSION/calib.prev.json
    return 0
}
if [ -n "$FROM" ]; then
    [ -n "$F_STILL" ] && [ -n "$F_SWEEP" ] || { echo "error: from= is <still>,<sweep>[,<take>]" >&2; exit 2; }
    STILL=$F_STILL; SWEEP=$F_SWEEP; TAKE=$F_TAKE
    start_over; NOCAL=(--no-calibration-ready)
else
    # 1. The plan, for approval: nothing moves before the user says yes.
    stage preview
    just scan-preview scan "$SPEED" "$SECONDS_" "$OBJ_CM" 0.36,0 "$MOUNT" recordings/scan/preview.svg || fail Other "the scan plan failed (see the run log)"
    cp recordings/scan/preview.svg "$LRUN/preview.svg"
    echo "The plan is drawn in $LRUN/preview.svg. THE ARM WILL MOVE: someone watching, the space around it clear, the DaBai's cable slack."
    [ "$PARK" = true ] && echo "First it parks at its rest pose (ROBOT OFF) for the Femto still, out of their view; then it sweeps the plan."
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
    # 3. Capture.
    start_over; NOCAL=()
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
    stage capture-still
    st scanning None "recording the scene (Femtos): keep it still" $(( ${STILL_S%.*} + ${SWEEP_S%.*} + 400 )) --video-interrupted --no-calibration-ready
    femto_still scan-still; rc=$?
    case $rc in 0) ;; 3) fail CaptureFailed "the arm moved during the still: keep it still" ;;
        4) fail CaptureFailed "the Femtos recorded no depth: check their 12 V power, then replug them" ;; *) fail CaptureFailed "the Femto still failed" ;; esac
    stage capture-sweep
    st scanning None "the arm sweeps the wrist camera: keep clear" $(( ${SWEEP_S%.*} + 400 )) --video-interrupted --arm-moves
    rhost=${RECON_ROBOT_HOST}
    takes_before=$(ssh -o BatchMode=yes "$rhost" "ls -d /home/jetson/recordings/scenarios/$SCENARIO/*-take* 2>/dev/null" | sort)
    before=$(newest "recordings/depth/*-scan-sweep")
    femto_record_bg scan-sweep "$SWEEP_S" || fail CaptureFailed "the Femtos did not start"
    fpid=$FPID
    if ! just scan-take "$SCENARIO" scan "$SPEED" "$SECONDS_" "$OBJ_CM" 0.36,0 "$MOUNT"; then
        kill $fpid 2>/dev/null; wait $fpid 2>/dev/null
        [ "$(rl robothost --get subscribed 2>/dev/null)" = true ] && [ "$(rl robothost --get subscriber_kind 2>/dev/null)" = headset ] \
            && fail HeadsetConnected "a headset took the joint port: scan stopped"
        fail CaptureFailed "the arm's sweep failed (see the run log)"
    fi
    st scanning None "saving the recordings" 400 --video-interrupted
    wait $fpid || fail CaptureFailed "the Femto sweep recording failed (see $FLOG)"
    SWEEP=$(newest "recordings/depth/*-scan-sweep")
    [ -n "$SWEEP" ] && [ "$SWEEP" != "$before" ] || fail CaptureFailed "femto-record left no new sweep recording"
    sleep 3 # RobotHost closes the take once joint-drive has gone
    take=$(comm -13 <(echo "$takes_before") <(ssh -o BatchMode=yes "$rhost" "ls -d /home/jetson/recordings/scenarios/$SCENARIO/*-take* 2>/dev/null" | sort) | tail -1)
    [ -n "$take" ] || fail CaptureFailed "no new take of $SCENARIO on the robot"
    mkdir -p "$LRUN/takes"
    ssh -o BatchMode=yes "$rhost" "tar -C $(q "$(dirname "$take")") -cf - $(q "$(basename "$take")")" | tar -C "$LRUN/takes" -xf - \
        || fail CaptureFailed "fetching the take failed"
    TAKE=$LRUN/takes/$(basename "$take")
    echo "  still $STILL, sweep $SWEEP, take $TAKE"
fi

# 4. Copy to the GPU machine.
stage copy
st copying None "copying the recordings to the GPU machine" 360 "${NOCAL[@]}"
gpu_run_dir || fail CopyFailed "the GPU machine is not reachable"
send_code || fail CopyFailed "copying the build's code failed"
G_STILL=$(gpu_path "$STILL" rec) || fail CopyFailed "copying the still failed"
G_SWEEP=$(gpu_path "$SWEEP" rec) || fail CopyFailed "copying the sweep failed"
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
if [ -n "$CAL_LAST" ]; then gpu "cat > $(q "$RUN")/out/calib-last.json" < "$CAL_LAST" && LASTARGS=(--last "$RUN/out/calib-last.json"); fi

# 5. Calibrate: 0 pass, 2 a Femto failed or the two are apart (build anyway, Warning), 3 the wrist failed (stop), 4 wrist inconclusive.
stage calibrate
st calibrating None "checking the calibration" 300
gpu_wait_memory || fail WristCalibFailed "the GPU machine is busy (no free memory)"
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
gpu_wait_memory || fail BuildFailed "the GPU machine is busy (no free memory)"
gpu_py build --recording "$G_STILL" --recording "$G_SWEEP" --calib "$RUN/out/calib.json" --takes-root "$RUN/takes" \
    --environment "$ENVIRONMENT" --out "$RUN/out/scan.tscan" "${BX[@]}" || fail BuildFailed "the scan build failed (see the run log)"
gpu "cat $(q "$RUN")/out/scan.tscan" > "$LRUN/scan.tscan" && [ "$(head -c 4 "$LRUN/scan.tscan")" = TSCN ] || fail BuildFailed "fetching the scan failed"
echo "  scan: $LRUN/scan.tscan ($(stat -c %s "$LRUN/scan.tscan") bytes)"

# 7. Deliver.
if [ "$DELIVER" = true ]; then
    stage deliver
    st delivering None "sending the scan to the robot" 10
    deliver_scan "$LRUN/scan.tscan" || fail DeliverFailed "delivery to the robot failed"
    st delivered None "scan ready ($(( $(date +%s) - T0 )) s)" 0
fi
report; exit 0
