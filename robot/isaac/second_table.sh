#!/usr/bin/env bash
# A second simulated world that plays the real robot and its real table (docs/adr/0041), so that the live scan can run against a table whose
# truth is known: `teleop_recon live --source F/cams --joints 127.0.0.1:<port base + 10>`, as at the robot. Run it on the machine that has Isaac Sim.
#
#   second_table.sh start <scan.tscan> --set <folder of the simulated table> [--seed 1] [--same] [--picture-delay-ms 0] [--port-base 6100]
#                         [--folder F] [--sessions S] [--build B] [--description scene.json] [--calib calib.json]
#   second_table.sh stop [--folder F]
#   second_table.sh status [--folder F]
#
# The set    is what scan_set.py wrote for the table the scan was built from: its truth says where each thing really stands.
# F/table.tscan  the scan with every thing at its true place and with other masses and friction (by the seed; --same: only the places differ);
# F/table.json   what is different in it. The things' SHAPES are the scan's: its errors there are in the pictures, but not in how a thing slides.
# F/cams     the two fixed cameras' sockets (docs/femtod-protocol.md sections 2 and 9): pictures of the set's true bodies, where the physics has them.
# S          RobotHost's recordings: the second table's own truth.
# --description  the set's scene, when it is not scan_sets/scenes/<name of the set>.json. --calib: the calibration the scan was built with, when it
#            lies neither beside the scan nor in the set. --fault frozen|beside: a broken camera program, for second_table_check.py only.
# Needs: RECON_GPU_ENV, a file to source for the scan's Python (as for just recon-scan), and DATA, the real recordings the set was made with
# (robot/isaac/README.md). The arm is drawn where this world's bridge has it; its servos are the first world's (F/table.json, "arm").
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); repo=$(cd "$here/../.." && pwd)
say() { echo "[second-table] $*"; }
die() { echo "[second-table] error: $*" >&2; exit 1; }
usage() { sed -n 5,8p "${BASH_SOURCE[0]}" | sed 's/^# *//' >&2; exit 64; }

[ $# -ge 1 ] || usage
what=$1; shift
scan=""
if [ "$what" = start ]; then [ $# -ge 1 ] || usage; scan=$1; shift; fi
folder=$HOME/isaacsim/second-table; sessions=$HOME/data/sessions/jetrover-isaac-second; build=$HOME/isaacsim/robothost-second; base=6100
set=""; delay=0; description=""; made=(); extra=()
while [ $# -gt 0 ]; do
    if [ "$1" = --same ]; then made+=(--same); shift; continue; fi
    [ $# -ge 2 ] || usage
    case "$1" in --folder) folder=$2 ;; --sessions) sessions=$2 ;; --build) build=$2 ;; --port-base) base=$2 ;; --set) set=$2 ;; --picture-delay-ms) delay=$2 ;;
        --description) description=$2 ;; --seed|--calib) made+=("$1" "$2") ;; --fault) extra+=("$1" "$2") ;; *) usage ;; esac
    shift 2
done

began() { awk '{ sub(/^.*\) /, ""); print $20 }' "/proc/$1/stat" 2>/dev/null || true; }     # a process id is used again; with its start time it is one process
cameras() {   # the camera program's process id, when it is still the one that start wrote down
    [ -f "$folder/cameras.pid" ] || return 0
    local pid at; read -r pid at < "$folder/cameras.pid" || return 0
    if [ -n "$at" ] && [ "$(began "$pid")" = "$at" ] && [ "$(awk '{ sub(/^.*\) /, ""); print $1 }' "/proc/$pid/stat" 2>/dev/null)" != Z ]; then echo "$pid"; fi
}
stop_cameras() {
    local pid i; pid=$(cameras)
    if [ -n "$pid" ]; then
        kill -TERM "$pid" 2>/dev/null || true
        for i in $(seq 1 75); do [ -n "$(cameras)" ] || break; sleep 0.2; done
        kill -KILL -- "-$pid" 2>/dev/null || true         # it leads its own group: whatever of its drawing processes is left
        say "the cameras stopped"
    fi
    rm -f "$folder/cameras.pid" "$folder/cameras.ready" "$folder/tap" "$folder"/cams/*.sock
}
host() { bash "$here/scan_host.sh" "$@" --folder "$folder/host"; }
stop_all() {
    local bridge="" at="" i; stop_cameras; [ -d "$folder/host" ] || return 0
    read -r bridge at < <(sed -n 's/^bridge //p' "$folder/host/pids" 2>/dev/null) || true
    [ -n "$at" ] && [ "$(began "$bridge")" = "$at" ] || bridge=""       # only the one that start wrote down
    host stop
    [ -n "$bridge" ] || return 0
    # Isaac's own helpers can outlive it: they are in the group that the bridge led
    for i in $(seq 1 25); do pgrep -g "$bridge" > /dev/null || return 0; sleep 0.2; done
    say "left of the bridge, ended now: $(pgrep -l -g "$bridge" | tr '\n' ' ')"
    kill -KILL -- "-$bridge" 2>/dev/null || true
}

case "$what" in
status)
    p=$(cameras); if [ -n "$p" ]; then say "cameras: running (pid $p); $(tail -1 "$folder/cameras.log")"; else say "cameras: not running"; fi
    host status; exit 0 ;;
stop) stop_all; exit 0 ;;
start) ;;
*) usage ;;
esac

[ -f "$scan" ] || die "no scan file $scan"
[ -d "$set" ] || die "--set: no folder '$set' (what scan_set.py wrote for the table this scan was built from)"
set=$(cd "$set" && pwd)
[ -n "$description" ] || description=$here/scan_sets/scenes/$(basename "$set").json
[ -f "$description" ] || die "no description of the scene $description: give it with --description"
env=${RECON_GPU_ENV:-$repo/envs/teleop-recon/bin/activate}
[ -f "$env" ] || die "the scan's Python is not on this machine (no $env): just recon-setup gpu, or RECON_GPU_ENV=<file to source>"
[ -d "${DATA:-}" ] || die "DATA must name the folder of the real recordings the set was made with (robot/isaac/README.md)"
mkdir -p "$folder/cams" "$sessions"; folder=$(cd "$folder" && pwd)
exec 8> "$folder/lock"
flock -n 8 || die "another start is under way ($folder)"
[ -z "$(cameras)" ] || die "it is already running ($folder): stop it first"
rm -f "$folder/cameras.ready" "$folder"/cams/*.sock "$folder/tap"
# the scan's Python, in a shell of its own that becomes the program: the process id is the program's
scanpy() { env -u PYTHONPATH -u PYTHONHOME -u VIRTUAL_ENV LD_LIBRARY_PATH= PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 bash -c '. "$1"; shift; exec "$@"' second-table "$env" "$@"; }

scanpy python -W ignore "$here/second_table_scan.py" "$scan" --set "$set" --out "$folder/table.tscan" --json "$folder/table.json" "${made[@]}" 8>&- \
    || die "no second table could be made of $scan and $set (the reason is above)"
trap 'say "start failed: stopping what was started" >&2; stop_all' EXIT
pin=(); [ "$(nproc)" -lt 24 ] || pin=(taskset -c 6-9,14,15)    # not the bridges' cores: 2 to 5 is the copy's, 10 to 13 this one's
# They load while Isaac does, and their tap is there before the bridge sends to it.
setsid env -u PYTHONPATH -u PYTHONHOME -u VIRTUAL_ENV LD_LIBRARY_PATH= PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 nohup \
    bash -c '. "$1"; shift; exec "$@"' second-table "$env" "${pin[@]}" python -W ignore "$here/second_table_cameras.py" --description "$description" --table "$folder/table.json" \
    --tap "$folder/tap" --out "$folder/cams" --ready "$folder/cameras.ready" --log "$folder/pictures.jsonl" --picture-delay-ms "$delay" "${extra[@]}" \
    > "$folder/cameras.log" 2>&1 < /dev/null 8>&- &
p=$!; sleep 0.2; echo "$p $(began $p)" > "$folder/cameras.pid"
say "the cameras start (pid $p, log $folder/cameras.log)"
SCAN_BRIDGE_CPUS=10-13 host start "$folder/table.tscan" --sessions "$sessions" --build "$build" --port-base "$base" --tap "$folder/tap" 8>&- || die "the second simulation did not start (the reason is above)"
for i in $(seq 1 240); do
    [ -n "$(cameras)" ] || { tail -20 "$folder/cameras.log" >&2; die "the cameras stopped while starting"; }
    [ -f "$folder/cameras.ready" ] && grep -q '"left"' "$folder/pictures.jsonl" 2>/dev/null && grep -q '"right"' "$folder/pictures.jsonl" && break
    [ $i -lt 240 ] || { tail -20 "$folder/cameras.log" >&2; die "the cameras gave no picture within 2 min"; }
    sleep 0.5
done
trap - EXIT
say "ready after $SECONDS s: the live scan reads it with --source $folder/cams --joints 127.0.0.1:$((base + 10)); what is different in it: $folder/table.json; its truth: $sessions"
