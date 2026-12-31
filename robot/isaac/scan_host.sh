#!/usr/bin/env bash
# A scanned table as the simulated JetRover's world, for the headset (docs/adr/0041): the Isaac bridge with the scan's shapes in its
# physics, and RobotHost serving the same file to the headset. The one way to start the two together: just isaac-scan-host uses it on the
# GPU machine, and so does the check of the whole chain (scan_chain_check.sh). Run it on the machine that has Isaac Sim.
#
#   scan_host.sh start <scan.tscan> [--folder F] [--sessions S] [--build B] [--port-base 6000] [--tap SOCKET] [--live-reports R ...]
#                      [--live recording --live-from D --live-after D2 | --live robot --live-source user@host [--live-from D]]
#                      [--beside twin --set T [--description scene.json] [--seed 1] [--picture-delay-ms 0] [--second-folder F2] [--second-sessions S2] [--second-build B2] [--live-from D] | --beside robot --live-source user@host]
#   scan_host.sh stop [--folder F]
#   scan_host.sh status [--folder F]
#
# R      What corrects the simulated table (docs/adr/0041 section 9): the absolute path of a recorded file of reports, or unix:<socket>.
#        --corrector, --own-changes, --follow-robot, --command-delay-ms, --live-start-after, --live-scan-sha and --live-starts go to RobotHost with it, as they are.
# --live Starts the live scan too, which goes on looking at the real table and tells RobotHost what changed there. recording: recordings of the
#        table, untouched (in D) and changed (D2), played as if cameras took them now. robot: the robot's two fixed cameras, NEVER RUN AT THE ROBOT YET.
#        D is what `just recon-scan` left for this scan on this machine; for the robot it is found by itself. scan_live_run.py has the details;
#        the scan build's Python is $RECON_GPU_ENV, a file to source. The live scan ends when either of the other two ends, never the other way
#        round: status, $F/live.log and $F/live.ended say when and why it stopped.
# --beside  This simulation is the copy that the headset shows beside the robot (docs/scan-sim-practice.md, "Beside the robot"): the live scan runs
#        (--live robot is meant), its arm goes where the robot's is while no headset commands it, and own changes are set back to the real table.
#        twin: a second simulated world plays the robot and its table (second_table.sh, which says what --set and the environment's DATA are); it starts
#        first, in F2, on ports 100 higher. robot: the robot itself, NEVER RUN AT THE ROBOT YET. Nothing here sends the robot anything.
#        When the second table or the live scan ends, the copy goes on, and status says so.
# start  Refuses, with what to do, when it is already running, when one of its UDP ports is taken, and when the scan cannot be simulated
#        (no blocks, or blocks of another version). Returns once both are up; they go on in the background.
# stop   Stops only the processes that start wrote down. RobotHost first: it closes its recording. The second table last.
# --tap  A Unix datagram socket that gets a copy of the arm's joints and of every world frame from the bridge (second_table.sh draws its pictures from it).
# F holds what belongs to one start: the scan as it is served, the sockets, both logs and the process ids.
# The ports are those of a robot, counted from the base: +0 pose, +2 joints, +5 discovery, +6 scan, +10 observer.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); repo=$(cd "$here/../.." && pwd)
say() { echo "[scan-host] $*"; }
die() { echo "[scan-host] error: $*" >&2; exit 1; }
usage() { sed -n 6,10p "${BASH_SOURCE[0]}" | sed 's/^# *//' >&2; exit 64; }

[ $# -ge 1 ] || usage
what=$1; shift
scan=""
if [ "$what" = start ]; then [ $# -ge 1 ] || usage; scan=$1; shift; fi
folder=$HOME/isaacsim/scan-host; sessions=$HOME/data/sessions/jetrover-isaac-scan; build=$HOME/isaacsim/robothost-scan; base=6000; live=(); tap=()
kind=""; look=()                                          # the live scan: which pictures, and scan_live_run.py's arguments
beside=""; second_folder=""; second=()                    # the world beside: its kind, and second_table.sh's arguments
second_table=${SCAN_SECOND_TABLE:-$here/second_table.sh}  # the tests put a stand-in here
while [ $# -gt 0 ]; do
    [ $# -ge 2 ] || usage
    case "$1" in --folder) folder=$2 ;; --sessions) sessions=$2 ;; --build) build=$2 ;; --port-base) base=$2 ;; --tap) tap=(--tap "$2") ;;
        --live-reports|--corrector|--own-changes|--follow-robot|--command-delay-ms|--live-start-after|--live-scan-sha|--live-starts) live+=("$1" "$2") ;;
        --live) case "$2" in recording|robot) kind=$2 ;; *) die "--live is recording or robot, not '$2'" ;; esac ;;
        --beside) case "$2" in twin|robot) beside=$2 ;; *) die "--beside is twin or robot, not '$2'" ;; esac ;;
        --second-folder) second_folder=$2 ;; --set|--seed|--picture-delay-ms|--description) second+=("$1" "$2") ;;
        --second-sessions|--second-build) second+=("--${1#--second-}" "$2") ;;
        --live-from|--live-after|--live-source|--live-joints) look+=("--${1#--live-}" "$2") ;; *) usage ;; esac
    shift 2
done
case "$base" in ""|*[!0-9]*) die "--port-base is a number, not '$base'" ;; esac
[ -n "$second_folder" ] || second_folder=$(dirname "$folder")/second-table
case "$second_folder" in /*) ;; *) second_folder=$PWD/$second_folder ;; esac
[ "$beside" = twin ] || [ ${#second[@]} -eq 0 ] || die "${second[0]} belongs to the second table: say --beside twin too"
if [ -n "$beside" ]; then
    [ "${kind:-robot}" = robot ] || die "--beside goes with --live robot: beside a recording there is no arm to follow"
    kind=robot
    case " ${live[*]} " in *" --own-changes set-back-to-real "*) ;; *" --own-changes "*) die "beside the robot --own-changes is set-back-to-real: the copy shows the real table" ;;
        *) live+=(--own-changes set-back-to-real) ;; esac
    case " ${live[*]} " in *" --follow-robot "*) ;; *) live+=(--follow-robot on) ;; esac
fi
if [ "$beside" = twin ]; then
    case " ${second[*]} " in *" --set "*) ;; *) die "--beside twin needs --set <folder of the simulated table that the scan was built from>" ;; esac
    case " ${look[*]} " in *" --source "*|*" --joints "*) die "--beside twin connects the live scan to the second table itself: no --live-source and no --live-joints" ;; esac
    look+=(--source "$second_folder/cams" --joints "127.0.0.1:$((base + 110))" --second-table)
    [ -f "$second_table" ] || die "there is no $second_table in this checkout, which plays the robot"
fi
[ -n "$kind" ] || [ ${#look[@]} -eq 0 ] || die "${look[0]} belongs to the live scan: say --live recording or --live robot too"
if [ -n "$kind" ]; then case " ${live[*]} " in *" --live-reports "*|*" --live-starts "*) die "--live starts the live scan and connects it itself: not together with --live-reports or --live-starts" ;; esac; fi
python=$HOME/isaacsim/venv/bin/python

began() { awk '{ sub(/^.*\) /, ""); print $20 }' "/proc/$1/stat" 2>/dev/null || true; }     # a process id is used again; with its start time it is one process
pid_of() {   # <bridge|host|live|livescan>: its process id, when it is still the one that start wrote down
    [ -f "$folder/pids" ] || return 0
    local name pid at
    while read -r name pid at; do
        if [ "$name" = "$1" ] && [ -n "$at" ] && [ "$(began "$pid")" = "$at" ]; then echo "$pid"; fi
    done < "$folder/pids"
}
running() { local s; s=$(awk '{ sub(/^.*\) /, ""); print $1 }' "/proc/$1/stat" 2>/dev/null || true); [ -n "$s" ] && [ "$s" != Z ]; }
gone_within() { local n=$(( $2 * 5 )); while [ $n -gt 0 ]; do running "$1" || return 0; sleep 0.2; n=$(( n - 1 )); done; ! running "$1"; }
stop_one() {   # <name> <pid> <seconds>
    [ -n "$2" ] || return 0
    kill -TERM "$2" 2>/dev/null || true
    if ! gone_within "$2" "$3"; then
        say "$1 (pid $2) still runs after $3 s: killed" >&2
        kill -KILL "$2" 2>/dev/null || true
        gone_within "$2" 10 || die "$1 (pid $2) does not end"
    fi
    say "$1 stopped"
}
anything() { echo "$(pid_of host)$(pid_of bridge)$(pid_of live)$(pid_of livescan)$(cat "$folder/second.on" 2>/dev/null || true)"; }
stop_second() {   # only when it was started from here: second.on names its folder
    [ -f "$folder/second.on" ] || return 0
    bash "$second_table" stop --folder "$(cat "$folder/second.on")" || die "the second table does not stop (its folder: $(cat "$folder/second.on"))"
    rm -f "$folder/second.on"
    say "the second table stopped"
}
second_parts() { bash "$second_table" status --folder "$1" 2>&1 || true; }
stop_all() {
    local host bridge
    : > "$folder/stopping"                                # from here on an end is no news
    host=$(pid_of host); bridge=$(pid_of bridge)
    # RobotHost waits up to 60 s for the bridge's part of the recording, so the bridge goes after it.
    stop_one RobotHost "$host" 90
    stop_one "the live scan" "$(pid_of live)" 45          # what looks after it, which ends the live scan itself and what that started
    stop_one "the live scan's own process" "$(pid_of livescan)" 20
    stop_one "the Isaac bridge" "$bridge" 60
    stop_second
    rm -f "$folder/pids" "$folder/r" "$folder/r.robothost" "$folder/r.world" "$folder"/r.world.* "$folder/l" "$folder/live.ended" "$folder/live.go" "$folder/live.ready"
}

case "$what" in
status)
    for n in bridge host; do p=$(pid_of $n); if [ -n "$p" ]; then say "$n: running (pid $p)"; else say "$n: not running"; fi; done
    [ ! -f "$folder/live.json" ] || python3 "$here/scan_live_run.py" status --folder "$folder"
    if [ -f "$folder/second.on" ]; then
        parts=$(second_parts "$(cat "$folder/second.on")"); echo "$parts" | sed 's/^/[scan-host] beside: /'
        if echo "$parts" | grep -q "not running"; then
            say "beside: THE SECOND TABLE NO LONGER RUNS AS A WHOLE. The copy goes on, but its robot and its real table are gone: to have them back, stop everything and start again"
        fi
    fi
    exit 0 ;;
stop)
    if [ -z "$(anything)" ]; then say "nothing of ours is running ($folder)"; rm -f "$folder/pids" "$folder/live.ended"; exit 0; fi
    stop_all
    exit 0 ;;
start) ;;
*) usage ;;
esac

[ -f "$scan" ] || die "no scan file $scan"
[ "$(head -c 4 "$scan" | tr -d '\0')" = TSCN ] || die "$scan is not a scan file (a .tscan, docs/recon-scan-format.md)"
[ -x "$python" ] || die "no Isaac Sim on this machine for this account: just isaac-setup"
command -v ss > /dev/null || die "no ss command here, so taken ports cannot be seen (install iproute2)"
command -v dotnet > /dev/null || die "no dotnet here to build RobotHost with"
rest=$(sed -n 's/^jetrover_rest_pose_deg := .*"\([-0-9.,]*\)").*/\1/p' "$repo/justfile")
[ -n "$rest" ] || die "the arm's rest pose is not in $repo/justfile (jetrover_rest_pose_deg)"
mkdir -p "$folder/recon" "$sessions"
folder=$(cd "$folder" && pwd); sessions=$(cd "$sessions" && pwd); relay=$folder/r
[ ${#relay} -le 80 ] || die "$folder is too long a path for a socket: choose a shorter --folder"
exec 9> "$folder/lock"
flock -n 9 || die "another start is under way ($folder)"
[ -z "$(anything)" ] || die "it is already running ($folder): stop it first (just isaac-scan-stop)"
for p in $((base)) $((base + 2)) $((base + 5)) $((base + 6)) $((base + 10)); do
    if ss -H -uln | awk '{print $4}' | grep -q ":$p\$"; then
        die "UDP port $p is taken on $(hostname): a twin or another host is running (just isaac-status). Stop that one first, then start again"
    fi
done
# The scan as the bridge will read it: what cannot be simulated is said here, before Isaac's half minute of starting.
(cd "$here" && "$python" - "$scan" <<'PY') || die "$scan cannot be simulated (the reason is above)"
import sys
from teleop_isaac import scan_world
try:
    s = scan_world.load(sys.argv[1])
except scan_world.ScanRefused as e:
    sys.exit(f"[scan-host] {e}")
print(f"[scan-host] {len(s.things)} movable things and {len(s.fixed)} fixed ones in the scan", flush=True)
PY
rm -f "$folder"/live.* "$folder/live-starts.jsonl" "$folder/live-facts.json" "$folder/stopping" "$folder/l"
if [ -n "$kind" ]; then
    python3 "$here/scan_live_run.py" check --folder "$folder" --scan "$scan" --live "$kind" "${look[@]}" || die "the live scan cannot be started (the reason is above); nothing was started"
    live+=(--live-reports "unix:$folder/l" --live-starts "$folder/live-starts.jsonl")
    case " ${live[*]} " in *" --corrector "*) ;; *) live+=(--corrector at-rest) ;; esac
fi
# One file for both and for the headset.
cp "$scan" "$folder/recon/current.tscan.new"; mv "$folder/recon/current.tscan.new" "$folder/recon/current.tscan"
served=$folder/recon/current.tscan
# Without 9>&- the compiler server that dotnet leaves running holds the lock for minutes, and no start works meanwhile.
dotnet build -c Release -v q -nologo "$repo/core/Teleop.RobotHost/Teleop.RobotHost.csproj" -o "$build" > "$folder/build.log" 2>&1 9>&- \
    || { tail -20 "$folder/build.log" >&2; die "RobotHost does not build"; }

: > "$folder/pids"
trap 'say "start failed: stopping what was started" >&2; stop_all' EXIT
if [ "$beside" = twin ]; then
    # One that somebody started by itself is not ours to use or to stop.
    if second_parts "$second_folder" | grep -v "not running" | grep -q ": running"; then die "a second table runs already in $second_folder: stop it first (second_table.sh stop --folder $second_folder)"; fi
    from_home() { case "$1" in ""|/*) echo "$1" ;; *) echo "$HOME/${1#gpu:}" ;; esac; }
    calib=$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["calib"])' "$folder/live.json")
    echo "$second_folder" > "$folder/second.on"
    say "first the second table, which plays the robot (folder $second_folder)"
    RECON_GPU_ENV=$(from_home "${RECON_GPU_ENV:-}") DATA=$(from_home "${DATA:-}") bash "$second_table" start "$scan" --folder "$second_folder" --port-base $((base + 100)) \
        --calib "$calib" "${second[@]}" 9>&- || die "the second table did not start (the reason is above)"
fi
pin=(); [ "$(nproc)" -lt 24 ] || pin=(taskset -c "${SCAN_BRIDGE_CPUS:-2-5}")     # the bridge's cores, as in just isaac-jetrover-host; second_table.sh gives its own bridge others
setsid nohup env -C "$here" "${pin[@]}" "$python" -m teleop_isaac.jetrover_bridge --scan "$served" --socket "$relay" --client-socket "$relay.robothost" \
    --world-socket "$relay.world" --feedback physics --record-control "$sessions/.active" "${tap[@]}" > "$folder/bridge.log" 2>&1 < /dev/null 9>&- &
bridge=$!; sleep 0.2; echo "bridge $bridge $(began $bridge)" >> "$folder/pids"
say "the Isaac bridge starts (pid $bridge, log $folder/bridge.log)"
if [ -n "$kind" ]; then      # it loads while Isaac does; it looks at nothing before RobotHost is there
    setsid nohup python3 "$here/scan_live_run.py" run --folder "$folder" --socket "$folder/l" >> "$folder/live.run.log" 2>&1 < /dev/null 9>&- &
    looks=$!; sleep 0.2; echo "live $looks $(began $looks)" >> "$folder/pids"
    say "the live scan starts (pid $looks, log $folder/live.log)"
fi
say "waiting for Isaac Sim to load the table: half a minute to a minute as a rule, given up after 3 min"
for i in $(seq 1 360); do
    [ $(( i % 60 )) != 0 ] || say "... still waiting for Isaac Sim after $(( i / 2 )) s; the last line of its log: $(tail -1 "$folder/bridge.log" | cut -c1-200)"
    grep -q "listening on" "$folder/bridge.log" && break
    running $bridge || { tail -30 "$folder/bridge.log" >&2; die "the Isaac bridge stopped while starting"; }
    sleep 0.5
done
grep -q "listening on" "$folder/bridge.log" || { tail -30 "$folder/bridge.log" >&2; die "the Isaac bridge was not ready within 3 min"; }
grep "listening on" "$folder/bridge.log" | tail -1

# No take recorder here: takes of named scenarios belong to the twin that the datasets are made with.
setsid nohup env -C "$repo" dotnet "$build/Teleop.RobotHost.dll" --local-port $((base)) --remote-host 127.0.0.1 --remote-port $((base + 1)) \
    --relay-socket "$relay" --local-relay-socket "$relay.robothost" --joint-local-port $((base + 2)) --discovery-port $((base + 5)) \
    --profile-path core/RobotProfiles/jetrover.json --record-control "$sessions/.active" \
    --auto-record --auto-record-root "$sessions" --auto-record-profile core/RobotProfiles/jetrover.json --auto-record-source isaac \
    --rest-pose-deg "$rest" --scan "$served" --world-socket "$relay.world" \
    --recon-dir "$folder/recon" --recon-port $((base + 6)) --joint-observer-port $((base + 10)) "${live[@]}" > "$folder/host.log" 2>&1 < /dev/null 9>&- &
host=$!; sleep 0.2; echo "host $host $(began $host)" >> "$folder/pids"
say "RobotHost starts (pid $host, log $folder/host.log)"
ready() { grep -q "^\[joint\] listening" "$folder/host.log" && grep -q "^\[world\] scan" "$folder/host.log"; }
for _ in $(seq 1 120); do
    ready && break
    running $host || { tail -20 "$folder/host.log" >&2; die "RobotHost stopped while starting"; }
    sleep 0.5
done
ready || { tail -20 "$folder/host.log" >&2; die "RobotHost was not ready within 1 min"; }
sleep 1
running $host && running $bridge || { tail -20 "$folder/host.log" "$folder/bridge.log" >&2; die "one of the two stopped right after its start"; }
grep -E "^\[world\] scan|^\[joint\] listening" "$folder/host.log"
[ -z "$kind" ] || python3 "$here/scan_live_run.py" wait --folder "$folder" || die "the live scan does not look at the table (the reason is above)"
trap - EXIT
say "up: the scan is simulated and served; joints on UDP $((base + 2)), the scan on UDP $((base + 6)); sessions in $sessions"
if [ "$beside" = twin ]; then
    say "ready after $SECONDS s: the headset needs two hosts, both on this machine: as its robot the second table (joints on UDP $((base + 102)), scan on UDP $((base + 106))), as the copy this one (joints on UDP $((base + 2)), scan on UDP $((base + 6)))"
elif [ "$beside" = robot ]; then
    say "ready after $SECONDS s: the headset needs two hosts: the robot, as always, and as the copy this machine (joints on UDP $((base + 2)), scan on UDP $((base + 6))). NEVER TRIED AT THE ROBOT YET"
elif [ -n "$kind" ]; then say "ready after $SECONDS s: the simulation, RobotHost and the live scan run (scan_host.sh status, or just isaac-status)"; fi
