#!/usr/bin/env bash
# The scan build's session warm server on the GPU machine (docs/recon-scan-delivery.md section 8), run by just
# recon-warm and by just recon-serve: copies this checkout's build code to $RECON_GPU_RUNS/warm/code there and runs
# `python -m teleop_recon warm serve` on $RECON_GPU_RUNS/warm/warm.sock in the foreground of an attached ssh. Each
# recon-run.sh run whose code is the same (the server's fingerprint) sends its build there, warm. Runs started from
# other code build with their own server, as without this one.
#
#   recon-warm.sh [idle_exit_s] [fit_workers]
#       stops at Enter, at the end of its stdin (just recon-serve holds it open), after idle_exit_s seconds without a
#       build (default 1800), or when the ssh drops. fit_workers: the server's leave-one-out fit workers (default 1;
#       0 = none): see section 8 for the numbers behind the default.
#
# Warm-up builds, so that the first real re-scan is warm (the server makes its code for the graphics card before it
# answers, and its first build still takes 1 to 3 s longer than the later ones): once the server answers, one
# re-scan-shaped build of the newest $RECON_GPU_RUNS/*/rescan.args (the still and calibration of the session's last
# run, written by recon-run.sh), else of the fixture saved from the last warm-up ($RECON_GPU_RUNS/warm/fixture: a
# still and its calibration, about 40 MB); then again after each full scan's build (the next re-scan had to compile
# again then; since 2026-12-28 it need not). Output goes to $RECON_GPU_RUNS/warm/warmup/ and is thrown away. It is an
# ordinary client build: the server answers while it runs, and a real build that arrives meanwhile waits for it.
# RECON_WARMUP=off: no warm-up builds.
#
# The server and its workers hold GPU memory while idle (before the first build about 1.5 GB plus 0.6 GB per fit
# worker; after it about 2.2 GB plus 1.1 GB per worker) and wait for RECON_GPU_MIN_FREE_MIB (10000, counting what they
# hold) before each build, warm-ups included, up to RECON_GPU_WAIT_S (300). Environment: GPU_HOST, RECON_GPU_RUNS,
# RECON_GPU_ENV, as recon-run.sh's; RECON_WARMUP.
# Exit: the server's (0 stopped, 3 another server already answers on the socket, 9 no build environment), 2 usage.
set -uo pipefail
IDLE=${1:-1800} WORKERS=${2:-1} WARMUP=${RECON_WARMUP:-on}
case "$IDLE$WORKERS" in ""|*[!0-9]*) echo "usage: recon-warm.sh [idle_exit_s] [fit_workers]" >&2; exit 2 ;; esac
case "$WARMUP" in on|off) ;; *) echo "error: RECON_WARMUP is on or off" >&2; exit 2 ;; esac
NEED=$(( ${RECON_GPU_MIN_FREE_MIB:-10000} )) WAIT_S=$(( ${RECON_GPU_WAIT_S:-300} ))
REPO=$(cd "$(dirname "$0")/../.." && pwd)
GPU=${GPU_HOST:-andrei@10.188.58.168}
W=${RECON_GPU_RUNS:-analysis/recon-runs}/warm
GENV=${RECON_GPU_ENV:-}; GENV=${GENV#\~/}
[ -f "$REPO/robot/recon/teleop_recon/warm.py" ] || { echo "recon-warm: this checkout has no teleop_recon/warm.py" >&2; exit 2; }
q() { printf '%q' "$1"; }

# Old code goes first (a stale file would change the fingerprint): find -delete inside the server's own folder.
SH='abs() { case $1 in /*) printf %s "$1" ;; "~"|"~/"*) printf %s "$HOME${1#\~}" ;; *) printf %s "$HOME/$1" ;; esac; }
W=$(abs "$W"); mkdir -p "$W/code"
# In use: a process holds the socket (fuser), else, without fuser, it accepts a connection. Unknown counts as in use.
in_use() { # 0 in use (or unknown), 1 free
    if command -v fuser > /dev/null 2>&1; then fuser "$1" > /dev/null 2>&1 && return 0; return 1; fi
    python3 -c "import socket, sys
s = socket.socket(socket.AF_UNIX); s.settimeout(3)
try: s.connect(sys.argv[1])
except (ConnectionRefusedError, FileNotFoundError): sys.exit(1)
except OSError: sys.exit(0)
sys.exit(0)" "$1"; [ $? = 1 ] && return 1; return 0; }
if [ -S "$W/warm.sock" ] && in_use "$W/warm.sock"; then
    echo "recon-warm: a server already runs on $W/warm.sock (or it cannot be told: no fuser, no python3)"; cat > /dev/null; exit 3; fi
find "$W/code" -type f -delete
IFS= read -r n; head -c "$n" | tar -C "$W" -xzf - || exit 1
if [ -n "$GENV" ]; then source "$GENV" || exit 9; elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate;
else echo "error: no build environment on the GPU machine: just recon-setup gpu (or RECON_GPU_ENV=<file to source>)" >&2; exit 9; fi
cd "$W/code/robot/recon"
export PYTHONUNBUFFERED=1 PYTHONPATH=$PWD RECON_GPU_MIN_FREE_MIB=$NEED RECON_GPU_WAIT_S=$WAIT_S RECON_WARM_SOCK=$W/warm.sock
python -m teleop_recon warm serve --sock "$W/warm.sock" --idle-exit-s "$IDLE" --fit-workers "$WORKERS" < /dev/null & p=$!
{ cat; kill $p; } 0<&0 > /dev/null 2>&1 & c=$!   # 0<&0: a background job otherwise reads /dev/null
RUNS=$(dirname "$W") F=$W/fixture
warmup() { # args file, why: one re-scan-shaped build to a throwaway folder, sent to the server (never cold)
    local a=() x t rc
    mapfile -t a < "$1"
    for x in "${a[@]}"; do case $x in /*) [ -e "$x" ] || { echo "recon-warm: warm-up skipped ($2): $x is gone"; return 1; } ;; esac; done
    kill -0 $p 2> /dev/null && python -c "import sys; from teleop_recon import warm; sys.exit(0 if warm.status() else 1)" || return 1
    mkdir -p "$W/warmup"; find "$W/warmup" -type f -delete
    echo "recon-warm: warm-up build ($2: $(dirname "$1"))"; t=$(date +%s%N)
    python -m teleop_recon warm build "${a[@]}" --allow-failed-calib --calib-note warm-up --out "$W/warmup/scan.tscan" > "$W/warmup/build.log" 2>&1; rc=$?
    grep -q "^recon-warm: warm build" "$W/warmup/build.log" || { echo "recon-warm: the warm-up did not reach the server: $(head -1 "$W/warmup/build.log")"; rc=1; }
    echo "recon-warm: warm-up build exit $rc in $(( ($(date +%s%N) - t) / 1000000 )) ms"
    return $rc
}
save_fixture() { # args file: its still and calibration become the fixture, when they are not already
    local a=() x i=0 st="" cal="" env=lab
    mapfile -t a < "$1"
    while [ $i -lt ${#a[@]} ]; do case ${a[$i]} in --recording) st=${a[$((i+1))]} ;; --calib) cal=${a[$((i+1))]} ;; --environment) env=${a[$((i+1))]} ;; esac; i=$(( i + 1 )); done
    [ -d "$st" ] && [ -f "$cal" ] || return 0
    [ "$(cat "$F/source" 2> /dev/null)" = "$st $cal" ] && return 0
    mkdir -p "$F"; find "$F" -type f -delete; find "$F" -mindepth 1 -depth -type d -empty -delete
    cp -r "$st" "$F/" && cp "$cal" "$F/calib.json" || return 0
    printf "%s\n" --recording "$F/$(basename "$st")" --calib "$F/calib.json" --environment "$env" > "$F/rescan.args"
    echo "$st $cal" > "$F/source"
}
warmups() {
    local i=0 f
    until python -c "import sys; from teleop_recon import warm; sys.exit(0 if warm.status(timeout=2.0) else 1)" 2> /dev/null; do
        kill -0 $p 2> /dev/null || return; sleep 0.2; done
    touch "$W/.warmup-since"
    f=$(ls -t "$RUNS"/20*Z-*/rescan.args 2> /dev/null | head -1)
    if [ -n "$f" ] && warmup "$f" "session start, the last run"; then save_fixture "$f"
    elif [ -f "$F/rescan.args" ]; then warmup "$F/rescan.args" "session start, the fixture"
    else echo "recon-warm: no warm-up inputs (no run with rescan.args, no fixture): the first build compiles"; fi
    while kill -0 $p 2> /dev/null; do   # after each full scan
        f=$(find "$RUNS" -maxdepth 3 -path "*Z-scan/out/scan.tscan" -newer "$W/.warmup-since" 2> /dev/null | sort | tail -1)
        if [ -n "$f" ]; then touch "$W/.warmup-since"; f=$(dirname "$(dirname "$f")")/rescan.args
            [ -f "$f" ] && warmup "$f" "after a full scan" && save_fixture "$f"; fi
        sleep 2
    done
}
if [ "$WARMUP" = on ]; then warmups & wu=$!; fi
wait $p; rc=$?
pkill -P $c 2> /dev/null; kill $c 2> /dev/null
if [ -n "${wu:-}" ]; then pkill -P $wu 2> /dev/null; kill $wu 2> /dev/null; fi
exit $rc'

# The code (the same paths and exclusions as recon-run.sh's gpu_prep_bg, so the fingerprints match), its length first,
# then this script's stdin: Enter or its end stops the server.
tgz=$(mktemp /tmp/recon-warm.XXXXXX.tgz)
trap 'rm -f "$tgz"' EXIT
tar -C "$REPO" --exclude=__pycache__ --exclude=.venv --exclude=.pytest_cache --warning=no-file-changed \
    --transform 's,^\(robot\|core\)/,code/\1/,' -czf "$tgz" robot/recon/teleop_recon robot/jetrover/urdf core/RobotProfiles/jetrover.json
[ $? -le 1 ] || exit 1   # 1: a file changed as we read it (__pycache__, excluded)
echo "recon-warm: the session server on $GPU:$W/warm.sock (idle exit $IDLE s, $WORKERS fit workers, warm-up $WARMUP); Enter stops it"
{ stat -c %s "$tgz"; cat "$tgz"; if [ -t 0 ]; then read -r _ || true; else cat > /dev/null; fi; } \
    | ssh -o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=30 "$GPU" "W=$(q "$W") GENV=$(q "$GENV") IDLE=$(q "$IDLE") WORKERS=$(q "$WORKERS") WARMUP=$(q "$WARMUP") NEED=$NEED WAIT_S=$WAIT_S bash -c $(q "$SH")"
rc=$?
echo "recon-warm: stopped (exit $rc)"
exit $rc
