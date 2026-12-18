#!/usr/bin/env bash
# The scan build's session warm server on the GPU machine (docs/recon-scan-delivery.md section 8), run by just
# recon-warm and by just recon-serve: copies this checkout's build code to $RECON_GPU_RUNS/warm/code there and runs
# `python -m teleop_recon warm serve` on $RECON_GPU_RUNS/warm/warm.sock in the foreground of an attached ssh. Each
# recon-run.sh run whose code is the same (the server's fingerprint) sends its build there, warm: measured 2026-12-17 on
# the 12-15 still, 21-22 s against 39.6 s cold. Runs started from other code build with their own server, as without
# this one.
#
#   recon-warm.sh [idle_exit_s]   stops at Enter, at the end of its stdin (just recon-serve holds it open), after
#                                 idle_exit_s seconds without a build (default 1800), or when the ssh drops
#
# The server holds GPU memory while idle (about 2 GB) and waits for RECON_GPU_MIN_FREE_MIB (10000, counting its own)
# before each build, as the cold build does. Environment: GPU_HOST, RECON_GPU_RUNS, RECON_GPU_ENV, as recon-run.sh's.
# Exit: the server's (0 stopped, 3 another server already answers on the socket, 9 no build environment), 2 usage.
set -uo pipefail
IDLE=${1:-1800}
case "$IDLE" in ""|*[!0-9]*) echo "usage: recon-warm.sh [idle_exit_s]" >&2; exit 2 ;; esac
REPO=$(cd "$(dirname "$0")/../.." && pwd)
GPU=${GPU_HOST:-andrei@10.188.58.168}
W=${RECON_GPU_RUNS:-analysis/recon-runs}/warm
GENV=${RECON_GPU_ENV:-}; GENV=${GENV#\~/}
[ -f "$REPO/robot/recon/teleop_recon/warm.py" ] || { echo "recon-warm: this checkout has no teleop_recon/warm.py" >&2; exit 2; }
q() { printf '%q' "$1"; }

# Old code goes first (a stale file would change the fingerprint): find -delete inside the server's own folder.
SH='abs() { case $1 in /*) printf %s "$1" ;; "~"|"~/"*) printf %s "$HOME${1#\~}" ;; *) printf %s "$HOME/$1" ;; esac; }
W=$(abs "$W"); mkdir -p "$W/code"
if [ -S "$W/warm.sock" ] && fuser "$W/warm.sock" > /dev/null 2>&1; then
    echo "recon-warm: a server already runs on $W/warm.sock"; cat > /dev/null; exit 3; fi
find "$W/code" -type f -delete
IFS= read -r n; head -c "$n" | tar -C "$W" -xzf - || exit 1
if [ -n "$GENV" ]; then source "$GENV" || exit 9; elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate;
else echo "error: no build environment on the GPU machine: just recon-setup gpu (or RECON_GPU_ENV=<file to source>)" >&2; exit 9; fi
cd "$W/code/robot/recon"
PYTHONUNBUFFERED=1 PYTHONPATH=$PWD python -m teleop_recon warm serve --sock "$W/warm.sock" --idle-exit-s "$IDLE" < /dev/null & p=$!
{ cat; kill $p; } 0<&0 > /dev/null 2>&1 & c=$!   # 0<&0: a background job otherwise reads /dev/null
wait $p; rc=$?
pkill -P $c 2> /dev/null; kill $c 2> /dev/null
exit $rc'

# The code (the same paths and exclusions as recon-run.sh's gpu_prep_bg, so the fingerprints match), its length first,
# then this script's stdin: Enter or its end stops the server.
tgz=$(mktemp /tmp/recon-warm.XXXXXX.tgz)
trap 'rm -f "$tgz"' EXIT
tar -C "$REPO" --exclude=__pycache__ --exclude=.venv --exclude=.pytest_cache --warning=no-file-changed \
    --transform 's,^\(robot\|core\)/,code/\1/,' -czf "$tgz" robot/recon/teleop_recon robot/jetrover/urdf core/RobotProfiles/jetrover.json
[ $? -le 1 ] || exit 1   # 1: a file changed as we read it (__pycache__, excluded)
echo "recon-warm: the session server on $GPU:$W/warm.sock (idle exit $IDLE s); Enter stops it"
{ stat -c %s "$tgz"; cat "$tgz"; if [ -t 0 ]; then read -r _ || true; else cat > /dev/null; fi; } \
    | ssh -o BatchMode=yes -o ConnectTimeout=15 -o ServerAliveInterval=30 "$GPU" "W=$(q "$W") GENV=$(q "$GENV") IDLE=$(q "$IDLE") bash -c $(q "$SH")"
rc=$?
echo "recon-warm: stopped (exit $rc)"
exit $rc
