#!/usr/bin/env bash
# The depth-rate study on the robot (docs/adr/0040 amendment 5; the rescan swarm's study role): one still scene
# recorded in wfov_binned at each rate in turn through femto-record, with the Jetson watched meanwhile, so that the
# re-scan's depth rate, frames and stride can be chosen from measurements instead of the 5 fps still alone.
#
#   bash robot/femto/rate-study.sh <host> <confirm> [seconds] [rates] [label]
#
# `just femto-rate-study confirm=parked` is the way in. confirm must be the word `parked`: the arm parked (just
# robot-off, or held still out of the cameras' table view) and a still scene on the table, nobody walking behind it.
# Nothing moves: femto-record stops the two Femto Bolts' colour senders for each capture and starts them again.
#
# Per rate (default 5 15 30 5: the last 5 fps run is the scene-drift control) it
#   - starts a monitor over its own ssh session that writes, on the robot, to /tmp/femto-rate-study/<label>/:
#     tegrastats.log (if tegrastats exists; 1 s), top.log (every 2 s, the header and the 12 busiest processes),
#     free.log (every 5 s) and dmesg.log (dmesg -w, plus the last 200 lines from before the capture in
#     dmesg-before.log); each one under `timeout`, and all stopped by a stop file when the capture ends;
#   - records `seconds` (default 24) at that rate with `just femto-record <label> <seconds> <fps> 0 false wfov_binned`
#     (no IR; FEMTO_CLUSTER=false unless set, the cluster copy is printed to run later), its warm-up FEMTO_WARMUP_S
#     (default 8 here) so the device's temperature has settled;
#   - pulls the monitor files into the recording's monitor/ folder with tar, times that pull, and deletes the robot's
#     copies by explicit name.
# After the runs it times 64 MB over ssh from the robot (the link a still's copy crosses; rate-study-<stamp>.txt.link).
# Then it prints `rate_study_analysis.py summary` over the recordings (drops, index gaps, CPU, temperatures, kernel
# messages) and writes recordings/depth/rate-study-<stamp>.txt naming them, for the accuracy analysis on the GPU
# machine (`rate_study_analysis.py analyse`, in the recon environment).
#
# Size: two cameras, depth ~132 KB + colour ~100 KB per frame each: ~11 MB/s at 30 fps, 24 s -> ~270 MB; the four
# runs together ~500 MB. femto-record refuses a run that would leave under 3.5 GB free on the robot.
set -euo pipefail

host=${1:?host} confirm=${2:-} seconds=${3:-24} rates=${4:-"5 15 30 5"} label=${5:-rs}
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)

if [ "$confirm" != parked ]; then
    echo "error: refusing without confirm=parked: park the arm (just robot-off) or hold it still out of the table view," >&2
    echo "       put a still scene on the table and keep people out of the cameras' view, then run" >&2
    echo "       just femto-rate-study confirm=parked" >&2
    exit 2
fi
case "$label" in *[!A-Za-z0-9_]*|"") echo "error: label must be letters, digits or _ (got '$label')" >&2; exit 2 ;; esac
case "$seconds" in *[!0-9]*|"") echo "error: seconds is a whole number" >&2; exit 2 ;; esac
for f in $rates; do case "$f" in 5|15|25|30) ;; *) echo "error: wfov_binned rates are 5, 15, 25 or 30 (got '$f')" >&2; exit 2 ;; esac; done

ssh_opts=(-o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15)
r="jetson@$host"
stamp=$(date -u +%Y%m%dT%H%M%SZ)
warmup=${FEMTO_WARMUP_S:-8}
export FEMTO_WARMUP_S=$warmup FEMTO_CLUSTER=${FEMTO_CLUSTER:-false}
cd "$repo"
list="recordings/depth/rate-study-$stamp.txt"
mkdir -p recordings/depth
: > "$list"
limit=$((seconds + warmup + 240))    # the monitor's hard limit, should the stop file never come

# The monitor (rate-study-monitor.sh) runs on the robot in the foreground of its own ssh session: it ends when the
# stop file appears or at its time limit, and with the session.

i=0
for f in $rates; do
    i=$((i + 1))
    lab="${label}${stamp:2:6}${stamp:9:4}-$i-f$(printf %02d "$f")"
    rdir="/tmp/femto-rate-study/$lab"
    echo "=== run $i: $f fps, $seconds s (+${warmup} s warm-up), label $lab"
    ssh "${ssh_opts[@]}" "$r" "bash -s -- $rdir $limit" < "$here/rate-study-monitor.sh" &
    mon=$!
    sleep 3
    rc=0
    just femto-record "$lab" "$seconds" "$f" 0 false wfov_binned false "$host" || rc=$?
    ssh "${ssh_opts[@]}" "$r" "touch $rdir/stop" || true
    wait "$mon" || true
    d=$(ls -dt recordings/depth/*-"$lab" 2>/dev/null | head -1 || true)
    if [ -z "$d" ]; then
        echo "run $i ($f fps): no recording pulled (femto-record rc=$rc); the monitor's files stay on the robot in $rdir" >&2
        echo "$f MISSING $lab" >> "$list"
        continue
    fi
    mkdir -p "$d/monitor"
    t0=$(date +%s.%N)
    ssh "${ssh_opts[@]}" "$r" "tar -C $rdir -cf - ." | tar -xf - -C "$d/monitor"
    t1=$(date +%s.%N)
    echo "femto-record rc=$rc; monitor pulled in $(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }') s" > "$d/monitor/pull.txt"
    ssh "${ssh_opts[@]}" "$r" "cd $rdir && rm -f stop monitor.log tegrastats.log top.log top.raw free.log dmesg.log dmesg-before.log tegrastats.pid dmesg.pid top.pid free.pid && cd / && rmdir $rdir" || \
        echo "warning: could not clear $rdir on the robot" >&2
    echo "$f $d" >> "$list"
    [ "$i" -lt "$(echo $rates | wc -w)" ] && sleep 5
done

# The link a still crosses (robot -> this machine, over ssh as femtoctl's --tar pipe would): 64 MB of random bytes,
# timed. Sets the copy-time side of png_level and of N (~/work/rescan-swarm/defaults.md).
t0=$(date +%s.%N)
bytes=$(ssh "${ssh_opts[@]}" "$r" "head -c 67108864 /dev/urandom" | wc -c)
t1=$(date +%s.%N)
link=$(awk -v a="$t0" -v b="$t1" -v n="$bytes" 'BEGIN { s = b - a; printf "%d bytes in %.2f s = %.1f Mbit/s", n, s, n * 8 / s / 1e6 }')
echo "link robot -> here: $link" | tee -a "$list.link"

echo
echo "=== recordings: $list"
cat "$list"
echo
python3 "$here/rate_study_analysis.py" summary --list "$list" --json "${list%.txt}-summary.json" || true
echo
echo "Accuracy (GPU machine, recon environment): copy the recordings, then"
echo "  python robot/femto/rate_study_analysis.py analyse --list <list with GPU-side paths> --calib <calib.json> --code <recon dir> --out <dir>"
[ "$FEMTO_CLUSTER" = false ] && echo "Cluster copies (later): for each folder above, just _cluster-store <folder> real-cameras/depth"
exit 0
