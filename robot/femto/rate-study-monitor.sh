#!/usr/bin/env bash
# The robot side of rate-study.sh's monitor: sent over ssh (`bash -s -- <dir> <limit s>`), it logs tegrastats (if
# present), top, free and dmesg -w into <dir> until <dir>/stop appears or <limit s> pass, in the foreground of that ssh
# session. Read-only towards the robot: it starts loggers and stops exactly those.
set -u
d=$1 limit=$2
mkdir -p "$d"
(sudo -n dmesg --time-format iso 2>/dev/null || dmesg 2>/dev/null) | tail -200 > "$d/dmesg-before.log" || true
# Each logger is a `timeout` whose pid goes to a .pid file (the root ones through sudo), so the stop kills exactly
# these and nothing else running on the robot; timeout passes the TERM on to its command.
root() {  # root <name> <command...>: as root when sudo needs no password, else as jetson
    n=$1; shift
    if sudo -n true 2>/dev/null; then
        sudo -n sh -c "echo \$\$ > \"$d/$n.pid\"; exec timeout $limit \"\$@\"" sh "$@" > "$d/$n.log" 2>&1 &
    else
        sh -c "echo \$\$ > \"$d/$n.pid\"; exec timeout $limit \"\$@\"" sh "$@" > "$d/$n.log" 2>&1 &
    fi
}
ts=$(command -v tegrastats || ls /usr/bin/tegrastats 2>/dev/null || true)
if [ -n "$ts" ]; then root tegrastats "$ts" --interval 1000; else echo "tegrastats: not found" > "$d/tegrastats.log"; fi
# ISO stamps (util-linux >= 2.30) let the summary keep only this run's lines; without them every line counts.
if dmesg --time-format iso > /dev/null 2>&1 || sudo -n dmesg --time-format iso > /dev/null 2>&1; then
    root dmesg dmesg -w --time-format iso
else
    root dmesg dmesg -w
fi
timeout "$limit" top -b -d 2 > "$d/top.raw" 2>&1 &
echo $! > "$d/top.pid"
timeout "$limit" sh -c "while :; do date -u +%Y-%m-%dT%H:%M:%SZ; free -m; sleep 5; done" > "$d/free.log" 2>&1 &
echo $! > "$d/free.pid"
echo "monitor started $(date -u +%Y-%m-%dT%H:%M:%SZ), tegrastats: ${ts:-none}" > "$d/monitor.log"
end=$(( $(date +%s) + limit ))
while [ ! -e "$d/stop" ] && [ "$(date +%s)" -lt "$end" ]; do sleep 1; done
sleep 1
for n in tegrastats dmesg top free; do
    [ -s "$d/$n.pid" ] || continue
    p=$(cat "$d/$n.pid")
    kill "$p" 2>/dev/null || sudo -n kill "$p" 2>/dev/null || true
done
wait 2>/dev/null
# top: per sample, the header and the 12 busiest processes
awk "/^top -/ { n = 0 } { if (n++ < 19) print }" "$d/top.raw" > "$d/top.log" && rm -f "$d/top.raw"
echo "monitor stopped $(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "$d/monitor.log"
