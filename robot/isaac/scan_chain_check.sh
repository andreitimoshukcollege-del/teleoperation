#!/usr/bin/env bash
# The whole chain of a scanned table without a headset (docs/adr/0041): scan_host.sh starts the Isaac bridge and RobotHost on the scan,
# as just isaac-scan-host does, and Teleop.Eval's scan-probe does to them over the network what the headset does: reads the world, fetches the
# scan, moves a thing by hand, pushes one with joint commands, asks for RESET with the finger there and on the way back. Run it on the machine that has
# Isaac Sim (just isaac-scan-check does). The last line is PASS or FAIL; it fails, with a non-zero exit, when anything is missing.
#
#   scan_chain_check.sh <scan.tscan> <empty folder> [port base, default 6300]
#
# The folder keeps the logs, the plan, the table of figures (probe.txt) and the recorded session.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); repo=$(cd "$here/../.." && pwd)
[ $# -ge 2 ] && [ $# -le 3 ] || { sed -n 7p "${BASH_SOURCE[0]}" | sed 's/^# *//' >&2; exit 64; }
scan=$(realpath "$1"); mkdir -p "$2"; out=$(cd "$2" && pwd); base=${3:-6300}
fail() { echo "FAIL: $*"; exit 1; }
[ -z "$(ls -A "$out")" ] || fail "$out is not empty"
host() { "$here/scan_host.sh" "$@" --folder "$out/host"; }

(cd "$here" && "$HOME/isaacsim/venv/bin/python" scan_chain_plan.py "$scan" "$out/plan.json") || fail "no plan for the push"
dotnet build -c Release -v q -nologo "$repo/core/Teleop.Eval/Teleop.Eval.csproj" -o "$out/eval" > "$out/eval-build.log" 2>&1 \
    || { tail -20 "$out/eval-build.log"; fail "Teleop.Eval does not build"; }
trap 'host stop || true' EXIT
host start "$scan" --sessions "$out/sessions" --build "$out/robothost" --port-base "$base" || fail "the start (above)"
# A second start must be refused, not end in two hosts at one arm.
if host start "$scan" --sessions "$out/sessions" --build "$out/robothost" --port-base "$base" > "$out/second-start.log" 2>&1; then fail "a second start was not refused"; fi
grep -q "already running" "$out/second-start.log" || fail "the second start was refused for another reason: $(tail -1 "$out/second-start.log")"
probe=0
dotnet "$out/eval/Teleop.Eval.dll" scan-probe --remote-host 127.0.0.1 --joint-port $((base + 2)) --scan-port $((base + 6)) --scan "$scan" --plan "$out/plan.json" \
    --profile "$repo/core/RobotProfiles/jetrover.json" \
    2>&1 | tee "$out/probe.txt" || probe=1
trap - EXIT
host stop || fail "the stop (above)"
[ -z "$(ss -H -uln | awk '{print $4}' | grep -E ":($base|$((base + 2))|$((base + 5))|$((base + 6))|$((base + 10)))\$" || true)" ] || fail "a port is still taken after the stop"

# What was recorded: the scan itself, whole, and the finger at the pushed thing.
"$HOME/isaacsim/venv/bin/python" - "$out" "$scan" <<'PY' || probe=1
import glob, hashlib, os, re, sys
out, scan = sys.argv[1:]
taken = re.search(r"taken: push .*\(id (\d+)\)", open(f"{out}/probe.txt").read())
target = taken and taken[1]
sessions = [d for d in glob.glob(f"{out}/sessions/*/") if os.path.isfile(d + "files.sha256")]
sha = lambda p: hashlib.sha256(open(p, "rb").read()).hexdigest() if os.path.isfile(p) else None
same = any(sha(d + "world.tscan") == sha(scan) for d in sessions)
touches = 0
for d in sessions:
    for path in glob.glob(d + "*"):
        if os.path.isfile(path) and not path.endswith(".tscan"):
            for line in open(path, errors="replace"):
                if line.startswith("WC|"):
                    touches += any(c.split(":")[2] == str(target) for c in line.rstrip().split("|")[3].split(";") if c)
print(f"recorded: {len(sessions)} complete session(s), the scan in it {'the same' if same else 'MISSING'}; {touches} times the arm at the pushed thing")
sys.exit(0 if same and touches else 1)
PY
[ "$probe" = 0 ] || fail "see the table above"
echo "PASS"
