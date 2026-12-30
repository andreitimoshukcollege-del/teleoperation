#!/usr/bin/env bash
# The whole chain of a scanned table without a headset (docs/adr/0041): scan_host.sh starts the Isaac bridge and RobotHost on the scan,
# as just isaac-scan-host does, and Teleop.Eval's scan-probe does to them over the network what the headset does: reads the world, fetches the
# scan, moves a thing by hand, pushes one with the operator's own hand path (Teleop.Eval's OperatorHand), asks for RESET with the finger there and on
# the way back. Run it on the machine that has Isaac Sim (just isaac-scan-check does). The last line is PASS or FAIL; it fails, with a non-zero exit,
# when anything is missing. On a table where the plan finds nothing in a hand's reach it is NOTHING TO PUSH, exit 3: the rest passed, the push was not asked.
# EVERY_THING=1 in the environment: push every thing the plan reaches, with RESET between, and write what came of each to things.json (docs/metrics.md section 12).
#
#   scan_chain_check.sh <scan.tscan> <empty folder> [port base, default 6300]
#
# The folder keeps the logs, the plan, the table of figures (probe.txt) and the recorded session.
#
# With the live scan running beside it, what a person does there (scan_film.py, whose arguments these are): a push, a move by hand, both stay
# for 10 s, RESET to the table as best known, nothing set again. table.txt has a row for each, PASS or FAIL; the same exits.
#
#   scan_chain_check.sh --beside <folder of tables> <inputs.json> <empty folder> <the live scan's command> <table-a,table-b> [port base]
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); repo=$(cd "$here/../.." && pwd)
if [ "${1:-}" = --beside ]; then
    [ $# -ge 6 ] && [ $# -le 7 ] || { grep -m1 "^#   scan_chain_check.sh --beside" "${BASH_SOURCE[0]}" | sed 's/^# *//' >&2; exit 64; }
    exec "$HOME/isaacsim/venv/bin/python" "$here/scan_film.py" "$2" "$3" "$4" --live "$5" --tables "$6" --port-base "${7:-6300}" --calm 5 --check
fi
[ $# -ge 2 ] && [ $# -le 3 ] || { grep -m1 "^#   scan_chain_check.sh" "${BASH_SOURCE[0]}" | sed 's/^# *//' >&2; exit 64; }
scan=$(realpath "$1"); mkdir -p "$2"; out=$(cd "$2" && pwd); base=${3:-6300}
fail() { echo "FAIL: $*"; exit 1; }
[ -z "$(ls -A "$out")" ] || fail "$out is not empty"
host() { "$here/scan_host.sh" "$@" --folder "$out/host"; }

dotnet build -c Release -v q -nologo "$repo/core/Teleop.Eval/Teleop.Eval.csproj" -o "$out/eval" > "$out/eval-build.log" 2>&1 \
    || { tail -20 "$out/eval-build.log"; fail "Teleop.Eval does not build"; }
(cd "$here" && "$HOME/isaacsim/venv/bin/python" scan_chain_plan.py "$scan" "$out/plan.json" "$out/eval/Teleop.Eval.dll") 2>&1 | tee "$out/plan.txt" || fail "no plan for the push"
trap 'host stop || true' EXIT
host start "$scan" --sessions "$out/sessions" --build "$out/robothost" --port-base "$base" || fail "the start (above)"
# A second start must be refused, not end in two hosts at one arm.
if host start "$scan" --sessions "$out/sessions" --build "$out/robothost" --port-base "$base" > "$out/second-start.log" 2>&1; then fail "a second start was not refused"; fi
grep -q "already running" "$out/second-start.log" || fail "the second start was refused for another reason: $(tail -1 "$out/second-start.log")"
probe=0
dotnet "$out/eval/Teleop.Eval.dll" scan-probe --remote-host 127.0.0.1 --joint-port $((base + 2)) --scan-port $((base + 6)) --scan "$scan" --plan "$out/plan.json" \
    --profile "$repo/core/RobotProfiles/jetrover.json" ${EVERY_THING:+--every-thing "$out/things.json"} \
    2>&1 | tee "$out/probe.txt" || probe=${PIPESTATUS[0]}
trap - EXIT
host stop || fail "the stop (above)"
[ -z "$(ss -H -uln | awk '{print $4}' | grep -E ":($base|$((base + 2))|$((base + 5))|$((base + 6))|$((base + 10)))\$" || true)" ] || fail "a port is still taken after the stop"

# What was recorded: the scan itself, whole, and the finger at the pushed thing. RobotHost opens a session with the first joint command, so
# with nothing to push (3) there is none; one that is there must be right all the same.
"$HOME/isaacsim/venv/bin/python" - "$out" "$scan" "$probe" <<'PY' || probe=1
import glob, hashlib, os, re, sys
out, scan, probe = sys.argv[1:]
taken = re.search(r"taken: .*\(id (\d+)\)", open(f"{out}/probe.txt").read())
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
print("recorded: no session, as nothing was driven" if probe == "3" and not sessions else
      f"recorded: {len(sessions)} complete session(s), the scan in it {'the same' if same else 'MISSING'}; {touches} times the arm at the pushed thing")
sys.exit(0 if same and touches or probe == "3" and (same or not sessions) else 1)
PY
[ "$probe" != 3 ] || { echo "NOTHING TO PUSH: everything else passed"; exit 3; }
[ "$probe" = 0 ] || fail "see the table above"
echo "PASS"
