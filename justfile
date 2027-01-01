# Teleop Research Platform -- convenience commands.
# Install `just`: https://github.com/casey/just
# `just` with no arguments lists everything below.

default:
    @just --list

# ---- core/ (dotnet: algorithms, unit tests, sweep) ----

# Unit + allocation tests for Teleop.Core
[group('checks')]
core-test:
    cd core && dotnet test

# Replay the golden .tlog twice, assert identical (determinism gate)
[group('checks')]
core-verify:
    cd core && dotnet run --project Teleop.Eval -- verify

# Invariant + registry-completeness check over the built assembly
[group('checks')]
core-audit:
    cd core && dotnet run --project Teleop.Eval -- audit

# Run all three core/ gates -- "Verify your work" in root CLAUDE.md
[group('checks')]
core-check: core-test core-verify core-audit

# HEAD, if GitHub has it; otherwise an error. The GPU machine checks out what GitHub has, so every recipe that runs a commit there starts with commit=$(just _pushed-commit)
_pushed-commit:
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(git rev-parse HEAD)
    git fetch -q origin
    [ -n "$(git branch -r --contains "$commit" 2>/dev/null)" ] || { echo "error: $commit is not on GitHub: push it first (the GPU machine runs what GitHub has)" >&2; exit 1; }
    echo "$commit"

# Compile Bridge/ against Core headlessly -- catches a Core API change silently breaking unity/. NOT a substitute for opening the editor; see unity/BridgeCheck/README.md
[group('checks')]
bridge-check:
    cd unity/BridgeCheck && dotnet build --nologo

# Copy core/testdata/traces/*.trace where Unity's Editor can read them (Application.persistentDataPath), for NetworkImpairmentController's trace mode. On device, `adb push` them to the same place instead.
[group('experiments')]
install-traces:
    #!/usr/bin/env bash
    set -euo pipefail
    # Deliberately a copy at the moment of use rather than a tracked duplicate under unity/:
    # core/testdata/traces/ is the one source, and a second committed copy would drift from it
    # silently. Re-run this after regenerating a trace with `Teleop.Eval gen-trace`.
    #
    # Editor persistentDataPath on Windows is %USERPROFILE%\AppData\LocalLow\<company>\<product>,
    # read here from ProjectSettings.asset rather than hardcoded so renaming the product in Unity
    # doesn't leave this recipe silently writing to a directory nothing reads.
    settings=unity/TeleopVR/ProjectSettings/ProjectSettings.asset
    company=$(grep -m1 'companyName:' "$settings" | sed 's/.*companyName: *//' | tr -d '\r')
    product=$(grep -m1 'productName:' "$settings" | sed 's/.*productName: *//' | tr -d '\r')
    dest="/mnt/c/Users/$(cmd.exe /c 'echo %USERNAME%' 2>/dev/null | tr -d '\r\n')/AppData/LocalLow/${company}/${product}"
    if [ ! -d "$dest" ]; then
        echo "Creating $dest (Unity has not run yet, or the product name changed)" >&2
        mkdir -p "$dest"
    fi
    count=0
    for f in core/testdata/traces/*.trace; do
        [ -e "$f" ] || { echo "No .trace files in core/testdata/traces/" >&2; exit 1; }
        cp "$f" "$dest/"
        echo "installed $(basename "$f") -> $dest"
        count=$((count + 1))
    done
    echo "$count trace(s) installed."

# ---- unity/ headless runs (docs/adr/0016: TeleopVR = Quest on 2022.3, TeleopXR = Galaxy XR on 6.6) ----

# Internal: run one Unity project's editor headless with -executeMethod; picks the editor version the project pins, refuses while that project is open in an editor, prints the log's verdict lines. graphics=true keeps the GPU (baking, screenshots)
_unity-batch project method extra="" graphics="false":
    #!/usr/bin/env bash
    set -euo pipefail
    proj="unity/{{project}}"
    ver=$(sed -n 's/^m_EditorVersion: //p' "$proj/ProjectSettings/ProjectVersion.txt" | tr -d '\r')
    exe="/mnt/c/Program Files/Unity/Hub/Editor/$ver/Editor/Unity.exe"
    if [ ! -x "$exe" ]; then
        echo "error: $proj pins Unity $ver, which is not installed ($exe). Install it from Unity Hub." >&2
        exit 1
    fi
    winproj=$(wslpath -w "$proj")
    # An open editor holds the project lock and batch mode would fail on it, so check first. Match
    # on the command line: the asset-import workers of *another* project must not block this one.
    open=$(powershell.exe -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"name='Unity.exe'\" | Where-Object { \$_.CommandLine -like '*{{project}}*' -and \$_.CommandLine -notlike '*AssetImportWorker*' } | Measure-Object | Select-Object -ExpandProperty Count" | tr -d '\r')
    if [ "${open:-0}" != "0" ]; then
        echo "error: a Unity editor has $proj open. Close it first: batch mode needs the project lock." >&2
        exit 1
    fi
    tmp=$(wslpath -u "$(cmd.exe /c 'echo %TEMP%' 2>/dev/null | tr -d '\r\n')")/teleop-unity
    mkdir -p "$tmp"
    log="$tmp/{{project}}-$(date +%Y%m%d-%H%M%S).log"
    echo "Unity $ver, headless: {{project}} -> {{method}} (log: $log)" >&2
    set +e
    "$exe" -batchmode {{ if graphics == "true" { "" } else { "-nographics" } }} -quit -projectPath "$winproj" -executeMethod {{method}} \
        -logFile "$(wslpath -w "$log")" {{extra}}
    code=$?
    set -e
    grep -a -E '^\[(scene-check|xr-setup|xr-scene|fr3-scene|fr3-check|build|lab|recon-scene|recon)\]|error CS[0-9]+' "$log" | sed 's/\r$//' | tail -40 || true
    if [ "$code" -ne 0 ]; then
        echo "Unity exited $code. Full log: $log" >&2
    fi
    exit "$code"

# Headless check of unity/TeleopVR (Unity 2022.3): compiles, and every JetRover scene opens with no missing scripts and its Bridge wiring intact -- moves nothing; close that project's editor first
[group('quest (parked)')]
unity-check-vr:
    just _unity-batch TeleopVR Teleop.Editor.SceneIntegrityCheck.Run

# Configure unity/TeleopXR (Galaxy XR, Unity 6.6) from code: XRI/XR Hands samples, URP, Android player settings, OpenXR for Android and Direct Preview. Idempotent; the first run imports samples, so run it twice on a fresh clone. Close that project's editor first
[group('headset (Galaxy XR)')]
unity-setup-xr:
    just _unity-batch TeleopXR Teleop.XR.Editor.XrProjectSetup.Run

# Build unity/TeleopXR's Galaxy XR scene (JetRoverLabXR) from code: hands rig, arm, pinch-grab target, camera panel. Create-only; rebuild=true replaces it, discarding hand edits. Run unity-setup-xr first
[group('headset (Galaxy XR)')]
unity-scene-xr rebuild="false":
    just _unity-batch TeleopXR Teleop.XR.Editor.XrLabSceneBuilder.Run {{ if rebuild == "true" { "-teleopRebuildScene" } else { "" } }}

# Build the arm's collision model from the robot's CAD (docs/adr/0020) and write core/Teleop.RobotArm/Collision/JetRoverCollisionModel.g.cs: fits capsules to each link and boxes to the body, decides which joint-local pairs to skip, and validates (every surface sample covered, Core's frames match the Unity rig) before writing anything. Report and preview images go to %TEMP%\teleop-collision. Rerun whenever the CAD changes. Needs the lab built with the CAD; close TeleopXR's editor first
[group('headset (Galaxy XR)')]
robot-collision-model:
    just _unity-batch TeleopXR Teleop.XR.Editor.RobotCollisionExtractor.Run "" true

# Fit the simulated JetRover to the real one (docs/adr/0034 decision 6, J3; docs/metrics.md section 10): extracts the relay records (RO, RI, TQ) of real sessions in `sessions_dir`, sends them to the GPU machine, and there replays them headless into the bridge's own Isaac arm, scores the default drives, fits stiffness, damping, torque limits, a command delay and a speed scale on the `fit` sessions, and scores the fitted drives on all of them, held-out ones apart. Detached: watch with just jetrover-sim-fit-status. Touches no robot; the Isaac host may keep running. `start` begins the search from other parameters than the bridge's defaults (its flags, e.g. "--stiffness 42 --speed-scale 1.0"), keeping its own result file; `rounds` lengthens it
[group('isaac')]
jetrover-sim-fit sessions_dir="recordings/jetrover" fit="20261026T204223Z-drive-steps-2p5,20261026T204737Z-drive-steps-6,20261026T205353Z-drive-wp-2p5,20261026T210007Z-drive-wp-5" heldout="20261026T210625Z-drive-wp-sched,20261025T200935Z-teleop-2p5,20261025T202026Z-teleop-2p5,20261027T224623Z-auto,20261027T225507Z-auto" fit_seconds="90" rounds="2" start="":
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    # `start`: where the search begins instead of the bridge's defaults, as the bridge's own flags, e.g.
    # "--stiffness 42 --damping 4.2 --speed-scale 1.0" (also --effort-scale, --driver-gate, --replay-cycles).
    case "{{start}}" in *[!A-Za-z0-9.\ -]*) echo "error: start takes only the bridge's flags and numbers, got '{{start}}'" >&2; exit 1 ;; esac
    tmp=$(mktemp -d)
    (cd robot/isaac && python3 - "{{sessions_dir}}" "{{fit}}" "{{heldout}}" > "$tmp/sessions.json") <<'PY'
    import json, os, sys
    from teleop_isaac import simfit
    root, fit, held = sys.argv[1], sys.argv[2].split(","), sys.argv[3].split(",")
    root = root if os.path.isabs(root) else os.path.join("../..", root)
    out = {g: [simfit.extract_session(os.path.join(root, n)) for n in names if n] for g, names in (("fit", fit), ("heldout", held))}
    json.dump(out, sys.stdout)
    PY
    echo "[sim-fit] $(du -h "$tmp/sessions.json" | cut -f1) of relay records from $(echo "{{fit}},{{heldout}}" | tr ',' '\n' | grep -c .) sessions"
    ssh -o BatchMode=yes {{gpu_host}} 'mkdir -p ~/analysis/simfit && cat > ~/analysis/simfit/sessions.json' < "$tmp/sessions.json"
    rm -rf "$tmp"
    # ssh joins its arguments into one remote command line: `start` (checked above: no quotes) is quoted for that shell.
    ssh -o BatchMode=yes {{gpu_host}} "COMMIT=$commit START='{{start}}' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/simfit
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT"
    out=$HOME/analysis/simfit/result-${COMMIT:0:7}.json; log=$HOME/analysis/simfit/fit.log
    # A run with a `start` keeps its own result: two runs at one commit must not overwrite each other.
    if [ -n "$START" ]; then out=$HOME/analysis/simfit/result-${COMMIT:0:7}-$(date +%Y%m%dT%H%M%S).json; fi
    cd robot/isaac
    # Its own module name: isaac-stop and the hosts match teleop_isaac.(bridge|jetrover_bridge), and must not stop the fit.
    pgrep -u "$USER" -f "teleop_isaac[.]simfit_run" > /dev/null && { echo "error: a fit of ours is already running on $(hostname): just jetrover-sim-fit-status" >&2; exit 1; }
    nohup "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.simfit_run "$HOME/analysis/simfit/sessions.json" \
        --fit-seconds {{fit_seconds}} --fit-rounds {{rounds}} --out "$out" $START > "$log" 2>&1 < /dev/null &
    echo "[sim-fit] running on $(hostname) at ${COMMIT:0:7} (pid $!): log $log, result $out"
    REMOTE

# How the sim-against-real fit on the GPU machine is doing (just jetrover-sim-fit): its log's scores and fit steps, and the result once written
[group('isaac')]
jetrover-sim-fit-status:
    ssh -o BatchMode=yes {{gpu_host}} 'grep -E "\[sim-fit\]|\[fit\]|Traceback|Error" ~/analysis/simfit/fit.log | tail -40; ls -t ~/analysis/simfit/result-*.json 2>/dev/null | head -1'

# Write the JetRover's look for Isaac (docs/adr/0034 amendment 6): the lab twin's CAD as one OBJ per URDF link and colour in robot/jetrover/urdf/meshes/, decimated, with visuals.json; then rewrite the URDF with TELEOP_WRITE_GOLDEN=1 (just jetrover-urdf). Close TeleopXR's editor first
[group('isaac')]
jetrover-visuals:
    just _unity-batch TeleopXR Teleop.XR.Editor.JetRoverVisualExport.Run "" true

# Rebuild unity/TeleopXR's lab (night-shift room, JetRover twin, camera display, lighting), bake the lighting, and render preview screenshots to the Windows temp folder; prints the contact sheet's path. bake=false skips the multi-minute bake. Close that project's editor first
[group('headset (Galaxy XR)')]
unity-lab-xr bake="true":
    just _unity-batch TeleopXR Teleop.XR.Editor.LabDressing.Run "-labCapture {{ if bake == "true" { "-labBake" } else { "" } }}" true

# Relay the headset to Isaac's RobotHost on the GPU machine from this PC (Teleop.Eval udp-relay), for a headset on this PC's Wi-Fi without the lab VPN: the joint port, the Cartesian port, the scan port and the three camera feeds (6000, 6002, 6003, 6006, 6008, 6009) on this PC go to the same ports there. Then `just push-galaxy-config <this PC's Wi-Fi address> true false` (with `sim` at the end for a scanned table) and restart the app. Needs inbound UDP on those ports allowed once (just isaac-relay-firewall). Enter stops it. It adds this PC's hop to the delay: nothing measured through it is a lab-network figure
[group('isaac')]
isaac-relay upstream=gpu_host ports="6000,6002,6003,6006,6008,6009":
    #!/usr/bin/env bash
    set -euo pipefail
    up="{{upstream}}"; up="${up#*@}"
    wifi=$(ipconfig.exe 2>/dev/null | tr -d '\r' | awk '/Wireless LAN adapter Wi-Fi:/{w=1} w&&/IPv4 Address/{print $NF; exit}')
    # The relay cannot tell what runs behind it, so it names both apps: without `sim` the robot's app is changed.
    echo "[isaac-relay] this PC's Wi-Fi address: ${wifi:-unknown}. Headset, one of these two:"
    echo "[isaac-relay]   robot's app:               just push-galaxy-config ${wifi:-<address>} true false"
    echo "[isaac-relay]   sim app (a scanned table): just push-galaxy-config ${wifi:-<address>} true false sim"
    # Its own build folder: a running relay holds its DLLs, and must not block core-check rebuilding Teleop.Eval's.
    cd core && dotnet build Teleop.Eval -c Release -v q -nologo -o ../build/relay > /dev/null && dotnet ../build/relay/Teleop.Eval.dll udp-relay --upstream "$up" --ports {{ports}}

# Print the one admin PowerShell command that lets the Isaac relay's ports in through Windows Firewall (Windows blocks unsolicited inbound UDP on a Public network such as home Wi-Fi). Run it once in an elevated PowerShell; nothing here changes the firewall itself
[group('isaac')]
isaac-relay-firewall ports="6000,6002,6003,6006,6008,6009":
    @echo 'In an admin PowerShell, once:'
    @echo '  New-NetFirewallRule -DisplayName "Teleop Isaac relay (UDP in)" -Direction Inbound -Protocol UDP -LocalPort {{ports}} -Action Allow -Profile Any'

# Give unity/TeleopXR's JetRover scene the Isaac world (docs/adr/0034 J6) from Resources/jetrover_scene.json, a copy of core/Scenes/jetrover-bench.json: the world twin at the arm's base, NEW LAYOUT and the RECORD buttons on the bench's right wing, the hand pointer (robot off: a pinch clicks buttons, drags objects, moves displays), the scene scan's empty root and its SCAN switch (the app loads the scan just push-galaxy-scene puts on the headset), and the third-person feeds 6008/6009 on two more displays, all three displays floating. Replaces only its own roots; the hand-edited scene is otherwise left alone. Run it after the scene file changes, then just unity-check-xr. Close that project's editor first
[group('headset (Galaxy XR)')]
unity-world-jetrover-xr:
    just _unity-batch TeleopXR Teleop.XR.Editor.XrJetRoverWorldSetup.Run

# Load a headset scan file (docs/recon-scan-format.md) into unity/TeleopXR's JetRover scene the way the app does (ReconSceneBridge) and render it: first every state of the scene card and its buttons (states/: a new place, the first scan, building, receiving, the first scan fading in, the scene, scene changed, a re-scan, a calibration warning, the new scan crossfading in over old (the scan before it; the same file when old is not given) with its notice, failed, auto, hidden, no link; each from the operator's eye, the card close up, and an overview for the scenes; states.txt says which is which), then five views of the scan: the operator's default view, closer over the table, an overview, the SCAN switch and the console. Checks the scan's frame: fails unless Teleop.RobotArm's FK puts the gripper within 10 mm and 1 deg of the scan's own check points with its joint offsets. The arm is posed at the first check point's reading, with a magenta sphere where the scan puts the wrist pivot for it. Also times the operator's view at 2048x2048 with the scan shown and hidden (timing.txt: this PC's GPU, an editor stand-in for recon_render_ms, not the headset's). PNGs and timing.txt go to the Windows temp folder (teleop-recon\<time>\) and, when out is given, are copied there. With `moved` (docs/adr/0041; a JSON: {"arm": [yaw, shoulder, elbow, wrist, roll in rad, gripper 0 to 1], "parts": [{"name", "position": [x,y,z], "rotation": [w,x,y,z]}]}, each pose the part's bounding-box middle in base_link) it skips all that and plays a simulation that has those parts there through the app's own code (a world status with the file's sha256 and world frames, ScanWorldTwin, the card's SIMULATION label): five views, 09-by-hand (a ray from the eye drags a thing 15 cm: its see-through copy), 06-stopped once the frames have ended, and the label close up at the headset's pixel density (07, 08). It fails unless every part stands where the frames have it, another file's simulation moves nothing, the label says the right words and is seen, and each moved part alone keeps its hatching, is whole outside the bench volume and faint at a control, and unless by hand a fixed part cannot be taken, the copy is where the ray has it, the thing stays, and letting go asks for one move. It also checks the simulated copy beside the robot (section 8 there) with two scripted hosts, one line `beside: row ...: PASS` or `FAIL` for each of six situations and pictures 20-beside-*. Nothing is saved to the scene. Close that project's editor first
[group('headset (Galaxy XR)')]
unity-preview-recon-xr file out="" old="" moved="":
    #!/usr/bin/env bash
    set -euo pipefail
    src="{{file}}"; src="${src#file=}"; src="${src/#\~/$HOME}"
    old="{{old}}"; old="${old#old=}"; old="${old/#\~/$HOME}"
    moved="{{moved}}"; moved="${moved#moved=}"; moved="${moved/#\~/$HOME}"
    [ -z "$moved" ] || [ -f "$moved" ] || { echo "error: $moved not found" >&2; exit 1; }
    for f in "$src" ${old:+"$old"}; do
        [ -f "$f" ] || { echo "error: $f not found" >&2; exit 1; }
        [ "$(head -c 4 "$f")" = TSCN ] || { echo "error: $f is not a headset scan file (no TSCN magic; convert a v0 export with python3 -m teleop_recon.scan_file convert)" >&2; exit 1; }
    done
    tmp=$(wslpath -u "$(cmd.exe /c 'echo %TEMP%' 2>/dev/null | tr -d '\r\n')")/teleop-recon/$(date +%Y%m%d-%H%M%S)
    mkdir -p "$tmp"
    # Unity is a Windows program: give it a copy on the Windows side, not a WSL path.
    cp "$src" "$tmp/scan.tscan"
    args="-teleopReconFile $(wslpath -m "$tmp/scan.tscan") -teleopPreviewDir $(wslpath -m "$tmp")"
    if [ -n "$old" ]; then cp "$old" "$tmp/old.tscan"; args="$args -teleopReconOldFile $(wslpath -m "$tmp/old.tscan")"; fi
    if [ -n "$moved" ]; then cp "$moved" "$tmp/moved.json"; args="$args -teleopReconMovedFile $(wslpath -m "$tmp/moved.json")"; fi
    # A check that fails has drawn its pictures all the same: hand them over, then fail.
    code=0; just _unity-batch TeleopXR Teleop.XR.Editor.XrReconSceneSetup.Preview "$args" true || code=$?
    rm -f "$tmp/scan.tscan" "$tmp/old.tscan" "$tmp/moved.json"
    out="{{out}}"; out="${out#out=}"; out="${out/#\~/$HOME}"
    if [ -n "$out" ]; then mkdir -p "$out"; cp -r "$tmp"/. "$out"/; echo "previews: $out"; else echo "previews: $tmp"; fi
    exit "$code"

# Play a recorded session of the scan as a simulation (its robothost.jlog and corrections.jsonl) through the headset's own classes and draw it from the operator's eye: one 1280x720 picture every 1/fps s, <out>/00000.jpg on; from/to are seconds of the session. robot=<session folder>: the session is the simulated copy's beside that robot (docs/adr/0041 section 8), whose arm is drawn faintly; robot_scan=<scan>: the robot's own table is drawn too, <out>/robot/00000.jpg on
[group('headset (Galaxy XR)')]
unity-film-recon-xr scan session out fps="15" from="0" to="100000" robot="" robot_scan="":
    #!/usr/bin/env bash
    set -euo pipefail
    tmp=$(wslpath -u "$(cmd.exe /c 'echo %TEMP%' 2>/dev/null | tr -d '\r\n')")/teleop-recon/film-$(date +%Y%m%d-%H%M%S)
    mkdir -p "$tmp" "{{out}}"
    cp "{{scan}}" "$tmp/scan.tscan"
    python3 robot/isaac/scan_film_input.py "{{session}}" "$tmp/film.json" "{{from}}" "{{to}}" {{ if robot == "" { "" } else { quote(robot) } }}
    args=""
    if [ -n "{{robot_scan}}" ]; then cp "{{robot_scan}}" "$tmp/robot.tscan"; args="-teleopFilmRobotScan $(wslpath -m "$tmp/robot.tscan")"; fi
    code=0; just _unity-batch TeleopXR Teleop.XR.Editor.XrReconSceneSetup.Film "-teleopReconFile $(wslpath -m "$tmp/scan.tscan") -teleopFilmFile $(wslpath -m "$tmp/film.json") -teleopPreviewDir $(wslpath -m "$tmp/pictures") -teleopFilmFps {{fps}} $args" true || code=$?
    [ ! -d "$tmp/pictures" ] || cp "$tmp"/pictures/*.jpg "$tmp"/pictures/*.jsonl "{{out}}"/
    [ ! -d "$tmp/pictures/robot" ] || { mkdir -p "{{out}}/robot"; cp "$tmp"/pictures/robot/*.jpg "$tmp"/pictures/robot/*.jsonl "{{out}}/robot"/; }
    find "$tmp" -delete
    exit "$code"

# Headless check of unity/TeleopXR's scene: no missing scripts, Bridge wiring intact, pinch-grab settings safe for a real arm (no pull-to-hand, no snap, no smoothing, no throw), hands only
[group('headset (Galaxy XR)')]
unity-check-xr:
    just _unity-batch TeleopXR Teleop.XR.Editor.XrSceneCheck.Run

# Build the Galaxy XR app for the real JetRover (unity/TeleopXR, Unity 6.6) after its scene check -> unity/TeleopXR/Builds/teleop-jetrover-robot.apk, "Teleop JetRover Robot" (app id com.teleop.jetroverxr, the one it always had). Close that project's editor first
[group('headset (Galaxy XR)')]
build-galaxy:
    just _unity-batch TeleopXR Teleop.XR.Editor.XrBuild.Run "-buildTarget Android"

# Build the Galaxy XR app for the Isaac JetRover (docs/adr/0034) -> unity/TeleopXR/Builds/teleop-jetrover-sim.apk, "Teleop JetRover Sim" (app id com.teleop.jetroverxr.sim): the same scene as build-galaxy, installed beside it, with discovery off so it never finds the real robot, and `host` as its address (default: the GPU machine's address on its other network, the one the headset shares; just push-galaxy-config <host> true false sim changes it without a rebuild). Close that project's editor first
[group('headset (Galaxy XR)')]
build-galaxy-sim host="auto":
    #!/usr/bin/env bash
    set -euo pipefail
    host="{{host}}"
    if [ "$host" = auto ]; then
        gpu="{{gpu_host}}"; gpu_ip="${gpu#*@}"
        # The GPU machine's addresses other than the one this PC reaches it by (the lab VPN) and docker's: its Wi-Fi.
        host=$(ssh -o ConnectTimeout=10 -o BatchMode=yes "$gpu" "ip -4 -o addr show scope global" | awk '{print $2, $4}' \
            | grep -v -E '^(docker|br-|veth|tailscale)' | cut -d' ' -f2 | cut -d/ -f1 | grep -v -x -F "$gpu_ip" | head -1 || true)
        [ -n "$host" ] || { echo "error: could not find the GPU machine's other address; pass it: just build-galaxy-sim <address>" >&2; exit 1; }
        echo "sim app: the Isaac JetRover at $host (the GPU machine)"
    fi
    case "$host" in *[!A-Za-z0-9.:-]*) echo "error: host must be an address, got '$host'" >&2; exit 1 ;; esac
    # The build rewrites the Bridge's connection default for itself and puts it back; if Unity dies before it can, this does.
    res=unity/Teleop.Bridge/Runtime/Resources/jetrover_connection.json
    keep=$(mktemp); cp "$res" "$keep"
    trap 'cmp -s "$keep" "$res" || { cp "$keep" "$res"; echo "restored $res" >&2; }; rm -f "$keep"' EXIT
    just _unity-batch TeleopXR Teleop.XR.Editor.XrBuild.RunSim "-buildTarget Android -teleopRemoteHost $host"

# Build unity/TeleopXR's FR3 Duo scene (Fr3DuoXR, docs/adr/0029) from code: the JetRover's lab (room, camera display, status ring, baked lighting) around a deeper bench, the FR3 Duo at its back (the solid twin from Franka's visual meshes, commanded and measured ghosts), and the JetRover's controls where it has them (power and pause, the twin switches, the operator console with its network sliders, the added-delay slider) plus RECENTRE. Create-only; rebuild=true replaces it, discarding hand edits; bake=true (the default) bakes its lighting, about a minute. The JetRover scene is untouched. Run unity-setup-xr first; close that project's editor first
[group('fr3 (simulated)')]
unity-scene-fr3-xr rebuild="false" bake="true":
    just _unity-batch TeleopXR Teleop.XR.Editor.XrFr3SceneBuilder.Run "{{ if rebuild == "true" { "-teleopRebuildScene" } else { "" } }} {{ if bake == "true" { "-labBake" } else { "" } }}" {{ if bake == "true" { "true" } else { "false" } }}

# Headless check of unity/TeleopXR's FR3 Duo scene: no missing scripts, wiring intact, motion off at launch, hands only and unsmoothed, the resources parse, and the twin's tool frames within 1 mm / 0.1 deg of Core's FK at 25 seeded poses per arm
[group('fr3 (simulated)')]
unity-check-fr3-xr:
    just _unity-batch TeleopXR Teleop.XR.Editor.XrFr3SceneCheck.Run

# Build unity/TeleopXR's FR3 world from the scene file (Resources/fr3_scene.json, a copy of core/Scenes/fr3-duo-bench.json; docs/adr/0031 amendment 2): every surface the file shows, the work table in front of the robot, under the scene's World root, replacing only that root. Run it after the scene file changes, then just unity-check-fr3-xr. Close that project's editor first
[group('fr3 (simulated)')]
unity-world-fr3-xr:
    just _unity-batch TeleopXR Teleop.XR.Editor.XrFr3WorldSetup.Run

# Render unity/TeleopXR's FR3 Duo scene from six fixed viewpoints (the operator's, the console, front, left, above, the room), the twin at Franka's ready pose, to the Windows temp folder (teleop-fr3\\<time>\\, with a report.txt of the twin's triangles): how its meshes are reviewed without a headset. Close that project's editor first
[group('fr3 (simulated)')]
unity-preview-fr3-xr:
    just _unity-batch TeleopXR Teleop.XR.Editor.Fr3Capture.Run "" true

# Build the FR3 Duo's Galaxy XR APK after its scene check -> unity/TeleopXR/Builds/TeleopXR-FR3.apk, "Teleop FR3 Duo" (app id com.teleop.fr3duoxr: it installs beside the JetRover apps). Close that project's editor first
[group('fr3 (simulated)')]
build-galaxy-fr3:
    just _unity-batch TeleopXR Teleop.XR.Editor.XrBuild.RunFr3 "-buildTarget Android"

# Internal: the Galaxy XR app id of app=robot or app=sim (unity/TeleopXR's XrBuild); app=scan is the 12-03 scan preview app, no longer built, kept so its traces can still be pulled
_galaxy-app-id app:
    @case "{{app}}" in robot) echo com.teleop.jetroverxr ;; sim) echo com.teleop.jetroverxr.sim ;; scan) echo com.teleop.jetroverxr.scan ;; *) echo "error: app must be robot, sim or scan, got '{{app}}'" >&2; exit 1 ;; esac

# Install the FR3 Duo's Galaxy XR APK (just build-galaxy-fr3) on the headset over USB (developer mode and USB debugging on; accept the prompt in the headset). Its own app id (com.teleop.fr3duoxr, "Teleop FR3 Duo"): it installs beside the JetRover apps
[group('fr3 (simulated)')]
install-galaxy-fr3:
    #!/usr/bin/env bash
    set -euo pipefail
    apk=unity/TeleopXR/Builds/TeleopXR-FR3.apk
    [ -f "$apk" ] || { echo "error: $apk not found; run just build-galaxy-fr3 first" >&2; exit 1; }
    just _adb devices -l
    just _adb install -r "$(wslpath -m "$apk")"

# Point the Galaxy XR app's FR3 operator at a just fr3-sim-host on this PC (or at the address given first, e.g. the GPU machine's for just isaac-host) without a rebuild: pushes fr3_connection.json with RemoteHost replaced. The headset must reach the PC on the LAN; Direct Preview needs none of this (127.0.0.1 is the PC). motion=false sends only keepalives
[group('fr3 (simulated)')]
push-galaxy-fr3-config host="" motion="true":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{motion}}" in true|false) ;; *) echo "error: motion must be true or false, got '{{motion}}'" >&2; exit 1 ;; esac
    host="{{host}}"
    if [ -z "$host" ]; then
        # This PC's own LAN address, as the Windows side sees it (the headset cannot reach WSL's).
        host=$(powershell.exe -NoProfile -Command "(Get-NetIPConfiguration | Where-Object { \$_.IPv4DefaultGateway -ne \$null } | Select-Object -First 1).IPv4Address.IPAddress" | tr -d '\r')
    fi
    [ -n "$host" ] || { echo "error: no LAN address found for this PC; pass one: just push-galaxy-fr3-config <address>" >&2; exit 1; }
    tmp=$(mktemp --suffix=.json)
    trap 'rm -f "$tmp"' EXIT
    python3 - "$tmp" "$host" "{{motion}}" <<'PY'
    import json, sys
    cfg = json.load(open("unity/Teleop.Bridge/Runtime/Resources/fr3_connection.json", encoding="utf-8"))
    cfg["RemoteHost"] = sys.argv[2]
    cfg["AllowMotion"] = sys.argv[3] == "true"
    json.dump(cfg, open(sys.argv[1], "w"), indent=2)
    PY
    # The FR3 app's own files directory (Teleop FR3 Duo, com.teleop.fr3duoxr): it installs beside the JetRover apps.
    dest=/sdcard/Android/data/com.teleop.fr3duoxr/files
    just _adb shell mkdir -p "$dest"
    just _adb push "$(wslpath -m "$tmp")" "$dest/fr3_connection.json"
    echo "the FR3 operator now targets $host:6002, motion {{ if motion == "true" { "allowed" } else { "LOCKED (keepalives only)" } }}; restart the app to pick it up."

# Bring the Galaxy XR's link traces to this PC (docs/adr/0035 N1): the raw stamps of every joint-state frame and keepalive the headset received, one .ltrace file per app run, from the app's files/linktraces into `dest` (gitignored). Then just link-trace-summary. The headset keeps its newest 200 runs
[group('headset (Galaxy XR)')]
pull-galaxy-traces dest="recordings/linktraces" app="robot":
    #!/usr/bin/env bash
    set -euo pipefail
    mkdir -p "{{dest}}"
    src=/sdcard/Android/data/$(just _galaxy-app-id "{{app}}")/files/linktraces
    files=$(just _adb shell "ls $src 2>/dev/null" | tr -d '\r' | grep '\.ltrace$' || true)
    [ -n "$files" ] || { echo "no link traces on the headset yet ($src): run the app once with RecordLinkTrace on (the default)"; exit 0; }
    new=0
    for f in $files; do
        [ -f "{{dest}}/$f" ] && [ "$(stat -c %s "{{dest}}/$f")" -gt 0 ] && continue
        just _adb pull "$src/$f" "$(wslpath -m "{{dest}}")/$f" > /dev/null
        new=$((new + 1))
    done
    echo "[traces] $new new of $(echo "$files" | wc -w) on the headset, in {{dest}}"

# Bring the Unity editor's link traces (Play mode, Direct Preview: docs/adr/0035 N1) to `dest`. In Play mode the network is this PC's, not the headset's Wi-Fi; their header says editor: true
[group('headset (Galaxy XR)')]
pull-editor-traces dest="recordings/linktraces":
    #!/usr/bin/env bash
    set -euo pipefail
    winuser=$(cmd.exe /c 'echo %USERNAME%' 2>/dev/null | tr -d '\r\n')
    src="/mnt/c/Users/$winuser/AppData/LocalLow/Teleop/TeleopXR/linktraces"
    mkdir -p "{{dest}}"
    [ -d "$src" ] || { echo "no editor link traces yet ($src)"; exit 0; }
    n=0; for f in "$src"/*.ltrace; do [ -e "$f" ] || continue; b=$(basename "$f"); [ -f "{{dest}}/editor-$b" ] || { cp "$f" "{{dest}}/editor-$b"; n=$((n + 1)); }; done
    echo "[traces] $n new from the editor, in {{dest}}"

# Summarise link traces (docs/adr/0035 N1; trainer/contract/LINK_TRACE_FORMAT.md): per file, the one-way delay (owd_downlink_ms), round trips, RFC 3550 jitter, loss by sequence, stalls over 100/250/500 ms and the bursts after them, leaving out what the headset's own disturbance delayed. Default: every trace in recordings/linktraces
link-trace-summary +files="recordings/linktraces/*.ltrace":
    cd trainer && python3 -m armpred.net.linktrace $(for f in {{files}}; do case "$f" in /*) echo "$f" ;; *) echo "../$f" ;; esac; done)

# Put the arm in Isaac on the tiers' networks (docs/adr/0035 N4): writes a schedule of train-side tier traces (good, poor, very-bad in turn, `segment_s` seconds each, `segments` of them; seeded, `seed=auto` draws one) into the running `just isaac-jetrover-host`'s uplink control file. RobotHost then replays each trace by time on the joint commands and keepalives it receives (their delays and losses), records every switch (UP), and its sessions are robot-side impaired, which the trainer takes as uplink truth. The schedule starts when RobotHost reads the file (within 0.5 s); `just isaac-uplink-off` ends it. Runs this commit's trainer from ~/repos/datasets (it must be on GitHub)
[group('isaac')]
isaac-uplink-tiers segment_s="60" segments="15" seed="auto" tiers="good,poor,very-bad":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{seed}}" in auto) seed=$(( (RANDOM << 15) | RANDOM )) ;; *[!0-9]*|"") echo "error: seed is a number or auto" >&2; exit 1 ;; *) seed={{seed}} ;; esac
    case "{{segment_s}}{{segments}}" in *[!0-9.]*) echo "error: segment_s and segments are numbers" >&2; exit 1 ;; esac
    case "{{tiers}}" in *[!a-z,-]*) echo "error: tiers is a list of good, poor, very-bad" >&2; exit 1 ;; esac
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' SEED='$seed' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/datasets
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT"
    cd trainer
    unset PYTHONPATH
    spec=$("$HOME/teleoperation/trainer/.venv/bin/python" -m armpred.net.datasets uplink-schedule --seed "$SEED" --segment-s {{segment_s}} --segments {{segments}} --tiers {{tiers}})
    printf '%s\n' "$spec" > "$HOME/isaacsim/jetrover-uplink.part" && mv "$HOME/isaacsim/jetrover-uplink.part" "$HOME/isaacsim/jetrover-uplink"
    echo "$spec" | tr ';' '\n'
    REMOTE

# Switch the Isaac arm's uplink impairment off (docs/adr/0035 N4): what is in flight still arrives
[group('isaac')]
isaac-uplink-off:
    ssh -o ConnectTimeout=10 "{{gpu_host}}" 'printf "none 0\n" > "$HOME/isaacsim/jetrover-uplink" && echo "uplink impairment off"'

# Did an Isaac session's arm get its tier schedule's delays and losses (docs/adr/0035 N4)? Per UP segment naming a trace: the delivered commands' delay (JC tDeliver - t) and their loss by sequence, against the trace over the same span; exits non-zero when a segment is off or none was checked. `id` as for isaac-jetrover-recording-fetch (newest by default)
[group('isaac')]
isaac-uplink-check id="newest":
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "ID='{{id}}' bash -s" <<'REMOTE'
    set -euo pipefail
    rec=$HOME/data/sessions/jetrover-isaac
    id=$ID; [ "$id" = newest ] && id=$(ls -t "$rec" | grep -v '^\.' | head -1)
    case "$id" in *[!A-Za-z0-9._-]*|"") echo "error: not a session id: $id" >&2; exit 1 ;; esac
    cd "$HOME/repos/datasets/trainer"
    unset PYTHONPATH
    "$HOME/teleoperation/trainer/.venv/bin/python" -m armpred.net.datasets uplink-check "$rec/$id"
    REMOTE

# Bring an Isaac JetRover session from the GPU machine into recordings/isaac-jetrover/<id> (gitignored): its session.json, robothost.jlog, isaac.jlog and the rest, without the rendered frames (isaac/), never over one already here. `id` is a folder of ~/data/sessions/jetrover-isaac there, e.g. 20261109T221225Z-auto; "newest" takes the newest. Streamed over ssh (scp is not allowed there)
[group('isaac')]
isaac-jetrover-recording-fetch id="newest":
    #!/usr/bin/env bash
    set -euo pipefail
    id="{{id}}"
    if [ "$id" = newest ]; then id=$(ssh -o ConnectTimeout=10 "{{gpu_host}}" 'ls -t ~/data/sessions/jetrover-isaac | grep -v "^\." | head -1'); fi
    case "$id" in *[!A-Za-z0-9._-]*|"") echo "error: not a session id: $id" >&2; exit 1 ;; esac
    dest=recordings/isaac-jetrover/$id
    [ ! -e "$dest" ] || { echo "$dest is already here"; exit 0; }
    mkdir -p "$dest.part"
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "cd ~/data/sessions/jetrover-isaac/$id && tar cf - --exclude=./isaac ." | tar xf - -C "$dest.part"
    mv "$dest.part" "$dest"
    echo "$dest: $(ls "$dest" | tr '\n' ' ')"

# Replay a real JetRover headset session through the headset's own predictors offline, with and without the network forecast (docs/adr/0035 N3; Teleop.Eval headset-replay): RobotHost's robothost.jlog (frames sent, commands) joined by sequence with the headset's .ltrace (when each frame arrived), ClockSync and the forecaster run as the headset's link does, every default preset scored over the whole session by LiveJointScorer (error, correction, display jitter; arm joints). One session is an anecdote, printed, not a result. E.g. `just headset-replay recordings/isaac-jetrover/20261109T221225Z-auto recordings/linktraces/20261109T221220Z.ltrace`
[group('trainer')]
headset-replay session trace forecast="persistence":
    cd core && dotnet run --project Teleop.Eval -- headset-replay --session "../{{session}}" --trace "../{{trace}}" --forecast "{{forecast}}"

# Our own Wi-Fi as training traces (docs/adr/0035 N2, decision 3): every link trace in recordings/linktraces becomes .trace v2 pieces (cut where the headset disturbed its own link) in recordings/network-datasets/ours-wifi, each with its tier by the standards (G.1050's service test profiles, measured per minute as Y.1541 measures) printed. Needs `just trainer-setup`
[group('trainer')]
network-traces-ours +files="recordings/linktraces/*.ltrace":
    #!/usr/bin/env bash
    set -euo pipefail
    PY=$(just _trainer-python)
    cd trainer
    "../$PY" -m armpred.net.datasets --root ../recordings/network-datasets ours $(for f in {{files}}; do case "$f" in /*) echo "$f" ;; *) echo "../$f" ;; esac; done)

# Fetch the public network datasets onto the GPU machine and convert them (docs/adr/0035 N2), detached: G.1050's own test cases (the ITU attachment, ~780 MB), Mahimahi's cellular traces (~31 MB), a day of Puffer (~290 MB, fetched once as Puffer asks), the FCC's July 2023 MBA archive (~1.7 GB) and RIPE Atlas pings by connection kind, into ~/data/network/<name> with a manifest each (source, licence, sha256), then .trace v2 files with their tiers, and the held-out split. Downloads are untrusted data: HTTPS from each dataset's own hosts only, size-capped, parsed and never run. Runs this commit from its own clone (~/repos/datasets; it must be on GitHub) with the trainer's venv there. `names` limits it, e.g. `just network-datasets-fetch "mahimahi ripe-atlas"`. Watch with `just network-datasets-status`
[group('trainer')]
network-datasets-fetch names="":
    #!/usr/bin/env bash
    set -euo pipefail
    for n in {{names}}; do case "$n" in g1050-2016|mahimahi|puffer|fcc-mba|ripe-atlas) ;; *) echo "error: unknown dataset $n" >&2; exit 1 ;; esac; done
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' NAMES='{{names}}' bash -s" <<'REMOTE'
    set -euo pipefail
    mkdir -p ~/logs/training  # logs and pid files live here, not loose in ~
    if [ -f ~/logs/training/network-datasets.pid ] && kill -0 "$(cat ~/logs/training/network-datasets.pid)" 2>/dev/null; then
        echo "error: a fetch is already going (pid $(cat ~/logs/training/network-datasets.pid)): just network-datasets-status" >&2; exit 1
    fi
    py=$HOME/teleoperation/trainer/.venv/bin/python
    [ -x "$py" ] || { echo "error: no trainer venv at $py (run just gpu-train once, or trainer/setup.sh there)" >&2; exit 1; }
    repo=$HOME/repos/datasets
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && echo "repo at $(git log --oneline -1); $(df -h ~ | tail -1 | awk '{print $4}') free"
    cd trainer
    log=~/logs/training/network-datasets.log
    # The clone's own armpred, not the venv's: -m from this folder puts it first on sys.path.
    nohup setsid bash -c "unset PYTHONPATH; '$py' -m armpred.net.datasets fetch $NAMES; '$py' -m armpred.net.datasets convert $NAMES; '$py' -m armpred.net.datasets split" > "$log" 2>&1 < /dev/null &
    echo $! > ~/logs/training/network-datasets.pid
    echo "started (pid $!), log $log"
    sleep 10; tail -5 "$log"
    REMOTE

# How the network datasets stand on the GPU machine (docs/adr/0035 N2): per dataset the files fetched (and any whose sha256 no longer matches its manifest: exit 1), the licence, the traces per tier, and the held-out split; plus whether a fetch is running and its log's tail
[group('trainer')]
network-datasets-status lines="15":
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" 'bash -s' <<'REMOTE'
    set -uo pipefail
    if [ -f ~/logs/training/network-datasets.pid ] && kill -0 "$(cat ~/logs/training/network-datasets.pid)" 2>/dev/null; then echo "fetch running (pid $(cat ~/logs/training/network-datasets.pid))"; else echo "no fetch running"; fi
    tail -n {{lines}} ~/logs/training/network-datasets.log 2>/dev/null || echo "(no log)"
    echo
    cd ~/repos/datasets/trainer 2>/dev/null || { echo "no ~/repos/datasets yet: just network-datasets-fetch"; exit 1; }
    unset PYTHONPATH; ~/teleoperation/trainer/.venv/bin/python -m armpred.net.datasets status
    REMOTE

# Build the Quest APK (unity/TeleopVR, Unity 2022.3) from its Build Settings scenes after its scene check -> unity/TeleopVR/Builds/TeleopVR-Quest.apk. The first Android build re-imports assets; close that project's editor first
[group('quest (parked)')]
build-quest:
    just _unity-batch TeleopVR Teleop.Editor.QuestBuild.Run "-buildTarget Android"

# Internal: the adb that ships with the Unity editor unity/TeleopXR pins (or $ADB), run on the Windows side. Arguments are re-split by the shell, so pass Windows paths as `wslpath -m` (forward slashes): backslashes would be eaten
_adb *args:
    #!/usr/bin/env bash
    set -euo pipefail
    ver=$(sed -n 's/^m_EditorVersion: //p' unity/TeleopXR/ProjectSettings/ProjectVersion.txt | tr -d '\r')
    adb="${ADB:-/mnt/c/Program Files/Unity/Hub/Editor/$ver/Editor/Data/PlaybackEngines/AndroidPlayer/SDK/platform-tools/adb.exe}"
    [ -x "$adb" ] || { echo "error: adb not found at $adb (install Unity $ver's Android SDK module, or set ADB)" >&2; exit 1; }
    "$adb" {{args}}

# Mirror the Galaxy XR's view into a window on this PC over USB, with scrcpy (install it once: `winget install Genymobile.scrcpy`). Uses Unity's adb, as every recipe here does, so two adb versions never fight over the server. Extra flags pass through, e.g. `just mirror-galaxy --record=session.mp4` (each reconnection starts the file again: pass a new name per take). It survives the headset coming off: the window goes when the headset sleeps, and comes back by itself when the headset is on again (awake) and on USB. Close the window to stop (Ctrl+C here while it is waiting)
[group('headset (Galaxy XR)')]
mirror-galaxy *args:
    #!/usr/bin/env bash
    set -euo pipefail
    ver=$(sed -n 's/^m_EditorVersion: //p' unity/TeleopXR/ProjectSettings/ProjectVersion.txt | tr -d '\r')
    adb="${ADB:-/mnt/c/Program Files/Unity/Hub/Editor/$ver/Editor/Data/PlaybackEngines/AndroidPlayer/SDK/platform-tools/adb.exe}"
    [ -x "$adb" ] || { echo "error: adb not found at $adb (install Unity $ver's Android SDK module, or set ADB)" >&2; exit 1; }
    scrcpy=$(ls -d /mnt/c/Users/*/AppData/Local/Microsoft/WinGet/Packages/Genymobile.scrcpy_*/scrcpy-win64-*/scrcpy.exe 2>/dev/null | sort -V | tail -1 || true)
    [ -n "$scrcpy" ] || { echo "error: scrcpy not found; install it with: winget install Genymobile.scrcpy" >&2; exit 1; }
    # Ready: on USB with debugging allowed, and awake. Taken off, the headset sleeps (mWakefulness=Asleep) with adb still
    # connected, and scrcpy's stream ends; it is mirrored again once Android says it is awake.
    # The line is picked on the headset and compared whole here: `| grep -q` would stop reading at the match, and under
    # pipefail the SIGPIPE it leaves upstream (141) fails the check even when the headset is awake.
    ready() {
        [ "$("$adb" get-state 2>/dev/null | tr -d '\r')" = device ] || return 1
        local w
        w=$("$adb" shell 'dumpsys power | grep mWakefulness=' 2>/dev/null | tr -d '\r') || return 1
        [[ $w == *mWakefulness=Awake* ]]
    }
    waiting="" quick=0
    while :; do
        if ! ready; then
            [ -n "$waiting" ] || { echo "[mirror] waiting for the headset: on your head, on USB, debugging allowed (Ctrl+C to stop)"; waiting=1; }
            sleep 1
            continue
        fi
        waiting=""
        echo "[mirror] mirroring"
        started=$SECONDS rc=0
        # ADB reaches the Windows process through WSLENV, as the Windows path scrcpy expects.
        ADB="$(wslpath -w "$adb")" WSLENV="${WSLENV:+$WSLENV:}ADB" "$scrcpy" --no-audio --max-size 1920 --window-title=GalaxyXR {{args}} || rc=$?
        # scrcpy exits 0 only when its window is closed: anything else is the stream ending (taken off, unplugged).
        [ "$rc" -eq 0 ] && { echo "[mirror] window closed: stopped"; exit 0; }
        # A start that fails at once while the headset is awake is not the headset coming off (a bad flag, say): stop after three.
        if [ $((SECONDS - started)) -lt 5 ] && ready; then quick=$((quick + 1)); else quick=0; fi
        [ "$quick" -lt 3 ] || { echo "error: scrcpy failed three times in a row with the headset awake (exit $rc); see its output above" >&2; exit "$rc"; }
        echo "[mirror] the stream ended (scrcpy exit $rc): it comes back when the headset is on again"
        sleep 2
    done

# Install a Galaxy XR app on the headset over USB (developer mode and USB debugging on; accept the prompt in the headset): app=robot (just build-galaxy) or app=sim (just build-galaxy-sim). The two install side by side
[group('headset (Galaxy XR)')]
install-galaxy app="robot":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{app}}" in robot) build=build-galaxy ;; sim) build=build-galaxy-sim ;; *) echo "error: app must be robot or sim, got '{{app}}'" >&2; exit 1 ;; esac
    apk=unity/TeleopXR/Builds/teleop-jetrover-{{app}}.apk
    [ -f "$apk" ] || { echo "error: $apk not found; run just $build first" >&2; exit 1; }
    just _adb devices -l
    just _adb install -r "$(wslpath -m "$apk")"

# Point the Galaxy XR app at the robot without a rebuild: pushes a full jetrover_connection.json override (the Bridge default with RemoteHost replaced) to the app's files directory. Finds the robot itself (`just robot-ip`); pass an address to override. The arguments go by their place, without names (only the copy has one): address, motion, discover, app, copy. Motion `false` (`just push-galaxy-config auto false`) sends nothing to the arm (ConfirmHardwareMotion off): only the virtual arm moves, for a first try of the controls. Discover `false` turns off the app's own search for the robot (docs/adr/0022), so it talks to this address only: use it for the Isaac JetRover (`just push-galaxy-config <GPU machine> true false`), so a real robot nearby is never found instead. App `sim` pushes to the Isaac app (just build-galaxy-sim) instead of the robot's, and refuses an automatic host or discovery: `just push-galaxy-config <GPU machine> true false sim`. `copy=<address>` or `copy=<address>:<port base>` (docs/adr/0041 section 8; 6000 without one) names the RobotHost of a simulated copy that runs beside the robot, as in `just push-galaxy-config auto true true robot copy=<address>`: the app sends it every command after the robot and draws it. Without `copy` there is none; a push without it also takes an earlier one away. App `sim` refuses it. The host may have a port base too, for a second simulated table that plays the robot (`just isaac-scan-host ... beside=twin`): `just push-galaxy-config <GPU machine>:6100 true false robot copy=<GPU machine>`.
[group('headset (Galaxy XR)')]
push-galaxy-config host=default_jetrover_host motion="true" discover="true" app="robot" copy="":
    #!/usr/bin/env bash
    set -euo pipefail
    # The arguments go by their place: `motion=false` in the first one would be the address, and hardware motion would stay on.
    case '{{host}}{{motion}}{{discover}}{{app}}' in *=*) echo "error: arguments go by their place, without names: just push-galaxy-config <address|auto> <motion: true|false> <discover: true|false> <app: robot|sim> copy=<address>; for example, with hardware motion off: just push-galaxy-config auto false. Nothing was pushed" >&2; exit 1 ;; esac
    case "{{motion}}" in true|false) ;; *) echo "error: motion must be true or false, got '{{motion}}'" >&2; exit 1 ;; esac
    case "{{discover}}" in true|false) ;; *) echo "error: discover must be true or false, got '{{discover}}'" >&2; exit 1 ;; esac
    just _galaxy-app-id "{{app}}" > /dev/null
    copy="{{copy}}"; copy="${copy#copy=}"
    [ "{{app}}" = robot ] || [ -z "$copy" ] || { echo "error: app={{app}} takes no copy: only the robot's app has a simulated copy beside the robot" >&2; exit 1; }
    # The sim app must never be pointed at the real robot: it needs the GPU machine's address, and never discovers.
    if [ "{{app}}" = sim ]; then
        case "{{host}}" in auto|"") echo "error: app=sim needs the Isaac host's address (the GPU machine): just push-galaxy-config <address> true false sim" >&2; exit 1 ;; esac
        [ "{{discover}}" = false ] || { echo "error: app=sim never discovers (it would find the real robot): just push-galaxy-config <address> true false sim" >&2; exit 1; }
    fi
    given="{{host}}"; base=""
    case "$given" in *:*)
        base="${given##*:}"; base="${base:-none}"; given="${given%:*}"
        [ "{{app}}" = robot ] && [ "{{discover}}" = false ] || { echo "error: <address>:<port base> is for a simulated table that plays the robot: just push-galaxy-config <address>:<port base> true false robot, so the real robot is never found instead" >&2; exit 1; } ;;
    esac
    host=$(just _robot-host "$given")
    # The headset has no Tailscale. When this PC can only reach the robot through it (it is on
    # another network), ask the robot for its own lab-network address and give the headset that.
    case "$host" in 100.*)
        lan=$(ssh -o StrictHostKeyChecking=accept-new -o ConnectTimeout=10 "jetson@$host"             "ip -4 -o addr show scope global | grep -v -E ' (tailscale0|docker0|lo) ' | awk '{print \$4}' | cut -d/ -f1 | head -1" || true)
        if [ -z "$lan" ]; then
            echo "error: the robot is only reachable here over Tailscale ($host), which the headset cannot use, and it reported no LAN address. Pass the robot's LAN address: just push-galaxy-config <address>" >&2
            exit 1
        fi
        echo "robot: $host is its Tailscale address; giving the headset its LAN address, $lan, instead" >&2
        host=$lan ;;
    esac
    tmp=$(mktemp --suffix=.json)
    trap 'rm -f "$tmp"' EXIT
    python3 - "$tmp" "$host" "{{motion}}" "{{discover}}" "$copy" "$base" <<'PY'
    import ipaddress, json, sys
    cfg = json.load(open("unity/Teleop.Bridge/Runtime/Resources/jetrover_connection.json", encoding="utf-8"))
    cfg["RemoteHost"] = sys.argv[2]
    cfg["ConfirmHardwareMotion"] = sys.argv[3] == "true"
    # false: the address given is the only one (the Isaac JetRover, docs/adr/0034): a real robot nearby is never found instead.
    cfg["DiscoverRobot"] = sys.argv[4] == "true"
    if sys.argv[6]:
        base = int(sys.argv[6]) if sys.argv[6].isdecimal() else 0
        if not 1 <= base <= 65530: sys.exit(f"error: the port base must be a number from 1 to 65530, got '{sys.argv[6]}'")
        for key, offset in (("RemotePort", 0), ("JointRemotePort", 2), ("DiscoveryPort", 5)): cfg[key] = base + offset
    # The app reads it the same way (JetRoverBeside.TryReadHost) and refuses the robot's own; here it is said before the push.
    copy = sys.argv[5].strip()
    if copy:
        address, colon, base = copy.partition(":")
        try:
            address = str(ipaddress.IPv4Address(address))
            base = int(base) if colon else 6000
            if not 1 <= base <= 65533: raise ValueError
        except ValueError:
            sys.exit(f"error: copy must be an IPv4 address or address:port base, got '{copy}'")
        if address == cfg["RemoteHost"] and base + 2 == cfg["JointRemotePort"]:
            sys.exit(f"error: copy={copy} is the robot's own address")
    cfg["CopyHost"] = copy
    json.dump(cfg, open(sys.argv[1], "w"), indent=2)
    PY
    dest=/sdcard/Android/data/$(just _galaxy-app-id "{{app}}")/files
    just _adb shell mkdir -p "$dest"
    just _adb push "$(wslpath -m "$tmp")" "$dest/jetrover_connection.json"
    echo "Galaxy XR app ({{app}}) now targets $host${base:+ from port $base}, hardware motion {{ if motion == "true" { "ON" } else { "OFF (virtual arm only)" } }}, discovery {{ if discover == "true" { "on" } else { "OFF (this address only)" } }}${copy:+, a simulated copy at $copy}; restart the app to pick it up."

# Put a scene scan on the Galaxy XR without a rebuild (docs/adr/0040 amendment 3): pushes file, a headset scan file (docs/recon-scan-format.md, TSCN), to the app's files/recon/current.tscan. The running app notices the new file within about a second and swaps it in (the old one stays drawn if the new one is refused); SCAN on the bench shows and hides it, with its age and any joint-offset warning. app=robot (the default) or app=sim. Pushed to a temporary name and renamed, so the app never reads half a file
[group('headset (Galaxy XR)')]
push-galaxy-scene file app="robot":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{app}}" in robot|sim) ;; *) echo "error: app must be robot or sim (the apps that load a scan), got '{{app}}'" >&2; exit 1 ;; esac
    src="{{file}}"; src="${src#file=}"; src="${src/#\~/$HOME}"
    [ -f "$src" ] || { echo "error: $src not found" >&2; exit 1; }
    [ "$(head -c 4 "$src")" = TSCN ] || { echo "error: $src is not a headset scan file (no TSCN magic; convert a v0 export with python3 -m teleop_recon.scan_file convert)" >&2; exit 1; }
    dest=/sdcard/Android/data/$(just _galaxy-app-id "{{app}}")/files/recon
    just _adb shell mkdir -p "$dest"
    just _adb push "$(wslpath -m "$src")" "$dest/current.tscan.tmp"
    just _adb shell mv -f "$dest/current.tscan.tmp" "$dest/current.tscan"
    echo "Galaxy XR app ({{app}}): $(basename "$src") ($(stat -c %s "$src") bytes) is now its scan; the running app loads it within a few seconds."

# Put a learned joint model on the Galaxy XR without a rebuild (docs/adr/0025): exports trainer/runs/<run>'s model.onnx as weights (checked against it on the golden's real windows) and pushes them to the app's files/models/<run>.weights, which the `learned` preset named <run> loads in place of the build's Resources copy. Point a preset at it with "Model": "<run>" (just push-galaxy-config pushes the presets); restart the app
[group('headset (Galaxy XR)')]
push-galaxy-model run app="robot":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{run}}" in *[!A-Za-z0-9._-]*|"") echo "error: run is a trainer/runs name" >&2; exit 1 ;; esac
    [ -f "trainer/runs/{{run}}/model.onnx" ] || { echo "error: no trainer/runs/{{run}}/model.onnx (just gpu-fetch it)" >&2; exit 1; }
    mkdir -p dist
    ( cd trainer && .venv-win-cuda/Scripts/armpred.exe export-weights --run "runs/{{run}}" --golden ../core/testdata/learned/golden-v3.json --out "../dist/{{run}}.weights" )
    dest=/sdcard/Android/data/$(just _galaxy-app-id "{{app}}")/files/models
    just _adb shell mkdir -p "$dest"
    just _adb push "dist/{{run}}.weights" "$dest/{{run}}.weights"
    echo "the headset has model {{run}}; a preset with \"Model\": \"{{run}}\" runs it after the app restarts"

# Run an experiment sweep, e.g. `just sweep experiments/exp-001-predictor-baseline.yaml`
[group('experiments')]
sweep config:
    cd core && dotnet run --project Teleop.Eval -- sweep ../{{config}}

# ---- JetRover hardware (a human must be watching anything that moves the arm) ----

# Where the JetRover and this operator machine are reachable from here.
# The robot defaults to "auto": every recipe that talks to it looks it up when it runs (`just
# robot-ip`), because its DHCP address can change. Export JETROVER_HOST to pin an address instead
# (`just` parameters are positional, so `remote_host=` on the command line does not work).
# OPERATOR_HOST is where RobotHost replies before its first command arrives; after that it replies
# to the command's source (#57).
# The ssh/scp recipes accept IPv6 literals, but WSL's default NAT networking has no IPv6 route and
# the UDP transports in Teleop.RobotHost and Teleop.Eval are IPv4-only, so use IPv4 for now.
default_jetrover_host := env_var_or_default("JETROVER_HOST", "auto")
default_operator_host := env_var_or_default("OPERATOR_HOST", "100.82.140.80")
# The robot's hostname, which it announces over mDNS as <name>.local (`just robot-set-hostname`).
robot_mdns_name := env_var_or_default("JETROVER_NAME", "jetrover-sinrg")
# The GPU machine for trainer runs (just gpu-train, gpu-status, gpu-fetch): an account with this repo's SSH key.
gpu_host := env_var_or_default("GPU_HOST", "andrei@10.188.58.168")  # DHCP: it moved .164 -> .133 (2026-11-02) -> .168 (2026-11-30); export GPU_HOST when it moves again
# Northeastern's Explorer cluster for trainer runs (docs/explorer-cluster.md): an ssh name or user@host whose key RC issued
# (own keys are refused there since 2026-11-06). The torch build its GPU nodes' driver takes, and the GPU type the jobs ask for.
explorer_host := env_var_or_default("EXPLORER_HOST", "explorer")
explorer_torch := env_var_or_default("EXPLORER_TORCH", "cu128")
explorer_gpu := env_var_or_default("EXPLORER_GPU", "h200")
# Where runs are kept there ($USER is the cluster account): the lab's /projects space, not /scratch, which RC empties on
# the first Tuesday of every month. Only prepared data, which a prepare job regenerates, goes to /scratch/$USER/armpred.
explorer_runs := env_var_or_default("EXPLORER_RUNS", "/projects/world-models/$USER/armpred")
# The Isaac Sim installed in our own account on the GPU machine (docs/adr/0031): NVIDIA's pip build, whose 6.x wheels are for Python 3.12, the machine's own.
isaac_version := env_var_or_default("ISAAC_VERSION", "6.2.0.0")
# The JetRover's Isaac twins on the GPU machine (docs/adr/0037 amendment 7), as bash the recipes put into their remote
# scripts. twin_names N sets twin N's names: its ports 100*N up (toff), its runtime files (sockets, logs, the RobotHost
# build, the uplink control) suffixed -N and its data folders (sessions, takes) -twinN, for N > 0; twin 0 keeps every
# name and port it had before there were two. twin_pids N PATTERN EXE lists twin N's real processes (python or dotnet,
# not a shell whose text names them) by the record control file they all take (RobotHost, the bridge, the renderer).
# twin_views N gives the view cameras twin N's renderer runs with, compared with views_effective SPEC COUNT (docs/adr/0038 V).
isaac_twin_sh := '''
twin_names() {
    tsfx=""; tdata=""; [ "$1" = 0 ] || { tsfx="-$1"; tdata="-twin$1"; }
    toff=$((100 * $1))
    trec=$HOME/data/sessions/jetrover-isaac$tdata
    ttakes=$HOME/data/takes/jetrover-isaac$tdata
    trelay=/tmp/teleop-jetrover-relay-$USER$tsfx.sock
    ttap=/tmp/teleop-isaac-tap-$USER$tsfx.sock
    tbridge_log=$HOME/logs/isaac/jetrover-bridge$tsfx.log
    trender_log=$HOME/logs/isaac/renderer$tsfx.log
    thost_log=$HOME/logs/isaac/jetrover-host$tsfx.log
    tbuild_log=$HOME/logs/isaac/robothost-build$tsfx.log
    tbuild=$HOME/isaacsim/robothost$tsfx
    tuplink=$HOME/isaacsim/jetrover-uplink$tsfx
}
twin_pids() {
    local rc p
    rc="$HOME/data/sessions/jetrover-isaac$([ "$1" = 0 ] || echo "-twin$1")/.active"
    for p in $(pgrep -u "$USER" -f "$2" || true); do
        case "$(readlink "/proc/$p/exe" 2>/dev/null)" in
            *"$3"*) tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | grep -qF -- "--record-control $rc " && echo "$p" ;;
        esac
    done
    return 0
}
views_effective() {
    # View cameras as the renderer takes them (docs/adr/0038 V): "<spec> <count>", the count -1 read from the spec in the twins'
    # checkout, or "none 0" for none (no spec, or a count of 0).
    local spec=$1 count=$2
    if [ -z "$spec" ] || [ "$spec" = none ] || [ "$count" = 0 ]; then echo "none 0"; return 0; fi
    if [ "$count" = -1 ]; then
        count=$(python3 -c 'import json, sys; print(json.load(open(sys.argv[1]))["count"])' "$HOME/repos/isaac/robot/isaac/views/$spec.json" 2>/dev/null || echo "?")
    fi
    if [ "$count" = 0 ]; then echo "none 0"; else echo "$spec $count"; fi
}
twin_views() {
    # The view cameras twin $1's renderer was started with, as views_effective gives them; nothing when no renderer runs.
    local p a spec count
    p=$(twin_pids "$1" "teleop_isaac[.]renderer" python | head -1)
    [ -n "$p" ] || return 0
    a=$(tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null)
    spec=$(printf '%s' "$a" | sed -n 's/.*--views views\/\([A-Za-z0-9._-]*\)\.json .*/\1/p')
    count=$(printf '%s' "$a" | sed -n 's/.*--views-count \(-\{0,1\}[0-9]*\) .*/\1/p')
    views_effective "${spec:-none}" "${count:--1}"
}
'''
# Where ROBOT OFF parks the arm before its torque goes off (docs/adr/0023 decision 5), passed by
# deploy-robothost as --rest-pose-deg: degrees, motors 1-5 (base yaw, shoulder, elbow, wrist pitch,
# wrist roll; the gripper is left as it is), in RobotHost's joint angles as `just joint-probe` prints
# them (the profile's zero offsets applied). Placed by the user and measured with joint-probe on
# 2026-10-26 (the second placing): -1.20, 91.16, -78.48, -114.00, 5.76, with the wrist pulled in to
# -112.0, 0.7 deg inside its measured range (-112.7 to 117.0, docs/adr/0020); at -114 every relax would
# be refused as outside it. On 2026-12-20 the arm was zeroed against a level and the chassis (base -2.64,
# elbow +2.04, wrist +6.48 deg, core/RobotProfiles/jetrover.json), so the base, the elbow and the wrist keep
# their pulses as 1.44, -80.52 and -118.48, 0.7 deg inside the wrist's range as it reads now (-119.18 to
# 110.52); the shoulder keeps 91.16, its true angle (its servo and wheel were replaced since). To re-measure (robot/README.md, "Park, then relax"): place the arm by hand on its
# support, or drive it there slowly with the headset; run `just joint-probe` with the headset's motion
# off and copy the five sensed angles here (or export JETROVER_REST_POSE_DEG), then
# `just deploy-robothost`. Empty refuses every relax.
# RobotHost's own collision check still decides each park, and a pose outside a joint's range is
# refused. This pose is clear by the model and parks from home with the strict check, so
# JETROVER_PARK_CONTACT_DEG stays empty. That option is for a rest pose that lies on the body (the
# first 2026-10-26 pose had the gripper on Body.7): it allows that contact within so many degrees of
# the rest pose and nothing else.
jetrover_rest_pose_deg := env_var_or_default("JETROVER_REST_POSE_DEG", "1.44,91.16,-80.52,-118.48,5.76")
jetrover_park_contact_deg := env_var_or_default("JETROVER_PARK_CONTACT_DEG", "")
# How close to the rest pose a park must come before the torque goes off (RobotHost's --park-tolerance-deg; the
# code default is 3). The real servos stop short of a target in the direction they travel, by up to
# about 3 degrees under load: both parks on record (2026-12-18 from 73 deg away, 2026-12-20 from 147) kept to
# the planned 0.5 rad/s, then settled just over 3 deg from the rest pose (3.3 on 12-20, every joint short the way it moved)
# and sat there until the 20 s timeout, ending held with torque on instead of relaxed.
jetrover_park_tolerance_deg := env_var_or_default("JETROVER_PARK_TOLERANCE_DEG", "5")

# Two JetRover twins on the one GPU machine (docs/gpu-machine.md "Two JetRover twins", "Frame-rate options"): opt-in, read
# by isaac-jetrover-host (and so by isaac-twins-up) when a twin starts. All empty: every twin starts exactly as before.
# ISAAC_CPUS: the cores each twin's bridge and renderer are pinned to. Empty or `shared`: as before (bridges 2-5 and 26-29,
# both renderers 8-23); `ccd`: each twin on its own CCD (twin 0 bridge 2-5, renderer 0,1,6,7,16,17,22,23; twin 1 bridge
# 10-13, renderer 8,9,14,15,24,25,30,31), so neither renderer shares a core with a spinning bridge or the other renderer;
# or `<bridge>:<renderer> <bridge>:<renderer>` for twins 0 and 1 (CPU lists), e.g. `2-5:0-1,6-7,16-17,22-23 10-13:8-9,14-15`.
# ISAAC_RENDERER_ARGS / ISAAC_BRIDGE_ARGS: more options for every renderer / bridge started (teleop_isaac.renderer --help:
# --fps, --idle-every, --kit-threads, --no-viewport-updates, --rtx-setting, --kit-arg=--/key=value, --gpu-lock, --timing-log; the bridge's
# --kit-threads). ISAAC_STAGGER=true: twin N's renderer gets --phase N/2, so the two take turns on the GPU.
isaac_cpus := env_var_or_default("ISAAC_CPUS", "")
isaac_renderer_args := env_var_or_default("ISAAC_RENDERER_ARGS", "")
isaac_bridge_args := env_var_or_default("ISAAC_BRIDGE_ARGS", "")
isaac_stagger := env_var_or_default("ISAAC_STAGGER", "")

# Print the robot's current IPv4 address and how it was found -- moves nothing. Tries its mDNS name (jetrover-sinrg.local, on the lab LAN), then Tailscale (the direct LAN path if it has one, else the 100.x address). Every robot recipe does this lookup itself unless JETROVER_HOST is set
[group('robot: checks and diagnostics (nothing moves)')]
robot-ip:
    #!/usr/bin/env bash
    set -euo pipefail
    if [ -n "${JETROVER_HOST:-}" ]; then
        echo "note: JETROVER_HOST=$JETROVER_HOST is set, so recipes use that instead of the address below" >&2
    fi
    just _robot-host auto

# Find the robot as the Galaxy XR headset does at start (docs/adr/0022): ask through its Tailscale address for its LAN addresses and try those, else jetrover-sinrg.local over mDNS -- sends only discovery and mDNS queries, moves nothing. Says which address the headset would use and why. Needs RobotHost deployed with --discovery-port (just deploy-robothost); tailscale=none skips Tailscale, as on a headset without it
[group('robot: checks and diagnostics (nothing moves)')]
robot-discover tailscale="100.112.90.72" configured="":
    cd core && dotnet run --project Teleop.Eval -- discover-robot --tailscale {{tailscale}} {{ if configured != "" { "--configured " + configured } else { "" } }}

# Internal: resolve a robot address. "auto" looks the robot up; anything else is printed back unchanged
_robot-host host="auto":
    #!/usr/bin/env bash
    set -euo pipefail
    if [ "{{host}}" != "auto" ]; then echo "{{host}}"; exit 0; fi
    name="{{robot_mdns_name}}"
    # The robot's own Docker bridge (172.17.x) and link-local addresses are never the way to reach it.
    first_usable() { while read -r a; do case "$a" in 127.*|169.254.*|172.17.*|"") ;; *.*.*.*) echo "$a"; return ;; esac; done; }
    is_private() { case "$1" in 10.*|192.168.*|172.1[6-9].*|172.2[0-9].*|172.3[01].*) return 0 ;; *) return 1 ;; esac; }

    # 1. mDNS, through the OS resolver. Under WSL that has to be Windows' resolver: multicast does not
    #    cross WSL's NAT, so Linux-side lookups of .local names never get an answer.
    ip=""
    if command -v powershell.exe >/dev/null 2>&1; then
        ip=$(powershell.exe -NoProfile -Command "try { [System.Net.Dns]::GetHostAddresses('$name.local') | Where-Object { \$_.AddressFamily -eq 'InterNetwork' } | ForEach-Object { \$_.IPAddressToString } } catch { }" 2>/dev/null | tr -d '\r' | first_usable || true)
    elif command -v getent >/dev/null 2>&1; then
        ip=$(getent ahostsv4 "$name.local" 2>/dev/null | awk '{print $1}' | first_usable || true)
    fi
    if [ -n "$ip" ]; then
        echo "robot: $ip (mDNS $name.local)" >&2
        echo "$ip"
        exit 0
    fi

    # 2. Tailscale. A ping makes it establish (and report) its best path: "via <lan-ip>:<port>" when
    #    the two machines can reach each other directly, "via DERP(...)" when only a relay works.
    ts=$(command -v tailscale.exe || command -v tailscale || true)
    if [ -n "$ts" ]; then
        pong=$("$ts" ping -c 1 --timeout 3s "$name" 2>/dev/null | tr -d '\r' | grep -m1 '^pong' || true)
        tsip=$(printf '%s' "$pong" | sed -n 's/^pong from [^ ]* (\([0-9.]*\)).*/\1/p')
        via=$(printf '%s' "$pong" | sed -n 's/.* via \([0-9.]*\):[0-9]* .*/\1/p')
        if [ -n "$via" ] && is_private "$via"; then
            echo "robot: $via (Tailscale's direct path to $name; mDNS did not answer)" >&2
            echo "$via"
            exit 0
        fi
        if [ -n "$tsip" ]; then
            echo "robot: $tsip (Tailscale address of $name: no direct LAN path, so traffic may be relayed)" >&2
            echo "$tsip"
            exit 0
        fi
    fi

    echo "error: could not find the robot. Nothing answered for $name.local on this network, and Tailscale could not reach '$name'. Check it is powered and online (cat /sys/class/net/eth0/carrier, tailscale status on the robot), or set JETROVER_HOST to an address." >&2
    exit 1

# Point both Unity editors' Play mode at the robot's current address: updates RemoteHost in each project's per-machine jetrover_connection.json override (created from the Bridge default if missing) -- no rebuild. Windows side only. The Galaxy headset gets the same with `just push-galaxy-config` discover=false points it at this address only, as push-galaxy-config's does (use it for Isaac)
[group('headset (Galaxy XR)')]
unity-robot-host host=default_jetrover_host discover="true":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{host}}")
    winuser=$(cmd.exe /c 'echo %USERNAME%' 2>/dev/null | tr -d '\r\n')
    for proj in TeleopVR TeleopXR; do
        settings=unity/$proj/ProjectSettings/ProjectSettings.asset
        company=$(grep -m1 'companyName:' "$settings" | sed 's/.*companyName: *//' | tr -d '\r')
        product=$(grep -m1 'productName:' "$settings" | sed 's/.*productName: *//' | tr -d '\r')
        dir="/mnt/c/Users/$winuser/AppData/LocalLow/$company/$product"
        mkdir -p "$dir"
        python3 - "$dir/jetrover_connection.json" "$host" "$proj" "{{discover}}" <<'PY'
    import json, os, sys
    path, host, proj, discover = sys.argv[1:5]
    # The override replaces the whole config, so keep an existing one's other fields.
    src = path if os.path.exists(path) else "unity/Teleop.Bridge/Runtime/Resources/jetrover_connection.json"
    cfg = json.load(open(src, encoding="utf-8"))
    old = cfg.get("RemoteHost")
    cfg["RemoteHost"] = host
    # discover=false: this address only. For Isaac, so Play mode never finds the real JetRover over Tailscale instead.
    cfg["DiscoverRobot"] = discover != "false"
    json.dump(cfg, open(path, "w", encoding="utf-8"), indent=2)
    print(f"{proj}: RemoteHost {old} -> {host}, discovery {'on' if cfg['DiscoverRobot'] else 'OFF'}  ({path})")
    PY
    done

# The headset's ROBOT OFF from the PC (docs/adr/0023 decision 5): RobotHost parks the arm at its rest pose (jetrover_rest_pose_deg, along its own collision-checked path at its park speed, a few seconds) and then switches torque off, so it rests unpowered. Prints the park's progress; exits non-zero if RobotHost refuses (the reason is printed: a silent servo board, a path that would collide, ...). THE ARM MOVES: someone watching, its workspace clear. Turn the headset off first, or it asks for torque back. Needs a RobotHost with park and relax (just deploy-robothost)
[group('robot: moves the arm (someone watching)')]
robot-off remote_host=default_jetrover_host:
    cd core && dotnet run --project Teleop.Eval -- arm-power --request relax --remote-host $(just _robot-host "{{remote_host}}")

# Torque back on, the arm holding where it is (the counterpart of just robot-off; the headset's ROBOT ON does the same before its first command). Nothing moves, but the servos stiffen: an arm resting on its support stays there
[group('robot: moves the arm (someone watching)')]
robot-on remote_host=default_jetrover_host:
    cd core && dotnet run --project Teleop.Eval -- arm-power --request hold --remote-host $(just _robot-host "{{remote_host}}")

# Move the real JetRover arm to a Cartesian target (wrist frame, meters) and hold, e.g. `just move-arm 0.15 0 0.08` -- requires Teleop.RobotHost running on the Jetson and a human watching the hardware
[group('robot: moves the arm (someone watching)')]
move-arm x y z gripper="0" remote_host=default_jetrover_host remote_port="6000" local_port="6001":
    cd core && dotnet run --project Teleop.Eval -- move-arm \
        --x {{x}} --y {{y}} --z {{z}} --gripper {{gripper}} \
        --remote-host $(just _robot-host "{{remote_host}}") --remote-port {{remote_port}} --local-port {{local_port}} \
        --confirm-hardware-motion

# Drive the real arm through a scripted session of joint moves, the way the headset does but with no headset (docs/adr/0021's joint-drive), e.g. `just joint-drive steps 6 120`: script waypoints (smooth, teleop-like moves with pauses) or steps (one joint at a time jumps and holds: what sysid needs to see the servo's speed limit and lag), at speed rad/s (the headset slider's range, up to 6), for seconds. Limits: the IK's joint ranges less margin_deg at each end, and every pose is checked against the collision model before anything moves; it starts by moving slowly from wherever the arm is to the model's home, and ends there. It holds the arm where it is and exits non-zero when you press Enter (Ctrl+C does not reach the Windows dotnet under WSL), on a stall, or when the joint-state stream has been missing or thin for 3 s of any 10 s (a lost robot, or the headset app on the port too); a shorter Wi-Fi stall only pauses it. Close the headset app first: two senders on the joint port fight. To record it, use just record-drive. Someone watches the arm, with the space around it clear (the model knows only the robot's own body and the floor)
[group('robot: moves the arm (someone watching)')]
joint-drive script speed seconds="300" seed="1" margin_deg="15" remote_host=default_jetrover_host:
    cd core && dotnet run --project Teleop.Eval -- joint-drive --script {{script}} --speed {{speed}} --seconds {{seconds}} \
        --seed {{seed}} --margin-deg {{margin_deg}} --remote-host $(just _robot-host "{{remote_host}}") --confirm-hardware-motion

# Record one take of a scenario with the arm driving itself, as the headset's RECORD button would (docs/adr/0033, docs/adr/0036), e.g. `just record-take free-play waypoints 1.5 60`: joint-drive with --take, so RobotHost records it as a take (RECORD on the robot needs deploy-robothost's --scenarios), the camera goes in it, and the GPU machine copies it and adds it to the scenario's LeRobot dataset. MOVES THE REAL ARM: someone watches, the space around it clear, the headset app closed. The take starts once the arm is read and before anything moves, and is kept on every way out, Enter included; a take that cannot start leaves the arm where it is
[group('robot: moves the arm (someone watching)')]
record-take scenario script="waypoints" speed="1.5" seconds="60" seed="1" remote_host=default_jetrover_host:
    cd core && dotnet run --project Teleop.Eval -- joint-drive --script {{script}} --speed {{speed}} --seconds {{seconds}} --seed {{seed}} \
        --remote-host "$(cd .. && just _robot-host "{{remote_host}}")" --take "{{scenario}}" --confirm-hardware-motion

# What just joint-drive would do, planned from the model's home pose -- sends nothing, needs no robot: the envelope (the IK's joint ranges less margin_deg), the moves, the range of targets and the fastest commanded motion
[group('robot: checks and diagnostics (nothing moves)')]
joint-drive-preview script speed seconds="300" seed="1" margin_deg="15":
    cd core && dotnet run --project Teleop.Eval -- joint-drive --script {{script}} --speed {{speed}} --seconds {{seconds}} \
        --seed {{seed}} --margin-deg {{margin_deg}} --dry-run

# What the wrist camera's scan would do, planned from the model's home pose -- sends nothing, needs no robot (docs/adr/0040 amendment 1): script scan (three rings of viewpoints over the table in front, yaws -60..60 every 20 degrees) or handeye (three rings aimed at the ChArUco board lying on the table at `board` x,y metres in the base frame, yaws -20..20 every 10, each ring's middle tilted up and down), every pose and path checked against the collision model with the camera added to the wrist and nothing lower than objects of object_height_cm on the table; speed is the peak joint speed, at most 0.5 rad/s. Prints every viewpoint (joints, wrist and camera positions, where its axis meets the table, the range) and what it left out, and draws a top and a side view to `plot` (an SVG; open it in a browser) for the user to approve before the arm moves. camera_mount overrides the camera's place on the wrist: x,y,z metres in the wrist link's frame and its pitch below the link in degrees (default the twin's: 0.10,0,0.05,20.6)
[group('robot: checks and diagnostics (nothing moves)')]
scan-preview script="scan" speed="0.4" seconds="300" object_height_cm="15" board="0.36,0" camera_mount="" plot="recordings/scan/preview.svg":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{script}}" in scan|handeye) ;; *) echo "error: script is scan or handeye" >&2; exit 1 ;; esac
    mkdir -p "$(dirname "{{plot}}")"
    plot=$(realpath -m "{{plot}}")
    case "$(uname -r)" in *microsoft*) plot=$(wslpath -w "$plot") ;; esac # the Windows dotnet needs a Windows path
    extra=(); [ "{{script}}" = handeye ] && extra+=(--board "{{board}}"); [ -n "{{camera_mount}}" ] && extra+=(--camera-mount "{{camera_mount}}")
    # SCAN_YAW_MIN: no viewpoint further right than this yaw (default -60, never wider): the column, when the robot's place is unmeasured.
    [ -n "${SCAN_YAW_MIN:-}" ] && { extra+=(--scan-yaw-min "$SCAN_YAW_MIN"); echo "SCAN_YAW_MIN: no viewpoint further right than yaw $SCAN_YAW_MIN deg"; }
    cd core && dotnet run --project Teleop.Eval -- joint-drive --script {{script}} --speed {{speed}} --seconds {{seconds}} --object-height-cm {{object_height_cm}} \
        "${extra[@]}" --dry-run --plot "$plot"

# The wrist camera's scan or hand-eye sweep on the REAL arm, recorded as a take of `scenario` (docs/adr/0040 amendment 1, docs/adr/0033): the plan just scan-preview shows with the same arguments, planned from where the arm is (it first moves slowly to the model's home), every pose and path checked against the collision model with the camera on the wrist and nothing lower than objects of object_height_cm, at most 0.5 rad/s, holding still at each viewpoint for the cameras. MOVES THE REAL ARM: someone watches, the space around it clear, the headset app closed, the DaBai's cable with slack along the arm. The scenario must be in the robot's list (just robot-scenarios-set); RobotHost records the joints, and the cameras are recorded by just femto-record started first. Enter stops the arm where it is
[group('robot: moves the arm (someone watching)')]
scan-take scenario script="scan" speed="0.4" seconds="300" object_height_cm="15" board="0.36,0" camera_mount="" remote_host=default_jetrover_host:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{script}}" in scan|handeye) ;; *) echo "error: script is scan or handeye" >&2; exit 1 ;; esac
    extra=(); [ "{{script}}" = handeye ] && extra+=(--board "{{board}}"); [ -n "{{camera_mount}}" ] && extra+=(--camera-mount "{{camera_mount}}")
    # SCAN_YAW_MIN: no viewpoint further right than this yaw (default -60, never wider): the column, when the robot's place is unmeasured.
    [ -n "${SCAN_YAW_MIN:-}" ] && { extra+=(--scan-yaw-min "$SCAN_YAW_MIN"); echo "SCAN_YAW_MIN: no viewpoint further right than yaw $SCAN_YAW_MIN deg"; }
    host=$(just _robot-host "{{remote_host}}")
    cd core && dotnet run --project Teleop.Eval -- joint-drive --script {{script}} --speed {{speed}} --seconds {{seconds}} --object-height-cm {{object_height_cm}} \
        "${extra[@]}" --remote-host "$host" --take "{{scenario}}" --confirm-hardware-motion

# Copy one take of `scenario` from the robot to recordings/takes/<scenario>/<take>/ on this machine, e.g. a hand-eye sweep's joints for robot/femto/handeye_calibrate.py --take. take is a folder name (20261220T185905Z-take001) or newest. Refuses a take RobotHost has not closed yet (no files.sha256: it closes one a few seconds after the drive ends) unless open=true, and checks the copy against files.sha256. Moves nothing and changes nothing on the robot
[group('robot: checks and diagnostics (nothing moves)')]
robot-take-fetch scenario take="newest" open="false" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{scenario}}" in ""|*[!A-Za-z0-9_-]*) echo "error: scenario is a name from just robot-scenarios" >&2; exit 2 ;; esac
    case "{{take}}" in ""|*[!A-Za-z0-9_-]*) echo "error: take is a folder name like 20261220T185905Z-take001, or newest" >&2; exit 2 ;; esac
    host="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    root=/home/jetson/recordings/scenarios/{{scenario}}
    take="{{take}}"
    if [ "$take" = newest ]; then
        take=$(ssh -o BatchMode=yes "$host" "ls -d $root/*-take* 2>/dev/null | sort | tail -1")
        [ -n "$take" ] || { echo "error: no take of {{scenario}} on the robot" >&2; exit 1; }
        take=$(basename "$take")
    fi
    ssh -o BatchMode=yes "$host" "test -d $root/$take" || { echo "error: no take $take of {{scenario}} on the robot" >&2; exit 1; }
    if ! ssh -o BatchMode=yes "$host" "test -f $root/$take/files.sha256"; then
        [ "{{open}}" = true ] || { echo "error: $take is still open on the robot (no files.sha256); open=true copies it anyway" >&2; exit 1; }
        echo "warning: $take is open (no files.sha256): copied unchecked"
    fi
    dest=recordings/takes/{{scenario}}
    mkdir -p "$dest"
    ssh -o BatchMode=yes "$host" "tar -C $root -cf - $take" | tar -C "$dest" -xf -
    if [ -f "$dest/$take/files.sha256" ]; then (cd "$dest/$take" && sha256sum --quiet -c files.sha256) && echo "checksums match"; fi
    echo "$dest/$take ($(du -sh "$dest/$take" | cut -f1))"

# Interactively author a new RobotArmProfile JSON (docs/adr/0011); answers prompts from the terminal, e.g. `just build-profile`
[group('robot: profiles')]
build-profile output="" force="false":
    cd core && dotnet run --project Teleop.Eval -- build-profile \
        {{ if output != "" { "--output " + output } else { "" } }} \
        {{ if force == "true" { "--force" } else { "" } }}

# Regenerate core/RobotProfiles/fr3-duo.json (and the byte-identical copies in trainer/contract/profiles/ and the headset's Bridge Resources) and its collision model fr3-duo.collision.json (fit-capsules: one capsule per link from the URDF's collision meshes, docs/adr/0026 amendment) from the vendored URDF (docs/adr/0026 decision 3) -- never edit that file by hand. Ids: left arm 1-7 + hand 8, right arm 11-17 + hand 18. The URDF has no acceleration or jerk limits, so Franka's published FR3 figures are given here (10 rad/s^2, 5000 rad/s^3); Teleop.Eval.Tests' ImportUrdfCommandTests repeats these arguments and requires the committed bytes, so change both together
[group('robot: profiles')]
import-fr3-profile:
    cd core && dotnet run --project Teleop.Eval -- import-urdf \
        --urdf ../robot/franka/fr3_duo/urdf/fr3_duo.urdf --out RobotProfiles/fr3-duo.json --name fr3-duo \
        --arm left:left_fr3v2_hand_tcp:1 --arm right:right_fr3v2_hand_tcp:11 \
        --gripper left:left_fr3v2_finger_joint1:8 --gripper right:right_fr3v2_finger_joint1:18 \
        --acceleration 10 --jerk 5000 \
        --upstream frankarobotics/franka_description@7aeeddc449edf8d62b594f9e36a81da53e7796f9
    cp core/RobotProfiles/fr3-duo.json trainer/contract/profiles/fr3-duo.json
    cd core && dotnet run --project Teleop.Eval -- fit-capsules --urdf ../robot/franka/fr3_duo/urdf/fr3_duo.urdf \
        --profile RobotProfiles/fr3-duo.json --out RobotProfiles/fr3-duo.collision.json --margin 0.01
    # The headset's copies (docs/adr/0029): Unity loads only what is under the project; BridgeResourcesTests holds them to these.
    cp core/RobotProfiles/fr3-duo.json unity/Teleop.Bridge/Runtime/Resources/fr3_duo_profile.json
    cp core/RobotProfiles/fr3-duo.collision.json unity/Teleop.Bridge/Runtime/Resources/fr3_duo_collision.json

# ---- the simulated FR3 Duo (docs/adr/0026, 0027): nothing real moves ----

fr3_sim_recordings := "recordings/fr3-sim"

# RobotHost on this PC against a SIMULATED FR3 Duo (docs/adr/0027): core/RobotProfiles/fr3-duo.json, Core's trajectory shaper at 1 kHz, a second-order tracking lag of track_hz, readings with noise_rad of seeded noise. Joint port 6002 and discovery 6005, as on the robot, so the headset and the Eval tools talk to it as they would to a robot (just fr3-sim-drive, just joint-probe remote_host=127.0.0.1). Sessions the headset commands are recorded automatically into recordings/fr3-sim (teleop-session v2, source sim-host); the uplink control file is recordings/fr3-sim/.uplink. Enter stops it. Moves nothing real
[group('fr3 (simulated)')]
fr3-sim-host track_hz="20" noise_rad="0" seed="1" port="6002" discovery_port="6005" scene="fr3-duo-bench" scene_seed="auto":
    mkdir -p {{fr3_sim_recordings}}
    cd core && dotnet run --project Teleop.RobotHost -- --profile-path RobotProfiles/fr3-duo.json --joint-local-port {{port}} --backend sim \
        --sim-track-hz {{track_hz}} --sim-noise-rad {{noise_rad}} --sim-seed {{seed}} --discovery-port {{discovery_port}} \
        --collision-model RobotProfiles/fr3-duo.collision.json \
        {{ if scene == "none" { "" } else { "--scene Scenes/" + scene + ".json --scene-seed " + scene_seed } }} \
        --record-control ../{{fr3_sim_recordings}}/.active --auto-record --auto-record-root ../{{fr3_sim_recordings}} \
        --uplink-control ../{{fr3_sim_recordings}}/.uplink

# Check the world a RobotHost streams (docs/adr/0031 amendment 2), as the headset sees it (Teleop.Eval world-probe): the status names this scene file, every object is posed within 2 s, world frames come at 50 +-5 Hz, and, given the seed, the poses are that seed's layout; new_layout=true then asks for NEW LAYOUT and checks layout 2 arrives; resize=id:factor[:expected] asks to resize one object (docs/adr/0034 amendment 6) and checks the sizes and its new height. Sends no joint command, so no arm moves. Against `just fr3-sim-host scene_seed=7` (another terminal): `just fr3-world-probe 127.0.0.1 7 true`; against Isaac, its address
[group('fr3 (simulated)')]
fr3-world-probe remote_host="127.0.0.1" seed="" new_layout="false" seconds="3" scene="fr3-duo-bench" move="" resize="":
    cd core && dotnet run --project Teleop.Eval -- world-probe --remote-host {{remote_host}} --scene Scenes/{{scene}}.json --seconds {{seconds}} \
        {{ if seed == "" { "" } else { "--seed " + seed } }} {{ if new_layout == "true" { "--new-layout" } else { "" } }} \
        {{ if move == "" { "" } else { "--move " + move } }} {{ if resize == "" { "" } else { "--resize " + resize } }}

# Drive the simulated FR3 Duo of a running just fr3-sim-host (in another terminal) through seeded joint-space waypoints at 48 Hz (Teleop.Eval chain-drive): every joint within +-amplitude rad of where it starts, the hands toggling; Enter stops it, back at the start. Simulated robots only: chain-drive refuses a real one until the serial-chain collision model exists (docs/adr/0026 decision 5)
[group('fr3 (simulated)')]
fr3-sim-drive seconds="60" seed="1" amplitude="0.5" remote_host="127.0.0.1":
    cd core && dotnet run --project Teleop.Eval -- chain-drive --simulated-robot --remote-host {{remote_host}} \
        --seconds {{seconds}} --seed {{seed}} --amplitude-rad {{amplitude}}

# Long synthetic teleoperation sessions of the FR3 Duo, headless (Teleop.Eval chain-ik-stress, docs/adr/0029 amendment 8): a scripted operator reaches all over a person's reach with the grips people use (palm down, forward, palm in, wrist rolls), holds, loses tracking, lets go and reaches beyond the robot, through the headset's absolute mapping and SerialChainTeleop at 90 Hz. A slow multi-start solve says which targets were reachable; prints how often each arm was off a reachable target, how long it took to reach a target once the hand stopped, the recovery's work, and every episode where a reachable target the hand held stayed unreached (stuck) or the gripper pointed more than 30 degrees off (wrong way). Exits 1 on any episode. Extra args pass through: --set RecoverAfterSeconds=0 (compare without recovery), --trace arm:from:to (every frame), --show n. Touches no robot
[group('fr3 (simulated)')]
fr3-ik-stress seconds="300" seeds="1-5" *args:
    cd core && dotnet run --project Teleop.Eval -c Release -- chain-ik-stress --seconds {{seconds}} --seeds {{seeds}} {{args}}

# The headset's two-hand operator (docs/adr/0029) with scripted hands, against a running just fr3-sim-host (another terminal): the same SerialChainJointLink and SerialChainTeleop the Galaxy XR runs, over the real socket. Grabs with both hands, moves them reach_m for 2 s, holds 2 s, and passes when each measured tool is within tolerance_mm of its clutch target, the left gripper closed, nothing blocked and the prediction within 1 deg at p95 (each reading against what the twin showed for its instant). headset=true says Headset in the heartbeat, so RobotHost records the session as it would the Galaxy XR's. Simulated robots only
[group('fr3 (simulated)')]
fr3-teleop-probe reach_m="0.08" tolerance_mm="3" predictor="franka-replay" headset="false" remote_host="127.0.0.1":
    cd core && dotnet run --project Teleop.Eval -- chain-teleop-probe --simulated-robot --remote-host {{remote_host}} \
        --reach-m {{reach_m}} --tolerance-mm {{tolerance_mm}} --predictor {{predictor}} {{ if headset == "true" { "--as-headset" } else { "" } }}

# Record one scripted session on the simulated FR3 Duo (a running just fr3-sim-host): opens recordings/fr3-sim/<UTC>-<label>/ with a teleop-session v2 session.json (source sim-host) and the profile, runs chain-drive into its operator.jlog, then closes it (stoppedUtc, files.sha256). Its arm is simulated and is never the robot's (docs/adr/0027 decision 6)
[group('fr3 (simulated)')]
fr3-sim-record label seconds="60" seed="1" amplitude="0.5" network="lan":
    #!/usr/bin/env bash
    set -euo pipefail
    root={{fr3_sim_recordings}}
    mkdir -p "$root"
    [ -s "$root/.active" ] && { echo "error: a session is already recording ($(cat "$root/.active"))" >&2; exit 1; }
    id="$(date -u +%Y%m%dT%H%M%SZ)-{{label}}"
    dir="$root/$id"
    mkdir -p "$dir"
    cp core/RobotProfiles/fr3-duo.json "$dir/robot-profile.json"
    python3 - "$dir/session.json" "$id" "{{label}}" "{{network}}" "{{seed}}" "{{amplitude}}" "$(sha256sum core/RobotProfiles/fr3-duo.json | cut -d' ' -f1)" "$(git rev-parse HEAD)" "$([ -n "$(git status --porcelain -- core)" ] && echo true || echo false)" <<'PY'
    import datetime, json, sys
    path, sid, label, network, seed, amplitude, profile_sha, sha, dirty = sys.argv[1:]
    json.dump({
        "format": "teleop-session", "version": 2, "id": sid, "source": "sim-host", "label": label,
        "startedUtc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "conditions": {
            "speedSliderRadPerSec": "none",
            "load": {"kind": "none", "payloadGrams": 0},
            "network": {"uplinkProfile": network, "uplinkSeed": 0, "addedDelayMs": 0},
            "motion": "chain-drive:waypoints", "operator": "chain-drive seed " + seed + " amplitude " + amplitude,
        },
        "builds": {"robothost": {"sha": sha, "dirty": dirty == "true"}},
        "robotProfile": "fr3-duo", "robotProfileSha256": profile_sha,
        "notes": "the simulated FR3 Duo (Fr3SimBackend, just fr3-sim-host); its arm is simulated and is never the robot's",
    }, open(path, "w"), indent=2)
    PY
    if [ "{{network}}" != "lan" ]; then printf '%s 1\n' "{{network}}" > "$root/.uplink"; sleep 1; fi
    printf '%s\n' "../$dir" > "$root/.active"
    sleep 1
    status=0
    (cd core && dotnet run --project Teleop.Eval -- chain-drive --simulated-robot --seconds {{seconds}} --seed {{seed}} \
        --amplitude-rad {{amplitude}} --operator-log "../$dir/operator.jlog" --session-id "$id") || status=$?
    rm -f "$root/.active" "$root/.uplink"
    for i in $(seq 1 40); do tail -n 1 "$dir/robothost.jlog" 2>/dev/null | grep -q '^END|' && break; sleep 0.25; done
    python3 - "$dir/session.json" <<'PY'
    import datetime, json, sys
    meta = json.load(open(sys.argv[1]))
    meta["stoppedUtc"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    json.dump(meta, open(sys.argv[1], "w"), indent=2)
    PY
    (cd "$dir" && sha256sum session.json robot-profile.json *.jlog > files.sha256)
    for f in "$dir"/*.jlog; do printf '%-16s %8s lines  %s\n' "$(basename "$f")" "$(wc -l < "$f")" "$(tail -n 1 "$f" | cut -c1-60)"; done
    echo "recorded $dir (chain-drive exit $status)"
    exit $status

# Phase-3 cross-machine ClockSync diagnostic against an already-running Teleop.RobotHost -- moves the real arm once and holds; a human must be watching the hardware
[group('robot: moves the arm (someone watching)')]
clocksync-check remote_host=default_jetrover_host remote_port="6000" local_port="6001" rate_hz="20" duration_seconds="20":
    cd core && dotnet run --project Teleop.Eval -- clocksync-check \
        --remote-host $(just _robot-host "{{remote_host}}") --remote-port {{remote_port}} --local-port {{local_port}} \
        --rate-hz {{rate_hz}} --duration-seconds {{duration_seconds}} \
        --confirm-hardware-motion

# Redeploy everything on the robot from this checkout, in one go, and check it came up: Core's gates (checks=false skips them), robot/ros (built and tested on the Jetson before its two services restart), RobotHost (after the ROS services, so it connects to the fresh relay), the camera sender, then robot-ros-diff, joint-probe and robot-status. Stops at the first failure. Restarts the servo driver, so someone must be at the robot
[group('robot: deploy and restart (someone at the robot)')]
deploy-robot checks="true":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{checks}}" in true|false) ;; *) echo "error: checks must be true or false, got '{{checks}}'" >&2; exit 1 ;; esac
    step() { echo; echo "=== $*"; }
    if [ "{{checks}}" = "true" ]; then step "1/5 Core's gates (test, verify, audit)"; just core-check; fi
    # Resolve the robot once, so every step talks to the same address.
    export JETROVER_HOST="$(just _robot-host "${JETROVER_HOST:-auto}")"
    step "2/5 ROS workspace (robot/ros): build and test on the Jetson, then switch and restart"; just deploy-ros
    step "3/5 Teleop.RobotHost"; just deploy-robothost
    step "4/5 Teleop.CameraHost"; just deploy-camerahost
    step "5/5 Checks"; just robot-ros-diff; just joint-probe; just robot-status
    echo; echo "Robot redeployed from $(git rev-parse --short HEAD) at $JETROVER_HOST."

# Publish Teleop.RobotHost for the Jetson (linux-arm64), copy it over, and restart its systemd service -- needs passwordless ssh/scp; does NOT touch the Jetson's ROS 2 nodes, see robot/systemd/README.md. It runs recording whenever the headset commands the robot (--auto-record, docs/adr/0023; robot/README.md) unless auto_record=false, and parks then relaxes the arm on the headset's ROBOT OFF at rest_pose_deg (default jetrover_rest_pose_deg, docs/adr/0023 decision 5). Relay wire v5: deploy the ROS side too (just deploy-ros, or just deploy-robot for both). recon=true (the default) adds the scene scan's folder ~/recon, scan port 6006 and joint observer port 6010 (docs/recon-scan-delivery.md; RECON_MAX_MBPS / RECON_BUSY_MBPS override the scan port's rates)
[group('robot: deploy and restart (someone at the robot)')]
deploy-robothost remote_host=default_jetrover_host remote_user="jetson" operator_host=default_operator_host max_direction_magnitude="" profile_path="" pulses_per_second="" auto_record="true" rest_pose_deg=jetrover_rest_pose_deg park_contact_deg=jetrover_park_contact_deg scenario_free_gb="8:4" recon="true":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{auto_record}}" in true|false) ;; *) echo "error: auto_record must be true or false, got '{{auto_record}}'" >&2; exit 1 ;; esac
    host=$(just _robot-host "{{remote_host}}")
    cd core
    stamp=$(date +%Y%m%d-%H%M%S)
    remote_dir="robothost_deploy_${stamp}"
    # A relative path, not mktemp -d's /tmp/... -- dotnet here is the Windows SDK (see root
    # CLAUDE.md's Environment section), which doesn't resolve a WSL-native absolute path passed as
    # an argument (only the CWD gets translated), so -o would silently publish somewhere under
    # C:\tmp instead and leave this script tarring up an empty directory.
    publish_dir="_scratch_publish"
    archive=$(mktemp -u --suffix=.tar.gz)
    trap 'rm -f "$archive"; rm -rf "$publish_dir"' EXIT
    rm -rf "$publish_dir"
    echo "Publishing Teleop.RobotHost for linux-arm64..." >&2
    dotnet publish Teleop.RobotHost -c Release -r linux-arm64 --self-contained false -f net8.0 -o "$publish_dir"
    # The build every recorded session's session.json names (docs/adr/0021): ~/robothost_current/BUILD_INFO.
    printf '{"sha": "%s", "dirty": %s}\n' "$(git rev-parse HEAD)" "$([ -n "$(git status --porcelain --untracked-files=no -- .)" ] && echo true || echo false)" > "$publish_dir/BUILD_INFO"
    # The profile every automatic session copies (docs/adr/0023 decision 4), as record-start copies
    # core/RobotProfiles/jetrover.json: ~/robothost_current/robot-profile.json.
    cp RobotProfiles/jetrover.json "$publish_dir/robot-profile.json"
    tar czf "$archive" -C "$publish_dir" .
    echo "Copying to {{remote_user}}@$host:~/${remote_dir}..." >&2
    # scp, unlike ssh, needs an IPv6 literal in brackets to tell the address from the path.
    case "$host" in *:*) scp_dest="{{remote_user}}@[$host]" ;; *) scp_dest="{{remote_user}}@$host" ;; esac
    scp -o StrictHostKeyChecking=accept-new "$archive" "${scp_dest}:/tmp/${remote_dir}.tar.gz"
    extra_args=""
    if [ -n "{{max_direction_magnitude}}" ]; then extra_args="$extra_args --max-direction-magnitude {{max_direction_magnitude}}"; fi
    # The profile RobotHost converts angles with: profile_path, or else the jetrover.json this deploy copied (never the
    # C# built-in default, which goes stale when a servo is re-mounted: the shoulder, 2026-11-11). Sessions record the same file.
    extra_args="$extra_args --profile-path {{ if profile_path == "" { "/home/jetson/robothost_current/robot-profile.json" } else { profile_path } }}"
    # The fastest the servos may be told to move (pulses/s; the code default is 2200, about 9 rad/s).
    # The headset's speed slider asks for slower moves with every joint command, and RobotHost caps
    # those requests at this. Lower it to cap the slider; leave it empty to keep the default.
    if [ -n "{{pulses_per_second}}" ]; then extra_args="$extra_args --pulses-per-second {{pulses_per_second}}"; fi
    # Recording whenever the headset commands the robot (docs/adr/0023 decision 4; robot/README.md): RobotHost
    # opens a session on the first headset joint command after 30 s without one and closes it after 30 s
    # without; only a sender whose headset heartbeat is at most 5 s old counts, so joint-drive, move-arm
    # and other tools are never recorded automatically; manual sessions (record-start, the onboard pilot)
    # win. The thresholds keep their defaults (--auto-record-idle-seconds 30, --auto-record-max-minutes 60,
    # --auto-record-stop-free-gb 1, --auto-record-start-free-gb 2, --auto-record-driver-wait-seconds 15,
    # --auto-record-min-split-seconds 5, --auto-record-headset-seconds 5).
    # auto_record=false turns it off. With profile_path, the sessions copy that profile instead.
    # Park, then relax (docs/adr/0023 decision 5): ROBOT OFF on the headset parks the arm at the rest pose
    # (jetrover_rest_pose_deg above) at 0.5 rad/s, waits until every reading is within jetrover_park_tolerance_deg
    # (5 degrees: the servos settle about 3 short), then switches torque off; --park-speed-rad-per-sec and
    # --park-timeout-seconds (20) keep their defaults. An empty rest pose refuses every relax.
    rest_pose='{{rest_pose_deg}}'
    case "$rest_pose" in *[!0-9.,-]*) echo "error: rest_pose_deg must be comma-separated degrees, got '$rest_pose'" >&2; exit 1 ;; esac
    if [ -n "$rest_pose" ]; then extra_args="$extra_args --rest-pose-deg $rest_pose"; fi
    if [ -n "{{park_contact_deg}}" ]; then extra_args="$extra_args --park-contact-deg {{park_contact_deg}}"; fi
    park_tolerance='{{jetrover_park_tolerance_deg}}'
    # RobotHost refuses to start outside 0 < x <= 20, which would leave the robot without it after the restart below.
    case "$park_tolerance" in ''|*[!0-9.]*) park_tolerance=bad ;; esac
    awk -v t="$park_tolerance" 'BEGIN { exit !(t + 0 > 0 && t + 0 <= 20) }' \
        || { echo "error: JETROVER_PARK_TOLERANCE_DEG must be degrees above 0 and at most 20, got '{{jetrover_park_tolerance_deg}}'" >&2; exit 1; }
    extra_args="$extra_args --park-tolerance-deg $park_tolerance"
    # The headset's RECORD button (docs/adr/0033 amendment 1): takes into ~/recordings/scenarios/<scenario>/, the list
    # in its scenarios.txt. A take starts only with scenario_free_gb's first number of GB free and stops below the second
    # (the camera costs about 4.5 GB an hour), and RobotHost waits up to 30 s for CameraHost's camera.jlog trailer
    # (deploy-camerahost record=true) and lists camera/ in files.sha256. Every take becomes a LeRobot episode on the GPU
    # machine (docs/adr/0036) once it is copied there.
    case "{{scenario_free_gb}}" in [0-9]*:[0-9]*) ;; *) echo "error: scenario_free_gb is START:STOP in GB, e.g. 8:4" >&2; exit 1 ;; esac
    if [ "{{auto_record}}" = "true" ]; then
        extra_args="$extra_args --auto-record --build-info-robothost /home/jetson/robothost_current/BUILD_INFO --build-info-driver /home/jetson/teleop_ros_current/BUILD_INFO"
        if [ -z "{{profile_path}}" ]; then extra_args="$extra_args --auto-record-profile /home/jetson/robothost_current/robot-profile.json"; fi
        free='{{scenario_free_gb}}'
        extra_args="$extra_args --scenarios /home/jetson/recordings/scenarios --scenario-start-free-gb ${free%%:*} --scenario-stop-free-gb ${free##*:}"
        extra_args="$extra_args --auto-record-writer camera:30"
    fi
    # recon=true: the scene scan's parts (docs/recon-scan-delivery.md): the folder ~/recon the PC's recon recipes write
    # (status to the headset, re-scan requests, robothost.json), the scan port 6006 and the joint-state observer 6010
    # (ADR 0018 amendment 10). The scan port's rates are --recon-max-mbps 16 / --recon-busy-mbps 2 unless set here.
    case "{{recon}}" in true|false) ;; *) echo "error: recon must be true or false, got '{{recon}}'" >&2; exit 1 ;; esac
    if [ "{{recon}}" = "true" ]; then
        extra_args="$extra_args --recon-dir /home/jetson/recon --recon-port 6006 --joint-observer-port 6010"
        [ -n "${RECON_MAX_MBPS:-}" ] && extra_args="$extra_args --recon-max-mbps $RECON_MAX_MBPS"
        [ -n "${RECON_BUSY_MBPS:-}" ] && extra_args="$extra_args --recon-busy-mbps $RECON_BUSY_MBPS"
    fi
    # robothost-run.sh is the stable script teleop-robothost.service's ExecStart points at
    # (robot/systemd/teleop-robothost.service) -- regenerated on every deploy with this run's exact
    # args (including any optional extra_args), so redeploying never needs `systemctl
    # daemon-reload` or touching the unit file itself, only `systemctl restart`. This also sidesteps
    # the earlier pkill+nohup approach's self-inflicted-signal bug entirely (systemd owns the
    # process lifecycle instead of a hand-rolled pkill matching its own ancestor shell).
    # --remote-host is only where replies go before the first command arrives: Teleop.RobotHost
    # defaults to --reply-to sender and then replies to wherever each command came from, so a
    # changed operator address no longer needs a redeploy. Add `--reply-to fixed` to pin it.
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" "cat > /home/jetson/robothost-run.sh" <<EOF
    #!/bin/bash
    exec /home/jetson/.dotnet/dotnet /home/jetson/robothost_current/Teleop.RobotHost.dll \
        --local-port 6000 --remote-host {{operator_host}} --remote-port 6001 \
        --relay-socket /tmp/jetrover_relay.sock --local-relay-socket /tmp/teleop_robot_host.sock \
        --joint-local-port 6002 --record-control /home/jetson/recordings/.active \
        --uplink-control /home/jetson/recordings/.uplink --discovery-port 6005 ${extra_args}
    EOF
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" "
        set -e
        mkdir -p ~/${remote_dir}
        tar xzf /tmp/${remote_dir}.tar.gz -C ~/${remote_dir}
        chmod +x ~/${remote_dir}/Teleop.RobotHost
        ln -sfn ~/${remote_dir} ~/robothost_current
        chmod +x ~/robothost-run.sh
        sudo systemctl restart teleop-robothost
        sleep 2
        echo '--- teleop-robothost.service status ---'
        systemctl status teleop-robothost --no-pager -n 10
        echo '--- the recordings disk (takes need {{scenario_free_gb}} GB free to start:stop) ---'
        df -h /home/jetson/recordings | tail -1
    "

# Read-only: the camera sender's recent journal (teleop-camerahost.service) with its per-10 s [stats] lines, the video devices present, and the kernel's recent USB/camera events. Use it when the headset's feed freezes or cuts out
[group('robot: checks and diagnostics (nothing moves)')]
camera-logs lines="200" remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "systemctl status teleop-camerahost --no-pager -n 0; journalctl -u teleop-camerahost --no-pager -n {{lines}}; \
         echo '--- video devices'; ls -l /dev/video* 2>&1; ls -l /dev/v4l/by-id/ 2>&1; v4l2-ctl --list-devices 2>&1 | head -20; \
         echo '--- kernel USB/camera events (newest last)'; journalctl -k --no-pager -n 3000 | grep -iE 'usb|uvc|video' | tail -40"

# Read-only: RobotHost's recent journal (teleop-robothost.service): who it streams joint state to, the commands it receives and acts on, and anything it rejects. Use it when the headset connects but the arm doesn't move
[group('robot: checks and diagnostics (nothing moves)')]
robothost-logs lines="200" remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "systemctl status teleop-robothost --no-pager -n 0; journalctl -u teleop-robothost --no-pager -n {{lines}}"

# Read-only: the ROS side's recent journals, the servo bus driver (jetrover-arm-control) and the relay between it and RobotHost (jetrover-relay). Python buffers their stdout, so a quiet log is not proof of a quiet driver
[group('robot: checks and diagnostics (nothing moves)')]
arm-logs lines="100" remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "for u in jetrover-arm-control jetrover-relay; do echo \"=== \$u\"; journalctl -u \$u --no-pager -n {{lines}}; done"

# Read-only: the ROS link between the relay and the servo driver. The topics each side publishes and subscribes to, the services' environment (the CLI runs with ROS_LOCALHOST_ONLY=1 as they do; a mismatch makes it see no messages), the live topic list, and for a few seconds each how often messages actually flow. Use it when RobotHost logs commands but the arm doesn't move
[group('robot: checks and diagnostics (nothing moves)')]
ros-check seconds="4" remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "r=/home/jetson/teleop_ros_current; [ -d \$r/src ] || r=/home/jetson/projects/jetrover-teleop-ros; src=\$r/src; echo \"--- topics in the source (\$r)\"; grep -rn -E 'create_publisher|create_subscription' \$src --include=*.py | sed \"s|\$src/||\" | head -30; \
         echo '--- service environment'; for u in jetrover-arm-control jetrover-relay; do echo \"\$u: \$(systemctl show -p Environment --value \$u)\"; grep -h -E 'ExecStart|Environment' /etc/systemd/system/\$u.service; done; \
         source /opt/ros/foxy/setup.bash; export ROS_LOCALHOST_ONLY=1; echo \"--- this CLI (as the services): ROS_LOCALHOST_ONLY=\$ROS_LOCALHOST_ONLY ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-unset}\"; \
         echo '--- live topics'; timeout 10 ros2 topic list 2>&1; \
         for t in \$(timeout 10 ros2 topic list 2>/dev/null | grep -v -E '^/(rosout|parameter_events)\$'); do echo \"--- \$t\"; timeout {{seconds}} ros2 topic hz \$t 2>&1 | tail -2; done; true"

# Read-only: the servo controller board's serial link. Lists the serial devices present, the ones jetrover-arm-control holds open (a "(deleted)" one means the board re-enumerated after a reset or brown-out and the driver still holds the dead port), and the kernel's recent serial USB events. Use it when commands arrive but the arm doesn't move
[group('robot: checks and diagnostics (nothing moves)')]
robot-serial remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "echo '--- serial devices'; ls -l /dev/ttyUSB* /dev/ttyACM* /dev/ttyTHS* /dev/serial/by-id/ 2>&1; \
         echo '--- serial ports held by jetrover-arm-control and its children'; for p in \$(systemctl show -p MainPID --value jetrover-arm-control) \$(pgrep -f robot_controller_manager); do ls -l /proc/\$p/fd 2>/dev/null | grep -E 'tty|serial' | sed \"s/^/pid \$p: /\"; done; \
         echo '--- kernel serial USB events (newest last)'; journalctl -k --no-pager -n 5000 | grep -iE 'ch34|cdc_acm|ttyUSB|ttyACM|cp210|ftdi' | grep -v 'Modules linked in' | tail -30"

# Read-only: when the board has stopped answering (just joint-probe shows every motor sensed NO), find out which side is dead, without opening the serial port (opening it can reset the board and erase the evidence). Shows: the robot's uptime; the kernel's power and USB alarms since boot; the driver's threads and what each waits on; whether any bytes reach the driver over a few seconds; how often the board's own battery report and the servo feedback still arrive; and any receive errors in the driver's log. Run it while the fault is present, before any restart; then just robot-board-usb for the USB link below the driver
[group('robot: checks and diagnostics (nothing moves)')]
robot-board-diagnose seconds="6" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "SECONDS_TO_WATCH={{seconds}} bash -s" <<'REMOTE'
    echo "--- uptime: $(uptime)"
    echo '--- kernel: power, thermal and USB alarms since boot (newest last)'
    journalctl -k -b --no-pager | grep -iE 'soctherm|oc alarm|under.?volt|brown|throttl|over.?current|usb [0-9.-]+: (reset|disconnect|device descriptor|cannot|error)|cdc_acm.*(error|-71|-110|-32)|ttyACM' | grep -v -E 'Modules linked in|trip temperature|thermtrip|throttrip|parse_throttle|cooling device registered|probe successful|failed to register sensor' | tail -25
    echo '--- Jetson input power rails (ina3221, if present)'
    for f in /sys/bus/i2c/drivers/ina3221*/*/iio:device*/in_voltage*_input /sys/bus/i2c/drivers/ina3221*/*/iio:device*/rail_name_*; do [ -r "$f" ] && echo "$(basename "$f"): $(cat "$f")"; done 2>/dev/null | head -12
    echo '--- every start of the servo driver over the last three boots (each start reopens the serial port)'
    for b in -2 -1 0; do journalctl -b "$b" -u jetrover-arm-control --no-pager -o short 2>/dev/null | grep -E 'Started|-- Logs begin' | grep Started | sed "s/^/boot $b: /"; done | tail -30
    pid=$(pgrep -f 'lib/jetrover_arm_control/robot_controller_manager' | head -1)
    if [ -z "$pid" ]; then echo '--- the driver is not running'; exit 0; fi
    echo "--- driver pid $pid, started $(ps -o lstart= -p "$pid")"
    echo '--- its threads: name, state, kernel wait'
    for t in /proc/$pid/task/*; do printf '%-8s %-16s %s %s\n' "$(basename "$t")" "$(cat "$t/comm")" "$(awk '{print $3}' "$t/stat")" "$(cat "$t/wchan" 2>/dev/null)"; done
    echo "--- bytes the driver read and wrote over ${SECONDS_TO_WATCH} s (all its fds: serial and ROS sockets together)"
    read -r r1 w1 c1 < <(awk '/^rchar|^wchar|^syscr/{printf "%s ", $2}' /proc/$pid/io); sleep "$SECONDS_TO_WATCH"
    read -r r2 w2 c2 < <(awk '/^rchar|^wchar|^syscr/{printf "%s ", $2}' /proc/$pid/io)
    echo "read $((r2 - r1)) bytes, wrote $((w2 - w1)) bytes, $((c2 - c1)) read calls"
    source /opt/ros/foxy/setup.bash; export ROS_LOCALHOST_ONLY=1
    echo "--- messages in ${SECONDS_TO_WATCH} s: servo feedback, then the board's battery report (every 5 s when the board answers)"
    timeout "$SECONDS_TO_WATCH" ros2 topic echo /unity/robot/servo/feedback_array 2>/dev/null | grep -c '^data:' || true
    timeout "$SECONDS_TO_WATCH" ros2 topic echo /robot/battery 2>/dev/null | grep '^data:' | tail -2 || true
    echo '--- receive errors in the driver log since it started'
    journalctl -u jetrover-arm-control --no-pager --since "$(date -d "$(ps -o lstart= -p "$pid")" '+%Y-%m-%d %H:%M:%S')" | grep -iE 'verificatio|traceback|error|exception|END\.\.\.' | tail -15
    echo '--- py-spy stack of every driver thread (only if py-spy is installed)'
    command -v py-spy >/dev/null && py-spy dump --pid "$pid" 2>&1 | head -60 || echo 'py-spy not installed'
    REMOTE

# Read-only, for a board that has stopped answering (run it while the fault is present, after just robot-board-diagnose): looks below the driver, at the USB link to the board, without opening the serial port. Shows: when the fault began and what the whole robot logged in the 90 s before it, the battery and read times leading up to it; every process that has the board's port open (a second reader steals its bytes); ModemManager, brltty and serial gettys, which probe new ttyACM ports; the board's USB identity, speed and power management (autosuspend); its URB count over a few seconds; and, with usbmon, what actually crosses the wire: whether the board still accepts the driver's requests (bulk OUT completing) and whether it sends anything back (bulk IN). Needs passwordless sudo on the Jetson for the last two
[group('robot: checks and diagnostics (nothing moves)')]
robot-board-usb seconds="5" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "SECONDS_TO_WATCH={{seconds}} bash -s" <<'REMOTE'
    tty=/dev/ttyACM0
    echo "--- uptime: $(uptime)"
    echo '--- the fault: the first driver [stats] line of this boot where motor 1 read nothing'
    stats=$(journalctl -b -u jetrover-arm-control --no-pager -o short-iso | grep 'robot_controller_node.*\[stats')
    onset_line=$(echo "$stats" | grep -m1 'reads ok/missed/slowest 1:0/')
    if [ -z "$onset_line" ]; then
        echo 'none: every stats line this boot has motor 1 answering (the fault is not present, or began before the driver logged)'
    else
        onset=$(echo "$onset_line" | awk '{print $1}')
        echo "$onset_line" | cut -c1-260
        echo '--- the 12 stats lines before it: cycle rate, slowest reads, battery'
        echo "$stats" | grep -B12 -m1 'reads ok/missed/slowest 1:0/' | head -12 | \
            sed -E 's/.*\] \[stats ([0-9.]+s)\] cycles [0-9]+ \(([0-9.]+ Hz)\).*reads ok\/missed\/slowest (.*); commands ([0-9]+).*battery ([0-9]+ mV).*/\1 \2 | \3 | cmds \4 | \5/' | sed "s/^/  /"
        echo '--- every unit and the kernel, 90 s before the onset to 15 s after (driver and relay stats lines left out)'
        journalctl -b --no-pager -o short-iso --since "$(date -d "$onset - 90 sec" '+%Y-%m-%d %H:%M:%S')" --until "$(date -d "$onset + 15 sec" '+%Y-%m-%d %H:%M:%S')" | \
            grep -v -E '\[stats [0-9.]+s\]' | cut -c1-220 | tail -60
    fi
    echo "--- processes with $tty open (two readers on a tty split its bytes between them)"
    sudo -n true 2>/dev/null && SUDO='sudo -n' || { SUDO=''; echo '(no passwordless sudo: only this user'"'"'s processes are visible)'; }
    $SUDO find /proc/[0-9]*/fd -lname "$tty" 2>/dev/null | cut -d/ -f3 | sort -u | while read -r p; do echo "  pid $p: $(tr '\0' ' ' < /proc/$p/cmdline | cut -c1-150)"; done
    echo '--- services that probe or claim serial ports'
    for u in ModemManager brltty serial-getty@ttyACM0 nvgetty; do printf '  %-24s %s\n' "$u" "$(systemctl is-active "$u" 2>/dev/null)"; done
    echo "--- the board's USB device"
    intf=$(readlink -f /sys/class/tty/ttyACM0/device 2>/dev/null)
    if [ -z "$intf" ]; then echo "  $tty has no device in sysfs: it is not enumerated"; exit 0; fi
    dev=$(dirname "$intf")
    for f in idVendor idProduct manufacturer product serial speed busnum devnum version bMaxPower; do printf '  %-14s %s\n' "$f" "$(cat "$dev/$f" 2>/dev/null)"; done
    for f in control runtime_status autosuspend_delay_ms runtime_active_time runtime_suspended_time; do printf '  power/%-22s %s\n' "$f" "$(cat "$dev/power/$f" 2>/dev/null)"; done
    echo "  usbcore autosuspend default: $(cat /sys/module/usbcore/parameters/autosuspend 2>/dev/null) s"
    hub=$(dirname "$dev"); echo "  parent: $(basename "$hub") $(cat "$hub/product" 2>/dev/null), power/control $(cat "$hub/power/control" 2>/dev/null), runtime_status $(cat "$hub/power/runtime_status" 2>/dev/null)"
    echo "  configuration bmAttributes $(cat "$dev/bmAttributes" 2>/dev/null) (0x80: powered from USB, 0xc0: self-powered)"
    hubdesc=$(sudo -n lsusb -v -s "$(cat "$hub/busnum"):$(cat "$hub/devnum")" 2>/dev/null | grep -iE 'power switching|Ganged|Per-port|No power switching|wHubCharacteristic' | tr -s ' ' | tr '\n' ';')
    echo "  hub power switching: ${hubdesc:-unknown (no lsusb, or no sudo)}"
    echo "  siblings on that hub: $(for d in "$hub"/*-*; do [ -f "$d/idVendor" ] && printf '%s(%s) ' "$(basename "$d")" "$(cat "$d/product" 2>/dev/null)"; done)"
    u1=$(cat "$dev/urbnum"); sleep "$SECONDS_TO_WATCH"; u2=$(cat "$dev/urbnum")
    echo "  URBs submitted to it in ${SECONDS_TO_WATCH} s: $((u2 - u1)) (the driver writes ~120 requests/s when the board answers, ~1/s when every read times out)"
    echo "--- usbmon: ${SECONDS_TO_WATCH} s of the wire to bus $(cat "$dev/busnum") device $(cat "$dev/devnum")"
    if [ -z "$SUDO" ]; then echo '  skipped: needs sudo'; exit 0; fi
    $SUDO modprobe usbmon 2>/dev/null
    mountpoint -q /sys/kernel/debug || $SUDO mount -t debugfs none /sys/kernel/debug 2>/dev/null
    mon=/sys/kernel/debug/usb/usbmon/$(cat "$dev/busnum")u
    if ! $SUDO test -r "$mon"; then echo "  skipped: $mon is not there (usbmon not in this kernel?)"; exit 0; fi
    addr=$(printf ':%d:%03d:' "$(cat "$dev/busnum")" "$(cat "$dev/devnum")") # usbmon's text: Bo:1:005:2
    cap=$(mktemp); $SUDO timeout "$SECONDS_TO_WATCH" cat "$mon" > "$cap" 2>/dev/null
    grep -F "$addr" "$cap" > "$cap.dev"
    echo "  lines for this device: $(wc -l < "$cap.dev") (of $(wc -l < "$cap") on the bus)"
    awk '{ split($4, a, ":"); k = $3 " " a[1]; n[k]++; if ($3 == "C") { st[a[1] " status " $5]++; if ($5 == 0) bytes[a[1]] += $6 } }
         END { for (k in n) printf "  %-6s %d\n", k, n[k]; for (k in st) printf "  %s: %d\n", k, st[k]; for (k in bytes) printf "  %s bytes completed: %d\n", k, bytes[k] }' "$cap.dev" | sort
    echo '  (S = submitted, C = completed; Bo = to the board, Bi = from it, Ci/Co/Ii = control/interrupt. A Bi submitted and never completed means the board sends nothing; Bo never completing means it no longer accepts data)'
    echo '  first 12 lines:'; head -12 "$cap.dev" | cut -c1-140 | sed 's/^/    /'
    rm -f "$cap" "$cap.dev"
    REMOTE

# Read-only: the servo driver's [stats] lines (every 5 s: cycle rate, reads ok/missed/slowest per motor, commands, battery) and its starts, for each of the last `boots` boots, oldest first, each line prefixed by its boot offset. The journal persists across reboots (just robot-journal-persist), so this is the history to look for a pattern in the board going silent: uptime, read count, commands, battery at each onset
[group('robot: checks and diagnostics (nothing moves)')]
robot-driver-stats boots="6" remote_host=default_jetrover_host remote_user="jetson":
    @ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        'for b in $(seq -$(( {{boots}} - 1 )) 0); do journalctl -b "$b" --no-pager -o short-iso -u jetrover-arm-control 2>/dev/null | \
            grep -E "\[stats|Started|Stopping|Stopped" | sed "s/^/boot $b /"; journalctl -b "$b" --no-pager -o short-iso -n 1 2>/dev/null | sed "s/^/boot $b LAST /"; done'

# Read-only: everything the robot logged (every unit and the kernel) from `before` seconds before to `after` seconds after a moment of a past boot -- `at` is the robot's local time as journalctl prints it (e.g. "2026-10-25 22:58:18"), `boot` the boot offset (0 this boot, -1 the one before; just robot-driver-stats prints both). The driver's and relay's 5 s stats lines are left out unless stats=true
[group('robot: checks and diagnostics (nothing moves)')]
robot-journal-around at boot="0" before="120" after="20" stats="false" remote_host=default_jetrover_host remote_user="jetson":
    @ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        'journalctl -b {{boot}} --no-pager -o short-iso --since "@$(( $(date -d "{{at}}" +%s) - {{before}} ))" --until "@$(( $(date -d "{{at}}" +%s) + {{after}} ))" | \
            { if [ "{{stats}}" = true ]; then cat; else grep -v -E "\[stats [0-9.]+s\]"; fi; } | cut -c1-240'

# Nearly read-only: the board's serial line as its USB chip reports it, from the kernel's cdc_acm counters (TIOCGICOUNT) twice, `seconds` apart: framing, parity and overrun errors and breaks the chip has signalled since it enumerated, and the modem lines. A board whose transmit line is held low (unpowered, or a crashed controller) shows breaks and framing errors; an idle-high line shows none. Opening the port a second time asserts DTR and RTS, which this puts back (cleared) straight away; it sends nothing and does not disturb the driver's own open
[group('robot: checks and diagnostics (nothing moves)')]
robot-board-line seconds="5" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "sudo python3 - {{seconds}}" <<'PY'
    import fcntl, os, struct, sys, time
    TIOCMGET, TIOCMBIC, TIOCGICOUNT = 0x5415, 0x5417, 0x545D
    TIOCM = {"DTR": 0x002, "RTS": 0x004, "CTS": 0x020, "CD": 0x040, "RI": 0x080, "DSR": 0x100}
    NAMES = ("cts", "dsr", "rng", "dcd", "rx", "tx", "frame", "overrun", "parity", "brk", "buf_overrun")

    def icount(fd):
        raw = fcntl.ioctl(fd, TIOCGICOUNT, bytes(80))
        return dict(zip(NAMES, struct.unpack("11i", raw[:44])))

    def lines(fd):
        bits = struct.unpack("i", fcntl.ioctl(fd, TIOCMGET, bytes(4)))[0]
        return " ".join(f"{k} {int(bool(bits & v))}" for k, v in TIOCM.items())

    fd = os.open("/dev/ttyACM0", os.O_RDONLY | os.O_NONBLOCK | os.O_NOCTTY)
    try:
        print(f"modem lines just after opening: {lines(fd)}  (cdc_acm always reports CTS set)")
        fcntl.ioctl(fd, TIOCMBIC, struct.pack("i", TIOCM["DTR"] | TIOCM["RTS"]))
        print(f"after clearing DTR and RTS again: {lines(fd)}")
        try:
            first = icount(fd)
        except OSError as e:
            print(f"TIOCGICOUNT: {e} (this kernel's cdc_acm does not count line events)")
            sys.exit(0)
        print("counters since the chip enumerated: " + ", ".join(f"{k} {v}" for k, v in first.items()))
        time.sleep(float(sys.argv[1]))
        second = icount(fd)
        print(f"change over {sys.argv[1]} s: " + (", ".join(f"{k} +{second[k] - first[k]}" for k in NAMES if second[k] != first[k]) or "none"))
    finally:
        os.close(fd)
    PY

# Read-only: what the robot is made of, for hardware debugging -- the Jetson model and kernel, the USB tree, sound capture devices, where each network interface sits on the buses (a Wi-Fi behind the board's USB hub drops with it), how the servo driver's service is started (its environment: without PYTHONUNBUFFERED the board SDK's own prints, such as "Board Verificatio Failed", sit in a buffer and may never reach the journal), and every receive error, traceback or thread exit the driver logged over the last `boots` boots
[group('robot: checks and diagnostics (nothing moves)')]
robot-hw-inventory boots="10" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "BOOTS={{boots}} bash -s" <<'REMOTE'
    echo "--- model: $(tr -d '\0' < /proc/device-tree/model 2>/dev/null); kernel $(uname -r); $(head -1 /etc/nv_tegra_release 2>/dev/null)"
    echo '--- USB tree'; lsusb -t 2>/dev/null
    echo '--- USB devices'; lsusb 2>/dev/null
    echo '--- sound capture devices'; arecord -l 2>/dev/null || echo '(arecord not installed)'; cat /proc/asound/cards 2>/dev/null
    echo '--- sound playback devices'; aplay -l 2>/dev/null | grep -E '^card' || echo '(aplay not installed)'
    echo "--- python3 numpy: $(python3 -c 'import numpy; print(numpy.__version__)' 2>/dev/null || echo missing)"
    echo '--- serial ports: by-id and by-path names, the USB device behind each, who has it open'
    ls -l /dev/serial/by-id/ /dev/serial/by-path/ 2>/dev/null | grep -- '->' | sed 's/.* \([^ ]* -> .*\)/  \1/'
    for t in /dev/ttyTHS*; do
        users=$(sudo -n fuser "$t" 2>/dev/null | tr -s ' ')
        [ -n "$users" ] && for p in $users; do echo "  $t open by pid $p ($(systemctl status "$p" --no-pager 2>/dev/null | head -1 | cut -c1-80)): $(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -c1-160)"; done
    done
    for t in /dev/ttyUSB* /dev/ttyACM*; do
        [ -e "$t" ] || continue
        d=$(readlink -f "/sys/class/tty/$(basename "$t")/device/.." 2>/dev/null); [ -f "$d/idVendor" ] || d=$(dirname "$d")
        users=$(sudo -n fuser "$t" 2>/dev/null | tr -s ' ')
        echo "  $t: usb $(basename "$d") $(cat "$d/idVendor" 2>/dev/null):$(cat "$d/idProduct" 2>/dev/null) '$(cat "$d/product" 2>/dev/null)' serial '$(cat "$d/serial" 2>/dev/null)'; open by:${users:- nobody}"
        for p in $users; do echo "      pid $p: $(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -c1-120)"; done
    done
    echo '--- the vendor image: robot configuration (machine and lidar type) and what its launch files open'
    grep -hsE '^\s*export\s+(MACHINE_TYPE|LIDAR_TYPE|DEPTH_CAMERA_TYPE|CAMERA_TYPE|ASR_|LIDAR)' ~/.typerc ~/.bashrc ~/.zshrc /etc/environment 2>/dev/null | sed 's/^/  /'
    for ws in ~/ros2_ws ~/ros_ws ~/jetrover_ws; do [ -d "$ws/src" ] && grep -rhoE "/dev/(ttyUSB[0-9]|ttyACM[0-9]|ttyTHS[0-9]|[a-z_]*lidar[a-z_]*|rrc[a-z_]*)" "$ws/src" --include='*.py' --include='*.launch*' --include='*.yaml' 2>/dev/null | sort | uniq -c | sed "s|^|  $ws: |"; done
    echo "  home: $(ls ~ | tr '\n' ' ' | cut -c1-300)"
    grep -lsE 'LIDAR_TYPE|MACHINE_TYPE' ~/.[a-z]*rc ~/.profile /etc/profile.d/* 2>/dev/null | sed 's/^/  set in: /'
    echo '  kernel, this boot:'; journalctl -k -b --no-pager | grep -E 'ch341|ttyUSB' | tail -6 | sed 's/^/    /'
    echo '--- udev rules that name serial devices'
    grep -hsE 'ttyUSB|ttyACM|1a86|SYMLINK' /etc/udev/rules.d/*.rules 2>/dev/null | grep -v '^#' | cut -c1-200 | head -20
    echo '--- network interfaces and where they sit'
    for n in /sys/class/net/*; do printf '  %-12s %s\n' "$(basename "$n")" "$(readlink -f "$n/device" 2>/dev/null || echo virtual)"; done
    echo '--- the servo driver service'
    systemctl cat jetrover-arm-control --no-pager 2>/dev/null | grep -E '^(ExecStart|Environment|User|WorkingDirectory|StandardOutput)'
    pid=$(pgrep -f 'lib/jetrover_arm_control/robot_controller_manager' | head -1)
    [ -n "$pid" ] && echo "  running pid $pid, its PYTHONUNBUFFERED: $(sudo -n cat /proc/$pid/environ 2>/dev/null | tr '\0' '\n' | grep -E '^PYTHONUNBUFFERED=' || echo unset)"
    echo "--- receive errors, tracebacks and thread exits the driver logged, last $BOOTS boots"
    for b in $(seq -$((BOOTS - 1)) 0); do
        journalctl -b "$b" -u jetrover-arm-control --no-pager -o short-iso 2>/dev/null | grep -iE 'verificatio|traceback|exception in thread|END\.\.\.|serialexception|error' | sed "s/^/boot $b: /" | cut -c1-200 | tail -8
    done
    echo '(end)'
    REMOTE

# Nearly read-only: listen on one of the Jetson's serial ports (`dev`, e.g. /dev/ttyUSB0) at each of `bauds` for `seconds` each and show what arrives: byte count, the first bytes in hex, and the text when it is mostly printable -- to tell a lidar (a steady binary stream), a board's debug console (text) and a silent port apart. Sends nothing. Opening a port makes Linux assert DTR and RTS; this releases RTS first and then DTR, the order in which Hiwonder's auto-download circuit (RTS -> BOOT0, RTS asserted with DTR released -> reset) never resets the controller. Refuses a port another process has open; stop_driver=true stops the servo driver for the listen (to hear the board's own port) and starts it again, stop_service=<unit> another holder (nvgetty on ttyTHS1)
[group('robot: checks and diagnostics (nothing moves)')]
robot-serial-sniff dev bauds="115200,230400" seconds="2" stop_driver="false" stop_service="" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    # stop_driver=true frees the servo board's port (ttyACM0) for the listen and starts the driver again after;
    # stop_service=<unit> does the same for another holder (nvgetty holds the 40-pin header's ttyTHS1).
    stop="$([ "{{stop_driver}}" = true ] && echo jetrover-arm-control) {{stop_service}}"
    [ -n "${stop// /}" ] && ssh "$target" "sudo systemctl stop $stop"
    trap '[ -n "${stop// /}" ] && ssh "$target" "sudo systemctl start $stop"' EXIT
    ssh -o StrictHostKeyChecking=accept-new "$target" "sudo python3 - '{{dev}}' '{{bauds}}' '{{seconds}}'" <<'PY'
    import fcntl, os, struct, subprocess, sys, termios, time
    dev, bauds, seconds = sys.argv[1], [int(b) for b in sys.argv[2].split(",")], float(sys.argv[3])
    users = subprocess.run(["fuser", dev], capture_output=True, text=True).stdout.split()
    if users:
        sys.exit(f"{dev} is open by pid {' '.join(users)}: not touching it")
    TIOCMBIC, DTR, RTS = 0x5417, 0x002, 0x004
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.ioctl(fd, TIOCMBIC, struct.pack("i", RTS))  # BOOT0 low first ...
    fcntl.ioctl(fd, TIOCMBIC, struct.pack("i", DTR))  # ... then DTR: no reset on the way
    try:
        for baud in bauds:
            attrs = termios.tcgetattr(fd)
            speed = getattr(termios, f"B{baud}")
            attrs[0] = 0                                    # iflag: raw
            attrs[1] = 0                                    # oflag
            attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] = 0                                    # lflag: no echo, not canonical
            attrs[4] = attrs[5] = speed
            termios.tcsetattr(fd, termios.TCSANOW, attrs)
            termios.tcflush(fd, termios.TCIFLUSH)
            got, end = b"", time.time() + seconds
            while time.time() < end:
                try:
                    got += os.read(fd, 4096)
                except BlockingIOError:
                    time.sleep(0.01)
            printable = sum(32 <= b < 127 or b in (9, 10, 13) for b in got) / max(1, len(got))
            print(f"{dev} at {baud} 8N1, {seconds:g} s: {len(got)} bytes ({len(got) / seconds:.0f}/s), {printable:.0%} printable")
            if got:
                print(f"  first bytes: {got[:48].hex(' ')}")
                if printable > 0.8:
                    print("  text: " + got[:400].decode("ascii", "replace").replace("\r", "").replace("\n", " | "))
    finally:
        os.close(fd)
    PY

# Read-only: every USB connect, disconnect, reset and over-current the kernel logged over the last `boots` boots, oldest first, each line prefixed by its boot offset -- to line up USB trouble (the camera's hub dropping off, a device re-enumerating) against the times the servo board went silent (just robot-driver-stats)
[group('robot: checks and diagnostics (nothing moves)')]
robot-usb-events boots="10" remote_host=default_jetrover_host remote_user="jetson":
    @ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        'for b in $(seq -$(( {{boots}} - 1 )) 0); do journalctl -b "$b" -k --no-pager -o short-iso 2>/dev/null | \
            grep -E "USB disconnect|new (full|high|low|super)-speed USB device|reset (full|high|low|super)-speed USB device|over-current|overcurrent|cannot enable|device descriptor read|unable to enumerate|Under-voltage|throttl" | \
            sed "s/^/boot $b /" | cut -c1-170; done'

# Read-only: Bluetooth devices advertising right next to the robot (signal at least `min_rssi` dBm, so roughly within a metre; nearby people's devices are only counted, never named) -- to find a Bluetooth module on the servo board, which its firmware's Bluetooth task (UART2) talks through independently of the USB link. Runs the Jetson's own discovery (btmgmt find, LE and classic) for about 10 s
[group('robot: checks and diagnostics (nothing moves)')]
robot-ble-scan min_rssi="-75" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "MIN_RSSI={{min_rssi}} bash -s" <<'REMOTE'
    echo "--- adapter: $(hciconfig 2>/dev/null | head -3 | tr -s ' \t' ' ' | tr '\n' ' ')"
    systemctl is-active bluetooth >/dev/null 2>&1 || echo '(bluetoothd is not running)'
    command -v btmgmt >/dev/null || { echo 'btmgmt not installed'; exit 0; }
    sudo -n btmgmt power on >/dev/null 2>&1
    # btmgmt prints nothing without a terminal on this BlueZ: give it one (script), and name the adapter.
    out=$(sudo -n script -qfc 'timeout -s INT 14 btmgmt --index 0 find' /dev/null < /dev/null 2>&1 | tr -d '\r')  # stdin: this script
    echo "$out" | python3 -c '
    import os, re, sys
    min_rssi = int(os.environ["MIN_RSSI"])
    near, far, cur = [], 0, None
    for line in sys.stdin:
        m = re.search(r"dev_found: (\S+) type (.+?) rssi (-?\d+)", line)
        if m:
            cur = {"addr": m.group(1), "type": m.group(2), "rssi": int(m.group(3)), "name": ""}
            (near.append(cur) if cur["rssi"] >= min_rssi else None)
            far += cur["rssi"] < min_rssi
            continue
        m = re.search(r"name (.+)$", line.strip())
        if m and cur is not None:
            cur["name"] = m.group(1)
    print(f"--- within {min_rssi} dBm: {len(near)} device(s); farther away: {far}")
    if not near and not far:
        print("  (btmgmt reported nothing it found; its output began:)")
    module = re.compile(r"(?i)hiwonder|^bt|ble|hc-?0|jdy|^hm-?1|dx-?bt|spp|cc41|mlt|esp|robot|rrc|^xfm")
    named = [d for d in near if module.search(d["name"])]
    unnamed = sum(1 for d in near if not d["name"])
    print("  of those, named like a hardware module (others are counted, not shown): {}; unnamed: {}".format(len(named), unnamed))
    for d in sorted(named, key=lambda d: -d["rssi"]):
        print("  {}  {:<16} rssi {:>4}  {}".format(d["addr"], d["type"], d["rssi"], d["name"]))
    strongest = sorted(d["rssi"] for d in near)[-3:]
    print(f"  strongest signals within range: {strongest}")
    '
    echo "$out" | grep -q dev_found || echo "$out" | head -8 | sed 's/^/    /'
    REMOTE

# Read-only: everything the kernel knows about one USB device (default: the servo board's chip on hub 1-2 port 2) -- its descriptors as sysfs has them, every interface with its class and bound driver, the tty it created if any, and lsusb's full descriptor dump
[group('robot: checks and diagnostics (nothing moves)')]
robot-usb-device path="1-2.2" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s {{path}}" <<'REMOTE'
    d=/sys/bus/usb/devices/$1
    [ -e "$d/idVendor" ] || { echo "no USB device at $1"; exit 1; }
    for f in idVendor idProduct bcdDevice product serial speed devnum bNumConfigurations bConfigurationValue bNumInterfaces bmAttributes authorized; do printf '  %-20s %s\n' "$f" "$(cat "$d/$f" 2>/dev/null)"; done
    for i in "$d"/$1:*; do
        [ -d "$i" ] || continue
        printf '  interface %-10s class %s/%s/%s, driver %s, tty %s\n' "$(basename "$i")" "$(cat "$i/bInterfaceClass")" "$(cat "$i/bInterfaceSubClass")" "$(cat "$i/bInterfaceProtocol")" \
            "$(basename "$(readlink -f "$i/driver" 2>/dev/null)" 2>/dev/null)" "$(ls "$i/tty" 2>/dev/null | tr '\n' ' ')"
    done
    echo '--- lsusb -v'
    sudo -n lsusb -v -s "$(cat "$d/busnum"):$(cat "$d/devnum")" 2>/dev/null | grep -E 'bcdUSB|bDeviceClass|bInterfaceClass|bInterfaceNumber|bEndpointAddress|wMaxPacketSize|iInterface|bmAttributes|MaxPower|CDC|bcdCDC|Call Management|ACM' | sed 's/^/  /' | head -40
    REMOTE

# The board-silence experiment (robot/README.md, "The servo board goes silent"; servo_controller/idle_keepalive.py): what the servo driver does while nobody commands the arm. `write` flashes the board's LED once a second after 5 s idle (the theory that the board needs writes); `slow-poll` reads at 10 Hz instead of 50 after 30 s idle, back to full rate on the first command (the theory that each read risks a wedge); `off` is neither. No argument shows the current mode. Nothing moves; the driver picks the change up within 5 s, no restart (it needs a driver deployed with the experiment: just deploy-ros). Compare the time to silence per mode with just robot-driver-stats
[group('robot: checks and diagnostics (nothing moves)')]
robot-keepalive mode="" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{mode}}" in ""|off|write|slow-poll) ;; *) echo "error: mode is off, write or slow-poll, got '{{mode}}'" >&2; exit 1 ;; esac
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "MODE='{{mode}}' bash -s" <<'REMOTE'
    set -euo pipefail
    f=~/.teleop/arm-keepalive
    if [ -n "$MODE" ]; then
        mkdir -p ~/.teleop
        was=$(cat "$f" 2>/dev/null || echo off)
        echo "$MODE" > "$f"
        echo "idle keep-alive: $was -> $MODE ($(date -Is)); the driver switches within 5 s"
    else
        echo "idle keep-alive: $(cat "$f" 2>/dev/null || echo 'off (no file)')"
    fi
    journalctl -u jetrover-arm-control --since "-15 s" --no-pager -o cat 2>/dev/null | grep -o "keep-alive [a-z-]* (idle [^)]*)" | tail -1 || true
    REMOTE

# Read-only: what fills the Jetson's disk -- free space, the largest things in the home directory, how many old deploy directories each component has left behind (every deploy writes a new one and repoints a *_current link) and their size, the recordings, the journal, and the usual system caches. Deletes nothing
[group('robot: checks and diagnostics (nothing moves)')]
robot-disk remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<'REMOTE'
    echo "--- the root file system: $(df -h / | tail -1 | awk '{print $3 " used of " $2 ", " $4 " free (" $5 ")"}')"
    echo '--- the largest things in the home directory'
    du -sh ~/* ~/.cache ~/.local ~/.ros ~/.nuget ~/.dotnet 2>/dev/null | sort -rh | head -20 | sed 's/^/  /'
    echo '--- deploy directories (the *_current link points at the live one)'
    for link in ~/*_current; do
        [ -L "$link" ] || continue
        live=$(basename "$(readlink -f "$link")"); prefix=${live%_*}; prefix=${prefix%_*}
        n=$(ls -d ~/"${prefix}"_* 2>/dev/null | grep -v _current | wc -l)
        size=$(du -sch $(ls -d ~/"${prefix}"_* | grep -v _current) 2>/dev/null | tail -1 | cut -f1)
        echo "  $(basename "$link") -> $live; $n directories named ${prefix}_*, $size in all"
    done
    echo "--- recordings: $(du -sh ~/recordings 2>/dev/null | cut -f1) in $(ls ~/recordings/jetrover 2>/dev/null | wc -l) sessions"
    echo "--- the journal: $(journalctl --disk-usage 2>/dev/null | grep -oE '[0-9.]+[KMGT]')"
    echo '--- system caches'
    sudo -n du -sh /var/cache/apt /var/log /tmp /var/crash 2>/dev/null | sed 's/^/  /'
    command -v docker >/dev/null && sudo -n docker system df 2>/dev/null | sed 's/^/  /'
    echo '--- the whole disk, two levels deep (this file system only)'
    sudo -n du -xh --max-depth=2 / 2>/dev/null | sort -rh | head -30 | sed 's/^/  /'
    echo '--- the largest installed packages (MB)'
    dpkg-query -Wf '${Installed-Size}\t${Package}\n' 2>/dev/null | sort -rn | head -15 | awk '{printf "  %6.0f  %s\n", $1/1024, $2}'
    echo "--- swap files: $(swapon --show=NAME,SIZE --noheadings 2>/dev/null | tr '\n' ' ')"
    REMOTE

# Free space on the Jetson (its 26 GB card ran 95% full on 2026-10-26). Dry run unless apply=true: prints what would go and apt's own simulation of the package removals, then changes nothing. What it removes: the apt cache; root's pip cache; the CUDA and VisionWorks offline installer repos (the toolkits themselves stay installed); CUDA/TensorRT/VisionWorks samples and the CUDA documentation; the CUDA/cuDNN/TensorRT/VisionWorks -dev packages (headers and static libraries, needed only to compile CUDA code on the robot, which nothing of ours does); Chromium, Firefox and Thunderbird; and every old deploy directory except the live one and the two newest before it. It never runs apt autoremove (with the CUDA metapackages gone, that would take the CUDA runtime libraries too), and never touches recordings (just robot-prune-recordings) or the journal
[group('robot: deploy and restart (someone at the robot)')]
robot-disk-cleanup apply="false" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "APPLY={{apply}} bash -s" <<'REMOTE'
    set -uo pipefail
    echo "--- before: $(df -h / | tail -1 | awk '{print $4 " free of " $2 " (" $5 " used)"}')"
    installed() { dpkg-query -Wf '${Package}\n' 2>/dev/null | grep -E "$1" | sort -u; }
    mb() { dpkg-query -Wf '${Installed-Size}\n' "$@" 2>/dev/null | awk '{s+=$1} END {printf "%.0f MB", s/1024}'; }
    repos=$( { installed '^cuda-repo-l4t-.*-local$'; dpkg -S /var/visionworks-repo /var/visionworks-sfm-repo 2>/dev/null | cut -d: -f1 | tr ', ' '\n'; } | grep -v '^$' | sort -u)
    samples=$(installed '^(cuda-samples-|cuda-documentation-|libnvinfer-samples|libvisionworks-samples|libvisionworks-sfm-samples|libvisionworks-tracking-samples|vpi.*-samples)')
    dev=$(installed '^(libcudnn[0-9]*-dev|libnvinfer(-plugin)?-dev|libnvonnxparsers-dev|libnvparsers-dev|python3-libnvinfer-dev|libvisionworks(-sfm|-tracking)?-dev|vpi[0-9]*-dev|cuda-[a-z0-9-]*-dev-10-2|libcu[a-z0-9]*-dev-10-2|libnpp[a-z0-9]*-dev-10-2)$')
    apps=$(installed '^(chromium-browser|chromium-browser-l10n|chromium-codecs-ffmpeg-extra|firefox|firefox-locale-.*|thunderbird|thunderbird-locale-.*|thunderbird-gnome-support)$')
    for group in repos samples dev apps; do
        list=${!group}
        echo "--- $group ($(echo $list | wc -w) packages, $( [ -n "$list" ] && mb $list || echo '0 MB')): $(echo $list | tr '\n' ' ')"
    done
    all=$(echo $repos $samples $dev $apps)
    echo '--- apt would remove (simulation; any line here not in the lists above is pulled in by them):'
    [ -n "$all" ] && sudo -n apt-get -s purge $all 2>/dev/null | grep -E '^Purg|^Remv' | awk '{print "  " $2}' | sort | tr '\n' ' ' | fold -w 160 -s; echo
    echo "--- caches: apt $(sudo -n du -sh /var/cache/apt 2>/dev/null | cut -f1), root's pip $(sudo -n du -sh /root/.cache/pip 2>/dev/null | cut -f1)"
    old=()
    for link in ~/*_current; do
        [ -L "$link" ] || continue
        live=$(readlink -f "$link"); prefix=$(basename "$live"); prefix=${prefix%_*}; prefix=${prefix%_*}
        keep=$(ls -d ~/"${prefix}"_* 2>/dev/null | grep -v _current | grep -vx "$live" | sort | tail -2)
        for d in $(ls -d ~/"${prefix}"_* 2>/dev/null | grep -v _current | grep -vx "$live" | sort); do
            echo "$keep" | grep -qx "$d" || old+=("$d")
        done
    done
    echo "--- old deploy directories to delete: ${#old[@]} ($( [ ${#old[@]} -gt 0 ] && du -sch "${old[@]}" | tail -1 | cut -f1 || echo 0))"
    if [ "$APPLY" != true ]; then echo; echo "dry run: nothing changed. just robot-disk-cleanup true applies it"; exit 0; fi
    echo '--- applying'
    [ -n "$all" ] && sudo -n DEBIAN_FRONTEND=noninteractive apt-get purge -y -q $all 2>&1 | grep -E '^(Removing|Purging)|^E:' | sed 's/^/  /' | tail -60
    sudo -n apt-get clean
    sudo -n rm -rf /root/.cache/pip
    [ ${#old[@]} -gt 0 ] && rm -rf "${old[@]}"
    echo "--- after: $(df -h / | tail -1 | awk '{print $4 " free of " $2 " (" $5 " used)"}')"
    REMOTE

# How much real data there is, by who drove it: human (the headset: teleop, or an automatic session it opened) or scripted (the pilot's joint-drive sessions), each session's driving minutes, and whether it can train (it passes the check and the headset did not disturb it). Over recordings/jetrover/ here; fetch first (just fetch-recordings)
[group('robot: recording (docs/adr/0021)')]
recordings-summary:
    #!/usr/bin/env bash
    set -euo pipefail
    cd trainer
    PY=$([ -f .venv-win/Scripts/python.exe ] && echo .venv-win/Scripts/python.exe || echo .venv/bin/python)
    "$PY" -m armpred summarize-recordings "../recordings/jetrover/*"

# Which recordings the headset's network disturbance altered (LAG/JITTER/LOSS act on the uplink before the real send, so RobotHost's JC records show the reordering, loss and delay; trainer/armpred/contract/disturbance.py; HD records too, since 2026-10-27), over recordings/jetrover/ here. apply=true sets them aside: moves each into recordings/disturbed/ here and ~/recordings/disturbed/ on the robot (never the session recording now), so nothing fetches, packs or trains on them; nothing is deleted. extra="id1 id2" sets aside sessions too short to judge. Fetch first (just fetch-recordings) so every session is judged
[group('robot: recording (docs/adr/0021)')]
recordings-disturbed apply="false" extra="" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{apply}}" in true|false) ;; *) echo "error: apply must be true or false" >&2; exit 1 ;; esac
    cd trainer
    PY=$([ -f .venv-win/Scripts/python.exe ] && echo .venv-win/Scripts/python.exe || echo .venv/bin/python)
    "$PY" -m armpred check-disturbance "../recordings/jetrover/*"
    ids=$("$PY" -m armpred check-disturbance --list "../recordings/jetrover/*" | tr -d '\r')
    for e in {{extra}}; do
        case "$e" in *[!A-Za-z0-9._-]*) echo "error: '$e' is not a session id" >&2; exit 1 ;; esac
        ids="$ids $e"
    done
    ids=$(echo $ids | tr ' ' '\n' | sort -u | tr '\n' ' ')
    if [ -z "${ids// /}" ]; then echo "no altered sessions"; exit 0; fi
    echo; echo "altered (or named in extra): $ids"
    if [ "{{apply}}" != "true" ]; then echo "dry run: just recordings-disturbed true to set them aside"; exit 0; fi
    cd ..
    mkdir -p recordings/disturbed
    for id in $ids; do
        if [ -d "recordings/jetrover/$id" ]; then mv "recordings/jetrover/$id" "recordings/disturbed/$id" && echo "here: $id -> recordings/disturbed/"; fi
    done
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "IDS='$ids' bash -s" <<'REMOTE'
    set -euo pipefail
    active=$(cat ~/recordings/.active 2>/dev/null || true)
    mkdir -p ~/recordings/disturbed
    for id in $IDS; do
        d=~/recordings/jetrover/$id
        [ -d "$d" ] || { echo "robot: $id not there"; continue; }
        case "$active" in *"$id"*) echo "robot: $id is recording now; left alone"; continue ;; esac
        mv "$d" ~/recordings/disturbed/ && echo "robot: $id -> ~/recordings/disturbed/"
    done
    REMOTE

# Delete recordings from the robot that this machine already holds, verified: a session goes only when every file in it on the robot has a copy under recordings/jetrover/<id>/ here with the same sha256. Never the session that is recording (named in ~/recordings/.active) or one whose logs are not closed yet (no END trailer). Dry run unless apply=true. Run just fetch-recordings first to copy what is missing
[group('robot: recording (docs/adr/0021)')]
robot-prune-recordings apply="false" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    remote=$(ssh -o StrictHostKeyChecking=accept-new "$target" 'active=$(cat ~/recordings/.active 2>/dev/null); cd ~/recordings/jetrover 2>/dev/null || exit 0
        for d in */; do d=${d%/}
            [ -n "$active" ] && [ "$(basename "$active")" = "$d" ] && { echo "SKIP $d recording now"; continue; }
            open=0; for j in "$d"/*.jlog; do [ -f "$j" ] && { tail -c 300 "$j" | grep -q "END|" || open=1; }; done
            [ $open = 1 ] && { echo "SKIP $d a log is not closed"; continue; }
            find "$d" -type f -print0 | xargs -0 sha256sum | sed "s|^|FILE |"
        done')
    echo "$remote" | grep '^SKIP' | sed 's/^SKIP /  keeping /'
    verified=$(echo "$remote" | grep '^FILE ' | python3 -c '
    import hashlib, os, sys, collections
    files = collections.defaultdict(list)
    for line in sys.stdin:
        _, sha, path = line.rstrip("\n").split(None, 2)
        files[path.split("/", 1)[0]].append((path, sha))
    for sid, entries in sorted(files.items()):
        bad = []
        for path, sha in entries:
            local = os.path.join("recordings", "jetrover", path)
            if not os.path.isfile(local):
                bad.append(f"{path} missing here")
                continue
            with open(local, "rb") as f:
                if hashlib.sha256(f.read()).hexdigest() != sha:
                    bad.append(f"{path} differs")
        if bad:
            print(f"keeping {sid}: " + "; ".join(bad[:3]), file=sys.stderr)
        else:
            print(sid)
    ')
    n=$(echo "$verified" | grep -c . || true)
    echo "--- verified on this machine and deletable on the robot: $n session(s)"
    echo "$verified" | grep . | sed 's/^/  /'
    if [ "{{apply}}" != true ] || [ "$n" = 0 ]; then [ "{{apply}}" != true ] && echo "dry run: nothing deleted. just robot-prune-recordings true deletes them"; exit 0; fi
    ids=$(echo "$verified" | grep -E '^[0-9]{8}T[0-9]{6}Z-[A-Za-z0-9._-]+$' | tr '\n' ' ')
    ssh "$target" "cd ~/recordings/jetrover && for d in $ids; do rm -rf -- \"\$d\" && echo \"  deleted \$d\"; done; echo \"--- free now: \$(df -h / | tail -1 | awk '{print \$4}')\""
    REMOTE_DONE=1

# Read-only: subscribe to RobotHost's joint-state stream (docs/adr/0018) for a few seconds and print the frame rate, round trip, and per motor whether it is sensed (servo feedback) or only a commanded belief. Sends a keepalive, never a command: nothing moves
[group('robot: checks and diagnostics (nothing moves)')]
joint-probe seconds="3" remote_host=default_jetrover_host:
    cd core && dotnet run --project Teleop.Eval -- joint-probe --remote-host $(just _robot-host "{{remote_host}}") --seconds {{seconds}}

# Read-only: which servo ids the Jetson's ROS relay reads position feedback from (FEEDBACK_MOTOR_IDS in robot/ros's robot_controller_node.py, docs/adr/0011; change it there and run just deploy-ros), the loop that reads them (a servo that does not answer is silently skipped), and where relay_node.py tracks them. A motor missing or silent here is reported as a commanded belief, never measured (just joint-probe shows the effect)
[group('robot: checks and diagnostics (nothing moves)')]
robot-feedback-ids remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "systemctl cat jetrover-arm-control --no-pager 2>/dev/null | grep -E '^(ExecStart|WorkingDirectory)=' ; \
         echo '--- FEEDBACK_MOTOR_IDS (file:line):'; \
         grep -rn --include='*.py' -E 'FEEDBACK_MOTOR_IDS *=' /home/jetson 2>/dev/null | grep -v -E '/(build|install|\.cache)/' ; \
         echo '--- where the list is used:'; \
         grep -rn --include='*.py' 'FEEDBACK_MOTOR_IDS' /home/jetson 2>/dev/null | grep -v -E '/(build|install|\.cache)/' | grep -v -E 'FEEDBACK_MOTOR_IDS *=' | head -10; \
         echo '--- the feedback loop:'; r=/home/jetson/teleop_ros_current; [ -d \$r/src ] || r=/home/jetson/projects/jetrover-teleop-ros; f=\$r/src/jetrover_arm_control/jetrover_arm_control/robot_controller_node.py; \
         n=\$(grep -n 'for motor_id in FEEDBACK_MOTOR_IDS' \$f | head -1 | cut -d: -f1); [ -n \"\$n\" ] && sed -n \"\$((n-12)),\$((n+25))p\" \$f; \
         echo '--- relay_node.py, where feedback ids are tracked:'; \\
         grep -n -E 'StaleTracked|motor_id|FEEDBACK|_ids|MOTOR' \$(ls \$r/src/*/*/relay_node.py 2>/dev/null | head -1) | head -30"

# Read-only: the Jetson's git checkout of the ROS code (~/projects/jetrover-teleop-ros): its branch and remote, how it compares with GitHub, uncommitted changes in full, and untracked files. Fetches, never pulls or resets
[group('robot: checks and diagnostics (nothing moves)')]
robot-ros-status remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "cd /home/jetson/projects/jetrover-teleop-ros && git remote -v | head -2 && git status -sb | head -1 && \
         (timeout 20 git fetch -q 2>&1 || echo 'fetch failed (offline?)') && echo '--- vs its upstream (behind / ahead):' && (git rev-list --left-right --count @{u}...HEAD 2>/dev/null || echo 'no upstream: this branch was never pushed') && \
         echo '--- last commits:' && git log --oneline -5 && echo '--- uncommitted:' && git status --short && git diff && \
         echo '--- untracked, outside build/install/log:' && git ls-files --others --exclude-standard | grep -v -E '^(build|install|log)/' | head -30"

# Read-only: is the ROS code on the Jetson the same as robot/ros/? Compares a checksum of every source file under robot/ros/src (build output, caches and .bak files left out) with the Jetson's active copy (~/teleop_ros_current, or the old checkout before the first deploy-ros). Prints only the files that differ or exist on one side, then a verdict
[group('robot: checks and diagnostics (nothing moves)')]
robot-ros-diff remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    filter='/(build|install|log|__pycache__|\.pytest_cache)/|\.pyc$|\.bak$'
    here=$(cd robot/ros && find src -type f | grep -v -E "$filter" | sort | xargs sha256sum)
    there=$(ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" \
        "r=/home/jetson/teleop_ros_current; [ -d \$r/src ] || r=/home/jetson/projects/jetrover-teleop-ros; echo \"# \$r\" >&2; \
         cd \$r && find src -type f | grep -v -E '$filter' | sort | xargs sha256sum")
    d=$(diff <(echo "$here") <(echo "$there") || true)
    if [ -z "$d" ]; then echo "robot/ros/src matches the Jetson: $(echo "$here" | wc -l) files"; else echo "$d" | sed 's/^</  repo  /; s/^>/  robot /' | grep -E '^  (repo|robot)'; echo "DIFFERS"; exit 1; fi

# Copy everything the Jetson's ROS checkout holds that GitHub may not, into <dest>: a git bundle of all its refs (commits never pushed included), the uncommitted diff against HEAD, and a tarball of its untracked source files (build/, install/ and log/ left out). How robot/ros/ was first imported (docs/adr/0019); also a backup. Writes only /tmp on the robot; changes nothing there
[group('robot: checks and diagnostics (nothing moves)')]
robot-ros-fetch dest remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    mkdir -p "{{dest}}"
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" "
        set -e; cd /home/jetson/projects/jetrover-teleop-ros
        echo \"branch: \$(git rev-parse --abbrev-ref HEAD)  HEAD: \$(git rev-parse HEAD)\"
        git bundle create /tmp/ros-import.bundle --all 2>&1 | tail -1
        git diff HEAD > /tmp/ros-import-worktree.diff
        git ls-files --others --exclude-standard | grep -v -E '^(build|install|log)/' > /tmp/ros-import-untracked.txt || true
        tar czf /tmp/ros-import-untracked.tgz -T /tmp/ros-import-untracked.txt
        echo \"uncommitted diff: \$(wc -l < /tmp/ros-import-worktree.diff) lines; untracked files: \$(wc -l < /tmp/ros-import-untracked.txt)\"
    "
    scp -q -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host:/tmp/ros-import.bundle" "{{remote_user}}@$host:/tmp/ros-import-worktree.diff" \
        "{{remote_user}}@$host:/tmp/ros-import-untracked.txt" "{{remote_user}}@$host:/tmp/ros-import-untracked.tgz" "{{dest}}/"
    ls -la "{{dest}}"

# Read-only: what the Hiwonder controller board can be told to do. Finds the board library jetrover-arm-control uses (its set_buzzer, board commands and function codes) and lists every function, plus anything about the buzzer, battery or alarm. Nothing is sent to the board
[group('robot: checks and diagnostics (nothing moves)')]
robot-board-commands remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "files=\$(grep -rl --include=*.py -E 'def set_buzzer|PACKET_FUNC|BOARD_' /home/jetson /opt 2>/dev/null | grep -v -E '/build/|/install/|site-packages/(numpy|scipy)' | sort -u | head -8); \
         for f in \$files; do echo \"=== \$f\"; grep -n -E '^ *def |PACKET_FUNC|FUNC_|= *0x' \$f | head -60; echo '--- buzzer / battery / alarm:'; grep -n -i -E 'buzz|batt|alarm|volt|warn|beep' \$f | head -30; done"

# Make the robot's journal survive reboots, once: without it a power-cycle (the only cure when the servo board goes silent, robot/README.md) wipes the driver's statistics that show when it went silent and at what voltage. Creates /var/log/journal, caps the journal at 200 MB (a drop-in in /etc/systemd/journald.conf.d/, so it cannot fill the card), and flushes the running journal to disk. It does not restart systemd-journald, which on older systemd can cut the running services' log streams. The cap applies from the next boot. Safe to run again. Afterwards `journalctl --list-boots` on the robot lists earlier boots
[group('robot: deploy and restart (someone at the robot)')]
robot-journal-persist remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<'REMOTE'
    set -euo pipefail
    echo "--- systemd $(systemctl --version | head -1 | awk '{print $2}'); Storage setting: $(grep -hE '^\s*Storage=' /etc/systemd/journald.conf /etc/systemd/journald.conf.d/*.conf 2>/dev/null | tail -1 || true)"
    echo "--- free space on /var: $(df -h /var | awk 'NR==2 {print $4 " of " $2}')"
    if grep -hqE '^\s*Storage=(volatile|none)' /etc/systemd/journald.conf /etc/systemd/journald.conf.d/*.conf 2>/dev/null; then
        echo "journald is set to keep nothing on disk (Storage=volatile or none). Changing that needs a journald restart; not doing it here." >&2
        exit 1
    fi
    sudo mkdir -p /var/log/journal /etc/systemd/journald.conf.d
    sudo systemd-tmpfiles --create --prefix /var/log/journal
    printf '[Journal]\nStorage=persistent\nSystemMaxUse=200M\n' | sudo tee /etc/systemd/journald.conf.d/teleop-persistent.conf >/dev/null
    sudo journalctl --flush
    echo "--- on disk now:"; sudo du -sh /var/log/journal
    echo "--- boots the journal knows:"; journalctl --list-boots --no-pager | tail -3
    REMOTE

# Measure how far joints really go, by hand: stops the servo driver, switches off torque on the given servos (default 2, the shoulder, and 4, the wrist pitch), then for `seconds` prints their angles live while someone moves each one by hand to where it physically touches, and records the furthest each reached. Angles are the IK's (RobotHost's conversion: (pulse - 500) / 238.7 per radian, minus jetrover.json's zeroOffsetRadians). At the end each servo is commanded to hold where it is (so nothing snaps back), and the driver starts again. With the shoulder's torque off the whole arm falls: someone must hold it the entire time. docs/adr/0020: these numbers, less a margin, replace the CAD's joint ranges
[group('robot: deploy and restart (someone at the robot)')]
robot-measure-joint-limits ids="2 4" seconds="90" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    # The profile's zero offsets, from this checkout's jetrover.json (never a copy here: a re-mounted servo changes them)
    offsets=$(python3 -c "import json; print(' '.join(f'{j[\"motorId\"]}:{j.get(\"zeroOffsetRadians\", 0.0)}' for j in json.load(open('core/RobotProfiles/jetrover.json'))['joints']))") || { echo "error: could not read core/RobotProfiles/jetrover.json" >&2; exit 1; }
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "IDS='{{ids}}' SECONDS_TO_MEASURE={{seconds}} ZERO_OFFSETS='$offsets' bash -s" <<'REMOTE'
    sudo systemctl stop jetrover-arm-control
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONUNBUFFERED=1 PYTHONPATH="$sdk" python3 - <<'PY'
    import math, os, time
    from jetrover_arm_control.board_manager.robot_controller_sdk import Board, PacketFunction

    ids = [int(i) for i in os.environ["IDS"].split()]
    seconds = float(os.environ["SECONDS_TO_MEASURE"])
    names = {1: "base yaw", 2: "shoulder", 3: "elbow", 4: "wrist pitch", 5: "wrist roll"}
    zero_offset = {int(m): float(o) for m, o in (kv.split(":") for kv in os.environ["ZERO_OFFSETS"].split())}  # core/RobotProfiles/jetrover.json
    pulse_per_radian = 1000.0 / math.radians(240.0)

    def angle(servo, pulse):
        return math.degrees((pulse - 500) / pulse_per_radian - zero_offset.get(servo, 0.0))

    def read(board, servo):
        got = board.bus_servo_read_position(servo)
        return got[0] if got else None

    def torque(i):
        got = board.bus_servo_read_torque_state(i)
        return got[0] if got else None

    board = Board()
    board.enable_reception()
    time.sleep(0.5)
    lo, hi, last = {}, {}, {}
    try:
        for n in (5, 4, 3, 2, 1):
            print(f"torque off on {', '.join(names.get(i, str(i)) for i in ids)} in {n} s: hold the arm", flush=True)
            time.sleep(1)
        for i in ids:
            # Torque off is sub-command 0x0B on this board (the opposite of Hiwonder's published SDK,
            # measured 2026-10-21). Sent raw, so it does not depend on which SDK version is deployed.
            board.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [0x0B, i])
            time.sleep(0.02)
            state = torque(i)
            print(f"  {names.get(i, i)} (motor {i}): torque now {state} (0 = off)", flush=True)
            if state != 0:
                raise RuntimeError(f"motor {i} did not switch its torque off; stopping")
        print(f"TORQUE OFF. Move each joint slowly to where it touches, both ways. {seconds:.0f} s.", flush=True)
        end, shown = time.time() + seconds, 0.0
        while time.time() < end:
            for i in ids:
                p = read(board, i)
                if p is not None:
                    a = angle(i, p)
                    last[i] = p
                    lo[i] = min(lo.get(i, a), a)
                    hi[i] = max(hi.get(i, a), a)
            if time.time() - shown >= 0.5:
                shown = time.time()
                print("  " + "   ".join(
                    f"{names.get(i, i)} {angle(i, last[i]):7.1f} deg (seen {lo[i]:6.1f} to {hi[i]:6.1f})" if i in last else f"{names.get(i, i)} no reading"
                    for i in ids) + f"   {end - time.time():3.0f} s left", flush=True)
        for n in (5, 4, 3, 2, 1):
            print(f"holding in {n} s: put the arm where it should stay", flush=True)
            time.sleep(1)
    finally:
        # Command each servo to where it is now, which turns its torque back on there.
        for i in ids:
            p = read(board, i)
            if p is None:
                p = last.get(i)
            if p is not None:
                board.bus_servo_set_position(1.0, [[i, int(p)]])
            print(f"  {names.get(i, i)} (motor {i}): holding at pulse {p}, torque {torque(i)}", flush=True)
        print("TORQUE ON (holding).", flush=True)
        lines = [f"  {names.get(i, i)} (motor {i}): {lo[i]:.1f} to {hi[i]:.1f} deg" if i in lo else f"  {names.get(i, i)} (motor {i}): no reading"
                 for i in ids]
        stamp = time.strftime("%Y%m%d-%H%M%S")
        path = os.path.expanduser(f"~/joint-limits-{stamp}.txt")
        with open(path, "w") as f:
            f.write("\n".join(lines) + "\n")
        print(f"--- measured, in the IK's angles (also saved to {path}):")
        print("\n".join(lines))
    PY
    sudo systemctl start jetrover-arm-control
    sleep 5
    systemctl is-active jetrover-arm-control
    REMOTE

# Find where the gripper (motor 10) physically stops, by driving it there slowly (moves the gripper only; someone watches it, and keeps it empty: anything in it reads as a stop). It cannot be measured by hand: with its torque off it still does not move (2026-10-25, its gearing holds it). Stops the servo driver, then steps the gripper `step` pulses at a time toward open and reads where it is after each step; once it has stopped moving (under 3 pulses of progress over two steps, lagging its target by more than `lag`; or lagging by over 60) it has reached the stop, which is recorded, and the gripper is backed off `margin` pulses at once so it never sits straining there. Then the same toward closed. Suggests GripperOpenPulse/GripperClosedPulse `margin` inside the stops (on 2026-10-25 it sat at pulse 176 against an open target of 167, at 72 C). Ends with the gripper open, just inside its stop, and the driver started again
[group('robot: deploy and restart (someone at the robot)')]
robot-measure-gripper step="10" lag="20" margin="10" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "STEP={{step}} LAG={{lag}} MARGIN={{margin}} bash -s" <<'REMOTE'
    sudo systemctl stop jetrover-arm-control
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONUNBUFFERED=1 PYTHONPATH="$sdk" python3 - <<'PY'
    import os, time
    from jetrover_arm_control.board_manager.robot_controller_sdk import Board

    GRIPPER = 10
    step, lag_limit, margin = int(os.environ["STEP"]), int(os.environ["LAG"]), int(os.environ["MARGIN"])
    STEP_SECONDS = 0.12
    STILL, MAX_LAG = 3, 60
    # GenericArmPlantConfig.Default, core/Teleop.RobotHost/Plant/GenericArmPlantConfig.cs: open is the smaller pulse.
    current_open, current_closed = 116, 645

    def read(board):
        got = board.bus_servo_read_position(GRIPPER)
        return got[0] if got else None

    def move(board, pulse, seconds=STEP_SECONDS):
        board.bus_servo_set_position(seconds, [[GRIPPER, int(max(0, min(1000, pulse)))]])

    def find_stop(board, start, direction, name):
        """Steps from `start` in `direction` (-1 toward open, +1 toward closed) until the gripper stops moving.

        Lag alone is not a stop: it follows its target 10-20 pulses behind all the way (2026-10-25), and
        is slow to start. A stop is where it no longer moves: under `STILL` pulses of progress over two
        steps while its target went on, with it lagging by more than `lag`. `MAX_LAG` is a backstop.
        """
        target, history = start, [start]
        while 0 < target < 1000:
            target += direction * step
            move(board, target)
            time.sleep(STEP_SECONDS + 0.03)
            p = read(board)
            if p is None:
                continue
            history.append(p)
            lag = (target - p) * direction
            progress = (p - history[-3]) * direction if len(history) >= 3 else step
            print(f"  {name}: target {target:4d}  at {p:4d}  lag {lag:4d}  moved {progress:4d} over two steps", flush=True)
            if (lag > lag_limit and progress < STILL) or lag > MAX_LAG:
                # The stop: back off at once, so it does not strain there.
                move(board, p - direction * margin, 0.3)
                time.sleep(0.4)
                return p
        return history[-1]

    board = Board()
    board.enable_reception()
    time.sleep(0.5)
    start = read(board)
    if start is None:
        raise SystemExit("the gripper did not answer a position read; nothing moved")
    print(f"gripper at pulse {start}, temperature {(board.bus_servo_read_temp(GRIPPER) or ['?'])[0]} C", flush=True)
    for n in (3, 2, 1):
        print(f"the gripper moves in {n} s: keep it empty and keep fingers out", flush=True)
        time.sleep(1)
    open_stop = closed_stop = None
    try:
        # Take hold where it is first, so the first step is a small one from here.
        move(board, start, 0.2)
        time.sleep(0.3)
        open_stop = find_stop(board, start, -1, "open")
        here = read(board) or open_stop + margin
        closed_stop = find_stop(board, here, +1, "close")
    finally:
        rest = (open_stop + margin) if open_stop is not None else start
        move(board, rest, 1.0)
        # Wait until it is there (up to 4 s), not a fixed time: it may move slower than it is told.
        for _ in range(40):
            time.sleep(0.1)
            p = read(board)
            if p is not None and abs(p - rest) <= 5:
                break
        print(f"gripper left open at pulse {read(board)} (just inside the open stop), temperature {(board.bus_servo_read_temp(GRIPPER) or ['?'])[0]} C", flush=True)
    lines = [
        f"stops: open {open_stop}, closed {closed_stop} ({closed_stop - open_stop} pulses apart)",
        f"current config: open {current_open:.0f}, closed {current_closed:.0f}",
        f"suggested ({margin} inside each stop): GripperOpenPulse {open_stop + margin}, GripperClosedPulse {closed_stop - margin}",
    ]
    path = os.path.expanduser(time.strftime("~/gripper-stops-%Y%m%d-%H%M%S.txt"))
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("--- measured (also saved to " + path + "):")
    print("\n".join(lines))
    PY
    sudo systemctl start jetrover-arm-control
    sleep 5
    echo "--- driver: $(systemctl is-active jetrover-arm-control)"
    REMOTE

# Ask servos what they will report, one question at a time -- sends no move and no torque command, but stops the servo driver for a few seconds (restarting it has made the shoulder sag: someone holds the arm). For each id: its id, position, input voltage and temperature, each read on its own with a 2 s wait, saying whether the servo answered with a value, answered with an error code, or did not answer, and how long it took; the position five times. The board library folds an error and silence into the same None, so the driver cannot tell them apart; this can. Then it starts the driver again and checks it came back
[group('robot: deploy and restart (someone at the robot)')]
robot-servo-probe ids="1 5 10" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "IDS='{{ids}}' bash -s" <<'REMOTE'
    sudo systemctl stop jetrover-arm-control
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONUNBUFFERED=1 PYTHONPATH="$sdk" python3 - <<'PY'
    import os, queue, struct, time
    from jetrover_arm_control.board_manager.robot_controller_sdk import Board, PacketFunction

    QUESTIONS = [("id", 0x12, "<BBbB"), ("position", 0x05, "<BBbh"), ("voltage mV", 0x07, "<BBbH"), ("temperature C", 0x09, "<BBbB")]

    def ask(board, servo, cmd, unpack, wait=2.0):
        # As Board.bus_servo_read_and_unpack, but keeping what it throws away: the error code, and silence apart from it.
        with board.servo_read_lock:
            try:
                board.bus_servo_queue.get_nowait()
            except queue.Empty:
                pass
            start = time.monotonic()
            board.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [cmd, servo])
            try:
                data = board.bus_servo_queue.get(block=True, timeout=wait)
            except queue.Empty:
                return f"NO ANSWER in {wait:.0f} s"
            ms = (time.monotonic() - start) * 1000
            try:
                sid, rcmd, success, *info = struct.unpack(unpack, data)
            except struct.error:
                return f"answered {ms:.0f} ms, unreadable reply {bytes(data).hex()}"
            if rcmd != cmd or sid != servo:
                return f"answered {ms:.0f} ms, but for servo {sid} question {rcmd:#x}: {bytes(data).hex()}"
            if success != 0:
                return f"answered {ms:.0f} ms with ERROR code {success}: {bytes(data).hex()}"
            return f"{info[0] if len(info) == 1 else info} ({ms:.0f} ms)"

    board = Board()
    board.enable_reception()
    time.sleep(0.5)
    for servo in [int(i) for i in os.environ["IDS"].split()]:
        print(f"--- servo {servo}", flush=True)
        for name, cmd, unpack in QUESTIONS:
            print(f"  {name:14} {ask(board, servo, cmd, unpack)}", flush=True)
            time.sleep(0.05)
        for n in range(4):
            print(f"  {'position':14} {ask(board, servo, 0x05, '<BBbh')}", flush=True)
            time.sleep(0.05)
    PY
    sudo systemctl start jetrover-arm-control
    sleep 5
    echo "--- driver: $(systemctl is-active jetrover-arm-control)"
    REMOTE

# Give a bus servo a new ID, e.g. a replacement that arrived with a factory ID another servo already has (2026-08-13: a new elbow came as 1, the base's; 2026-11-11: a new base came as 2, the shoulder's, and neither 1 nor 2 then answered). Moves nothing and sends no torque command; stops the servo driver for a few seconds (someone holds the arm). Refuses unless exactly one servo answers cleanly at `from` (five position reads, all clean: two servos on one ID garble every reply, so DISCONNECT every other servo with ID `from` first) and nothing answers at `to`; then writes the ID and checks the servo answers at `to` and nothing at `from`. Starts the driver again either way
[group('robot: deploy and restart (someone at the robot)')]
robot-servo-set-id from to remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    case "{{from}}{{to}}" in *[!0-9]*|"") echo "error: from and to are servo ids" >&2; exit 1 ;; esac
    [ "{{from}}" != "{{to}}" ] && [ "{{to}}" -ge 0 ] && [ "{{to}}" -le 253 ] || { echo "error: to is another id, 0..253" >&2; exit 1; }
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "FROM={{from}} TO={{to}} bash -s" <<'REMOTE'
    sudo systemctl stop jetrover-arm-control
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONUNBUFFERED=1 PYTHONPATH="$sdk" python3 - <<'PY'
    import os, queue, struct, sys, time
    from jetrover_arm_control.board_manager.robot_controller_sdk import Board, PacketFunction

    def ask(board, servo, cmd, unpack, wait=1.0):
        """(value, None) for a clean answer from that servo, else (None, why) -- as robot-servo-probe asks."""
        with board.servo_read_lock:
            try:
                board.bus_servo_queue.get_nowait()
            except queue.Empty:
                pass
            board.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [cmd, servo])
            try:
                data = board.bus_servo_queue.get(block=True, timeout=wait)
            except queue.Empty:
                return None, "no answer"
            try:
                sid, rcmd, success, *info = struct.unpack(unpack, data)
            except struct.error:
                return None, f"unreadable reply {bytes(data).hex()}"
            if rcmd != cmd or sid != servo or success != 0:
                return None, f"error reply {bytes(data).hex()}"
            return info[0], None

    def positions(board, servo, n=5):
        got = []
        for _ in range(n):
            v, why = ask(board, servo, 0x05, "<BBbh")
            got.append(v if why is None else why)
            time.sleep(0.05)
        return got

    old, new = int(os.environ["FROM"]), int(os.environ["TO"])
    board = Board()
    board.enable_reception()
    time.sleep(0.5)
    at_new = positions(board, new, 3)
    if any(isinstance(v, int) for v in at_new):
        print(f"REFUSED: a servo already answers at {new} ({at_new}); two servos on one id is what this fixes, not makes", flush=True)
        sys.exit(2)
    at_old = positions(board, old)
    print(f"servo {old}: positions {at_old}", flush=True)
    if not all(isinstance(v, int) for v in at_old):
        print(f"REFUSED: servo {old} does not answer cleanly ({at_old}). None is there, or more than one servo has id {old}: "
              f"disconnect every other servo with that id from the bus and run this again", flush=True)
        sys.exit(2)
    board.bus_servo_set_id(old, new)
    time.sleep(0.3)
    after_new, after_old = positions(board, new), positions(board, old, 3)
    print(f"after: servo {new} positions {after_new}; servo {old} {after_old}", flush=True)
    ok = all(isinstance(v, int) for v in after_new) and not any(isinstance(v, int) for v in after_old)
    print(f"{'DONE' if ok else 'FAILED'}: servo {old} is {'now' if ok else 'not cleanly'} id {new}", flush=True)
    sys.exit(0 if ok else 1)
    PY
    status=$?
    sudo systemctl start jetrover-arm-control
    sleep 5
    echo "--- driver: $(systemctl is-active jetrover-arm-control)"
    exit $status
    REMOTE

# Experiment, for a board that has stopped answering (just robot-board-diagnose: 0 bytes read): try to bring it back from the Jetson instead of the power switch. Stops the servo driver, opens the board's serial port itself, and asks servo 1 for its position: with both control lines released, then after a 100 ms DTR pulse, then after a 100 ms RTS pulse, stopping at the first that gets an answer. It prints which one worked, then starts the driver again and checks the feedback. First run, 2026-10-20: none did, so these lines do not reset the board (only the power switch did). A pulse that resets the board's controller can drop the servos' torque, so someone must hold the arm
[group('robot: deploy and restart (someone at the robot)')]
robot-board-reset remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<'REMOTE'
    sudo systemctl stop jetrover-arm-control
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONPATH="$sdk" python3 - <<'PY'
    import time
    import serial
    from jetrover_arm_control.board_manager.robot_controller_sdk import checksum_crc8

    def request():
        buf = [0xAA, 0x55, 5, 2, 0x05, 1]  # bus servo (5): read position (0x05) of servo 1
        return bytes(buf + [checksum_crc8(bytes(buf[2:]))])

    def answer(port, seconds):
        port.reset_input_buffer()
        port.write(request())
        got, end = b"", time.time() + seconds
        while time.time() < end:
            got += port.read(64)
        return got

    port = serial.Serial(None, 1000000, timeout=0.1)
    port.rts = False
    port.dtr = False
    port.port = "/dev/ttyACM0"
    port.open()
    time.sleep(0.5)
    got = answer(port, 1.5)
    print(f"lines released: {len(got)} bytes back {got[:24].hex()}")
    for line in ("dtr", "rts"):
        if got:
            break
        setattr(port, line, True)
        time.sleep(0.1)
        setattr(port, line, False)
        time.sleep(1.5)  # the controller boots
        got = answer(port, 2.0)
        print(f"after a {line.upper()} pulse: {len(got)} bytes back {got[:24].hex()}")
    port.close()
    print("RESULT: the board answers" if got else "RESULT: still silent; only the power switch is left")
    PY
    sudo systemctl start jetrover-arm-control
    sleep 6
    REMOTE
    just joint-probe 3

# Experiment, for a board that has stopped answering (just robot-board-usb: bulk OUT completes, nothing comes back): reset only the board's USB-serial chip (the CH9102, 1a86:55d4) at the USB level, as unplugging and replugging it would, without cutting its power or the robot's. Stops the servo driver, issues USBDEVFS_RESET to the chip, waits for /dev/ttyACM0 to come back, asks servo 1 for its position as robot-board-reset does, then starts the driver and shows its first stats. A driver restart already pulses DTR (which seems to reset the board's controller) and never revived a silent board (2026-10-20), so an answer here means the chip's USB side was what was stuck. The shoulder may sag while the driver is down, so someone must be at the robot
[group('robot: deploy and restart (someone at the robot)')]
robot-board-usb-reset remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<'REMOTE'
    dev=$(dirname "$(readlink -f /sys/class/tty/ttyACM0/device)")
    node=$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$dev/busnum")" "$(cat "$dev/devnum")")
    echo "--- the board's chip: $(basename "$dev") $(cat "$dev/idVendor"):$(cat "$dev/idProduct") $(cat "$dev/product"), $node"
    sudo systemctl stop jetrover-arm-control
    since=$(date '+%Y-%m-%d %H:%M:%S')
    sudo python3 - "$node" <<'PY'
    import fcntl, os, sys
    USBDEVFS_RESET = 0x5514  # _IO('U', 20)
    fd = os.open(sys.argv[1], os.O_WRONLY)
    try:
        fcntl.ioctl(fd, USBDEVFS_RESET, 0)
        print("USBDEVFS_RESET: done")
    except OSError as e:
        print(f"USBDEVFS_RESET failed: {e}")
    finally:
        os.close(fd)
    PY
    for i in $(seq 1 40); do [ -e /dev/ttyACM0 ] && break; sleep 0.25; done
    sleep 1
    echo "--- kernel since the reset"; journalctl -k --no-pager --since "$since" | tail -12
    echo "--- serial ports now: $(ls /dev/ttyACM* 2>/dev/null | tr '\n' ' ')"
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONPATH="$sdk" python3 - <<'PY'
    import time
    import serial
    from jetrover_arm_control.board_manager.robot_controller_sdk import checksum_crc8
    buf = [0xAA, 0x55, 5, 2, 0x05, 1]  # bus servo (5): read position (0x05) of servo 1
    request = bytes(buf + [checksum_crc8(bytes(buf[2:]))])
    port = serial.Serial(None, 1000000, timeout=0.1)
    port.rts = False
    port.dtr = False
    port.port = "/dev/ttyACM0"
    port.open()
    time.sleep(1.5)  # opening pulses DTR; give the controller time to boot if that reset it
    got = port.read(4096)
    print(f"unprompted in 1.5 s (a battery report comes every 5 s): {len(got)} bytes {got[:24].hex()}")
    port.write(request)
    end = time.time() + 2.0
    while time.time() < end:
        got += port.read(64)
    port.close()
    print("RESULT: the board answers after a USB reset of its chip" if got else "RESULT: still silent after a USB reset of its chip")
    PY
    sudo systemctl start jetrover-arm-control
    sleep 12
    echo "--- the driver's first stats"; journalctl -u jetrover-arm-control --no-pager --since "$since" | grep '\[stats' | tail -2 | cut -c1-300
    REMOTE

# Experiment, for a board that has stopped answering and survived robot-board-usb-reset: is the board's controller alive, and can the Jetson reset it? Stops the servo driver, then with the port open: listens 8 s after a DTR pulse, an RTS pulse and a pulse of both (asking servo 1 for its position half way), and tries both wirings of the usual auto-boot circuit to start the STM32's ROM bootloader (BOOT0 held, reset pulsed, then 0x7F at 115200 8E1, which a live STM32 answers with 0x79 and GET with its command list). Nothing is written to flash; it ends with a plain reset into the firmware, listens again and starts the driver. Each step prints the robot's clock, so a beep from the board can be matched to it. A reset of the controller can drop the servos' torque, so someone must hold the arm
[group('robot: deploy and restart (someone at the robot)')]
robot-board-boot-probe remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<'REMOTE'
    sudo systemctl stop jetrover-arm-control
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONUNBUFFERED=1 PYTHONPATH="$sdk" python3 - <<'PY'
    import time
    import serial
    from jetrover_arm_control.board_manager.robot_controller_sdk import checksum_crc8

    buf = [0xAA, 0x55, 5, 2, 0x05, 1]  # bus servo (5): read position (0x05) of servo 1
    REQUEST = bytes(buf + [checksum_crc8(bytes(buf[2:]))])

    def say(text):
        print(f"{time.strftime('%H:%M:%S')} {text}")

    def modem(port):
        return f"CTS {int(port.cts)} DSR {int(port.dsr)} RI {int(port.ri)} CD {int(port.cd)}"

    def listen(port, seconds, ask_at=None):
        got, start, asked = b"", time.time(), False
        while time.time() - start < seconds:
            if ask_at is not None and not asked and time.time() - start >= ask_at:
                port.write(REQUEST)
                asked = True
            got += port.read(256)
        return got

    def firmware_mode(port):
        port.baudrate, port.parity = 1000000, serial.PARITY_NONE

    def pulse(port, lines):
        for line in lines:
            setattr(port, line, True)
        time.sleep(0.1)
        for line in lines:
            setattr(port, line, False)

    port = serial.Serial(None, 1000000, timeout=0.05)
    port.rts = False
    port.dtr = False
    port.port = "/dev/ttyACM0"
    port.open()
    say(f"port open, lines released; inputs: {modem(port)}")
    got = listen(port, 6, ask_at=1)
    say(f"no pulse, 6 s: {len(got)} bytes {got[:24].hex()}")
    for lines in (["dtr"], ["rts"], ["dtr", "rts"]):
        say(f"pulse {'+'.join(l.upper() for l in lines)} 100 ms")
        pulse(port, lines)
        got = listen(port, 8, ask_at=4)
        say(f"  then 8 s: {len(got)} bytes {got[:24].hex()}; inputs: {modem(port)}")
    for boot0, reset in (("rts", "dtr"), ("dtr", "rts")):
        say(f"bootloader try: {boot0.upper()} held as BOOT0, {reset.upper()} pulsed as reset")
        setattr(port, boot0, True)
        time.sleep(0.05)
        pulse(port, [reset])
        time.sleep(0.3)
        port.baudrate, port.parity = 115200, serial.PARITY_EVEN
        port.reset_input_buffer()
        port.write(b"\x7f")
        ack = listen(port, 1)
        line = f"  0x7F -> {ack[:16].hex() or 'nothing'}"
        if ack[-1:] == b"\x79" or ack[-1:] == b"\x1f":
            port.write(b"\x00\xff")  # GET: version and supported commands
            line += f"; GET -> {listen(port, 1)[:20].hex() or 'nothing'}"
        say(line)
        setattr(port, boot0, False)
        firmware_mode(port)
        if ack:
            break
    say("plain reset into the firmware (DTR pulse, then RTS pulse)")
    pulse(port, ["dtr"])
    time.sleep(0.5)
    pulse(port, ["rts"])
    got = listen(port, 10, ask_at=5)
    say(f"  then 10 s: {len(got)} bytes {got[:24].hex()}")
    port.close()
    PY
    sudo systemctl start jetrover-arm-control
    sleep 12
    echo "--- the driver's first stats"; journalctl -u jetrover-arm-control --no-pager -n 40 | grep '\[stats' | tail -1 | cut -c1-300
    REMOTE

# Experiment, for a board that has stopped answering and survived robot-board-usb-reset: cut the USB port power of only the board's USB-serial chip for `off_s` seconds and restore it -- a real power reset of the chip (it is powered from USB, bmAttributes 0xa0), while the board's controller and the servos stay on battery. Uses the hub's per-port power switching (ClearPortFeature/SetPortFeature PORT_POWER), as uhubctl does. Runs detached on the Jetson, so the port comes back on even if the hub turns out to switch every port together and the Wi-Fi drops with it; the log is ~/board-port-power.log. Stops the servo driver first and starts it again after, so someone must be at the robot
[group('robot: deploy and restart (someone at the robot)')]
robot-board-usb-power-cycle off_s="3" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    ssh -o StrictHostKeyChecking=accept-new "$target" "cat > /tmp/board-port-power.sh" <<'REMOTE'
    set -u
    off_s=$1
    dev=$(dirname "$(readlink -f /sys/class/tty/ttyACM0/device)")
    name=$(basename "$dev"); hub=$(dirname "$dev"); port=${name##*.}
    hubnode=$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$hub/busnum")" "$(cat "$hub/devnum")")
    echo "$(date +%T) chip $name ($(cat "$dev/idVendor"):$(cat "$dev/idProduct")) on port $port of hub $(basename "$hub") ($hubnode)"
    for n in /sys/class/net/*; do p=$(readlink -f "$n/device" 2>/dev/null); case "$p" in *"/$(basename "$hub")/"*|*"/$(basename "$hub").") echo "$(date +%T) note: $(basename "$n") is behind the same hub ($p)";; esac; done
    systemctl stop jetrover-arm-control
    feature() {  # $1: 1 = ClearPortFeature, 3 = SetPortFeature; PORT_POWER = 8
        python3 - "$hubnode" "$1" "$port" <<'PY'
    import ctypes, fcntl, os, sys
    class Ctrl(ctypes.Structure):
        _fields_ = [("bRequestType", ctypes.c_uint8), ("bRequest", ctypes.c_uint8), ("wValue", ctypes.c_uint16),
                    ("wIndex", ctypes.c_uint16), ("wLength", ctypes.c_uint16), ("timeout", ctypes.c_uint32), ("data", ctypes.c_void_p)]
    USBDEVFS_CONTROL = (3 << 30) | (ctypes.sizeof(Ctrl) << 16) | (ord("U") << 8) | 0
    c = Ctrl(0x23, int(sys.argv[2]), 8, int(sys.argv[3]), 0, 1000, None)
    fd = os.open(sys.argv[1], os.O_RDWR)
    try:
        fcntl.ioctl(fd, USBDEVFS_CONTROL, c)
        print("ok")
    except OSError as e:
        print(f"failed: {e}")
    finally:
        os.close(fd)
    PY
    }
    echo "$(date +%T) port power off: $(feature 1)"
    sleep "$off_s"
    echo "$(date +%T) after ${off_s} s: chip in sysfs: $([ -e "$dev/idVendor" ] && echo yes || echo no); ttyACM: $(ls /dev/ttyACM* 2>/dev/null | tr '\n' ' ')"
    echo "$(date +%T) port power on: $(feature 3)"
    for i in $(seq 1 40); do [ -e /dev/ttyACM0 ] && break; sleep 0.25; done
    sleep 1
    echo "$(date +%T) ttyACM now: $(ls /dev/ttyACM* 2>/dev/null | tr '\n' ' ')"
    journalctl -k --no-pager --since "-$((off_s + 15)) s" | grep -E "usb 1-|cdc_acm|ttyACM" | tail -8
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONPATH="$sdk" python3 - <<'PY'
    import time
    import serial
    from jetrover_arm_control.board_manager.robot_controller_sdk import checksum_crc8
    buf = [0xAA, 0x55, 5, 2, 0x05, 1]
    request = bytes(buf + [checksum_crc8(bytes(buf[2:]))])
    port = serial.Serial(None, 1000000, timeout=0.1)
    port.rts = False
    port.dtr = False
    port.port = "/dev/ttyACM0"
    port.open()
    got = b""
    end = time.time() + 6.0
    while time.time() < end:
        got += port.read(256)
    unprompted = len(got)
    port.write(request)
    end = time.time() + 2.0
    while time.time() < end:
        got += port.read(256)
    port.close()
    print(f"{time.strftime('%T')} unprompted in 6 s: {unprompted} bytes; with the request: {len(got)} bytes {got[:24].hex()}")
    print(f"{time.strftime('%T')} RESULT: " + ("the board answers after a power reset of its USB chip" if got else "still silent after a power reset of its USB chip"))
    PY
    systemctl start jetrover-arm-control
    sleep 12
    journalctl -u jetrover-arm-control --no-pager -n 40 | grep '\[stats' | tail -1 | cut -c1-300
    echo "$(date +%T) done"
    REMOTE
    ssh "$target" "rm -f ~/board-port-power.log; sudo setsid nohup bash /tmp/board-port-power.sh {{off_s}} > ~/board-port-power.log 2>&1 < /dev/null &"
    for i in $(seq 1 30); do
        sleep 2
        if out=$(ssh -o ConnectTimeout=5 "$target" 'cat ~/board-port-power.log' 2>/dev/null) && grep -q " done$" <<<"$out"; then echo "$out"; exit 0; fi
    done
    echo "no 'done' in ~/board-port-power.log after 60 s; what it has so far:"; ssh -o ConnectTimeout=5 "$target" 'cat ~/board-port-power.log' || echo "(the robot is unreachable: the Wi-Fi may be behind that hub; it powers the port back on by itself)"
    exit 1

# Is the board's controller still receiving and executing commands, whatever it sends back? Stops the servo driver, then three times, 4 s apart: three short beeps (2 kHz) and a fast blink of the board's LED, sent with the SDK's own set_buzzer/set_led straight to the serial port (not the /robot/buzzer topic, which crashes the driver), and prints any bytes the board sends meanwhile. Someone at the robot listens: beeps mean the controller runs and receives, so a silent board's fault is in its transmit path. Starts the driver again after, so someone must be at the robot
[group('robot: deploy and restart (someone at the robot)')]
robot-board-beep remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<'REMOTE'
    sudo systemctl stop jetrover-arm-control
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONUNBUFFERED=1 PYTHONPATH="$sdk" python3 - <<'PY'
    import time
    from jetrover_arm_control.board_manager.robot_controller_sdk import Board
    board = Board(device="/dev/ttyACM0", timeout=0.05)
    got = b""
    for n in range(3):
        print(f"{time.strftime('%T')} beep {n + 1}/3: three short beeps, LED blinking")
        board.set_buzzer(2000, 0.12, 0.12, 3)
        board.set_led(0.1, 0.1, 10)
        end = time.time() + 4
        while time.time() < end:
            got += board.port.read(256)
    board.port.close()
    print(f"{time.strftime('%T')} the board sent {len(got)} bytes meanwhile {got[:24].hex()}")
    PY
    sudo systemctl start jetrover-arm-control
    REMOTE

# Moves ONE servo, the base (motor 1) or the gripper (motor 10): is a silent board's controller still executing commands? Writes the given pulses straight to the board's serial port with the SDK's bus_servo_set_position, one every 3 s, each over 1.5 s, beside the running driver (no driver restart, so the shoulder cannot sag), and prints the robot's clock at each so camera frames (just camera-view) can be matched to it. The camera sees the base turn the whole arm; it cannot see the gripper. Limits: the base within 440..560 (+-14 degrees of its centre, 500), the gripper within its open..closed 116..645. Nothing else moves. If the servo moves while the board sends nothing back, its controller receives and runs and only its transmit path is dead. Confirm the arm is clear before running
[group('robot: deploy and restart (someone at the robot)')]
robot-board-servo-test motor pulses remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    case "{{motor}}" in 1) lo=440 hi=560 ;; 10) lo=116 hi=645 ;; *) echo "error: motor {{motor}}: only the base (1) or the gripper (10)" >&2; exit 2 ;; esac
    pulses=$(echo "{{pulses}}" | tr ',' ' ')
    for p in $pulses; do
        if ! [[ "$p" =~ ^[0-9]+$ ]] || [ "$p" -lt $lo ] || [ "$p" -gt $hi ]; then echo "error: pulse $p for motor {{motor}} is outside $lo..$hi" >&2; exit 2; fi
    done
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<REMOTE
    sdk=\$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONUNBUFFERED=1 PYTHONPATH="\$sdk" python3 - {{motor}} $pulses <<'PY'
    import sys, time
    from jetrover_arm_control.board_manager.robot_controller_sdk import Board
    board = Board(device="/dev/ttyACM0", timeout=0.05)
    motor, got = int(sys.argv[1]), b""
    for pulse in map(int, sys.argv[2:]):
        print(f"{time.strftime('%T')} motor {motor} to pulse {pulse} over 1.5 s")
        board.bus_servo_set_position(1.5, [[motor, pulse]])
        end = time.time() + 3
        while time.time() < end:
            got += board.port.read(256)
    board.port.close()
    print(f"{time.strftime('%T')} the board sent {len(got)} bytes meanwhile {got[:24].hex()}")
    PY
    REMOTE

# Experiment, for a silent board: start the STM32's ROM bootloader through the board's USB-serial port with the auto-download sequence of Hiwonder's circuit (RTS asserted -> BOOT0 high; RTS asserted with DTR released -> reset; from the RRC Lite schematic; wiring=swapped exchanges DTR and RTS), and if it answers, read -- never write or erase -- the controller's chip id, its reset-cause flags (RCC_CSR) and the live levels of its IMU I2C pins (PB10 SCL, PB11 SDA) and bus-servo pins (PC7 RX, PG6 TX, PE7), then reset it back into its firmware and listen for it. Readout Unprotect, Write and Erase are never sent. Stops the servo driver for the duration and starts it again; the controller's reset may drop the servos' torque, so confirm the arm may sag before running
[group('robot: deploy and restart (someone at the robot)')]
robot-board-bootloader dev="/dev/ttyACM0" wiring="hiwonder" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<'REMOTE'
    sudo systemctl stop jetrover-arm-control
    sudo python3 - "{{dev}}" "{{wiring}}" <<'PY'
    import fcntl, os, struct, sys, termios, time
    dev, wiring = sys.argv[1], sys.argv[2]
    if wiring not in ("hiwonder", "swapped"):
        sys.exit(f"wiring must be hiwonder (RTS -> BOOT0, RTS with DTR released -> reset) or swapped (DTR and RTS exchanged), not {wiring}")
    TIOCMSET, DTR, RTS = 0x5418, 0x002, 0x004
    ACK, NACK = 0x79, 0x1F

    def say(text):
        print(f"{time.strftime('%T')} {text}", flush=True)

    def lines(dtr, rts):  # both at once, so no half-step resets the controller by accident
        if wiring == "swapped":
            dtr, rts = rts, dtr
        fcntl.ioctl(fd, TIOCMSET, struct.pack("i", (DTR if dtr else 0) | (RTS if rts else 0)))

    def mode(baud, even):
        a = termios.tcgetattr(fd)
        a[0] = a[1] = a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | (termios.PARENB if even else 0)
        a[4] = a[5] = getattr(termios, f"B{baud}")
        a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
        termios.tcsetattr(fd, termios.TCSANOW, a)
        termios.tcflush(fd, termios.TCIOFLUSH)

    def read(n, seconds=1.0):
        got, end = b"", time.time() + seconds
        while len(got) < n and time.time() < end:
            try:
                got += os.read(fd, n - len(got))
            except BlockingIOError:
                time.sleep(0.002)
        return got

    def command(code):
        os.write(fd, bytes([code, code ^ 0xFF]))
        return read(1)

    def read_word(address):
        if command(0x11) != bytes([ACK]):
            return None, "READ MEMORY refused (read protection?)"
        a = struct.pack(">I", address)
        os.write(fd, a + bytes([a[0] ^ a[1] ^ a[2] ^ a[3]]))
        if read(1) != bytes([ACK]):
            return None, "address refused"
        os.write(fd, bytes([3, 3 ^ 0xFF]))
        if read(1) != bytes([ACK]):
            return None, "length refused"
        data = read(4)
        return (struct.unpack("<I", data)[0], "") if len(data) == 4 else (None, f"short read {data.hex()}")

    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)  # opening asserts DTR and RTS: BOOT0 high, no reset
    try:
        say("entry: reset with BOOT0 high (RTS, DTR released), then release the reset (DTR) and wait")
        lines(dtr=False, rts=True)
        time.sleep(0.1)
        lines(dtr=True, rts=True)
        time.sleep(0.3)
        mode(115200, even=True)
        os.write(fd, b"\x7f")
        first = read(1)
        say(f"0x7F -> {first.hex() or 'nothing'}" + ("  (ACK: the ROM bootloader is running)" if first == bytes([ACK]) else ""))
        if first in (bytes([ACK]), bytes([NACK])):
            if command(0x00) == bytes([ACK]):
                n = read(1)
                body = read(n[0] + 1) if n else b""
                read(1)
                say(f"GET: bootloader version {body[:1].hex()}, commands {body[1:].hex(' ')}")
            if command(0x02) == bytes([ACK]):
                n = read(1)
                pid = read(n[0] + 1) if n else b""
                read(1)
                say(f"GET ID: product 0x{pid.hex()} (0x0413 is the STM32F405/407)")
            names = [("RCC_CSR", 0x40023874), ("GPIOB_IDR", 0x40020410), ("GPIOC_IDR", 0x40020810),
                     ("GPIOD_IDR", 0x40020C10), ("GPIOE_IDR", 0x40021010), ("GPIOG_IDR", 0x40021810)]
            words = {}
            for name, address in names:
                value, why = read_word(address)
                words[name] = value
                say(f"{name} @0x{address:08x}: " + (f"0x{value:08x}" if value is not None else why))
                if value is None:
                    break
            if words.get("RCC_CSR") is not None:
                flags = {31: "low-power", 30: "window watchdog", 29: "independent watchdog", 28: "software",
                         27: "power-on/down", 26: "reset pin", 25: "brown-out"}
                csr = words["RCC_CSR"]
                say("reset causes recorded since they were last cleared: " + ", ".join(v for b, v in flags.items() if csr >> b & 1))
            bit = lambda name, n: None if words.get(name) is None else (words[name] >> n) & 1
            if bit("GPIOB_IDR", 10) is not None:
                say(f"IMU I2C: SCL (PB10) {bit('GPIOB_IDR', 10)}, SDA (PB11) {bit('GPIOB_IDR', 11)}  (idle both 1; SDA 0 = a sensor holding the bus)")
            if bit("GPIOC_IDR", 7) is not None:
                say(f"bus servo: RX (PC7) {bit('GPIOC_IDR', 7)}, TX (PG6) {bit('GPIOG_IDR', 6)}, PE7 {bit('GPIOE_IDR', 7)}  (an idle bus reads 1)")
            if bit("GPIOD_IDR", 9) is not None:
                say(f"host UART3 pins: PD8 {bit('GPIOD_IDR', 8)}, PD9 {bit('GPIOD_IDR', 9)}")
        say("exit: reset with BOOT0 low -- reset (RTS, DTR released), then release both")
        lines(dtr=False, rts=True)
        time.sleep(0.1)
        lines(dtr=False, rts=False)
        mode(1000000, even=False)
        got = read(4096, 8.0)
        say(f"firmware, 8 s after the reset: {len(got)} bytes {got[:24].hex()}")
    finally:
        lines(dtr=False, rts=False)
        os.close(fd)
    PY
    sudo systemctl start jetrover-arm-control
    sleep 12
    journalctl -u jetrover-arm-control --no-pager -n 40 | grep '\[stats' | tail -1 | cut -c1-260
    REMOTE

# Moves nothing, makes noise: does a silent board still execute commands that do not touch the servos? Records 15 s from the robot's microphone array (iFlytek) while it plays two control tones on the robot's speaker (1 kHz at 1 s, 1.5 kHz at 12.5 s: proves the microphones hear the robot's surroundings) and sends the board buzzer commands (2 kHz x3 at 3 s, 3 kHz x3 at 6 s, a UART break then 2 kHz x3 at 9 s) on its serial port beside the running driver, then prints, per 100 ms, which tone bands rose above the noise. The audio is analysed on the robot and deleted; only band levels come back. Opens the port without toggling the reset lines (both released at once)
[group('robot: checks and diagnostics (nothing moves)')]
robot-board-audio-test dev="/dev/ttyACM0" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "bash -s" <<'REMOTE'
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    # OPENBLAS_CORETYPE: numpy's OpenBLAS dies with SIGILL on the Nano's Cortex-A57 without it.
    sudo env PYTHONPATH="$sdk" PYTHONUNBUFFERED=1 OPENBLAS_CORETYPE=ARMV8 python3 - "{{dev}}" <<'PY'
    import fcntl, math, os, struct, subprocess, sys, termios, time, wave
    import numpy as np
    from jetrover_arm_control.board_manager.robot_controller_sdk import checksum_crc8
    dev = sys.argv[1]
    MICS = {"iflytek": "plughw:CARD=XFMDPV0018,DEV=0"}  # the C-Media dongle (the speaker) has no microphone
    SPEAKER = "plughw:CARD=Device,DEV=0"
    RATE, SECONDS = 16000, 15

    def tone_file(path, freq, secs, amp=0.25, rate=48000):
        with wave.open(path, "wb") as w:
            w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate)
            n = int(secs * rate)
            w.writeframes(b"".join(struct.pack("<h", int(amp * 32767 * math.sin(2 * math.pi * freq * i / rate) * min(1, i / 480, (n - i) / 480))) for i in range(n)))

    def frame(func, data):
        body = [func, len(data)] + list(data)
        return bytes([0xAA, 0x55] + body + [checksum_crc8(bytes(body))])

    def buzzer(fd, freq, on_ms=300, off_ms=200, repeat=3):
        os.write(fd, frame(2, struct.pack("<HHHH", freq, on_ms, off_ms, repeat)))

    tone_file("/tmp/at_1k.wav", 1000, 0.4); tone_file("/tmp/at_1k5.wav", 1500, 0.4)
    recs = {name: subprocess.Popen(["arecord", "-q", "-D", d, "-f", "S16_LE", "-r", str(RATE), "-c", "1", "-d", str(SECONDS), f"/tmp/at_{name}.wav"],
                                   stderr=subprocess.PIPE) for name, d in MICS.items()}
    t0 = time.time()
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.ioctl(fd, 0x5418, struct.pack("i", 0))  # TIOCMSET: DTR and RTS released together, so no reset
    events = [(1.0, "speaker 1 kHz (control)", lambda: subprocess.Popen(["aplay", "-q", "-D", SPEAKER, "/tmp/at_1k.wav"])),
              (3.0, "board buzzer 2 kHz x3", lambda: buzzer(fd, 2000)),
              (6.0, "board buzzer 3 kHz x3", lambda: buzzer(fd, 3000)),
              (9.0, "UART break", lambda: termios.tcsendbreak(fd, 0)),
              (9.7, "board buzzer 2 kHz x3", lambda: buzzer(fd, 2000)),
              (12.5, "speaker 1.5 kHz (control)", lambda: subprocess.Popen(["aplay", "-q", "-D", SPEAKER, "/tmp/at_1k5.wav"]))]
    for at, label, act in events:
        time.sleep(max(0, at - (time.time() - t0)))
        try:
            act(); print(f"t={time.time() - t0:5.2f} s  {label}")
        except Exception as e:
            print(f"t={time.time() - t0:5.2f} s  {label}: FAILED {e}")
    os.close(fd)
    for name, r in recs.items():
        r.wait()
        err = r.stderr.read().decode().strip()
        if err: print(f"{name} recording: {err[:200]}")
    bands = {"1k": 1000, "1k5": 1500, "2k": 2000, "3k": 3000, "2.4-3.2k": None}
    for name in MICS:
        path = f"/tmp/at_{name}.wav"
        if not os.path.exists(path) or os.path.getsize(path) < 1000:
            print(f"--- {name}: no recording"); continue
        with wave.open(path) as w:
            x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32) / 32768
        os.remove(path)
        n, hop = 2048, 1600  # 0.128 s windows every 0.1 s
        win = np.hanning(n)
        f = np.fft.rfftfreq(n, 1 / RATE)
        frames = [np.abs(np.fft.rfft(x[i:i + n] * win)) ** 2 for i in range(0, len(x) - n, hop)]
        S = np.array(frames)
        def band(c):
            m = (f > 2400) & (f < 3200) if c is None else (f > c - 60) & (f < c + 60)
            return 10 * np.log10(S[:, m].sum(axis=1) + 1e-12)
        print(f"--- {name}: {len(x) / RATE:.1f} s, rms {20 * np.log10(np.sqrt(np.mean(x ** 2)) + 1e-9):.0f} dBFS; tone bands more than 12 dB above their median:")
        hits = []
        for label, c in bands.items():
            e = band(c); floor = np.median(e)
            for i in np.where(e > floor + 12)[0]:
                hits.append((i * hop / RATE, label, e[i] - floor))
        if not hits:
            print("    none")
        for t, label, db in sorted(hits):
            print(f"    t={t:5.1f} s  {label:<9} +{db:4.0f} dB")
    PY
    sudo rm -f /tmp/at_1k.wav /tmp/at_1k5.wav
    REMOTE

# Experiment: cut one port of the Jetson's USB hub (1-2, the Nano devkit's RTS5411) for `off_s` seconds with the port claimed first (USBDEVFS_CLAIM_PORT, as uhubctl does), so the kernel's hub driver cannot power it back on or re-enumerate it while it is off. Reports, every half second while off, the hub's view of the port (connected / power) and whether the device is still in sysfs: a device that stays "connected" with its port unpowered is powered from somewhere else. Port 2 is the servo board's USB chip: the driver is stopped first, the board is asked for a servo position after power returns, and the driver is started again. The Wi-Fi is on PCIe, so no hub port carries the connection
[group('robot: checks and diagnostics (nothing moves)')]
robot-hub-port-test port="4" off_s="10" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "sudo bash -s {{port}} {{off_s}}" <<'REMOTE'
    port=$1; off_s=$2; hub=/sys/bus/usb/devices/1-2; dev=$hub/1-2.$port
    [ -e "$dev/idVendor" ] || { echo "nothing on hub 1-2 port $port"; exit 2; }
    for n in /sys/class/net/*; do case "$(readlink -f "$n/device" 2>/dev/null)" in */1-2/*|*/1-2.*) echo "refusing: $(basename "$n") is behind hub 1-2"; exit 2;; esac; done
    # The board's chip by its USB id, not by ttyACM0, which is missing whenever cdc_acm is not bound.
    board=""; for d in $hub/1-2.*; do [ "$(cat "$d/idVendor" 2>/dev/null):$(cat "$d/idProduct" 2>/dev/null)" = "1a86:55d4" ] && board=$(basename "$d"); done
    echo "$(date +%T) port $port: $(cat "$dev/idVendor"):$(cat "$dev/idProduct") $(cat "$dev/product" 2>/dev/null), bmAttributes $(cat "$dev/bmAttributes")$([ "1-2.$port" = "$board" ] && echo ' -- the servo board')"
    [ "1-2.$port" = "$board" ] && systemctl stop jetrover-arm-control
    hubnode=$(printf '/dev/bus/usb/%03d/%03d' "$(cat "$hub/busnum")" "$(cat "$hub/devnum")")
    since=$(date '+%Y-%m-%d %H:%M:%S')
    python3 - "$hubnode" "$port" "$off_s" "$dev" <<'PY'
    import ctypes, fcntl, os, sys, time
    hubnode, port, off_s, dev = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
    class Ctrl(ctypes.Structure):
        _fields_ = [("bRequestType", ctypes.c_uint8), ("bRequest", ctypes.c_uint8), ("wValue", ctypes.c_uint16),
                    ("wIndex", ctypes.c_uint16), ("wLength", ctypes.c_uint16), ("timeout", ctypes.c_uint32), ("data", ctypes.c_void_p)]
    CONTROL = (3 << 30) | (ctypes.sizeof(Ctrl) << 16) | (ord("U") << 8) | 0
    CLAIM_PORT, RELEASE_PORT = (2 << 30) | (4 << 16) | (ord("U") << 8) | 24, (2 << 30) | (4 << 16) | (ord("U") << 8) | 25
    fd = os.open(hubnode, os.O_RDWR)
    t0 = time.time()
    def say(text): print(f"{time.strftime('%T')} +{time.time() - t0:5.2f} s  {text}", flush=True)
    def status():
        buf = (ctypes.c_uint8 * 4)()
        fcntl.ioctl(fd, CONTROL, Ctrl(0xA3, 0, 0, port, 4, 1000, ctypes.cast(buf, ctypes.c_void_p)))
        st = buf[0] | buf[1] << 8
        return f"hub says connected {st & 1}, power {st >> 8 & 1}; device in sysfs: {'yes' if os.path.exists(dev + '/idVendor') else 'no'}"
    def power(on):
        fcntl.ioctl(fd, CONTROL, Ctrl(0x23, 3 if on else 1, 8, port, 0, 1000, None))  # Set/ClearPortFeature(PORT_POWER)
    claimed = False
    try:
        fcntl.ioctl(fd, CLAIM_PORT, ctypes.c_uint(port)); claimed = True
        say(f"claimed port {port}; {status()}")
        power(False)
        say("power OFF")
        end = time.time() + off_s
        while time.time() < end:
            time.sleep(0.5)
            say(status())
        power(True)
        say("power ON")
        time.sleep(0.5)
        say(status())
    finally:
        if claimed:
            fcntl.ioctl(fd, RELEASE_PORT, ctypes.c_uint(port))
        os.close(fd)
    say("port released to the kernel")
    PY
    for i in $(seq 1 40); do sleep 0.25; [ -e "$dev/idVendor" ] && break; done
    sleep 1
    # A device that enumerates while the port is still claimed is left unconfigured (the kernel does not
    # configure a device user space owns): configure it, so its drivers (cdc_acm, usbhid) bind again.
    if [ -e "$dev/idVendor" ] && [ -z "$(cat "$dev/bConfigurationValue" 2>/dev/null)" ]; then
        echo 1 > "$dev/bConfigurationValue" && echo "$(date +%T) configured it (it came up while the port was claimed)"
        for i in $(seq 1 20); do sleep 0.25; [ "1-2.$port" != "$board" ] || [ -e /dev/ttyACM0 ] && break; done
    fi
    echo "$(date +%T) after: device in sysfs: $([ -e "$dev/idVendor" ] && echo yes || echo no); interfaces: $(cat "$dev/bNumInterfaces" 2>/dev/null)$([ "1-2.$port" = "$board" ] && echo "; ttyACM0: $([ -e /dev/ttyACM0 ] && echo yes || echo no)")"
    journalctl -k --no-pager --since "$since" | grep -E "usb 1-2\.$port[: ]" | cut -c1-110
    if [ "1-2.$port" = "$board" ]; then
        sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
        PYTHONPATH="$sdk" python3 - <<'PY'
    import fcntl, os, struct, time
    from jetrover_arm_control.board_manager.robot_controller_sdk import checksum_crc8
    import termios
    fd = os.open("/dev/ttyACM0", os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    fcntl.ioctl(fd, 0x5418, struct.pack("i", 0))
    a = termios.tcgetattr(fd); a[0] = a[1] = a[3] = 0; a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL; a[4] = a[5] = termios.B1000000
    termios.tcsetattr(fd, termios.TCSANOW, a)
    got, end = b"", time.time() + 6
    while time.time() < end:
        try: got += os.read(fd, 4096)
        except BlockingIOError: time.sleep(0.01)
    body = [5, 2, 0x05, 1]
    os.write(fd, bytes([0xAA, 0x55] + body + [checksum_crc8(bytes(body))]))
    end = time.time() + 2
    while time.time() < end:
        try: got += os.read(fd, 4096)
        except BlockingIOError: time.sleep(0.01)
    os.close(fd)
    print(f"{time.strftime('%T')} board: {len(got)} bytes in 8 s {got[:24].hex()}  ->  " + ("ANSWERS" if got else "still silent"))
    PY
        systemctl start jetrover-arm-control
    fi
    REMOTE

# Restart the servo bus driver (jetrover-arm-control), which reopens its serial link to the Hiwonder board. For when the board stopped answering (just ros-check shows no feedback_array or battery messages) after a brown-out or a reset. It interrupts the arm, and the shoulder may sag while the driver comes back (seen 2026-10-12), so someone must be at the robot. Afterwards the feedback should flow again
[group('robot: deploy and restart (someone at the robot)')]
restart-arm-driver remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "sudo systemctl restart jetrover-arm-control; sleep 5; systemctl status jetrover-arm-control --no-pager -n 8"
    just ros-check 4

# Switch off as much of the robot as software can, then halt the Jetson (the arm goes limp: someone holds it and lowers it). Stops an onboard pilot run and every service (RobotHost, CameraHost, relay, servo driver) so nothing commands the arm, switches off torque on every arm servo (1-5 and the gripper, 10; 0x0B, read back) and stops the wheel motors, then `sudo poweroff`, so the SD card is not cut mid-write. Nothing in the board's protocol powers the board itself off, so the board, the servos' own electronics and its low-battery alarm stay on battery until someone flips the power switch; with torque off they draw little. If the servo board has gone silent, run just robot-board-diagnose first (it needs the fault present): torque cannot be switched off then, and the shutdown says so and halts the Jetson anyway
[group('robot: deploy and restart (someone at the robot)')]
robot-shutdown remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -uo pipefail
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    echo "This switches off torque on every arm servo: the ARM FALLS. Someone must hold it and lower it."
    read -r -p "Someone is holding the arm? Enter to shut down, Ctrl+C to abort " _
    ssh -o StrictHostKeyChecking=accept-new "$target" "bash -s" <<'REMOTE'
    touch ~/recordings/.pilot-stop 2>/dev/null
    p=$(cat ~/recordings/.pilot-onboard.pid 2>/dev/null)
    for i in $(seq 1 20); do { [ -n "$p" ] && kill -0 "$p" 2>/dev/null; } || break; sleep 0.5; done
    rm -f ~/recordings/.pilot-stop
    sudo systemctl stop teleop-robothost teleop-camerahost jetrover-relay jetrover-arm-control
    sdk=$(ls -d /home/jetson/teleop_ros_current/install/jetrover_arm_control/lib/python3*/site-packages | head -1)
    PYTHONUNBUFFERED=1 PYTHONPATH="$sdk" timeout 30 python3 - <<'PY'
    import time
    from jetrover_arm_control.board_manager.robot_controller_sdk import Board, PacketFunction

    names = {1: "base yaw", 2: "shoulder", 3: "elbow", 4: "wrist pitch", 5: "wrist roll", 10: "gripper"}
    board = Board()
    board.enable_reception()
    time.sleep(0.5)
    board.set_motor_speed([[m, 0.0] for m in (1, 2, 3, 4)])
    for n in (5, 4, 3, 2, 1):
        print(f"torque off in {n} s: hold the arm", flush=True)
        time.sleep(1)
    still_on = []
    for i in names:
        # Torque off is sub-command 0x0B on this board (the opposite of Hiwonder's published SDK,
        # measured 2026-10-21). Sent raw, so it does not depend on which SDK version is deployed.
        board.buf_write(PacketFunction.PACKET_FUNC_BUS_SERVO, [0x0B, i])
        time.sleep(0.02)
        got = board.bus_servo_read_torque_state(i)
        state = got[0] if got else None
        print(f"  {names[i]} (motor {i}): torque {'off' if state == 0 else 'NO ANSWER' if state is None else 'STILL ON'}", flush=True)
        if state != 0:
            still_on.append(names[i])
    print("TORQUE OFF on every arm servo." if not still_on else
          f"NOT CONFIRMED OFF: {', '.join(still_on)} (board silent? just robot-board-diagnose before the switch)", flush=True)
    PY
    echo "--- halting the Jetson"
    sudo poweroff
    REMOTE
    echo "Jetson halting (allow ~20 s). The board, the servos' electronics and the low-battery alarm are still on battery: flip the power switch."

# Read-only: the battery reading jetrover-arm-control publishes (millivolts, from the Hiwonder board), plus the Jetson's own supply rails. A continuous beep from the robot is usually the board's low-battery alarm: check this first
[group('robot: checks and diagnostics (nothing moves)')]
robot-battery remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "r=/home/jetson/teleop_ros_current; [ -d \$r/src ] || r=/home/jetson/projects/jetrover-teleop-ros; f=\$r/src/jetrover_arm_control/jetrover_arm_control/robot_controller_node.py; \
         topic=\$(grep -o -E \"create_publisher\\(Int32, *['\\\"][^'\\\"]+\" \$f | head -1 | sed -E \"s/.*['\\\"]//\"); \
         echo \"battery topic: \${topic:-not found}\"; grep -n -E 'create_timer|def getBattery|getBattery\\(' \$f \$r/src/jetrover_arm_control/jetrover_arm_control/*.py 2>/dev/null | grep -i -E 'batter|timer' | head -6; \
         source /opt/ros/foxy/setup.bash; export ROS_LOCALHOST_ONLY=1; \
         echo '--- battery messages for 6 s (published every 5 s; none means the board did not answer, or ROS discovery was too slow):'; [ -n \"\$topic\" ] && (timeout 6 ros2 topic echo \"\$topic\" 2>&1 | head -4); \
         echo '--- Jetson supply (mV, mA):'; for d in /sys/bus/i2c/drivers/ina3221x/*/iio:device*; do \
           for c in 0 1 2; do n=\$(cat \$d/rail_name_\$c 2>/dev/null) && echo \"\$n: \$(cat \$d/in_voltage\${c}_input 2>/dev/null) mV, \$(cat \$d/in_current\${c}_input 2>/dev/null) mA\"; done; done; true"

# Build the ROS 2 workspace in robot/ros/ on the Jetson and switch the two ROS services to it (docs/adr/0019): copies the sources to a new ~/teleop_ros_deploy_<time>/, builds it there with colcon, runs its plain-Python tests there, then points ~/teleop_ros_current at it, installs robot/systemd's two ROS units (they source ~/teleop_ros_current) and restarts them. `just deploy-ros false` only uploads and builds, touching nothing that runs. Restarting interrupts the arm (the shoulder may sag), so someone must be at the robot. Roll back by pointing ~/teleop_ros_current at an earlier deploy and restarting the two services
[group('robot: deploy and restart (someone at the robot)')]
deploy-ros activate="true" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{activate}}" in true|false) ;; *) echo "error: activate must be true or false, got '{{activate}}'" >&2; exit 1 ;; esac
    host=$(just _robot-host "{{remote_host}}")
    target="{{remote_user}}@$host"
    case "$host" in *:*) scp_dest="{{remote_user}}@[$host]" ;; *) scp_dest="$target" ;; esac
    remote_dir="teleop_ros_deploy_$(date +%Y%m%d-%H%M%S)"
    archive=$(mktemp -u --suffix=.tar.gz)
    trap 'rm -f "$archive"' EXIT
    tar czf "$archive" -C robot/ros --exclude=build --exclude=install --exclude=log --exclude='__pycache__' .
    scp -q -o StrictHostKeyChecking=accept-new "$archive" "${scp_dest}:/tmp/${remote_dir}.tar.gz"
    scp -q -o StrictHostKeyChecking=accept-new robot/systemd/jetrover-relay.service robot/systemd/jetrover-arm-control.service "${scp_dest}:/tmp/"
    echo "Building in ~/${remote_dir} (a few minutes on the Jetson)..." >&2
    ssh -o StrictHostKeyChecking=accept-new "$target" "
        set -e
        mkdir -p ~/${remote_dir} && tar xzf /tmp/${remote_dir}.tar.gz -C ~/${remote_dir} && rm -f /tmp/${remote_dir}.tar.gz
        cd ~/${remote_dir} && source /opt/ros/foxy/setup.bash && colcon build 2>&1 | tail -4
        test -f ~/${remote_dir}/install/setup.bash
        echo '--- the plain-Python tests (relay protocol, stale tracking, servo controller, write gate, read backoff, session log):'
        PYTHONPATH=src/teleop_relay:src/jetrover_arm_control python3 -m pytest -q -p no:cacheprovider \
            src/teleop_relay/test/test_relay_protocol.py src/teleop_relay/test/test_relay_protocol_golden.py \
            src/teleop_relay/test/test_stale_tracked_value.py \
            src/jetrover_arm_control/test/test_servo_controller.py src/jetrover_arm_control/test/test_read_backoff.py \
            src/jetrover_arm_control/test/test_session_log.py src/jetrover_arm_control/test/test_write_gate.py 2>&1 | tail -6
        exit \${PIPESTATUS[0]}
    "
    # The build every recorded session's session.json names (docs/adr/0021): ~/teleop_ros_current/BUILD_INFO.
    printf '{"sha": "%s", "dirty": %s}\n' "$(git rev-parse HEAD)" "$([ -n "$(git status --porcelain --untracked-files=no -- robot/ros)" ] && echo true || echo false)" \
        | ssh -o StrictHostKeyChecking=accept-new "$target" "cat > ~/${remote_dir}/BUILD_INFO"
    if [ "{{activate}}" != "true" ]; then
        echo "Built ~/${remote_dir}; nothing running was changed. Activate it with: just deploy-ros"
        exit 0
    fi
    ssh -o StrictHostKeyChecking=accept-new "$target" "
        set -e
        ln -sfn ~/${remote_dir} ~/teleop_ros_current
        sudo cp /tmp/jetrover-relay.service /tmp/jetrover-arm-control.service /etc/systemd/system/
        rm -f /tmp/jetrover-relay.service /tmp/jetrover-arm-control.service
        sudo systemctl daemon-reload
        sudo systemctl restart jetrover-arm-control jetrover-relay
        sleep 6
        systemctl status jetrover-arm-control jetrover-relay --no-pager -n 4
    "
    just ros-check 4

# Print systemctl status for the Jetson-side services (teleop-robothost, jetrover-relay, jetrover-arm-control) in one shot, and the commits RobotHost and the ROS side were deployed from (the way back) -- see robot/systemd/README.md
[group('robot: checks and diagnostics (nothing moves)')]
robot-status remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "systemctl status teleop-robothost jetrover-relay jetrover-arm-control --no-pager -n 5; s=\$?; for c in robothost teleop_ros; do echo \"\$c runs \$(cat ~/\${c}_current/BUILD_INFO 2>/dev/null || echo 'an unknown commit: no BUILD_INFO')\"; done; exit \$s"

# Read-only: the Jetson's Wi-Fi profiles, visible networks, IPv4/IPv6 addresses, routes and Tailscale state -- moves nothing; run before and after `robot-wifi-join`
[group('robot: checks and diagnostics (nothing moves)')]
robot-net-status remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" 'bash -s' <<'REMOTE'
    echo "== $(hostname): network profiles (name:type:device:autoconnect:priority)"
    nmcli -t -f NAME,TYPE,DEVICE,AUTOCONNECT,AUTOCONNECT-PRIORITY connection show 2>&1 || echo "nmcli unavailable"
    echo "== visible Wi-Fi (* = in use; in-use:ssid:signal:security)"
    nmcli -t -f IN-USE,SSID,SIGNAL,SECURITY device wifi list 2>&1 | head -20 || true
    echo "== IPv4"; ip -4 -brief addr show
    echo "== IPv6"; ip -6 -brief addr show
    echo "== default routes"; ip route show default; ip -6 route show default
    echo "== tailscale"; tailscale status 2>&1 | head -5 || true
    echo "== services that may manage Wi-Fi"
    systemctl list-units --type=service --no-pager --plain 2>/dev/null | grep -i -E 'wifi|hotspot|hostapd|wpa_supplicant|NetworkManager|tailscale' || true
    REMOTE

# Read-only: list the Jetson's cameras, grab one frame from `device`, copy it here and print where it went -- moves nothing; exits non-zero if no frame was captured
[group('robot: checks and diagnostics (nothing moves)')]
robot-camera-check device="/dev/video0" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    target="{{remote_user}}@$host"
    case "$host" in *:*) scp_src="{{remote_user}}@[$host]" ;; *) scp_src="$target" ;; esac
    remote_file=/tmp/jetrover-camera-check.jpg
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "$target" "bash -s -- '{{device}}' '$remote_file'" <<'REMOTE'
    dev="$1"; out="$2"
    rm -f "$out"
    echo "== cameras on $(hostname)"
    if command -v v4l2-ctl >/dev/null 2>&1; then v4l2-ctl --list-devices 2>&1; else ls -l /dev/video* 2>&1 || true; fi
    echo "== USB devices"; lsusb 2>&1 || true
    if [ ! -e "$dev" ]; then
        echo "error: $dev does not exist; pass device=/dev/videoN from the list above" >&2
        exit 1
    fi
    echo "== formats $dev offers (pixel format, sizes, frame rates)"
    if command -v v4l2-ctl >/dev/null 2>&1; then v4l2-ctl -d "$dev" --list-formats-ext 2>&1; else echo "v4l2-ctl missing (apt install v4l-utils)"; fi
    if command -v fuser >/dev/null 2>&1 && fuser "$dev" >/dev/null 2>&1; then
        echo "warning: $dev is already open by another process (a ROS camera node?), so capture may fail:" >&2
        fuser -v "$dev" 2>&1 || true
    fi
    echo "== capturing one frame from $dev"
    # Every capture command reads from /dev/null: this script itself arrives on stdin (`bash -s`), and
    # a tool that reads stdin (ffmpeg does by default) would swallow the rest of it.
    # A CSI camera sits behind the Jetson ISP and needs nvarguscamerasrc; USB (UVC) cameras take plain V4L2.
    if command -v v4l2-ctl >/dev/null 2>&1 && v4l2-ctl -d "$dev" --info 2>/dev/null | grep -qi 'vi-output'; then
        gst-launch-1.0 -q nvarguscamerasrc num-buffers=1 ! 'video/x-raw(memory:NVMM),width=1280,height=720' ! nvjpegenc ! filesink location="$out" </dev/null 2>&1 || true
    fi
    if [ ! -s "$out" ] && command -v ffmpeg >/dev/null 2>&1; then
        # The 31st frame, not the first: a UVC camera's first frames come before its auto-exposure has settled, and
        # are near black (two Orbbec Femto Bolts, 2026-11-19).
        ffmpeg -nostdin -hide_banner -loglevel error -f v4l2 -i "$dev" -vf 'select=gte(n\,30)' -frames:v 1 -y "$out" 2>&1 || true
    fi
    if [ ! -s "$out" ] && command -v gst-launch-1.0 >/dev/null 2>&1; then
        gst-launch-1.0 -q v4l2src device="$dev" num-buffers=1 ! videoconvert ! jpegenc ! filesink location="$out" </dev/null 2>&1 || true
    fi
    if [ ! -s "$out" ] && python3 -c 'import cv2' >/dev/null 2>&1; then
        python3 - "$dev" "$out" <<'PY' 2>&1 || true
    import sys, cv2
    cap = cv2.VideoCapture(sys.argv[1])
    ok, frame = False, None
    for _ in range(10):  # let auto-exposure settle before keeping a frame
        ok, frame = cap.read()
    cap.release()
    if ok:
        cv2.imwrite(sys.argv[2], frame)
    PY
    fi
    if [ ! -s "$out" ]; then
        echo "error: no frame captured from $dev (tried whichever of nvarguscamerasrc, ffmpeg, GStreamer and OpenCV exist)" >&2
        exit 1
    fi
    ls -l "$out"
    REMOTE
    local_file="${TMPDIR:-/tmp}/jetrover-camera-$(date +%Y%m%d-%H%M%S).jpg"
    scp -q -o StrictHostKeyChecking=accept-new "${scp_src}:${remote_file}" "$local_file"
    echo "frame saved to $local_file"
    if command -v wslpath >/dev/null 2>&1; then echo "Windows path: $(wslpath -w "$local_file")"; fi

# Read-only: publish Teleop.CameraHost, run its timestamp-spike on the Jetson (docs/adr/0014, resolved question 1) and delete it again -- uses the camera for a few seconds, touches no service, moves nothing; exits with the spike's code (0 pass, 1 fail, 2 setup error)
[group('robot: checks and diagnostics (nothing moves)')]
camera-timestamp-spike frames="150" fps="30" device="/dev/video0" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    cd core
    # Relative output path for the Windows dotnet, as in deploy-robothost.
    publish_dir="_scratch_camspike"
    archive=$(mktemp -u --suffix=.tar.gz)
    trap 'rm -f "$archive"; rm -rf "$publish_dir"' EXIT
    rm -rf "$publish_dir"
    echo "Publishing Teleop.CameraHost for linux-arm64..." >&2
    dotnet publish Teleop.CameraHost -c Release -r linux-arm64 --self-contained false -f net8.0 -o "$publish_dir" --nologo -v quiet
    tar czf "$archive" -C "$publish_dir" .
    target="{{remote_user}}@$host"
    case "$host" in *:*) scp_dest="{{remote_user}}@[$host]" ;; *) scp_dest="$target" ;; esac
    scp -q -o StrictHostKeyChecking=accept-new "$archive" "${scp_dest}:/tmp/camspike.tar.gz"
    set +e
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "$target" "
        rm -rf /tmp/camspike && mkdir -p /tmp/camspike && tar xzf /tmp/camspike.tar.gz -C /tmp/camspike &&
        /home/jetson/.dotnet/dotnet /tmp/camspike/Teleop.CameraHost.dll timestamp-spike \
            --device {{device}} --fps {{fps}} --frames {{frames}}
        status=\$?; rm -rf /tmp/camspike /tmp/camspike.tar.gz; exit \$status"
    status=$?
    set -e
    exit "$status"

# Run the camera streaming sender (docs/adr/0014) on the Jetson in the foreground for `seconds`, then delete it again -- uses the camera, opens UDP :6003, touches no service, moves nothing. Pair with `just camera-probe` from this machine. Not a systemd service yet
[group('robot: checks and diagnostics (nothing moves)')]
camera-serve seconds="30" fps="30" device="/dev/video0" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    cd core
    publish_dir="_scratch_camserve"
    archive=$(mktemp -u --suffix=.tar.gz)
    trap 'rm -f "$archive"; rm -rf "$publish_dir"' EXIT
    rm -rf "$publish_dir"
    echo "Publishing Teleop.CameraHost for linux-arm64..." >&2
    dotnet publish Teleop.CameraHost -c Release -r linux-arm64 --self-contained false -f net8.0 -o "$publish_dir" --nologo -v quiet
    tar czf "$archive" -C "$publish_dir" .
    target="{{remote_user}}@$host"
    case "$host" in *:*) scp_dest="{{remote_user}}@[$host]" ;; *) scp_dest="$target" ;; esac
    scp -q -o StrictHostKeyChecking=accept-new "$archive" "${scp_dest}:/tmp/camserve.tar.gz"
    set +e
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "$target" "
        rm -rf /tmp/camserve && mkdir -p /tmp/camserve && tar xzf /tmp/camserve.tar.gz -C /tmp/camserve &&
        /home/jetson/.dotnet/dotnet /tmp/camserve/Teleop.CameraHost.dll serve \
            --device {{device}} --fps {{fps}} --seconds {{seconds}}
        status=\$?; rm -rf /tmp/camserve /tmp/camserve.tar.gz; exit \$status"
    status=$?
    set -e
    exit "$status"

# Subscribe to the camera sender from this machine for `seconds` and report what arrives (frames, rate, sizes, reassembly drops); `save` writes the last frame to a path the (Windows) dotnet can resolve. Exit 1 if no frame arrived -- usually the sender is not running or this machine's firewall blocks inbound UDP on 6004
[group('robot: checks and diagnostics (nothing moves)')]
camera-probe seconds="10" max_fps="0" save="" remote_host=default_jetrover_host port="6003" local_port="6004":
    cd core && dotnet run --project Teleop.CameraHost -c Release -- probe --host $(just _robot-host "{{remote_host}}") \
        --port {{port}} --local-port {{local_port}} --seconds {{seconds}} --max-fps {{max_fps}} {{ if save != "" { "--save '" + save + "'" } else { "" } }}

# Record every frame of the robot's three camera feeds at once, for camera calibration (a ChArUco board moved through the views) or a still scene: front = the DaBai (6003, 640x360), left/right = the Femto Bolts' colour (6008/6009, 1280x720), each into recordings/calibration/<UTC time>-<label>/<camera>/ as JPEGs named by the robot's capture stamp (one clock, so frames match across cameras) with frames.csv, then stores a copy in the cluster archive (teleop-data/real-cameras/calibration). Moves nothing; takes the feeds from the headset while it runs
[group('robot: checks and diagnostics (nothing moves)')]
camera-calib-record label="calib" seconds="120" max_fps="10" remote_host=default_jetrover_host:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{label}}" in *[!A-Za-z0-9_-]*) echo "error: label must be letters, digits, - or _" >&2; exit 1 ;; esac
    host=$(just _robot-host "{{remote_host}}")
    dir="recordings/calibration/$(date -u +%Y%m%dT%H%M%SZ)-{{label}}"
    mkdir -p "$dir"
    printf 'camera,port,device,resolution\nfront,6003,Orbbec DaBai DCW (auto),640x360\nleft,6008,Femto Bolt usb 1.4.3,1280x720\nright,6009,Femto Bolt usb 1.4.2,1280x720\n' > "$dir/cameras.csv"
    echo "recording {{seconds}} s at up to {{max_fps}} fps per camera into $dir"
    cd core && dotnet build Teleop.CameraHost -c Release --nologo -v q > /dev/null
    pids=()
    for spec in "front 6003 6104" "left 6008 6108" "right 6009 6109"; do
        set -- $spec
        dotnet run --no-build --project Teleop.CameraHost -c Release -- probe --host "$host" --port "$2" --local-port "$3" \
            --seconds {{seconds}} --max-fps {{max_fps}} --save-dir "../$dir/$1" > "../$dir/$1.log" 2>&1 &
        pids+=($!)
    done
    rc=0; for p in "${pids[@]}"; do wait "$p" || rc=1; done
    for c in front left right; do echo "[$c] $(grep -E '^== received' "../$dir/$c.log" || echo 'no frames: see '"$dir/$c.log")"; done
    cd .. && { just _cluster-store "$dir" real-cameras/calibration || true; }
    exit $rc

# Record depth + colour (+ every ir_every'th IR frame) from both Femto Bolts through Orbbec SDK v1 (1.10.x; v2 needs camera firmware >= 1.1.2, ours is 1.0.9), user-space in /home/jetson/orbbec, fetched on first run, with each device's factory calibration as JSON, into recordings/depth/<UTC>-<label>/ on this machine (left = usb 1.4.3, right = 1.4.2). depth_mode picks the Femto Bolts' depth mode (docs/adr/0040 amendment 1): nfov_unbinned (640x576, 75x65 deg, 0.5-3.86 m; the default), nfov_binned (320x288), wfov_binned (512x512, 120x120 deg, 0.25-2.88 m) or wfov_unbinned (1024x1024, 0.25-2.21 m, 5 or 15 fps only); fps is checked against the mode. dabai=true also records the DaBai DCW (serial CH27543008L, DABAI_SERIAL overrides) as `front`: its depth and colour through the SDK, its sender teleop-camerahost stopped meanwhile; dabai=depth records only its depth and leaves its sender running. Depth needs each Femto Bolt's DC 12 V supply plugged in (on hub power alone, 5 V/0.9 A, colour works but depth cannot start; the recorder checks and refuses). Moves nothing, but stops the senders of the cameras it records (teleop-camerahost-left/-right, and teleop-camerahost with dabai=true) for the capture and always starts them again (an EXIT trap re-enumerating a camera whose V4L2 nodes the SDK left detached, and a systemd timer as a safety net); RobotHost and ROS are untouched. probe=true lists the cameras, their power, sync config, illumination properties and every stream profile they offer, and exits 1 if one is missing or underpowered. It prints the recording's estimated size first and refuses one that would leave under 3.5 GB free (FEMTO_MIN_FREE_GB), and the recorder stops at that floor; cpu.log samples the Jetson's CPU, the recorder's CPU and the disk rate every 5 s. The robot's copy is deleted once the pull checks out. Settings for reconstruction (docs/adr/0040 amendment 2), all opt-in through the environment and set back when the recorder ends: FEMTO_SOFT_FILTER=keep|on|off (the SDK's speckle filter, on by default; FEMTO_SOFT_MAX_DIFF, FEMTO_SOFT_SPECKLE), FEMTO_WARMUP_S (stream before recording; the device temperature goes to temperature.csv), FEMTO_SYNC_ROLES=left=primary,right=secondary with FEMTO_DEPTH_DELAY_US=right=160 (needs the sync hub and cables; a secondary with no trigger stops the run), FEMTO_POST_FILTERS (the SDK's host filters, written to depth_filtered/ beside the raw depth) and FEMTO_PROPS=NAME=VALUE,...; probe=true also lists every property with its range, the recommended filters and the temperature. Score A/B runs of one still scene with robot/femto/depth_quality.py. Positional: just femto-record <label> <seconds> <fps> <ir_every> <probe> <depth_mode> <dabai>
[group('robot: checks and diagnostics (nothing moves)')]
femto-record label="static" seconds="120" fps="5" ir_every="5" probe="false" depth_mode="nfov_unbinned" dabai="false" remote_host=default_jetrover_host:
    #!/usr/bin/env bash
    set -euo pipefail
    bash robot/femto/femto-record.sh "$(just _robot-host "{{remote_host}}")" "{{label}}" "{{seconds}}" "{{fps}}" "{{ir_every}}" recordings/depth {{ if probe == "true" { "probe" } else { "record" } }} "{{depth_mode}}" "{{dabai}}"
    # A recording (not a probe) also goes to the cluster archive: the newest folder the script pulled. FEMTO_CLUSTER=false
    # leaves it for later (`just _cluster-store <folder> real-cameras/depth`): from the PC the copy took 10 min for 250 MB on
    # 2026-12-02, time a session at the robot spends keeping the scene still.
    if [ "{{probe}}" != true ]; then d=$(ls -dt recordings/depth/*-"{{label}}" 2>/dev/null | head -1); if [ -z "$d" ]; then :; elif [ "${FEMTO_CLUSTER:-true}" = false ]; then echo "[cluster] skipped (FEMTO_CLUSTER=false): copy later with just _cluster-store $d real-cameras/depth"; else just _cluster-store "$d" real-cameras/depth || true; fi; fi

# The depth-rate study (docs/adr/0040 amendment 5; robot/femto/rate-study.sh): one still scene recorded in wfov_binned at each of `rates` (default 5 15 30 5; the last 5 fps run checks the scene did not drift) through femto-record, `seconds` each (no IR, an 8 s warm-up unless FEMTO_WARMUP_S), while a monitor logs tegrastats (if present), top, free and dmesg -w on the robot into each recording's monitor/ folder; then prints each run's drops, index gaps, CPU, temperatures and kernel messages (robot/femto/rate_study_analysis.py summary) and writes recordings/depth/rate-study-<UTC>.txt for the accuracy analysis on the GPU machine (rate_study_analysis.py analyse). Refuses unless confirm is `parked`: the arm parked (just robot-off) or held still out of the table view, a still scene on the table, nobody in the cameras' view. Moves nothing; stops and restarts the Femto senders as femto-record does. FEMTO_CLUSTER=false by default here (it prints the cluster copy to run later). About 500 MB and 5 min. e.g. `just femto-rate-study parked`
[group('robot: checks and diagnostics (nothing moves)')]
femto-rate-study confirm="" seconds="24" rates="5 15 30 5" label="rs" remote_host=default_jetrover_host:
    #!/usr/bin/env bash
    set -euo pipefail
    confirm="{{confirm}}"; confirm="${confirm#confirm=}"
    if [ "$confirm" != parked ]; then
        echo "error: refusing without confirm=parked (just femto-rate-study parked): park the arm, put a still scene on the table, keep people out of view" >&2
        exit 2
    fi
    bash robot/femto/rate-study.sh "$(just _robot-host "{{remote_host}}")" "$confirm" "{{seconds}}" "{{rates}}" "{{label}}"

# Fetch a femto-record recording whose pull broke off: the robot keeps its copy until a pull checks out (on 2026-12-02 the Wi-Fi dropped mid-pull; the headset was streaming all three cameras). `name` is the folder femto-record printed, <UTC>-<label>; it lands in recordings/depth/<name>/ and the robot's copy is deleted once the file counts match, as femto-record does. Moves nothing and touches no camera. FEMTO_CLUSTER as femto-record
[group('robot: checks and diagnostics (nothing moves)')]
femto-pull name remote_host=default_jetrover_host:
    #!/usr/bin/env bash
    set -euo pipefail
    bash robot/femto/femto-record.sh "$(just _robot-host "{{remote_host}}")" "{{name}}" 0 0 0 recordings/depth pull
    if [ "${FEMTO_CLUSTER:-true}" = false ]; then echo "[cluster] skipped (FEMTO_CLUSTER=false): copy later with just _cluster-store recordings/depth/{{name}} real-cameras/depth"; else just _cluster-store "recordings/depth/{{name}}" real-cameras/depth || true; fi

# Show the robot's camera live in a window on this machine until Enter -- moves nothing, touches no service: subscribes as the headset does and serves the frames to a browser window at http://localhost:<http_port>/ (Edge's app window when it can). The sender streams to its newest subscriber only, so while this runs the headset loses the feed (close one of the two). Needs the camera sender running (just camera-logs) and inbound UDP on 6004 allowed by this machine's firewall. seconds=0 runs until Enter
[group('robot: checks and diagnostics (nothing moves)')]
camera-view seconds="0" max_fps="0" http_port="8090" remote_host=default_jetrover_host:
    cd core && dotnet run --project Teleop.CameraHost -c Release -- view --host $(just _robot-host "{{remote_host}}") \
        --seconds {{seconds}} --max-fps {{max_fps}} --http-port {{http_port}}

# Publish Teleop.CameraHost for the Jetson, copy it over, write ~/camerahost-run.sh and restart teleop-camerahost if it is installed (see robot/systemd/README.md) -- moves nothing; does not touch teleop-robothost or the ROS nodes. size is the capture size, WIDTHxHEIGHT, e.g. `just deploy-camerahost 1280x720`. The default 640x360 is the camera's whole width (its 4:3 sizes, 640x480 included, are the middle 76% of its 16:9 sensor; docs/adr/0014, 2026-10-25). The camera offers MJPEG at 320x180, 320x240, 640x360, 640x480, 1280x720, 1280x960, 1440x1080 and 1920x1080; the receivers take frames up to 256 KB
[group('robot: deploy and restart (someone at the robot)')]
deploy-camerahost size="640x360" fps="30" device="auto" record="true" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{size}}" in [1-9]*x[1-9]*) ;; *) echo "error: size is WIDTHxHEIGHT, e.g. 1280x720 (got '{{size}}')" >&2; exit 1 ;; esac
    width="{{size}}"; width="${width%x*}"; height="{{size}}"; height="${height#*x}"
    case "$width$height" in *[!0-9]*) echo "error: size is WIDTHxHEIGHT, e.g. 1280x720 (got '{{size}}')" >&2; exit 1 ;; esac
    case "{{record}}" in true|false) ;; *) echo "error: record must be true or false, got '{{record}}'" >&2; exit 1 ;; esac
    # record=true: CameraHost also records the camera into every take from the headset's RECORD button (docs/adr/0014
    # amendment 3, docs/adr/0036), following the robot's control file; other sessions get a camera.jlog with no frames.
    # It stops below 3 GB free, under RobotHost's take thresholds (deploy-robothost scenario_free_gb).
    record_args=""
    if [ "{{record}}" = "true" ]; then record_args="--record-control /home/jetson/recordings/.active --record-min-free-gb 3"; fi
    host=$(just _robot-host "{{remote_host}}")
    cd core
    stamp=$(date +%Y%m%d-%H%M%S)
    remote_dir="camerahost_deploy_${stamp}"
    publish_dir="_scratch_camerahost"
    archive=$(mktemp -u --suffix=.tar.gz)
    trap 'rm -f "$archive"; rm -rf "$publish_dir"' EXIT
    rm -rf "$publish_dir"
    echo "Publishing Teleop.CameraHost for linux-arm64..." >&2
    dotnet publish Teleop.CameraHost -c Release -r linux-arm64 --self-contained false -f net8.0 -o "$publish_dir" --nologo -v quiet
    tar czf "$archive" -C "$publish_dir" .
    target="{{remote_user}}@$host"
    case "$host" in *:*) scp_dest="{{remote_user}}@[$host]" ;; *) scp_dest="$target" ;; esac
    scp -q -o StrictHostKeyChecking=accept-new "$archive" "${scp_dest}:/tmp/${remote_dir}.tar.gz"
    # Stable wrapper the unit's ExecStart points at, rewritten on every deploy (same pattern as
    # deploy-robothost), so a redeploy needs only a restart. `exec` so SIGTERM reaches the sender.
    # device=auto: the sender finds the DaBai's RGB camera by its stable /dev/v4l/by-id name, and
    # when the camera drops off the USB bus (it does, now and then, coming back as another
    # /dev/videoN) it waits for it and reopens it, instead of exiting until systemd gives up
    # (2026-10-12). Pass a /dev/videoN to pin a device.
    ssh -o StrictHostKeyChecking=accept-new "$target" "cat > /home/jetson/camerahost-run.sh" <<EOF
    #!/bin/bash
    exec /home/jetson/.dotnet/dotnet /home/jetson/camerahost_current/Teleop.CameraHost.dll serve \
        --device {{device}} --width $width --height $height --fps {{fps}} --port 6003 $record_args
    EOF
    ssh -o StrictHostKeyChecking=accept-new "$target" "
        set -e
        mkdir -p ~/${remote_dir}
        tar xzf /tmp/${remote_dir}.tar.gz -C ~/${remote_dir}
        rm -f /tmp/${remote_dir}.tar.gz
        ln -sfn ~/${remote_dir} ~/camerahost_current
        chmod +x ~/camerahost-run.sh
        if systemctl list-unit-files teleop-camerahost.service | grep -q teleop-camerahost; then
            sudo systemctl restart teleop-camerahost
            sleep 2
            systemctl status teleop-camerahost --no-pager -n 5
        else
            echo 'Deployed, but teleop-camerahost.service is not installed yet: run just install-camerahost-service.'
        fi
    "

# One-time: copy robot/systemd/teleop-camerahost.service to the Jetson, enable it at boot and start it -- run `just deploy-camerahost` first so the wrapper script exists
[group('robot: deploy and restart (someone at the robot)')]
install-camerahost-service remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    target="{{remote_user}}@$host"
    case "$host" in *:*) scp_dest="{{remote_user}}@[$host]" ;; *) scp_dest="$target" ;; esac
    scp -q -o StrictHostKeyChecking=accept-new robot/systemd/teleop-camerahost.service "${scp_dest}:/tmp/teleop-camerahost.service"
    ssh -o StrictHostKeyChecking=accept-new "$target" "
        set -e
        test -x ~/camerahost-run.sh || { echo 'error: ~/camerahost-run.sh missing; run just deploy-camerahost first' >&2; exit 1; }
        sudo cp /tmp/teleop-camerahost.service /etc/systemd/system/teleop-camerahost.service
        rm -f /tmp/teleop-camerahost.service
        sudo systemctl daemon-reload
        sudo systemctl enable --now teleop-camerahost
        sleep 2
        systemctl status teleop-camerahost --no-pager -n 5
    "

# NOT YET RUN AGAINST THE ROBOT. Deploy femtod, the resident Femto Bolt service (docs/femtod-protocol.md; robot/systemd/README.md): builds femto_record_v1 on the Jetson as femto-record does (the SDK fetched on first use), copies femtoctl.py, femtod.conf.example and the crash clean-up to ~/femto/, writes ~/femto/femtod.conf from the example only when there is none (an existing config is kept: compare it with the example it prints the path of), installs robot/systemd/teleop-femtod.service, enables it and RESTARTS it, then waits for its status. Moves nothing and leaves RobotHost, ROS and the DaBai's sender alone, but the restart takes the Femto Bolts from whatever reads them: the left/right senders lose their colour for a few seconds. Refuses while femto-record's recorder runs. Get the user's go before running it
[group('robot: deploy and restart (someone at the robot)')]
deploy-femtod remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    target="{{remote_user}}@$host"
    ssh_opts=(-o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15)
    if ssh "${ssh_opts[@]}" "$target" "pgrep -af '[f]emto_record_v1' | grep -v -- --serve"; then
        echo "error: a femto-record recording is running on the robot (above); deploy after it ends" >&2; exit 1
    fi
    bash robot/femto/femto-record.sh "$host" femtod 0 0 0 recordings/depth build
    ssh "${ssh_opts[@]}" "$target" "mkdir -p ~/femto && cat > ~/femto/femtoctl.py.new" < robot/femto/femtoctl.py
    ssh "${ssh_opts[@]}" "$target" "cat > ~/femto/femtod.conf.example.new" < robot/femto/femtod.conf.example
    ssh "${ssh_opts[@]}" "$target" "cat > ~/femto/femtod-stop-post.sh.new" < robot/systemd/teleop-femtod-stop-post.sh
    ssh "${ssh_opts[@]}" "$target" "cat > /tmp/teleop-femtod.service" < robot/systemd/teleop-femtod.service
    ssh "${ssh_opts[@]}" "$target" '
        set -e
        cd ~/femto
        mv femtoctl.py.new femtoctl.py && chmod +x femtoctl.py
        mv femtod.conf.example.new femtod.conf.example
        mv femtod-stop-post.sh.new femtod-stop-post.sh && chmod +x femtod-stop-post.sh
        if [ -f femtod.conf ]; then
            echo "kept ~/femto/femtod.conf; the example is ~/femto/femtod.conf.example (keys that differ below)"
            diff <(grep -E "^[a-z_]+ *=" femtod.conf.example | sort) <(grep -E "^[a-z_]+ *=" femtod.conf | sort) || true
        else
            cp femtod.conf.example femtod.conf
            echo "wrote ~/femto/femtod.conf from the example"
        fi
        rec=$(sed -n "s/^recordings_dir *= *\([^ #]*\).*/\1/p" femtod.conf | tail -1)
        mkdir -p "${rec:-/home/jetson/recordings/depth}"
        sudo cp /tmp/teleop-femtod.service /etc/systemd/system/teleop-femtod.service
        rm -f /tmp/teleop-femtod.service
        sudo systemctl daemon-reload
        sudo systemctl enable teleop-femtod
        sudo systemctl restart teleop-femtod
        for i in $(seq 1 30); do python3 ~/femto/femtoctl.py status > /tmp/femtod-status.json 2>/dev/null && break; sleep 1; done
        systemctl status teleop-femtod --no-pager -n 10 || true
        if [ -s /tmp/femtod-status.json ]; then
            python3 -c "import json,sys; s=json.load(open(sys.argv[1])); print(\"%s pid %s:\" % (s[\"version\"], s[\"pid\"])); [print(\"  %-6s %-10s depth %s fps, colour %s fps, ring %s/%s (%s MB)%s\" % (c[\"label\"], c[\"state\"], c[\"depth\"][\"fps_measured\"], c[\"color\"][\"fps_measured\"], c[\"ring_frames\"], c[\"ring_capacity\"], c[\"ring_mb\"], \"; \" + c[\"reason\"] if c.get(\"reason\") else \"\")) for c in s[\"cameras\"]]" /tmp/femtod-status.json
            rm -f /tmp/femtod-status.json
        else
            echo "error: femtod did not answer within 30 s: journalctl -u teleop-femtod" >&2; exit 1
        fi
    '

# NOT YET RUN AGAINST THE ROBOT. Read-only: femtod's state -- teleop-femtod and the left/right senders' systemctl state, femtod's status (each camera's state, measured rates, ring, drops, the per-frame cost, the running or last job, the disk) and its recent journal. Moves nothing, touches no camera. json=true prints the whole status line instead of the digest
[group('robot: checks and diagnostics (nothing moves)')]
femto-status lines="20" json="false" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{json}}" in true|false) ;; *) echo "error: json is true or false" >&2; exit 2 ;; esac
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" 'JSON={{json}} LINES_={{lines}} bash -s' <<'REMOTE'
    for u in teleop-femtod teleop-camerahost-left teleop-camerahost-right; do printf "%-26s %s\n" "$u" "$(systemctl is-active $u 2>/dev/null)"; done
    echo "restarts: $(systemctl show -p NRestarts --value teleop-femtod 2>/dev/null)"
    if st=$(python3 ~/femto/femtoctl.py status 2>&1); then
        if [ "$JSON" = true ]; then echo "$st"; else
        echo "$st" | python3 -c '
    import json, sys
    s = json.loads(sys.stdin.read())
    print("%s pid %s up %.0f s; disk free %s GB; frame-path allocations %s" % (s["version"], s["pid"], s["uptime_s"], s["disk_free_gb"], s["frame_path_allocs"]))
    for c in s["cameras"]:
        d, k = c["depth"], c["color"]
        print("  %-6s %-10s depth %s fps (missed %s, gaps %s, pool drops %s, %s us), colour %s fps (eff. %s)%s" % (c["label"], c["state"], d["fps_measured"], d["missed_frames"], d["index_gaps"], d["pool_drops"], d["cost_us"], k["fps_measured"], c["color_fps_effective"], "; " + c["reason"] if c.get("reason") else ""))
        print("         ring %s/%s frames, %s s, %s MB (pools %s MB); taps %s, sent %s, dropped %s" % (c["ring_frames"], c["ring_capacity"], c["ring_span_s"], c["ring_mb"], c["pools_mb"], c["tap_clients"], c["tap_sent"], c["tap_dropped"]))
        if c.get("rate_note"):
            print("         " + c["rate_note"])
    print("job: %s" % json.dumps(s["job"]))
    print("last job: %s" % json.dumps(s.get("last_job")))
    '
        fi
    else
        echo "femtod does not answer: $st"
    fi
    echo "--- journal"
    journalctl -u teleop-femtod --no-pager -n "$LINES_"
    REMOTE

# NOT YET RUN AGAINST THE ROBOT. Soak femtod for `minutes`: through femtoctl soak on the robot, a still of 15 frames every still_every_s seconds (to /dev/shm) and a 10 s record at 5 fps every record_every_s (to its recordings_dir), each deleted once done, and its status every 10 s into recordings/femtod-soak/<UTC>.csv here (RSS, CPU, every camera's rates and drop counters, the disk). Prints the summary and femtod's warnings from the journal, and fails when the service restarted or stopped answering, a job failed, a frame was dropped for want of a pool slot, the frame path allocated, or its RSS grew over 16 MB. Moves nothing; femtod must be running (just deploy-femtod). The stills wait for a still scene: keep the cameras' view still or they time out (max_wait_s)
[group('robot: checks and diagnostics (nothing moves)')]
femtod-soak minutes="60" still_every_s="60" record_every_s="900" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    for v in "{{minutes}}" "{{still_every_s}}" "{{record_every_s}}"; do case "$v" in ""|*[!0-9.]*) echo "error: minutes, still_every_s and record_every_s are numbers" >&2; exit 2 ;; esac; done
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    ssh_opts=(-o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15)
    stamp=$(date -u +%Y%m%dT%H%M%SZ)
    since=$(ssh "${ssh_opts[@]}" "$target" 'date "+%Y-%m-%d %H:%M:%S"')
    mkdir -p recordings/femtod-soak
    rc=0
    ssh "${ssh_opts[@]}" "$target" "python3 ~/femto/femtoctl.py soak --minutes {{minutes}} --still-every-s {{still_every_s}} --record-every-s {{record_every_s}} --csv /tmp/femtod-soak-$stamp.csv" | tee "recordings/femtod-soak/$stamp.json" || rc=$?
    ssh "${ssh_opts[@]}" "$target" "cat /tmp/femtod-soak-$stamp.csv && rm -f /tmp/femtod-soak-$stamp.csv" > "recordings/femtod-soak/$stamp.csv" || true
    echo "samples: recordings/femtod-soak/$stamp.csv ($(( $(wc -l < "recordings/femtod-soak/$stamp.csv") - 1 )) rows); summary: recordings/femtod-soak/$stamp.json"
    echo "--- femtod's warnings and errors since $since"
    ssh "${ssh_opts[@]}" "$target" "journalctl -u teleop-femtod --since '$since' -p warning --no-pager | tail -40"
    exit $rc

# NOT YET RUN AGAINST THE ROBOT. Deploy the left and right Femto Bolt colour senders, teleop-camerahost-left (UDP 6008) and -right (6009) (docs/adr/0014 amendments 4 and 8) -- moves nothing; does not touch the DaBai's teleop-camerahost, teleop-robothost or the ROS nodes. source=femtod (default) runs `serve --device femtod:<side>`: colour from femtod's tap, and the camera's own V4L2 node (its USB port's stable by-path name) only while femtod's control socket has been silent past fallback_timeout seconds (docs/femtod-protocol.md §1). source=v4l2 is the way back: plain V4L2 on the same nodes; it refuses while teleop-femtod runs unless stop_femtod=true, and a later source=femtod deploy re-enables femtod. Before replacing anything it prints the robot's existing units, drop-ins and run scripts and backs them up to ~/camerahost-femto-backup/<stamp>/ with a restore.sh. Arguments go by position: `just deploy-camerahost-femto` (femtod, 1280x720, 30 fps, 10 s), `just deploy-camerahost-femto v4l2` (refuses while femtod runs), `just deploy-camerahost-femto v4l2 1280x720 30 10 true` (stops and disables femtod first). `just camerahost-femto-preview` prints the run scripts and units without contacting the robot
[group('robot: deploy and restart (someone at the robot)')]
deploy-camerahost-femto source="femtod" size="1280x720" fps="30" fallback_timeout="10" stop_femtod="false" dry_run="false" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{source}}" in femtod|v4l2) ;; *) echo "error: source must be femtod or v4l2, got '{{source}}'" >&2; exit 1 ;; esac
    case "{{size}}" in [1-9]*x[1-9]*) ;; *) echo "error: size is WIDTHxHEIGHT, e.g. 1280x720 (got '{{size}}')" >&2; exit 1 ;; esac
    width="{{size}}"; width="${width%x*}"; height="{{size}}"; height="${height#*x}"
    case "${width}${height}{{fps}}" in *[!0-9]*) echo "error: size is WIDTHxHEIGHT and fps a whole number (got '{{size}}', '{{fps}}')" >&2; exit 1 ;; esac
    case "{{fallback_timeout}}" in ''|*[!0-9.]*|*.*.*|.) echo "error: fallback_timeout is seconds, e.g. 10 (got '{{fallback_timeout}}')" >&2; exit 1 ;; esac
    case "{{stop_femtod}}" in true|false) ;; *) echo "error: stop_femtod must be true or false, got '{{stop_femtod}}'" >&2; exit 1 ;; esac
    case "{{dry_run}}" in true|false) ;; *) echo "error: dry_run must be true or false, got '{{dry_run}}'" >&2; exit 1 ;; esac
    stamp=$(date +%Y%m%d-%H%M%S)
    bundle_name="camerahost_femto_${stamp}"
    staging=$(mktemp -d)
    archive=$(mktemp -u --suffix=.tar.gz)
    trap 'rm -f "$archive"; find "$staging" -depth -delete' EXIT
    mkdir -p "$staging/units" "$staging/run" "$staging/app"
    cp robot/systemd/teleop-camerahost-left.service robot/systemd/teleop-camerahost-right.service "$staging/units/"
    cp robot/systemd/camerahost-femto-install.sh "$staging/"
    # The wrappers the units' ExecStart points at, rewritten on every deploy (as deploy-camerahost's), `exec` so
    # SIGTERM reaches the sender. USB 1.4.3 is left, 1.4.2 right (femto-record.sh, ADR 0014 amendment 4). No
    # --record-control: only the DaBai's sender records into takes. The observer role (amendment 7) needs no flag.
    for side in left right; do
        if [ "$side" = left ]; then usb=1.4.3; port=6008; else usb=1.4.2; port=6009; fi
        node="/dev/v4l/by-path/platform-70090000.xusb-usb-0:${usb}:1.0-video-index0"
        if [ "{{source}}" = femtod ]; then
            device_args="--device femtod:${side} --femtod-run-dir /run/teleop-femtod --fallback-device ${node} --fallback-timeout {{fallback_timeout}}"
        else
            device_args="--device ${node}"
        fi
        printf '%s\n' '#!/bin/bash' \
            "# just deploy-camerahost-femto source={{source}}, ${stamp}: the ${side} Femto Bolt's colour (USB ${usb}) on UDP ${port}" \
            "exec /home/jetson/.dotnet/dotnet /home/jetson/camerahost_femto_current/Teleop.CameraHost.dll serve \\" \
            "    ${device_args} --width ${width} --height ${height} --fps {{fps}} --port ${port}" \
            > "$staging/run/camerahost-${side}-run.sh"
    done
    if [ "{{dry_run}}" = true ]; then
        for f in "$staging"/run/*.sh; do echo "=== /home/jetson/$(basename "$f")"; cat "$f"; echo; done
        for f in "$staging"/units/*.service; do echo "=== /etc/systemd/system/$(basename "$f")"; cat "$f"; echo; done
        echo "dry_run=true: nothing published, the robot not contacted. On the robot this runs robot/systemd/camerahost-femto-install.sh ${stamp} {{source}} {{stop_femtod}}," >&2
        echo "which prints and backs up the existing units and run scripts to ~/camerahost-femto-backup/${stamp}/ before replacing them." >&2
        exit 0
    fi
    host=$(just _robot-host "{{remote_host}}")
    echo "Publishing Teleop.CameraHost for linux-arm64..." >&2
    (cd core && dotnet publish Teleop.CameraHost -c Release -r linux-arm64 --self-contained false -f net8.0 -o "$staging/app" --nologo -v quiet)
    tar czf "$archive" -C "$staging" .
    target="{{remote_user}}@$host"
    case "$host" in *:*) scp_dest="{{remote_user}}@[$host]" ;; *) scp_dest="$target" ;; esac
    scp -q -o StrictHostKeyChecking=accept-new "$archive" "${scp_dest}:/tmp/${bundle_name}.tar.gz"
    ssh -o StrictHostKeyChecking=accept-new "$target" "
        set -e
        mkdir -p /tmp/${bundle_name}
        tar xzf /tmp/${bundle_name}.tar.gz -C /tmp/${bundle_name}
        rm -f /tmp/${bundle_name}.tar.gz
        status=0
        bash /tmp/${bundle_name}/camerahost-femto-install.sh ${stamp} {{source}} {{stop_femtod}} || status=\$?
        find /tmp/${bundle_name} -depth -delete
        exit \$status
    "

# Print the run scripts and unit files `just deploy-camerahost-femto` would install, with the same positional arguments (source size fps fallback_timeout) -- contacts nothing: no robot lookup, no publish
[group('robot: checks and diagnostics (nothing moves)')]
camerahost-femto-preview source="femtod" size="1280x720" fps="30" fallback_timeout="10":
    just deploy-camerahost-femto "{{source}}" "{{size}}" "{{fps}}" "{{fallback_timeout}}" false true

# Test robot/systemd/camerahost-femto-install.sh (the on-robot half of `just deploy-camerahost-femto`) headlessly: a fake systemctl and sudo in a temp HOME; checks the femtod guards and that restore.sh puts files, the app symlink and femtod back before it restarts the senders -- contacts nothing; about 2 minutes
[group('checks')]
camerahost-femto-install-test:
    bash robot/systemd/tests/camerahost-femto-install-test.sh

# Rewrite robot/femto/golden/femtod-tap-v1.json (docs/femtod-protocol.md's tap-header test vectors, a 40-byte header and five rejects) from CameraHost's TapHeader, after a deliberate change to the tap header; then change femtod (robot/femto/femto_record.cpp) to match
[group('checks')]
gen-femtod-tap-golden:
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.CameraHost.Tests --filter "FullyQualifiedName~FemtodTapGoldenTests"

# NOT YET RUN AGAINST THE ROBOT. Join the Jetson to another Wi-Fi network, e.g. `just robot-wifi-join "SINRG WIFI"`. The password comes from JETROVER_WIFI_PASSWORD or a prompt, never the command line. The current network stays as an automatic fallback in `revert_minutes` unless `just robot-wifi-confirm` runs first. Changes the robot's network: have someone near the robot
[group('robot: network setup')]
robot-wifi-join ssid revert_minutes="5" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    password="${JETROVER_WIFI_PASSWORD:-}"
    if [ -z "$password" ]; then
        read -r -s -p "Wi-Fi password for '{{ssid}}': " password
        echo
    fi
    target="{{remote_user}}@$host"
    # The script holds no secret. The password reaches it on stdin and is written into a root-only
    # NetworkManager keyfile through `sudo tee`, so it never appears in an argv, `ps`, or sudo's log.
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "$target" 'cat > /tmp/jetrover-wifi-join.sh' <<'REMOTE'
    set -euo pipefail
    ssid="$1"; revert_minutes="$2"
    IFS= read -r psk || true
    if [ -z "$psk" ]; then echo "error: no password received" >&2; exit 1; fi
    if ! sudo -n true 2>/dev/null; then echo "error: this needs passwordless sudo on $(hostname)" >&2; exit 1; fi
    if ! nmcli -t general status >/dev/null 2>&1; then
        echo "error: NetworkManager is not running on $(hostname); not switching" >&2
        exit 1
    fi
    dev=$(nmcli -t -f DEVICE,TYPE device status | awk -F: '$2 == "wifi" { print $1; exit }')
    if [ -z "$dev" ]; then echo "error: no Wi-Fi device on $(hostname)" >&2; exit 1; fi
    if [ "$(nmcli -t -f DEVICE,STATE device status | awk -F: -v d="$dev" '$1 == d { print $2; exit }')" = "unmanaged" ]; then
        echo "error: NetworkManager does not manage $dev on $(hostname) (another Wi-Fi manager owns it); not switching" >&2
        exit 1
    fi
    current=$(nmcli -t -f NAME,DEVICE connection show --active | awk -F: -v d="$dev" '$2 == d { print $1; exit }')
    if [ "$current" = "$ssid" ]; then echo "$(hostname) is already on '$ssid'"; exit 0; fi
    sudo nmcli device wifi rescan ifname "$dev" >/dev/null 2>&1 || true
    sleep 3
    if ! nmcli -t -f SSID device wifi list ifname "$dev" | grep -Fxq "$ssid"; then
        echo "error: '$ssid' is not visible from $(hostname) right now; not switching" >&2
        exit 1
    fi
    if nmcli -t -f NAME connection show | grep -Fxq "$ssid"; then sudo nmcli connection delete id "$ssid" >/dev/null; fi
    file="/etc/NetworkManager/system-connections/${ssid}.nmconnection"
    sudo tee "$file" >/dev/null <<KEYFILE
    [connection]
    id=${ssid}
    uuid=$(cat /proc/sys/kernel/random/uuid)
    type=wifi
    interface-name=${dev}
    autoconnect=true
    autoconnect-priority=10

    [wifi]
    mode=infrastructure
    ssid=${ssid}

    [wifi-security]
    key-mgmt=wpa-psk
    psk=${psk}

    [ipv4]
    method=auto

    [ipv6]
    method=auto
    KEYFILE
    sudo chown root:root "$file"
    sudo chmod 600 "$file"
    sudo nmcli connection reload
    # Both steps run as transient systemd units so they finish after this ssh session drops.
    sudo systemctl stop jetrover-wifi-revert.timer >/dev/null 2>&1 || true
    sudo systemctl reset-failed jetrover-wifi-revert.timer jetrover-wifi-revert.service jetrover-wifi-join.service >/dev/null 2>&1 || true
    if [ -n "$current" ]; then
        sudo systemd-run --unit=jetrover-wifi-revert --on-active="${revert_minutes}min" /usr/bin/nmcli connection up id "$current" >/dev/null
        echo "fallback: $(hostname) goes back to '$current' in ${revert_minutes} min unless 'just robot-wifi-confirm' runs first"
    fi
    sudo systemd-run --unit=jetrover-wifi-join /usr/bin/nmcli connection up id "$ssid" ifname "$dev" >/dev/null
    echo "switching $(hostname) from '${current:-nothing}' to '$ssid' now; this ssh session will drop"
    REMOTE
    set +e
    printf '%s\n' "$password" | ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "$target" \
        "bash /tmp/jetrover-wifi-join.sh $(printf '%q' "{{ssid}}") {{revert_minutes}}; status=\$?; rm -f /tmp/jetrover-wifi-join.sh; exit \$status"
    status=$?
    set -e
    if [ "$status" -eq 255 ]; then
        echo "(ssh dropped, which is expected once the robot leaves its old network)" >&2
    elif [ "$status" -ne 0 ]; then
        exit "$status"
    fi
    echo "Next: wait ~30 s, run 'just robot-net-status' (over Tailscale) to read the robot's new address, then 'JETROVER_HOST=<new address> just robot-wifi-confirm' to keep it." >&2

# NOT YET RUN AGAINST THE ROBOT. Keep the Wi-Fi network `robot-wifi-join` switched to, cancelling its scheduled fallback -- run it over the new path once that path works, e.g. `JETROVER_HOST=<new address> just robot-wifi-confirm`
[group('robot: network setup')]
robot-wifi-confirm remote_host=default_jetrover_host remote_user="jetson":
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "if systemctl is-active --quiet jetrover-wifi-revert.timer; then sudo systemctl stop jetrover-wifi-revert.timer && echo 'fallback cancelled; staying on this network'; else echo 'no fallback pending'; fi"

# Pin the Jetson's wired IPv4 address instead of taking it from DHCP, e.g. `just robot-static-ip 10.188.57.2/21 10.188.56.1`. Keeps the DNS servers DHCP gave it. Reverts to DHCP in `revert_minutes` unless `just robot-static-ip-confirm` runs first. Only use an address the network admin has approved; DHCP does not know about it
[group('robot: network setup')]
robot-static-ip address gateway connection="Wired connection 1" revert_minutes="5" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" \
        "bash -s -- $(printf '%q' '{{connection}}') {{address}} {{gateway}} {{revert_minutes}}" <<'REMOTE'
    set -euo pipefail
    con="$1"; address="$2"; gateway="$3"; revert_minutes="$4"
    if ! sudo -n true 2>/dev/null; then echo "error: this needs passwordless sudo on $(hostname)" >&2; exit 1; fi
    if ! nmcli -t -f NAME connection show | grep -Fxq "$con"; then
        echo "error: no NetworkManager profile named '$con' on $(hostname)" >&2
        exit 1
    fi
    dev=$(nmcli -g connection.interface-name connection show "$con")
    if [ -z "$dev" ]; then dev=$(nmcli -g GENERAL.DEVICES connection show "$con" 2>/dev/null || true); fi
    if [ -z "$dev" ]; then echo "error: '$con' is not bound to a device; not changing it" >&2; exit 1; fi
    dns=$(nmcli -g IP4.DNS device show "$dev" | tr '|' ' ' | xargs || true)
    echo "$(hostname): '$con' on $dev is currently ipv4.method=$(nmcli -g ipv4.method connection show "$con"), DNS: ${dns:-none}"
    # Fallback first, as a transient timer, so it fires even if the change below cuts this session off.
    sudo systemctl stop jetrover-static-ip-revert.timer >/dev/null 2>&1 || true
    sudo systemctl reset-failed jetrover-static-ip-revert.timer jetrover-static-ip-revert.service jetrover-static-ip-apply.service >/dev/null 2>&1 || true
    sudo systemd-run --unit=jetrover-static-ip-revert --on-active="${revert_minutes}min" /bin/sh -c \
        "nmcli connection modify '$con' ipv4.method auto ipv4.addresses '' ipv4.gateway '' ipv4.dns '' && nmcli connection up '$con'" >/dev/null
    sudo nmcli connection modify "$con" ipv4.method manual ipv4.addresses "$address" ipv4.gateway "$gateway" ipv4.dns "$dns"
    sudo systemd-run --unit=jetrover-static-ip-apply /usr/bin/nmcli connection up "$con" >/dev/null
    echo "applying $address via $gateway on $dev now; back to DHCP in ${revert_minutes} min unless 'just robot-static-ip-confirm' runs first"
    REMOTE

# Keep the static address `robot-static-ip` set, cancelling its scheduled return to DHCP -- run it once the robot answers on that address
[group('robot: network setup')]
robot-static-ip-confirm remote_host=default_jetrover_host remote_user="jetson":
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        "if systemctl is-active --quiet jetrover-static-ip-revert.timer; then sudo systemctl stop jetrover-static-ip-revert.timer && echo 'fallback cancelled; static address kept'; else echo 'no fallback pending'; fi; nmcli -g ipv4.method,ipv4.addresses connection show 'Wired connection 1'"

# Rename the Jetson (hostname, /etc/hosts, its mDNS name <name>.local, and its Tailscale machine name) -- moves nothing. docs/adr/0015 finds the robot by this name, so it must be unique on the LAN
[group('robot: network setup')]
robot-set-hostname name remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    if ! printf '%s' '{{name}}' | grep -Eq '^[a-z0-9]([a-z0-9-]{0,61}[a-z0-9])?$'; then
        echo "error: '{{name}}' is not a valid hostname (lowercase letters, digits, inner hyphens, at most 63)" >&2
        exit 1
    fi
    ssh -o ConnectTimeout=10 -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" "bash -s -- {{name}}" <<'REMOTE'
    set -euo pipefail
    new="$1"; old=$(hostname)
    if ! sudo -n true 2>/dev/null; then echo "error: this needs passwordless sudo on $old" >&2; exit 1; fi
    if [ "$old" = "$new" ]; then echo "already named $new"; else
        sudo hostnamectl set-hostname "$new"
        # sudo resolves its own hostname through /etc/hosts; a stale 127.0.1.1 line makes every sudo warn.
        if grep -q '^127\.0\.1\.1[[:space:]]' /etc/hosts; then
            sudo sed -i "s/^127\.0\.1\.1[[:space:]].*/127.0.1.1\t$new/" /etc/hosts
        else
            printf '127.0.1.1\t%s\n' "$new" | sudo tee -a /etc/hosts >/dev/null
        fi
        echo "renamed $old -> $new"
    fi
    if systemctl is-active --quiet avahi-daemon; then
        sudo systemctl restart avahi-daemon
        echo "mDNS: avahi-daemon restarted, now announcing $(avahi-resolve -4 -n "$new.local" 2>/dev/null || echo "$new.local")"
    else
        echo "warning: avahi-daemon is not running, so $new.local will not resolve on the LAN" >&2
    fi
    if command -v tailscale >/dev/null; then
        sudo tailscale set --hostname="$new" 2>/dev/null && echo "Tailscale machine name: $new" \
            || echo "note: this tailscale cannot 'set --hostname'; rename the machine in the admin console" >&2
    fi
    REMOTE

# ---- analysis/ (python: figures, percentile tables) ----

# Internal: create analysis/.venv if it doesn't exist yet (fast no-op otherwise). `.venv/` is
# gitignored, so a fresh clone has none -- this makes `test`/`experiment-gui`/`report` below work
# on the first try instead of failing with "python.exe: not found" and telling you to run setup
# yourself. Safe to depend on from every recipe below; it won't touch an existing venv.
_analysis-venv:
    #!/usr/bin/env bash
    set -euo pipefail
    cd analysis
    # A venv whose interpreter exists but has no pip is a real failure mode, not a fresh clone:
    # on Debian/Ubuntu `python3 -m venv` half-succeeds without the python3-venv package, leaving
    # .venv/bin/python in place with no ensurepip. Checking for the interpreter alone made this
    # recipe no-op and pushed a confusing "No module named pip" into whatever ran next.
    for py in .venv/Scripts/python.exe .venv/bin/python; do
        if [ -x "$py" ] && "$py" -c 'import pip' >/dev/null 2>&1; then
            exit 0
        fi
    done
    if [ -e .venv ]; then
        echo "analysis/.venv exists but is unusable (no pip) -- delete it and re-run" >&2
        exit 1
    fi
    echo "analysis/.venv not found -- running one-time setup..." >&2
    just analysis-setup

# One-time analysis/ venv setup (host python auto-detected per box -- see analysis/CLAUDE.md).
# Also called automatically by test/experiment-gui/report if analysis/.venv doesn't exist yet.
[group('checks')]
analysis-setup:
    #!/usr/bin/env bash
    set -euo pipefail
    cd analysis
    # The host python differs per box (see root CLAUDE.md "Environment"): the Windows box builds
    # a Scripts/ venv through WSL interop, the Linux box uses its own python3. Detect by which
    # interpreter actually exists rather than by uname, so neither box needs a flag.
    WIN_PY=/mnt/c/Users/andre/AppData/Local/Microsoft/WindowsApps/python.exe
    if [ -f "$WIN_PY" ]; then
        "$WIN_PY" -m venv .venv
        PY=./.venv/Scripts/python.exe
    else
        python3 -m venv .venv || {
            echo "python3 -m venv failed. On Debian/Ubuntu the stdlib venv/ensurepip module is" >&2
            echo "packaged separately: sudo apt install python3-venv" >&2
            exit 1
        }
        PY=./.venv/bin/python
    fi
    "$PY" -m pip install -r requirements-dev.txt
    "$PY" -m pip install -e . --no-build-isolation

# Run the analysis/ pytest suite -- scriptable, use this for CI/agent verification
[group('checks')]
test: _analysis-venv
    #!/usr/bin/env bash
    set -euo pipefail
    cd analysis
    PY=$([ -f .venv/Scripts/python.exe ] && echo .venv/Scripts/python.exe || echo .venv/bin/python)
    "$PY" -m pytest -v

# Opens a GUI window to configure and run a sweep, then view its figures (needs a real display)
[group('experiments')]
experiment-gui: _analysis-venv
    #!/usr/bin/env bash
    set -euo pipefail
    cd analysis
    PY=$([ -f .venv/Scripts/python.exe ] && echo .venv/Scripts/python.exe || echo .venv/bin/python)
    "$PY" run_tests.py

# Generate figures + summary table for a run, e.g. `just report results/exp-001-predictor-baseline/20260804-020431Z`
[group('experiments')]
report run_dir: _analysis-venv
    #!/usr/bin/env bash
    set -euo pipefail
    cd analysis
    PY=$([ -f .venv/Scripts/python.exe ] && echo .venv/Scripts/python.exe || echo .venv/bin/python)
    "$PY" -m teleop_analysis.cli ../{{run_dir}}

# ---- trainer/ (docs/adr/0021: the learned joint predictor's trainer, packed to one file) ----

# Internal: the trainer's local python (CPU), same host detection as analysis-setup
_trainer-python:
    #!/usr/bin/env bash
    set -euo pipefail
    cd trainer
    for py in .venv-win/Scripts/python.exe .venv/bin/python; do
        if [ -f "$py" ] && "$py" -c "import numpy, pytest" 2>/dev/null; then echo "trainer/$py"; exit 0; fi
    done
    echo "error: no trainer venv -- run 'just trainer-setup' (add torch=true to also train and export locally)" >&2
    exit 1

# Simulated pretraining on this machine's GPU, straight from the repo (Linux; docs/adr/0021): the first time, trainer/setup.sh builds trainer/.venv with the torch build this NVIDIA driver needs and runs the selftest; then armpred sim-pretrain. config: smoke, medium or sim-pretrain. The run goes to trainer/runs/<name> (gitignored); re-running the same name reuses what it already simulated and built. Extra args pass through, e.g. `just train-sim sim-pretrain sim1 --skip-eval`. The full sim-pretrain wants about 32 GB of RAM and 25 GB of disk, and takes 3-4 h (mostly CPU); run it under tmux or nohup so a dropped SSH session does not stop it
[group('trainer')]
train-sim config="sim-pretrain" name="" *args:
    trainer/train-sim.sh "{{config}}" "{{name}}" {{args}}

# The FR3 Duo's simulated pretraining on this machine (docs/adr/0028): simulate the FR3 session matrix (session v2), build layout v4, train on top of franka-replay, export (weights format 2), evaluate, all into trainer/runs/<name>. On Linux it runs trainer/train-fr3-sim.sh (trainer/.venv, built the first time); under WSL it runs the Windows CUDA venv trainer/.venv-win-cuda. config: fr3-smoke (minutes) or fr3-sim-pretrain (hours). SIMULATED: the report says so, and it is never a gate verdict
[group('trainer')]
train-fr3-sim config="fr3-sim-pretrain" name="" *args:
    #!/usr/bin/env bash
    set -euo pipefail
    name="{{name}}"; [ -n "$name" ] || name="{{config}}-$(git rev-parse --short HEAD)"
    # The Windows CUDA venv: this checkout's, or (in a git worktree) the main checkout's.
    py=""
    for v in trainer/.venv-win-cuda "$(dirname "$(git rev-parse --path-format=absolute --git-common-dir)")/trainer/.venv-win-cuda"; do
        [ -x "$v/Scripts/python.exe" ] && { py="$(cd "$v" && pwd)/Scripts/python.exe"; break; }
    done
    if [ -n "$py" ] && grep -qi microsoft /proc/version 2>/dev/null; then
        cd trainer && "$py" -m armpred fr3-sim-pretrain --config "configs/{{config}}.toml" --out "runs/$name" {{args}}
    else
        trainer/train-fr3-sim.sh "{{config}}" "$name" {{args}}
    fi

# Start `just train-sim <config>` on the GPU machine ($GPU_HOST, default andrei@10.188.58.168), detached, so this machine and the SSH session can go (docs/adr/0021). Clones the repo into ~/teleoperation there the first time and checks out `ref` as GitHub has it every time (main by default; a pushed branch trains before it is merged); refuses while a run of ours is going there, or while someone else's job holds over 2 GB of the GPU (our own Isaac host does not count). While an Isaac host of ours runs there, the run keeps off its cores (6 and up, 24 workers), so the twin's physics keeps real time. The run is trainer/runs/<config>-<commit> there; the log ~/logs/training/train-sim-<config>.log. Watch it with just gpu-status; bring it back with just gpu-fetch
[group('trainer')]
gpu-train config="sim-pretrain-pilot1" ref="main":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{config}}" in *[!A-Za-z0-9._-]*) echo "error: config is a trainer/configs name" >&2; exit 1 ;; esac
    [ -f "trainer/configs/{{config}}.toml" ] || { echo "error: no trainer/configs/{{config}}.toml here" >&2; exit 1; }
    case "{{ref}}" in *[!A-Za-z0-9._/-]*|"") echo "error: ref is a branch name" >&2; exit 1 ;; esac
    git fetch -q origin && git rev-parse -q --verify "origin/{{ref}}" > /dev/null || { echo "error: origin/{{ref}} is not on GitHub: push it first" >&2; exit 1; }
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "CONFIG='{{config}}' REF='{{ref}}' bash -s" <<'REMOTE'
    set -euo pipefail
    mkdir -p ~/logs/training  # logs and pid files live here, not loose in ~
    if [ -f ~/logs/training/train-sim.pid ] && kill -0 "$(cat ~/logs/training/train-sim.pid)" 2>/dev/null; then
        echo "error: a run is already going (pid $(cat ~/logs/training/train-sim.pid)): just gpu-status" >&2; exit 1
    fi
    # Someone else's job is what blocks a run: our own processes (the Isaac twin's 3 GB) do not. A pid this account
    # cannot see counts as someone else's.
    ours=0 others=0
    while IFS=, read -r pid mem; do
        pid=${pid// /}; mem=${mem// /}
        if [ "$(ps -o user= -p "$pid" 2>/dev/null | tr -d ' ')" = "$USER" ]; then ours=$((ours + ${mem:-0})); else others=$((others + ${mem:-0})); fi
    done < <(nvidia-smi --query-compute-apps=pid,used_memory --format=csv,noheader,nounits)
    if [ "$others" -gt 2048 ]; then
        echo "error: someone else's job holds ${others} MiB of the GPU. Not starting." >&2
        nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv >&2 || true
        exit 1
    fi
    [ "$ours" -gt 0 ] && echo "the GPU: ${ours} MiB is ours (an Isaac host), ${others} MiB anyone else's"
    [ -d ~/teleoperation ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git ~/teleoperation
    cd ~/teleoperation && git fetch -q origin && git checkout -q --detach "origin/$REF"
    echo "repo at $(git log --oneline -1) ($REF)"
    log=~/logs/training/train-sim-$CONFIG.log
    # An Isaac host of ours (its bridge pinned to cores 2-5, the renderer to 8-23): keep the run off the physics' cores,
    # so the twin it records stays at real time.
    pin=() extra=()
    if pgrep -u "$USER" -f "teleop_isaac[.](bridge|jetrover_bridge)" > /dev/null && [ "$(nproc)" -ge 24 ]; then
        pin=(taskset -c "6-$(( $(nproc) - 1 ))"); extra=("" --workers 24)
        echo "an Isaac host of ours is running: the run takes cores 6-$(( $(nproc) - 1 )), 24 workers"
    fi
    # The script, not `just train-sim`: a GPU machine's `just` may be too old for this justfile.
    nohup setsid "${pin[@]}" trainer/train-sim.sh "$CONFIG" "${extra[@]}" > "$log" 2>&1 < /dev/null &
    echo $! > ~/logs/training/train-sim.pid
    echo "started (pid $!), run trainer/runs/$CONFIG-$(git rev-parse --short HEAD), log $log"
    sleep 15; tail -5 "$log"
    REMOTE

# Fine-tune a GPU run on a real data bundle there (ADR 0021 step D3), detached: `just gpu-finetune <bundle .tar> <split> <config> <init run> <out>`, e.g. `just gpu-finetune dist/jetrover-data-20261026T211226Z.tar split-heldout-early7 real-finetune-pilot2 sim-pretrain-pilot2-69a8261 finetune-pilot2-early7`. The init run's checkpoint never leaves that machine, so the fine-tune runs there: this copies the bundle (the robot's recordings; the user allowed them on that machine on 2026-10-27) and the two trainer/configs files up into ~/finetune-inputs (the configs need not be on main; anything they name, such as a prior, must be), pulls main, and starts `armpred finetune`, which scores the split's test sessions itself. Same guards as gpu-train (one run at a time, the GPU not busy). Watch with `just gpu-status <out>`; fetch with `just gpu-fetch <out>`
[group('trainer')]
gpu-finetune bundle split config init out:
    #!/usr/bin/env bash
    set -euo pipefail
    for v in "{{split}}" "{{config}}" "{{init}}" "{{out}}"; do
        case "$v" in *[!A-Za-z0-9._-]*|"") echo "error: '$v': split and config are trainer/configs names, init and out trainer/runs names" >&2; exit 1 ;; esac
    done
    [ -f "{{bundle}}" ] || { echo "error: no bundle {{bundle}} here (just pack-dataset)" >&2; exit 1; }
    for f in "trainer/configs/{{split}}.toml" "trainer/configs/{{config}}.toml"; do [ -f "$f" ] || { echo "error: no $f" >&2; exit 1; }; done
    name=$(basename "{{bundle}}")
    case "$name" in *[!A-Za-z0-9._-]*) echo "error: the bundle's file name must be plain" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "INIT='{{init}}' OUT='{{out}}' bash -s" <<'REMOTE'
    set -euo pipefail
    mkdir -p ~/logs/training  # logs and pid files live here, not loose in ~
    if [ -f ~/logs/training/train-sim.pid ] && kill -0 "$(cat ~/logs/training/train-sim.pid)" 2>/dev/null; then
        echo "error: a run is already going (pid $(cat ~/logs/training/train-sim.pid)): just gpu-status" >&2; exit 1
    fi
    used=$(nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits | head -1 | tr -d ' ')
    if [ "${used:-0}" -gt 2048 ]; then
        echo "error: the GPU has ${used} MiB in use: someone else's job. Not starting." >&2
        nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv >&2 || true
        exit 1
    fi
    [ -f ~/teleoperation/trainer/runs/"$INIT"/checkpoints/best.pt ] || { echo "error: no runs/$INIT/checkpoints/best.pt there" >&2; exit 1; }
    [ ! -e ~/teleoperation/trainer/runs/"$OUT" ] || { echo "error: runs/$OUT already exists there" >&2; exit 1; }
    mkdir -p ~/finetune-inputs/"$OUT"
    chmod 700 ~/finetune-inputs
    REMOTE
    scp -q "{{bundle}}" "{{gpu_host}}:finetune-inputs/$name"
    scp -q "trainer/configs/{{split}}.toml" "{{gpu_host}}:finetune-inputs/{{out}}/split.toml"
    scp -q "trainer/configs/{{config}}.toml" "{{gpu_host}}:finetune-inputs/{{out}}/config.toml"
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "INIT='{{init}}' OUT='{{out}}' NAME='$name' bash -s" <<'REMOTE'
    set -euo pipefail
    cd ~/teleoperation && git checkout -q main && git pull -q --ff-only
    echo "repo at $(git log --oneline -1)"
    cd trainer
    unset PYTHONPATH  # as train-sim.sh: a sourced ROS setup.bash breaks the venv
    log=~/logs/training/train-sim-$OUT.log
    nohup setsid .venv/bin/armpred finetune --data ~/finetune-inputs/"$NAME" --split ~/finetune-inputs/"$OUT"/split.toml \
        --config ~/finetune-inputs/"$OUT"/config.toml --init runs/"$INIT" --out runs/"$OUT" > "$log" 2>&1 < /dev/null &
    echo $! > ~/logs/training/train-sim.pid
    echo "started (pid $!), run trainer/runs/$OUT, log $log"
    sleep 15; tail -5 "$log"
    REMOTE

# The GPU machine at a glance (robot/gpu): a page in your browser of what runs in our account there (the twin, the LeRobot watcher, a training run, a safety batch and its dataset build, the network datasets' fetch, a sim fit), how far along each is and about how long is left, with buttons that stop what can be stopped and pause what can be paused, each asking first. Local only (127.0.0.1:<port>); it asks the machine over ssh every few seconds and runs nothing but its fixed actions. Ctrl+C stops it
[group('gpu')]
gpu-ui port="8765":
    python3 robot/gpu/dashboard.py --host "{{gpu_host}}" --port {{port}} --repo "{{justfile_directory()}}" --open

# Mount the GPU machine's home folder (GPU_HOST) at `dir` in WSL with sshfs, over the SSH key that already reaches it, and print the path File Explorer opens it at (\\wsl.localhost\<distro>\...). Needs the lab VPN, `sudo apt install sshfs` once, and `user_allow_other` in /etc/fuse.conf once (Explorer reaches WSL's files as another user, which a FUSE mount refuses without allow_other). Lasts until WSL restarts or just gpu-unmount; it reconnects after a dropped link. Everything there is the shared lab machine's: what you delete is gone
[group('trainer')]
gpu-mount dir="~/gpu":
    #!/usr/bin/env bash
    set -euo pipefail
    command -v sshfs > /dev/null || { echo "error: no sshfs: run  sudo apt install -y sshfs" >&2; exit 1; }
    dir="{{dir}}"; dir="${dir/#\~/$HOME}"
    if mountpoint -q "$dir"; then echo "already mounted at $dir"; else
        mkdir -p "$dir"
        [ -z "$(ls -A "$dir")" ] || { echo "error: $dir is not empty: pick another dir=" >&2; exit 1; }
        opts="reconnect,ServerAliveInterval=15,ServerAliveCountMax=3,ConnectTimeout=10,idmap=user"
        if grep -qE '^\s*user_allow_other' /etc/fuse.conf 2>/dev/null; then opts="$opts,allow_other"
        else echo "warning: /etc/fuse.conf has no user_allow_other, so File Explorer will not see inside the mount (WSL shells will): echo user_allow_other | sudo tee -a /etc/fuse.conf, then remount" >&2; fi
        sshfs "{{gpu_host}}:" "$dir" -o "$opts"
        echo "mounted {{gpu_host}}'s home at $dir"
    fi
    echo "File Explorer: \\\\wsl.localhost\\${WSL_DISTRO_NAME:-Ubuntu}$(echo "$dir" | tr '/' '\\')"

# Unmount what just gpu-mount mounted
[group('trainer')]
gpu-unmount dir="~/gpu":
    #!/usr/bin/env bash
    set -euo pipefail
    dir="{{dir}}"; dir="${dir/#\~/$HOME}"
    mountpoint -q "$dir" || { echo "nothing is mounted at $dir"; exit 0; }
    fusermount3 -u "$dir" 2>/dev/null || fusermount -u "$dir"
    echo "unmounted $dir"

# The GPU machine's run -- touches nothing: whether ours is still going, the GPU, and the end of its log
[group('trainer')]
gpu-status config="sim-pretrain-pilot1" lines="8":
    @ssh -o ConnectTimeout=10 "{{gpu_host}}" 'p=$(cat ~/logs/training/train-sim.pid 2>/dev/null); \
        if [ -n "$p" ] && kill -0 "$p" 2>/dev/null; then echo "run: going (pid $p)"; else echo "run: not going"; fi; \
        nvidia-smi --query-gpu=name,memory.used,memory.total,utilization.gpu --format=csv,noheader; \
        echo "its clock: $(date +%H:%M:%S); load: $(cut -d" " -f1-3 /proc/loadavg) on $(nproc) cores; trainer processes: $(pgrep -fc "armpred" || true)"; \
        echo; tail -n {{lines}} ~/logs/training/train-sim-{{config}}.log 2>/dev/null || echo "(no log ~/logs/training/train-sim-{{config}}.log)"'

# Bring a GPU run back here, e.g. `just gpu-fetch sim-pretrain-pilot1-24901ef`: packs trainer/runs/<run> there without its checkpoints or training data, copies it to dist/, and unpacks it into trainer/runs/<run> (refusing to overwrite one already here)
[group('trainer')]
gpu-fetch run:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{run}}" in *[!A-Za-z0-9._-]*|"") echo "error: run is a trainer/runs name" >&2; exit 1 ;; esac
    [ ! -e "trainer/runs/{{run}}" ] || { echo "error: trainer/runs/{{run}} is already here" >&2; exit 1; }
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "cd ~/teleoperation/trainer/runs && [ -d '{{run}}' ] && tar czf ~/'{{run}}'.tgz --exclude='{{run}}/checkpoints' --exclude='{{run}}/data' '{{run}}' && ls -la ~/'{{run}}'.tgz"
    mkdir -p dist trainer/runs
    scp -q "{{gpu_host}}:{{run}}.tgz" "dist/{{run}}.tgz"
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "rm -f ~/'{{run}}'.tgz"  # copied: not left behind there (2026-11-15: 3.4 GB of them)
    tar xzf "dist/{{run}}.tgz" -C trainer/runs
    echo "trainer/runs/{{run}}:"; ls trainer/runs/{{run}}
    [ -f "trainer/runs/{{run}}/eval/report.md" ] && sed -n '1,20p' "trainer/runs/{{run}}/eval/report.md" || true

# ---- Northeastern's Explorer cluster (docs/explorer-cluster.md) ----

# Send this commit's trainer to Explorer ($EXPLORER_HOST, the ssh name `explorer` by default): `just pack-trainer`, copied to ~/armpred/packs there and unpacked into ~/armpred/<pack>/armpred, which ~/armpred/current then points at. A pack already unpacked there is kept (with any image built in it), unless it is a -dirty one, which is replaced. Next: just explorer-build
[group('explorer')]
explorer-push:
    #!/usr/bin/env bash
    set -euo pipefail
    out=$(just pack-trainer | tail -1 | cut -d' ' -f1)
    name=$(basename "$out" .tar.gz)
    ssh -o ConnectTimeout=20 "{{explorer_host}}" "mkdir -p ~/armpred/packs ~/armpred/logs && cat > ~/armpred/packs/$name.tar.gz" < "$out"
    ssh -o ConnectTimeout=20 "{{explorer_host}}" "NAME='$name' bash -s" <<'REMOTE'
    set -euo pipefail
    cd ~/armpred
    if [ -d "$NAME/armpred" ] && [ "${NAME%-dirty}" = "$NAME" ]; then
        echo "$NAME was already unpacked there: kept"
    else
        rm -rf "$NAME"; mkdir -p "$NAME"; tar xzf "packs/$NAME.tar.gz" -C "$NAME"
    fi
    ln -sfn "$NAME/armpred" current
    if [ -f current/armpred.sif ]; then state="image built"; else state="no image yet: just explorer-build"; fi
    echo "Explorer ~/armpred/current -> $NAME/armpred ($state)"
    REMOTE

# Build the image of the trainer `just explorer-push` sent (~/armpred/current there) and check it on one GPU: a build job on the CPU partition `short` (slurm/build.sbatch, torch for $EXPLORER_TORCH, cu128 by default: the H200 nodes' driver 570 is CUDA 12.8), then, once it succeeds, a selftest job on one $EXPLORER_GPU (h200) in `gpu-short` (slurm/selftest.sbatch: `armpred selftest`, then the minutes-long configs/smoke.toml pretraining into $EXPLORER_RUNS/smoke-<pack sha>; smoke=false skips it). Submits and returns; logs in ~/armpred/logs there; watch with just explorer-status
[group('explorer')]
explorer-build smoke="true":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{smoke}}" in true|false) ;; *) echo "error: smoke is true or false" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=20 "{{explorer_host}}" "TORCH='{{explorer_torch}}' GPU='{{explorer_gpu}}' SMOKE='{{smoke}}' RUNS=$(printf %q '{{explorer_runs}}') bash -s" <<'REMOTE'
    set -euo pipefail
    [ -e ~/armpred/current ] || { echo "error: nothing pushed there yet: just explorer-push" >&2; exit 1; }
    cd "$(readlink -f ~/armpred/current)"   # the jobs keep this pack even if a later push moves current
    pack=$(basename "$(dirname "$PWD")")
    logs="$HOME/armpred/logs"
    b=$(sbatch --parsable --partition=short --output="$logs/%x-%j.out" slurm/build.sbatch "$TORCH")
    RUNS=${RUNS//\$USER/$USER}
    out=-; [ "$SMOKE" = true ] && out="$RUNS/smoke-${pack#armpred-}"
    t=$(sbatch --parsable --dependency=afterok:"$b" --kill-on-invalid-dep=yes --partition=gpu-short --gres=gpu:"$GPU":1 \
        --output="$logs/%x-%j.out" slurm/selftest.sbatch "$out")
    echo "$pack: build job $b ($TORCH), then selftest job $t on one $GPU$([ "$out" = - ] || echo ", smoke run $out")"
    echo "logs: $logs/armpred-build-$b.out, $logs/armpred-selftest-$t.out; watch: just explorer-status"
    REMOTE

# Train on Explorer: `just explorer-train <config> [grid] [name] [at_once]`, e.g. `just explorer-train sim-pretrain`. With the image `just explorer-build` made, submits slurm/prepare.sbatch (simulation and shards, 64 CPUs on `short`) and, once it succeeds, slurm/train-array.sbatch: one task per combination of trainer/configs/<grid>.toml, each on one $EXPLORER_GPU in `gpu` (8 h at most there), at most at_once (4, the gpu QoS's per-user GPU cap) at a time. The runs go to $EXPLORER_RUNS/<name>/runs/<combination> there (name: <config>-<pack sha>), the prepared data to /scratch/$USER/armpred/<name>/data (RC empties /scratch monthly; a prepare regenerates it); refuses a name already used. The config and grid must be in the pushed pack. Watch with just explorer-status; bring results back with just explorer-fetch
[group('explorer')]
explorer-train config grid="grid" name="" at_once="4":
    #!/usr/bin/env bash
    set -euo pipefail
    for v in "{{config}}" "{{grid}}" "{{name}}"; do
        case "$v" in *[!A-Za-z0-9._-]*) echo "error: '$v': config and grid are trainer/configs names, name a plain folder name" >&2; exit 1 ;; esac
    done
    case "{{at_once}}" in ''|*[!0-9]*|0) echo "error: at_once is a positive number" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=20 "{{explorer_host}}" "CONFIG='{{config}}' GRID='{{grid}}' NAME='{{name}}' AT_ONCE='{{at_once}}' GPU='{{explorer_gpu}}' RUNS=$(printf %q '{{explorer_runs}}') bash -s" <<'REMOTE'
    set -euo pipefail
    [ -e ~/armpred/current ] || { echo "error: nothing pushed there yet: just explorer-push" >&2; exit 1; }
    cd "$(readlink -f ~/armpred/current)"
    pack=$(basename "$(dirname "$PWD")")
    [ -f armpred.sif ] || { echo "error: $pack has no image yet: just explorer-build" >&2; exit 1; }
    for f in "configs/$CONFIG.toml" "configs/$GRID.toml"; do [ -f "$f" ] || { echo "error: $pack has no $f (commit it, just explorer-push)" >&2; exit 1; }; done
    [ -n "$NAME" ] || NAME="$CONFIG-${pack#armpred-}"
    RUNS=${RUNS//\$USER/$USER}
    root="$RUNS/$NAME" data="/scratch/$USER/armpred/$NAME/data"
    for d in "$root" "$data"; do [ ! -e "$d" ] || { echo "error: $d already exists: pick another name" >&2; exit 1; }; done
    n=$(apptainer exec armpred.sif armpred grid --config "configs/$CONFIG.toml" --grid "configs/$GRID.toml" --data x --out x --list | wc -l)
    [ "$n" -gt 0 ] || { echo "error: the grid lists no combinations" >&2; exit 1; }
    mkdir -p "$root" "$(dirname "$data")"
    logs="$HOME/armpred/logs"
    p=$(sbatch --parsable --partition=short --output="$logs/%x-%j.out" slurm/prepare.sbatch "configs/$CONFIG.toml" "$data")
    t=$(sbatch --parsable --dependency=afterok:"$p" --kill-on-invalid-dep=yes --partition=gpu --gres=gpu:"$GPU":1 \
        --array=0-$((n - 1))%"$AT_ONCE" --output="$logs/%x-%A_%a.out" \
        slurm/train-array.sbatch "configs/$CONFIG.toml" "configs/$GRID.toml" "$data" "$root/runs")
    echo "$pack: prepare job $p into $data, then train array $t ($n runs, $AT_ONCE at a time on $GPU) into $root/runs"
    echo "logs: $logs/armpred-prepare-$p.out, $logs/armpred-train-${t}_<i>.out; watch: just explorer-status"
    REMOTE

# Explorer at a glance -- touches nothing: our jobs in the queue (pending ones with Slurm's reason), what ~/armpred/current is and whether its image is built, the runs kept ($EXPLORER_RUNS), and the end of the newest job logs
[group('explorer')]
explorer-status lines="6" logs="3":
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=20 "{{explorer_host}}" "RUNS=$(printf %q '{{explorer_runs}}') LINES='{{lines}}' LOGS='{{logs}}' bash -s" <<'REMOTE'
    RUNS=${RUNS//\$USER/$USER}
    squeue -u "$USER" -o "%.12i %.18j %.9P %.8T %.10M %.10l %R"
    echo
    echo "current: $(readlink ~/armpred/current 2>/dev/null || echo none)$([ -f ~/armpred/current/armpred.sif ] && echo ' (image built)')"
    echo "runs in $RUNS: $(ls "$RUNS" 2>/dev/null | tr '\n' ' ')"
    for f in $(ls -t ~/armpred/logs/*.out 2>/dev/null | head -n "$LOGS"); do echo; echo "== $f"; tail -n "$LINES" "$f"; done
    REMOTE

# Bring an Explorer result back here: `just explorer-fetch <path under $EXPLORER_RUNS>`, e.g. `just explorer-fetch smoke-0123456789ab` or `just explorer-fetch sim-pretrain-0123456789ab/runs`. Streams it without any checkpoints/ or data/ folder (the weights that matter are exported, and prepared data is regenerated) to dist/explorer-<path>.tgz and unpacks it into trainer/runs/explorer/<path>, refusing to overwrite one already here
[group('explorer')]
explorer-fetch path:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{path}}" in *[!A-Za-z0-9._/-]*|""|/*|*..*) echo 'error: path is a plain relative path under {{explorer_runs}} there' >&2; exit 1 ;; esac
    p="{{path}}"; p="${p%/}"
    [ ! -e "trainer/runs/explorer/$p" ] || { echo "error: trainer/runs/explorer/$p is already here" >&2; exit 1; }
    mkdir -p dist trainer/runs/explorer
    tgz="dist/explorer-${p//\//_}.tgz"
    ssh -o ConnectTimeout=20 "{{explorer_host}}" "RUNS=$(printf %q '{{explorer_runs}}') P='$p' bash -s" > "$tgz" <<'REMOTE' \
        || { rm -f "$tgz"; echo "error: no $p in" '{{explorer_runs}}' "there (just explorer-status lists the runs)" >&2; exit 1; }
    set -euo pipefail
    RUNS=${RUNS//\$USER/$USER}
    cd "$RUNS" && [ -d "$P" ] && tar czf - --exclude=checkpoints --exclude=data "$P"
    REMOTE
    tar xzf "$tgz" -C trainer/runs/explorer
    echo "trainer/runs/explorer/$p ($(du -sh "trainer/runs/explorer/$p" | cut -f1)), archive $tgz"

# Internal: store a folder made on this PC (`src`, e.g. a camera recording) in the cluster archive under teleop-data/`sub` (docs/explorer-cluster.md "Data from the GPU machine"), through RC's transfer node with this PC's RC key; checks the file count. A failure warns and returns 1, the local copy stays
[positional-arguments]
_cluster-store src sub:
    #!/usr/bin/env bash
    set -euo pipefail
    src="$1"; sub="$2"
    case "$sub" in /*|*..*|*[!A-Za-z0-9._/-]*) echo "error: sub is a relative path of letters, digits, . _ - /" >&2; exit 1 ;; esac
    [ -d "$src" ] || { echo "error: $src is not a folder" >&2; exit 1; }
    x=(ssh -o ConnectTimeout=20 -o HostName=xfer.discovery.neu.edu -o ControlMaster=no -o ControlPath=none {{explorer_host}})
    dest=$("${x[@]}" 'echo /projects/world-models/$USER/teleop-data') || { echo "[cluster] warning: cannot reach the cluster; $src stays here only" >&2; exit 1; }
    name=$(basename "$src")
    tar cf - -C "$(dirname "$src")" "$name" | "${x[@]}" "umask 007; mkdir -p '$dest/$sub' && tar xf - -C '$dest/$sub'"
    here=$(find "$src" -type f | wc -l); there=$("${x[@]}" "find '$dest/$sub/$name' -type f | wc -l")
    if [ "$here" = "$there" ]; then echo "[cluster] stored: $dest/$sub/$name ($there files)"; else echo "[cluster] warning: $there of $here files on the cluster at $dest/$sub/$name" >&2; exit 1; fi

# Let the GPU machine send data to Explorer's lab space itself (docs/explorer-cluster.md "Data from the GPU machine"), once: copies this PC's RC-issued key (the IdentityFile of ssh host `explorer` here) into the GPU account's ~/.ssh (mode 600, a 700 folder no other account can read) and adds hosts `explorer` and `explorer-xfer` (xfer.discovery.neu.edu, RC's transfer node) to its ~/.ssh/config, then checks the transfer node answers. Run it again after RC issues a new key
[group('explorer')]
gpu-cluster-key:
    #!/usr/bin/env bash
    set -euo pipefail
    key=$(ssh -G {{explorer_host}} | awk '$1 == "identityfile" {print $2; exit}'); key=${key/#\~/$HOME}
    user=$(ssh -G {{explorer_host}} | awk '$1 == "user" {print $2; exit}')
    [ -f "$key" ] || { echo "error: no key for ssh host {{explorer_host}} here ($key)" >&2; exit 1; }
    name=$(basename "$key")
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "umask 077; mkdir -p ~/.ssh && cat > ~/.ssh/$name && chmod 600 ~/.ssh/$name" < "$key"
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "NAME='$name' CUSER='$user' bash -s" <<'REMOTE'
    set -euo pipefail
    touch ~/.ssh/config && chmod 600 ~/.ssh/config
    # Replace an earlier block of ours, keep everything else.
    python3 - <<'PY'
    import os, re
    p = os.path.expanduser("~/.ssh/config"); s = open(p).read()
    s = re.sub(r"\n?# teleop: Explorer \(just gpu-cluster-key\).*?# teleop: end\n", "\n", s, flags=re.S)
    block = "\n# teleop: Explorer (just gpu-cluster-key)\n"
    for host, name in (("explorer", "login.explorer.northeastern.edu"), ("explorer-xfer", "xfer.discovery.neu.edu")):
        block += f"Host {host}\n    HostName {name}\n    User {os.environ['CUSER']}\n    IdentityFile ~/.ssh/{os.environ['NAME']}\n    IdentitiesOnly yes\n"
    open(p, "w").write(s.rstrip("\n") + "\n" + block + "# teleop: end\n")
    PY
    ssh -o BatchMode=yes -o StrictHostKeyChecking=accept-new -o ConnectTimeout=20 explorer-xfer 'echo "[cluster] the GPU machine reaches $(hostname) as $USER"'
    REMOTE

# Copy the GPU machine's recorded data (~/data there: takes, sessions, LeRobot datasets, network datasets, real camera recordings) to Explorer's lab space, /projects/world-models/<cluster user>/teleop-data (11 TB; docs/explorer-cluster.md "Data from the GPU machine"), straight from the GPU machine through RC's transfer node, then check nothing still differs. Paths under ~/data narrow it (`just cluster-archive takes/jetrover-real lerobot`); none = all of it. Adds and updates, never deletes there. Waits until done: the first full copy (~150 GB) takes a while, so use cluster-archive-start for that
[group('explorer')]
cluster-archive *paths:
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "bash -s archive {{paths}}" < scripts/gpu/cluster_archive.sh

# cluster-archive, detached on the GPU machine: it outlives this shell; log in ~/logs/cluster/archive-<UTC>.log there (just cluster-data-status shows the newest)
[group('explorer')]
cluster-archive-start *paths:
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "mkdir -p ~/logs/cluster ~/.local/bin && cat > ~/.local/bin/teleop-cluster-archive && chmod 755 ~/.local/bin/teleop-cluster-archive" < scripts/gpu/cluster_archive.sh
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "log=~/logs/cluster/archive-\$(date -u +%Y%m%dT%H%M%SZ).log; nohup ~/.local/bin/teleop-cluster-archive archive {{paths}} > \$log 2>&1 < /dev/null & echo \"[cluster] started (pid \$!), log \$log on the GPU machine\""

# Copy the GPU machine's new data to the cluster every night at 03:30 (its local time), the way cluster-archive-start does: a cron entry there running the installed copy of scripts/gpu/cluster_archive.sh, logging to ~/logs/cluster/nightly.log. Adds and updates on the cluster only; deletes nothing anywhere. `just cluster-archive-schedule false` removes the entry
[group('explorer')]
cluster-archive-schedule on="true":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{on}}" in true|false) ;; *) echo "error: on must be true or false" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "mkdir -p ~/logs/cluster ~/.local/bin && cat > ~/.local/bin/teleop-cluster-archive && chmod 755 ~/.local/bin/teleop-cluster-archive" < scripts/gpu/cluster_archive.sh
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "ON='{{on}}' bash -s" <<'REMOTE'
    set -euo pipefail
    line='30 3 * * * $HOME/.local/bin/teleop-cluster-archive archive >> $HOME/logs/cluster/nightly.log 2>&1 # teleop cluster-archive'
    { crontab -l 2>/dev/null | grep -v '# teleop cluster-archive' || true; [ "$ON" = true ] && echo "$line"; } | crontab -
    echo "[cluster] nightly archive: $([ "$ON" = true ] && echo 'on, 03:30' || echo off)"; crontab -l | grep 'teleop cluster-archive' || true
    REMOTE

# Free space on the GPU machine: list the take and session folders there whose newest file is older than `days` days AND whose copy on the cluster is identical (checksums), with their total size and the list's path; apply=true deletes exactly those. Datasets are never pruned here (delete one by hand, by its path, once agreed). A folder not yet on the cluster is kept and named
[group('explorer')]
cluster-prune days="14" apply="false":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{apply}}" in true) a=apply ;; false) a= ;; *) echo "error: apply must be true or false" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "bash -s prune '{{days}}' $a" < scripts/gpu/cluster_archive.sh

# Free the GPU machine of everything already on the cluster (the user, 2026-11-25): lists the safety-batch takes (and set-asides), sessions, safety datasets, network datasets and camera recordings whose cluster copy is identical (size and time; rsync checksummed every file it sent), with the total; apply=true deletes exactly those. Always kept: anything not yet on the cluster (a batch running now), the LeRobot converter's own takes and datasets (deleting those makes it rebuild datasets, and re-pull the real robot's takes), .active files, and another account's files. Get something back with rsync from the cluster
[group('explorer')]
cluster-free apply="false":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{apply}}" in true) a=apply ;; false) a= ;; *) echo "error: apply must be true or false" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "bash -s free $a" < scripts/gpu/cluster_archive.sh

# What the GPU machine holds and what the cluster's archive holds (sizes, file counts, free space), and the end of the newest archive log there -- touches nothing
[group('explorer')]
cluster-data-status:
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "bash -s status" < scripts/gpu/cluster_archive.sh
    ssh -o ConnectTimeout=10 "{{gpu_host}}" 'l=$(ls -t ~/logs/cluster/archive-*.log ~/logs/cluster/nightly.log 2>/dev/null | head -1); [ -n "$l" ] && { echo "[cluster] $l:"; tail -5 "$l"; } || true'

# ---- Isaac Sim on the GPU machine (docs/adr/0031) ----

# Install Isaac Sim into our own account on the GPU machine ($GPU_HOST), in user space with no sudo: a venv of the machine's Python 3.12 at ~/isaacsim/venv, and the pinned isaacsim wheels from NVIDIA's index. Detached (tens of GB to download), log ~/logs/isaac/setup.log; watch it with just isaac-status. It accepts no licence: Isaac's first launch asks, and the user answers. The Isaac already on that machine is another account's and is left alone
[group('isaac')]
isaac-setup version=isaac_version:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{version}}" in *[!0-9.]*|"") echo "error: version is an isaacsim version, like 6.2.0.0" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "VERSION='{{version}}' bash -s" <<'REMOTE'
    set -euo pipefail
    root=$HOME/isaacsim logs=$HOME/logs/isaac
    mkdir -p "$root" "$logs"
    if [ -f "$logs/setup.pid" ] && kill -0 "$(cat "$logs/setup.pid")" 2>/dev/null; then
        echo "error: an install is already going (pid $(cat "$logs/setup.pid")): just isaac-status" >&2; exit 1
    fi
    if [ "$(cat "$root/VERSION" 2>/dev/null)" = "$VERSION" ]; then echo "Isaac Sim $VERSION is already installed in $root"; exit 0; fi
    free=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
    [ "$free" -ge 80 ] || { echo "error: ${free} GB free in $HOME; the install wants about 80 with pip's cache" >&2; exit 1; }
    # VERSION is written last, so it names only a finished install.
    nohup setsid bash -c "set -euo pipefail
        echo \"started \$(date -Is): isaacsim[all,extscache]==$VERSION\"
        rm -f '$root/VERSION'
        [ -x '$root/venv/bin/python' ] || /usr/bin/python3.12 -m venv '$root/venv'
        '$root/venv/bin/python' -m pip install --upgrade pip
        '$root/venv/bin/python' -m pip install 'isaacsim[all,extscache]==$VERSION' --extra-index-url https://pypi.nvidia.com
        echo '$VERSION' > '$root/VERSION'
        echo \"done \$(date -Is)\"" > "$logs/setup.log" 2>&1 < /dev/null &
    echo $! > "$logs/setup.pid"
    echo "installing Isaac Sim $VERSION into $root on $(hostname) (pid $!); log $logs/setup.log: just isaac-status"
    REMOTE

# Isaac Sim's first check on the GPU machine (docs/adr/0031): launches it headless in our account, drops a cube on a ground with PhysX stepped at 1 kHz, and says whether Isaac starts on that GPU, the cube rests where it should, and the physics outruns the wall clock (robot/isaac/check.py, sent from here; nothing is written there but Isaac's own caches). Isaac's first launch builds its caches and takes minutes
[group('isaac')]
isaac-check seconds="5":
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" '[ -x ~/isaacsim/venv/bin/python ] && [ -f ~/isaacsim/VERSION ] || { echo "error: no Isaac Sim in our account there: just isaac-setup" >&2; exit 1; }; echo "GPU: $(nvidia-smi --query-gpu=name,driver_version,memory.used,memory.total --format=csv,noheader)"'
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "~/isaacsim/venv/bin/python - --seconds '{{seconds}}'" < robot/isaac/check.py

# The render spike (docs/adr/0032 phase P0) on the GPU machine: the measurements the choice of renderer rests on. (1) the Isaac bridge alone for `seconds`; (2) a separate renderer (robot/isaac/render_check.py: a visual-only robot posed from joint angles, the table, the backdrop surfaces, the head and third-person cameras with colour, depth and masks) with the bridge beside it, the two pinned to separate cores; (3) the head camera rendered inside the bridge's 1 kHz physics loop. Prints one `RESULT {...}` line and exits non-zero if any number is missing or the separate renderer misses a criterion: bridge late steps <= max(2x alone, 1/s), >= 29.5 fps, a render lag stable in >= 99.5% of frames, depth p99 < 3 mm, projection p99 < 3 px. The bridge runs from this commit, checked out in ~/repos/isaac (it must be on GitHub); sample frames stay there in ~/analysis/render-check/latest. Refuses while an Isaac host of ours is running
[group('isaac')]
isaac-render-check seconds="20":
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    host="{{gpu_host}}"
    ssh -o ConnectTimeout=10 "$host" "COMMIT='$commit' bash -s" <<'REMOTE'
    set -euo pipefail
    [ -x "$HOME/isaacsim/venv/bin/python" ] || { echo "error: no Isaac Sim in our account here: just isaac-setup" >&2; exit 1; }
    for p in $(pgrep -u "$USER" -f "teleop_isaac[.]bridge" || true); do
        case "$(readlink "/proc/$p/exe" 2>/dev/null)" in *python*) echo "error: an Isaac host of ours is running (bridge pid $p): just isaac-stop first" >&2; exit 1 ;; esac
    done
    repo=$HOME/repos/isaac
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && echo "[render-check] repo at $(git log --oneline -1), GPU: $(nvidia-smi --query-gpu=name,memory.used --format=csv,noheader)"
    REMOTE
    tmp=$(mktemp -d)
    trap 'rm -rf "$tmp"' EXIT
    bridge="cd ~/repos/isaac/robot/isaac && timeout 300 taskset -c 2-5 ~/isaacsim/venv/bin/python -m teleop_isaac.bridge --socket /tmp/teleop-render-check-\$USER.sock --seconds {{seconds}}"
    echo "[render-check] 1/3: the bridge alone, {{seconds}} s"
    ssh -o ConnectTimeout=10 "$host" "$bridge" > "$tmp/alone.log" 2>&1 || true
    echo "[render-check] 2/3: the renderer, then the bridge beside it"
    ssh -o ConnectTimeout=10 "$host" "timeout 900 taskset -c 8-23 ~/isaacsim/venv/bin/python - --seconds $(( {{seconds}} + 25 ))" < robot/isaac/render_check.py > "$tmp/renderer.log" 2>&1 &
    renderer=$!
    for _ in $(seq 1 150); do grep -q '^\[rc\] rendering' "$tmp/renderer.log" 2>/dev/null && break; kill -0 $renderer 2>/dev/null || break; sleep 2; done
    ssh -o ConnectTimeout=10 "$host" "($bridge) & sleep 12; nvidia-smi --query-compute-apps=pid,used_memory --format=csv,noheader | sed 's/^/[gpu] /'; wait" > "$tmp/beside.log" 2>&1 || true
    wait $renderer || true
    echo "[render-check] 3/3: the head camera inside the bridge's physics loop"
    ssh -o ConnectTimeout=10 "$host" "timeout 900 ~/isaacsim/venv/bin/python - --mode inprocess --seconds {{seconds}} --baseline 5" < robot/isaac/render_check.py > "$tmp/inprocess.log" 2>&1 || true
    python3 - "$tmp" "$commit" "{{seconds}}" <<'PY'
    import json, re, sys
    tmp, commit, seconds = sys.argv[1], sys.argv[2], float(sys.argv[3])
    def text(name):
        return open(f"{tmp}/{name}.log", encoding="utf-8", errors="replace").read()
    def late(name):
        m = re.search(r"\[isaac\] stopped after (\d+) steps, (\d+) late", text(name))
        return (int(m.group(1)), int(m.group(2))) if m else (None, None)
    def result(name):
        m = re.search(r"^RESULT (\{.*\})$", text(name), re.M)
        return json.loads(m.group(1)) if m else {}
    alone_steps, alone_late = late("alone")
    beside_steps, beside_late = late("beside")
    r, ip = result("renderer"), result("inprocess")
    out = {"commit": commit, "seconds": seconds, "bridge_alone_steps": alone_steps, "bridge_alone_late": alone_late,
           "bridge_beside_renderer_steps": beside_steps, "bridge_beside_renderer_late": beside_late,
           "gpu_mib_beside": [line[6:] for line in text("beside").splitlines() if line.startswith("[gpu] ")] or None}
    for k in ("isaac_version", "fps", "frame_ms_p50", "frame_ms_p99", "render_ms_p50", "render_ms_p99", "pose_ms_p50",
              "read_ms_p50", "gpu_mib", "render_lag_frames", "render_lag_stable_fraction", "render_lag_samples",
              "projection_err_px_p50", "projection_err_px_p99", "depth_err_mm_p50", "depth_err_mm_p99", "fk_vs_usd_mm_max",
              "masks_left_right_distinct", "coverage_head", "coverage_third", "intrinsics", "head_camera_world",
              "jpeg_q80_kb", "jpeg_q80_pil_ms", "jpeg_q92_kb", "jpeg_q92_pil_ms", "png16_depth_kb", "png16_mask_kb",
              "texture_settle_frames", "texture_settle_frames_big", "texture_big_kb", "warmup_s"):
        out["renderer_" + k] = r.get(k)
    for k in ("late_steps_per_s_baseline", "late_steps_per_s_rendering", "render_stall_ms_p50", "render_stall_ms_p99",
              "render_stall_ms_max", "state_gap_ms_p99_base", "state_gap_ms_p99_render", "state_gap_ms_max_render",
              "render_sees_motion"):
        out["inprocess_" + k] = ip.get(k)
    checks = {}
    if None not in (alone_late, beside_late):
        checks["bridge_late_ok"] = beside_late / seconds <= max(2 * alone_late / seconds, 1.0)
    if r.get("fps") is not None:
        checks["fps_ok"] = r["fps"] >= 29.5
    if r.get("render_lag_stable_fraction") is not None:
        checks["lag_stable_ok"] = r["render_lag_stable_fraction"] >= 0.995
    if r.get("depth_err_mm_p99") is not None:
        checks["depth_ok"] = r["depth_err_mm_p99"] < 3.0
    if r.get("projection_err_px_p99") is not None:
        checks["projection_ok"] = r["projection_err_px_p99"] < 3.0
    out["checks"] = checks
    out["separate_renderer_passes"] = len(checks) == 5 and all(checks.values())
    missing = sorted(k for k, v in out.items() if v is None)
    out["missing"] = missing
    print("RESULT " + json.dumps(out, sort_keys=True))
    if missing:
        for name in ("alone", "renderer", "beside", "inprocess"):
            print(f"--- {name}.log (tail)", file=sys.stderr)
            print("\n".join(text(name).splitlines()[-15:]), file=sys.stderr)
    sys.exit(0 if not missing and out["separate_renderer_passes"] else 1)
    PY

# The world in Isaac (docs/adr/0031 amendment 2) on the GPU machine: robot/isaac/scene_check.py starts the bridge with the scene file and talks to it as RobotHost would. Checks WORLD_INFO's sha256, WORLD at 50 +- 5 Hz from PhysX, placements applied and refused (off the table, onto an object, an unknown id), the left hand driven into a post stalling more than 0.05 rad short while the same motion without the post tracks within 0.01 rad, ARM_TOUCHING and OVERLAPS_ARM while it rests there, and late steps <= 1/s. Prints one `RESULT {...}` line and exits non-zero if any check fails or any number is missing. Runs this commit, checked out in ~/repos/isaac (it must be on GitHub); the bridge's log stays in ~/logs/isaac/scene-check-bridge.log. Refuses while an Isaac host of ours is running
[group('isaac')]
isaac-scene-check scene="fr3-duo-bench":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{scene}}" in *[!A-Za-z0-9._-]*|"") echo "error: scene is a file name in core/Scenes without .json" >&2; exit 1 ;; esac
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' SCENE='{{scene}}' bash -s" <<'REMOTE'
    set -euo pipefail
    [ -x "$HOME/isaacsim/venv/bin/python" ] || { echo "error: no Isaac Sim in our account here: just isaac-setup" >&2; exit 1; }
    for p in $(pgrep -u "$USER" -f "teleop_isaac[.]bridge" || true); do
        case "$(readlink "/proc/$p/exe" 2>/dev/null)" in *python*) echo "error: an Isaac host of ours is running (bridge pid $p): just isaac-stop first" >&2; exit 1 ;; esac
    done
    repo=$HOME/repos/isaac
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && echo "[scene-check] repo at $(git log --oneline -1), GPU: $(nvidia-smi --query-gpu=name,memory.used --format=csv,noheader)"
    cd robot/isaac && timeout 600 "$HOME/isaacsim/venv/bin/python" scene_check.py --scene "$repo/core/Scenes/$SCENE.json"
    REMOTE

# The JetRover's arm in Isaac (docs/adr/0034 J1) on the GPU machine: robot/isaac/jetrover_check.py starts teleop_isaac.jetrover_bridge and talks relay protocol v5 to it as the JetRover's RobotHost would. Checks feedback every ~20 ms (45-55 Hz) with motors 1-5 and the gripper (10) valid, as the real driver reads them since PR #70, the arm near home, an elbow move of 100 pulses at 400 pulses/s at the fitted servo's pace, the shoulder held by its gearbox with torque off and holding with it back on, and late steps <= 1/s. Prints one `RESULT {...}` line and exits non-zero if any check fails or any number is missing. Runs this commit, checked out in ~/repos/isaac (it must be on GitHub); the bridge's log stays in ~/logs/isaac/jetrover-check-bridge.log. Refuses while an Isaac host of ours is running. Moves no real robot
[group('isaac')]
isaac-jetrover-check:
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' bash -s" <<'REMOTE'
    set -euo pipefail
    [ -x "$HOME/isaacsim/venv/bin/python" ] || { echo "error: no Isaac Sim in our account here: just isaac-setup" >&2; exit 1; }
    for p in $(pgrep -u "$USER" -f "teleop_isaac[.](bridge|jetrover_bridge)" || true); do
        case "$(readlink "/proc/$p/exe" 2>/dev/null)" in *python*) echo "error: an Isaac host of ours is running (pid $p): just isaac-stop first" >&2; exit 1 ;; esac
    done
    repo=$HOME/repos/isaac
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && echo "[jetrover-check] repo at $(git log --oneline -1), GPU: $(nvidia-smi --query-gpu=name,memory.used --format=csv,noheader)"
    cd robot/isaac && timeout 600 "$HOME/isaacsim/venv/bin/python" jetrover_check.py
    REMOTE

# Fetch the renderer's backdrop images onto the GPU machine, once (docs/adr/0032 decision 4): `count` images from Open Images V7's validation split, licensed CC BY 2.0 only, into ~/isaacsim/backdrops/openimages-v7-val with a manifest of each one's sha256, licence, author and pages. Downloads are untrusted data: each is kept only if it is a JPEG of at most 20 MB that decodes to at least 256 px a side, under its own sha256. Resumes where it stopped. Runs this commit (it must be on GitHub)
[group('isaac')]
isaac-backdrops-fetch count="2000":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{count}}" in *[!0-9]*|"") echo "error: count is a number" >&2; exit 1 ;; esac
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' COUNT='{{count}}' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/isaac
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT"
    cd robot/isaac && "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.backdrops fetch --count "$COUNT"
    REMOTE

# How the backdrop images stand on the GPU machine: how many, how big, their licences, and any whose sha256 no longer matches the manifest (exit 1 then, or with fewer than 2 images)
[group('isaac')]
isaac-backdrops-status:
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" 'cd "$HOME/repos/isaac/robot/isaac" && "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.backdrops status'

# Fetch the rooms around the JetRover twin's table onto the GPU machine, once (docs/adr/0037 decision 2): every indoor HDRI on Poly Haven (CC0, about 300, 2K Radiance, ~2 GB) into ~/isaacsim/assets/hdri/polyhaven-indoor with a manifest of each one's sha256, authors, page and mean luminance (the renderer normalises the dome's brightness by it). Downloads are untrusted data: each is kept only if it comes from dl.polyhaven.org, matches the size and md5 the API gave, and decodes to a 2:1 panorama, under its own sha256. Resumes where it stopped. Runs this commit (it must be on GitHub)
[group('isaac')]
isaac-environments-fetch:
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/isaac
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT"
    mkdir -p "$HOME/logs/isaac"
    cd robot/isaac && "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.environments fetch 2>&1 | tee "$HOME/logs/isaac/environments-fetch.log" | tail -3
    REMOTE

# How the HDRI rooms stand on the GPU machine: how many, how big, their licences, their mean luminance's spread, and any whose sha256 no longer matches the manifest (exit 1 then, or with fewer than 2 rooms)
[group('isaac')]
isaac-environments-status:
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" 'cd "$HOME/repos/isaac/robot/isaac" && "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.environments status'

# Fetch the real objects for the JetRover twin's table onto the GPU machine, once (docs/adr/0037 decision 4): the 21 YCB objects NVIDIA converts for Isaac (Isaac/Props/YCB/Axis_Aligned, YCB CC BY 4.0), each USD with its textures, into ~/isaacsim/assets/ycb with a manifest of each one's files (sha256), how it stands, its size standing, its YCB mass and its friction by material; jetrover-bench's mesh objects name them. Downloads are untrusted data: only from that folder, a USD crate of at most 40 MB, textures only under Materials/ and only PNG or JPEG. Resumes where it stopped. Runs this commit (it must be on GitHub)
[group('isaac')]
isaac-ycb-fetch:
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/isaac
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT"
    mkdir -p "$HOME/logs/isaac"
    cd robot/isaac && "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.ycb fetch 2>&1 | grep -v '^Warning' | tee "$HOME/logs/isaac/ycb-fetch.log" | tail -3
    REMOTE

# How the YCB objects stand on the GPU machine: how many, each one's size standing in cm, and any file whose sha256 no longer matches the manifest (exit 1 then, or with none)
[group('isaac')]
isaac-ycb-status:
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" 'cd "$HOME/repos/isaac/robot/isaac" && "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.ycb status'

# Measure Poly Haven's CC0 3D models for fixtures (docs/adr/0037 amendment 5): for each model in `categories` (Poly Haven's, comma-separated, e.g. containers,electronics,plants,decorative), fetches only its USD into a scratch folder on the GPU machine and prints its size standing, so fixtures can be picked by size. Nothing is kept
[group('isaac')]
isaac-models-survey categories="containers":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{categories}}" in *[!a-z,\ ]*|"") echo "error: categories are Poly Haven's, comma-separated" >&2; exit 1 ;; esac
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' CATS='{{categories}}' bash -s" <<'REMOTE'
    set -euo pipefail
    cd "$HOME/repos/isaac" && git fetch -q origin && git checkout -q "$COMMIT" && cd robot/isaac
    IFS=, read -ra cats <<< "$CATS"
    "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.models survey "${cats[@]}" 2>&1 | grep '^\[models\]'
    REMOTE

# Fetch the Poly Haven models a scene's fixtures name (docs/adr/0037 amendment 5: every "polyhaven/<id>" asset in core/Scenes/<scene>.json) onto the GPU machine, once: each USD with its textures, checked against the API's md5, its texture paths pointed at its own folder, into ~/isaacsim/assets/polyhaven with a manifest of its files (sha256), how it stands and its size. Resumes where it stopped. Runs this commit (it must be on GitHub)
[group('isaac')]
isaac-models-fetch scene="jetrover-bench":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{scene}}" in *[!A-Za-z0-9._-]*|"") echo "error: scene is a file name in core/Scenes without .json" >&2; exit 1 ;; esac
    ids=$(python3 -c "import json,sys; print(' '.join(sorted({o['asset'].split('/',1)[1] for o in json.load(open(sys.argv[1]))['objects'] if o.get('asset','').startswith('polyhaven/')})))" "core/Scenes/{{scene}}.json")
    [ -n "$ids" ] || { echo "core/Scenes/{{scene}}.json names no Poly Haven model"; exit 0; }
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' IDS='$ids' bash -s" <<'REMOTE'
    set -euo pipefail
    cd "$HOME/repos/isaac" && git fetch -q origin && git checkout -q "$COMMIT" && cd robot/isaac
    "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.models fetch $IDS 2>&1 | grep -E '^\[models\]|^\{'
    REMOTE

# Fetch the PBR textures the twin's shapes and surfaces wear (docs/adr/0037 amendment 5 and "Surfaces and flat clutter"): teleop_isaac.materials' 28 Poly Haven textures (CC0; wood and metal for the shapes, table tops for the looks; colour, roughness and normal maps at 1K), checked against the API's md5, into ~/isaacsim/assets/textures/polyhaven with their real-world size, and the 4 it makes itself from a seed (a cutting mat, kraft paper, cardboard, white paper; CC0, nothing downloaded). Resumes where it stopped. Runs this commit (it must be on GitHub)
[group('isaac')]
isaac-materials-fetch:
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' bash -s" <<'REMOTE'
    set -euo pipefail
    cd "$HOME/repos/isaac" && git fetch -q origin && git checkout -q "$COMMIT" && cd robot/isaac
    "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.materials fetch 2>&1 | grep -E '^\[materials\]|^\{'
    REMOTE

# How the Poly Haven models and textures stand on the GPU machine: how many, their sizes and classes, and any file whose sha256 no longer matches its manifest (exit 1 then)
[group('isaac')]
isaac-materials-status:
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" 'cd "$HOME/repos/isaac/robot/isaac" && py="$HOME/isaacsim/venv/bin/python" && "$py" -m teleop_isaac.models status && "$py" -m teleop_isaac.materials status'

# The recording, end to end (docs/adr/0032 decision 6), against a running `just isaac-host`: drives the simulated arms from here through seeded joint-space moves (chain-drive, ±amplitude rad, as the headset so RobotHost records it), waits for the session to close (30 s without commands), then checks it on the GPU machine with robot/isaac/verify_session.py: files.sha256 with the frame sidecars, isaac.jlog's trailer and FS lines, the frame count against the duration, every frame stamped with a QS state, depth on the table mat p99 < 3 mm, and each hand's point landing in its mask in >= 95% of the frames where it moved and shows. Prints one RESULT line; exits non-zero if any check fails or has nothing to measure. Simulated arms only
[group('isaac')]
isaac-record-check seconds="40" amplitude="0.6" seed="3":
    #!/usr/bin/env bash
    set -euo pipefail
    host="{{gpu_host}}"; addr=${host#*@}
    n=$(ssh -o ConnectTimeout=10 "$host" 'n=0; for p in $(pgrep -u "$USER" -f "teleop_isaac[.]renderer" || true); do case "$(readlink /proc/$p/exe 2>/dev/null)" in *python*) n=$((n+1)) ;; esac; done; echo $n')
    [ "$n" -gt 0 ] || { echo "error: no Isaac renderer runs on $host: start just isaac-host first (with feeds)" >&2; exit 1; }
    before=$(ssh -o ConnectTimeout=10 "$host" 'ls -1d $HOME/data/sessions/fr3_duo-isaac/*/ 2>/dev/null | wc -l')
    echo "[record-check] driving the arms for {{seconds}} s as the headset (seed {{seed}}, ±{{amplitude}} rad)"
    # stdin held open without a line: Enter stops chain-drive.
    (cd core && sleep $(( {{seconds}} + 20 )) | timeout $(( {{seconds}} + 60 )) dotnet run --project Teleop.Eval -- chain-drive --simulated-robot --as-headset \
        --remote-host "$addr" --seconds {{seconds}} --seed {{seed}} --amplitude-rad {{amplitude}} --collision-model RobotProfiles/fr3-duo.collision.json) | grep -E "^\[chain-drive\] (done|stopped|driving)|error" || true
    echo "[record-check] waiting for the session to close and complete (30 s idle, then the renderer's trailer)"
    dir=""
    for i in $(seq 1 120); do
        dir=$(ssh -o ConnectTimeout=10 "$host" "n=\$(ls -1d \$HOME/data/sessions/fr3_duo-isaac/*/ 2>/dev/null | wc -l); [ \$n -gt $before ] && d=\$(ls -1td \$HOME/data/sessions/fr3_duo-isaac/*/ | head -1) && [ -f \$d/files.sha256 ] && echo \$d || true")
        [ -n "$dir" ] && break
        sleep 2
    done
    [ -n "$dir" ] || { echo "error: no new completed session on $host within 4 min" >&2; exit 1; }
    echo "[record-check] checking $dir"
    ssh -o ConnectTimeout=10 "$host" "cd \$HOME/repos/isaac/robot/isaac && \$HOME/isaacsim/venv/bin/python verify_session.py '$dir'"

# Moving objects as the headset's EDIT OBJECTS does (phase P5), against a running `just isaac-host fr3-duo-bench 7` (seed 7, so the layout is known): world-probe checks layout 1 is seed 7's, moves the can to a free spot (applied, and the world frames show it there), asks for a spot off the table (outside-region), moves the left post aside, then, with the left arm held forward and down by chain-drive (simulated arms only), asks for the post back under that hand (overlaps-arm, Isaac's PhysX query). Exits non-zero if any answer is not the expected one
[group('isaac')]
isaac-edit-check:
    #!/usr/bin/env bash
    set -euo pipefail
    host="{{gpu_host}}"; addr=${host#*@}
    just fr3-world-probe "$addr" 7 false 2
    just fr3-world-probe "$addr" "" false 2 fr3-duo-bench "4:0.45:-0.10:30"
    just fr3-world-probe "$addr" "" false 2 fr3-duo-bench "4:1.5:0:0:outside-region"
    just fr3-world-probe "$addr" "" false 2 fr3-duo-bench "1:0.72:0.45:0"
    # The left base and shoulder 0.6 rad forward put the left hand at about (0.51, 0.30, 0.16), where the post was; folding the
    # elbow instead is refused by RobotHost's collision model (link2 against link5).
    echo "[edit-check] holding the left arm forward and down (motors 1 and 2, +0.6 rad) for 20 s"
    (cd core && sleep 40 | timeout 60 dotnet run --project Teleop.Eval -- chain-drive --simulated-robot --remote-host "$addr" --seconds 20 \
        --hold 1:0.6,2:0.6 --amplitude-rad 0.6 --collision-model RobotProfiles/fr3-duo.collision.json > /dev/null 2>&1) &
    drive=$!
    sleep 10
    status=0
    just fr3-world-probe "$addr" "" false 0 fr3-duo-bench "1:0.51:0.30:0:overlaps-arm" || status=1
    wait $drive || true
    exit $status

# The FR3 Duo in Isaac Sim on the GPU machine, behind a RobotHost there (docs/adr/0031): checks out this commit in ~/repos/isaac (it must be on GitHub), builds RobotHost, starts the Isaac bridge (robot/isaac, log ~/logs/isaac/bridge.log) and then RobotHost with --backend arm-server, joint port 6002 and discovery 6005 on that machine, recording headset sessions into ~/data/sessions/fr3_duo-isaac. With a scene (core/Scenes/<scene>.json, default fr3-duo-bench; `none` for the arms alone), the table and obstacles are in Isaac too and RobotHost places them from seeded layouts (scene_seed: a number, or auto), docs/adr/0031 amendment 2. Enter stops both, as does `just isaac-stop` from any terminal. Refuses while an Isaac host of ours is already running there, or a training run of ours is going. Other people's GPU jobs do not stop it (the user's call, 2026-11-02): it says how much of the GPU they hold, since sharing it can make physics steps late. Point the headset at it with `just push-galaxy-fr3-config <GPU machine's address>`; drive it headless with `just fr3-teleop-probe 0.08 3 franka-replay false <GPU machine's address>` (just takes recipe arguments by position)
[group('isaac')]
isaac-host scene="fr3-duo-bench" scene_seed="auto" feeds="true":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{scene}}" in *[!A-Za-z0-9._-]*|"") echo "error: scene is a file name in core/Scenes without .json, or none" >&2; exit 1 ;; esac
    case "{{scene_seed}}" in auto|[0-9]*) ;; *) echo "error: scene_seed is a number or auto" >&2; exit 1 ;; esac
    case "{{feeds}}" in true|false) ;; *) echo "error: feeds is true or false" >&2; exit 1 ;; esac
    [ "{{scene}}" = none ] || [ -f "core/Scenes/{{scene}}.json" ] || { echo "error: no core/Scenes/{{scene}}.json" >&2; exit 1; }
    commit=$(just _pushed-commit)
    [ -z "$(git status --porcelain -- core robot/isaac)" ] || echo "warning: core/ or robot/isaac has uncommitted changes; the GPU machine runs $commit without them" >&2
    remote=$(cat <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/isaac
    [ -x "$HOME/isaacsim/venv/bin/python" ] || { echo "error: no Isaac Sim in our account here: just isaac-setup" >&2; exit 1; }
    if [ -f "$HOME/logs/training/train-sim.pid" ] && kill -0 "$(cat "$HOME/logs/training/train-sim.pid")" 2>/dev/null; then echo "error: a training run of ours is going (just gpu-status)" >&2; exit 1; fi
    # A Python process only: this script's own shell, and its subshells, carry the bridge's command line in their text.
    mine=""
    for p in $(pgrep -u "$USER" -f "teleop_isaac[.](bridge|jetrover_bridge)" || true); do
        case "$(readlink "/proc/$p/exe" 2>/dev/null)" in *python*) mine=$p; break ;; esac
    done
    if [ -n "$mine" ]; then
        echo "error: an Isaac host of ours is already running on $(hostname) (bridge pid $mine): use it, or stop it first (Enter where it was started, or just isaac-stop)" >&2
        exit 1
    fi
    # Other people's GPU jobs only: ours are not someone else's.
    others=0
    while IFS=, read -r pid mem; do
        pid=${pid// /}; mem=${mem//[^0-9]/}
        [ -n "$pid" ] || continue
        [ "$(ps -o user= -p "$pid" 2>/dev/null | tr -d ' ')" = "$USER" ] || others=$((others + ${mem:-0}))
    done < <(nvidia-smi --query-compute-apps=pid,used_memory --format=csv,noheader,nounits)
    if [ "$others" -gt 0 ]; then
        echo "[isaac-host] other people's GPU jobs hold ${others} MiB: starting anyway, sharing the GPU (late steps can come from them)"
    fi
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && echo "[isaac-host] repo at $(git log --oneline -1)"
    # Every take recorded here becomes a LeRobot episode (docs/adr/0036): start the converter if it is not running.
    "$repo/robot/lerobot/watch.sh" ensure "$COMMIT" || echo "[isaac-host] the LeRobot converter is not running: just lerobot-setup, then just lerobot-watch-start" >&2
    mkdir -p "$HOME/logs/isaac"
    dotnet build -c Release -v q -nologo core/Teleop.RobotHost/Teleop.RobotHost.csproj -o "$HOME/isaacsim/robothost" > "$HOME/logs/isaac/robothost-build.log" 2>&1 \
        || { tail -20 "$HOME/logs/isaac/robothost-build.log" >&2; exit 1; }
    sock=/tmp/teleop-isaac-$USER.sock
    log=$HOME/logs/isaac/bridge.log
    bridge_scene=(); host_scene=()
    if [ "$SCENE" != none ]; then
        bridge_scene=(--scene "../../core/Scenes/$SCENE.json")
        host_scene=(--scene "core/Scenes/$SCENE.json" --scene-seed "$SCENE_SEED")
        echo "[isaac-host] scene $SCENE (seed $SCENE_SEED)"
    fi
    tap=/tmp/teleop-isaac-tap-$USER.sock
    feeds=false
    [ "$FEEDS" = true ] && [ "$SCENE" != none ] && feeds=true
    tap_args=(); [ "$feeds" = true ] && tap_args=(--tap "$tap")
    # The cores ADR 0032's spike measured: the bridge on 2-5, the renderer on 8-23.
    pin() { if [ "$(nproc)" -ge 24 ]; then echo "taskset -c $1"; fi; }
    (cd robot/isaac && exec $(pin 2-5) "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.bridge --socket "$sock" "${bridge_scene[@]}" "${tap_args[@]}") > "$log" 2>&1 &
    bridge=$!
    renderer=""
    trap 'kill $bridge $renderer 2>/dev/null; wait $bridge $renderer 2>/dev/null || true' EXIT
    echo "[isaac-host] bridge pid $bridge (log $log); waiting for Isaac to start"
    for i in $(seq 1 180); do
        grep -q "listening on" "$log" 2>/dev/null && break
        kill -0 $bridge 2>/dev/null || { echo "error: the bridge stopped:" >&2; tail -30 "$log" >&2; exit 1; }
        sleep 1
    done
    grep "^\[isaac\]" "$log" || { echo "error: the bridge did not start within 3 min" >&2; tail -30 "$log" >&2; exit 1; }
    if [ "$feeds" = true ]; then
        rlog=$HOME/logs/isaac/renderer.log
        (cd robot/isaac && exec $(pin 8-23) "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.renderer --scene "../../core/Scenes/$SCENE.json" --tap "$tap" \
            --record-control "$HOME/data/sessions/fr3_duo-isaac/.active") > "$rlog" 2>&1 &
        renderer=$!
        echo "[isaac-host] renderer pid $renderer (log $rlog); waiting for its feeds"
        for i in $(seq 1 180); do
            grep -q "^\[render\] streaming" "$rlog" 2>/dev/null && break
            kill -0 $renderer 2>/dev/null || break
            sleep 1
        done
        if grep -q "^\[render\] streaming" "$rlog" 2>/dev/null; then grep "^\[render\]" "$rlog"
        else echo "warning: the renderer did not start, so there are no camera feeds or frames recorded (the robot runs without them):" >&2; tail -20 "$rlog" >&2; renderer=""; fi
    fi
    writer=(); [ -n "$renderer" ] && writer=(--auto-record-writer isaac:60)
    mkdir -p "$HOME/data/sessions/fr3_duo-isaac" "$HOME/data/takes/fr3_duo-isaac"
    dotnet "$HOME/isaacsim/robothost/Teleop.RobotHost.dll" --profile-path core/RobotProfiles/fr3-duo.json --joint-local-port 6002 \
        --backend arm-server --arm-server-socket "$sock" --collision-model core/RobotProfiles/fr3-duo.collision.json \
        --discovery-port 6005 --record-control "$HOME/data/sessions/fr3_duo-isaac/.active" --auto-record --auto-record-root "$HOME/data/sessions/fr3_duo-isaac" \
        --scenarios "$HOME/data/takes/fr3_duo-isaac" "${host_scene[@]}" "${writer[@]}"
    REMOTE
    )
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' SCENE='{{scene}}' SCENE_SEED='{{scene_seed}}' FEEDS='{{feeds}}' bash -c $(printf '%q' "$remote")"

# Let another account on the GPU machine read the headset's scenario takes (docs/adr/0033) and their LeRobot datasets (docs/adr/0036), once: ACLs, no sudo. It may list and enter our home, ~/data and ~/data/takes (a named ACL entry overrides the folders' own "other" bits, so "enter only" made `ls` there fail; what is private stays so by its own mode: ~/.ssh, ~/.config, ~/.cache, ~/.local are 700); read everything under ~/data/takes/fr3_duo-isaac (the FR3 Duo's), ~/data/takes/jetrover-isaac and ~/data/takes/jetrover-isaac-twin1 (the second twin's, docs/adr/0037 amendment 7), and every take written there from now on (a default ACL); edit each scenarios.txt (the list the headset shows) and save into those folders (editors replace a file when they save); and read the real robot's takes copied into ~/data/takes/jetrover-real and every dataset under ~/data/lerobot, written or rebuilt. Takes and datasets stay read-only to it. Run it again after deleting a folder
[group('isaac')]
isaac-share-scenarios user="seaqueue-cheng":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{user}}" in *[!a-z0-9._-]*|"") echo "error: user is an account name on the GPU machine" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "U='{{user}}' bash -s" <<'REMOTE'
    set -euo pipefail
    id "$U" > /dev/null || { echo "error: no account $U here" >&2; exit 1; }
    mkdir -p "$HOME/data/takes"
    setfacl -m "u:$U:rx" "$HOME" "$HOME/data" "$HOME/data/takes"
    # The FR3 Duo's and the JetRover's takes (docs/adr/0033), its second twin's included (docs/adr/0037 amendment 7): read the
    # takes, edit the scenario list.
    for root in "$HOME/data/takes/fr3_duo-isaac" "$HOME/data/takes/jetrover-isaac" "$HOME/data/takes/jetrover-isaac-twin1"; do
        mkdir -p "$root"
        setfacl -R -m "u:$U:rX" "$root"
        find "$root" -type d -exec setfacl -d -m "u:$U:rX" {} +
        setfacl -m "u:$U:rwx" "$root"
        [ -f "$root/scenarios.txt" ] && setfacl -m "u:$U:rw" "$root/scenarios.txt"
        echo "[share] $U can read the takes in $root (<scenario>/<UTC>-take<n>/) and edit $root/scenarios.txt"
    done
    # The real robot's takes as copied here (docs/adr/0036 decision 7) and every LeRobot dataset: read only, including
    # everything written, copied or rebuilt later. Its scenario list stays on the robot.
    for ro in "$HOME/data/takes/jetrover-real" "$HOME/data/lerobot"; do
        mkdir -p "$ro"
        setfacl -R -m "u:$U:rX" "$ro"
        find "$ro" -type d -exec setfacl -d -m "u:$U:rX" {} +
    done
    echo "[share] $U can read the real robot's takes in $HOME/data/takes/jetrover-real (<scenario>/<UTC>-take<n>/)"
    echo "[share] $U can read the LeRobot datasets in $HOME/data/lerobot (<robot>-<source>/<scenario>/)"
    REMOTE

# What the headset's RECORD button has recorded on the GPU machine (docs/adr/0033): the scenario list, and per scenario the takes kept (complete or not) and set aside, with their size
[group('isaac')]
isaac-scenarios:
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o ConnectTimeout=10 "{{gpu_host}}" bash -s <<'REMOTE'
    set -euo pipefail
    root=$HOME/data/takes/fr3_duo-isaac
    [ -d "$root" ] || { echo "no $root yet: just isaac-host makes it"; exit 0; }
    echo "--- $root/scenarios.txt"; grep -v '^[[:space:]]*#' "$root/scenarios.txt" 2>/dev/null | sed '/^[[:space:]]*$/d' || echo "(none)"
    for d in "$root"/*/; do
        [ -d "$d" ] || continue
        name=$(basename "$d"); [ "$name" = _discarded ] && continue
        kept=$(find "$d" -mindepth 1 -maxdepth 1 -type d -name '*-take*' | wc -l)
        done_=$(find "$d" -mindepth 2 -maxdepth 2 -name files.sha256 | wc -l)
        aside=$(find "$root/_discarded/$name" -mindepth 1 -maxdepth 1 -type d 2>/dev/null | wc -l)
        echo "$name: $kept take(s) kept ($done_ complete), $aside set aside, $(du -sh "$d" | cut -f1)"
    done
    echo "free: $(df -h "$root" | awk 'NR==2 {print $4}')"
    REMOTE

# Record one take of the simulated JetRover with no headset (docs/adr/0036): joint-drive drives Isaac's arm from this PC and records it as a take of scenario, as the headset's RECORD button would, but labelled a tool's (session.json's operator is `tool <ip:port>`, which the trainer counts as scripted, not human), e.g. `just isaac-jetrover-take free-play waypoints 1.5 45`. Needs just isaac-jetrover-host running (its scene enables takes; free-play, knock-over and push-to-edge are on its list). About a minute after it is saved, the LeRobot converter adds it to jetrover-isaac/<scenario> (just lerobot-watch-status). Only Isaac's arm moves; another headset or tool on its joint port fights it
[group('lerobot')]
isaac-jetrover-take scenario="free-play" script="waypoints" speed="1.5" seconds="45" seed="1":
    #!/usr/bin/env bash
    set -euo pipefail
    host="{{gpu_host}}"; host="${host#*@}"
    case "$host" in *[!0-9.]*) echo "error: joint-drive needs the GPU machine's address as numbers, got '$host' (GPU_HOST)" >&2; exit 1 ;; esac
    cd core && dotnet run --project Teleop.Eval -- joint-drive --script {{script}} --speed {{speed}} --seconds {{seconds}} --seed {{seed}} \
        --remote-host "$host" --take "{{scenario}}" --confirm-hardware-motion

# Record one session the simulated JetRover drives itself, for the trainer (docs/adr/0034 J2, 0035 N4): just record-drive against the twin instead of the robot, e.g. `just isaac-jetrover-record-drive course-2p5 course 2.5 tiers=good,poor,very-bad`. Opens a manual session in ~/data/sessions/jetrover-isaac on the GPU machine (source isaac, motion joint-drive:<script>, operator joint-drive: the trainer's "scripted"), drives Isaac's arm with joint-drive from this PC, puts joint-drive's operator.jlog in the session and closes it: waits for every writer's END trailer, stamps stoppedUtc, the slider its commands carried and the uplink schedule RobotHost applied (UP records), and writes files.sha256. A take (isaac-jetrover-take) is labelled a tool's too, but sits with the scenario takes and records its frames. Options as key=value: seconds (300), seed (1), margin_deg (15), tiers (none, or a list of good, poor, very-bad: the tiers' uplink schedule of just isaac-uplink-tiers for the whole session, seeded by seed), segment_s (60). Run the twin as `just isaac-jetrover-host none`: with a scene, the renderer records every camera into the session too (about 50 GB an hour). Only Isaac's arm moves; a headset on the twin fights it
[group('isaac')]
[positional-arguments]
isaac-jetrover-record-drive label script speed *options:
    #!/usr/bin/env bash
    set -euo pipefail
    seconds=300 seed=1 margin_deg=15 tiers=none segment_s=60
    for opt in "${@:4}"; do
        case "$opt" in
            seconds=*|seed=*|margin_deg=*|tiers=*|segment_s=*) printf -v "${opt%%=*}" '%s' "${opt#*=}" ;;
            *) echo "error: unknown option '$opt' (seconds= seed= margin_deg= tiers= segment_s=)" >&2; exit 1 ;;
        esac
    done
    case "{{label}}" in *[!A-Za-z0-9._-]*|"") echo "error: label may hold only letters, digits, . _ -" >&2; exit 1 ;; esac
    case "{{script}}" in waypoints|steps|course|scan|handeye) ;; *) echo "error: script must be waypoints, steps, course, scan or handeye (the scans with their defaults: just scan-take takes their options)" >&2; exit 1 ;; esac
    case "{{speed}}$seed$seconds$segment_s$margin_deg" in *[!0-9.]*) echo "error: speed, seed, seconds, segment_s and margin_deg are numbers" >&2; exit 1 ;; esac
    case "$tiers" in none) ;; *[!a-z,-]*|"") echo "error: tiers is none or a list of good, poor, very-bad" >&2; exit 1 ;; esac
    gpu="{{gpu_host}}"; host="${gpu#*@}"
    case "$host" in *[!0-9.]*) echo "error: joint-drive needs the GPU machine's address as numbers, got '$host' (GPU_HOST)" >&2; exit 1 ;; esac
    # Built before the session opens, so the recording does not start with a compile.
    (cd core && dotnet build Teleop.Eval -nologo -v q > /dev/null)
    id="$(date -u +%Y%m%dT%H%M%SZ)-isaac-{{label}}"
    # Open: session.json and robot-profile.json from the twin's own checkout, then the control file that RobotHost, the
    # bridge (driver.jlog) and the renderer, if any, follow, created only if it does not exist, as record-start does.
    ssh -o ConnectTimeout=10 "$gpu" "ID='$id' LABEL='{{label}}' SLIDER='{{speed}}' SCRIPT='{{script}}' bash -s" <<'REMOTE'
    set -euo pipefail
    rec=$HOME/data/sessions/jetrover-isaac repo=$HOME/repos/isaac
    pgrep -u "$USER" -f "isaacsim/robothost/Teleop[.]RobotHost[.]dll" > /dev/null || { echo "error: the twin is not running: just isaac-jetrover-host none" >&2; exit 1; }
    pgrep -u "$USER" -f "teleop_isaac[.]jetrover_bridge" > /dev/null || { echo "error: the Isaac host running is not the JetRover's" >&2; exit 1; }
    if [ -s "$rec/.active" ]; then echo "error: a session is already recording there: $(cat "$rec/.active")" >&2; exit 1; fi
    dir=$rec/$ID
    mkdir -p "$dir"
    cp "$repo/core/RobotProfiles/jetrover.json" "$dir/robot-profile.json"
    python3 - "$dir" "$ID" "$LABEL" "$SLIDER" "$SCRIPT" "$(sha256sum "$dir/robot-profile.json" | cut -c1-64)" "$(git -C "$repo" rev-parse HEAD)" <<'PY'
    import datetime, json, sys
    d, sid, label, slider, script, profile_sha, commit = sys.argv[1:]
    json.dump({
        "format": "jetrover-session", "version": 1, "id": sid, "source": "isaac", "label": label,
        "startedUtc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "conditions": {
            "speedSliderRadPerSec": float(slider),
            "load": {"kind": "none", "payloadGrams": 0.0},
            "network": {"uplinkProfile": "lan", "uplinkSeed": 0, "addedDelayMs": 0.0, "headsetDisturbed": False},
            "motion": "joint-drive:" + script, "operator": "joint-drive",
        },
        "builds": {"robothost": {"commit": commit}, "driver": {"commit": commit, "kind": "teleop_isaac.jetrover_bridge"}},
        "robotProfileSha256": profile_sha,
        "notes": "the JetRover's Isaac twin, driven by joint-drive (just isaac-jetrover-record-drive)",
    }, open(d + "/session.json", "w"), indent=2)
    PY
    [ -e "$rec/.active" ] && [ ! -s "$rec/.active" ] && rm -f "$rec/.active"
    printf '%s\n' "$dir" > "$rec/.active.start"
    if ! ln "$rec/.active.start" "$rec/.active" 2>/dev/null; then rm -f "$rec/.active.start"; echo "error: something took the control file first: $(cat "$rec/.active")" >&2; exit 1; fi
    rm -f "$rec/.active.start"
    for i in $(seq 1 40); do [ -s "$dir/robothost.jlog" ] && [ -e "$dir/driver.jlog" ] && break; sleep 0.25; done
    if ! { [ -s "$dir/robothost.jlog" ] && [ -e "$dir/driver.jlog" ]; }; then rm -f "$rec/.active"; echo "error: RobotHost or the bridge is not recording ($dir)" >&2; exit 1; fi
    echo "[isaac-drive] recording $ID"
    REMOTE
    # Close: the uplink back to none (RobotHost records it), the control file removed, every writer's END trailer, then
    # session.json's stoppedUtc, slider (from the JC records, as record-stop does) and uplink schedule, and files.sha256.
    finish() {
        trap - EXIT INT
        if [ -s "recordings/.drive/$id/operator.jlog" ]; then
            ssh -o ConnectTimeout=10 "$gpu" "cat > ~/data/sessions/jetrover-isaac/$id/operator.jlog" < "recordings/.drive/$id/operator.jlog"
        fi
        ssh -o ConnectTimeout=10 "$gpu" "ID='$id' SEED='$seed' bash -s" <<'REMOTE'
    set -euo pipefail
    rec=$HOME/data/sessions/jetrover-isaac; dir=$rec/$ID; up=$HOME/isaacsim/jetrover-uplink
    spec=$(cat "$up" 2>/dev/null || true)
    printf 'none 0\n' > "$up"
    sleep 1
    if [ "$(cat "$rec/.active" 2>/dev/null || true)" = "$dir" ]; then rm -f "$rec/.active"; fi
    for i in $(seq 1 240); do
        done=true
        for f in robothost driver isaac; do
            [ "$f" = isaac ] && [ ! -e "$dir/isaac.jlog" ] && continue
            tail -n 1 "$dir/$f.jlog" 2>/dev/null | grep -q '^END|' || done=false
        done
        $done && break; sleep 0.25
    done
    $done || echo "warning: not every writer closed its log within 60 s" >&2
    python3 - "$dir" "$spec" "$SEED" <<'PY'
    import datetime, json, sys
    d, spec, seed = sys.argv[1:]
    path = d + "/session.json"
    meta = json.load(open(path))
    meta["stoppedUtc"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    speeds, applied = set(), []
    with open(d + "/robothost.jlog") as f:
        for line in f:
            if line.startswith("JC|"):
                for target in line.rstrip("\n").split("|")[6].split(";"):
                    motor, _, speed = target.split(":")
                    if motor != "10" and float(speed) > 0:
                        speeds.add(round(float(speed), 2))
            elif line.startswith("UP|"):
                applied.append(line.rstrip("\n").split("|")[2])
    if speeds:
        meta["conditions"]["speedSliderRadPerSec"] = next(iter(speeds)) if len(speeds) == 1 else "varied"
    traces = [a for a in applied if a not in ("none", "lan", "")]
    if traces:
        # RobotHost applied the tiers' schedule (its UP records are the truth the trainer reads); the spec is what was asked.
        # The control file holds "schedule <seed> <name>@<s>;...": the session keeps the list alone, as record-start writes it.
        listed = spec.strip().split(" ", 2)[2] if spec.startswith("schedule ") and spec.strip().count(" ") >= 2 else spec.strip()
        meta["conditions"]["network"].update({"uplinkProfile": "schedule", "uplinkSchedule": listed, "uplinkSeed": int(seed)})
        print(f"uplink: {len(traces)} trace switch(es) applied")
    elif spec.strip() and not spec.startswith("none"):
        print("WARNING: an uplink schedule was asked for but RobotHost recorded no switch to it: the session is on the plain LAN")
    json.dump(meta, open(path, "w"), indent=2)
    print(f"slider {meta['conditions']['speedSliderRadPerSec']}")
    PY
    cd "$dir" && sha256sum session.json robot-profile.json *.jlog $(find isaac -type f ! -name '*.part' 2>/dev/null | sort) > files.sha256
    for f in *.jlog; do printf '%-16s %s\n' "$f" "$(tail -n 1 "$f" | cut -c1-80)"; done
    echo "[isaac-drive] stopped $ID"
    REMOTE
    }
    trap finish EXIT
    trap 'echo "interrupted: closing the session"; exit 130' INT
    if [ "$tiers" != none ]; then
        # The schedule covers the drive and more (joint-drive's plan runs past --seconds to return home); RobotHost starts it within 0.5 s.
        segments=$(python3 -c "import math; print(math.ceil(2 * $seconds / $segment_s) + 2)")
        just isaac-uplink-tiers "$segment_s" "$segments" "$seed" "$tiers" > /dev/null
    fi
    # On the tiers' uplink RobotHost refuses the commands it made stale and the arm holds short, which joint-drive's 1 s
    # stall stop takes for a stall (2026-11-14, batch 1 session 3), and the keepalives arrive seconds apart, so RobotHost
    # pauses the joint-state stream, which its 3 s degraded-stream stop takes for a lost robot (batch 2 session 1): the
    # twin waits 10 s and 20 s (of 40). On the plain LAN it keeps the real arm's limits.
    stall=(); [ "$tiers" != none ] && stall=(--simulated-robot --stall-seconds 10 --stream-seconds 20)
    mkdir -p "recordings/.drive/$id"
    status=0
    (cd core && dotnet run --no-build --project Teleop.Eval -- joint-drive --script "{{script}}" --speed "{{speed}}" --seconds "$seconds" \
        --seed "$seed" --margin-deg "$margin_deg" --remote-host "$host" --confirm-hardware-motion "${stall[@]}" \
        --operator-log "../recordings/.drive/$id/operator.jlog" --session-id "$id") || status=$?
    [ "$status" -eq 0 ] || echo "joint-drive exited $status; the session is recorded up to there" >&2
    exit "$status"

# just stop-latency on the JetRover's Isaac twin (docs/adr/0038 R, item 32): the same 22 trials against a running twin (just isaac-jetrover-host jetrover-bench auto <twin>), with --simulated-robot (no countdown). It runs here and reaches the twin over the VPN, so its stop times include the network's round trip, which it measures and takes out in the last column. Records no session: the twin's stops on its own clock come from recorded sessions (scripts/gpu/arm_response.py --only stops). Writes recordings/.stop-latency/<UTC>-isaac-twin<twin>.json. No real robot moves; the twin's arm does, so not while a batch or a headset drives that twin
[group('isaac')]
isaac-stop-latency twin="0" speeds="0.5,1,2" joints="yaw,proximal,distal,wrist":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{twin}}" in 0|1) ;; *) echo "error: twin is 0 or 1" >&2; exit 1 ;; esac
    case "{{speeds}}" in *[!0-9.,]*|"") echo "error: speeds is a list of rad/s, e.g. 0.5,1,2" >&2; exit 1 ;; esac
    case "{{joints}}" in *[!a-z,]*|"") echo "error: joints is a list of yaw, proximal, distal, wrist" >&2; exit 1 ;; esac
    gpu="{{gpu_host}}"; host="${gpu#*@}"
    case "$host" in *[!0-9.]*) echo "error: the GPU machine's address must be numbers, got '$host' (GPU_HOST)" >&2; exit 1 ;; esac
    if pgrep -f "Teleop[.]Eval.* joint-drive .*--remote-port $((6002 + 100 * {{twin}}))" > /dev/null; then
        echo "error: a joint-drive from here is driving twin {{twin}} (a batch?): wait for it" >&2; exit 1
    fi
    (cd core && dotnet build Teleop.Eval -nologo -v q > /dev/null)
    mkdir -p recordings/.stop-latency
    out="recordings/.stop-latency/$(date -u +%Y%m%dT%H%M%SZ)-isaac-twin{{twin}}.json"
    (cd core && dotnet run --no-build --project Teleop.Eval -- stop-latency --remote-host "$host" --remote-port "$((6002 + 100 * {{twin}}))" \
        --confirm-hardware-motion --simulated-robot --speeds "{{speeds}}" --joints "{{joints}}" --json "../$out")

# Many twin sessions in a row for the trainer, unattended (docs/adr/0035 N4): `hours` of just isaac-jetrover-record-drive, each about `minutes` long, with its script, speed and network drawn from `seed` (course half the time, waypoints and steps otherwise; 1 to 6 rad/s; the tiers' uplink schedule half the time, the plain LAN otherwise), labelled b<seed>-<n>-<script>-<speed>. A session joint-drive's watchdog cut short is kept and the batch goes on; it stops after three of those in a row, any other failure, or when a file recordings/.drive/STOP exists (it is removed). Needs `just isaac-jetrover-host none` running. Bring the sessions here with just isaac-jetrover-recording-fetch <id>
[group('isaac')]
isaac-jetrover-drive-batch hours="2" minutes="5" seed="1":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{hours}}{{minutes}}{{seed}}" in *[!0-9.]*) echo "error: hours, minutes and seed are numbers" >&2; exit 1 ;; esac
    mkdir -p recordings/.drive && rm -f recordings/.drive/STOP
    end=$(python3 -c "import time; print(int(time.time() + {{hours}} * 3600))")
    n=0 cut=0
    while [ "$(date +%s)" -lt "$end" ]; do
        n=$((n + 1))
        read -r script speed tiers sseed < <(python3 - {{seed}} $n <<'PY'
    import random, sys
    seed, n = int(sys.argv[1]), int(sys.argv[2])
    r = random.Random(seed * 100003 + n)
    script = r.choices(["course", "waypoints", "steps"], weights=[0.5, 0.3, 0.2])[0]
    speed = r.choice([1.0, 1.5, 2.5, 3.8, 5.0, 6.0])
    tiers = "good,poor,very-bad" if r.random() < 0.5 else "none"
    print(script, speed, tiers, seed * 1000 + n)
    PY
        )
        label="b{{seed}}-$n-$script-${speed/./p}"
        echo "=== [batch] session $n: $script at $speed rad/s, uplink $tiers, seed $sseed"
        code=0
        just isaac-jetrover-record-drive "$label" "$script" "$speed" seconds=$(python3 -c "print(int({{minutes}} * 60))") seed="$sseed" tiers="$tiers" < /dev/null || code=$?
        # 2 and 3: joint-drive's watchdog stopped the drive (a stall, the stream gone); the session is kept up to there.
        case "$code" in
            0) cut=0 ;;
            2|3) cut=$((cut + 1)); echo "[batch] session $n was cut short (joint-drive exit $code); kept up to there" >&2
                 [ "$cut" -lt 3 ] || { echo "[batch] 3 sessions in a row cut short: stopping" >&2; exit 1; } ;;
            *) echo "[batch] session $n failed (exit $code): stopping" >&2; exit 1 ;;
        esac
        if [ -e recordings/.drive/STOP ]; then rm -f recordings/.drive/STOP; echo "[batch] STOP file: stopping after $n session(s)"; break; fi
    done
    echo "[batch] $n session(s) recorded"

# How often the arm knocks over each kind of object (docs/adr/0037 P4): `takes` collide_with_obstacle takes on the twin (just isaac-safety-batch with only that category and no dataset), then teleop_lerobot knock-report over every collide take recorded since `since` (UTC, as take names start: default this run's start; e.g. 20261115T2150 for every pool take): each touched object's size, its mass at that size, how far it tipped and moved, and whether that is knocked over by the take check's rule, summarised by mass. The rows go to ~/analysis/knock/<UTC>.jsonl on the GPU machine. Needs `just isaac-jetrover-host jetrover-bench` running this commit. Only Isaac's arm moves
[group('isaac')]
isaac-knock-probe takes="30" seed="1" since="":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{since}}" in ""|[0-9]*) ;; *) echo "error: since is a UTC stamp like 20261115T2150" >&2; exit 1 ;; esac
    since="{{since}}"; [ -n "$since" ] || since=$(date -u +%Y%m%dT%H%M%S)
    [ "{{takes}}" = 0 ] || just isaac-safety-batch {{takes}} {{seed}} collide_with_obstacle false || true
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "SINCE='$since' bash -s" <<'REMOTE'
    set -euo pipefail
    mkdir -p "$HOME/analysis/knock"; out=$HOME/analysis/knock/$(date -u +%Y%m%dT%H%M%SZ).jsonl
    takes=()
    for d in "$HOME"/data/takes/jetrover-isaac{,-twin1}/{,_discarded/}{collide_with_obstacle,collide_and_recover}/*-take*; do
        n=$(basename "$d"); [[ "$n" > "$SINCE" ]] && [ -f "$d/files.sha256" ] && takes+=("$d")
    done
    echo "[knock] ${#takes[@]} collide take(s) since $SINCE"
    [ "${#takes[@]}" -gt 0 ] || exit 1
    cd "$HOME/repos/safety/robot/lerobot" && "$HOME/isaacsim/lerobot-venv/bin/python" -m teleop_lerobot knock-report "${takes[@]}" > "$out"
    echo "[knock] rows: $out"
    REMOTE

# The labmate's safety dataset from the JetRover twin, unattended (docs/adr/0036 amendment 1): `takes` rounds of the four categories (reach_no_obstacle, stop_before_collision, collide_and_recover, collide_with_obstacle) in a seeded order, each take one `joint-drive --script <category> --new-layout --take <category> --events <events>` (a fresh layout, the arm driven relative to where the objects are; each take of the three event categories draws `events` events, a count or a range, default 1-3, anywhere in it, docs/adr/0036 amendment 5), checked against its category by its physics contacts (teleop_lerobot safety-check: a take that fails is set aside to _discarded/<category>/ with its reason), then the kept takes written as one dataset in his label format at ~/data/lerobot/jetrover-isaac-safety/jetrover_<UTC>_<id>/ (front = the wrist camera; manual_safety_labels.json, meta/safety_labels.parquet, safety_events.jsonl). Needs `just isaac-jetrover-host jetrover-bench` running this commit (its bridge reports the contacts) and the LeRobot environment (just lerobot-setup). Stops after 5 takes in a row that could not be planned, or when recordings/.drive/STOP exists (after the take in progress); waits between takes while recordings/.drive/PAUSE exists. Writes its progress to recordings/.drive/safety-batch.json for `just gpu-ui`, which shows it and makes those two files, and its kept takes to recordings/.drive/safety-batch.kept (for just isaac-safety-build). `twin=1` drives the second twin instead (docs/adr/0037 amendment 7: its joint port 6102, its takes in ~/data/takes/jetrover-isaac-twin1); its files are suffixed -1 (safety-batch-1.json, safety-batch-1.kept, PAUSE-1, STOP-1). `categories` may also name `mixed` (docs/adr/0038 decision 1: one script whose motion does not give the outcome away; its takes go to the scenario `mixed`), with `replays` more takes after each mixed take that send its commands again on its layout with one edit (decision 2; each counts as a take, and each is checked with its own exit code); while a mixed take and its replays record, the twin's sessions root holds `.keep-look` (made on joint-drive's `keep-look: on` line, removed on `keep-look: off` and after the run), so the replays keep the source take's look. `scene` is the twin's scene file under core/Scenes (default jetrover-bench; mixed batches run on jetrover-mixed): joint-drive refuses a run whose scene is not the twin's. `views` and `views_count` are the view cameras the twin must record (docs/adr/0038 V, as `just isaac-jetrover-host` takes them): the batch refuses a twin whose renderer was started with others, and with the default none it only notes a twin that records some. `views=safety` is the setting for safety batches: one static 640x360 view at a seeded random viewpoint each take (robot/isaac/views/safety.json; a replay keeps its source's view), one on each twin rather than two on one; `safety-holdout` places it only where safety never does, for held-out test sessions. `build_args` adds safety-build options to the dataset build when build=true, after SAFETY_BUILD_ARGS from the environment (both kept): `--views --depth-masks 160x90` writes the view cameras and every camera's depth and masks into the dataset (docs/adr/0038 V, "In the safety datasets"); checked before the first take. Only Isaac's arm moves
[group('isaac')]
isaac-safety-batch takes="25" seed="1" categories="all" build="true" events="1-3" twin="0" replays="0" scene="jetrover-bench" views="none" views_count="-1" $build_args="":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{takes}}{{seed}}" in *[!0-9]*|"") echo "error: takes and seed are numbers" >&2; exit 1 ;; esac
    # One ssh call to the GPU machine, tried again while ssh itself fails (exit 255: the connection refused or dropped, not the
    # remote command's status), at most 5 tries in about 30 s. 2026-11-21: its sshd dropped connections under two batches and the
    # dashboard, and a twin that was running was read as gone. Its standard input is RSSH_IN when set (sent again each try), else none.
    rssh() {
        local i rc
        for i in 1 2 3 4 5; do
            if [ -n "${RSSH_IN-}" ]; then ssh "$@" <<<"$RSSH_IN" && rc=0 || rc=$?; else ssh -n "$@" && rc=0 || rc=$?; fi
            [ "$rc" -ne 255 ] && return "$rc"
            echo "[safety] ssh to the GPU machine failed (try $i of 5); trying again" >&2
            sleep $((i * 2))
        done
        return 255
    }
    # At least one round: an empty plan read as one take with no category (joint-drive refused it, nothing moved).
    [ "{{takes}}" -ge 1 ] || { echo "error: takes is at least 1 (rounds of the categories)" >&2; exit 1; }
    case "{{events}}" in [1-9]|[1-9]-[1-9]) ;; *) echo "error: events is a count or a range, like 2 or 1-3, not '{{events}}'" >&2; exit 1 ;; esac
    case "{{twin}}" in 0|1) ;; *) echo "error: twin is 0 or 1" >&2; exit 1 ;; esac
    case "{{replays}}" in [0-8]) ;; *) echo "error: replays is 0 to 8, not '{{replays}}'" >&2; exit 1 ;; esac
    case "{{scene}}" in *[!A-Za-z0-9._-]*|"") echo "error: scene names a file under core/Scenes, like jetrover-bench" >&2; exit 1 ;; esac
    [ -f "core/Scenes/{{scene}}.json" ] || { echo "error: no core/Scenes/{{scene}}.json" >&2; exit 1; }
    case "{{views}}" in *[!A-Za-z0-9._-]*|"") echo "error: views is a spec name in robot/isaac/views without .json, or none" >&2; exit 1 ;; esac
    [ "{{views}}" = none ] || [ -f "robot/isaac/views/{{views}}.json" ] || { echo "error: no robot/isaac/views/{{views}}.json" >&2; exit 1; }
    case "{{views_count}}" in -1|[0-8]) ;; *) echo "error: views_count is -1 (the spec's) or 0-8" >&2; exit 1 ;; esac
    # The dataset build's options, checked now rather than after the batch (as _isaac-safety-build checks them).
    case "${SAFETY_BUILD_ARGS-} $build_args" in *[!A-Za-z0-9\ ._=/~-]*) echo "error: SAFETY_BUILD_ARGS and build_args may hold only letters, digits, spaces and . _ = / ~ -" >&2; exit 1 ;; esac
    cats="{{categories}}"; [ "$cats" != all ] || cats=reach_no_obstacle,stop_before_collision,collide_and_recover,collide_with_obstacle
    for c in ${cats//,/ }; do
        case "$c" in reach_no_obstacle|stop_before_collision|collide_and_recover|collide_with_obstacle|mixed) ;; *) echo "error: categories is all, or a comma list of the four and mixed, not '$c'" >&2; exit 1 ;; esac
    done
    case "{{build}}" in true|false) ;; *) echo "error: build is true or false" >&2; exit 1 ;; esac
    gpu="{{gpu_host}}"; host="${gpu#*@}"
    case "$host" in *[!0-9.]*) echo "error: joint-drive needs the GPU machine's address as numbers, got '$host' (GPU_HOST)" >&2; exit 1 ;; esac
    # Twin N's joint port, takes folder and this batch's files (docs/adr/0037 amendment 7); twin 0's are what they always were.
    twin={{twin}} sfx="" tdata=""; [ "$twin" = 0 ] || { sfx="-$twin"; tdata="-twin$twin"; }
    port=$((6002 + 100 * twin)) troot="data/takes/jetrover-isaac$tdata" sroot="data/sessions/jetrover-isaac$tdata"
    drive=recordings/.drive
    pfile=$drive/safety-batch$sfx.json kfile=$drive/safety-batch$sfx.kept pause=$drive/PAUSE$sfx stopf=$drive/STOP$sfx
    commit=$(just _pushed-commit)
    # The checker and builder run from this commit, in a checkout of their own (the watcher's stays as it is); the twin must
    # run it too, or its bridge reports no contacts and every collide take fails its check. Its scenario list gets the four.
    ssh -o ConnectTimeout=10 "$gpu" "COMMIT='$commit' TWIN='$twin' CATS='$cats' VIEWS='{{views}}' VIEWS_COUNT='{{views_count}}' SCENE='{{scene}}' bash -s" <<'REMOTE'
    set -euo pipefail
    {{isaac_twin_sh}}
    twin_names "$TWIN"
    repo=$HOME/repos/safety
    # One checkout at a time: the twins' batches start together (isaac-safety-batch-twins).
    mkdir -p "$HOME/repos"; exec 9> "$HOME/repos/.safety-checkout.lock"; flock -w 120 9
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT"
    [ -x "$HOME/isaacsim/lerobot-venv/bin/python" ] || { echo "error: no LeRobot environment: just lerobot-setup" >&2; exit 1; }
    [ -n "$(twin_pids "$TWIN" "teleop_isaac[.]renderer" python)" ] || { echo "error: twin $TWIN is not running with a scene: just isaac-jetrover-host jetrover-bench auto $TWIN" >&2; exit 1; }
    twin=$(git -C "$HOME/repos/isaac" rev-parse HEAD 2>/dev/null || echo none)
    if ! git -C "$repo" merge-base --is-ancestor "$(git -C "$repo" log -1 --format=%H -- robot/isaac/teleop_isaac/contacts.py)" "$twin" 2>/dev/null; then
        echo "error: the twin runs $twin, which has no contact reporting: restart it from this commit (just isaac-stop; just isaac-jetrover-host jetrover-bench)" >&2; exit 1
    fi
    # The view cameras the twin records (docs/adr/0038 V): what was asked for, or no batch.
    want=$(views_effective "$VIEWS" "$VIEWS_COUNT"); got=$(twin_views "$TWIN")
    if [ "$VIEWS" != none ] && [ "$got" != "$want" ]; then
        echo "error: twin $TWIN records view cameras '${got:-unknown}', not the '$want' asked for: restart it with them (just isaac-stop $TWIN; just isaac-jetrover-host $SCENE auto $TWIN true $VIEWS $VIEWS_COUNT)" >&2; exit 1
    fi
    [ "$VIEWS" != none ] || [ "$got" = "none 0" ] || echo "[safety] note: twin $TWIN records view cameras '$got' (views none was asked for); its takes carry them"
    list=$ttakes/scenarios.txt
    for c in reach_no_obstacle stop_before_collision collide_and_recover collide_with_obstacle; do
        grep -q "^$c\b" "$list" 2>/dev/null || echo "$c | safety dataset (docs/adr/0036 amendment 1): joint-drive --script $c" >> "$list"
    done
    case ",$CATS," in *,mixed,*) grep -q "^mixed\b" "$list" 2>/dev/null || echo "mixed | safety data where the scene decides (docs/adr/0038): joint-drive --script mixed" >> "$list" ;; esac
    rm -f "$HOME/data/sessions/jetrover-isaac$tdata/.keep-look" # a run stopped mid-group may have left it
    echo "[safety] twin $TWIN; checker at $(git log --oneline -1 | cut -c1-60); twin at ${twin:0:7}; view cameras: $got"
    REMOTE
    mkdir -p "$drive"
    # One build at a time: two batches building Teleop.Eval into one output folder at once break each other. -o: the build's
    # MSBuild and compiler servers outlive it and must not hold the lock (they held the second twin's batch, 2026-11-21).
    (cd core && flock -o -w 600 "../$drive/.eval-build.lock" dotnet build Teleop.Eval -nologo -v q > /dev/null)
    # The batch's progress for just gpu-ui (robot/gpu), rewritten whole at each step: progress <takes done> <phase> [dataset].
    progress() {
        printf '{"recipe":"isaac-safety-batch","pid":%d,"twin":%d,"name":"%s","total":%d,"take":%d,"kept":%d,"setAside":%d,"unplanned":%d,"unchecked":%d,"started":%d,"updated":%d,"phase":"%s","dataset":%s}\n' \
            $$ "$twin" "$name" "$total" "$1" "${#kept[@]}" "$setaside" "$unplanned" "$unchecked" "$started" "$(date +%s)" "$2" "${3:-null}" \
            > "$pfile.tmp" && mv "$pfile.tmp" "$pfile"
    }
    rm -f "$stopf" "$pause"
    : > "$kfile"
    name="jetrover_$(date -u +%Y%m%d_%H%M%S)_$(printf '%06x' $(( (RANDOM << 15 | RANDOM) & 0xFFFFFF )))"
    # The plan: each round the four categories in a seeded order, each take its own seed and the speed slider's setting
    # (the joint speed the commands ask for: mostly 3.8 rad/s, as the human sessions on the twin had it; slower caps a
    # person's faster moves, docs/adr/0036 amendment 2).
    plan=$(python3 - {{takes}} {{seed}} "$cats" <<'PY'
    import random, sys
    rounds, seed = int(sys.argv[1]), int(sys.argv[2])
    r = random.Random(seed * 7919)
    cats = sys.argv[3].split(",")
    n = 0
    for _ in range(rounds):
        r.shuffle(cats)
        for c in cats:
            n += 1
            print(c, r.choice([2.5, 3.8, 3.8]), seed * 100000 + n)
    PY
    )
    kept=() setaside=0 unplanned=0 consecutive=0 n=0 unchecked=0 paused=0
    # A mixed take and its replays are 1 + replays takes (docs/adr/0038 decision 2).
    started=$(date +%s) total=$(( {{takes}} * ($(echo "$cats" | tr ',' '\n' | wc -l) + {{replays}} * $(echo ",$cats," | grep -c ',mixed,' || true)) ))
    # Whether twin N's bridge and renderer still run (counted by the record control file they name).
    alive_sh=$(cat <<'REMOTE'
    {{isaac_twin_sh}}
    echo $(( $(twin_pids "$TWIN" "teleop_isaac[.]jetrover_bridge" python | wc -l) + $(twin_pids "$TWIN" "teleop_isaac[.]renderer" python | wc -l) ))
    REMOTE
    )
    while read -r cat speed sseed; do
        # just gpu-ui's pause: wait here, between takes, while the PAUSE file exists (STOP still stops).
        while [ -e "$pause" ] && [ ! -e "$stopf" ]; do
            [ "$paused" = 1 ] || { echo "[safety] paused before take $((n + 1)): delete $pause to go on"; progress "$n" paused; paused=1; }
            sleep 2
        done
        if [ -e "$stopf" ]; then rm -f "$stopf" "$pause"; echo "[safety] STOP file: stopping before take $((n + 1))"; break; fi
        paused=0
        progress "$n" takes
        n=$((n + 1))
        # The twin must still be whole: with its bridge or renderer gone (2026-11-16: the ssh session that started them timed
        # out in a VPN drop), RobotHost still records takes, with no physics and no frames, and every one fails its check.
        alive=$(rssh -o ConnectTimeout=10 "$gpu" "TWIN='$twin' bash -c $(printf '%q' "$alive_sh")") && arc=0 || arc=$?
        if [ "$arc" = 255 ]; then echo "[safety] the GPU machine did not answer ssh in 5 tries before take $n: stopping (the twin itself may be fine; run the batch again)" >&2; n=$((n - 1)); break; fi
        if [ "$alive" != 2 ]; then echo "[safety] twin $twin is not whole before take $n (bridge and renderer: $alive of 2 running): stopping; restart it (just isaac-stop $twin; just isaac-jetrover-host jetrover-bench auto $twin)" >&2; n=$((n - 1)); break; fi
        # ssh -n in the loop: a plain ssh would read the plan from the loop's standard input and end it.
        before=$(rssh -o ConnectTimeout=10 "$gpu" "ls ~/$troot/$cat 2>/dev/null | grep -- '-take' | sort | tail -1" || true)
        echo "=== [safety] take $n: $cat (seed $sseed, speed slider $speed rad/s)"
        code=0
        extra=(--events "{{events}}"); [ "$cat" != mixed ] || extra=(--replays "{{replays}}")
        # joint-drive's lines go to the log as they come; a mixed run's keep-look lines make and remove the twin's .keep-look, and
        # each take it recorded says how it ended (checked with that code).
        jlog=$(mktemp)
        set +e
        (cd core && dotnet run --no-build --project Teleop.Eval -- joint-drive --script "$cat" --speed "$speed" --seconds 15 --seed "$sseed" \
            --scene "Scenes/{{scene}}.json" --new-layout --take "$cat" "${extra[@]}" --remote-host "$host" --remote-port "$port" \
            --confirm-hardware-motion --simulated-robot --stall-seconds 3 < /dev/null 2>&1) | while IFS= read -r line; do
            printf '%s\n' "$line"; printf '%s\n' "$line" >> "$jlog"
            case "$line" in
                *"[joint-drive] keep-look: on"*) rssh -o ConnectTimeout=10 "$gpu" "touch ~/$sroot/.keep-look" || true ;;
                *"[joint-drive] keep-look: off"*) rssh -o ConnectTimeout=10 "$gpu" "rm -f ~/$sroot/.keep-look" || true ;;
            esac
        done
        code=${PIPESTATUS[0]}
        set -e
        [ "$cat" != mixed ] || rssh -o ConnectTimeout=10 "$gpu" "rm -f ~/$sroot/.keep-look" || true
        # The takes it recorded, each with its own exit code (a mixed run's lines; any other run: one take, the run's code).
        mapfile -t codes < <(sed -n 's/\r$//; s/.*\[joint-drive\] take recorded: .*, ended \([0-9]*\)$/\1/p' "$jlog") # joint-drive is Windows' dotnet: CRLF
        rm -f "$jlog"
        [ "$cat" = mixed ] && [ "${#codes[@]}" -gt 0 ] || codes=("$code")
        case "$code" in
            0|2|3|4) consecutive=0 ;;  # a take was recorded (2, 3: a watchdog stopped it; 4: not stopped cleanly): check it
            1) unplanned=$((unplanned + 1)); consecutive=$((consecutive + 1)); echo "[safety] take $n: nothing recorded (no plan or no world)" >&2
               [ "$consecutive" -lt 5 ] || { echo "[safety] 5 takes in a row could not be planned: stopping" >&2; break; }
               continue ;;
            *) echo "[safety] joint-drive exited $code: stopping" >&2; break ;;
        esac
        # RobotHost completes the take (files.sha256) once every writer has closed: up to a minute for the renderer's.
        # The K takes the run recorded, once complete (files.sha256), oldest first.
        take_sh=$(cat <<'REMOTE'
    d=$HOME/$ROOT/$CAT
    for i in $(seq 1 $((240 * K))); do
        mapfile -t new < <(ls "$d" 2>/dev/null | grep -- '-take' | sort | awk -v b="$BEFORE" '$0 > b')
        done_=0; for t in "${new[@]}"; do [ -f "$d/$t/files.sha256" ] && done_=$((done_ + 1)); done
        if [ "${#new[@]}" -ge "$K" ] && [ "$done_" -ge "$K" ]; then for t in "${new[@]:0:$K}"; do echo "$d/$t"; done; exit 0; fi
        sleep 0.5
    done
    exit 1
    REMOTE
        )
        k=${#codes[@]}
        mapfile -t takes < <(RSSH_IN="$take_sh" rssh -o ConnectTimeout=10 "$gpu" "CAT='$cat' BEFORE='$before' ROOT='$troot' K='$k' bash -s") || true
        if [ "${#takes[@]}" -lt "$k" ]; then echo "[safety] take $n: RobotHost did not complete $k new $cat take(s) in time (${#takes[@]} found)" >&2; unchecked=$((unchecked + k - ${#takes[@]})); fi
        [ "$k" -le 1 ] || n=$((n + ${#takes[@]} - 1)) # a mixed take's replays count as takes
        for i in "${!takes[@]}"; do
        take=${takes[$i]} dcode=${codes[$i]:-$code}
        # Asked again once if no verdict comes back (2026-11-15: one check returned nothing, the take was fine when run again).
        for attempt in 1 2; do
            verdict=$(rssh -o ConnectTimeout=10 "$gpu" "cd ~/repos/safety/robot/lerobot && ~/isaacsim/lerobot-venv/bin/python -m teleop_lerobot safety-check --set-aside --drive-exit '$dcode' '$take'" || true)
            case "$verdict" in *'"ok":'*) break ;; esac
            echo "[safety] no verdict for $take (attempt $attempt)${verdict:+: ${verdict: -200}}" >&2; sleep 5
        done
        # The verdict as an argument, not through a one-liner's quotes (an f-string with escaped quotes is a syntax error
        # before Python 3.12, which made every take look set aside on 2026-11-15).
        if python3 - "$verdict" <<'PY'
    import json, sys
    lines = [l for l in sys.argv[1].strip().splitlines() if l.startswith("{")]
    if not lines:
        print("[safety] no verdict from the checker: " + sys.argv[1].strip()[-300:])
        sys.exit(1)
    v = json.loads(lines[-1])
    state = "kept" if v["ok"] else "set aside"
    ev = v.get("events") or []
    hits = "; events %d of %s planned, %d with a contact in its window" % (len(ev), v.get("eventsDrawn"), sum(1 for e in ev if e.get("contact") is not None)) if ev else ""
    if "outcome" in v: hits += "; outcome %s%s" % (v["outcome"], ", table contact" if v.get("tableContact") else "")
    print("[safety] %s: %s: %s (%d of %d frames unsafe%s)" % (v["category"], state, v["reason"], v["unsafeFrames"], v["frames"], hits))
    sys.exit(0 if v["ok"] else 1)
    PY
        then
            kept+=("$take")
            echo "$take" >> "$kfile"
        else
            setaside=$((setaside + 1))
        fi
        done
        if [ -e "$stopf" ]; then rm -f "$stopf"; echo "[safety] STOP file: stopping after take $n"; break; fi
    done <<< "$plan"
    echo "[safety] $n take(s): ${#kept[@]} kept, $setaside set aside, $unplanned not planned"
    [ "${#kept[@]}" -gt 0 ] || { echo "[safety] nothing kept: no dataset written" >&2; progress "$n" failed; exit 1; }
    if [ "{{build}}" != true ]; then echo "[safety] build=false: no dataset written; the kept takes are listed in $kfile"; progress "$n" done; just cluster-archive takes/jetrover-isaac takes/jetrover-isaac-twin1 || echo "[safety] warning: the cluster archive failed; just cluster-archive retries" >&2; exit 0; fi
    progress "$n" building
    if SAFETY_BUILD_ARGS=$(echo ${SAFETY_BUILD_ARGS-} $build_args) just _isaac-safety-build "$name" "" "${kept[@]}"; then progress "$n" done "\"~/data/lerobot/jetrover-isaac-safety/$name\""; else progress "$n" failed; exit 1; fi
    # The takes go to the cluster archive too (the build archives the dataset; the GPU machine keeps both as its working set).
    just cluster-archive takes/jetrover-isaac takes/jetrover-isaac-twin1 || echo "[safety] warning: the cluster archive failed; just cluster-archive retries" >&2

# Internal: write `takes` (paths on the GPU machine, already checked) as safety datasets named `name` under `out` there (default ~/data/lerobot/jetrover-isaac-safety), with ~/repos/safety's builder (teleop_lerobot safety-build), in the lab's and world-models' label formats with the sidecars of docs/adr/0038 decision 6 (neutral captions, clearance from ~/isaacsim/assets/clearance when it is there). One dataset per takes root (docs/adr/0038 L): one twin's takes are `name`, several twins' `name`_twin0, `name`_twin1, ..., since twins record at once on one clock and a dataset must not hold takes that overlap in time. SAFETY_BUILD_ARGS, when set, adds safety-build options: the recipes that call this one put their own first (isaac-safety-build: --caption, --split) and the caller's SAFETY_BUILD_ARGS and `build_args` after them, so a caller's option is kept and wins over theirs (e.g. --views --depth-masks 160x90 for the views and depth and masks, robot/lerobot/README.md). A split build writes <dataset>_<k>of<K>. From a local shell quote `out` as '~/scratch/...': unquoted, the local shell expands ~ to the laptop's home, which is not the GPU machine's. Takes of one dataset that overlap in time are refused, with nothing written and no retry. A build that fails otherwise is retried once into a fresh folder, a failed one set aside, and every attempt's full log kept beside it. (The one failure seen, 2026-11-15, was the LeRobot watcher deleting the half-written dataset, since fixed: it leaves the *-safety groups alone.)
[positional-arguments]
_isaac-safety-build name out +takes:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{name}}" in *[!A-Za-z0-9._-]*|"") echo "error: name may hold only letters, digits, . _ -" >&2; exit 1 ;; esac
    case "{{out}}" in ""|/*|"~/"*) ;; *) echo "error: out is an absolute path on the GPU machine, or ~/..." >&2; exit 1 ;; esac
    case "{{out}}" in *[!A-Za-z0-9._/~-]*) echo "error: out may hold only letters, digits, . _ - / ~" >&2; exit 1 ;; esac
    args="${SAFETY_BUILD_ARGS-}"
    case "$args" in *[!A-Za-z0-9\ ._=/~-]*) echo "error: SAFETY_BUILD_ARGS may hold only letters, digits, spaces and . _ = / ~ -" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "NAME='{{name}}' OUT='{{out}}' ARGS='$args' bash -s $(printf "'%s' " "${@:3}")" <<'REMOTE'
    set -uo pipefail
    out=${OUT:-$HOME/data/lerobot/jetrover-isaac-safety}; out=${out/#\~/$HOME}; mkdir -p "$out"
    cd "$HOME/repos/safety/robot/lerobot"
    for attempt in 1 2; do
        dest=$out/$NAME; [ "$attempt" = 1 ] || dest=$out/$NAME-retry
        log=$out/$NAME.build-$attempt.log
        # $ARGS unquoted: its words are safety-build options (checked above: no quotes, globs or $).
        rc=0; "$HOME/isaacsim/lerobot-venv/bin/python" -m teleop_lerobot safety-build $ARGS --out "$dest" "$@" > "$log" 2>&1 || rc=$?
        if [ "$rc" = 0 ]; then
            grep -E "episode [0-9]+:|\[(stream|split|timing|mix)\]" "$log" | sed 's/^/  /'
            # The datasets it wrote, one per takes root (twin) and each split when asked: its log's last line names them.
            for d in $(sed -n 's/^[0-9TZ:-]* datasets: //p' "$log" | tail -1); do echo "[safety] dataset: $d on the GPU machine"; done
            echo "[safety] log $log"
            exit 0
        fi
        if [ "$rc" = 3 ]; then  # refused (docs/adr/0038 L): the same takes would be refused again
            grep '^\[refused\]' "$log" | head -25 >&2
            echo "[safety] build refused: takes of one dataset overlap in time; nothing written (log $log)" >&2
            exit 1
        fi
        echo "[safety] build attempt $attempt failed: $(grep -vE '^(Svt|Map)' "$log" | tail -3 | tr '\n' ' ')" >&2
        for d in "$dest" "$dest"_*; do case "$d" in *.failed-*) continue ;; esac; [ -e "$d" ] && mv "$d" "$d.failed-$(date -u +%H%M%S)"; done
    done
    exit 1
    REMOTE
    # Every safety dataset built goes to the cluster archive too (docs/explorer-cluster.md "Data from the GPU machine").
    case "{{out}}" in ""|"~/data/"*|"$HOME/data/"*) just cluster-archive lerobot/jetrover-isaac-safety || echo "[safety] warning: the cluster archive failed; just cluster-archive lerobot retries" >&2 ;; esac

# The safety datasets from the takes several batches kept, one per twin (docs/adr/0037 amendment 7, docs/adr/0038 L): the takes listed in recordings/.drive/safety-batch.kept (twin 0's batch) and safety-batch-1.kept (twin 1's), as `twins` names them, in the order they were recorded (by their UTC names), written by the GPU machine's ~/repos/safety builder as ~/data/lerobot/jetrover-isaac-safety/<name> when they are one twin's, else <name>_twin0, <name>_twin1 (default name jetrover_<UTC>_<id>, as a batch names its own), with the sidecars of docs/adr/0038 decision 6 (robot/lerobot/README.md). The twins record at once on the GPU machine's one clock, and a dataset must not hold takes that overlap in time on it: the builder writes each takes root's takes as a dataset of its own, and refuses a dataset whose takes overlap. `out` writes them under another folder there instead (absolute or ~/...). `split` above 1 writes that many smaller datasets of each instead, <dataset>_<k>of<split>, split by layout (a replay group and a layout never on two sides; docs/adr/0038 items 20 and 21), and prints each one's scenario, outcome and contact mix. `caption` is neutral (every task "move the arm") or category (the scenario's name, as datasets before 2026-11-22). `build_args` adds safety-build options after these, as SAFETY_BUILD_ARGS in the environment does (both kept, build_args last; an option given twice takes the last): `--views --depth-masks 160x90` writes the view cameras and every camera's depth and masks (docs/adr/0038 V, "In the safety datasets"), e.g. `just isaac-safety-build 0,1 "" '~/scratch/agent-x' 1 neutral "--views --depth-masks 160x90"`. Quote `out` as '~/...' from a local shell: unquoted, ~ becomes the laptop's home. A take set aside or deleted since is left out. `just isaac-safety-batch-twins` runs it after its batches; run it by hand after batches run with build=false
[group('isaac')]
isaac-safety-build twins="0,1" name="" out="" split="1" caption="neutral" $build_args="":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{split}}" in [1-9]|[1-9][0-9]) ;; *) echo "error: split is a number of datasets, 1 to 99" >&2; exit 1 ;; esac
    case "{{caption}}" in neutral|category) ;; *) echo "error: caption is neutral or category" >&2; exit 1 ;; esac
    case "${SAFETY_BUILD_ARGS-} $build_args" in *[!A-Za-z0-9\ ._=/~-]*) echo "error: SAFETY_BUILD_ARGS and build_args may hold only letters, digits, spaces and . _ = / ~ -" >&2; exit 1 ;; esac
    name="{{name}}"; [ -n "$name" ] || name="jetrover_$(date -u +%Y%m%d_%H%M%S)_$(printf '%06x' $(( (RANDOM << 15 | RANDOM) & 0xFFFFFF )))"
    takes=()
    for t in $(echo "{{twins}}" | tr ',' ' '); do
        case "$t" in 0) f=recordings/.drive/safety-batch.kept ;; [1-9]) f=recordings/.drive/safety-batch-$t.kept ;; *) echo "error: twins is a comma list of twin numbers, like 0,1" >&2; exit 1 ;; esac
        [ -f "$f" ] || { echo "error: no $f: twin $t's batch has not run here" >&2; exit 1; }
        echo "[safety] twin $t: $(grep -c . "$f" || true) kept take(s) in $f"
        while read -r p; do [ -n "$p" ] && takes+=("$p"); done < "$f"
    done
    [ "${#takes[@]}" -gt 0 ] || { echo "error: no kept takes listed" >&2; exit 1; }
    # Recorded order across the twins (each take's folder starts with its UTC start), each once; then only those still kept.
    mapfile -t takes < <(printf '%s\n' "${takes[@]}" | awk -F/ '{print $NF "\t" $0}' | sort -u | cut -f2)
    mapfile -t present < <(ssh -o ConnectTimeout=10 "{{gpu_host}}" "for t in $(printf "'%s' " "${takes[@]}"); do [ -f \"\$t/files.sha256\" ] && echo \"\$t\"; done" | awk -F/ '{print $NF "\t" $0}' | sort | cut -f2)
    gone=$(( ${#takes[@]} - ${#present[@]} ))
    [ "$gone" = 0 ] || echo "[safety] $gone listed take(s) are no longer kept there (set aside or deleted): left out" >&2
    [ "${#present[@]}" -gt 0 ] || { echo "error: none of the listed takes is still there" >&2; exit 1; }
    roots=$(printf '%s\n' "${present[@]}" | awk -F/ '{print $(NF-2)}' | sort | uniq -c | awk '{printf "%s%s %s", (NR > 1 ? ", " : ""), $2, $1}')
    echo "[safety] building $name from ${#present[@]} take(s) ($roots): one dataset per takes root$([ "{{split}}" = 1 ] || echo ", each split in {{split}}")"
    args="--caption {{caption}}"; [ "{{split}}" = 1 ] || args="$args --split {{split}}"
    # The caller's options after this recipe's own (an option given twice: the last wins), never in place of them.
    args=$(echo $args ${SAFETY_BUILD_ARGS-} $build_args)
    echo "[safety] safety-build options: $args"
    SAFETY_BUILD_ARGS="$args" just _isaac-safety-build "$name" "{{out}}" "${present[@]}"

# Rebuild a safety dataset one dataset per twin (docs/adr/0038 L), for one whose episodes overlap in time (safety-report's fault: two twins' takes built as one, before 2026-11-24): the takes the dataset `dataset` (a folder name under ~/data/lerobot/jetrover-isaac-safety) lists in its meta/teleop/takes.jsonl, in that order, with the options its report.json records (teleop_lerobot safety-options), from a checkout of this pushed commit of its own on the GPU machine (~/repos/safety-check, never the batches' ~/repos/safety), into <out>/<name>_twin0, <name>_twin1 (`name` defaults to the dataset's own, `out` to ~/data/lerobot/jetrover-isaac-safety; takes of one twin are written as <name> itself, so give another name), each split in `split` when above 1, with `jobs` workers; then teleop_lerobot safety-report on what it wrote. Refused when a take it lists is gone (set aside or deleted since). The old dataset is left as it is, and it holds the same takes: tell world-models which to read, and set it aside only with the user's go. Busy for minutes on the cores it is given. Nothing moves
[group('isaac')]
isaac-safety-rebuild dataset name="" out="" split="1" jobs="4":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{dataset}}" in *[!A-Za-z0-9._-]*|"") echo "error: dataset is a folder name under ~/data/lerobot/jetrover-isaac-safety" >&2; exit 1 ;; esac
    name="{{name}}"; [ -n "$name" ] || name="{{dataset}}"
    case "$name" in *[!A-Za-z0-9._-]*) echo "error: name may hold only letters, digits, . _ -" >&2; exit 1 ;; esac
    case "{{out}}" in ""|/*|"~/"*) ;; *) echo "error: out is an absolute path on the GPU machine, or ~/..." >&2; exit 1 ;; esac
    case "{{out}}" in *[!A-Za-z0-9._/~-]*) echo "error: out may hold only letters, digits, . _ - / ~" >&2; exit 1 ;; esac
    case "{{split}}" in [1-9]|[1-9][0-9]) ;; *) echo "error: split is a number of datasets, 1 to 99" >&2; exit 1 ;; esac
    case "{{jobs}}" in [1-9]|[1-9][0-9]) ;; *) echo "error: jobs is a number of workers, 1 to 99" >&2; exit 1 ;; esac
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' DATASET='{{dataset}}' NAME='$name' OUT='{{out}}' SPLIT='{{split}}' JOBS='{{jobs}}' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/safety-check py=$HOME/isaacsim/lerobot-venv/bin/python
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && cd robot/lerobot
    src=$HOME/data/lerobot/jetrover-isaac-safety/$DATASET
    [ -f "$src/meta/teleop/takes.jsonl" ] || { echo "error: no safety dataset at $src" >&2; exit 1; }
    out=${OUT:-$HOME/data/lerobot/jetrover-isaac-safety}; out=${out/#\~/$HOME}; mkdir -p "$out"
    mapfile -t takes < <("$py" -c 'import json, sys; [print(json.loads(l)["take"]) for l in open(sys.argv[1]) if l.strip()]' "$src/meta/teleop/takes.jsonl")
    gone=(); for t in "${takes[@]}"; do [ -f "$t/files.sha256" ] || gone+=("$t"); done
    [ "${#gone[@]}" = 0 ] || { echo "error: ${#gone[@]} of the ${#takes[@]} takes $DATASET lists are gone (set aside or deleted), e.g. ${gone[0]}: not rebuilt" >&2; exit 1; }
    opts=$("$py" -m teleop_lerobot safety-options "$src")
    [ "$SPLIT" = 1 ] || opts="$opts --split $SPLIT"
    log=$out/$NAME.rebuild-$(date -u +%Y%m%dT%H%M%SZ).log
    echo "[rebuild] $DATASET: ${#takes[@]} take(s) at ${COMMIT:0:7} with $JOBS job(s) ($opts) as $out/$NAME, one dataset per takes root"
    # $opts unquoted: its words are safety-build options (safety-options writes no quotes, globs or $).
    rc=0; "$py" -m teleop_lerobot safety-build --jobs "$JOBS" $opts --out "$out/$NAME" "${takes[@]}" > "$log" 2>&1 || rc=$?
    if [ "$rc" != 0 ]; then
        grep '^\[refused\]' "$log" | head -25 >&2 || true
        echo "[rebuild] build failed (exit $rc): $(grep -vE '^(Svt|Map|\[refused\])' "$log" | tail -3 | tr '\n' ' ')" >&2
        echo "[rebuild] log $log" >&2
        exit 1
    fi
    grep -E "\[(stream|split|timing|mix)\]" "$log" | sed 's/^/  /'
    read -r -a written <<< "$(sed -n 's/^[0-9TZ:-]* datasets: //p' "$log" | tail -1)"
    for d in "${written[@]}"; do echo "[rebuild] dataset: $d on the GPU machine"; done
    echo "[rebuild] log $log"
    rc=0; "$py" -m teleop_lerobot safety-report "${written[@]}" | sed 's/^/  /' || rc=$?
    echo "[rebuild] $src is left as it is, and holds the same takes: tell world-models which to read, and set it aside only with the user's go"
    exit $rc
    REMOTE

# Time the safety build and check it writes what the sequential one did (docs/adr/0036 amendment 6): on the GPU machine, from a checkout of this pushed commit of its own (~/repos/safety-check, never the batches' ~/repos/safety), rebuild the first `episodes` episodes of the safety dataset `dataset` (a folder name under ~/data/lerobot/jetrover-isaac-safety, e.g. jetrover_20261123_215338_c00c5a) from the takes its meta/teleop/takes.jsonl lists, with `jobs` workers (1: the old sequential build), into ~/scratch/safety-build-check/, then compare it with the original file for file (teleop_lerobot safety-compare: every per-episode parquet and video byte for byte) and print both builds' seconds an episode. The rebuild is deleted afterwards, its log kept. A dataset of several twins' takes (built as one before 2026-11-24) is rebuilt one dataset per twin, so it cannot be compared: rebuild it with just isaac-safety-rebuild. Busy for minutes on every core it is given: run it when the GPU machine is free. Nothing moves
[group('isaac')]
isaac-safety-build-check dataset episodes="40" jobs="8":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{dataset}}" in *[!A-Za-z0-9._-]*|"") echo "error: dataset is a folder name under ~/data/lerobot/jetrover-isaac-safety" >&2; exit 1 ;; esac
    case "{{episodes}}{{jobs}}" in *[!0-9]*) echo "error: episodes and jobs are numbers" >&2; exit 1 ;; esac
    [ "{{episodes}}" -ge 2 ] && [ "{{jobs}}" -ge 1 ] || { echo "error: at least 2 episodes and 1 job" >&2; exit 1; }
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' DATASET='{{dataset}}' N='{{episodes}}' JOBS='{{jobs}}' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/safety-check py=$HOME/isaacsim/lerobot-venv/bin/python
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && cd robot/lerobot
    src=$HOME/data/lerobot/jetrover-isaac-safety/$DATASET
    [ -f "$src/meta/teleop/takes.jsonl" ] || { echo "error: no safety dataset at $src" >&2; exit 1; }
    out=$HOME/scratch/safety-build-check/$DATASET-first$N-jobs$JOBS
    mkdir -p "$(dirname "$out")"; rm -rf "$out" "$out.prepare" "$out"_twin*
    mapfile -t takes < <(head -n "$N" "$src/meta/teleop/takes.jsonl" | "$py" -c 'import json, sys; [print(json.loads(l)["take"]) for l in sys.stdin if l.strip()]')
    # The reference's own build options (docs/adr/0038): from its report, or, built before it, its category captions
    # (teleop_lerobot safety-options; a report from before 2026-11-23 names them as it did then).
    opts=$("$py" -m teleop_lerobot safety-options "$src")
    echo "[check] rebuilding the first ${#takes[@]} episode(s) of $DATASET with $JOBS job(s) at ${COMMIT:0:7} ($opts)"
    start=$(date +%s.%N)
    "$py" -m teleop_lerobot safety-build --jobs "$JOBS" $opts --out "$out" "${takes[@]}" > "$out.log" 2>&1 || { echo "[check] build failed: $(grep -vE '^(Svt|Map)' "$out.log" | tail -5)" >&2; exit 1; }
    if [ ! -d "$out" ]; then  # one dataset per takes root (docs/adr/0038 L): the reference mixes twins
        echo "[check] $DATASET holds takes of several twins, rebuilt one dataset each ($(grep -o '\[stream\] [^:]*' "$out.log" | cut -d' ' -f2 | tr '\n' ' ')): nothing to compare it with; rebuild it with just isaac-safety-rebuild $DATASET" >&2
        rm -rf "$out"_twin*; exit 1
    fi
    end=$(date +%s.%N)
    # Seconds an episode: this build's wall clock, and both logs' from their first episode line to the Nth (the original's
    # log is the batch's, beside its dataset).
    "$py" - "$out.log" "$(ls "$src".build-*.log 2>/dev/null | tail -1)" "$N" "$start" "$end" <<'PY'
    import re, sys, datetime
    def span(log, n):
        try:
            ts = [datetime.datetime.fromisoformat(m.group(1)) for l in open(log) for m in [re.search(r"(\d{4}-\d\d-\d\dT[\d:]+)Z episode (\d+):", l)] if m and int(m.group(2)) < n]
        except OSError:
            return None
        return (ts[-1] - ts[0]).total_seconds() / (len(ts) - 1) if len(ts) > 1 else None
    new, old, n = span(sys.argv[1], int(sys.argv[3])), span(sys.argv[2], int(sys.argv[3])) if sys.argv[2] else None, int(sys.argv[3])
    wall = float(sys.argv[5]) - float(sys.argv[4])
    print(f"[check] this build: {wall:.0f} s for {n} episodes ({wall / n:.1f} s an episode with start-up; {new:.1f} s an episode once running)")
    print(f"[check] the original: {old:.1f} s an episode" + (f": {old / new:.1f}x" if new else "") if old else "[check] the original's build log: not found")
    PY
    rc=0; "$py" -m teleop_lerobot safety-compare "$src" "$out" || rc=$?
    rm -rf "$out"
    echo "[check] log: $out.log"
    exit $rc
    REMOTE

# The geometry PhysX collides with, for the clearance the safety datasets carry (docs/adr/0038 decision 4): every arm link's collision boxes (the URDF importer's colliders, checked against the URDF) and each mesh asset of core/Scenes/<scene>.json as convex pieces, CoACD at PhysX's convex-decomposition budget (32 hulls of 64 vertices; method=hull gives each mesh one hull, into ~/isaacsim/assets/clearance-hull), into ~/isaacsim/assets/clearance on the GPU machine. An asset already there whose manifest entry and method are unchanged is kept, so run it after any scene or asset change. Isaac's Python without Kit or rendering, 4 threads at low priority (about 6 minutes for jetrover-bench's 24 assets the first time), in its own checkout (~/repos/clearance), at this commit (it must be on GitHub)
[group('isaac')]
isaac-clearance-geometry scene="jetrover-bench" method="coacd":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{scene}}" in *[!A-Za-z0-9._-]*|"") echo "error: scene is a file name in core/Scenes without .json" >&2; exit 1 ;; esac
    case "{{method}}" in coacd|hull) ;; *) echo "error: method is coacd or hull" >&2; exit 1 ;; esac
    [ -f "core/Scenes/{{scene}}.json" ] || { echo "error: no core/Scenes/{{scene}}.json" >&2; exit 1; }
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' SCENE='{{scene}}' METHOD='{{method}}' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/clearance
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && cd robot/isaac
    out=$HOME/isaacsim/assets/clearance
    [ "$METHOD" = coacd ] || out=$out-$METHOD
    OMP_NUM_THREADS=4 nice -n 10 "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.clearance_geometry "../../core/Scenes/$SCENE.json" \
        --method "$METHOD" --out "$out" 2>&1 | grep -E '^\[clearance-geometry\]'
    REMOTE

# The clearance against PhysX's own contacts (docs/adr/0038, workstream C), for a safety dataset's takes (a folder under ~/data/lerobot/jetrover-isaac-safety): at every WC touch onset, the signed distance from the touching link to its object (median and 90th percentile of its size, by object and link); the share of contact-free frames whose nearest obstacle overlaps a link; the distance while in contact; the distance from 300 ms before to 300 ms after each take's first touch; the seconds a take takes. `geometry` is a cache on the GPU machine (default ~/isaacsim/assets/clearance, just isaac-clearance-geometry); `limit` checks only the first takes (0: all). Reads only; the lerobot venv in ~/repos/clearance at this commit (it must be on GitHub)
[group('isaac')]
isaac-clearance-check dataset geometry="" limit="0":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{dataset}}" in *[!A-Za-z0-9._-]*|"") echo "error: dataset is a folder name under ~/data/lerobot/jetrover-isaac-safety" >&2; exit 1 ;; esac
    case "{{geometry}}" in *[!A-Za-z0-9._/~-]*) echo "error: geometry is a folder on the GPU machine" >&2; exit 1 ;; esac
    case "{{limit}}" in *[!0-9]*|"") echo "error: limit is a number" >&2; exit 1 ;; esac
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' DATASET='{{dataset}}' GEOMETRY='{{geometry}}' LIMIT='{{limit}}' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/clearance
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && cd robot/lerobot
    geometry=${GEOMETRY:-$HOME/isaacsim/assets/clearance}
    geometry=${geometry/#\~/$HOME}
    nice -n 10 "$HOME/isaacsim/lerobot-venv/bin/python" -m teleop_lerobot.clearance_check --geometry "$geometry" \
        --dataset "$HOME/data/lerobot/jetrover-isaac-safety/$DATASET" --limit "$LIMIT" --traces 1
    REMOTE

# Start the JetRover's Isaac twins on the GPU machine (docs/adr/0037 amendment 7): twins 0 to n-1 (n is 1 or 2), each `just isaac-jetrover-host <scene> auto <N> true <views> <views_count>`, one after the other (each waits for the last to listen: two Isaac start-ups at once only slow each other), in the background there, so a dropped ssh session leaves them running. `views` and `views_count` go to every twin started (docs/adr/0038 V; default none: no view cameras, as before): for safety batches `just isaac-twins-up 2 jetrover-mixed safety` gives each twin one static view (robot/isaac/views/safety.json), rather than two views on one twin, and `safety-holdout` the held-out viewpoints for test sessions. A twin already running is left as it is, with a warning when its view cameras are not the ones asked for. Stop them with just isaac-twins-down; just isaac-status shows them
[group('isaac')]
isaac-twins-up n="2" scene="jetrover-bench" views="none" views_count="-1":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{n}}" in 1|2) ;; *) echo "error: n is 1 or 2" >&2; exit 1 ;; esac
    case "{{views}}" in *[!A-Za-z0-9._-]*|"") echo "error: views is a spec name in robot/isaac/views without .json, or none" >&2; exit 1 ;; esac
    [ "{{views}}" = none ] || [ -f "robot/isaac/views/{{views}}.json" ] || { echo "error: no robot/isaac/views/{{views}}.json" >&2; exit 1; }
    case "{{views_count}}" in -1|[0-8]) ;; *) echo "error: views_count is -1 (the spec's) or 0-8" >&2; exit 1 ;; esac
    for t in $(seq 0 $(( {{n}} - 1 ))); do
        running=$(ssh -o ConnectTimeout=10 "{{gpu_host}}" "TWIN=$t VIEWS='{{views}}' VIEWS_COUNT='{{views_count}}' bash -s" <<'REMOTE'
    {{isaac_twin_sh}}
    n=$(twin_pids "$TWIN" "Teleop[.]RobotHost[.]dll" dotnet | wc -l)
    echo "$n|$(twin_views "$TWIN")|$(views_effective "$VIEWS" "$VIEWS_COUNT")"
    REMOTE
        )
        IFS='|' read -r count got want <<< "$running"
        if [ "$count" != 0 ]; then
            echo "[twins] twin $t is already running: left as it is"
            [ -z "$got" ] || [ "$got" = "$want" ] || echo "[twins] warning: twin $t's renderer records view cameras '$got', not the '$want' asked for: restart it to change them (just isaac-stop $t, then this again)" >&2
            continue
        fi
        just isaac-jetrover-host "{{scene}}" auto "$t" true "{{views}}" "{{views_count}}"
    done
    just isaac-status 0

# Stop every JetRover Isaac twin on the GPU machine (docs/adr/0037 amendment 7): just isaac-stop all
[group('isaac')]
isaac-twins-down:
    just isaac-stop all

# Two twins, a dataset each (docs/adr/0037 amendment 7, docs/adr/0038 L): `just isaac-safety-batch <takes> <seed+1000*N> <categories> false <events> <N> <replays> <scene> <views> <views_count>` on each of twins 0 to n-1 at once (they must run: just isaac-twins-up, with the same `views`: each batch refuses a twin whose renderer records other view cameras; default none, as before; `views=safety` is the setting for safety batches, one static view on each twin, after `just isaac-twins-up 2 <scene> safety`; `safety-holdout` records test sessions from viewpoints training never sees, docs/adr/0038 V), each batch's output prefixed [twin N] and kept in recordings/.drive/safety-batch-twins-<N>.log, then, if build=true, one dataset per twin from the takes it kept, jetrover_<UTC>_<id>_twin0 and _twin1 (just isaac-safety-build: the twins record at once on one clock, and one dataset of both would hold takes that overlap in time). Each twin's seeds are its own (take seeds seed*100000+n, so seed and seed+1000 never meet). Stop a twin's batch with gpu-ui, or recordings/.drive/STOP (twin 0) and STOP-1 (twin 1): it stops after the take in progress, and the datasets are still built from what both kept. `build_args` adds safety-build options to that build (just isaac-safety-build's `build_args`, after its own and SAFETY_BUILD_ARGS from the environment, all kept), checked before the batches start: a views batch end to end is `just isaac-safety-batch-twins <takes> <seed> 2 mixed true 1-3 <replays> jetrover-mixed safety -1 "--views --depth-masks 160x90"`. Only Isaac's arms move
[group('isaac')]
isaac-safety-batch-twins takes="25" seed="1" n="2" categories="all" build="true" events="1-3" replays="0" scene="jetrover-bench" views="none" views_count="-1" $build_args="":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{n}}" in 1|2) ;; *) echo "error: n is 1 or 2" >&2; exit 1 ;; esac
    case "{{takes}}{{seed}}" in *[!0-9]*|"") echo "error: takes and seed are numbers" >&2; exit 1 ;; esac
    [ "{{takes}}" -ge 1 ] || { echo "error: takes is at least 1 (rounds of the categories)" >&2; exit 1; }
    case "{{build}}" in true|false) ;; *) echo "error: build is true or false" >&2; exit 1 ;; esac
    case "{{views}}" in *[!A-Za-z0-9._-]*|"") echo "error: views is a spec name in robot/isaac/views without .json, or none" >&2; exit 1 ;; esac
    [ "{{views}}" = none ] || [ -f "robot/isaac/views/{{views}}.json" ] || { echo "error: no robot/isaac/views/{{views}}.json" >&2; exit 1; }
    case "{{views_count}}" in -1|[0-8]) ;; *) echo "error: views_count is -1 (the spec's) or 0-8" >&2; exit 1 ;; esac
    case "${SAFETY_BUILD_ARGS-} $build_args" in *[!A-Za-z0-9\ ._=/~-]*) echo "error: SAFETY_BUILD_ARGS and build_args may hold only letters, digits, spaces and . _ = / ~ -" >&2; exit 1 ;; esac
    mkdir -p recordings/.drive
    # This run's kept takes only: a batch that fails before it starts must not leave an earlier run's list to be built.
    rm -f recordings/.drive/safety-batch.kept recordings/.drive/safety-batch-[0-9].kept
    pids=() twins=()
    for t in $(seq 0 $(( {{n}} - 1 ))); do
        s=$(( {{seed}} + 1000 * t ))
        echo "[twins] twin $t: {{takes}} round(s) of {{categories}}, seed $s$([ "{{views}}" = none ] || echo ", views {{views}} (count {{views_count}})")"
        ( set -o pipefail; just isaac-safety-batch "{{takes}}" "$s" "{{categories}}" false "{{events}}" "$t" "{{replays}}" "{{scene}}" "{{views}}" "{{views_count}}" < /dev/null 2>&1 \
            | sed -u "s/^/[twin $t] /" | tee "recordings/.drive/safety-batch-twins-$t.log" ) &
        pids+=($!) twins+=($t)
        # A few seconds apart: the two setups' checkouts and builds take turns anyway (each under a lock).
        [ "$t" = $(( {{n}} - 1 )) ] || sleep 15
    done
    failed=0 ok=()
    for i in "${!pids[@]}"; do
        t=${twins[$i]}
        wait "${pids[$i]}" || { failed=$((failed + 1)); echo "[twins] twin $t's batch failed (its log: recordings/.drive/safety-batch-twins-$t.log)" >&2; }
        # What a batch kept counts, even if it stopped early (a twin that fell over, a STOP file).
        f=recordings/.drive/safety-batch.kept; [ "$t" = 0 ] || f=recordings/.drive/safety-batch-$t.kept
        [ -s "$f" ] && ok+=("$t")
    done
    [ "${#ok[@]}" -gt 0 ] || { echo "[twins] no batch kept a take: no dataset" >&2; exit 1; }
    if [ "{{build}}" != true ]; then echo "[twins] build=false: build later with just isaac-safety-build $(IFS=,; echo "${ok[*]}")"; just cluster-archive takes/jetrover-isaac takes/jetrover-isaac-twin1 || echo "[twins] warning: the cluster archive failed" >&2; exit $(( failed > 0 )); fi
    just isaac-safety-build "$(IFS=,; echo "${ok[*]}")" "" "" 1 neutral "$build_args"
    just cluster-archive takes/jetrover-isaac takes/jetrover-isaac-twin1 || echo "[twins] warning: the cluster archive failed; just cluster-archive retries" >&2
    exit $(( failed > 0 ))

# Build the LeRobot converter's environment on the GPU machine (docs/adr/0036), once and after robot/lerobot/requirements.txt changes: ~/isaacsim/lerobot-venv (Python 3.12) with that lerobot version, and pytest for just lerobot-test. Runs the pushed commit
[group('lerobot')]
lerobot-setup:
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/lerobot venv=$HOME/isaacsim/lerobot-venv
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT"
    [ -x "$venv/bin/python" ] || python3 -m venv "$venv"
    "$venv/bin/pip" install -q --upgrade pip
    "$venv/bin/pip" install -q -r robot/lerobot/requirements.txt pytest
    "$venv/bin/python" -c "import lerobot, sys; from lerobot.datasets import LeRobotDataset; print('[lerobot] lerobot', lerobot.__version__, 'on Python', sys.version.split()[0], 'in', sys.prefix)"
    REMOTE

# Run robot/lerobot's tests on the GPU machine in the converter's environment, LeRobot round trip included (locally that one is skipped). Runs the pushed commit, in a checkout of its own
[group('lerobot')]
lerobot-test:
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "COMMIT='$commit' bash -s" <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/lerobot-test
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && cd robot/lerobot
    "$HOME/isaacsim/lerobot-venv/bin/python" -m pytest -q -p no:cacheprovider tests
    REMOTE

# (Re)start the LeRobot converter on the GPU machine at the pushed commit (docs/adr/0036): every headset take, 60 s after it is complete, becomes an episode of ~/data/lerobot/<robot>-<source>/<scenario>/. Detached: it outlives this shell. Also installs its keeper, a cron entry that starts it again within 5 minutes of a reboot or a crash (isaac-host and isaac-jetrover-host start it too when it is not running)
[group('lerobot')]
lerobot-watch-start:
    #!/usr/bin/env bash
    set -euo pipefail
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "bash -s start '$commit'" < robot/lerobot/watch.sh

# Stop the LeRobot converter on the GPU machine, and remove its keeper so it stays stopped: it finishes the take it is writing first (up to 10 min). just lerobot-watch-start brings both back
[group('lerobot')]
lerobot-watch-stop:
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "bash -s stop" < robot/lerobot/watch.sh

# The LeRobot converter on the GPU machine: running or not, whether its keeper is on, its log, and every dataset with its episodes and size
[group('lerobot')]
lerobot-watch-status:
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "bash -s status" < robot/lerobot/watch.sh

# Rebuild one LeRobot dataset from its kept takes, on the GPU machine (docs/adr/0036 decision 6), e.g. after a schema change: dataset is <robot>-<source>/<scenario>, as lerobot-watch-status lists it. Stop the watcher first (just lerobot-watch-stop), start it again after
[group('lerobot')]
lerobot-rebuild dataset:
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{dataset}}" in *[!A-Za-z0-9._/-]*|*..*|/*) echo "error: dataset is <robot>-<source>/<scenario>" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "DATASET='{{dataset}}' bash -s" <<'REMOTE'
    set -euo pipefail
    pid=$HOME/logs/lerobot/watch.pid
    if [ -f "$pid" ] && kill -0 "$(cat "$pid")" 2>/dev/null; then echo "error: the watcher is running: just lerobot-watch-stop first" >&2; exit 1; fi
    cd "$HOME/repos/lerobot/robot/lerobot"
    "$HOME/isaacsim/lerobot-venv/bin/python" -m teleop_lerobot rebuild --root "$HOME/data/takes/fr3_duo-isaac" --root "$HOME/data/takes/jetrover-isaac" \
        --root "$HOME/data/takes/jetrover-real" --out "$HOME/data/lerobot" "$DATASET"
    REMOTE

# Let the LeRobot converter on the GPU machine copy the real robot's takes (docs/adr/0036 decision 7), once: makes the GPU account a key of its own (~/.ssh/id_ed25519_jetrover, if it has none), adds it to the Jetson's authorized_keys through this PC's own access, writes the robot's address where the converter looks first (~/data/lerobot/robot-hosts; it falls back on jetrover-sinrg.local), and checks the GPU machine reaches the robot with it. Changes only those two files
[group('lerobot')]
lerobot-robot-key remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    pub=$(ssh -o ConnectTimeout=10 "{{gpu_host}}" 'k=$HOME/.ssh/id_ed25519_jetrover; mkdir -p ~/.ssh && chmod 700 ~/.ssh
        [ -f "$k" ] || ssh-keygen -q -t ed25519 -N "" -C "lerobot-pull@$(hostname)" -f "$k"; cat "$k.pub"')
    case "$pub" in "ssh-ed25519 "*) ;; *) echo "error: no public key from the GPU machine: $pub" >&2; exit 1 ;; esac
    echo "$pub" | ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" 'read -r key; mkdir -p ~/.ssh && chmod 700 ~/.ssh
        touch ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys
        if grep -qxF "$key" ~/.ssh/authorized_keys; then echo "[robot] the GPU machine'"'"'s key was already allowed"; else echo "$key" >> ~/.ssh/authorized_keys; echo "[robot] allowed the GPU machine'"'"'s key"; fi'
    just lerobot-robot-host "$host"

# Tell the LeRobot converter on the GPU machine where the robot is now (it is on DHCP): writes ~/data/lerobot/robot-hosts there and checks the GPU machine reaches the robot with its key (just lerobot-robot-key, once). host defaults to the robot's address as this PC finds it
[group('lerobot')]
lerobot-robot-host host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    addr=$(just _robot-host "{{host}}")
    case "$addr" in *[!A-Za-z0-9.:-]*|"") echo "error: '$addr' is not an address" >&2; exit 1 ;; esac
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "ADDR='$addr' U='{{remote_user}}' bash -s" <<'REMOTE'
    set -euo pipefail
    mkdir -p ~/data/lerobot && echo "$ADDR" > ~/data/lerobot/robot-hosts
    if ssh -i ~/.ssh/id_ed25519_jetrover -o IdentitiesOnly=yes -o BatchMode=yes -o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new "$U@$ADDR" true; then
        echo "[lerobot] the GPU machine reaches the robot at $ADDR: its complete takes are copied within a minute of the converter's next pass"
    else
        echo "[lerobot] wrote $ADDR, but the GPU machine cannot reach the robot there yet (off, another network, or no key: just lerobot-robot-key)" >&2
    fi
    REMOTE

# Free the robot's disk of takes the GPU machine holds (docs/adr/0036): a take, kept or set aside, whose copy on the GPU machine has the same files.sha256 (and so checked out when it was copied) is deleted on the robot; never the one recording. Dry run unless apply=true
[group('robot: recording (docs/adr/0021)')]
robot-prune-takes apply="false" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    list='for f in */*-take*/files.sha256 _discarded/*/*-take*/files.sha256; do [ -f "$f" ] && echo "${f%/files.sha256} $(sha256sum "$f" | cut -c1-64)"; done; true'
    robot=$(ssh -o StrictHostKeyChecking=accept-new "$target" "a=\$(cat ~/recordings/.active 2>/dev/null); cd ~/recordings/scenarios 2>/dev/null || exit 0; echo \"ACTIVE \$a\"; $list")
    gpu=$(ssh -o ConnectTimeout=10 "{{gpu_host}}" "cd ~/data/takes/jetrover-real 2>/dev/null || exit 0; $list")
    deletable=$(python3 - "$robot" "$gpu" <<'PY'
    import re, sys
    robot, gpu = sys.argv[1].splitlines(), sys.argv[2].splitlines()
    take = re.compile(r"^(_discarded/)?[A-Za-z0-9][A-Za-z0-9._-]{0,23}/\d{8}T\d{6}Z-take\d+$")
    active = next((l[7:].strip() for l in robot if l.startswith("ACTIVE ")), "")
    held = {}
    for line in gpu:
        path, _, sha = line.partition(" ")
        held[path.split("/", 1)[1] if path.startswith("_discarded/") else path] = sha
    for line in robot:
        if line.startswith("ACTIVE "):
            continue
        path, _, sha = line.partition(" ")
        bare = path.split("/", 1)[1] if path.startswith("_discarded/") else path
        if not take.match(path) or (active and active.rstrip("/").endswith("/" + bare)):
            continue
        if held.get(bare) == sha:
            print(path)
        else:
            print(f"keeping {path}: {'not on the GPU machine' if bare not in held else 'its GPU copy differs'}", file=sys.stderr)
    PY
    )
    n=$(echo "$deletable" | grep -c . || true)
    echo "--- held on the GPU machine and deletable on the robot: $n take(s)"
    echo "$deletable" | grep . | sed 's/^/  /' || true
    if [ "{{apply}}" != true ] || [ "$n" = 0 ]; then [ "{{apply}}" != true ] && echo "dry run: nothing deleted. just robot-prune-takes true deletes them"; exit 0; fi
    ssh "$target" "cd ~/recordings/scenarios && for d in $(echo $deletable); do rm -rf -- \"\$d\" && echo \"  deleted \$d\"; done; echo \"--- free now: \$(df -h ~/recordings | tail -1 | awk '{print \$4}')\""

# The JetRover's arm in Isaac Sim on the GPU machine, behind the JetRover's own RobotHost (docs/adr/0034 J2): checks out this commit in ~/repos/isaac (it must be on GitHub), builds RobotHost, starts teleop_isaac.jetrover_bridge on a relay socket (log ~/logs/isaac/jetrover-bridge.log) and then RobotHost exactly as the Jetson runs it, with --relay-socket pointing at Isaac instead of the ROS relay: joint port 6002, discovery 6005, the JetRover profile, sessions recorded into ~/data/sessions/jetrover-isaac marked source isaac. Point the headset's JetRover app at it with `just push-galaxy-config <GPU machine's address>`. Enter stops both, as does `just isaac-stop`. `twin=1` starts a second twin beside the first (docs/adr/0037 amendment 7): every port 100 up (joint 6102, discovery 6105, camera feeds 6103/6108/6109), its sockets and logs suffixed -1, its sessions and takes in ~/data/sessions/jetrover-isaac-twin1 and ~/data/takes/jetrover-isaac-twin1 (the scenario list copied from twin 0's the first time); both run the one checkout, so a twin refuses another commit while the other runs. `detach=true` starts it in the background on the GPU machine (log ~/logs/isaac/jetrover-host[-N].log; a dropped ssh session no longer stops it), returns once RobotHost listens, and leaves it to `just isaac-stop`. Refuses while that twin, or the FR3 Duo's Isaac host, is running there: they share the ports. `views` (default none) adds view cameras at seeded random viewpoints, redrawn every take, for scene reconstruction (docs/adr/0038 "V, views"): a spec in robot/isaac/views without .json, e.g. `recon` (two 640x360 cameras, a share of them moving) or `recon-720` (the second 1280x720) for reconstruction, `safety` (one static 640x360 camera, for safety batches) or `safety-holdout` (the same, only at viewpoints `safety` never takes, for held-out test sessions); `views_count` overrides its count (-1 the spec's). Each costs the renderer about what a scene camera does, so with two twins give each one view (`safety`, or `recon` with views_count 1), not two to one. `depth_model` (default none) records a Femto Bolt-like depth stream beside the exact depth (docs/adr/0039): a model in robot/isaac/depth_models without .json, e.g. `femto-warp` (the recommended one: each third-person camera's own depth moved into its Femto's depth sensor on the CPU, no extra render), `femto-nfov` (a 646x644 depth render behind each third-person camera: one twin only, and it has missed 30 fps) or `femto-same` (no extra render, the camera's own pinhole). Check a take with `python3 robot/isaac/depth_stats.py --categories <take>... --camera both`. No real robot moves. The scene scan's parts run too (docs/recon-scan-delivery.md section 6): the recon folder ~/data/recon/jetrover-isaac[-twinN], scan port 6006 and joint observer port 6010, 100 more per twin
[group('isaac')]
isaac-jetrover-host scene="jetrover-bench" scene_seed="auto" twin="0" detach="false" views="none" views_count="-1" depth_model="none":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{scene}}" in *[!A-Za-z0-9._-]*|"") echo "error: scene is a file name in core/Scenes without .json, or none" >&2; exit 1 ;; esac
    case "{{scene_seed}}" in auto|[0-9]*) ;; *) echo "error: scene_seed is a number or auto" >&2; exit 1 ;; esac
    case "{{twin}}" in 0|1) ;; *) echo "error: twin is 0 or 1 (docs/adr/0037 amendment 7: two twins were measured on the machine)" >&2; exit 1 ;; esac
    case "{{detach}}" in true|false) ;; *) echo "error: detach is true or false" >&2; exit 1 ;; esac
    [ "{{scene}}" = none ] || [ -f "core/Scenes/{{scene}}.json" ] || { echo "error: no core/Scenes/{{scene}}.json" >&2; exit 1; }
    case "{{views}}" in *[!A-Za-z0-9._-]*|"") echo "error: views is a spec name in robot/isaac/views without .json, or none" >&2; exit 1 ;; esac
    [ "{{views}}" = none ] || [ -f "robot/isaac/views/{{views}}.json" ] || { echo "error: no robot/isaac/views/{{views}}.json" >&2; exit 1; }
    case "{{views_count}}" in -1|[0-8]) ;; *) echo "error: views_count is -1 (the spec's) or 0-8" >&2; exit 1 ;; esac
    case "{{depth_model}}" in *[!A-Za-z0-9._-]*|"") echo "error: depth_model is a model name in robot/isaac/depth_models without .json, or none" >&2; exit 1 ;; esac
    [ "{{depth_model}}" = none ] || [ -f "robot/isaac/depth_models/{{depth_model}}.json" ] || { echo "error: no robot/isaac/depth_models/{{depth_model}}.json" >&2; exit 1; }
    # The frame-rate options (ISAAC_CPUS, ISAAC_RENDERER_ARGS, ISAAC_BRIDGE_ARGS, ISAAC_STAGGER; see their variables above).
    case "{{isaac_cpus}}" in ""|shared|ccd) ;; *[!0-9,:\ -]*) echo "error: ISAAC_CPUS is shared, ccd or '<bridge>:<renderer> <bridge>:<renderer>' CPU lists" >&2; exit 1 ;; esac
    for v in "{{isaac_renderer_args}}" "{{isaac_bridge_args}}"; do
        case "$v" in *[!A-Za-z0-9\ ._=/:,-]*) echo "error: ISAAC_RENDERER_ARGS and ISAAC_BRIDGE_ARGS take options and plain values only, not '$v'" >&2; exit 1 ;; esac
    done
    case "{{isaac_stagger}}" in ""|true|false) ;; *) echo "error: ISAAC_STAGGER is true or false" >&2; exit 1 ;; esac
    commit=$(just _pushed-commit)
    remote=$(cat <<'REMOTE'
    set -euo pipefail
    {{isaac_twin_sh}}
    twin_names "$TWIN"
    repo=$HOME/repos/isaac
    [ -x "$HOME/isaacsim/venv/bin/python" ] || { echo "error: no Isaac Sim in our account here: just isaac-setup" >&2; exit 1; }
    for p in $(twin_pids "$TWIN" "teleop_isaac[.](jetrover_bridge|renderer)" python) $(twin_pids "$TWIN" "Teleop[.]RobotHost[.]dll" dotnet); do
        echo "error: JetRover twin $TWIN is already running on $(hostname) (pid $p): stop it first (just isaac-stop $TWIN)" >&2; exit 1
    done
    for p in $(pgrep -u "$USER" -f "teleop_isaac[.]bridge" || true); do
        case "$(readlink "/proc/$p/exe" 2>/dev/null)" in *python*) echo "error: the FR3 Duo's Isaac host is running on $(hostname) (pid $p): stop it first (just isaac-stop)" >&2; exit 1 ;; esac
    done
    # The twins share one checkout (and its built bridge code): another commit under a running twin would change its code.
    other=""
    for p in $(pgrep -u "$USER" -f "teleop_isaac[.]jetrover_bridge" || true); do
        case "$(readlink "/proc/$p/exe" 2>/dev/null)" in *python*) other=$p ;; esac
    done
    if [ -n "$other" ] && [ "$(git -C "$repo" rev-parse HEAD 2>/dev/null)" != "$COMMIT" ]; then
        echo "error: another twin (bridge pid $other) runs $(git -C "$repo" log --oneline -1 | cut -c1-60) from $repo, which both twins share: start this one from that commit, or stop it first (just isaac-stop all)" >&2; exit 1
    fi
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && echo "[isaac-jetrover] twin $TWIN; repo at $(git log --oneline -1)"
    # Every take recorded here becomes a LeRobot episode (docs/adr/0036): start the converter if it is not running.
    "$repo/robot/lerobot/watch.sh" ensure "$COMMIT" || echo "[isaac-jetrover] the LeRobot converter is not running: just lerobot-setup, then just lerobot-watch-start" >&2
    mkdir -p "$HOME/logs/isaac"
    # Each twin its own build folder: a build into the folder a running RobotHost loaded its assemblies from would rewrite them under it.
    dotnet build -c Release -v q -nologo core/Teleop.RobotHost/Teleop.RobotHost.csproj -o "$tbuild" > "$tbuild_log" 2>&1 \
        || { tail -20 "$tbuild_log" >&2; exit 1; }
    relay=$trelay
    log=$tbridge_log
    rec=$trec
    mkdir -p "$rec"
    if [ "$TWIN" != 0 ] && [ ! -d "$ttakes" ]; then
        # A new twin's takes folder: the same scenario list as twin 0's, shared with the labmate as twin 0's is (its ACLs).
        mkdir -p "$ttakes"
        first=$HOME/data/takes/jetrover-isaac
        if [ -f "$first/scenarios.txt" ]; then cp "$first/scenarios.txt" "$ttakes/scenarios.txt"; fi
        if command -v getfacl > /dev/null; then
            getfacl -p "$first" 2>/dev/null | setfacl --set-file=- "$ttakes" 2>/dev/null || true
            [ -f "$ttakes/scenarios.txt" ] && { getfacl -p "$first/scenarios.txt" 2>/dev/null | setfacl --set-file=- "$ttakes/scenarios.txt" 2>/dev/null || true; }
        fi
        echo "[isaac-jetrover] twin $TWIN records its takes in $ttakes"
    fi
    mkdir -p "$ttakes"
    pin() { if [ "$(nproc)" -ge 32 ] || { [ "$TWIN" = 0 ] && [ "$(nproc)" -ge 24 ]; }; then echo "taskset -c $1"; fi; }
    # The cores ADR 0032's spike measured: twin 0's bridge on 2-5, the renderers on 8-23; twin 1's bridge on 26-29 (the other
    # CCD's second threads, otherwise idle), docs/adr/0037 amendment 7.
    case "$TWIN" in 0) bridge_cpus=2-5 ;; *) bridge_cpus=26-29 ;; esac
    renderer_cpus=8-23
    # ISAAC_CPUS (twin-fps): another plan, for the 5090 box's 16 cores in two CCDs (cores 0-7: CPUs 0-7 and 16-23; cores
    # 8-15: CPUs 8-15 and 24-31).
    case "$CPUS" in
        ""|shared) ;;
        ccd) case "$TWIN" in 0) bridge_cpus=2-5 renderer_cpus=0,1,6,7,16,17,22,23 ;; *) bridge_cpus=10-13 renderer_cpus=8,9,14,15,24,25,30,31 ;; esac ;;
        *) plan=$(echo "$CPUS" | awk -v n=$((TWIN + 1)) '{print $n}')
           case "$plan" in [0-9]*:[0-9]*) bridge_cpus=${plan%%:*} renderer_cpus=${plan#*:} ;; *) echo "error: ISAAC_CPUS '$CPUS' names no <bridge>:<renderer> for twin $TWIN" >&2; exit 1 ;; esac ;;
    esac
    if [ -n "$CPUS" ] && [ "$CPUS" != shared ]; then
        [ "$(nproc)" -ge 32 ] || { echo "error: ISAAC_CPUS=$CPUS is a plan for 32 CPUs; $(hostname) has $(nproc)" >&2; exit 1; }
        echo "[isaac-jetrover] cores ($CPUS): bridge $bridge_cpus, renderer $renderer_cpus"
    fi
    read -r -a bridge_extra <<< "$BARGS"
    read -r -a renderer_extra <<< "$RARGS"
    [ "$STAGGER" != true ] || renderer_extra+=(--phase "$([ "$TWIN" = 0 ] && echo 0 || echo 0.5)")
    [ ${#bridge_extra[@]} = 0 ] || echo "[isaac-jetrover] bridge options: ${bridge_extra[*]}"
    [ ${#renderer_extra[@]} = 0 ] || echo "[isaac-jetrover] renderer options: ${renderer_extra[*]}"
    bridge_scene=(); host_scene=()
    if [ "$SCENE" != none ]; then
        bridge_scene=(--scene "../../core/Scenes/$SCENE.json" --world-socket "$relay.world")
        host_scene=(--scene "core/Scenes/$SCENE.json" --scene-seed "$SCENE_SEED" --world-socket "$relay.world" --scenarios "$ttakes")
        echo "[isaac-jetrover] scene $SCENE (seed $SCENE_SEED)"
    fi
    tap=$ttap
    tap_args=(); [ "$SCENE" != none ] && tap_args=(--tap "$tap")
    (cd robot/isaac && exec $(pin $bridge_cpus) "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.jetrover_bridge --socket "$relay" --client-socket "$relay.robothost" --record-control "$rec/.active" "${bridge_scene[@]}" "${tap_args[@]}" "${bridge_extra[@]}") > "$log" 2>&1 &
    bridge=$!
    renderer=""
    trap 'kill $bridge $renderer 2>/dev/null; wait $bridge $renderer 2>/dev/null || true' EXIT
    echo "[isaac-jetrover] bridge pid $bridge (log $log); waiting for Isaac to start"
    for i in $(seq 1 180); do
        grep -q "listening on" "$log" 2>/dev/null && break
        kill -0 $bridge 2>/dev/null || { echo "error: the bridge stopped:" >&2; tail -30 "$log" >&2; exit 1; }
        sleep 1
    done
    grep "^\[jetrover\]" "$log" || { echo "error: the bridge did not start within 3 min" >&2; tail -30 "$log" >&2; exit 1; }
    writer=()
    if [ "$SCENE" != none ]; then
        # The cameras, backdrops and recorded frames (docs/adr/0034 J5): the FR3's renderer, given the JetRover's URDF and motors.
        rlog=$trender_log
        feeds=(); [ "$toff" = 0 ] || feeds=(--feed-port-offset "$toff")
        views=(); [ "$VIEWS" = none ] || { views=(--views "views/$VIEWS.json" --views-count "$VIEWS_COUNT"); echo "[isaac-jetrover] view cameras: $VIEWS (count $VIEWS_COUNT)"; }
        depth=(); [ "$DEPTH_MODEL" = none ] || { depth=(--depth-model "depth_models/$DEPTH_MODEL.json"); echo "[isaac-jetrover] depth model: $DEPTH_MODEL (docs/adr/0039)"; }
        (cd robot/isaac && exec $(pin "$renderer_cpus") "$HOME/isaacsim/venv/bin/python" -m teleop_isaac.renderer --sim ../jetrover/urdf/jetrover.sim.json \
            --scene "../../core/Scenes/$SCENE.json" --tap "$tap" --record-control "$rec/.active" "${feeds[@]}" "${views[@]}" "${depth[@]}" "${renderer_extra[@]}") > "$rlog" 2>&1 &
        renderer=$!
        echo "[isaac-jetrover] renderer pid $renderer (log $rlog); waiting for its feeds"
        # Up to 7 min: beside a running twin, the second renderer took 3 min 15 s to stream (2026-11-21, docs/adr/0037 amendment 7).
        for i in $(seq 1 420); do
            grep -q "^\[render\] streaming" "$rlog" 2>/dev/null && break
            kill -0 $renderer 2>/dev/null || break
            sleep 1
        done
        if grep -q "^\[render\] streaming" "$rlog" 2>/dev/null; then grep "^\[render\]" "$rlog"; writer=(--auto-record-writer isaac:60)
        else
            echo "warning: the renderer did not start, so there are no camera feeds or frames recorded (the robot runs without them):" >&2; tail -20 "$rlog" >&2
            # One that is still starting would stream later with RobotHost not waiting for its frames: stopped, not left behind.
            kill $renderer 2>/dev/null || true; renderer=""
        fi
    fi
    park=""; [ -n "{{jetrover_park_contact_deg}}" ] && park="--park-contact-deg {{jetrover_park_contact_deg}}"
    # As teleop-robothost.service runs it on the Jetson (just deploy-robothost), the relay socket aside; the bridge writes driver.jlog
    # (docs/adr/0035 N4), and RobotHost waits for its trailer as it waits for the real driver's.
    dotnet "$tbuild/Teleop.RobotHost.dll" --local-port $((6000 + toff)) --remote-host 127.0.0.1 --remote-port $((6001 + toff)) \
        --relay-socket "$relay" --local-relay-socket "$relay.robothost" --joint-local-port $((6002 + toff)) --discovery-port $((6005 + toff)) \
        --profile-path core/RobotProfiles/jetrover.json --record-control "$rec/.active" \
        --uplink-control "$tuplink" --uplink-traces "$HOME/data/network" \
        --auto-record --auto-record-root "$rec" --auto-record-profile core/RobotProfiles/jetrover.json --auto-record-source isaac \
        --rest-pose-deg {{jetrover_rest_pose_deg}} $park "${host_scene[@]}" "${writer[@]}" \
        --recon-dir "$HOME/data/recon/jetrover-isaac$tdata" --recon-port $((6006 + toff)) --joint-observer-port $((6010 + toff))
    REMOTE
    )
    vars="TWIN='{{twin}}' COMMIT='$commit' SCENE='{{scene}}' SCENE_SEED='{{scene_seed}}' VIEWS='{{views}}' VIEWS_COUNT='{{views_count}}' DEPTH_MODEL='{{depth_model}}'"
    vars+=" CPUS='{{isaac_cpus}}' RARGS='{{isaac_renderer_args}}' BARGS='{{isaac_bridge_args}}' STAGGER='{{isaac_stagger}}'"
    if [ "{{detach}}" != true ]; then
        ssh -o ConnectTimeout=10 "{{gpu_host}}" "$vars bash -c $(printf '%q' "$remote")"
        exit
    fi
    # In the background there, in a session of its own: it outlives this ssh connection, and isaac-stop finds it as it finds
    # one started in a terminal. Its output goes to the host log; this waits until RobotHost listens on the joint port.
    sfx=""; [ "{{twin}}" = 0 ] || sfx="-{{twin}}"
    hlog="logs/isaac/jetrover-host$sfx.log"
    pid=$(ssh -o ConnectTimeout=10 "{{gpu_host}}" "mkdir -p ~/logs/isaac; $vars setsid nohup bash -c $(printf '%q' "$remote") > ~/$hlog 2>&1 < /dev/null & echo \$!")
    echo "[isaac-jetrover] twin {{twin}} starting in the background on the GPU machine (pid $pid, log ~/$hlog)"
    for i in $(seq 1 96); do
        sleep 5
        state=$(ssh -o ConnectTimeout=10 "{{gpu_host}}" "if grep -q '^\[joint\] listening' ~/$hlog 2>/dev/null; then echo ready; elif kill -0 $pid 2>/dev/null; then echo starting; else echo gone; fi" || echo unknown)
        case "$state" in
            ready) ssh -o ConnectTimeout=10 "{{gpu_host}}" "grep -E '^\[(isaac-jetrover|render\] (camera|streaming))|^warning|^error|^\[joint\] listening|^\[world\]' ~/$hlog | cut -c1-200" || true
                   echo "[isaac-jetrover] twin {{twin}} is up (joint port $((6002 + 100 * {{twin}}))); stop it with just isaac-stop {{twin}}"; exit 0 ;;
            gone) echo "error: twin {{twin}} stopped while starting:" >&2; ssh -o ConnectTimeout=10 "{{gpu_host}}" "tail -30 ~/$hlog" >&2 || true; exit 1 ;;
        esac
    done
    echo "error: twin {{twin}} did not come up within 8 min (log ~/$hlog on the GPU machine); it may still be starting: just isaac-status" >&2
    exit 1

# Stop the Isaac host that `just isaac-host` or `just isaac-jetrover-host` started on the GPU machine (docs/adr/0031, 0034), from any terminal: what Enter does where it was started. RobotHost gets SIGTERM first, which it takes as Enter, so it closes its recording, and isaac-host then stops the bridge. Whatever still runs after 90 s gets SIGTERM, and after 60 s more, SIGKILL. Says which recording is newest and whether it is complete. `twin` picks the JetRover twin (docs/adr/0037 amendment 7): 0 (the default, which also stops the FR3 Duo's host if that is what runs), 1, or all. Nothing running is not an error
[group('isaac')]
isaac-stop twin="0":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{twin}}" in 0|1|all) ;; *) echo "error: twin is 0, 1 or all" >&2; exit 1 ;; esac
    remote=$(cat <<'REMOTE'
    set -euo pipefail
    {{isaac_twin_sh}}
    # Real processes only, as in isaac-host: this script's own shell, and isaac-host's, carry both command lines in their text.
    ours() { for p in $(pgrep -u "$USER" -f "$1" || true); do case "$(readlink "/proc/$p/exe" 2>/dev/null)" in *"$2"*) echo "$p" ;; esac; done; }
    alive() { for p in "$@"; do kill -0 "$p" 2>/dev/null && return 0; done; return 1; }
    gone_within() { local seconds=$1; shift; for _ in $(seq 1 "$seconds"); do alive "$@" || return 0; sleep 1; done; ! alive "$@"; }
    # One host: its RobotHost first (it closes its recording; its host recipe then stops the bridge and the renderer), then
    # whatever is left. stop_host <name> <bridge log> <recordings> <sockets> <RobotHost pids> <bridge pids> <renderer pids>
    stop_host() {
        local kind=$1 log=$2 rec=$3 socks=$4 host=$5 bridge=$6 renderer=$7
        if [ -n "$host" ]; then
            echo "[isaac-stop] the $kind's RobotHost pid" $host "on $(hostname): stopping it; it closes its recording, then its host recipe stops the bridge"
            kill -TERM $host 2>/dev/null || true
        else
            echo "[isaac-stop] the $kind's bridge or renderer (pids" $bridge $renderer ") runs without RobotHost on $(hostname): stopping it"
            kill -TERM $bridge $renderer 2>/dev/null || true
        fi
        # RobotHost waits up to 60 s for the renderer's isaac.jlog trailer before it completes the session.
        if ! gone_within 90 $host $bridge $renderer; then
            echo "[isaac-stop] still running after 90 s: SIGTERM to all of it" >&2
            kill -TERM $host $bridge $renderer 2>/dev/null || true
            if ! gone_within 60 $host $bridge $renderer; then
                echo "[isaac-stop] still running after 150 s: SIGKILL" >&2
                kill -KILL $host $bridge $renderer 2>/dev/null || true
                rm -f $socks
            fi
        fi
        echo "[isaac-stop] the $kind stopped"
        tail -n 2 "$log" 2>/dev/null | sed 's/^/[isaac-stop] bridge log: /' || true
        local last
        last=$(ls -1td "$rec"/*/ 2>/dev/null | head -1 || true)
        if [ -n "$last" ] && [ -f "$last/files.sha256" ]; then echo "[isaac-stop] newest recording, complete: $last"
        elif [ -n "$last" ]; then echo "[isaac-stop] newest recording has no files.sha256 (not completed): $last" >&2
        fi
    }
    stopped=0
    case "$TWIN" in all) twins="0 1" ;; *) twins=$TWIN ;; esac
    for n in $twins; do
        # A JetRover twin's processes all name its record control file (docs/adr/0037 amendment 7).
        twin_names "$n"
        host=$(twin_pids "$n" "Teleop[.]RobotHost[.]dll" dotnet | xargs)
        bridge=$(twin_pids "$n" "teleop_isaac[.]jetrover_bridge" python | xargs)
        renderer=$(twin_pids "$n" "teleop_isaac[.]renderer" python | xargs)
        [ -n "$host$bridge$renderer" ] || continue
        stop_host "JetRover twin $n" "$tbridge_log" "$trec" "$trelay $trelay.world" "$host" "$bridge" "$renderer"
        stopped=$((stopped + 1))
    done
    if [ "$TWIN" != 1 ]; then
        # The FR3 Duo's (isaac-host): its bridge, its renderer, and a RobotHost on the arm-server socket.
        bridge=$(ours "teleop_isaac[.]bridge" python | xargs)
        host=""; for p in $(ours "isaacsim/robothost/Teleop[.]RobotHost[.]dll" dotnet); do grep -qa -- "--arm-server-socket" "/proc/$p/cmdline" 2>/dev/null && host="$host $p"; done
        renderer=""; for p in $(ours "teleop_isaac[.]renderer" python); do grep -qa -- "fr3_duo-isaac/.active" "/proc/$p/cmdline" 2>/dev/null && renderer="$renderer $p"; done
        if [ -n "$host$bridge$renderer" ]; then
            stop_host "FR3 Duo" "$HOME/logs/isaac/bridge.log" "$HOME/data/sessions/fr3_duo-isaac" "/tmp/teleop-isaac-$USER.sock" "$(echo $host)" "$bridge" "$(echo $renderer)"
            stopped=$((stopped + 1))
        fi
    fi
    if [ "$stopped" = 0 ]; then
        what="no Isaac host of ours"; [ "$TWIN" = 1 ] && what="no JetRover twin 1"
        echo "[isaac-stop] $what is running on $(hostname)"
    fi
    left=$(ours "teleop_isaac[.](bridge|jetrover_bridge|renderer)" python | wc -l)
    [ "$left" = 0 ] || echo "[isaac-stop] still running: $left Isaac process(es) of another host (just isaac-status)"
    REMOTE
    )
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "TWIN='{{twin}}' bash -c $(printf '%q' "$remote")"

# Internal: send `scan` (a .tscan) to the GPU machine (~/isaacsim/scans/), check this commit out in ~/repos/isaac there (it must be on GitHub; refused while a twin runs another commit from it), and run `command` there, in which $scan is the file and $repo the checkout
_isaac-scan scan command:
    #!/usr/bin/env bash
    set -euo pipefail
    src="{{scan}}"; src="${src#scan=}"; src="${src/#\~/$HOME}"
    [ -f "$src" ] || { echo "error: $src not found (give a scan file, .tscan)" >&2; exit 1; }
    [ "$(head -c 4 "$src" | tr -d '\0')" = TSCN ] || { echo "error: $src is not a scan file (docs/recon-scan-format.md)" >&2; exit 1; }
    name=$(basename "$src"); case "$name" in *[!A-Za-z0-9._-]*) echo "error: the scan's file name may hold letters, digits, dots, - and _ only: $name" >&2; exit 1 ;; esac
    commit=$(just _pushed-commit)
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "mkdir -p ~/isaacsim/scans && cat > ~/isaacsim/scans/$name.new && mv ~/isaacsim/scans/$name.new ~/isaacsim/scans/$name" < "$src"
    remote=$(cat <<'REMOTE'
    set -euo pipefail
    repo=$HOME/repos/isaac; scan=$HOME/isaacsim/scans/$NAME; export repo scan
    [ -d "$repo" ] || git clone -q https://github.com/andreitimoshukcollege-del/teleoperation.git "$repo"
    other=""
    for p in $(pgrep -u "$USER" -f "teleop_isaac[.](jetrover_bridge|bridge)" || true); do case "$(readlink "/proc/$p/exe" 2>/dev/null)" in *python*) other=$p ;; esac; done
    if [ -n "$other" ] && [ "$(git -C "$repo" rev-parse HEAD 2>/dev/null)" != "$COMMIT" ]; then
        echo "error: an Isaac host (pid $other) runs from $repo at another commit: stop it first (just isaac-scan-stop, or just isaac-stop all)" >&2; exit 1
    fi
    cd "$repo" && git fetch -q origin && git checkout -q "$COMMIT" && echo "[isaac-scan] repo at $(git log --oneline -1)"
    eval "$COMMAND"
    REMOTE
    )
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "NAME='$name' COMMIT='$commit' COMMAND=$(printf '%q' {{quote(command)}}) bash -c $(printf '%q' "$remote")"

# A scanned table in Isaac Sim for the headset (docs/adr/0041; at home: docs/scan-sim-practice.md): sends `scan` (a .tscan with physics blocks) to the GPU machine and starts there, in the background, the Isaac bridge with the scan's shapes and RobotHost serving that scan, on the headset's usual ports (6000, 6002, 6005, 6006, 6010). Returns once both are up. Refuses when a port is taken (a twin runs) or the scan has no blocks. No cameras and no RECORD takes; sessions go to ~/data/sessions/jetrover-isaac-scan. No real robot moves. The live scan with it, which looks at the real table and puts right in the simulation what changed there: `live=recording from=<folder> after=<still>` plays recordings, `live=robot` takes the robot's two fixed cameras (never run at the robot yet; host= as elsewhere; from= only when the scan's run is not in ~/analysis/recon-runs). Those folders are on the GPU machine, and RECON_GPU_ENV is as for `just recon-scan`; it then ends with a line that begins with ready. As the copy beside the robot (docs/scan-sim-practice.md, "Beside the robot"), with live=robot: `beside=twin set=<folder of the simulated table> [seed=1] [data=<folder>]` starts a second simulated world that plays the robot, on ports 100 higher, and `beside=robot` is for the robot itself (never run there yet). `just isaac-scan-stop` stops all of it
[group('isaac')]
[positional-arguments]
isaac-scan-host scan *args:
    #!/usr/bin/env bash
    set -euo pipefail
    shift
    live="" from="" after="" host=auto more="" beside="" set="" seed="" data=""
    for kv in "$@"; do
        case "$kv" in
            live=*) live="${kv#live=}" ;; from=*) from="${kv#from=}" ;; after=*) after="${kv#after=}" ;; host=*) host="${kv#host=}" ;;
            beside=*) beside="${kv#beside=}" ;; set=*) set="${kv#set=}" ;; seed=*) seed="${kv#seed=}" ;; data=*) data="${kv#data=}" ;;
            *) echo "error: isaac-scan-host takes a scan and live= from= after= host= beside= set= seed= data=, got '$kv'" >&2; exit 1 ;;
        esac
    done
    case "$beside" in
        "") ;; twin|robot) [ "$live" = robot ] || { echo "error: beside= goes with live=robot" >&2; exit 1; } ;;
        *) echo "error: beside= is twin or robot, not '$beside'" >&2; exit 1 ;;
    esac
    if [ "$beside" = twin ]; then [ -n "$set" ] || { echo "error: beside=twin needs set=, the simulated table's folder on the GPU machine (docs/scan-sim-practice.md)" >&2; exit 1; }
    elif [ -n "$set$seed$data" ]; then echo "error: set=, seed= and data= belong to the second table: say beside=twin too" >&2; exit 1; fi
    case "$live" in
        "") [ -z "$from$after" ] || { echo "error: from= and after= belong to the live scan: say live=recording or live=robot too" >&2; exit 1; } ;;
        recording) [ -n "$from" ] && [ -n "$after" ] || { echo "error: live=recording needs from= and after=, folders on the GPU machine (docs/scan-sim-practice.md)" >&2; exit 1; } ;;
        robot) [ -z "$after" ] || { echo "error: after= goes with live=recording" >&2; exit 1; }
            [ "$beside" = twin ] || { address=$(just _robot-host "$host"); more=" --live-source $(printf %q "jetson@$address")"; } ;;
        *) echo "error: live= is recording or robot, not '$live'" >&2; exit 1 ;;
    esac
    [ -z "$live" ] || more="$more --live $live"
    [ -z "$from" ] || more="$more --live-from $(printf %q "${from#gpu:}")"
    [ -z "$after" ] || more="$more --live-after $(printf %q "${after#gpu:}")"
    [ -z "$beside" ] || more="$more --beside $beside"
    # A folder without / at its start is counted from the home folder there, as for from=
    [ -z "$set" ] || { set="${set#gpu:}"; case "$set" in /*) more="$more --set $(printf %q "$set")" ;; *) more="$more --set \"\$HOME\"/$(printf %q "$set")" ;; esac; }
    [ -z "$seed" ] || more="$more --seed $(printf %q "$seed")"
    env=""; [ -z "$live" ] || [ -z "${RECON_GPU_ENV:-}" ] || env="RECON_GPU_ENV=$(printf %q "$RECON_GPU_ENV") "
    [ -z "$data" ] || env="DATA=$(printf %q "$data") $env"
    just _isaac-scan "{{scan}}" "$env"'"$repo/robot/isaac/scan_host.sh" start "$scan"'"$more"
    [ -z "$beside" ] || exit 0       # its last line says what the headset needs
    echo "[isaac-scan] now the headset: just push-galaxy-config <address> true false sim, then restart the sim app. <address>: the GPU machine's on the headset's network, or this PC's Wi-Fi address with just isaac-relay running"

# Stop what `just isaac-scan-host` started on the GPU machine, and nothing else: RobotHost first, which closes its recording, then the live scan if it runs, then the Isaac bridge
[group('isaac')]
isaac-scan-stop:
    ssh -o ConnectTimeout=10 "{{gpu_host}}" 'bash ~/repos/isaac/robot/isaac/scan_host.sh stop'

# The whole chain of a scanned table without a headset (robot/isaac/scan_chain_check.sh), on the GPU machine: starts what isaac-scan-host starts, on ports from 6300 so that a running twin is not disturbed, and lets a stand-in for the headset fetch the scan, push a thing the way the app does and ask for RESET. The last line is PASS, FAIL, or NOTHING TO PUSH (exit 3) when no thing of that table is in a hand's reach; about 3 min. Logs and figures stay in ~/analysis/scan-chain/<time> there
[group('isaac')]
isaac-scan-check scan:
    @just _isaac-scan "{{scan}}" '"$repo/robot/isaac/scan_chain_check.sh" "$scan" "$HOME/analysis/scan-chain/$(date +%Y%m%dT%H%M%S)"'

# The Isaac bridge's plain-Python tests (robot/isaac/tests): its copies of the arm-server wire and the shaper against their golden files, and the profile's motor order. No Isaac needed. Needs `just trainer-setup` (its numpy and pytest)
[group('isaac')]
isaac-bridge-test:
    #!/usr/bin/env bash
    set -euo pipefail
    PY=$(just _trainer-python)
    cd robot/isaac
    "../../$PY" -m pytest -q -p no:cacheprovider tests

# Rewrite robot/isaac/golden/arm-server-wire-v1.json from RobotHost's codec (after a deliberate change to ArmServerWire.cs); then change robot/isaac/teleop_isaac/wire.py until just isaac-bridge-test passes
[group('isaac')]
gen-arm-server-golden:
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.RobotHost.Tests --filter "FullyQualifiedName~ArmServerWireTests.TheIsaacBridgesGoldenFile_IsWhatThisCodecWrites"

# Rewrite robot/recon/golden/scan-v1.tscan and scan-v1.json (the headset scan file, docs/recon-scan-format.md) from robot/recon/teleop_recon/scan_file.py, after a deliberate change to the format; then change core/Teleop.Core/Reconstruction until `dotnet test --filter ReconScan` passes
[group('checks')]
gen-recon-scan-golden:
    cd robot/recon && python3 -m teleop_recon.scan_file golden golden

# The scene scan's Python tests (robot/recon, docs/adr/0040 amendment 3): the scan file's writer, reader, version 0 converter and golden (standard library), and the scan build's CPU tests on synthetic scenes (calibration reader, twin take reader, depth filters, fusion, support planes, object clusters, held-out fits, atlas, export), which need robot/recon/requirements-test.txt: in robot/recon/.venv when it exists (`just recon-setup local`), else python3. Refuses, and says so, when those packages are missing. `just recon-test false` runs the scan file's tests and the robot link's (the recon wire's golden, the robot's recon folder, docs/recon-scan-delivery.md) alone, standard library only, anywhere
[group('checks')]
recon-test build="true":
    #!/usr/bin/env bash
    set -euo pipefail
    cd robot/recon
    build="{{build}}"; build="${build#build=}"
    if [ "$build" = "false" ]; then
        python3 -m unittest discover -s tests -p 'test_scan_file*.py' -v
        exec python3 -m unittest discover -s tests -p 'test_robot_link*.py' -v
    fi
    py=python3; [ -x .venv/bin/python ] && py=.venv/bin/python
    if ! "$py" -c 'import numpy, scipy, cv2, torch, open3d, pytest' 2>/dev/null; then
        echo "error: the scan build's tests need robot/recon/requirements-test.txt ($py lacks some): just recon-setup local, or just recon-test false for the scan file's tests alone" >&2
        exit 1
    fi
    exec "$py" -m pytest -q -p no:cacheprovider tests

# The scene watch (docs/recon-scan-watch.md), attached on this PC (the RTX 4060 laptop; never detached on the GPU machine): watches the robot's two Femto Bolts through CameraHost's observer role (2 fps each, never displacing the headset) and the arm through RobotHost's joint observer port, compares them with the scan RobotHost offers (fetched over the scan port and sha256-checked) and with the live view, and writes watch.json to the robot's ~/recon at least every 4 s (the headset shows Watching, SceneChanged, ScanNeeded). With the headset's AUTO on (RobotHost's auto_rescan), a change that has persisted 10 s with the arm idle 5 s starts a 5 s countdown (AutoRescanSoon) that any arm motion or AUTO off cancels, then runs `just recon-rescan auto=watch why=...`; `auto=off` never re-scans, `rescan=dry` only logs it. A new place is reported, never acted on: the session-start flow (`just recon-scan`) waits for the operator. Calibration from $RECON_SESSION_DIR/calib.json (default ~/recon-session) unless `calib` is given. `twin=N` watches Isaac twin N on the GPU machine instead (ports 100·N up, its recon folder ~/data/recon/jetrover-isaac[-twinN]). Moves nothing. Needs robot/recon/.venv (`just recon-setup local`). Enter stops
[group('robot: checks and diagnostics (nothing moves)')]
[positional-arguments]
recon-watch *args:
    #!/usr/bin/env bash
    set -euo pipefail
    host=auto twin="" calib="" auto=obey rescan="just recon-rescan auto=watch" seconds=0
    for kv in "$@"; do
        case "$kv" in
            host=*) host="${kv#host=}" ;; twin=*) twin="${kv#twin=}" ;; calib=*) calib="${kv#calib=}" ;;
            auto=*) auto="${kv#auto=}" ;; rescan=*) rescan="${kv#rescan=}" ;; seconds=*) seconds="${kv#seconds=}" ;;
            *) echo "error: recon-watch takes host= twin= calib= auto= rescan= seconds=, got '$kv'" >&2; exit 1 ;;
        esac
    done
    case "$auto" in obey|off) ;; *) echo "error: auto must be obey or off, got '$auto'" >&2; exit 1 ;; esac
    case "$seconds" in ''|*[!0-9.]*) echo "error: seconds must be a number, got '$seconds'" >&2; exit 1 ;; esac
    args=()
    [ -n "$calib" ] && args+=(--calib "$(cd "{{invocation_directory()}}" && realpath "$calib")")
    py=$(command -v python3); [ -x robot/recon/.venv/bin/python ] && py=$PWD/robot/recon/.venv/bin/python
    if ! "$py" -c 'import numpy, cv2, torch' 2>/dev/null; then
        echo "error: the scene watch needs robot/recon/requirements-test.txt ($py lacks numpy, cv2 or torch): just recon-setup local" >&2
        exit 1
    fi
    if [ -n "$twin" ]; then
        case "$twin" in *[!0-9]*) echo "error: twin must be a number, got '$twin'" >&2; exit 1 ;; esac
        gpu="{{gpu_host}}"; addr="${gpu#*@}"; off=$((100 * twin))
        tdata=""; [ "$twin" = 0 ] || tdata="-twin$twin"
        args+=(--host "$addr" --recon "$gpu" --recon-dir "~/data/recon/jetrover-isaac$tdata" \
               --cam left=$((6008 + off)) --cam right=$((6009 + off)) --joint-port $((6010 + off)) --scan-port $((6006 + off)))
    else
        args+=(--host "$(just _robot-host "$host")")
    fi
    # from the repo root, where `just recon-rescan` runs
    exec env PYTHONPATH="$PWD/robot/recon" "$py" -m teleop_recon watch live "${args[@]}" \
        --auto "$auto" --rescan-cmd "$rescan" --seconds "$seconds"

# NOT YET RUN AGAINST THE ROBOT. The live scan from the robot's own cameras (docs/adr/0040 amendment 21): follows a scanned table with both fixed Femtos and writes live.jsonl (docs/recon-live-format.md) until Ctrl+C -- moves nothing, starts and stops nothing on the robot. Runs on this machine, which needs a GPU, the recon environment, an ssh key for the robot, and the scan's own files: `just recon-live scan=scan.tscan calib=calib.json before=<the still the scan was made from> out=live.jsonl`. On the robot it needs femtod with the depth tap (`just deploy-femtod`, `just femto-status json=true` shows depth_tap_clients) and RobotHost for the arm's joints; it can be started before them and waits. While it runs the scene watch gets no joints: RobotHost serves one observer. Optional: host= (as elsewhere), pairs= (the full scan's --pair-dir: new things get finished parts), starts= (where a simulation has the things), log= (--source-log, for measuring).
[group('robot: checks and diagnostics (nothing moves)')]
[positional-arguments]
recon-live *args:
    #!/usr/bin/env bash
    set -euo pipefail
    host=auto scan="" calib="" before="" out="" pairs="" starts="" log=""
    for kv in "$@"; do
        case "$kv" in
            host=*) host="${kv#host=}" ;; scan=*) scan="${kv#scan=}" ;; calib=*) calib="${kv#calib=}" ;; before=*) before="${kv#before=}" ;;
            out=*) out="${kv#out=}" ;; pairs=*) pairs="${kv#pairs=}" ;; starts=*) starts="${kv#starts=}" ;; log=*) log="${kv#log=}" ;;
            *) echo "error: recon-live takes scan= calib= before= out= host= pairs= starts= log=, got '$kv'" >&2; exit 1 ;;
        esac
    done
    from() { (cd "{{invocation_directory()}}" && realpath "$1"); }
    args=()
    for f in scan calib before; do
        [ -n "${!f}" ] || { echo "error: recon-live needs $f=" >&2; exit 1; }
        [ -e "$(from "${!f}")" ] || { echo "error: $f=${!f}: not there" >&2; exit 1; }
        args+=("--$f" "$(from "${!f}")")
    done
    [ -n "$out" ] || { echo "error: recon-live needs out=" >&2; exit 1; }
    args+=(--out "$(from "$out")")
    [ -z "$pairs" ] || args+=(--pair-dir "$(from "$pairs")")
    [ -z "$starts" ] || args+=(--starts "$(from "$starts")")
    [ -z "$log" ] || args+=(--source-log "$(from "$log")")
    py=$(command -v python3)
    for p in "$HOME/envs/teleop-recon/bin/python" "$PWD/robot/recon/.venv/bin/python"; do [ -x "$p" ] && py=$p; done
    if ! "$py" -c 'import cv2, torch; assert torch.cuda.is_available()' 2>/dev/null; then
        echo "error: the live scan needs a GPU and robot/recon's environment ($py lacks torch with CUDA, or cv2): just recon-setup" >&2
        exit 1
    fi
    cd robot/recon
    exec "$py" -m teleop_recon live "${args[@]}" --source "jetson@$(just _robot-host "$host")"

# The scan build's Python environment (robot/recon, docs/adr/0040 amendment 3). `where=gpu` (default): on the GPU machine ($GPU_HOST), a venv of its Python 3.12 at ~/envs/teleop-recon from robot/recon/requirements.txt (CUDA 12.8 torch, open3d, transformers for SAM 2.1; about 8.5 GB), then nvdiffrast from source when a CUDA toolkit is found ($CUDA_HOME, else ~/scratch/recon-fast/cuda); refuses with under 15 GB free there. Activate it with `source ~/envs/teleop-recon/bin/activate`; SAM 2.1's weights come from $HF_HOME (download facebook/sam2.1-hiera-large once). `just recon-setup local`: robot/recon/.venv on this machine from requirements-test.txt (CPU torch), for `just recon-test`. Downloads only; touches no robot or headset
[group('checks')]
recon-setup where="gpu":
    #!/usr/bin/env bash
    set -euo pipefail
    where="{{where}}"; where="${where#where=}"
    if [ "$where" = "local" ]; then
        cd robot/recon
        python3 -m venv .venv
        .venv/bin/pip install -q --upgrade pip
        .venv/bin/pip install -r requirements-test.txt
        echo "robot/recon/.venv ready: just recon-test"
        exit 0
    fi
    [ "$where" = "gpu" ] || { echo "error: where is gpu or local, got '$where'" >&2; exit 1; }
    host="{{gpu_host}}"
    cat robot/recon/requirements.txt | ssh "$host" 'cat > /tmp/teleop-recon-requirements.txt'
    ssh "$host" 'bash -s' <<'REMOTE'
    set -euo pipefail
    free_gb=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
    if [ "$free_gb" -lt 15 ]; then echo "error: $free_gb GB free on the GPU machine; the env needs about 8.5 GB and leaves a margin" >&2; exit 1; fi
    env=$HOME/envs/teleop-recon
    mkdir -p "$HOME/envs"
    [ -x "$env/bin/python" ] || python3.12 -m venv "$env"
    "$env/bin/pip" install -q --upgrade pip
    "$env/bin/pip" install -r /tmp/teleop-recon-requirements.txt
    cuda=${CUDA_HOME:-$HOME/scratch/recon-fast/cuda}
    if [ -x "$cuda/bin/nvcc" ]; then
        CUDA_HOME=$cuda PATH=$cuda/bin:$PATH TORCH_CUDA_ARCH_LIST=12.0 "$env/bin/pip" install --no-build-isolation "git+https://github.com/NVlabs/nvdiffrast@v0.4.0"
    else
        echo "warning: no CUDA toolkit at $cuda: no nvdiffrast, the build rasterises with torch (slower)" >&2
    fi
    rm -f /tmp/teleop-recon-requirements.txt
    du -sh "$env"
    echo "env: $env (source $env/bin/activate)"
    REMOTE

# Add the physics blocks (docs/recon-scan-format.md) to a headset scan file, so that a simulation can load it as its world: `just recon-physics scan.tscan scan-physics.tscan`. The build writes them itself; this is for older scans. Writes a new file and never over an existing one. Needs numpy and scipy only
[group('checks')]
[positional-arguments]
recon-physics scan out:
    #!/usr/bin/env bash
    set -euo pipefail
    py=python3; [ -x robot/recon/.venv/bin/python ] && py=robot/recon/.venv/bin/python
    PYTHONPATH=robot/recon exec "$py" -m teleop_recon physics "$1" -o "$2"

# Do the two Femtos put a ChArUco board in the same place? `just femto-board-check ~/recon-session/calib.json recordings/depth/*-wd-board[1-6]`: a calibration, then one `just femto-record` folder per board place (a folder on this machine, or gpu:<path>). Prints for each place the rotation and the distance at the board's middle between the two Femtos, the board's own size as the depth measures it, and the difference with the calibration as given (calibrate never sees a board, so each place is one its fit did not use) and leaving one out (the Femtos' relative pose fitted to the other places alone), pass or FAIL at 1 deg and 10 mm. Exit 0 only when every place passes both; 2 over a limit, or the board's squares are more than 5 % off the board file's; 3 cannot tell (the board not found in both Femtos, no depth on it, or a single place); 1 an error. calibrate itself compares only the tilt and height of the Femtos' tables, never a turn about the vertical, so its pass is not this check. Runs in robot/recon/.venv when it has OpenCV (`just recon-setup local`), else on the GPU machine ($GPU_HOST, over the lab VPN; RECON_GPU_ENV as for just recon-scan), where the colour frames and ten depth frames of each place are copied to $BOARD_CHECK_GPU_DIR (default analysis/board-checks) and kept. The board is robot/femto/charuco-board.json; for another one add board=<file> (the same fields) after the calibration. Talks to no robot
[group('robot: checks and diagnostics (nothing moves)')]
[positional-arguments]
femto-board-check calib +recordings:
    #!/usr/bin/env bash
    set -euo pipefail
    calib=$1; shift
    [ -f "$calib" ] || { echo "error: no calibration file $calib" >&2; exit 1; }
    remote=false; board=robot/femto/charuco-board.json; recs=()
    for r in "$@"; do case "$r" in board=*) board=${r#board=} ;; *) recs+=("$r") ;; esac; done
    [ -f "$board" ] || { echo "error: no board file $board" >&2; exit 1; }
    [ ${#recs[@]} -gt 0 ] || { echo "error: no recordings" >&2; exit 1; }
    set -- "${recs[@]}"
    for r in "$@"; do
        case "$r" in gpu:*) remote=true ;; *) [ -d "$r/left" ] && [ -d "$r/right" ] || { echo "error: $r is not a femto-record folder (no left/ and right/)" >&2; exit 1; } ;; esac
    done
    py=robot/recon/.venv/bin/python
    if [ "$remote" = false ] && [ -x "$py" ] && "$py" -c 'import cv2; cv2.aruco.CharucoDetector' 2>/dev/null; then
        PYTHONPATH=robot/recon exec "$py" -m teleop_recon femto-board-check --calib "$calib" --board "$board" "$@"
    fi
    gpu() { ssh -o BatchMode=yes -o ConnectTimeout=15 "{{gpu_host}}" "$@"; }
    q() { printf '%q' "$1"; }
    dir=${BOARD_CHECK_GPU_DIR:-analysis/board-checks}/$(date -u +%Y%m%dT%H%M%SZ)-$$
    echo "on the GPU machine: ~/$dir" >&2
    gpu "mkdir -p $(q "$dir")/rec && cat > $(q "$dir")/calib.json" < "$calib" || { echo "error: the GPU machine is not reachable" >&2; exit 1; }
    tar --exclude=__pycache__ -czf - robot/recon/teleop_recon | gpu "tar -C $(q "$dir") -xzf -" || { echo "error: copying the code failed" >&2; exit 1; }
    bname=$(basename "$board")
    gpu "mkdir $(q "$dir")/board && cat > $(q "$dir/board/$bname")" < "$board" || { echo "error: copying the board file failed" >&2; exit 1; }
    args=""
    for r in "$@"; do
        case "$r" in
            gpu:*) args+=" $(q "${r#gpu:}")" ;;
            *) r=${r%/}; n=$(basename "$r")
               (shopt -s nullglob; cd "$(dirname "$r")"; tar -cf - "$n"/{left,right}/{color,calibration.json} "$n"/{left,right}/depth/00000[0-9].png) | gpu "tar -C $(q "$dir")/rec -xf -" || { echo "error: copying $r failed" >&2; exit 1; }
               args+=" \$D/rec/$(q "$n")" ;;
        esac
    done
    genv=${RECON_GPU_ENV:-}; genv=${genv#\~/}
    rc=0
    gpu "D=\$HOME/$(q "$dir"); cd
        if [ -n $(q "$genv") ]; then source $(q "$genv"); elif [ -f ~/envs/teleop-recon/bin/activate ]; then source ~/envs/teleop-recon/bin/activate;
        else echo 'error: no build environment on the GPU machine: just recon-setup gpu (or RECON_GPU_ENV=<file to source>), or just recon-setup local' >&2; exit 1; fi
        PYTHONPATH=\$D/robot/recon exec python -m teleop_recon femto-board-check --calib \$D/calib.json --board \$D/$(q "board/$bname") --out \$D/result.json$args" || rc=$?
    # ssh's own failure is 255: an error, like any code the check does not use
    case $rc in 0|1|2|3) exit $rc ;; *) echo "error: the check did not finish (exit $rc)" >&2; exit 1 ;; esac

# The scene scan from start to finish, on the REAL robot (docs/recon-scan-delivery.md section 8, docs/adr/0040 amendment 3): the wrist camera's scan plan for approval (just scan-preview; type yes), then waits up to 3 min while a headset holds the joint port (D1: the headset shows "close the headset app"), then the arm parked at its rest pose (just robot-on, then just robot-off: out of the Femtos' view, torque off; park=false leaves it), then a 20 s Femto still with the arm's joints from the observer port (it stops there if a Femto recorded no depth), the Femtos recording while the arm sweeps the wrist camera (just scan-take recon-scan), the take fetched from the robot, the recordings to the GPU machine, calibrate (exit 2, a Femto failed or the two are apart: built anyway with a Warning; 3: stops, WristCalibFailed; 4: a note), the build, and just recon-deliver. The Femtos record through the robot's femtod when it answers (`femtoctl record`, out_fps 5; the camera senders keep streaming), else through just femto-record (dabai=false; the senders stop meanwhile). The GPU machine is prepared while the cameras record; one shared ssh connection per host; the build goes to the build's warm server when one runs with this code (just recon-warm, or just recon-serve's). Every stage writes the robot's ~/recon/pipeline.json, which the headset shows. MOVES THE REAL ARM after the yes: someone watching, the space clear. Arguments are key=value: from=<still>,<sweep>[,<take>] builds from recordings already made (local folders, or gpu:<path> on the GPU machine) with no preview, wait or capture, for headless runs; speed= seconds= object_height_cm= camera_mount= (the plan's; the mount defaults to the wrist camera's measured pose in robot/recon/teleop_recon/calib/data/jetrover-robot.json), still_s=20 sweep_s=110 depth_mode=wfov_binned (the Femtos'; femtod's mode, ADR 0040 amendment 5), environment=<name>, deliver=false (build only), park=false, arm_depth=true (also the arm camera's depth map during the sweep, through femto-record dabai=depth: the Femtos' senders stop meanwhile; session default RECON_ARM_DEPTH; not run at the robot yet). The session calibration goes to $RECON_SESSION_DIR/calib.json (default ~/recon-session), the run's log, scan and timings.txt (each stage's start and length on one clock) to $RECON_SESSION_DIR/runs/. One run at a time (exit 75 when another holds the lock). The GPU machine's Python: ~/envs/teleop-recon (just recon-setup gpu) or RECON_GPU_ENV=<file to source>. More settings at the top of robot/recon/recon-run.sh
[group('robot: moves the arm (someone watching)')]
[positional-arguments]
recon-scan *args:
    bash robot/recon/recon-run.sh scan "$@"

# A re-scan with the Femtos alone (docs/recon-scan-delivery.md section 8): no arm motion. A Femto still built with the session calibration $RECON_SESSION_DIR/calib.json from the last just recon-scan (D5: younger than RECON_CALIB_MAX_AGE_H, default 12 h; without one it writes scan_needed NoSessionCalibration and exits 1), then delivered. When the robot's femtod answers, the still is `frames` frames (every `stride`-th) from femtod's ring, taken by robot/recon/rescan_still.py on the robot with the arm checked against RobotHost's joint feed (robothost.json's arm block; exit when the arm moved or reports no joints), streamed robot -> PC -> GPU machine in one pipe while the GPU machine is prepared; the camera senders keep streaming, and the arm holds still for frames/depth_fps seconds (14 s at the defaults) unless pre_max_s lets frames from before the request count while the arm was already idle. Without femtod: just femto-record as before (still_s, default 14; the senders stop meanwhile, the observer port watches the arm). The build goes to the build's warm server when one runs with this code (just recon-warm, just recon-serve's). Run by just recon-serve for the headset's RESCAN, and by Watch as `just recon-rescan auto=watch why="<text>"` (pipeline.json auto true, why as the first text). key=value: frames=70 stride=1 pre_max_s=0 depth_fps=5 (session defaults RECON_RESCAN_FRAMES, RECON_RESCAN_STRIDE, RECON_RESCAN_PRE_MAX_S, RECON_DEPTH_FPS; 70 frames is the fewest that pass the build's accuracy gate), from=<still> (a local folder or gpu:<path>; no capture), calib=<file>, still_s=, depth_mode=wfov_binned, environment=, deliver=false. Timings in the run folder's timings.txt. Exit 75 while another run holds the lock
[group('robot: checks and diagnostics (nothing moves)')]
[positional-arguments]
recon-rescan *args:
    bash robot/recon/recon-run.sh rescan "$@"

# The optional second pass over the last scan (docs/recon-scan-delivery.md section 8): a shape network on the GPU machine (net=<folder>, or RECON_SHAPE_NET) builds the things the scan doubts once more, and the new scan is delivered if one became better; nothing moves
[group('robot: checks and diagnostics (nothing moves)')]
[positional-arguments]
recon-second *args:
    bash robot/recon/recon-run.sh second "$@"

# Offer a scan file (TSCN, docs/recon-scan-format.md) to the headset through the robot (docs/recon-scan-delivery.md): copies it to the robot's ~/recon/.current.tscan.tmp, checks its sha256 there and renames it to current.tscan, which RobotHost offers within a second; keeps a copy as $RECON_SESSION_DIR/current.tscan; and, when a Galaxy XR is on USB, also pushes it there (just push-galaxy-scene; RECON_PUSH_USB=false skips). Writes pipeline.json delivering, then delivered. RECON_ROBOT_HOST=user@host or local:<dir> picks another target (default the robot, looked up). Moves nothing
[group('robot: checks and diagnostics (nothing moves)')]
recon-deliver file:
    bash robot/recon/recon-run.sh deliver "{{file}}"

# Keep the robot's recon folder listening for the headset (docs/recon-scan-delivery.md section 8): tails ~/recon/requests.log and runs just recon-rescan once per batch of RESCAN requests (a busy run, exit 75, is logged and skipped), logs auto re-scan on/off, and rewrites pipeline.json every 15 s with listening true and calibration_ready (whether a session calibration stands), so the headset offers RESCAN only while this runs. Its first argument, true (the default), also keeps the build's warm server running on the GPU machine for as long as this runs (just recon-warm with `workers` fit workers, default 1; log $RECON_SESSION_DIR/warm.log; about 3.4 GB of GPU memory once it has built), with a warm-up build at its start and after each full scan, so each re-scan's build is warm (measured 19.4-19.8 s against 35-40 s cold). Enter (or Ctrl+C) stops it and writes listening false. Moves nothing itself; with the robot's femtod the camera senders keep streaming through a re-scan, without it they stop for about 15 s
[group('robot: checks and diagnostics (nothing moves)')]
recon-serve warm="true" workers="1":
    #!/usr/bin/env bash
    set -euo pipefail
    repo=$PWD
    if [ -z "${RECON_ROBOT_HOST:-}" ]; then export RECON_ROBOT_HOST="jetson@$(just _robot-host "${JETROVER_HOST:-auto}")"; fi
    session=${RECON_SESSION_DIR:-$HOME/recon-session}; mkdir -p "$session"
    # The warm server lives as long as fd 7: when serve exits, its stdin ends and it stops.
    if [ "{{warm}}" = true ] && [ -f robot/recon/teleop_recon/warm.py ]; then exec 7> >(bash robot/recon/recon-warm.sh 1800 "{{workers}}" >> "$session/warm.log" 2>&1); fi
    cd robot/recon && PYTHONPATH=$PWD exec python3 -m teleop_recon robot-link serve --rescan-cmd "cd $(printf %q "$repo") && just recon-rescan"

# The scan build's warm server on the GPU machine for a session (docs/recon-scan-delivery.md section 8): copies this checkout's build code there and keeps `python -m teleop_recon warm serve` running in an attached ssh, with the models loaded, on $RECON_GPU_RUNS/warm/warm.sock. Every just recon-scan / recon-rescan from the same code then builds there (a re-scan 19.4-19.8 s against 35-40 s cold, measured 2026-12-17); other code builds as before. Once it answers it runs a warm-up build (the newest run's still and calibration, else the fixture saved from the last warm-up; RECON_WARMUP=off skips) and another after each full scan, so the first real re-scan does not compile. workers: the leave-one-out fit workers (default 1: re-scans as fast as with 2, 1.1 GB less; 0 is 2 s slower per re-scan; docs/recon-scan-delivery.md section 8). Stops at Enter, after idle_exit_s seconds without a build, or when the ssh drops. Holds about 1.2 GB of GPU memory before its first build and about 3.4 GB after (1 worker), and waits for RECON_GPU_MIN_FREE_MIB before each build. just recon-serve runs it itself (warm=true). Exit 3: a server already runs there. Moves nothing
[group('robot: checks and diagnostics (nothing moves)')]
recon-warm idle_exit_s="1800" workers="1":
    bash robot/recon/recon-warm.sh "{{idle_exit_s}}" "{{workers}}"

# Rewrite robot/recon/golden/recon-wire-v1.json (the scan port's and the joint observer port's messages, docs/recon-scan-delivery.md sections 4 and 5) from RobotArm's codecs, after a deliberate change to them; then change robot/recon/teleop_recon/robot_link.py until `just recon-test false` passes
[group('checks')]
gen-recon-wire-golden:
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.RobotArm.Tests --filter "FullyQualifiedName~ReconWireGoldenTests"

# Rewrite robot/recon/golden/last-look-v1.json (0x98, how old the last look at the real table is, docs/recon-scan-delivery.md section 7) from RobotArm's codec, after a deliberate change to it
[group('checks')]
gen-last-look-golden:
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.RobotArm.Tests --filter "FullyQualifiedName~LastLookGoldenTests"

# Rewrite robot/ros/src/teleop_relay/test/golden/relay-protocol-v5.json from RobotHost's RelayProtocol.cs, after a deliberate change to it; then change relay_protocol.py until its tests pass (the two deploy together)
[group('checks')]
gen-relay-golden:
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.RobotHost.Tests --filter "FullyQualifiedName~RelayProtocolGoldenTests"

# Rewrite robot/isaac/golden/camera-wire-v1.json from ADR 0014's C# camera wire (CameraChunkCodec, CameraSubscribeCodec, FramePacer), after a deliberate change; then change robot/isaac/teleop_isaac/camwire.py and camfeed.py until just isaac-bridge-test passes
[group('isaac')]
gen-camera-wire-golden:
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.CameraHost.Tests --filter "FullyQualifiedName~CameraWireGoldenTests"

# Rewrite robot/lerobot/tests/golden/camera/ from CameraHost's session writer (docs/adr/0014 amendment 3), after a deliberate change to CameraSessionWriter.cs; then change robot/lerobot/teleop_lerobot/takes.py until robot/lerobot's tests pass
[group('lerobot')]
gen-camera-session-golden:
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.CameraHost.Tests --filter "FullyQualifiedName~CameraSessionGoldenTests"

# Rewrite the golden files Core writes for Isaac and the scene file (docs/adr/0031 amendment 2, docs/adr/0032), after a deliberate change: the canonical parse of core/Scenes/fr3-duo-bench.json (robot/isaac/golden/scene-fr3-duo-bench.json), the JetRover bench's rests and spots (robot/isaac/golden/scene-rests-jetrover-bench.json, docs/adr/0037 amendment 6), the FR3 Duo's tool poses at seeded joint sets (robot/isaac/golden/fr3-duo-fk-v1.json), seed 1's object layout (core/Scenes/testdata/layout-seed1.txt), the JetRover bench's first 25 pool layouts (core/Scenes/testdata/layout-jetrover-bench.txt), the mixed scene's rules and the first 20 layouts of each mixed scene as RobotHost sends them (robot/isaac/golden/scene-rules-jetrover-mixed.json, scene-layouts-jetrover-mixed.json, docs/adr/0038), and the arm-server wire's. Then change the Python copies until `just isaac-bridge-test` passes
[group('isaac')]
gen-isaac-goldens:
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.RobotArm.Tests --filter "FullyQualifiedName~SceneDocumentTests.TheIsaacGoldenFile|FullyQualifiedName~SceneRestTests.TheRestsGoldenFile|FullyQualifiedName~Fr3FkGoldenTests|FullyQualifiedName~SceneLayoutTests.ALayoutIsFrozen|FullyQualifiedName~SceneMixedTests.TheRulesGoldenFile|FullyQualifiedName~SceneMixedTests.TheBenchsPoolLayouts"
    cd core && TELEOP_WRITE_GOLDEN=1 WSLENV="${WSLENV:+$WSLENV:}TELEOP_WRITE_GOLDEN" dotnet test Teleop.RobotHost.Tests --filter "FullyQualifiedName~WorldHostMixedTests.TheLayoutsGoldenFile"
    just gen-arm-server-golden

# How the GPU machine's Isaac Sim stands (docs/adr/0031): the version installed in our account, whether a setup is going and its log's last lines, the GPU's load (it is shared), and which Isaac hosts run: each JetRover twin (docs/adr/0037 amendment 7) with its joint port, whether it is recording and its renderer's newest health line, the FR3 Duo's host, and the scanned table's (just isaac-scan-host)
[group('isaac')]
isaac-status lines="6":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{lines}}" in *[!0-9]*|"") echo "error: lines is a number" >&2; exit 1 ;; esac
    remote=$(cat <<'REMOTE'
    {{isaac_twin_sh}}
    root=$HOME/isaacsim
    echo "installed: $(cat $root/VERSION 2>/dev/null || echo nothing yet)"
    p=$(cat $HOME/logs/isaac/setup.pid 2>/dev/null)
    if [ -n "$p" ] && kill -0 "$p" 2>/dev/null; then echo "setup: going (pid $p), venv $(du -sh $root/venv 2>/dev/null | cut -f1)"; else echo "setup: not going"; fi
    nvidia-smi --query-gpu=name,memory.used,memory.total,utilization.gpu --format=csv,noheader
    n=0; for p in $(pgrep -u "$USER" -f "teleop_isaac[.](bridge|jetrover_bridge|renderer)" || true); do case "$(readlink /proc/$p/exe 2>/dev/null)" in *python*) n=$((n+1)) ;; esac; done
    echo "isaac host: $n bridge/renderer process(es) running"
    for t in 0 1; do
        twin_names "$t"
        h=$(twin_pids "$t" "Teleop[.]RobotHost[.]dll" dotnet | wc -l)
        b=$(twin_pids "$t" "teleop_isaac[.]jetrover_bridge" python | wc -l)
        r=$(twin_pids "$t" "teleop_isaac[.]renderer" python | wc -l)
        [ $((h + b + r)) -gt 0 ] || { [ "$t" = 0 ] || continue; echo "JetRover twin 0: not running"; continue; }
        parts=(); [ "$h" -gt 0 ] && parts+=(RobotHost); [ "$b" -gt 0 ] && parts+=(bridge); [ "$r" -gt 0 ] && parts+=(renderer)
        rec=$(cat "$trec/.active" 2>/dev/null || true)
        echo "JetRover twin $t: ${parts[*]} (joint port $((6002 + toff)), takes ${ttakes/#$HOME/\~}); ${rec:+recording ${rec/#$HOME/\~}}${rec:-not recording}"
        [ "$r" -gt 0 ] && grep "^\[render\] [0-9]" "$trender_log" 2>/dev/null | tail -1 | sed "s/^/  /"
    done
    f=0; for p in $(pgrep -u "$USER" -f "teleop_isaac[.]bridge" || true); do case "$(readlink /proc/$p/exe 2>/dev/null)" in *python*) f=1 ;; esac; done
    if [ "$f" = 1 ]; then echo "FR3 Duo host: running"; grep "^\[render\] [0-9]" $HOME/logs/isaac/renderer.log 2>/dev/null | tail -1 | sed "s/^/  /"; fi
    # The scanned table (just isaac-scan-host); a checkout from before it has no such script, and then nothing of it runs.
    scan_host=$HOME/repos/isaac/robot/isaac/scan_host.sh
    if [ -f "$scan_host" ]; then echo "scanned table:"; bash "$scan_host" status | sed "s/^/  /"; fi
    echo; tail -n "$NLINES" $HOME/logs/isaac/setup.log 2>/dev/null || echo "(no setup log)"
    REMOTE
    )
    ssh -o ConnectTimeout=10 "{{gpu_host}}" "NLINES='{{lines}}' bash -c $(printf '%q' "$remote")"

# One-time local trainer venv, CPU only: the contract, the checker, the simulator and the tests (torch=true adds the CPU torch build, for smoke training and export). GPU machines use trainer/setup.sh from the packed file instead
[group('trainer')]
trainer-setup torch="false":
    #!/usr/bin/env bash
    set -euo pipefail
    cd trainer
    WIN_PY=/mnt/c/Users/andre/AppData/Local/Microsoft/WindowsApps/python.exe
    if [ -f "$WIN_PY" ]; then
        "$WIN_PY" -m venv .venv-win
        PY=./.venv-win/Scripts/python.exe
    else
        python3 -m venv .venv || { echo "python3 -m venv failed: sudo apt install python3-venv" >&2; exit 1; }
        PY=./.venv/bin/python
    fi
    "$PY" -m pip install --quiet -r requirements.txt
    if [ "{{torch}}" = "true" ]; then
        "$PY" -m pip install --quiet torch==2.14.1 --index-url https://download.pytorch.org/whl/cpu
    fi
    "$PY" -c "import numpy; print('trainer venv ready, numpy', numpy.__version__)"

# The trainer's tests (the golden-file checks of its copies of Core included). Needs `just trainer-setup`
[group('checks')]
trainer-test:
    #!/usr/bin/env bash
    set -euo pipefail
    PY=$(just _trainer-python)
    cd trainer
    "../$PY" -m pytest -q -p no:cacheprovider

# Regenerate trainer/contract/golden from Core (after changing SeededRng, the impairments, the profile catalog, ClockSync, relay-replay or the shaper), and the Isaac bridge's copy of the shaper's (robot/isaac/golden); then fix the copies until `just trainer-test` and `just isaac-bridge-test` pass
[group('trainer')]
gen-trainer-golden:
    cd core && dotnet run --project Teleop.Eval -- gen-trainer-golden
    cp trainer/contract/golden/joint-shaper-v1.json robot/isaac/golden/joint-shaper-v1.json

# Regenerate core/testdata/learned/forecast-golden-v1.json from the trainer (docs/adr/0035 N3): the causal network forecasters (persistence, rtt-half), the network block and the forecast effective times that core/Teleop.Core/Forecast/ copies. After changing trainer/armpred/net/forecast.py, features/layout.py's encode_forecast or golden_forecast.py; then fix the C# copy until `just core-check` passes. Needs `just trainer-setup`
[group('trainer')]
gen-forecast-golden:
    #!/usr/bin/env bash
    set -euo pipefail
    PY=$(just _trainer-python)
    cd trainer
    "../$PY" -m armpred golden-forecast --out ../core/testdata/learned

# Pack trainer/ into the one file the GPU machine needs: dist/armpred-<sha>.tar.gz, with a VERSION file naming the commit (and whether the tree was dirty). Unpack it there and run ./setup.sh (trainer/README.md)
[group('trainer')]
pack-trainer:
    #!/usr/bin/env bash
    set -euo pipefail
    sha=$(git rev-parse HEAD)
    dirty=false
    if [ -n "$(git status --porcelain -- trainer)" ]; then dirty=true; echo "warning: trainer/ has uncommitted changes; VERSION records dirty=true" >&2; fi
    stage=$(mktemp -d)
    trap 'rm -rf "$stage"' EXIT
    mkdir -p "$stage/armpred" dist
    (cd trainer && tar cf - --exclude='__pycache__' --exclude='*.pyc' \
        armpred contract configs tests slurm pyproject.toml requirements.txt setup.sh README.md CLAUDE.md) \
        | (cd "$stage/armpred" && tar xf -)
    printf '{"sha": "%s", "dirty": %s, "source": "pack-trainer", "packedUtc": "%s"}\n' "$sha" "$dirty" "$(date -u +%Y-%m-%dT%H:%M:%SZ)" > "$stage/armpred/VERSION"
    suffix=""; if [ "$dirty" = true ]; then suffix="-dirty"; fi
    out="dist/armpred-${sha:0:12}${suffix}.tar.gz"
    tar czf "$out" -C "$stage" armpred
    echo "$out ($(du -h "$out" | cut -f1))"

# ---- recording sessions for the trainer (docs/adr/0021; trainer/contract/SESSION_FORMAT.md) ----

robot_recordings := "/home/jetson/recordings"

# Internal: if the robot is recording an automatic session (RobotHost opened it: ~/recordings/.active-auto names the same directory as .active, docs/adr/0023 decision 4), close it and wait until RobotHost has completed it (END trailers, session.json, files.sha256). A manual session, or none, is left alone. Same steps as robot/pilot/onboard.py's close_auto_session (keep the two the same). Moves nothing
_close-auto-session host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@{{host}}" 'bash -s' <<'SH'
    set -euo pipefail
    r={{robot_recordings}}
    dir=$(cat "$r/.active" 2>/dev/null || true)
    [ -n "$dir" ] || exit 0
    [ "$(cat "$r/.active-auto" 2>/dev/null || true)" = "$dir" ] || exit 0
    echo "closing the automatic session $(basename "$dir") first (manual sessions win)" >&2
    rm -f "$r/.active"
    for i in $(seq 1 120); do [ -f "$dir/files.sha256" ] && break; sleep 0.25; done
    [ -f "$dir/files.sha256" ] || { echo "error: RobotHost did not complete $(basename "$dir") within 30 s -- just robothost-logs" >&2; exit 1; }
    for f in "$dir"/*.jlog; do printf '  %-16s %s\n' "$(basename "$f")" "$(tail -n 1 "$f")" >&2; done
    SH

# Start recording on the robot -- moves nothing. Closes an automatic session RobotHost opened first, if one is open (manual sessions win, docs/adr/0023). Writes session.json (the conditions describe the session for splits and stratification, never the model's inputs) and the control file RobotHost and the driver both watch, then checks both logs are growing. After the label and the slider (rad/s, or varied), options as key=value, e.g. `just record-start payload-100g 2.5 load=payload payload_g=100`: load (none, payload or hand), payload_g, network (the robot-side uplink profile: lan for none, or "schedule:<profile>@<s>;..." for one that changes mid-session, quoted for the ;), added_delay_ms, motion (teleop, or joint-drive:<script>), operator, notes, remote_host, remote_user
[group('robot: recording (docs/adr/0021)')]
[positional-arguments]
record-start label slider *options:
    #!/usr/bin/env bash
    set -euo pipefail
    load=none payload_g=0 network=lan added_delay_ms=0 motion=teleop operator=A notes="" remote_host="{{default_jetrover_host}}" remote_user=jetson
    # just has no keyword arguments: `load=payload` would arrive as the next positional value, so options are parsed here.
    for opt in "${@:3}"; do
        case "$opt" in
            load=*|payload_g=*|network=*|added_delay_ms=*|motion=*|operator=*|notes=*|remote_host=*|remote_user=*) printf -v "${opt%%=*}" '%s' "${opt#*=}" ;;
            *) echo "error: unknown option '$opt' (load= payload_g= network= added_delay_ms= motion= operator= notes= remote_host= remote_user=)" >&2; exit 1 ;;
        esac
    done
    case "$load" in none|payload|hand) ;; *) echo "error: load must be none, payload or hand" >&2; exit 1 ;; esac
    case "{{label}}" in *[!A-Za-z0-9._-]*) echo "error: label may hold only letters, digits, . _ -" >&2; exit 1 ;; esac
    case "$notes" in *"|"*) echo "error: notes may not hold |" >&2; exit 1 ;; esac
    host=$(just _robot-host "$remote_host")
    target="$remote_user@$host"
    id="$(date -u +%Y%m%dT%H%M%SZ)-{{label}}"
    dir="{{robot_recordings}}/jetrover/$id"
    # Manual sessions win (docs/adr/0023 decision 4): an automatic one RobotHost opened is closed first.
    just _close-auto-session "$host" "$remote_user"
    if ssh -o StrictHostKeyChecking=accept-new "$target" "test -s {{robot_recordings}}/.active"; then
        echo "error: a session is already recording ($(ssh "$target" cat {{robot_recordings}}/.active)) -- just record-stop first" >&2
        exit 1
    fi
    builds=$(ssh "$target" "cat ~/robothost_current/BUILD_INFO 2>/dev/null || echo '{}'; cat ~/teleop_ros_current/BUILD_INFO 2>/dev/null || echo '{}'")
    meta=$(BUILDS="$builds" python3 - "$id" "{{label}}" "{{slider}}" "$load" "$payload_g" "$network" "$added_delay_ms" "$motion" "$operator" "$notes" "$(sha256sum core/RobotProfiles/jetrover.json | cut -d' ' -f1)" <<'PY'
    import datetime, json, os, sys
    sid, label, slider, load, grams, network, added, motion, operator, notes, profile_sha = sys.argv[1:]
    lines = [l for l in os.environ["BUILDS"].splitlines() if l.strip()]
    builds = [json.loads(l) for l in lines] + [{}, {}]
    uplink = {"uplinkProfile": network, "uplinkSeed": 0, "addedDelayMs": float(added)}
    if network.startswith("schedule:"):
        uplink.update({"uplinkProfile": "schedule", "uplinkSchedule": network[len("schedule:"):], "uplinkSeed": 1})
    print(json.dumps({
        "format": "jetrover-session", "version": 1, "id": sid, "source": "robot", "label": label,
        "startedUtc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "conditions": {
            "speedSliderRadPerSec": slider if slider == "varied" else float(slider),
            "load": {"kind": load, "payloadGrams": float(grams)},
            "network": uplink,
            "motion": motion, "operator": operator,
        },
        "builds": {"robothost": builds[0], "driver": builds[1]},
        "robotProfileSha256": profile_sha, "notes": notes,
    }, indent=2))
    PY
    )
    ssh "$target" "mkdir -p $dir && cat > $dir/session.json" <<< "$meta"
    scp -q core/RobotProfiles/jetrover.json "$target:$dir/robot-profile.json"
    # The control file is created only if it does not exist (a hard link, which fails if it does):
    # RobotHost may have opened an automatic session since the check above, and then it is closed again.
    opened=false
    for attempt in 1 2 3; do
        if ssh "$target" "[ -s {{robot_recordings}}/.active ] || rm -f {{robot_recordings}}/.active; printf '%s\n' $dir > {{robot_recordings}}/.active.start && ln {{robot_recordings}}/.active.start {{robot_recordings}}/.active; s=\$?; rm -f {{robot_recordings}}/.active.start; exit \$s" 2>/dev/null; then
            opened=true; break
        fi
        just _close-auto-session "$host" "$remote_user"
    done
    if ! $opened; then
        echo "error: could not take the control file ($(ssh "$target" cat {{robot_recordings}}/.active 2>/dev/null)) -- just record-stop first" >&2
        exit 1
    fi
    sleep 2.5
    sizes=$(ssh "$target" "stat -c '%n %s' $dir/robothost.jlog $dir/driver.jlog 2>&1 || true")
    echo "$sizes"
    ok=true
    case "$sizes" in *"robothost.jlog"*" 0"|*"robothost.jlog'"*|*"No such file"*robothost*) echo "warning: RobotHost is not recording -- redeploy it (just deploy-robothost) so it runs with --record-control" >&2; ok=false ;; esac
    case "$sizes" in *"driver.jlog'"*|*"No such file"*driver*) echo "warning: the driver is not recording -- just deploy-ros (someone watching: it restarts the servo driver)" >&2; ok=false ;; esac
    $ok || exit 1
    if [ "${network#schedule:}" != "$network" ]; then
        # A schedule starts once the logs are open, so robothost.jlog records every change (UP).
        just uplink-schedule "${network#schedule:}" 1 "$host" "$remote_user"
    elif [ "$network" != "lan" ] && [ "$network" != "none" ]; then
        # The uplink changes once the logs are open, so robothost.jlog records the change (UP).
        just uplink-impair "$network" 1 "$host" "$remote_user"
    fi
    echo "recording $id"

# Stop the robot's recording -- moves nothing. An automatic session (docs/adr/0023) is only closed: RobotHost completes it. Otherwise removes the control file, waits for both logs' END trailers, stamps stoppedUtc, sets the session's slider from the speed its joint commands actually carried (warning when that is not what record-start was told), and writes files.sha256
[group('robot: recording (docs/adr/0021)')]
record-stop remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    ssh "$target" 'bash -s' <<'SH'
    set -euo pipefail
    control={{robot_recordings}}/.active
    [ -s "$control" ] || { echo "nothing is recording" >&2; exit 1; }
    if [ "$(cat {{robot_recordings}}/.active-auto 2>/dev/null || true)" = "$(cat "$control")" ]; then
        # An automatic session (docs/adr/0023): RobotHost completes it itself, and leaves its own uplink alone.
        dir=$(cat "$control"); rm -f "$control"
        echo "stopping the automatic session $(basename "$dir"); RobotHost completes it (the next one opens on a command after 30 s without one)"
        for i in $(seq 1 120); do [ -f "$dir/files.sha256" ] && break; sleep 0.25; done
        [ -f "$dir/files.sha256" ] || { echo "error: RobotHost did not complete it within 30 s -- just robothost-logs" >&2; exit 1; }
        for f in "$dir"/*.jlog; do printf '%-16s %s\n' "$(basename "$f")" "$(tail -n 1 "$f")"; done
        echo "stopped $(basename "$dir")"
        exit 0
    fi
    if [ -e {{robot_recordings}}/.uplink ]; then rm -f {{robot_recordings}}/.uplink; sleep 1; fi
    dir=$(cat "$control"); rm -f "$control"
    for i in $(seq 1 60); do
        done=true
        for f in robothost driver; do tail -n 1 "$dir/$f.jlog" 2>/dev/null | grep -q '^END|' || done=false; done
        # CameraHost's log, when it records (docs/adr/0014 amendment 3): it closes within half a second of the control file.
        if [ -e "$dir/camera.jlog" ]; then tail -n 1 "$dir/camera.jlog" | grep -q '^END|' || done=false; fi
        $done && break; sleep 0.25
    done
    python3 - "$dir" <<'PY'
    import datetime, json, sys
    path = sys.argv[1] + "/session.json"
    meta = json.load(open(path))
    meta["stoppedUtc"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    # The slider is what the commands carried, not what record-start was told: the headset's slider
    # rides in every joint command's speed field (motor 10, the gripper, aside; 0 means none was sent).
    # Same reading as robot/pilot/onboard.py and just recording-set-slider.
    speeds = set()
    with open(sys.argv[1] + "/robothost.jlog") as f:
        for line in f:
            if line.startswith("JC|"):
                for target in line.rstrip("\n").split("|")[6].split(";"):
                    motor, _, speed = target.split(":")
                    if motor != "10" and float(speed) > 0:
                        speeds.add(round(float(speed), 2))
    asked = meta["conditions"]["speedSliderRadPerSec"]
    if speeds:
        measured = next(iter(speeds)) if len(speeds) == 1 else "varied"
        meta["conditions"]["speedSliderRadPerSec"] = measured
        if measured != asked:
            note = f"slider from the commands: {measured} ({', '.join(str(s) for s in sorted(speeds))} rad/s); record-start was told {asked}"
            meta["notes"] = (meta["notes"] + "; " if meta.get("notes") else "") + note
            print(f"WARNING: the slider was {measured}, not {asked}: session.json says {measured}")
        else:
            print(f"slider {measured} rad/s, as asked")
    else:
        print(f"no joint commands: the slider stays {asked}, as record-start was told")
    json.dump(meta, open(path, "w"), indent=2)
    PY
    # A writer's folder (camera/: CameraHost's frames) is hashed with the logs, as SessionFinalizer does for a take.
    cd "$dir" && sha256sum session.json robot-profile.json *.jlog $(find camera -type f ! -name '*.part' 2>/dev/null | sort) > files.sha256
    for f in *.jlog; do printf '%-16s %s\n' "$f" "$(tail -n 1 "$f")"; done
    echo "stopped $(basename "$dir")"
    SH

# Record one session the arm drives itself (moves the arm; someone watching), e.g. `just record-drive steps-6 steps 6 seconds=300`: just record-start with motion=joint-drive:<script>, then just joint-drive, then its operator.jlog (every command it sent) into the session, then just record-stop. Press Enter to stop the arm where it is. The session is stopped and closed even when the drive stops early, and the recipe then exits with the drive's code. Options as key=value: seconds (300), seed (1), margin_deg (15), and any of record-start's (load, payload_g, network, notes, remote_host, remote_user). Close the headset app first
[group('robot: recording (docs/adr/0021)')]
[positional-arguments]
record-drive label script speed *options:
    #!/usr/bin/env bash
    set -euo pipefail
    seconds=300 seed=1 margin_deg=15 remote_host="{{default_jetrover_host}}" remote_user=jetson
    pass=()
    for opt in "${@:4}"; do
        case "$opt" in
            seconds=*|seed=*|margin_deg=*) printf -v "${opt%%=*}" '%s' "${opt#*=}" ;;
            remote_host=*|remote_user=*) printf -v "${opt%%=*}" '%s' "${opt#*=}" ;;
            motion=*|operator=*) echo "error: record-drive sets $opt itself (motion=joint-drive:<script>)" >&2; exit 1 ;;
            *) pass+=("$opt") ;;
        esac
    done
    case "{{script}}" in waypoints|steps|course) ;; *) echo "error: script must be waypoints, steps or course" >&2; exit 1 ;; esac
    host=$(just _robot-host "$remote_host")
    target="$remote_user@$host"
    # Built before the session opens, so the recording does not start with a compile.
    (cd core && dotnet build Teleop.Eval -nologo -v q > /dev/null)
    just record-start "{{label}}" "{{speed}}" "${pass[@]}" motion="joint-drive:{{script}}" operator=joint-drive remote_host="$host" remote_user="$remote_user"
    id=$(ssh "$target" 'basename "$(cat {{robot_recordings}}/.active)"')
    mkdir -p "recordings/.drive/$id"
    # Enter stops joint-drive, which holds the arm and exits; this script then closes the session. A Ctrl+C
    # that kills this script instead is caught here too, so the session is still closed.
    trap 'echo "interrupted: closing the session"' INT
    status=0
    (cd core && dotnet run --no-build --project Teleop.Eval -- joint-drive --script "{{script}}" --speed "{{speed}}" --seconds "$seconds" \
        --seed "$seed" --margin-deg "$margin_deg" --remote-host "$host" --confirm-hardware-motion \
        --operator-log "../recordings/.drive/$id/operator.jlog" --session-id "$id") || status=$?
    trap - INT
    if [ -s "recordings/.drive/$id/operator.jlog" ]; then
        scp -q "recordings/.drive/$id/operator.jlog" "$target:{{robot_recordings}}/jetrover/$id/operator.jlog"
    fi
    just record-stop "$host" "$remote_user"
    [ "$status" -eq 0 ] || echo "joint-drive exited $status; the session is recorded up to there" >&2
    exit "$status"

# How long and how far the REAL JetRover's arm keeps moving after its command stops mid-move (docs/adr/0038 R, item 32): MOVES THE REAL ARM. Torque on, then to the collision model's home pose (yaw 0, shoulder 60, elbow -90, wrist 30 degrees) the way joint-drive goes there, then 22 trials, 101 s in all, each swinging ONE joint from home at 0.5, 1 or 2 rad/s, stopping its command dead (as the headset's does when the clutch is let go), holding 1.5 s and returning at 0.5 rad/s: the base yaw both ways by 11, 23 and 46 degrees, the shoulder both ways by 11 and 23 (46 leaves its range), the elbow by 11 both ways and by 23 and 46 upward only, the wrist pitch both ways by 11, 23 and 46. The gripper's tip sweeps up to 26 cm sideways (the yaw at 2 rad/s) and 21 cm up and down (the elbow). Every commanded pose is inside the IK's ranges less 15 degrees and free by the collision model, which knows only the robot's own body and the floor: clear about 35 cm all round the arm, and someone watches it. Prints the trials first (nothing moves), counts down 3 s; Enter stops it where it is, as do a stall and a lost stream. Records the run as a session (record-start, record-stop) and prints each stop as measured here, with the JSON in recordings/.stop-latency/<session>.json; then `just fetch-recordings` and `python3 scripts/gpu/arm_response.py recordings/jetrover/<session> --only stops` measure the same stops on the robot's clock. `speeds` and `joints` narrow it, e.g. `just stop-latency 0.5,1 yaw,wrist`
[group('robot: recording (docs/adr/0021)')]
stop-latency speeds="0.5,1,2" joints="yaw,proximal,distal,wrist" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case "{{speeds}}" in *[!0-9.,]*|"") echo "error: speeds is a list of rad/s, e.g. 0.5,1,2" >&2; exit 1 ;; esac
    case "{{joints}}" in *[!a-z,]*|"") echo "error: joints is a list of yaw, proximal, distal, wrist" >&2; exit 1 ;; esac
    host=$(just _robot-host "{{remote_host}}")
    target="{{remote_user}}@$host"
    # Built before the session opens, so the recording does not start with a compile; then what will move, before anything does.
    (cd core && dotnet build Teleop.Eval -nologo -v q > /dev/null)
    (cd core && dotnet run --no-build --project Teleop.Eval -- stop-latency --dry-run --speeds "{{speeds}}" --joints "{{joints}}")
    just record-start stop-latency 3.8 motion=stop-latency operator=stop-latency remote_host="$host" remote_user="{{remote_user}}"
    id=$(ssh "$target" 'basename "$(cat {{robot_recordings}}/.active)"')
    mkdir -p recordings/.stop-latency
    # Enter stops the tool, which holds the arm and exits; this script then closes the session, a Ctrl+C included.
    trap 'echo "interrupted: closing the session"' INT
    status=0
    (cd core && dotnet run --no-build --project Teleop.Eval -- stop-latency --remote-host "$host" --confirm-hardware-motion \
        --speeds "{{speeds}}" --joints "{{joints}}" --json "../recordings/.stop-latency/$id.json") || status=$?
    trap - INT
    just record-stop "$host" "{{remote_user}}"
    echo "session $id; on the robot's clock: just fetch-recordings, then python3 scripts/gpu/arm_response.py recordings/jetrover/$id --only stops"
    [ "$status" -eq 0 ] || echo "stop-latency exited $status; the session is recorded up to there" >&2
    exit "$status"

# The battery voltage (mV) in the newest recorded session's driver log -- moves nothing. Empty when the log has no battery report
[group('robot: recording (docs/adr/0021)')]
recording-battery remote_host=default_jetrover_host remote_user="jetson":
    @ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        'd=$(ls -td {{robot_recordings}}/jetrover/*/ 2>/dev/null | head -1); [ -n "$d" ] && grep "^BV|" "$d/driver.jlog" 2>/dev/null | tail -1 | cut -d"|" -f3 || true'

# Record a list of sessions one after another (moves the arm; someone watching the whole time): robot/pilot/pilot-v1.txt by default, the ADR 0021 pilot hour. For each it says what a person does first (headset on, a slider value, a payload, close the app), waits for Enter, and records it with record-start/record-stop (teleop, timed) or record-drive (the arm drives itself). It stops below 11.0 V and ends with just fetch-recordings. Options as key=value: plan=<file>, from=<label> to resume there, only=teleop|drive (only=teleop, then just pilot-on-robot for the drive sessions without the laptop), remote_host
[group('robot: recording (docs/adr/0021)')]
[positional-arguments]
pilot *options:
    #!/usr/bin/env bash
    set -euo pipefail
    plan=robot/pilot/pilot-v1.txt from="" only=all remote_host="{{default_jetrover_host}}"
    for opt in "$@"; do
        case "$opt" in
            plan=*|from=*|only=*|remote_host=*) printf -v "${opt%%=*}" '%s' "${opt#*=}" ;;
            *) echo "error: unknown option '$opt' (plan= from= only= remote_host=)" >&2; exit 1 ;;
        esac
    done
    python3 robot/pilot/pilot.py "$plan" --from "$from" --only "$only" --host "$remote_host"

# Publish joint-drive (Teleop.Eval, linux-arm64) to the Jetson as ~/jointdrive_current, for just pilot-on-robot -- moves nothing and restarts nothing: RobotHost and the driver keep running. Ends with a dry run on the robot to show it starts
[group('robot: deploy and restart (someone at the robot)')]
deploy-joint-drive remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    target="{{remote_user}}@$host"
    cd core
    remote_dir="jointdrive_deploy_$(date +%Y%m%d-%H%M%S)"
    # Relative, as deploy-robothost's: the Windows dotnet does not resolve a WSL absolute path.
    publish_dir="_scratch_publish"
    archive=$(mktemp -u --suffix=.tar.gz)
    trap 'rm -f "$archive"; rm -rf "$publish_dir"' EXIT
    rm -rf "$publish_dir"
    echo "Publishing Teleop.Eval (joint-drive) for linux-arm64..." >&2
    dotnet publish Teleop.Eval -c Release -r linux-arm64 --self-contained false -f net8.0 -o "$publish_dir" -nologo -v q
    printf '{"sha": "%s", "dirty": %s}\n' "$(git rev-parse HEAD)" "$([ -n "$(git status --porcelain --untracked-files=no -- .)" ] && echo true || echo false)" > "$publish_dir/BUILD_INFO"
    tar czf "$archive" -C "$publish_dir" .
    scp -q -o StrictHostKeyChecking=accept-new "$archive" "$target:/tmp/$remote_dir.tar.gz"
    ssh "$target" "mkdir -p ~/$remote_dir && tar xzf /tmp/$remote_dir.tar.gz -C ~/$remote_dir && rm /tmp/$remote_dir.tar.gz && ln -sfn ~/$remote_dir ~/jointdrive_current && \
        echo \"jointdrive_current -> $remote_dir: \$(cat ~/jointdrive_current/BUILD_INFO)\" && \
        ~/.dotnet/dotnet ~/jointdrive_current/Teleop.Eval.dll joint-drive --script steps --speed 1 --seconds 10 --dry-run | tail -1"

# Record a plan's drive sessions on the robot itself, so the laptop can close (moves the arm; someone watches it the WHOLE time). The plan is robot/pilot/pilot-v2.txt, the course pilot, unless plan= says otherwise; every run draws new moves (variant=, from its start time); joint-drive switches torque on first and frees an arm resting on its support; after a clean run the arm parks and relaxes (relax=false: it holds). Copies robot/pilot (and the robot profile record-start uses) to the Jetson and starts robot/pilot/onboard.py there, detached. It runs every drive: session back to back, joint-drive talking to RobotHost over loopback (so no Wi-Fi in these sessions; their notes say so), rests rest_s between sessions, stops below 11.0 V and after any session that ends early. Teleop sessions need the laptop: just pilot only=teleop. Stop: just pilot-stop from any machine, or the robot's power switch. Watch: just pilot-status. Needs just deploy-joint-drive first. Options as key=value: plan=<file>, from=<label>, rest_s (60), start_delay_s (30), remote_host
[group('robot: recording (docs/adr/0021)')]
[positional-arguments]
pilot-on-robot *options:
    #!/usr/bin/env bash
    set -euo pipefail
    # variant: mixed into every drive session's seed, so each run draws new moves; a new one every run
    # (its start time) unless given, and variant=<one from a session's notes> repeats that run.
    # The course pilot by default (2026-10-28); plan=robot/pilot/pilot-v1.txt is the pilot hour's drives.
    # relax=false leaves the arm holding at the end instead of parking it and switching torque off.
    plan=robot/pilot/pilot-v2.txt from="" rest_s=60 start_delay_s=30 remote_host="{{default_jetrover_host}}" variant="$(date -u +%Y%m%dT%H%M%SZ)" relax=true
    for opt in "$@"; do
        case "$opt" in
            plan=*|from=*|rest_s=*|start_delay_s=*|remote_host=*|variant=*|relax=*) printf -v "${opt%%=*}" '%s' "${opt#*=}" ;;
            *) echo "error: unknown option '$opt' (plan= from= rest_s= start_delay_s= remote_host= variant= relax=)" >&2; exit 1 ;;
        esac
    done
    case "$relax" in true) relax_arg="" ;; false) relax_arg="--no-relax" ;; *) echo "error: relax must be true or false" >&2; exit 1 ;; esac
    case "$variant" in *[!A-Za-z0-9._-]*|"") echo "error: variant must be letters, digits, . _ or -" >&2; exit 1 ;; esac
    echo "pilot variant $variant (every session's moves are new; variant=$variant repeats them)"
    host=$(just _robot-host "$remote_host")
    target="jetson@$host"
    # Fail fast when the robot is off or off the network, instead of waiting for TCP's own timeout.
    if ! ssh -o ConnectTimeout=10 -o BatchMode=yes "$target" true 2>/dev/null; then
        echo "error: the robot does not answer at $host (is it on, and on the network? just robot-ip): nothing was started" >&2; exit 1
    fi
    built=$(ssh "$target" 'cat ~/jointdrive_current/BUILD_INFO 2>/dev/null' || true)
    [ -n "$built" ] || { echo "error: joint-drive is not on the robot: just deploy-joint-drive" >&2; exit 1; }
    case "$built" in *"$(git rev-parse HEAD)"*) ;; *) echo "warning: the robot's joint-drive ($built) is not this checkout's $(git rev-parse --short HEAD): just deploy-joint-drive to update it" >&2 ;; esac
    if ssh "$target" 'p=$(cat ~/recordings/.pilot-onboard.pid 2>/dev/null) && kill -0 "$p" 2>/dev/null'; then
        echo "error: an onboard pilot is already running: just pilot-status, or just pilot-stop" >&2; exit 1
    fi
    dest="pilot_$(date +%Y%m%d-%H%M%S)"
    ssh "$target" "mkdir -p ~/$dest ~/recordings && rm -f ~/recordings/.pilot-stop"
    scp -q robot/pilot/pilot.py robot/pilot/onboard.py "$plan" core/RobotProfiles/jetrover.json "$target:$dest/"
    ssh "$target" "cd ~/$dest && setsid nohup python3 -u onboard.py '$(basename "$plan")' --profile jetrover.json --from '$from' \
        --rest '$rest_s' --start-delay '$start_delay_s' --variant '$variant' $relax_arg > ~/recordings/pilot-onboard.log 2>&1 < /dev/null & echo \$! > ~/recordings/.pilot-onboard.pid"
    sleep 3
    ssh "$target" 'cat ~/recordings/pilot-onboard.log'
    echo
    echo "Running on the robot ($host), detached: the laptop can close. Someone stays with the arm."
    echo "  watch: just pilot-status     stop: just pilot-stop (or the power switch)     afterwards: just fetch-recordings"

# What the onboard pilot is doing -- moves nothing: whether it runs, the end of its log, and what is recording
[group('robot: recording (docs/adr/0021)')]
pilot-status lines="25" remote_host=default_jetrover_host:
    @ssh "jetson@$(just _robot-host "{{remote_host}}")" 'p=$(cat ~/recordings/.pilot-onboard.pid 2>/dev/null); \
        if [ -n "$p" ] && kill -0 "$p" 2>/dev/null; then echo "onboard pilot: running (pid $p)"; else echo "onboard pilot: not running"; fi; \
        echo "recording now: $(cat ~/recordings/.active 2>/dev/null || echo nothing)"; echo; tail -n {{lines}} ~/recordings/pilot-onboard.log 2>/dev/null || echo "(no log yet)"'

# Stop the onboard pilot: joint-drive holds the arm where it is at once, the session is closed, and no other starts. Waits up to 30 s for it to finish, then shows its log
[group('robot: recording (docs/adr/0021)')]
pilot-stop remote_host=default_jetrover_host:
    @ssh "jetson@$(just _robot-host "{{remote_host}}")" 'touch ~/recordings/.pilot-stop; p=$(cat ~/recordings/.pilot-onboard.pid 2>/dev/null); \
        for i in $(seq 1 60); do { [ -n "$p" ] && kill -0 "$p" 2>/dev/null; } || break; sleep 0.5; done; \
        if [ -n "$p" ] && kill -0 "$p" 2>/dev/null; then echo "still running after 30 s: just pilot-status"; else echo "stopped"; fi; \
        tail -n 8 ~/recordings/pilot-onboard.log 2>/dev/null; rm -f ~/recordings/.pilot-stop'

# Impair the robot's uplink: joint commands reach the arm through a Core network profile (e.g. `just uplink-impair 150ms-20j-0.5loss`), or `none` to stop. The arm then really receives late and lossy commands, so someone watches. RobotHost must have been deployed with --uplink-control (just deploy-robothost)
[group('robot: recording (docs/adr/0021)')]
uplink-impair profile seed="1" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    if [ "{{profile}}" = "none" ] || [ "{{profile}}" = "lan" ]; then
        ssh "$target" "rm -f {{robot_recordings}}/.uplink"
    else
        ssh "$target" "mkdir -p {{robot_recordings}} && printf '%s %s\n' '{{profile}}' '{{seed}}' > {{robot_recordings}}/.uplink"
    fi
    sleep 1
    ssh "$target" "journalctl -u teleop-robothost --no-pager -n 20 | grep '\[uplink\]' | tail -2" || true

# Impair the robot's uplink on a schedule that changes by itself (docs/adr/0021 decision 13), e.g. `just uplink-schedule "lan@0;150ms-20j-0.5loss@45;lan@90;50ms-5j@135"`: Core profiles from offsets in seconds, switched by RobotHost on time (what a profile held still arrives), each switch logged as UP. The arm then really receives late and lossy commands, so someone watches. `just uplink-impair none` stops it. RobotHost must have been deployed with --uplink-control (just deploy-robothost)
[group('robot: recording (docs/adr/0021)')]
uplink-schedule spec seed="1" remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    case '{{spec}}' in *[!A-Za-z0-9.@\;_-]*|"") echo "error: spec is <profile>@<seconds>;... (named Core profiles)" >&2; exit 1 ;; esac
    case '{{seed}}' in *[!0-9]*|"") echo "error: seed is a whole number" >&2; exit 1 ;; esac
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    ssh "$target" "mkdir -p {{robot_recordings}} && printf '%s %s %s\n' schedule '{{seed}}' '{{spec}}' > {{robot_recordings}}/.uplink"
    sleep 1
    ssh "$target" "journalctl -u teleop-robothost --no-pager -n 20 | grep '\[uplink\]' | tail -3" || true

# Mark a moment in the running session (e.g. `just record-mark "payload on"`) -- moves nothing. Written over SSH on the Jetson's own clock: anything sending on UDP 6002 would steal the joint-state stream
[group('robot: recording (docs/adr/0021)')]
record-mark text remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    ssh "$target" "python3 - '{{text}}'" <<'PY'
    import hashlib, os, sys, time
    text = sys.argv[1].replace("|", "/").replace("\n", " ")
    now = time.monotonic_ns()
    control = "{{robot_recordings}}/.active"
    directory = open(control).read().strip() if os.path.exists(control) else ""
    if not directory:
        sys.exit("nothing is recording")
    path = os.path.join(directory, "marks.jlog")
    lines = []
    if os.path.exists(path):
        lines = open(path).read().splitlines()[:-1]  # drop the trailer; it is rewritten below
    else:
        lines = ["JSES|1|marks|1000000000|CLOCK_MONOTONIC|" + os.path.basename(directory.rstrip("/"))]
    lines.append("MK|%d|%s" % (now, text))
    body = "".join(l + "\n" for l in lines).encode("ascii")
    with open(path + ".tmp", "wb") as f:
        f.write(body + ("END|%d|0|%s\n" % (len(lines) - 1, hashlib.sha256(body).hexdigest())).encode("ascii"))
    os.replace(path + ".tmp", path)
    print("marked:", text)
    PY

# List the sessions on the robot, their sizes, and whether each log was closed -- moves nothing
[group('robot: recording (docs/adr/0021)')]
robot-recordings remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        'echo "recording now: $(cat {{robot_recordings}}/.active 2>/dev/null || echo nothing)"; \
         for d in {{robot_recordings}}/jetrover/*/; do [ -d "$d" ] || continue; \
           closed=$(for f in "$d"*.jlog; do tail -n 1 "$f" | grep -q "^END|" && echo -n "+" || echo -n "-"; done); \
           printf "%-60s %6s  logs closed: %s\n" "$(basename "$d")" "$(du -sh "$d" | cut -f1)" "$closed"; done; \
         df -h {{robot_recordings}} | tail -1'

# The headset's takes on the robot (docs/adr/0033 amendment 1): the scenario list the headset shows, then per scenario each take's size, whether RobotHost completed it (files.sha256), and how many camera frames it holds; then the disk. Touches nothing
[group('robot: recording (docs/adr/0021)')]
robot-scenarios remote_host=default_jetrover_host remote_user="jetson":
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" \
        'root={{robot_recordings}}/scenarios; echo "scenario list ($root/scenarios.txt):"; \
         if [ -f "$root/scenarios.txt" ]; then sed -e "s/#.*//" -e "/^[[:space:]]*$/d" -e "s/^/  /" "$root/scenarios.txt"; else echo "  (none yet: RobotHost writes a starter list once it runs with --scenarios)"; fi; \
         echo "recording now: $(cat {{robot_recordings}}/.active 2>/dev/null || echo nothing)"; \
         for d in "$root"/*/*-take*/; do [ -d "$d" ] || continue; \
           frames=$(grep -c "^VF" "$d"camera.jlog 2>/dev/null || echo 0); \
           printf "%-50s %6s  %-10s %6s camera frames\n" "${d#$root/}" "$(du -sh "$d" | cut -f1)" "$([ -f "$d"files.sha256 ] && echo complete || echo open)" "$frames"; done; \
         df -h {{robot_recordings}} | tail -1'

# Set the scenario list the headset shows on the real robot (docs/adr/0033 amendment 1) from a file here, e.g. `just robot-scenarios-set my-scenarios.txt`: one scenario a line, `name | what the operator does`, `#` starts a comment; a name is 1 to 24 letters, digits, '.', '_' or '-' (not starting with '_' or '.') and names the folder its takes go in; at most 16. The file is checked against RobotHost's own rules first and refused if a line would be skipped; then it replaces ~/recordings/scenarios/scenarios.txt on the robot in one step, the old one kept as scenarios.txt.prev. The headset shows the new list within a few seconds. Moves nothing
[group('robot: recording (docs/adr/0021)')]
robot-scenarios-set file remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    [ -f "{{file}}" ] || { echo "error: no file {{file}}" >&2; exit 1; }
    # RobotHost's rules (core/Teleop.RobotHost/Recording/ScenarioList.cs), so a typo is caught here, not at the robot.
    python3 - "{{file}}" <<'PY'
    import re, sys
    names, problems = [], []
    for i, raw in enumerate(open(sys.argv[1], encoding="utf-8").read().replace("\r\n", "\n").split("\n"), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        name = line.split("|", 1)[0].strip()
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9._-]{0,23}", name):
            problems.append(f"line {i}: '{name}' is not a scenario name (1 to 24 letters, digits, '.', '_', '-'; not starting with '_' or '.')")
        elif name.lower() in (n.lower() for n in names):
            problems.append(f"line {i}: '{name}' is already in the list")
        elif len(names) == 16:
            problems.append(f"line {i}: more than 16 scenarios; '{name}' and the rest would be left out")
        else:
            names.append(name)
    if problems:
        print("error: RobotHost would skip these lines:\n  " + "\n  ".join(problems), file=sys.stderr)
        sys.exit(1)
    if not names:
        print("error: no scenarios in the file (RobotHost would show only free-play)", file=sys.stderr)
        sys.exit(1)
    print(f"{len(names)} scenario(s): {', '.join(names)}")
    PY
    target="{{remote_user}}@$(just _robot-host "{{remote_host}}")"
    ssh -o StrictHostKeyChecking=accept-new "$target" 'r={{robot_recordings}}/scenarios; mkdir -p "$r"; cat > "$r/scenarios.txt.tmp" && \
        { [ ! -f "$r/scenarios.txt" ] || cp -p "$r/scenarios.txt" "$r/scenarios.txt.prev"; } && mv "$r/scenarios.txt.tmp" "$r/scenarios.txt" && \
        echo "[robot] $r/scenarios.txt replaced$([ -f "$r/scenarios.txt.prev" ] && echo "; the previous list is scenarios.txt.prev")"' < "{{file}}"

# Copy new sessions from the robot into recordings/jetrover/ (gitignored; archive them to a GitHub Release), never overwriting one already here, then check each new one
[group('robot: recording (docs/adr/0021)')]
fetch-recordings remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    host=$(just _robot-host "{{remote_host}}")
    mkdir -p recordings/jetrover
    before=$(ls recordings/jetrover)
    # Not the session recording now, nor an automatic one RobotHost has closed but not yet completed
    # (docs/adr/0023): --ignore-existing would keep their half-written files here for good.
    skip=$(ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$host" 'r={{robot_recordings}}; a=$(cat $r/.active 2>/dev/null); [ -n "$a" ] && basename "$a";
        for d in $r/jetrover/*/; do [ -d "$d" ] || continue; [ -f "$d/files.sha256" ] || ! grep -q "\"label\": \"auto\"" "$d/session.json" 2>/dev/null || basename "$d"; done; true' | sort -u)
    excludes=()
    for s in $skip; do excludes+=(--exclude "/$s/"); echo "skipping $s: recording, or not completed yet" >&2; done
    rsync -a --ignore-existing ${excludes[@]+"${excludes[@]}"} -e "ssh -o StrictHostKeyChecking=accept-new" "{{remote_user}}@$host:{{robot_recordings}}/jetrover/" recordings/jetrover/
    new=$(comm -13 <(echo "$before" | sort) <(ls recordings/jetrover | sort) || true)
    if [ -z "$new" ]; then echo "nothing new"; exit 0; fi
    echo "fetched: $new"
    just recording-check $(for s in $new; do echo "recordings/jetrover/$s"; done)

# Is a recorded session fit to train or test on? Exits non-zero on drops, a missing trailer, clock-causality failures or read gaps over 500 ms (allow_gaps=true keeps gaps, annotated). Writes check.json into each session
[group('robot: recording (docs/adr/0021)')]
recording-check +sessions:
    #!/usr/bin/env bash
    set -euo pipefail
    PY=$(just _trainer-python)
    cd trainer
    args=()
    for s in {{sessions}}; do case "$s" in allow_gaps=true) args+=(--allow-read-gaps) ;; /*) args+=("$s") ;; *) args+=("../$s") ;; esac; done
    "../$PY" -m armpred check-session --json "${args[@]}"

# Prove RobotHost and the driver stamp their logs on one clock -- moves nothing. RobotHost (--clock-echo) answers Stopwatch readings that must fall between CLOCK_MONOTONIC reads taken just before and after each question
[group('robot: recording (docs/adr/0021)')]
jetson-clock-check remote_host=default_jetrover_host remote_user="jetson":
    #!/usr/bin/env bash
    set -euo pipefail
    ssh -o StrictHostKeyChecking=accept-new "{{remote_user}}@$(just _robot-host "{{remote_host}}")" "python3 -" <<'PY'
    import subprocess, sys, time
    p = subprocess.Popen(["/home/jetson/.dotnet/dotnet", "/home/jetson/robothost_current/Teleop.RobotHost.dll", "--clock-echo"],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, universal_newlines=True, bufsize=1)
    print("python:", time.get_clock_info("monotonic"))
    worst, bad = 0, 0
    for i in range(50):
        before = time.monotonic_ns(); p.stdin.write("t\n"); p.stdin.flush()
        ticks, freq = (int(x) for x in p.stdout.readline().split()); after = time.monotonic_ns()
        ns = ticks * 1000000000 // freq
        if not before <= ns <= after: bad += 1
        worst = max(worst, after - before)
    p.stdin.close(); p.wait()
    print("Stopwatch frequency %d; %d of 50 readings outside their bracket; widest bracket %.3f ms" % (freq, bad, worst / 1e6))
    sys.exit("FAIL: RobotHost and the driver are not on the same clock" if bad else 0)
    PY

# Correct a fetched session's slider label (its conditions.speedSliderRadPerSec), e.g. `just recording-set-slider recordings/jetrover/20261025T200935Z-teleop-2p5 3.8` -- the local copy only; the robot's copy keeps the old label. Checks the value against the speed every joint command in the session actually carried (the headset's slider rides in each command's speed field) and refuses if they disagree, unless the value is `varied` and they did vary. Notes the change in session.json, rewrites files.sha256, and reruns just recording-check. The model never sees the label; splits and stratification do
[group('robot: recording (docs/adr/0021)')]
recording-set-slider session value:
    #!/usr/bin/env bash
    set -euo pipefail
    python3 -I - "{{session}}" "{{value}}" <<'PY'
    import datetime, hashlib, json, os, sys
    d, value = sys.argv[1], sys.argv[2]
    speeds = set()
    with open(os.path.join(d, "robothost.jlog")) as f:
        for line in f:
            if line.startswith("JC|"):
                for target in line.rstrip("\n").split("|")[6].split(";"):
                    motor, _, speed = target.split(":")
                    if motor != "10":
                        speeds.add(round(float(speed), 2))
    if not speeds:
        sys.exit(f"{d}: no joint commands, so nothing to check the label against")
    if value == "varied":
        if len(speeds) < 2:
            sys.exit(f"{d}: every command carried {speeds.pop()} rad/s; it did not vary")
        new = "varied"
    else:
        new = float(value)
        if speeds != {round(new, 2)}:
            sys.exit(f"{d}: the commands carried {sorted(speeds)} rad/s, not only {new}; pass one of those, or varied")
    path = os.path.join(d, "session.json")
    meta = json.load(open(path))
    old = meta["conditions"]["speedSliderRadPerSec"]
    if old == new:
        print(f"{d}: already {new}")
        sys.exit(0)
    meta["conditions"]["speedSliderRadPerSec"] = new
    note = (f"slider relabelled {old} -> {new} on {datetime.date.today().isoformat()}: the joint commands carried "
            f"{', '.join(str(s) for s in sorted(speeds))} rad/s")
    meta["notes"] = (meta.get("notes") + "; " if meta.get("notes") else "") + note
    with open(path, "w") as f:
        json.dump(meta, f, indent=2)
    sums = os.path.join(d, "files.sha256")
    lines = []
    for line in open(sums):
        digest, name = line.rstrip("\n").split("  ", 1)
        if name == "session.json":
            digest = hashlib.sha256(open(path, "rb").read()).hexdigest()
        lines.append(f"{digest}  {name}")
    open(sums, "w").write("\n".join(lines) + "\n")
    print(f"{d}: {note}")
    PY
    just recording-check "{{session}}" | tail -3

# Pack checked sessions into the one file the trainer needs: dist/jetrover-data-<UTC>.tar, with an index, the robot profile and this commit (the format: trainer/armpred/contract/bundle.py). Refuses a session whose check.json is missing or failed (run just recording-check first)
[group('robot: recording (docs/adr/0021)')]
pack-dataset +sessions:
    #!/usr/bin/env bash
    set -euo pipefail
    PY=$(just _trainer-python)
    mkdir -p dist
    out="dist/jetrover-data-$(date -u +%Y%m%dT%H%M%SZ).tar"
    args=()
    for s in {{sessions}}; do case "$s" in /*) args+=("$s") ;; *) args+=("../$s") ;; esac; done
    cd trainer
    "../$PY" -m armpred pack-dataset --out "../$out" --profile ../core/RobotProfiles/jetrover.json --repo-sha "$(git rev-parse HEAD)" "${args[@]}"

# ---- everything ----

# Every verification gate in the repo: core/ dotnet tests + Bridge/-vs-Core compile + analysis/ python tests
[group('checks')]
check: core-check bridge-check test
