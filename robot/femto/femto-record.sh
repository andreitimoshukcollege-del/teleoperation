#!/usr/bin/env bash
# Record depth + colour (+ IR) from the robot's Orbbec Femto Bolts, and optionally the DaBai DCW, with each device's
# factory calibration, then pull the recording to this machine. Moves nothing: it touches only the camera senders of
# the cameras it records (teleop-camerahost-left/-right for the Femto Bolts; teleop-camerahost, the DaBai's, with
# dabai=true), which it stops for the capture and ALWAYS starts again (an EXIT trap, plus a systemd timer as a safety
# net should this script be killed outright), never RobotHost or ROS. The recorder opens only the cameras it is told
# to (by serial). Run through `just femto-record` (see the justfile); the recorder is robot/femto/femto_record.cpp.
# teleop-femtod (the resident camera service, docs/femtod-protocol.md) holds the Femto Bolts while it runs: when it
# is active it is stopped with the senders (one systemctl transaction: the senders first, by the unit's Before=) and
# ALWAYS started again by the same EXIT trap and timer. femtod runs the same binary (--serve): a rebuild here replaces
# it on disk, and femtod picks the new one up when it starts again.
#
# SDK: Orbbec SDK v1 (1.10.x) by default. SDK v2 needs Femto Bolt firmware >= 1.1.2 and ours is
# 1.0.9; v1 supports >= 1.0.6, and the DaBai DCW (an OpenNI-protocol device) only works with v1. Both live in user
# space under /home/jetson/orbbec.
# Power: depth needs each Femto Bolt's DC 12 V supply (or USB-C 5 V/3 A). On USB-hub power alone
# (5 V/0.9 A) the colour streams but depth cannot start; the recorder checks and refuses.
#
# usage: femto-record.sh <host> <label> <seconds> <fps> <ir_every> <local_root> [probe|record|pull] [depth_mode] [dabai]
#   pull        fetch a recording left on the robot: <label> is its folder, <UTC>-<label> (seconds, fps, ir_every unused)
#   build       only fetch the SDK and build the recorder on the robot (`just deploy-femtod`; the other arguments unused)
#   depth_mode  the Femto Bolts' depth mode (docs/adr/0040 amendment 1): nfov_unbinned (640x576, the default),
#               nfov_binned (320x288), wfov_binned (512x512), wfov_unbinned (1024x1024, at 5 or 15 fps only)
#   dabai       false (default) | true: also the DaBai DCW's depth and colour through the SDK, its sender
#               (teleop-camerahost, port 6003) stopped meanwhile | depth: its depth only, its sender left running
#               (for a DaBai whose colour the SDK cannot open; the colour then stays CameraHost's)
# Environment: FEMTO_ONLY (a label or serial: record that camera alone, e.g. front for the DaBai with the Femto Bolts idle,
# their lasers off), DABAI_SERIAL (default CH27543008L), FEMTO_MIN_FREE_GB (default 3.5: the recorder stops below it, and
# a recording whose estimated size would end below it is refused), DABAI_FPS / DABAI_DEPTH / DABAI_COLOR /
# DABAI_IR_EVERY (the recorder's --dabai-* options; default: the session's fps, auto, auto, 0).
# Settings for reconstruction (docs/adr/0040 amendment 2; every one opt-in, unset leaves the devices as they are; the
# recorder sets back whatever it changed when it ends, and records every value before and after in calibration.json):
#   FEMTO_SOFT_FILTER      keep | on | off: the SDK's soft (speckle) filter, on by default (maxDiff 300 mm, 25 px)
#   FEMTO_SOFT_MAX_DIFF    its maxDiff (mm); FEMTO_SOFT_SPECKLE its maxSpeckleSize (px)
#   FEMTO_WARMUP_S         seconds of streaming before the recording starts (counted, not written; the depth drifts
#                          about 2 mm over the first 35-60 min); FEMTO_TEMP_EVERY_S the temperature log period (5)
#   FEMTO_SYNC_ROLES       e.g. left=primary,right=secondary (needs the sync hub and both 8-pin cables); with
#   FEMTO_DEPTH_DELAY_US   e.g. right=160 (overlapping depth cameras: >= 160 us apart), FEMTO_COLOR_DELAY_US,
#   FEMTO_TRIGGER_OUT      keep | on | off. Secondaries start first; one with no trigger stops the run (exit 8), and
#                          the cameras are set back to standalone before their senders start again
#   FEMTO_POST_FILTERS     the SDK's host-side depth filters, written to depth_filtered/ beside the raw depth, e.g.
#                          spatial:alpha=0.5:diff=5,temporal:scale=0.1:weight=0.4 (femto_record.cpp parseFilters)
#   FEMTO_PROPS            other properties, NAME=VALUE,NAME=VALUE (names as in calibration.json "properties")
#   FEMTO_USBFS_MB         raise the Jetson's usbfs_memory_mb (16 by default) to this for the recording, set back at
#                          the end: 128 for all three cameras (the DaBai's depth fails at 16 beside two Femto Bolts)
set -euo pipefail
host=$1 label=$2 seconds=$3 fps=$4 ir_every=$5 local_root=$6 mode=${7:-record} depth_mode=${8:-nfov_unbinned} dabai=${9:-false}
here=$(cd "$(dirname "$0")" && pwd)
sdk_ver=v1.10.37
sdk_zip='OrbbecSDK_C_C%2B%2B_v1.10.37_20260707_3f75820_linux_arm64_release.zip'
dabai_serial=${DABAI_SERIAL:-CH27543008L}
min_free_gb=${FEMTO_MIN_FREE_GB:-3.5}
# USB port -> twin name (ADR 0014 amendments): 1.4.3 is left, 1.4.2 is right.
ssh_opts=(-o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15)
r="jetson@$host"
stamp=$(date -u +%Y%m%dT%H%M%SZ)
name="$stamp-$label"

case "$label" in *[!A-Za-z0-9_-]*|"") echo "error: label must be letters, digits, - or _ (got '$label')" >&2; exit 2 ;; esac
case "$mode" in probe|record|pull|build) ;; *) echo "error: mode is probe, record, pull or build (got '$mode')" >&2; exit 2 ;; esac
case "$dabai" in false|true|depth) ;; *) echo "error: dabai is false, true or depth (got '$dabai')" >&2; exit 2 ;; esac
case "$seconds$fps$ir_every" in *[!0-9.]*) echo "error: seconds, fps and ir_every are numbers" >&2; exit 2 ;; esac
case "$dabai_serial" in *[!A-Za-z0-9]*|"") echo "error: DABAI_SERIAL is letters and digits (got '$dabai_serial')" >&2; exit 2 ;; esac
case "${FEMTO_ONLY:-}" in *[!A-Za-z0-9_-]*) echo "error: FEMTO_ONLY is a camera's label or serial" >&2; exit 2 ;; esac
case "${FEMTO_USBFS_MB:-}" in "") ;; *[!0-9]*) echo "error: FEMTO_USBFS_MB is megabytes, 16 to 2048" >&2; exit 2 ;;
    *) [ "$FEMTO_USBFS_MB" -ge 16 ] && [ "$FEMTO_USBFS_MB" -le 2048 ] || { echo "error: FEMTO_USBFS_MB is megabytes, 16 to 2048" >&2; exit 2; } ;; esac

# Pull whatever was written, failed runs included (their logs say why), then clear the robot. The robot keeps its copy
# until a pull checks out, so mode=pull does only this, for a recording whose pull broke off (label = the folder's name,
# <UTC>-<label>; `just femto-pull`): on 2026-12-02 the Wi-Fi dropped mid-pull and the recording waited on the robot.
pull_recording() {
    if ! ssh "${ssh_opts[@]}" "$r" "test -d /home/jetson/recordings/depth/$name"; then
        echo "nothing written on the robot (rc=$rc)" >&2
        exit $(( rc ? rc : 1 ))
    fi
    echo "--- pull to $local_root/$name"
    mkdir -p "$local_root/$name"
    t_pull=$(date +%s)
    ssh "${ssh_opts[@]}" "$r" "tar -C /home/jetson/recordings/depth/$name -cf - ." | tar -xf - -C "$local_root/$name"
    remote_n=$(ssh "${ssh_opts[@]}" "$r" "find /home/jetson/recordings/depth/$name -type f | wc -l")
    local_n=$(find "$local_root/$name" -type f | wc -l)
    echo "files: robot $remote_n, here $local_n; pulled $(du -sh "$local_root/$name" | cut -f1) in $(( $(date +%s) - t_pull )) s"
    if [ "$remote_n" = "$local_n" ]; then
        ssh "${ssh_opts[@]}" "$r" "rm -rf /home/jetson/recordings/depth/$name"
        echo "removed the robot's copy"
    else
        echo "error: file counts differ; the robot's copy is kept at /home/jetson/recordings/depth/$name" >&2
        exit 1
    fi
    exit $rc
}
if [ "$mode" = pull ]; then
    case "$label" in [0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]T[0-9][0-9][0-9][0-9][0-9][0-9]Z-?*) ;;
        *) echo "error: pull takes the recording's folder name, <UTC>-<label> (got '$label')" >&2; exit 2 ;; esac
    name=$label rc=0
    pull_recording
fi
# The SDK (fetched on first use) and the recorder, built on the robot when its source changed. teleop-femtod runs the
# same binary (--serve); mode=build does only this, for `just deploy-femtod`.
build_recorder() {
echo "--- SDK and recorder on the robot (user space: /home/jetson/orbbec)"
ssh "${ssh_opts[@]}" "$r" "mkdir -p ~/orbbec/src && cat > ~/orbbec/src/femto_record.cpp.new" < "$here/femto_record.cpp"
ssh "${ssh_opts[@]}" "$r" "SDK_VER=$sdk_ver SDK_ZIP='$sdk_zip' bash -s" <<'REMOTE'
set -euo pipefail
cd ~/orbbec
if [ ! -d "$SDK_VER" ]; then
    mkdir -p dl && curl -sSL -o dl/sdk.zip "https://github.com/orbbec/OrbbecSDK/releases/download/$SDK_VER/$SDK_ZIP"
    mkdir -p "$SDK_VER" && unzip -q dl/sdk.zip -d "$SDK_VER" && rm -rf dl
fi
SDK=$(ls -d ~/orbbec/$SDK_VER/OrbbecSDK_v*/SDK)
# The SDK reads its config and loads the depth engine from the working directory: run from lib/.
[ -f "$SDK/lib/OrbbecSDKConfig_v1.0.xml" ] || cp "$SDK/config/OrbbecSDKConfig_v1.0.xml" "$SDK/lib/"
# teleop-femtod's WorkingDirectory: a fixed path to this SDK's lib/, whatever the version.
ln -sfn "$SDK/lib" ~/orbbec/sdk-lib
if ! cmp -s src/femto_record.cpp.new src/femto_record.cpp || [ ! -x femto_record_v1 ]; then
    echo "building femto_record_v1"
    # Built to a new name and swapped in only when it compiles, so a failed build leaves the last good recorder.
    # -x c++: g++ picks the language from the suffix, and .new is not one it knows (it would hand the file to the linker).
    g++ -O2 -std=c++14 -DOB_SDK_V1 -I"$SDK/include" -x c++ src/femto_record.cpp.new -x none -o femto_record_v1.new -L"$SDK/lib" -lOrbbecSDK -lpng -lpthread -Wl,-rpath,"$SDK/lib"
    mv femto_record_v1.new femto_record_v1
    mv src/femto_record.cpp.new src/femto_record.cpp
else
    rm -f src/femto_record.cpp.new
fi
REMOTE
}
if [ "$mode" = build ]; then
    build_recorder
    exit 0
fi
# The settings' values go into a command line on the robot: letters, digits and . , : = _ - only.
settings=()
for v in FEMTO_SOFT_FILTER FEMTO_SOFT_MAX_DIFF FEMTO_SOFT_SPECKLE FEMTO_WARMUP_S FEMTO_TEMP_EVERY_S FEMTO_SYNC_ROLES \
         FEMTO_DEPTH_DELAY_US FEMTO_COLOR_DELAY_US FEMTO_TRIGGER_OUT FEMTO_POST_FILTERS FEMTO_PROPS; do
    val=${!v:-}
    case "$val" in *[!A-Za-z0-9.,:=_-]*) echo "error: $v has characters other than letters, digits and . , : = _ - (got '$val')" >&2; exit 2 ;; esac
done
[ -n "${FEMTO_SOFT_FILTER:-}" ] && settings+=(--soft-filter "$FEMTO_SOFT_FILTER")
[ -n "${FEMTO_SOFT_MAX_DIFF:-}" ] && settings+=(--soft-filter-max-diff "$FEMTO_SOFT_MAX_DIFF")
[ -n "${FEMTO_SOFT_SPECKLE:-}" ] && settings+=(--soft-filter-speckle "$FEMTO_SOFT_SPECKLE")
[ -n "${FEMTO_WARMUP_S:-}" ] && settings+=(--warmup-s "$FEMTO_WARMUP_S")
[ -n "${FEMTO_TEMP_EVERY_S:-}" ] && settings+=(--temp-every-s "$FEMTO_TEMP_EVERY_S")
[ -n "${FEMTO_SYNC_ROLES:-}" ] && settings+=(--sync-roles "$FEMTO_SYNC_ROLES")
[ -n "${FEMTO_DEPTH_DELAY_US:-}" ] && settings+=(--depth-delay-us "$FEMTO_DEPTH_DELAY_US")
[ -n "${FEMTO_COLOR_DELAY_US:-}" ] && settings+=(--color-delay-us "$FEMTO_COLOR_DELAY_US")
[ -n "${FEMTO_TRIGGER_OUT:-}" ] && settings+=(--trigger-out "$FEMTO_TRIGGER_OUT")
[ -n "${FEMTO_POST_FILTERS:-}" ] && settings+=(--post-filters "$FEMTO_POST_FILTERS")
if [ -n "${FEMTO_PROPS:-}" ]; then IFS=, read -ra kvs <<< "$FEMTO_PROPS"; for kv in "${kvs[@]}"; do settings+=(--prop "$kv"); done; fi
sync_changed=false
[ -n "${FEMTO_SYNC_ROLES:-}${FEMTO_DEPTH_DELAY_US:-}${FEMTO_COLOR_DELAY_US:-}" ] && sync_changed=true
case "${FEMTO_TRIGGER_OUT:-keep}" in keep) ;; *) sync_changed=true ;; esac
warmup_s=${FEMTO_WARMUP_S:-0}
case "$warmup_s" in *[!0-9.]*|"") echo "error: FEMTO_WARMUP_S is seconds" >&2; exit 2 ;; esac
# The depth modes and the frame rates our SDK offers for each (the recorder checks again against the device).
case "$depth_mode" in
    nfov_unbinned|nfov_binned|wfov_binned) rates="5 15 25 30" ;;
    wfov_unbinned) rates="5 15" ;;
    *) echo "error: depth_mode is nfov_unbinned, nfov_binned, wfov_binned or wfov_unbinned (got '$depth_mode')" >&2; exit 2 ;;
esac
case " $rates " in *" $fps "*) ;; *) echo "error: $depth_mode offers ${rates// /, } fps, not $fps" >&2; exit 2 ;; esac

# The recording's size, estimated from the 2026-12-01 NFOV recordings (per frame: depth PNG 172 KB, IR PNG 350 KB,
# colour 1280x720 MJPEG 115 KB) scaled by each mode's pixel count; the DaBai's (640x400 depth, 1280x720 colour) is a
# guess until its first recording. MB for the whole recording, then MB per second.
est_mb=$(python3 - "$depth_mode" "$fps" "$ir_every" "$seconds" "$dabai" "${FEMTO_POST_FILTERS:-}" <<'PY'
import sys
mode, fps, ir_every, seconds, dabai = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
filtered = 1 if sys.argv[6] else 0  # depth_filtered/ beside the raw depth: as large again, at most
px = {"nfov_unbinned": 640 * 576, "nfov_binned": 320 * 288, "wfov_binned": 512 * 512, "wfov_unbinned": 1024 * 1024}[mode] / (640 * 576)
per_cam = fps * (0.172 * px * (1 + filtered) + (0.350 * px / ir_every if ir_every > 0 else 0) + 0.115)
total = 2 * per_cam + (fps * (0.15 + 0.12) if dabai != "false" else 0)
print(f"{total * seconds:.0f} {total:.1f}")
PY
)
echo "--- estimated size: ${est_mb% *} MB (${est_mb#* } MB/s: two Femto Bolts in $depth_mode at $fps fps, IR every $ir_every$([ "$dabai" != false ] && echo ", the DaBai" || true))"

build_recorder

echo "--- capture ($mode): the senders of the cameras recorded stop now and start again afterwards"
rc=0
ssh "${ssh_opts[@]}" "$r" "NAME=$name SECONDS_=$seconds FPS=$fps IR_EVERY=$ir_every MODE=$mode SDK_VER=$sdk_ver DEPTH_MODE=$depth_mode DABAI=$dabai \
    DABAI_SERIAL=$dabai_serial MIN_FREE_GB=$min_free_gb EST_MB=${est_mb% *} DABAI_FPS=${DABAI_FPS:-0} DABAI_DEPTH=${DABAI_DEPTH:-auto} \
    DABAI_COLOR=${DABAI_COLOR:-auto} DABAI_IR_EVERY=${DABAI_IR_EVERY:-0} ONLY=${FEMTO_ONLY:-} SETTINGS='${settings[*]:-}' \
    SYNC_CHANGED=$sync_changed WARMUP_S=$warmup_s USBFS_MB=${FEMTO_USBFS_MB:-} bash -s" <<'REMOTE' || rc=$?
set -uo pipefail
svcs="teleop-camerahost-left teleop-camerahost-right"
# dabai=true takes the DaBai's colour camera from its sender for the capture; dabai=depth leaves the sender running.
[ "$DABAI" = true ] && svcs="$svcs teleop-camerahost"
# teleop-femtod holds the Femto Bolts through the SDK; the recorder cannot open them while it runs. Stopped and started
# with the senders only when it is running now, so a recording does not start a femtod that was meant to be off.
# "Running" includes activating: a femtod in its RestartSec back-off (activating, auto-restart) would otherwise come back
# during the capture and take the cameras.
femtod_state=$(systemctl is-active teleop-femtod 2>/dev/null || true)
case "$femtod_state" in
    active|activating|reloading)
        svcs="$svcs teleop-femtod"
        echo "teleop-femtod is $femtod_state: it stops for the capture and starts again afterwards" ;;
esac
node() { echo "/dev/v4l/by-path/platform-70090000.xusb-usb-0:$1:$2-video-index0"; }
dabai_rgb() { ls /dev/v4l/by-id/ 2>/dev/null | grep DaBai | grep RGB | grep -q -- '-video-index0$'; }
timer_unit="femto-restore-$(date +%s)"
restore() {
    # Whatever happens to this script's output from here on (a dropped ssh session), finish the restore.
    trap '' PIPE HUP INT TERM
    if [ "$SYNC_CHANGED" = true ] && [ -n "${labels:-}" ]; then
        # The recorder sets back what it changed; this covers a recorder that died (a secondary left waiting for a
        # trigger would stall its colour feed too). First, because opening the cameras through the SDK detaches
        # uvcvideo, which the checks below put right.
        echo "setting the Femto Bolts back to standalone sync"
        (cd "$(ls -d ~/orbbec/$SDK_VER/OrbbecSDK_v*/SDK)/lib" && sudo "$HOME/orbbec/femto_record_v1" --sync-reset --labels "$labels") || \
            echo "WARNING: the sync reset failed; check the cameras' sync mode with a probe"
    fi
    # The SDK's libuvc backend detaches uvcvideo from the cameras' interfaces, and the cameras
    # sometimes re-enumerate on close. Wait for each port to settle, then re-enumerate any port
    # whose colour (:1.0) or depth (:1.2) V4L2 node is missing, so the system is left as found.
    both() { [ -e "$(node $1 1.0)" ] && [ -e "$(node $1 1.2)" ]; }
    for p in 1.4.2 1.4.3; do
        # Give a camera that re-enumerates by itself a few seconds first.
        for i in $(seq 1 8); do both $p && break; sleep 1; done
        if ! both $p && [ -e /sys/bus/usb/devices/2-$p/authorized ]; then
            echo "re-enumerating usb 2-$p (a V4L2 node is still missing)"
            # On this kernel de-authorising makes the hub re-enumerate the camera at once (new
            # device number, authorised by default), so the old sysfs node is usually gone by the
            # time we would write 1; write it only if it is still there.
            echo 0 | sudo tee /sys/bus/usb/devices/2-$p/authorized > /dev/null; sleep 1
            [ -e /sys/bus/usb/devices/2-$p/authorized ] && [ "$(cat /sys/bus/usb/devices/2-$p/authorized)" = 0 ] && \
                echo 1 | sudo tee /sys/bus/usb/devices/2-$p/authorized > /dev/null
            for i in $(seq 1 20); do both $p && break; sleep 1; done
        fi
        both $p || echo "WARNING: usb 2-$p V4L2 nodes still missing"
    done
    if [ "$DABAI" = true ]; then
        # The DaBai's colour camera is its own USB device (USB 2, "Orbbec DaBai DCW RGB Camera"); CameraHost finds it
        # by its /dev/v4l/by-id name. Re-enumerate it the same way if the SDK left it without its V4L2 node.
        for i in $(seq 1 8); do dabai_rgb && break; sleep 1; done
        if ! dabai_rgb; then
            dev=$(grep -l "DaBai" /sys/bus/usb/devices/*/product 2>/dev/null | xargs -r grep -l "RGB" | head -1 | xargs -r dirname)
            if [ -n "$dev" ] && [ -e "$dev/authorized" ]; then
                echo "re-enumerating the DaBai's colour camera ($(basename "$dev"): its V4L2 node is missing)"
                echo 0 | sudo tee "$dev/authorized" > /dev/null; sleep 1
                [ -e "$dev/authorized" ] && [ "$(cat "$dev/authorized")" = 0 ] && echo 1 | sudo tee "$dev/authorized" > /dev/null
                for i in $(seq 1 20); do dabai_rgb && break; sleep 1; done
            fi
            dabai_rgb || echo "WARNING: the DaBai's colour camera has no V4L2 node; teleop-camerahost waits for it (it reopens the camera when it returns)"
        fi
    fi
    sudo systemctl start $svcs
    sleep 4
    for s in $svcs; do echo "$s: $(systemctl is-active $s)"; done
    sudo systemctl stop "$timer_unit.timer" 2>/dev/null || true
    ls /dev/v4l/by-path/ | grep -E '1\.4\.[23]' || true
    if [ -n "${usbfs_set:-}" ]; then
        echo "$usbfs_set" | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb > /dev/null
        echo "usbfs_memory_mb: set back to $(cat /sys/module/usbcore/parameters/usbfs_memory_mb)"
    fi
}
# A signal ends the script through exit, so the EXIT trap restores the senders on that path too.
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM
trap restore EXIT
SDK=$(ls -d ~/orbbec/$SDK_VER/OrbbecSDK_v*/SDK)
labels="$(cat /sys/bus/usb/devices/2-1.4.3/serial)=left,$(cat /sys/bus/usb/devices/2-1.4.2/serial)=right"
dabai_args=()
if [ "$DABAI" != false ]; then
    labels="$labels,$DABAI_SERIAL=front"
    dabai_args=(--dabai-fps "$DABAI_FPS" --dabai-depth "$DABAI_DEPTH" --dabai-ir-every "$DABAI_IR_EVERY")
    if [ "$DABAI" = depth ]; then dabai_args+=(--dabai-color none); else dabai_args+=(--dabai-color "$DABAI_COLOR"); fi
fi
[ -n "$ONLY" ] && dabai_args+=(--only "$ONLY")
echo "labels: $labels${ONLY:+ (only $ONLY)}"
free_gb=$(df -BM --output=avail /home/jetson | tail -1 | tr -dc 0-9 | awk '{printf "%.1f", $1 / 1000}')
echo "free on /home/jetson: ${free_gb} GB; the recorder stops below ${MIN_FREE_GB} GB"
read -ra settings <<< "$SETTINGS"
[ ${#settings[@]} -gt 0 ] && echo "settings: ${settings[*]}"
# Linux gives USB transfers 16 MB by default, "usually enough to support a single" depth camera (Microsoft); Orbbec
# suggests 128 MB for several. Read only: raising it changes the robot (the user's go).
usbfs=$(cat /sys/module/usbcore/parameters/usbfs_memory_mb 2>/dev/null || echo "?")
echo "usbfs_memory_mb: $usbfs$( [ "$usbfs" != "?" ] && [ "$usbfs" -lt 64 ] 2>/dev/null && echo " (below 64: watch for dropped frames above 5 fps or in WFOV unbinned)" || true)"
if [ "$MODE" = record ] && ! awk -v f="$free_gb" -v e="$EST_MB" -v m="$MIN_FREE_GB" 'BEGIN { exit !(f - e / 1000 >= m) }'; then
    echo "error: ${free_gb} GB free, the recording needs about $EST_MB MB and the floor is ${MIN_FREE_GB} GB: not recording (shorten it, or free space)" >&2
    trap - EXIT; exit 1
fi
# FEMTO_USBFS_MB (opt-in, the user's go: it changes the robot): raise the cap for this recording only; restore() sets it
# back. At 16 MB the DaBai's depth transfers failed (ENOMEM, 1 frame in 80 s) beside both Femto Bolts in wfov_binned on
# 2026-12-02. Lost at a reboot too, and left raised only if this script is killed outright (the timer path).
usbfs_set=""
if [ -n "$USBFS_MB" ] && [ "$usbfs" != "?" ] && [ "$usbfs" -lt "$USBFS_MB" ]; then
    echo "$USBFS_MB" | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb > /dev/null && usbfs_set=$usbfs
    echo "usbfs_memory_mb: raised to $(cat /sys/module/usbcore/parameters/usbfs_memory_mb) for this recording (FEMTO_USBFS_MB); set back to $usbfs at the end"
fi
# The safety net: should this script die without its EXIT trap (killed outright), systemd starts the senders anyway
# a while after the recording should have ended. Starting a running service does nothing; restore() cancels it.
sudo systemd-run --quiet --unit="$timer_unit" --on-active="$(awk -v s="$SECONDS_" -v w="$WARMUP_S" 'BEGIN { printf "%d", s + w + 300 }')" \
    /bin/systemctl start $svcs || echo "WARNING: no safety-net timer (systemd-run failed); the EXIT trap still restores the senders"
sudo systemctl stop $svcs
sleep 2
out=/home/jetson/recordings/depth/$NAME
cd "$SDK/lib"
if [ "$MODE" = probe ]; then
    sudo "$HOME/orbbec/femto_record_v1" --probe --labels "$labels" --depth-mode "$DEPTH_MODE" --fps "$FPS" "${dabai_args[@]}" "${settings[@]}"
    rc=$?
else
    mkdir -p "$out"
    t0=$(date +%s)
    # Every 5 s: the whole CPU's busy share (4 cores), the recorder's own CPU (100 = one core), MB/s written to the
    # recording's disk, its free GB, and the 1-minute load: what the cameras cost the Jetson while they record.
    part=$(df --output=source /home/jetson | tail -1); part=${part#/dev/}
    (
        echo "t_s,cpu_busy_pct,recorder_cpu_pct_one_core,disk_write_mb_s,free_gb,load1"
        read -r _ u n s i w x y z _ < /proc/stat; pt=$((u + n + s + i + w + x + y + z)); pi=$((i + w))
        pw=$(awk -v d="$part" '$3 == d { print $10 }' /proc/diskstats); pr=0; ppid_=""
        while sleep 5; do
            read -r _ u n s i w x y z _ < /proc/stat; ct=$((u + n + s + i + w + x + y + z)); ci=$((i + w))
            cw=$(awk -v d="$part" '$3 == d { print $10 }' /proc/diskstats)
            pid=$(pgrep -x femto_record_v1 | head -1); cr=0
            [ -n "$pid" ] && cr=$(awk '{ print $14 + $15 }' "/proc/$pid/stat" 2>/dev/null || echo 0)
            [ "$pid" != "$ppid_" ] && pr=$cr
            awk -v t=$(( $(date +%s) - t0 )) -v dt=$((ct - pt)) -v di=$((ci - pi)) -v dr=$((cr - pr)) -v dw=$(( ${cw:-0} - ${pw:-0} )) \
                -v free="$(df -BM --output=avail /home/jetson | tail -1 | tr -dc 0-9)" -v load1="$(cut -d' ' -f1 /proc/loadavg)" \
                'BEGIN { printf "%d,%.1f,%.1f,%.2f,%.2f,%s\n", t, (dt > 0 ? 100 * (dt - di) / dt : 0), dr / 5, dw * 512 / 5 / 1e6, free / 1000, load1 }'
            # (the brackets: a bare > in a printf's arguments is output redirection to awk, and every row was lost to it)
            pt=$ct; pi=$ci; pw=$cw; pr=$cr; ppid_=$pid
        done
    ) > "$out/cpu.log" 2>&1 &
    mon=$!
    sudo "$HOME/orbbec/femto_record_v1" --out "$out" --seconds "$SECONDS_" --fps "$FPS" --depth-mode "$DEPTH_MODE" --ir-every "$IR_EVERY" \
        --labels "$labels" --min-free-gb "$MIN_FREE_GB" --log-dir "$out/sdk-log" "${dabai_args[@]}" "${settings[@]}" 2>&1 | tee "$out/record.log"
    rc=${PIPESTATUS[0]}
    kill $mon 2>/dev/null
    sudo chown -R jetson:jetson "$out"
    # The raw depth payload each Femto Bolt sends over USB (its ToF frames, decoded on the Jetson), from the SDK log.
    grep -h "playProfile" "$out"/sdk-log/*.txt 2>/dev/null | sed 's/.*playProfile: //' | sort | uniq -c | sed 's/^/usb stream: /' | tee -a "$out/record.log"
    echo "recording took $(( $(date +%s) - t0 )) s, rc=$rc, size $(du -sh "$out" | cut -f1)"
    awk -F, 'NR > 1 { n++; c += $2; r += $3; d += $4; if ($2 > cm) cm = $2 } END { if (n) printf "cpu.log: mean CPU busy %.1f%% (max %.1f%%), recorder %.1f%% of one core, disk %.2f MB/s over %d samples\n", c / n, cm, r / n, d / n, n }' "$out/cpu.log"
fi
exit $rc
REMOTE
[ "$mode" = probe ] && exit $rc
pull_recording
