#!/usr/bin/env bash
# Record depth + colour (+ IR) from the robot's Orbbec Femto Bolts, with each device's factory
# calibration, then pull the recording to this machine. Moves nothing: it touches only the two
# Femto Bolt camera senders (teleop-camerahost-left/-right), which it stops for the capture and
# ALWAYS starts again (trap), never teleop-camerahost (the DaBai), RobotHost or ROS. The recorder
# opens only the two Femto Bolts (by serial), never the DaBai.
# Run through `just femto-record` (see the justfile); the recorder is robot/femto/femto_record.cpp.
#
# SDK: Orbbec SDK v1 (1.10.x) by default. SDK v2 needs Femto Bolt firmware >= 1.1.2 and ours is
# 1.0.9; v1 supports >= 1.0.6. Both live in user space under /home/jetson/orbbec.
# Power: depth needs each camera's DC 12 V supply (or USB-C 5 V/3 A). On USB-hub power alone
# (5 V/0.9 A) the colour streams but depth cannot start; the recorder checks and refuses.
#
# usage: femto-record.sh <host> <label> <seconds> <fps> <ir_every> <local_root> [probe|record]
set -euo pipefail
host=$1 label=$2 seconds=$3 fps=$4 ir_every=$5 local_root=$6 mode=${7:-record}
here=$(cd "$(dirname "$0")" && pwd)
sdk_ver=v1.10.37
sdk_zip='OrbbecSDK_C_C%2B%2B_v1.10.37_20260707_3f75820_linux_arm64_release.zip'
# USB port -> twin name (ADR 0014 amendments): 1.4.3 is left, 1.4.2 is right.
ssh_opts=(-o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15)
r="jetson@$host"
stamp=$(date -u +%Y%m%dT%H%M%SZ)
name="$stamp-$label"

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
if ! cmp -s src/femto_record.cpp.new src/femto_record.cpp || [ ! -x femto_record_v1 ]; then
    mv src/femto_record.cpp.new src/femto_record.cpp
    echo "building femto_record_v1"
    g++ -O2 -std=c++14 -DOB_SDK_V1 -I"$SDK/include" src/femto_record.cpp -o femto_record_v1 -L"$SDK/lib" -lOrbbecSDK -lpng -lpthread -Wl,-rpath,"$SDK/lib"
else
    rm -f src/femto_record.cpp.new
fi
REMOTE

echo "--- capture ($mode): the left/right camera senders stop now and start again afterwards"
rc=0
ssh "${ssh_opts[@]}" "$r" "NAME=$name SECONDS_=$seconds FPS=$fps IR_EVERY=$ir_every MODE=$mode SDK_VER=$sdk_ver bash -s" <<'REMOTE' || rc=$?
set -uo pipefail
svcs="teleop-camerahost-left teleop-camerahost-right"
node() { echo "/dev/v4l/by-path/platform-70090000.xusb-usb-0:$1:$2-video-index0"; }
restore() {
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
    sudo systemctl start $svcs
    sleep 4
    for s in $svcs; do echo "$s: $(systemctl is-active $s)"; done
    ls /dev/v4l/by-path/ | grep -E '1\.4\.[23]' || true
}
trap restore EXIT
SDK=$(ls -d ~/orbbec/$SDK_VER/OrbbecSDK_v*/SDK)
labels="$(cat /sys/bus/usb/devices/2-1.4.3/serial)=left,$(cat /sys/bus/usb/devices/2-1.4.2/serial)=right"
echo "labels: $labels"
free_gb=$(df -BG --output=avail /home/jetson | tail -1 | tr -dc 0-9)
echo "free on /home/jetson: ${free_gb} GB"
if [ "$MODE" = record ] && [ "$free_gb" -lt 4 ]; then echo "error: under 4 GB free, not recording" >&2; exit 1; fi
sudo systemctl stop $svcs
sleep 2
out=/home/jetson/recordings/depth/$NAME
cd "$SDK/lib"
if [ "$MODE" = probe ]; then
    sudo "$HOME/orbbec/femto_record_v1" --probe --labels "$labels"
    rc=$?
else
    mkdir -p "$out"
    t0=$(date +%s)
    ( while sleep 10; do top -b -n 1 | head -15 | grep -E 'femto_rec|^%Cpu|load average' ; done ) > "$out/cpu.log" 2>&1 &
    mon=$!
    sudo "$HOME/orbbec/femto_record_v1" --out "$out" --seconds "$SECONDS_" --fps "$FPS" --ir-every "$IR_EVERY" --labels "$labels" --log-dir "$out/sdk-log" 2>&1 | tee "$out/record.log"
    rc=${PIPESTATUS[0]}
    kill $mon 2>/dev/null
    sudo chown -R jetson:jetson "$out"
    echo "recording took $(( $(date +%s) - t0 )) s, rc=$rc, size $(du -sh "$out" | cut -f1)"
fi
exit $rc
REMOTE
[ "$mode" = probe ] && exit $rc

# Pull whatever was written, failed runs included (their logs say why), then clear the robot.
if ! ssh "${ssh_opts[@]}" "$r" "test -d /home/jetson/recordings/depth/$name"; then
    echo "nothing written on the robot (rc=$rc)" >&2
    exit $(( rc ? rc : 1 ))
fi
echo "--- pull to $local_root/$name"
mkdir -p "$local_root/$name"
ssh "${ssh_opts[@]}" "$r" "tar -C /home/jetson/recordings/depth/$name -cf - ." | tar -xf - -C "$local_root/$name"
remote_n=$(ssh "${ssh_opts[@]}" "$r" "find /home/jetson/recordings/depth/$name -type f | wc -l")
local_n=$(find "$local_root/$name" -type f | wc -l)
echo "files: robot $remote_n, here $local_n"
if [ "$remote_n" = "$local_n" ]; then
    ssh "${ssh_opts[@]}" "$r" "rm -rf /home/jetson/recordings/depth/$name"
    echo "removed the robot's copy"
else
    echo "error: file counts differ; the robot's copy is kept at /home/jetson/recordings/depth/$name" >&2
    exit 1
fi
exit $rc
