#!/bin/bash
# teleop-femtod's ExecStopPost (robot/systemd/teleop-femtod.service), installed as /home/jetson/femto/femtod-stop-post.sh
# by `just deploy-femtod`. Runs as root after every stop. Does nothing after a clean stop: femtod sets back what it
# changed when it closes its cameras. After a crash or a kill it does what femto-record.sh's restore() does:
# - the cameras back to standalone sync, when the config has sync_roles (a secondary left waiting for a trigger also
#   stalls its colour);
# - re-enumerate a Femto Bolt whose colour (:1.0) or depth (:1.2) V4L2 node is missing (the SDK's libuvc backend
#   detaches uvcvideo), so CameraHost's V4L2 fallback finds its camera while femtod is down.
# Bounded: at most about 35 s (a 15 s sync reset, then up to 10 s a port), inside the unit's TimeoutStopSec=45, which
# bounds ExecStopPost on its own. Should systemd still end it (SIGTERM at the timeout), the trap below first
# re-authorises any port this script de-authorised, so no camera is left off the bus (femtod would report it missing
# and the sender would sit on its tap with no video).
set -u
result=${SERVICE_RESULT:-success}
[ "$result" = success ] && exit 0
deauthorized=""
reauthorize() {
    for p in $deauthorized; do
        a="/sys/bus/usb/devices/2-$p/authorized"
        [ -e "$a" ] && [ "$(cat "$a")" = 0 ] && echo 1 > "$a" && echo "femtod-stop-post: usb 2-$p re-authorised"
    done
}
trap 'echo "femtod-stop-post: stopped by a signal"; reauthorize; exit 1' TERM INT HUP
echo "femtod-stop-post: SERVICE_RESULT=$result EXIT_CODE=${EXIT_CODE:-?} EXIT_STATUS=${EXIT_STATUS:-?}: restoring the cameras"
conf=/home/jetson/femto/femtod.conf
bin=/home/jetson/orbbec/femto_record_v1
val() { [ -f "$conf" ] && sed -n "s/^[[:space:]]*$1[[:space:]]*=[[:space:]]*\([^#]*\).*/\1/p" "$conf" | tail -1 | sed 's/[[:space:]]*$//'; }
sync_roles=$(val sync_roles)
labels=$(val labels)
[ -n "$labels" ] || labels="CL8K14101J3=left,CL8K14101EY=right"
if [ -n "$sync_roles" ] && [ -x "$bin" ]; then
    echo "femtod-stop-post: sync_roles=$sync_roles: setting the Femto Bolts back to standalone"
    (cd /home/jetson/orbbec/sdk-lib && timeout 15 "$bin" --sync-reset --labels "$labels") || echo "femtod-stop-post: WARNING: the sync reset failed"
fi
node() { echo "/dev/v4l/by-path/platform-70090000.xusb-usb-0:$1:$2-video-index0"; }
both() { [ -e "$(node "$1" 1.0)" ] && [ -e "$(node "$1" 1.2)" ]; }
for p in 1.4.2 1.4.3; do
    [ -e "/sys/bus/usb/devices/2-$p" ] || { echo "femtod-stop-post: usb 2-$p: no device"; continue; }
    for i in 1 2 3; do both "$p" && break; sleep 1; done
    if ! both "$p" && [ -e "/sys/bus/usb/devices/2-$p/authorized" ]; then
        echo "femtod-stop-post: re-enumerating usb 2-$p (a V4L2 node is missing)"
        deauthorized="$deauthorized $p"
        echo 0 > "/sys/bus/usb/devices/2-$p/authorized"; sleep 1
        [ -e "/sys/bus/usb/devices/2-$p/authorized" ] && [ "$(cat "/sys/bus/usb/devices/2-$p/authorized")" = 0 ] && \
            echo 1 > "/sys/bus/usb/devices/2-$p/authorized"
        deauthorized="${deauthorized% $p}"
        for i in $(seq 1 6); do both "$p" && break; sleep 1; done
    fi
    both "$p" && echo "femtod-stop-post: usb 2-$p V4L2 nodes present" || echo "femtod-stop-post: WARNING: usb 2-$p V4L2 nodes still missing"
done
exit 0
