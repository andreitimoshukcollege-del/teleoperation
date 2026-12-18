#!/bin/bash
# Runs ON THE JETSON, from the unpacked bundle `just deploy-camerahost-femto` sends: installs the left and right
# Femto Bolt colour senders (teleop-camerahost-left/-right, docs/adr/0014 amendments 4 and 8).
#
#   camerahost-femto-install.sh <stamp> <source: femtod|v4l2> <stop_femtod: true|false>
#
# The bundle holds app/ (Teleop.CameraHost for linux-arm64), units/ (the two unit files) and run/ (the two
# wrappers the units' ExecStart points at, written by the recipe with this deploy's arguments).
#
# Order, so nothing is replaced before it is printed and backed up:
#   1. read-only checks (femtod's state; source=v4l2 refuses while femtod runs unless stop_femtod=true);
#   2. print every existing unit, drop-in and ExecStart script, and copy them, with ~/camerahost-<side>-run.sh,
#      to ~/camerahost-femto-backup/<stamp>/, which also gets a restore.sh (written, never run here);
#   3. install the app beside the DaBai's (~/camerahost_femto_current, not ~/camerahost_current), the
#      wrappers and the units; daemon-reload, enable, restart; show status and the journal.
set -euo pipefail

stamp="$1"
source="$2"
stop_femtod="$3"
bundle="$(cd "$(dirname "$0")" && pwd)"
backup="$HOME/camerahost-femto-backup/$stamp"
marker="$HOME/camerahost-femto-backup/femtod-stopped-by-deploy"
sides="left right"

case "$source" in femtod|v4l2) ;; *) echo "error: source must be femtod or v4l2, got '$source'" >&2; exit 1 ;; esac
case "$stop_femtod" in true|false) ;; *) echo "error: stop_femtod must be true or false, got '$stop_femtod'" >&2; exit 1 ;; esac
for side in $sides; do
    for f in "$bundle/units/teleop-camerahost-$side.service" "$bundle/run/camerahost-$side-run.sh"; do
        [ -f "$f" ] || { echo "error: the bundle has no $f" >&2; exit 1; }
    done
done
[ -f "$bundle/app/Teleop.CameraHost.dll" ] || { echo "error: the bundle has no app/Teleop.CameraHost.dll" >&2; exit 1; }

usb_port() { case "$1" in left) echo 1.4.3 ;; right) echo 1.4.2 ;; esac; }
colour_node() { echo "/dev/v4l/by-path/platform-70090000.xusb-usb-0:$(usb_port "$1"):1.0-video-index0"; }
installed() { [ -n "$(systemctl show -p FragmentPath --value "$1.service" 2>/dev/null)" ]; }

# ---- 1. read-only checks ------------------------------------------------------------------------------------
femtod_installed=false
femtod_active=$(systemctl is-active teleop-femtod 2>/dev/null || true)
if installed teleop-femtod; then femtod_installed=true; fi
echo "== teleop-femtod: installed=$femtod_installed, active=${femtod_active:-unknown}, enabled=$(systemctl is-enabled teleop-femtod 2>/dev/null || true)"

if [ "$source" = v4l2 ] && [ "$femtod_active" = active ] && [ "$stop_femtod" != true ]; then
    echo "error: source=v4l2 opens the cameras through V4L2, but teleop-femtod is running and holds them." >&2
    echo "       Nothing was changed. Run again with stop_femtod=true to stop and disable femtod first" >&2
    echo "       (a later just deploy-camerahost-femto, source femtod, re-enables it), or keep source=femtod:" >&2
    echo "       the senders already open V4L2 themselves whenever femtod has been silent past the fallback timeout." >&2
    exit 1
fi

# ---- 2. print and back up what is there ---------------------------------------------------------------------
mkdir -p "$backup"
restore="$backup/restore.sh"
{
    echo "#!/bin/bash"
    echo "# Puts back what just deploy-camerahost-femto replaced at $stamp. Written by the deploy, never run by it."
    echo "set -euo pipefail"
} > "$restore"

backup_file() {  # <file> <side>: copy it into the backup, keeping its path, and add it to restore.sh
    local f="$1" dest="$backup/$2$1"
    mkdir -p "$(dirname "$dest")"
    if [ -r "$f" ]; then cp -a "$f" "$dest"; else sudo cp -a "$f" "$dest"; sudo chown "$(id -u):$(id -g)" "$dest"; fi
    case "$f" in
        "$HOME"/*) echo "cp -a '$dest' '$f'" >> "$restore" ;;
        *) echo "sudo cp -a '$dest' '$f'" >> "$restore" ;;
    esac
    echo "   backed up $f -> $dest"
}

print_script() {  # print a file if it is text, so the old arguments are on the screen as well as in the backup
    if file -b "$1" 2>/dev/null | grep -qi text; then echo "   --- $1"; sed 's/^/   | /' "$1"; echo "   ---"; fi
}

for side in $sides; do
    unit="teleop-camerahost-$side"
    echo
    echo "== existing $unit"
    if installed "$unit"; then
        echo "   active=$(systemctl is-active "$unit" 2>/dev/null || true), enabled=$(systemctl is-enabled "$unit" 2>/dev/null || true)"
        systemctl cat "$unit" --no-pager 2>/dev/null | sed 's/^/   | /' || true
        fragment=$(systemctl show -p FragmentPath --value "$unit")
        [ -n "$fragment" ] && [ -e "$fragment" ] && backup_file "$fragment" "$side"
        for d in $(systemctl show -p DropInPaths --value "$unit"); do
            [ -e "$d" ] && backup_file "$d" "$side"
            echo "   WARNING: drop-in $d stays in place and can override the new unit (checked after the restart)"
        done
        # ExecStart= of the running unit, e.g. { path=/home/jetson/x.sh ; argv[]=... }: back up the program when it
        # is a script of ours (anything outside /usr and /bin, i.e. not dotnet or bash themselves).
        for p in $(systemctl show -p ExecStart --value "$unit" | grep -o 'path=[^ ;]*' | cut -d= -f2 | sort -u); do
            case "$p" in /usr/*|/bin/*|/sbin/*) continue ;; esac
            if [ -f "$p" ]; then print_script "$p"; backup_file "$p" "$side"; fi
        done
        # The new unit goes to /etc/systemd/system; an old one anywhere else would stay shadowed by it after a restore.
        if [ "$fragment" != "/etc/systemd/system/$unit.service" ]; then
            echo "sudo rm -f /etc/systemd/system/$unit.service" >> "$restore"
        fi
        # Put back its enabled and running state, after its scripts (below) are back.
        was_enabled=$(systemctl is-enabled "$unit" 2>/dev/null || true)
        was_active=$(systemctl is-active "$unit" 2>/dev/null || true)
        after="sudo systemctl daemon-reload"
        if [ "$was_enabled" = enabled ]; then after="$after; sudo systemctl enable $unit"; else after="$after; sudo systemctl disable $unit"; fi
        if [ "$was_active" = active ]; then after="$after; sudo systemctl restart $unit"; else after="$after; sudo systemctl stop $unit"; fi
    else
        echo "   not installed (nothing to back up; restore.sh will disable and remove the new unit)"
        after="sudo systemctl disable --now $unit || true; sudo rm -f /etc/systemd/system/$unit.service; sudo systemctl daemon-reload"
    fi
    run="$HOME/camerahost-$side-run.sh"
    if [ -f "$run" ] && [ ! -e "$backup/$side$run" ]; then print_script "$run"; backup_file "$run" "$side"; fi
    echo "$after" >> "$restore"
done
if [ -e "$HOME/camerahost_femto_current" ]; then
    echo "ln -sfn '$(readlink -f "$HOME/camerahost_femto_current")' '$HOME/camerahost_femto_current'" >> "$restore"
fi
chmod +x "$restore"
echo
echo "== backup: $backup (restore: bash $restore)"

# ---- 3. replace ---------------------------------------------------------------------------------------------
if [ "$source" = v4l2 ] && [ "$femtod_active" = active ]; then
    echo "== stopping and disabling teleop-femtod (stop_femtod=true); a later just deploy-camerahost-femto (source femtod) re-enables it"
    sudo systemctl disable --now teleop-femtod
    touch "$marker"
    echo "sudo systemctl enable --now teleop-femtod; rm -f '$marker'" >> "$restore"
fi
if [ "$source" = femtod ] && [ -e "$marker" ]; then
    echo "== re-enabling teleop-femtod (a source=v4l2 deploy stopped it)"
    sudo systemctl enable --now teleop-femtod
    rm -f "$marker"
    femtod_active=$(systemctl is-active teleop-femtod 2>/dev/null || true)
fi

app="$HOME/camerahost_femto_deploy_$stamp"
mkdir -p "$app"
cp -a "$bundle/app/." "$app/"
ln -sfn "$app" "$HOME/camerahost_femto_current"
echo "== app: $app (~/camerahost_femto_current); the DaBai's ~/camerahost_current is untouched"

if [ "$source" = v4l2 ]; then
    # The colour nodes may be gone after femtod let go of the cameras; femto-record.sh brings them back the same way.
    for side in $sides; do
        node=$(colour_node "$side"); p=$(usb_port "$side")
        for _ in 1 2 3 4 5 6 7 8 9 10; do [ -e "$node" ] && break; sleep 1; done
        if [ ! -e "$node" ] && [ -e "/sys/bus/usb/devices/2-$p/authorized" ]; then
            echo "== $node missing after 10 s: re-authorizing USB 2-$p"
            echo 0 | sudo tee "/sys/bus/usb/devices/2-$p/authorized" > /dev/null; sleep 1
            echo 1 | sudo tee "/sys/bus/usb/devices/2-$p/authorized" > /dev/null
            for _ in 1 2 3 4 5 6 7 8 9 10; do [ -e "$node" ] && break; sleep 1; done
        fi
        [ -e "$node" ] || echo "WARNING: $node is still missing; the $side sender waits for it and reopens it when it appears"
    done
elif [ "$femtod_installed" != true ]; then
    echo "WARNING: teleop-femtod is not installed (just deploy-femtod): the senders open V4L2 after the fallback timeout and stay there until it answers"
elif [ "$femtod_active" != active ]; then
    echo "WARNING: teleop-femtod is $femtod_active: the senders open V4L2 after the fallback timeout and return to its tap when it answers"
fi

for side in $sides; do
    unit="teleop-camerahost-$side"
    install -m 0755 "$bundle/run/camerahost-$side-run.sh" "$HOME/camerahost-$side-run.sh"
    sudo install -m 0644 "$bundle/units/$unit.service" "/etc/systemd/system/$unit.service"
done
sudo systemctl daemon-reload
for side in $sides; do
    unit="teleop-camerahost-$side"
    sudo systemctl enable "$unit"
    sudo systemctl restart "$unit"
done
sleep 3
status=0
for side in $sides; do
    unit="teleop-camerahost-$side"
    echo
    echo "== $unit ($source)"
    if ! systemctl show -p ExecStart --value "$unit" | grep -q "camerahost-$side-run.sh"; then
        echo "WARNING: $unit's ExecStart is not ~/camerahost-$side-run.sh: a drop-in overrides it (see the backup)"
        status=1
    fi
    systemctl status "$unit" --no-pager -n 0 || status=1
    journalctl -u "$unit" --no-pager -n 12 -o cat || true
done
echo
echo "== to undo: bash $restore"
exit $status
