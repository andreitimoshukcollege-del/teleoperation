#!/bin/bash
# Headless test of robot/systemd/camerahost-femto-install.sh and the restore.sh it writes: a fake systemctl that keeps
# unit state in files, a fake sudo, a temp HOME. Touches no real unit, /etc or /sys. About 2 minutes (the script waits
# for colour nodes that never appear here). Run: just camerahost-femto-install-test
set -u
repo=${1:-$(cd "$(dirname "$0")/../../.." && pwd)}
sb=$(mktemp -d /tmp/cfst.XXXXXX); trap 'find "$sb" -depth -delete' EXIT
mkdir -p "$sb/bin" "$sb/home" "$sb/etc" "$sb/state"
fail=0; ok() { echo "PASS $1"; }; bad() { echo "FAIL $1"; fail=1; }
cat > "$sb/bin/systemctl" <<EOF
#!/bin/bash
st=$sb/state
echo "systemctl \$*" >> $sb/calls
args=(); for a in "\$@"; do case "\$a" in --*|-p|-n) ;; *) args+=("\$a") ;; esac; done
cmd=\${args[0]}; unit=\${args[\${#args[@]}-1]}; unit=\${unit%.service}
get() { cat "\$st/\$1.\$2" 2>/dev/null || echo "\$3"; }
case "\$cmd" in
  is-active) v=\$(get "\$unit" active inactive); echo "\$v"; [ "\$v" = active ] ;;
  is-enabled) [ -e "\$st/\$unit.installed" ] || { echo not-found; exit 1; }; v=\$(get "\$unit" enabled disabled); echo "\$v"; [ "\$v" = enabled ] ;;
  show) case "\$*" in
     *FragmentPath*) [ -e "\$st/\$unit.installed" ] && cat "\$st/\$unit.installed"; true ;;
     *DropInPaths*) true ;;
     *ExecStart*) echo "{ path=$sb/home/camerahost-\${unit#teleop-camerahost-}-run.sh ; argv[]=x }" ;;
   esac ;;
  cat) cat "\$(cat "\$st/\$unit.installed" 2>/dev/null)" 2>/dev/null; true ;;
  list-units) [ -e "\$st/recording" ] && echo "femto-restore-123.timer loaded active waiting x"; true ;;
  enable|disable|start|stop|restart)
     now=false; for a in "\$@"; do [ "\$a" = --now ] && now=true; done
     case "\$cmd" in
       enable) echo enabled > "\$st/\$unit.enabled"; if \$now; then echo active > "\$st/\$unit.active"; fi ;;
       disable) echo disabled > "\$st/\$unit.enabled"; if \$now; then echo inactive > "\$st/\$unit.active"; fi ;;
       start|restart) echo active > "\$st/\$unit.active"; echo "\$unit \$(readlink $sb/home/camerahost_femto_current) \$(tail -1 $sb/home/camerahost-\${unit#teleop-camerahost-}-run.sh 2>/dev/null)" >> $sb/starts ;;
       stop) echo inactive > "\$st/\$unit.active" ;;
     esac ;;
  daemon-reload|status) true ;;
esac
EOF
cat > "$sb/bin/sudo" <<EOF
#!/bin/bash
echo "SUDO \$*" >> $sb/calls
case "\$1" in
  systemctl) exec "\$@" ;;
  install) # the unit copy: record that the unit is installed, in the sandbox
     dest=\${@: -1}; u=\$(basename "\$dest" .service); echo "$sb/etc/\$u.service" > $sb/state/\$u.installed; cp "\${@: -2:1}" "$sb/etc/\$u.service" ;;
  *) true ;;
esac
EOF
printf '#!/bin/bash\ntrue\n' > "$sb/bin/journalctl"
chmod +x "$sb/bin/"*
export PATH="$sb/bin:$PATH" HOME="$sb/home"

bundle() {  # <source>: a bundle like the recipe's, with recognisable wrappers
    local b="$sb/bundle-$1"; [ -d "$b" ] && find "$b" -depth -delete; mkdir -p "$b/app" "$b/units" "$b/run"
    echo "$1" > "$b/app/Teleop.CameraHost.dll"
    cp "$repo"/robot/systemd/teleop-camerahost-{left,right}.service "$b/units/"
    cp "$repo/robot/systemd/camerahost-femto-install.sh" "$b/"
    for s in left right; do printf '#!/bin/bash\nexec dotnet serve %s-%s\n' "$1" "$s" > "$b/run/camerahost-$s-run.sh"; done
    echo "$b"
}
deploy() { bash "$(bundle "$2")/camerahost-femto-install.sh" "$1" "$2" "$3" > "$sb/out-$1" 2>&1; }
femtod() { echo "$sb/etc/teleop-femtod.service" > "$sb/state/teleop-femtod.installed"; echo "$1" > "$sb/state/teleop-femtod.active"; echo "$2" > "$sb/state/teleop-femtod.enabled"; }
line_of() { grep -n -F -- "$2" "$1" | head -1 | cut -d: -f1; }

# --- finding 9: the v4l2 guard looks at is-enabled and transitional states, not only active
for st in "activating enabled" "inactive enabled" "deactivating disabled" "active disabled"; do
    femtod $st; : > "$sb/calls"
    if deploy 9-$(echo $st | tr ' ' -) v4l2 false; then bad "v4l2 deploy refused with femtod $st"; else
        if grep -q "^SUDO" "$sb/calls"; then bad "v4l2 refusal with femtod $st changed nothing"; else ok "v4l2 refused, nothing changed, femtod $st"; fi
    fi
done
femtod inactive disabled; if deploy 9-off v4l2 false && grep -q "this deploy: none" "$sb/home/camerahost-femto-backup/9-off/restore.sh"; then ok "v4l2 proceeds with femtod inactive+disabled, leaves it alone"; else bad "v4l2 with femtod off"; cat "$sb/out-9-off"; fi
# activating + enabled with stop_femtod: it is disabled and stopped
femtod activating enabled; : > "$sb/calls"
deploy 9-stop v4l2 true && grep -q "SUDO systemctl disable --now teleop-femtod" "$sb/calls" && [ "$(cat $sb/state/teleop-femtod.enabled)" = disabled ] \
    && ok "stop_femtod disables an activating femtod" || bad "stop_femtod with activating femtod"
# a manual recording in progress: refused in both modes
touch "$sb/state/recording"
for m in femtod v4l2; do : > "$sb/calls"; if deploy rec-$m $m true || grep -q "^SUDO" "$sb/calls"; then bad "refused during femto-record ($m)"; else ok "refused during femto-record ($m), nothing changed"; fi; done
rm "$sb/state/recording"

# --- finding 3 + 4, the reviewer's scenario: deploy v4l2 stop_femtod=true, then deploy femtod, then run its restore.sh
find "$sb/home" -mindepth 1 -delete; find "$sb/etc" "$sb/state" -type f -delete; : > "$sb/starts"
femtod active enabled
deploy A v4l2 true || { bad "deploy A"; cat "$sb/out-A"; }
[ -e "$sb/home/camerahost-femto-backup/femtod-stopped-by-deploy" ] && [ "$(cat $sb/state/teleop-femtod.active)" = inactive ] && ok "A: femtod stopped, marker set" || bad "A: femtod stop"
appA=$(readlink "$sb/home/camerahost_femto_current")
deploy B femtod false || { bad "deploy B"; cat "$sb/out-B"; }
[ "$(cat $sb/state/teleop-femtod.active)" = active ] && [ ! -e "$sb/home/camerahost-femto-backup/femtod-stopped-by-deploy" ] && ok "B: femtod re-enabled, marker gone" || bad "B: femtod re-enable"
r="$sb/home/camerahost-femto-backup/B/restore.sh"
ln_l=$(line_of "$r" "ln -sfn"); fd_l=$(line_of "$r" "sudo systemctl disable --now teleop-femtod"); mk_l=$(line_of "$r" "touch '")
rs_l=$(line_of "$r" "restart teleop-camerahost-"); dr_l=$(line_of "$r" "daemon-reload"); cp_l=$(line_of "$r" "camerahost-left-run.sh'")
echo "   restore.sh B lines: files(left wrapper)=$cp_l ln=$ln_l femtod-disable=$fd_l marker=$mk_l daemon-reload=$dr_l first-restart=$rs_l"
[ -n "$fd_l" ] && [ -n "$mk_l" ] && ok "finding 3: B's restore.sh disables femtod and puts the marker back" || bad "finding 3: no femtod undo in B's restore.sh"
[ -n "$ln_l" ] && [ -n "$rs_l" ] && [ "$cp_l" -lt "$ln_l" ] && [ "$ln_l" -lt "$fd_l" ] && [ "$fd_l" -lt "$dr_l" ] && [ "$dr_l" -lt "$rs_l" ] \
    && ok "finding 4: files < symlink < femtod < daemon-reload < restarts" || bad "finding 4: order"
grep -q "ln -sfn '$appA'" "$r" && ok "B's restore.sh points the symlink at A's app" || bad "B's symlink target"
rA="$sb/home/camerahost-femto-backup/A/restore.sh"
[ "$(line_of "$rA" "ln -sfn" 2>/dev/null || echo 0)" = "" ] && grep -q "rm -f '$sb/home/camerahost_femto_current'" "$rA" && ok "A's restore.sh (no app before) removes the symlink" || bad "A's restore.sh symlink"
grep -q "sudo systemctl enable teleop-femtod" "$rA" && grep -q "sudo systemctl start teleop-femtod" "$rA" && [ "$(line_of "$rA" "start teleop-femtod")" -lt "$(line_of "$rA" "daemon-reload")" ] \
    && ok "A's restore.sh re-enables and starts femtod before the senders" || bad "A's restore.sh femtod"
# run B's restore.sh: plain V4L2 back, femtod off, and each sender started on A's app and A's wrapper
: > "$sb/starts"
timeout 120 bash "$r" > "$sb/out-restore" 2>&1 || { bad "B's restore.sh ran"; cat "$sb/out-restore"; }
[ "$(cat $sb/state/teleop-femtod.active)" = inactive ] && [ "$(cat $sb/state/teleop-femtod.enabled)" = disabled ] && ok "after restore: femtod stopped and disabled" || bad "after restore: femtod"
[ -e "$sb/home/camerahost-femto-backup/femtod-stopped-by-deploy" ] && ok "after restore: marker back" || bad "after restore: marker"
grep -q "v4l2-left" "$sb/home/camerahost-left-run.sh" && grep -q "v4l2-right" "$sb/home/camerahost-right-run.sh" && ok "after restore: A's v4l2 wrappers back" || bad "after restore: wrappers"
if [ "$(grep -c . "$sb/starts")" = 2 ] && ! grep -v -F "$appA" "$sb/starts" | grep -q . && grep -q "teleop-camerahost-left .*v4l2-left" "$sb/starts"; then
    ok "after restore: both senders (re)started on A's app with A's wrappers"; else bad "after restore: sender starts"; cat "$sb/starts"; fi
[ "$fail" = 0 ] && echo "camerahost-femto-install-test: PASS" || echo "camerahost-femto-install-test: FAIL"
exit $fail
