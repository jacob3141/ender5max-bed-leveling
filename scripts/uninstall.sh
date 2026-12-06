#!/bin/sh
# ---------------------------------------------------------------------------
# uninstall.sh – remove ender5max-bed-leveling and restore the stock probe module
#
# Run ON THE PRINTER as root:
#     sh /usr/data/ender5max-bed-leveling/scripts/uninstall.sh
#
# What it does:
#   * removes the include block from printer.cfg (the rest of printer.cfg stays as it is),
#   * deletes printer_data/config/ender5max_bed_leveling/,
#   * removes our probe module and puts the stock files from the backup back,
#   * offers to restart Klipper.
# The mesh profile 'heiss' stays in the SAVE_CONFIG block of printer.cfg; it is unused
# and harmless. The backup folder is kept.
#
# Options:
#   --restore-printer-cfg   also put back the printer.cfg from the backup (= the state
#                           before the first install; loses everything saved since)
#   --yes                   do not ask questions (no restart unless --restart)
#   --restart               restart Klipper at the end without asking
# ---------------------------------------------------------------------------
set -e

ROOT="${E5M_ROOT:-}"          # testing only: prefix for all printer paths
EXTRAS="$ROOT/usr/share/klipper/klippy/extras"
CFGDIR="$ROOT/usr/data/printer_data/config"
PRINTER_CFG="$CFGDIR/printer.cfg"
SUBDIR="$CFGDIR/ender5max_bed_leveling"
BACKUP="$ROOT/usr/data/ender5max-bed-leveling-backup"
BINDIR="$ROOT/usr/bin"
MOONRAKER="http://127.0.0.1:7125"
MARK_BEGIN="# >>> ender5max-bed-leveling (added by install.sh - remove with uninstall.sh)"
MARK_END="# <<< ender5max-bed-leveling"
MODULE_FILES="prtouch_v2.py prtouch_v2.pyc static_fit.py static_fit.pyc"

RESTORE_CFG=0; YES=0; RESTART=ask
for a in "$@"; do
    case "$a" in
        --restore-printer-cfg) RESTORE_CFG=1 ;;
        --yes) YES=1; [ "$RESTART" = ask ] && RESTART=no ;;
        --restart) RESTART=yes ;;
        *) echo "unknown option: $a"; exit 2 ;;
    esac
done

ok()   { echo "  ok   $*"; }
warn() { echo "  !!   $*"; }
die()  { echo; echo "ABORTED: $*"; echo "Nothing was changed."; exit 1; }
ask()  {
    [ "$YES" = 1 ] && return 1
    printf "%s [y/N] " "$1"; read -r ans
    case "$ans" in y|Y|yes|YES|j|J|ja) return 0 ;; *) return 1 ;; esac
}
printer_state() {
    [ -n "$ROOT" ] && { echo "${E5M_TEST_STATE:-standby}"; return; }
    python3 - "$MOONRAKER" <<'EOF' 2>/dev/null || echo unknown
import sys, json, urllib.request
r = urllib.request.urlopen(sys.argv[1] + "/printer/objects/query?print_stats=state", timeout=5)
print(json.load(r)["result"]["status"]["print_stats"]["state"])
EOF
}

echo; echo "ender5max-bed-leveling – uninstall"; echo
[ -n "$ROOT" ] || [ "$(id -u)" = 0 ] || die "run this as root."
[ -f "$BACKUP/extras/prtouch_v2.pyc" ] || die "no backup of the stock module in $BACKUP/extras.
Without it the stock module cannot be restored. A factory reset restores it as well."
[ -f "$PRINTER_CFG" ] || die "$PRINTER_CFG not found."
state=$(printer_state)
case "$state" in
    printing|paused) die "the printer is $state. Run this when no print is running." ;;
    unknown) warn "could not ask Moonraker for the printer state - make sure no print is running" ;;
esac
if [ "$RESTORE_CFG" = 1 ] && [ ! -f "$BACKUP/config/printer.cfg" ]; then
    die "--restore-printer-cfg: $BACKUP/config/printer.cfg not found."
fi
[ "$YES" = 1 ] || ask "Remove ender5max-bed-leveling and restore the stock probe module?" || die "not confirmed."

stamp=$(date +%Y%m%d_%H%M%S)

# printer.cfg
cp -p "$PRINTER_CFG" "$BACKUP/printer.cfg.before-uninstall-$stamp"
if [ "$RESTORE_CFG" = 1 ]; then
    cat "$BACKUP/config/printer.cfg" > "$PRINTER_CFG"
    ok "printer.cfg restored from the backup (current one saved as $BACKUP/printer.cfg.before-uninstall-$stamp)"
elif grep -qF "$MARK_BEGIN" "$PRINTER_CFG"; then
    tmp="$PRINTER_CFG.e5m-tmp"
    awk -v b="$MARK_BEGIN" -v e="$MARK_END" '
        $0 == b { skip = 1; next }
        skip && $0 == e { skip = 0; drop_blank = 1; next }
        skip { next }
        drop_blank && /^[ \t]*$/ { drop_blank = 0; next }
        { drop_blank = 0; print }
    ' "$PRINTER_CFG" > "$tmp"
    if grep -qF "$MARK_BEGIN" "$tmp"; then rm -f "$tmp"; die "could not edit printer.cfg."; fi
    cat "$tmp" > "$PRINTER_CFG"; rm -f "$tmp"
    ok "include block removed from printer.cfg (copy: $BACKUP/printer.cfg.before-uninstall-$stamp)"
else
    warn "printer.cfg has no include block of ours - left unchanged"
fi

# configuration folder
if [ -d "$SUBDIR" ]; then rm -rf "$SUBDIR"; ok "removed $SUBDIR"; fi

# module
for f in $MODULE_FILES; do rm -f "$EXTRAS/$f"; done
for f in $MODULE_FILES; do
    [ -f "$BACKUP/extras/$f" ] && cp -p "$BACKUP/extras/$f" "$EXTRAS/$f"
done
ok "stock module restored: $(ls "$BACKUP/extras" | tr '\n' ' ')"

# console helpers
for f in e5m-gc e5m-con; do
    [ -L "$BINDIR/$f" ] && rm -f "$BINDIR/$f"
done

echo
restarted=0
if [ -z "$ROOT" ]; then
    if [ "$RESTART" = yes ] || { [ "$RESTART" = ask ] && ask "Restart Klipper now?"; }; then
        /etc/init.d/S55klipper_service restart >/dev/null 2>&1 || true
        restarted=1; ok "Klipper restarted."
    fi
fi
[ "$restarted" = 1 ] || echo "Restart Klipper with:  /etc/init.d/S55klipper_service restart"
cat <<EOF

Done. Also:
  * put your slicer's original start G-code back,
  * run the stock leveling once (the stock module does not use the 'heiss' mesh).
The backup stays in $BACKUP (delete it when you no longer need it).
EOF
