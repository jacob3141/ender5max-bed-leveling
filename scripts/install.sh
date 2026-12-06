#!/bin/sh
# ---------------------------------------------------------------------------
# install.sh – install ender5max-bed-leveling on a Creality Ender 5 Max
#
# Run ON THE PRINTER as root, from the copied repository folder:
#     sh /usr/data/ender5max-bed-leveling/scripts/install.sh
#
# What it does:
#   * checks printer model, firmware version, the stock probe module and printer.cfg,
#   * backs up the stock files to /usr/data/ender5max-bed-leveling-backup (first install),
#   * copies the probe module into Klipper and the config files into
#     printer_data/config/ender5max_bed_leveling/,
#   * adds ONE marked include block at the end of printer.cfg (nothing else is edited),
#   * offers to restart Klipper.
# uninstall.sh undoes all of it. Running install.sh again updates the files.
#
# Options:
#   --force            install on an untested firmware / module version
#   --no-print-start   do not install PRINT_START (you have your own)
#   --yes              do not ask questions (no restart unless --restart)
#   --restart          restart Klipper at the end without asking
# ---------------------------------------------------------------------------
set -e

ROOT="${E5M_ROOT:-}"          # testing only: prefix for all printer paths
HERE="$(cd "$(dirname "$0")/.." && pwd)"
EXTRAS="$ROOT/usr/share/klipper/klippy/extras"
CFGDIR="$ROOT/usr/data/printer_data/config"
PRINTER_CFG="$CFGDIR/printer.cfg"
SUBNAME="ender5max_bed_leveling"
SUBDIR="$CFGDIR/$SUBNAME"
BACKUP="$ROOT/usr/data/ender5max-bed-leveling-backup"
OTA_INFO="$ROOT/etc/ota_info"
BINDIR="$ROOT/usr/bin"
MOONRAKER="http://127.0.0.1:7125"

TESTED_VERSION="1.2.0.24"
TESTED_PYC_MD5="2d0d366c3a094eb587261ab1f6cbf01c"   # stock prtouch_v2.pyc of V1.2.0.24
MARK_BEGIN="# >>> ender5max-bed-leveling (added by install.sh - remove with uninstall.sh)"
MARK_END="# <<< ender5max-bed-leveling"
MODULE_FILES="prtouch_v2.py prtouch_v2.pyc static_fit.py static_fit.pyc"

FORCE=0; NO_PS=0; YES=0; RESTART=ask
for a in "$@"; do
    case "$a" in
        --force) FORCE=1 ;;
        --no-print-start) NO_PS=1 ;;
        --yes) YES=1; [ "$RESTART" = ask ] && RESTART=no ;;
        --restart) RESTART=yes ;;
        *) echo "unknown option: $a"; exit 2 ;;
    esac
done

say()  { echo "$*"; }
ok()   { echo "  ok   $*"; }
warn() { echo "  !!   $*"; }
die()  { echo; echo "ABORTED: $*"; echo "Nothing was changed."; exit 1; }
ask()  { # ask "question" -> 0 for yes
    [ "$YES" = 1 ] && return 1
    printf "%s [y/N] " "$1"; read -r ans
    case "$ans" in y|Y|yes|YES|j|J|ja) return 0 ;; *) return 1 ;; esac
}
printer_state() { # prints Klipper print state (printing, paused, standby, ...) or "unknown"
    [ -n "$ROOT" ] && { echo "${E5M_TEST_STATE:-standby}"; return; }
    python3 - "$MOONRAKER" <<'EOF' 2>/dev/null || echo unknown
import sys, json, urllib.request
r = urllib.request.urlopen(sys.argv[1] + "/printer/objects/query?print_stats=state", timeout=5)
print(json.load(r)["result"]["status"]["print_stats"]["state"])
EOF
}
# "section option" pairs of a config file (comments stripped, lower case)
cfg_options() {
    awk '
        { sub(/[;#].*/, "") }
        /^\[/ { s = tolower($0); gsub(/^\[[ \t]*|[ \t]*\].*$/, "", s); next }
        /^[A-Za-z_][A-Za-z0-9_]*[ \t]*[:=]/ && s != "" {
            o = tolower($0); sub(/[ \t]*[:=].*$/, "", o); print s " " o }
    ' "$1"
}
# "section option" pairs of the SAVE_CONFIG block of printer.cfg
autosave_options() {
    awk '
        /^#\*# <-+ SAVE_CONFIG/ { on = 1; next }
        !on { next }
        { sub(/^#\*#[ \t]?/, "") }
        /^\[/ { s = tolower($0); gsub(/^\[[ \t]*|[ \t]*\].*$/, "", s); next }
        /^[A-Za-z_][A-Za-z0-9_]*[ \t]*[:=]/ && s != "" {
            o = tolower($0); sub(/[ \t]*[:=].*$/, "", o); print s " " o }
    ' "$1"
}

cat <<'EOF'

==========================================================================
 ender5max-bed-leveling – installer

 EXPERIMENTAL. This is a hobby project, developed and tested on ONE
 Ender 5 Max, with extensive help from AI tools (Claude by Anthropic).
 The measurements in the documentation are real, but the code and the
 documentation have not been reviewed by anyone else and may contain
 mistakes. It replaces the probe module that moves your bed into the
 nozzle. Stay at the printer during the first runs. Use at your own risk.
==========================================================================

EOF
if [ "$YES" != 1 ]; then
    printf "Type 'yes' to continue: "; read -r ans
    [ "$ans" = yes ] || die "not confirmed."
fi

# --- 1. checks --------------------------------------------------------------
say; say "Checking ..."
[ -n "$ROOT" ] || [ "$(id -u)" = 0 ] || die "run this as root."
for f in klippy/extras/prtouch_v2.py klippy/extras/static_fit.py config/settings.cfg \
         config/static_homing.cfg config/static_mesh.cfg config/print_start.cfg \
         scripts/e5m-gc scripts/e5m-con; do
    [ -f "$HERE/$f" ] || die "$HERE/$f is missing - copy the whole repository folder."
done
if grep -q "$(printf '\r')" "$HERE/scripts/uninstall.sh" "$HERE/config/settings.cfg" 2>/dev/null; then
    die "the files have Windows line endings (CRLF). Download the ZIP from GitHub again, or clone with 'git config core.autocrlf false'."
fi
[ -d "$EXTRAS" ] || die "$EXTRAS not found - is this a Creality OS printer?"
[ -f "$PRINTER_CFG" ] || die "$PRINTER_CFG not found."

board=$(sed -n 's/^ota_board_name=//p' "$OTA_INFO" 2>/dev/null)
version=$(sed -n 's/^ota_version=//p' "$OTA_INFO" 2>/dev/null)
if [ "$board" = F004 ]; then ok "board F004 (Ender 5 Max)"
elif [ "$FORCE" = 1 ]; then warn "board '${board:-unknown}' is not F004 (Ender 5 Max) - continuing (--force)"
else die "board '${board:-unknown}' is not F004. This project is only for the Ender 5 Max."; fi
if [ "$version" = "$TESTED_VERSION" ]; then ok "firmware $version (tested)"
elif [ "$FORCE" = 1 ]; then warn "firmware '${version:-unknown}' is untested (tested: $TESTED_VERSION) - continuing (--force)"
else die "firmware '${version:-unknown}' is untested (tested: $TESTED_VERSION). Re-run with --force to install anyway."; fi

state=$(printer_state)
case "$state" in
    printing|paused) die "the printer is $state. Run the installer when no print is running." ;;
    unknown) warn "could not ask Moonraker for the printer state - make sure no print is running" ;;
    *) ok "printer is $state" ;;
esac

INSTALLED=0
grep -qF "$MARK_BEGIN" "$PRINTER_CFG" && INSTALLED=1
if grep -qE '^[[:space:]]*\[include[[:space:]]+static_(homing|mesh)\.cfg' "$PRINTER_CFG"; then
    die "printer.cfg already includes static_homing.cfg / static_mesh.cfg (manual installation).
Remove those includes and the settings you merged by hand first (see docs/05-install.md, 'Manual installation')."
fi
if grep -qE '^[[:space:]]*\[include[[:space:]]+adaptive_mesh\.cfg' "$PRINTER_CFG"; then
    die "KAMP (adaptive_mesh.cfg) is included in printer.cfg. It replaces BED_MESH_CALIBRATE as well - comment out that include first."
fi

# Already installed (our .py in place)? Then this is an update and the stock .pyc is
# already in the backup. (Python compiles our .py to a prtouch_v2.pyc next to it - that
# one is ours, not the stock one.)
if [ "$INSTALLED" = 1 ] && [ -f "$EXTRAS/prtouch_v2.py" ]; then
    ok "already installed - updating the files"
else
    if [ "$INSTALLED" = 1 ]; then
        warn "printer.cfg has our include, but the stock module is back (firmware update?)"
    fi
    [ -f "$EXTRAS/prtouch_v2.py" ] && [ "$FORCE" != 1 ] && \
        die "$EXTRAS/prtouch_v2.py exists - the probe module is already modified, a backup would not be stock. (--force to continue anyway)"
    [ -f "$EXTRAS/prtouch_v2.pyc" ] || die "stock module $EXTRAS/prtouch_v2.pyc not found."
    md5=$(md5sum < "$EXTRAS/prtouch_v2.pyc" | cut -d' ' -f1)
    if [ "$md5" = "$TESTED_PYC_MD5" ]; then ok "stock probe module matches the tested version"
    elif [ "$FORCE" = 1 ]; then warn "stock probe module differs from the tested one ($md5) - continuing (--force)"
    else die "the stock probe module differs from the tested version ($md5).
Our module is based on Creality's module of $TESTED_VERSION; a different one may need other changes. (--force to install anyway)"; fi
    NEED_BACKUP=1
fi

# PRINT_START already defined elsewhere?
INSTALL_PS=1
if [ "$NO_PS" = 1 ]; then INSTALL_PS=0; ok "PRINT_START skipped (--no-print-start)"
else
    other=$(grep -lE '^[[:space:]]*\[gcode_macro[[:space:]]+PRINT_START[[:space:]]*\]' "$CFGDIR"/*.cfg "$CFGDIR"/*/*.cfg 2>/dev/null | grep -v "/$SUBNAME/" || true)
    if [ -n "$other" ]; then
        INSTALL_PS=0
        warn "PRINT_START already exists in: $other"
        warn "-> our print_start.cfg is NOT installed. Your macro must heat + soak, G28, BED_MESH_PROFILE LOAD=heiss, SET_GCODE_OFFSET Z=0."
    fi
fi
if grep -qE '^[[:space:]]*\[gcode_macro[[:space:]]+START_PRINT[[:space:]]*\]' "$CFGDIR"/*.cfg 2>/dev/null; then
    warn "a START_PRINT macro exists (Helper Script?). Make sure your slicer calls PRINT_START, not START_PRINT."
fi

# options that would collide with the SAVE_CONFIG block
conflicts=$(autosave_options "$PRINTER_CFG" | sort -u > /tmp/e5m_as.$$; cfg_options "$HERE/config/settings.cfg" | sort -u | grep -xF -f /tmp/e5m_as.$$ || true; rm -f /tmp/e5m_as.$$)
if [ -n "$conflicts" ]; then
    die "these settings are also stored in the SAVE_CONFIG block of printer.cfg:
$conflicts
Klipper would refuse SAVE_CONFIG. Please report this (GitHub issue) with your printer.cfg."
fi
ok "no conflicts with the SAVE_CONFIG block"

# --- 2. backup --------------------------------------------------------------
stamp=$(date +%Y%m%d_%H%M%S)
if [ "${NEED_BACKUP:-0}" = 1 ]; then
    say; say "Backing up stock files to $BACKUP ..."
    if [ -d "$BACKUP" ]; then
        mv "$BACKUP" "$BACKUP.old-$stamp"
        warn "an older backup was moved to $BACKUP.old-$stamp"
    fi
    mkdir -p "$BACKUP/extras"
    for f in $MODULE_FILES; do
        [ -f "$EXTRAS/$f" ] && cp -p "$EXTRAS/$f" "$BACKUP/extras/$f"
    done
    cp -a "$CFGDIR" "$BACKUP/config"
    {
        echo "backup of the stock files, made by install.sh on $stamp"
        echo "firmware: ${version:-unknown}  board: ${board:-unknown}"
        echo "extras:"; (cd "$BACKUP/extras" && md5sum *)
    } > "$BACKUP/info.txt"
    [ -f "$BACKUP/extras/prtouch_v2.pyc" ] || die "backup of prtouch_v2.pyc failed."
    ok "module files: $(ls "$BACKUP/extras" | tr '\n' ' ')"
    ok "whole config folder: $BACKUP/config"
else
    [ -f "$BACKUP/info.txt" ] || warn "no backup found in $BACKUP - uninstall.sh will not be able to restore the stock module"
    cp -p "$PRINTER_CFG" "$BACKUP/printer.cfg.before-update-$stamp" 2>/dev/null || true
fi

# --- 3. module --------------------------------------------------------------
say; say "Installing the probe module ..."
rm -f "$EXTRAS/prtouch_v2.pyc" "$EXTRAS/static_fit.pyc"
cp "$HERE/klippy/extras/prtouch_v2.py" "$HERE/klippy/extras/static_fit.py" "$EXTRAS/"
chmod 644 "$EXTRAS/prtouch_v2.py" "$EXTRAS/static_fit.py"
ok "$EXTRAS/prtouch_v2.py, static_fit.py"

# --- 4. configuration -------------------------------------------------------
say; say "Installing the configuration ..."
mkdir -p "$SUBDIR"
cp "$HERE/config/settings.cfg" "$HERE/config/static_homing.cfg" "$HERE/config/static_mesh.cfg" "$SUBDIR/"
if [ "$INSTALL_PS" = 1 ]; then cp "$HERE/config/print_start.cfg" "$SUBDIR/"
else rm -f "$SUBDIR/print_start.cfg"; fi
ok "$SUBDIR/: $(ls "$SUBDIR" | tr '\n' ' ')"

if [ "$INSTALLED" = 1 ]; then
    ok "printer.cfg already contains the include block"
else
    tmp="$PRINTER_CFG.e5m-tmp"
    awk -v b="$MARK_BEGIN" -v e="$MARK_END" -v inc="[include $SUBNAME/*.cfg]" '
        function block() { print b; print inc; print e; print ""; done = 1 }
        /^#\*# <-+ SAVE_CONFIG/ && !done { block() }
        { print }
        END { if (!done) { print ""; block() } }
    ' "$PRINTER_CFG" > "$tmp"
    grep -qF "[include $SUBNAME/*.cfg]" "$tmp" || { rm -f "$tmp"; die "could not edit printer.cfg."; }
    cat "$tmp" > "$PRINTER_CFG"; rm -f "$tmp"
    ok "include block added to printer.cfg (before the SAVE_CONFIG block)"
fi

# --- 5. console helpers -----------------------------------------------------
chmod 755 "$HERE/scripts/e5m-gc" "$HERE/scripts/e5m-con" 2>/dev/null || true
if [ -d "$BINDIR" ] && ln -sf "$HERE/scripts/e5m-gc" "$BINDIR/e5m-gc" 2>/dev/null \
   && ln -sf "$HERE/scripts/e5m-con" "$BINDIR/e5m-con" 2>/dev/null; then
    ok "console helpers: e5m-gc (send a command), e5m-con (show the console)"
else
    warn "could not link e5m-gc / e5m-con to $BINDIR - call them as $HERE/scripts/e5m-gc"
fi

# --- 6. restart -------------------------------------------------------------
say
restarted=0
if [ -z "$ROOT" ]; then
    if [ "$RESTART" = yes ] || { [ "$RESTART" = ask ] && ask "Restart Klipper now?"; }; then
        /etc/init.d/S55klipper_service restart >/dev/null 2>&1 || true
        restarted=1
        ok "Klipper restarted. If it reports 'Failed automated reset of MCU': wait a few seconds, then send FIRMWARE_RESTART."
    fi
fi
[ "$restarted" = 1 ] || say "Restart Klipper later with:  /etc/init.d/S55klipper_service restart"

cat <<EOF

Done. Next steps (docs/05-install.md, from step 4):
  1. Slicer start G-code, one line:
     PRINT_START BED_TEMP=[bed_temperature_initial_layer_single] EXTRUDER_TEMP=[nozzle_temperature_initial_layer]
     and switch off any "leveling before print" option.
  2. e5m-gc G28      then  e5m-con   -> look for "[STATIC_HOME] Nullpunkt korrigiert um ..."
  3. Check the bottom stop once before the first BED_ALIGN (step 6).
  4. e5m-gc BED_MESH_CALIBRATE   (about 2 h, watch with: e5m-con -f)
  5. Z offset on the screen: 0.

To remove everything:  sh $HERE/scripts/uninstall.sh
EOF
