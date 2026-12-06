# 5. Installation and use

> **Read this first.** This modifies the probe module of your printer. It was developed and
> tested on **one** Ender 5 Max (Creality OS `V1.2.0.24`, board `F004`, Guppy Screen, Mainsail).
> Stay next to the printer during the first homing, the first `BED_ALIGN` and the first
> calibration, with a hand on the power switch / emergency stop.
> Console messages and code comments are currently in German.

## Requirements

* Root SSH access to the printer.
* Klipper's Python environment with numpy (`/usr/share/klippy-env/bin/python -c "import numpy"`
  – present in the firmware we used).
* Moonraker/Mainsail or Fluidd is recommended to watch the console.

## 1. Back up

```sh
cd /usr/share/klipper/klippy/extras
mkdir -p /usr/data/backup-prtouch
cp -a prtouch_v2* /usr/data/backup-prtouch/
cp -a /usr/data/printer_data/config /usr/data/backup-prtouch/config
```

## 2. Install the module

Copy the two files from `klippy/extras/` of this repository to the printer:

```sh
scp klippy/extras/prtouch_v2.py klippy/extras/static_fit.py root@<printer>:/usr/share/klipper/klippy/extras/
```

On the printer, disable the compiled stock module so Python loads the new source:

```sh
cd /usr/share/klipper/klippy/extras
[ -f prtouch_v2.pyc ] && mv prtouch_v2.pyc prtouch_v2.pyc.disabled
```

## 3. Install the configuration

Copy `config/static_homing.cfg` and `config/static_mesh.cfg` to
`/usr/data/printer_data/config/`. Then edit your `printer.cfg` as shown in
[`config/printer.cfg.snippet`](../config/printer.cfg.snippet):

* includes (`static_mesh.cfg` and `static_homing.cfg`, the latter **after** `sensorless.cfg`;
  KAMP `adaptive_mesh.cfg` **off**),
* the `static_*` lines in `[prtouch_v2]`,
* Z current, Z speed limits, bed heater PWM period.

Replace your `PRINT_START` with the one in [`config/print_start.cfg`](../config/print_start.cfg)
or adapt yours: heat + soak, `G28`, `BED_MESH_PROFILE LOAD=heiss`, `SET_GCODE_OFFSET Z=0`.

## 4. Restart

Python changes need a full Klipper restart, a `FIRMWARE_RESTART` alone keeps the old module:

```sh
/etc/init.d/S55klipper_service restart
```

If Klipper then reports "Failed automated reset of MCU", wait a few seconds and send
`FIRMWARE_RESTART` again.

## 5. First homing

Send `G28` and watch the console: you should see `[STATIC_HOME] Nullpunkt korrigiert um …`
("zero corrected by …"). Values of a few hundredths of a millimetre are normal.

## 6. Check the bottom stop before the first `BED_ALIGN`

`BED_ALIGN` drives the bed 12 mm beyond Z 406 against the bottom stop with reduced current
(0.6 A). On our printer the stop is at ≈ Z 412. **Verify this on your printer first:** home,
move to Z 400, then step down 1 mm at a time (`FORCE_MOVE STEPPER=stepper_z DISTANCE=1
VELOCITY=1` after `SET_TMC_CURRENT STEPPER=stepper_z CURRENT=0.6`) and watch when both sides
touch. Adjust `variable_over` in `[gcode_macro BED_ALIGN]` if needed. Afterwards set the
current back (`SET_TMC_CURRENT STEPPER=stepper_z CURRENT=1.5`) and home again.

## 7. Calibrate the mesh

Press *Calibrate* in Guppy Screen's bed mesh menu, or send:

```
BED_MESH_CALIBRATE            ; 2 runs (default), ~1¾ h
BED_MESH_CALIBRATE RUNS=1     ; quicker, ±0.007–0.01 mm, no cross-check
```

The command squares the bed, heats to 70 °C (nozzle 150 °C), soaks 5 min, homes, measures
9 × 9 points per run, fits the runs together, stores profile `heiss` and runs `SAVE_CONFIG`
(Klipper restarts). Optional parameters: `RUNS`, `BED_TEMP`, `SOAK`.

Check the end of the console output:

* `Einzelstreuung` (single-measurement scatter) – should be below ~0.01 mm,
* `gueltige Werte pro Punkt min` (minimum valid values per point) – ideally ≥ 1,
* `!!` warnings – points without a valid measurement or too large scatter.

## 8. First print

Print a large single-layer test. No Z offset is needed (ours: 0). If the first layer is too
thin/thick everywhere, the homing or the soak usually differs from the calibration; for a
test, `PRINT_START Z_OFFSET=…` shifts it. If it is wrong only in some areas,
the mesh is the problem – re-run the calibration.

## Commands

| Command | What it does |
|---|---|
| `G28` | Homing with static hot Z measurement at the bed centre (aborts if no valid measurement). |
| `BED_ALIGN` | Squares the bed against the bottom stop, then homes. |
| `BED_MESH_CALIBRATE [RUNS=2] [BED_TEMP=70] [SOAK=300]` | Full calibration → profile `heiss` → `SAVE_CONFIG`. |
| `STATIC_HOME_Z [TRIES=3]` | Z homing only (used by `G28`). |
| `STATIC_MESH2 X=9 PULSE=4 MIN_OFF=12 ABOVE=0.6 TRIES=4 PROFILE=name` | One mesh run. |
| `STATIC_MESH_AVG PROFILES=a,b PROFILE=target ADD=0.085 TEMP=auto` | Fit several runs into one profile. |
| `PRTOUCH_SET STATIC=0/1 SPEED=… PRE_MM=…` | Change probe settings at runtime. |

## Uninstall

```sh
cd /usr/share/klipper/klippy/extras
rm prtouch_v2.py static_fit.py
mv prtouch_v2.pyc.disabled prtouch_v2.pyc
```

Remove the two includes and the `static_*` lines from `printer.cfg`, restore your old
`PRINT_START`, restart Klipper. A firmware update by Creality will most likely overwrite
the module as well.
