# 5. Installation and use

This guide assumes an **unmodified Ender 5 Max** – stock firmware, stock touch screen, no
Helper Script. If you have already modified your printer, the same steps apply; the notes
marked *modified printers* tell you what is different.

> **Read this first.**
> * This replaces the probe module of your printer. It was developed and tested on **one**
>   Ender 5 Max (Creality OS `V1.2.0.24`, board `F004`). That printer runs Guppy Screen and
>   Mainsail; **the stock Creality touch screen was not tested** with this project.
> * Stay next to the printer during the first homing, the first `BED_ALIGN` and the first
>   calibration, with a hand on the power switch.
> * Rooting and modifying the firmware is at your own risk; Creality's warranty terms may
>   treat it as grounds to void the warranty ([e5m-ck.com][ck-root]).
> * Console messages and code comments are currently in German. The messages you need to
>   read are translated in this guide.

## What you need

| | |
|---|---|
| Printer | Ender 5 Max with Creality OS. Tested only with `V1.2.0.24` (Settings → System shows the version). |
| Root access | Step 0 below. |
| A computer | Windows 10/11, macOS or Linux. All three have `ssh` and `scp` built in (on Windows: PowerShell). |
| This repository | *Code → Download ZIP* on GitHub, unpack it, open a terminal in that folder. |
| Time | ≈ 30 min installation, then ≈ 2 h for the first calibration (the printer works alone). |

You do **not** need the Creality Helper Script, Guppy Screen, Mainsail or Fluidd.

## 0. Enable root and connect

1. On the printer's screen open **Settings → System → Root account information**, read the
   disclaimer (it has a countdown), tick the box and confirm. The screen then shows the root
   user name and password. Reboot the printer.
   The guide at [e5m-ck.com][ck-root] says this needs firmware `V1.2.0.21` or newer.
2. Note the printer's IP address (shown in the network settings of the screen).
3. On your computer:

   ```sh
   ssh root@<printer-ip>
   ```

   Answer `yes` to the host key question and type the password **shown on your screen** (it
   is not echoed). Different sources quote different passwords for different firmware
   versions and production dates ([e5m-ck.com][ck-ssh], [zevaryx][zevaryx]) – always use the
   one your screen shows. Do not change the root password: on the related K1 printers this is
   reported to cause a boot loop ([openk1.org][openk1]).

Three kinds of commands appear in this guide:

* shell commands (`cd`, `cp`, `mv`, …) – type them **in this SSH session on the printer**,
* commands starting with `scp` – type them **on your computer**, in the folder of this
  repository,
* Klipper commands in capitals (`G28`, `BED_MESH_CALIBRATE`, …) – type them in the console of
  Mainsail/Fluidd, or over SSH with the `gc` helper from [step 6](#6-watching-progress-and-sending-commands-without-a-web-interface).

## 1. Back up

On the printer:

```sh
mkdir -p /usr/data/backup-prtouch
cp -a /usr/share/klipper/klippy/extras/prtouch_v2* /usr/data/backup-prtouch/
cp -a /usr/data/printer_data/config /usr/data/backup-prtouch/config
```

On your computer, take a copy home as well:

```sh
scp -r root@<printer-ip>:/usr/data/backup-prtouch ./backup-prtouch
```

## 2. Install the module

On your computer:

```sh
scp klippy/extras/prtouch_v2.py klippy/extras/static_fit.py root@<printer-ip>:/usr/share/klipper/klippy/extras/
```

On the printer, disable the compiled stock module so Python loads the new source:

```sh
cd /usr/share/klipper/klippy/extras
[ -f prtouch_v2.pyc ] && mv prtouch_v2.pyc prtouch_v2.pyc.disabled
```

## 3. Install the configuration

On your computer, copy the three config files:

```sh
scp config/static_homing.cfg config/static_mesh.cfg config/print_start.cfg root@<printer-ip>:/usr/data/printer_data/config/
```

Then edit `printer.cfg`. The easiest way without a web interface: copy it to your computer,
edit it with any text editor, copy it back.

```sh
scp root@<printer-ip>:/usr/data/printer_data/config/printer.cfg ./printer.cfg
# edit ./printer.cfg
scp ./printer.cfg root@<printer-ip>:/usr/data/printer_data/config/printer.cfg
```

What to change is in [`config/printer.cfg.snippet`](../config/printer.cfg.snippet). In short:

* **Includes** at the top. A stock `printer.cfg` starts with three includes
  (`sensorless.cfg`, `gcode_macro.cfg`, `printer_params.cfg`); add ours **below** them:

  ```ini
  [include static_mesh.cfg]
  [include static_homing.cfg]
  [include print_start.cfg]
  ```

* In the existing `[prtouch_v2]` section: change `speed` and add the `static_*` lines and
  the other lines listed in the snippet. Keep all pin lines (`pres*_pins`, `step_swap_pin`, …).
* `[printer]`: `max_z_velocity`, `max_z_accel`; `[tmc2209 stepper_z]`: `run_current`;
  `[heater_bed]`: `pwm_cycle_time`; `[bed_mesh]`: `mesh_min`/`mesh_max` (values in the snippet).
* Do **not** touch the block at the end that starts with `#*# <---------------------- SAVE_CONFIG`.

*Modified printers:* if you already have a `PRINT_START` or `START_PRINT` macro (e.g. from
the Helper Script), do not include `print_start.cfg`; adapt your macro instead (heat + soak,
`G28`, `BED_MESH_PROFILE LOAD=heiss`, `SET_GCODE_OFFSET Z=0`). KAMP (`adaptive_mesh.cfg`)
must be **off**, it replaces `BED_MESH_CALIBRATE` as well.

## 4. Change the start G-code in your slicer

This step is easy to miss and important. The stock Ender-5 Max profile in OrcaSlicer only
homes and draws a purge line – it does not soak the bed and does not load a mesh
([OrcaSlicer profile][orca-e5m]). Our mesh is stored under the name `heiss` and is only
used if the print start loads it.

In OrcaSlicer (and Creality Print, which is based on it): *Printer settings → Machine
G-code → Machine start G-code*. Replace the whole content with **one line**:

```
PRINT_START BED_TEMP=[bed_temperature_initial_layer_single] EXTRUDER_TEMP=[nozzle_temperature_initial_layer]
```

`PRINT_START` heats and soaks the bed (5 min), homes hot, loads the mesh, heats the nozzle
and draws its own purge line at the front of the bed.

If your slicer or screen offers **"auto leveling before print"** / **"print calibration"**,
switch it off. On the stock firmware it runs `BED_MESH_CALIBRATE`, which is now the full
2-hour calibration.

## 5. Restart Klipper

Python changes need a full Klipper restart, a `FIRMWARE_RESTART` alone keeps the old module:

```sh
/etc/init.d/S55klipper_service restart
```

If Klipper then reports "Failed automated reset of MCU", wait a few seconds and restart again.

## 6. Watching progress and sending commands without a web interface

With Mainsail or Fluidd you see all messages in the console and type commands there. On a
stock printer you can do the same over SSH, through Moonraker, which is part of the stock
firmware (port 7125). Paste these two lines into the SSH session once (they are lost when
you log out):

```sh
gc() { curl -s -X POST -G http://127.0.0.1:7125/printer/gcode/script --data-urlencode "script=$*"; echo; }
con() { curl -s "http://127.0.0.1:7125/server/gcode_store?count=${1:-30}" | /usr/share/klippy-env/bin/python -c 'import sys,json; [print(m["message"]) for m in json.load(sys.stdin)["result"]["gcode_store"]]'; }
```

Then:

| | |
|---|---|
| `gc G28` | send a command (here: home) |
| `con` | show the last 30 console messages (`con 100` for more) |
| `while sleep 10; do clear; con 25; done` | live console view, stop with Ctrl+C |

Long commands (the calibration) keep `gc` waiting until they are finished – start them in
one SSH session and watch with `con` in a second one. The messages of our module (lines
with `[STATIC_…]`) are also written to `/usr/data/printer_data/logs/klippy.log`.

*Optional:* the community [Creality Helper Script][helper] can install Mainsail or Fluidd.
It is written for the K1 and Ender-3 V3 series; on the Ender 5 Max people use only parts of
it ([Tombraider2006][tomb]). Removing it later requires a factory reset
([pellcorp wiki][pellcorp-reset]).

## 7. First homing

Send `G28` and watch the console (`con`): you should see
`[STATIC_HOME] Nullpunkt korrigiert um …` (= "zero corrected by …"). Values of a few
hundredths of a millimetre are normal.

## 8. Check the bottom stop before the first `BED_ALIGN`

`BED_ALIGN` squares the bed by driving it 12 mm beyond Z 406 against the bottom stop with
reduced current (0.6 A). On our printer the stop is at ≈ Z 412. **Verify this on your
printer first** – home, then:

```
G1 Z400 F900
SET_TMC_CURRENT STEPPER=stepper_z CURRENT=0.6
FORCE_MOVE STEPPER=stepper_z DISTANCE=1 VELOCITY=1      ; repeat, watch both sides
```

Watch when both sides of the bed touch the bottom. Adjust `variable_over` in
`[gcode_macro BED_ALIGN]` (`static_mesh.cfg`) if your stop is somewhere else. Afterwards
`SET_TMC_CURRENT STEPPER=stepper_z CURRENT=1.5` and `G28`.

## 9. Calibrate the mesh

```
BED_MESH_CALIBRATE            ; 2 runs (default), ~1¾ h
BED_MESH_CALIBRATE RUNS=1     ; quicker, ±0.007–0.01 mm, no cross-check
```

The command squares the bed, heats to 70 °C (nozzle 150 °C), soaks 5 min, homes, measures
9 × 9 points per run, fits the runs together, stores profile `heiss` and runs `SAVE_CONFIG`
(Klipper restarts). Optional parameters: `RUNS`, `BED_TEMP`, `SOAK`.

*Stock screen:* according to the factory macros, the screen's leveling function calls
`G29`, which calls `BED_MESH_CALIBRATE` – so it should start this calibration too. **Not
tested**; use the command above if you can.

Check the end of the console output (`con 60`):

* `Einzelstreuung` (single-measurement scatter) – should be below ~0.01 mm,
* `gueltige Werte pro Punkt min` (minimum valid values per point) – ideally ≥ 1,
* `!!` warnings – points without a valid measurement or too large scatter.

Only one hot mesh is stored. If you mostly print at a different bed temperature, calibrate
at that temperature (`BED_MESH_CALIBRATE BED_TEMP=60`) – the bed changes its shape with
temperature (see [6.3](06-results.md#63-temperature)).

## 10. First print

Set the **Z offset on the stock screen to 0** – the homing measures the real contact, no
offset is needed. (On our printer the screen's value is stored in
`/usr/data/z_offset.json`; how the stock screen applies it was not tested.)

Print a large single-layer test. If the first layer is too thin/thick **everywhere**, the
homing or the soak usually differs from the calibration; for a test,
`PRINT_START … Z_OFFSET=0.02` shifts it. If it is wrong **only in some areas**, the mesh is
the problem – run the calibration again.

## Commands

| Command | What it does |
|---|---|
| `G28` | Homing with static hot Z measurement at the bed centre (aborts if no valid measurement). |
| `BED_ALIGN` | Squares the bed against the bottom stop, then homes. |
| `BED_MESH_CALIBRATE [RUNS=2] [BED_TEMP=70] [SOAK=300]` | Full calibration → profile `heiss` → `SAVE_CONFIG`. |
| `PRINT_START BED_TEMP=… EXTRUDER_TEMP=… [SOAK=300] [Z_OFFSET=0]` | Start of every print (from the slicer). |
| `STATIC_HOME_Z [TRIES=3]` | Z homing only (used by `G28`). |
| `STATIC_MESH2 X=9 PULSE=4 MIN_OFF=12 ABOVE=0.6 TRIES=4 PROFILE=name` | One mesh run. |
| `STATIC_MESH_AVG PROFILES=a,b PROFILE=target ADD=0.085 TEMP=auto` | Fit several runs into one profile. |
| `PRTOUCH_SET STATIC=0/1 SPEED=… PRE_MM=…` | Change probe settings at runtime. |

## Uninstall

On the printer:

```sh
cd /usr/share/klipper/klippy/extras
rm prtouch_v2.py static_fit.py
mv prtouch_v2.pyc.disabled prtouch_v2.pyc
cp /usr/data/backup-prtouch/config/printer.cfg /usr/data/printer_data/config/printer.cfg
rm /usr/data/printer_data/config/static_homing.cfg /usr/data/printer_data/config/static_mesh.cfg /usr/data/printer_data/config/print_start.cfg
/etc/init.d/S55klipper_service restart
```

Restoring the old `printer.cfg` also restores its old mesh and settings. Put the slicer's
original start G-code back (OrcaSlicer: select the printer profile again or copy it from
the [profile][orca-e5m]).

## Firmware updates

A Creality firmware update will most likely replace the probe module and may reset
configuration files – we have not tried it. After an update, check whether
`/usr/share/klipper/klippy/extras/prtouch_v2.pyc` is back and `G28` no longer prints
`[STATIC_HOME]`; if so, repeat steps 2–5 (your mesh is in `printer.cfg`, check that it is
still there).

[ck-root]: https://www.e5m-ck.com/?page_id=189
[ck-ssh]: https://www.e5m-ck.com/?page_id=234
[zevaryx]: https://github.com/zevaryx/ender-5-max-firmware
[openk1]: https://www.openk1.org/index.php/articles/rooting-the-k1-max-and-ke
[orca-e5m]: https://github.com/SoftFever/OrcaSlicer/blob/main/resources/profiles/Creality/machine/Creality%20Ender-5%20Max%200.4%20nozzle.json
[helper]: https://github.com/Guilouz/Creality-Helper-Script
[tomb]: https://github.com/Tombraider2006/Ender5Max/blob/main/firmware.md
[pellcorp-reset]: https://pellcorp.github.io/creality-wiki/factory_reset/
