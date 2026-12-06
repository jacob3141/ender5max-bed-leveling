# 5. Installation and use

This guide assumes an **unmodified Ender 5 Max** – stock firmware, stock touch screen, no
Helper Script. If you have already modified your printer, the same steps apply; the notes
marked *modified printers* tell you what is different.

> **⚠️ Experimental – read this first.**
> * This is a hobby project. It was developed and tested on **one** Ender 5 Max (Creality OS
>   `V1.2.0.24`, board `F004`), with **extensive help from AI tools** (Claude by Anthropic) –
>   for the analysis of the stock module, the code and this documentation. The measurements
>   were made on the real printer, but nobody else has reviewed the code or the guide yet.
>   Expect mistakes.
> * It replaces the probe module – the part that decides when the bed stops moving towards
>   the nozzle. Stay next to the printer during the first homing, the first `BED_ALIGN` and
>   the first calibration, with a hand on the power switch.
> * Our printer runs Guppy Screen and Mainsail; **the stock Creality touch screen was not
>   tested** with this project.
> * Rooting and modifying the firmware is at your own risk; Creality's warranty terms may
>   treat it as grounds to void the warranty ([e5m-ck.com][ck-root]).
> * Console messages and code comments are currently in German. The messages you need to
>   read are translated in this guide.

## What you need

| | |
|---|---|
| Printer | Ender 5 Max with Creality OS. Tested only with `V1.2.0.24` (Settings → System shows the version); the installer refuses other versions unless you pass `--force`. |
| Root access | Step 0 below. |
| A computer | Windows 10/11, macOS or Linux. All three have `ssh` and `scp` built in (on Windows: PowerShell). |
| This repository | *Code → Download ZIP* on GitHub, unpack it. |
| Time | ≈ 15 min installation, then ≈ 2 h for the first calibration (the printer works alone). |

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

* commands starting with `scp` – type them **on your computer**, in a terminal,
* shell commands (`sh …`, `e5m-con`, …) – type them **in the SSH session on the printer**,
* Klipper commands in capitals (`G28`, `BED_MESH_CALIBRATE`, …) – type them in the console of
  Mainsail/Fluidd, or over SSH with `e5m-gc` ([step 3](#3-watching-progress-and-sending-commands-without-a-web-interface)).

## 1. Copy the repository to the printer

Unpack the ZIP. On your computer, open a terminal **in the folder that contains** the unpacked
folder and copy it to the printer (rename the folder to `ender5max-bed-leveling` first if it
is called `ender5max-bed-leveling-main`):

```sh
scp -r ender5max-bed-leveling root@<printer-ip>:/usr/data/
```

## 2. Run the installer

On the printer:

```sh
sh /usr/data/ender5max-bed-leveling/scripts/install.sh
```

The installer shows the warning above and asks you to type `yes`. Then it

1. **checks** that this is an Ender 5 Max (`F004`) with the tested firmware, that the probe
   module is the unmodified stock one (by checksum), that no print is running, that nothing
   conflicts with your `printer.cfg` (KAMP, an existing installation, an own `PRINT_START`,
   values stored by `SAVE_CONFIG`). If anything is wrong it stops **before changing
   anything** and says why;
2. **backs up** the stock probe module and your whole config folder to
   `/usr/data/ender5max-bed-leveling-backup/`;
3. copies our probe module into Klipper (`/usr/share/klipper/klippy/extras/`);
4. copies the config files into a folder of their own,
   `printer_data/config/ender5max_bed_leveling/`;
5. adds **one** marked block at the end of `printer.cfg` – nothing else in it is changed:

   ```ini
   # >>> ender5max-bed-leveling (added by install.sh - remove with uninstall.sh)
   [include ender5max_bed_leveling/*.cfg]
   # <<< ender5max-bed-leveling
   ```

   Klipper merges sections with the same name and the later value wins, so the settings in
   [`settings.cfg`](../config/settings.cfg) (probe settings, Z current and speed, bed
   heater PWM) override the stock values without editing them;
6. installs two console helpers, `e5m-gc` and `e5m-con` (next step);
7. asks whether to restart Klipper – say yes. (If Klipper then reports "Failed automated
   reset of MCU", wait a few seconds and send `FIRMWARE_RESTART`.)

Keep a copy of the backup on your computer as well:

```sh
scp -r root@<printer-ip>:/usr/data/ender5max-bed-leveling-backup ./ender5max-bed-leveling-backup
```

Options: `--no-print-start` (you have your own `PRINT_START`), `--force` (untested firmware
or module – only if you know what you are doing), `--yes` / `--restart` (no questions).
Running the installer again updates the files (e.g. after downloading a newer version).

*Modified printers:* if you already have a `PRINT_START` macro, the installer leaves it alone
and does not install ours; your macro must heat + soak, `G28`, `BED_MESH_PROFILE LOAD=heiss`
and `SET_GCODE_OFFSET Z=0`. A `START_PRINT` macro (Helper Script) is not touched – make sure
your slicer calls `PRINT_START`. KAMP (`adaptive_mesh.cfg`) must be **off**, it replaces
`BED_MESH_CALIBRATE` as well; the installer stops if it is included.

## 3. Watching progress and sending commands without a web interface

With Mainsail or Fluidd you see all messages in the console and type commands there. On a
stock printer the installer's two helpers do the same over SSH, through Moonraker (part of
the stock firmware):

| | |
|---|---|
| `e5m-gc G28` | send a Klipper command (here: home) and wait until it is done |
| `e5m-con` | show the last 30 console messages (`e5m-con 100` for more) |
| `e5m-con -f` | follow the console live, stop with Ctrl+C |

Long commands (the calibration) keep `e5m-gc` waiting until they are finished – start them
in one SSH session and watch with `e5m-con -f` in a second one. The messages of our module
(lines with `[STATIC_…]`) are also written to `/usr/data/printer_data/logs/klippy.log`.

(The printer's own `curl` is a reduced version that does not understand the usual options;
the helpers use Python instead.)

*Optional:* the community [Creality Helper Script][helper] can install Mainsail or Fluidd.
It is written for the K1 and Ender-3 V3 series; on the Ender 5 Max people use only parts of
it ([Tombraider2006][tomb]). Removing it later requires a factory reset
([pellcorp wiki][pellcorp-reset]).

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

## 5. First homing

Send `G28` (`e5m-gc G28`) and watch the console (`e5m-con`): you should see
`[STATIC_HOME] Nullpunkt korrigiert um …` (= "zero corrected by …"). Values of a few
hundredths of a millimetre are normal.

## 6. Check the bottom stop before the first `BED_ALIGN`

`BED_ALIGN` squares the bed by driving it 12 mm beyond Z 406 against the bottom stop with
reduced current (0.6 A). On our printer the stop is at ≈ Z 412. **Verify this on your
printer first** – home, then:

```
G1 Z400 F900
SET_TMC_CURRENT STEPPER=stepper_z CURRENT=0.6
FORCE_MOVE STEPPER=stepper_z DISTANCE=1 VELOCITY=1      ; repeat, watch both sides
```

Watch when both sides of the bed touch the bottom. Adjust `variable_over` in
`[gcode_macro BED_ALIGN]` (`config/static_mesh.cfg`, then run the installer again) if your
stop is somewhere else. Afterwards `SET_TMC_CURRENT STEPPER=stepper_z CURRENT=1.5` and `G28`.

## 7. Calibrate the mesh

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

Check the end of the console output (`e5m-con 60`):

* `Einzelstreuung` (single-measurement scatter) – should be below ~0.01 mm,
* `gueltige Werte pro Punkt min` (minimum valid values per point) – ideally ≥ 1,
* `!!` warnings – points without a valid measurement or too large scatter.

Only one hot mesh is stored. If you mostly print at a different bed temperature, calibrate
at that temperature (`BED_MESH_CALIBRATE BED_TEMP=60`) – the bed changes its shape with
temperature (see [6.3](06-results.md#63-temperature)).

## 8. First print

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
sh /usr/data/ender5max-bed-leveling/scripts/uninstall.sh
```

It removes the include block from `printer.cfg`, deletes
`printer_data/config/ender5max_bed_leveling/`, removes our module, puts the stock module
back from the backup and offers to restart Klipper. Everything else in `printer.cfg` stays
as it is; the `heiss` mesh remains stored in the `SAVE_CONFIG` block but is no longer used.
With `--restore-printer-cfg` it also puts back the `printer.cfg` from before the first
installation (everything saved since then – e.g. a new input shaper calibration – is lost).
A copy of the current `printer.cfg` is always kept in the backup folder.

Afterwards put the slicer's original start G-code back (OrcaSlicer: select the printer
profile again or copy it from the [profile][orca-e5m]) and run the stock leveling once. You
can install again at any time.

We tested install → update → uninstall on a copy of the stock files on the printer: after
uninstalling, module and configuration were byte-identical to the stock files.

## Firmware updates

A Creality firmware update will most likely replace the probe module and may reset
configuration files – we have not tried it. **Uninstall before an update**, update, then
run the installer again: it checks whether the new stock module is still the tested one and
refuses otherwise. If you updated without uninstalling, simply run the installer again – it
notices that the stock module is back and makes a new backup of it.

## Manual installation

If you prefer to do it by hand, or your printer is too different for the installer: back up
`/usr/share/klipper/klippy/extras/prtouch_v2.pyc` and your config folder, copy
`klippy/extras/prtouch_v2.py` and `static_fit.py` to `/usr/share/klipper/klippy/extras/`,
move the stock `prtouch_v2.pyc` out of that folder (Python must load the new source), copy the
four files from `config/` into `printer_data/config/ender5max_bed_leveling/`, add the include
block shown in step 2 at the end of `printer.cfg` (above the `SAVE_CONFIG` block) and restart
Klipper with `/etc/init.d/S55klipper_service restart`. A `FIRMWARE_RESTART` alone keeps the
old module loaded.

[ck-root]: https://www.e5m-ck.com/?page_id=189
[ck-ssh]: https://www.e5m-ck.com/?page_id=234
[zevaryx]: https://github.com/zevaryx/ender-5-max-firmware
[openk1]: https://www.openk1.org/index.php/articles/rooting-the-k1-max-and-ke
[orca-e5m]: https://github.com/SoftFever/OrcaSlicer/blob/main/resources/profiles/Creality/machine/Creality%20Ender-5%20Max%200.4%20nozzle.json
[helper]: https://github.com/Guilouz/Creality-Helper-Script
[tomb]: https://github.com/Tombraider2006/Ender5Max/blob/main/firmware.md
[pellcorp-reset]: https://pellcorp.github.io/creality-wiki/factory_reset/
