# 7. FAQ, glossary and troubleshooting

## In one paragraph

The Ender 5 Max measures the bed with the nozzle itself: four load cells under the bed feel
when the nozzle touches it. The stock firmware does this while the bed is moving, at 45 °C,
with the heater running – that is fast, but every measurement is off by a few hundredths of
a millimetre, and the bed has a different shape at printing temperature. This project
measures **standing still, with the heater briefly off, at exactly 70 °C**, very slowly and
carefully, **once**. The result is stored and reused for every print. Every print then only
measures one point (the centre, for the zero) with the same careful method.

## Glossary

| Term | Meaning |
|---|---|
| **Homing** (`G28`) | The printer finds its zero position. For Z this means: where does the nozzle touch the bed? |
| **Z offset** | A constant correction added to Z for the whole bed. With this project it should be 0. |
| **Mesh** / **bed mesh** | A grid of measured heights (here 9 × 9 points). Klipper raises and lowers Z while printing so the nozzle follows the bed. |
| **Profile** | A stored mesh with a name. Ours is called `heiss` (German for "hot"). |
| **Soak** | Waiting after the bed has reached its temperature, so plate and bed stop expanding (5 min). |
| **Load cell** | A small metal bar with strain gauges that bends under force. Four of them carry the bed. |
| **Klipper** | The firmware running on the printer's Linux computer (the screen unit). Commands like `G28`, `BED_MESH_CALIBRATE` are Klipper commands. |
| **Moonraker** | The program that lets slicers, apps and web interfaces talk to Klipper (port 7125). |
| **Mainsail / Fluidd** | Web interfaces for Klipper. Not part of the stock firmware. |
| **Root / SSH** | Administrator access to the printer's Linux system, used to copy files and edit the configuration. |
| **`printer.cfg`** | Klipper's main configuration file, in `/usr/data/printer_data/config/`. |
| **`SAVE_CONFIG`** | Writes measured values (like the mesh) to the end of `printer.cfg` and restarts Klipper. |

## FAQ

**Do I have to root my printer?**
Yes – the module and the configuration can only be changed with root access. Creality
offers root in the screen's settings (see [Installation, step 0](05-install.md#0-enable-root-and-connect)).

**Can I go back to stock?**
Yes: `sh /usr/data/ender5max-bed-leveling/scripts/uninstall.sh` puts the stock module back
from the backup the installer made and removes our files (see
[Uninstall](05-install.md#uninstall)). You can install again later.

**Who made this, and how reliable is it?**
One Ender 5 Max owner, with extensive help from AI tools (Claude by Anthropic) for the
analysis, the code and the documentation. The numbers in [results](06-results.md) were
measured on the real printer. Nobody else has reviewed it yet – treat it as experimental.

**Does it work with the stock Creality touch screen?**
It should – everything runs inside Klipper, and the screen sends normal Klipper commands.
But our printer runs Guppy Screen, so the stock screen was **not tested**. Please report
your experience.

**Does it work with Creality Print / Creality Cloud?**
Printing from any slicer works as long as the start G-code calls `PRINT_START` (see
[step 4](05-install.md#4-change-the-start-g-code-in-your-slicer)). Turn off any "leveling
before print" option.

**How long does it take?**
Every print: the heat-up time, plus 5 min soak, plus the hot homing before the first
line. Calibration: about 1¾ h with 2 runs, about 1 h with `RUNS=1`.

**How often do I have to calibrate?**
Once, and again after changing the build plate, working on the bed or Z axis, or if the first
layer gets worse in some areas. We did not need to recalibrate during ≈ 105 h of printing
with the glass plate ([results](06-results.md#61-prints)).

**I print at a different bed temperature.**
Calibrate at that temperature: `BED_MESH_CALIBRATE BED_TEMP=60` and use the same value in
the slicer. The homing at print start also measures at the print temperature.

**I changed the build plate (glass, PEI, the stock plate).**
Run the calibration again. Different plates have a different shape and expand differently
(we measured 0.004–0.0055 mm/°C on glass, 0.0107 mm/°C on the resin plate).

**Is `BED_ALIGN` safe?** It drives the bed against the mechanical bottom stop with reduced
motor current (0.6 A instead of 1.5 A); the motors slip instead of pushing hard. Check the
position of the stop on your printer once before using it
([step 6](05-install.md#6-check-the-bottom-stop-before-the-first-bed_align)).

**Will a Creality firmware update remove it?** Probably – see
[Firmware updates](05-install.md#firmware-updates).

**Does this work on a K1 or another Creality printer?** Not tested. The K1 series uses load
cells and a module with the same name, but bed size, Z mechanics and the `BED_ALIGN` stop
are specific to the Ender 5 Max. Do not install it on another printer.

## Troubleshooting

Messages are in German; the important ones:

| Message | Meaning | What to do |
|---|---|---|
| `PRINT_START: kein Mesh-Profil 'heiss'` | No calibrated mesh stored. | Run `BED_MESH_CALIBRATE`. |
| `STATIC_HOME_Z: exakte Messung in der Mitte nach N Versuchen ungueltig` | The careful centre measurement failed N times; homing aborted on purpose. | Check that nothing touches the bed or nozzle (filament blob on the nozzle tip!), clean the nozzle, try again. |
| `STATIC_MESH: Bett muss auf Solltemperatur geregelt sein` | A mesh run was started with a cold bed. | Use `BED_MESH_CALIBRATE`, it heats by itself. |
| `STATIC_MESH: Fenster ohne Messpunkt (Abkuehlung zu schnell?)` | The bed cooled down too quickly during a heater-off pause (draught, open enclosure). | Close doors/windows, try again. |
| `!! STATIC_MESH_AVG: N Punkte ohne gueltige Messung` | Some points could not be measured. | Run the calibration again; if always the same points, check the plate there. |
| `!! STATIC_MESH_AVG: Streuung … - Messung pruefen!` | Measurements scatter more than expected. | Check the plate is clean and lies flat, nothing loose; recalibrate. |
| `Failed automated reset of MCU` after a restart | Timing issue of Creality's MCUs. | Wait a few seconds, `FIRMWARE_RESTART`. |
| First layer too thin or too thick **everywhere** | Zero differs from the calibration (soak, plate, temperature). | Check bed temperature and soak; test with `PRINT_START … Z_OFFSET=±0.02`. |
| First layer wrong **in some areas** | Mesh does not match the plate. | Recalibrate (`BED_MESH_CALIBRATE`). |

## Further reading

* Klipper's own load cell probe documentation – the mainline approach to the same kind of
  sensor: [Load Cell](https://www.klipper3d.org/Load_Cell.html)
* Why Z changes while a printer warms up: [Ellis' Print Tuning Guide – thermal drift](https://ellis3dp.com/Print-Tuning-Guide/articles/troubleshooting/first_layer_squish_consistency_issues/thermal_drift.html)
* Community resources for the Ender 5 Max:
  [e5m-ck.com](https://www.e5m-ck.com/) (guides, root, SSH),
  [Tombraider2006/Ender5Max](https://github.com/Tombraider2006/Ender5Max) (Russian; configs, mods),
  [zevaryx/ender-5-max-firmware](https://github.com/zevaryx/ender-5-max-firmware) (firmware images, root tools),
  [Xorlent/Ender-5-Max](https://github.com/Xorlent/Ender-5-Max) (bed shims),
  [Creality forum, Ender 5 Max](https://forum.creality.com/c/ender-5-max/119).
