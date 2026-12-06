# Ender 5 Max – precise hot bed leveling

A rework of the load-cell bed leveling ("PRTouch", `prtouch_v2`) of the **Creality Ender 5 Max**
running Creality OS / Klipper. Goal: home, print, and get a perfect first layer **every time**
without touching the Z offset.

> **⚠️ Experimental.** A hobby project, developed and tested on **one** printer, with
> **extensive help from AI tools** (Claude by Anthropic) – for analysing Creality's module,
> writing the code and writing this documentation. All results shown were measured on the real
> printer, but nobody else has reviewed the code or the documentation yet, and it changes the
> part of the firmware that moves the bed into the nozzle. Use at your own risk, stay at the
> printer during the first runs, and please report problems.

| | Stock | This project |
|---|---|---|
| Contact detection | while moving, 12 ms samples, filtered knee | at standstill, 5 µm steps, averaged force, line-fit intersection |
| Heater during probing | on | off, measured at a controlled 70 °C |
| Single hot measurement | ±0.03 mm, outliers +0.07 mm | ±0.002–0.006 mm |
| Homing | dynamic taps (median of up to 5), heater on, skipped if Z already homed | exact hot measurement on every `G28` |
| Mesh | quick, noisy, at an uncontrolled temperature | 9 × 9, 2 runs, quality checks, least-squares fit (measured ≈ 0.003 mm) |
| Bed tilt (2 Z motors on 1 driver) | undetected | squared mechanically before every calibration |

![dynamic vs static probing](docs/img/dynamic_vs_static.svg)

## Is this for me?

* You have an **Ender 5 Max** – stock is fine, no Helper Script or other mods needed.
* Your first layer is good in one print and bad in the next, or good in some areas and bad
  in others, and you keep changing the Z offset.
* You are comfortable typing a few commands over SSH. An installer script does the rest:
  it checks your printer, backs up the stock files, and can be undone at any time with
  `uninstall.sh`. The [installation guide](docs/05-install.md) explains every step,
  including enabling root.

What changes for you afterwards: one calibration of about 2 hours (the printer does it
alone), a slicer start G-code of one line, and every print starts with 5 minutes of bed soak
and a careful hot homing. No Z offset to fiddle with.

New here? Read [7. FAQ and glossary](docs/07-faq.md) first, then
[5. Installation](docs/05-install.md).

## Documentation

1. [What is wrong with the stock bed leveling](docs/01-the-problem.md)
2. [The sensors: load cells, HX711, heater interference](docs/02-sensors.md)
3. [How the stock firmware is built](docs/03-stock-firmware.md)
4. [Our solution in detail](docs/04-our-solution.md)
5. [Installation and use](docs/05-install.md)
6. [Measured results](docs/06-results.md)
7. [FAQ, glossary and troubleshooting](docs/07-faq.md)

## Repository layout

```
klippy/extras/prtouch_v2.py      probe module (Creality's source + our static probe, commands)
klippy/extras/static_fit.py      least-squares averaging of mesh runs
config/settings.cfg              values that override the stock printer.cfg (probe, Z, bed heater)
config/static_homing.cfg         G28 → static hot Z homing
config/static_mesh.cfg           BED_ALIGN + BED_MESH_CALIBRATE override
config/print_start.cfg           PRINT_START for the slicer (soak, home hot, load mesh)
scripts/install.sh               checks, backs up the stock files, installs
scripts/uninstall.sh             removes everything and restores the stock module
scripts/e5m-gc, e5m-con          send commands / read the console over SSH (no web UI needed)
patches/prtouch_v2.diff          our changes against the base module
reference/prtouch_v2.stock.py    the base module (Creality, PR_VERSION 307; compiles to the factory .pyc)
docs/                            documentation and diagrams
```

## Status

* Developed and tested on one Ender 5 Max, Creality OS `V1.2.0.24`, with a glass plate and
  later a resin build plate. That printer runs Guppy Screen and Mainsail; the **stock
  Creality touch screen has not been tested** – reports welcome.
* Experimental, built with extensive help from AI tools (see the warning at the top). Use at
  your own risk. Stay at the printer during the first runs.
* The installer and uninstaller were tested on a copy of the stock files on the printer, not
  yet on a second, unmodified printer.
* Console messages and code comments are in German for now.

## License

`prtouch_v2.py` is © Creality and distributed under the GNU GPLv3 (see the header of the
file). Our changes and all other files in this repository are also licensed under the
**GNU GPLv3** – see [LICENSE](LICENSE). Klipper is © Kevin O'Connor and contributors, GPLv3.

This project is not affiliated with or endorsed by Creality.
