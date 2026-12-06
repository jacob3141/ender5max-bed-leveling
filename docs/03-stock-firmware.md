# 3. How the stock firmware is built

Creality OS on the Ender 5 Max (tested: firmware `V1.2.0.24`, board `F004`) is a Buildroot
Linux running **Klipper** (Python 3.8 on a MIPS SoC) plus Moonraker, with three
microcontrollers: `mcu` (motion), `nozzle_mcu` (toolhead) and `leveling_mcu` (load cells).

## Building blocks

```mermaid
flowchart TB
    subgraph UI["User interfaces"]
        G[Guppy Screen / Creality screen]
        M[Mainsail / Fluidd]
        S[Slicer start G-code]
    end
    subgraph CFG["printer_data/config (macros)"]
        PS[gcode_macro.cfg<br/>PRINT_START, START_PRINT, ...]
        SL[sensorless.cfg<br/>homing_override, _HOME_Z, xyz_ready]
        PC[printer.cfg<br/>prtouch_v2, bed_mesh, stepper_z, heater_bed]
    end
    subgraph KL["Klipper host (klippy)"]
        BM[extras/bed_mesh.py<br/>BED_MESH_CALIBRATE, profiles]
        PR[extras/prtouch_v2.py<br/>load-cell probe logic]
        HM[homing / toolhead]
    end
    subgraph MCU["Microcontrollers"]
        MM[mcu – Z steps during probing]
        LM[leveling_mcu – 4× HX711, trigger]
    end
    G & M & S --> PS & SL & BM
    PS --> SL
    SL --> PR
    BM -->|"probe points"| PR
    PR <--> MM
    PR <--> LM
    PC -.configures.-> PR & BM
```

`prtouch_v2` is the heart: it talks to both MCUs, runs the probe moves, evaluates the
force curve and acts as the "probe" for Klipper's `bed_mesh`. Creality OS ships it
**compiled** (`prtouch_v2.pyc`, `PR_VERSION = 307`, plus `prtouch_v2_wrapper….so`);
Creality's public Klipper repositories contain only a small loader.

Our printer was not in factory state when this project started (see
[Our starting point](#our-starting-point) below). Among other things a Python source of the
module had already been put in place of the `.pyc`, from an earlier attempt of ours to modify
the firmware. We checked it against the shipped
bytecode: compiled with the printer's Python 3.8, all 76 functions are identical except
`add_stepper`, which had received a small defensive change. We restored that function from
the bytecode, so [`reference/prtouch_v2.stock.py`](../reference/prtouch_v2.stock.py) now
compiles to exactly the factory `.pyc` (76 / 76 functions, same bytecode and constants).
It is the base of this project; all descriptions on this page refer to it and to the
factory configuration in `/usr/share/klipper/config/F004/` on the printer.

## Stock homing (`G28`)

Creality patched Klipper's `extras/homing.py`: `G28 Z` does not use a normal endstop
(`stepper_z` has a TMC virtual endstop configured, but it is never used for Z) – it calls
`probe.mcu_probe.run_G28_Z()` directly. The factory `sensorless.cfg` reaches it via
`homing_override` → `_HOME_Z` → `G28 Z`.

```mermaid
flowchart TD
    A[G28] --> B{z_ready == 1?}
    B -- yes --> Z[Z is NOT probed again<br/>old zero is kept]
    B -- no --> C["park XY at centre<br/>G28 Z → run_G28_Z(accurate=True)"]
    C --> W[nozzle hotter than hot_min_temp + 5?<br/>→ cool it down first]
    W --> E[coarse: random spot 4–8 mm from centre]
    E --> F[bed up at 2× probe speed, 6 mm/s<br/>trigger threshold ×2]
    F --> G{3 consistent taps?}
    G -- no, up to 20× --> F
    G -- yes --> P[precision: spot ±1 mm from centre<br/>run_step_prtouch: up to 5 dynamic taps at 3 mm/s, median]
    P --> K[check tap: |z| > 1 mm?]
    K -- yes, up to 3× --> P
    K -- no --> H[Z = 0 at the precision result<br/>nozzle back to its old target, z_ready = 1]
```

Important details from the source:

* The zero comes from **dynamic** taps at the factory probe speed (3 mm/s), the median of
  up to 5. The check tap only rejects gross errors (> 1 mm).
* The probing spot is **random** (±1 mm around the centre), so two homings never measure
  the same point.
* As long as `z_ready` is set, `G28` does not touch Z at all. Home cold, heat the bed, home
  again → the cold zero is still used.
* The bed heater keeps running during homing.
* `COARSE_HOME_Z` (`run_G28_Z(False)`, coarse stage only) also exists as a command but is
  not used by the factory macros.

## Stock mesh (`BED_MESH_CALIBRATE`)

```mermaid
flowchart TD
    A[BED_MESH_CALIBRATE] --> B[probe_ready: 4 corner taps<br/>→ estimated bed plane]
    B --> C[for each mesh point: run_G29_Z]
    C --> D["run_step_prtouch: up to 5 dynamic taps<br/>stop early when 3 agree within probe_min_3err<br/>result = median"]
    D --> C
    C --> E[after last point: tap the centre again<br/>'step lost check']
    E --> F{"|z| > lost_step_dis (0.5 mm)?"}
    F -- yes --> G[re-home and re-probe everything]
    F -- no --> H[bed_mesh_post_proc]
    G --> H
    H --> I[re-probe points that differ<br/>too much from their neighbours]
    I --> J[add noz_ex_com to every point<br/>shift mesh so centre ≥ noz_ex_com]
```

## How a single stock tap works (`run_step_prtouch` + `cal_tri_data`)

1. The host tells the main MCU to step Z towards the nozzle at `speed` (factory: 3 mm/s) and the
   leveling MCU to start sampling (12 ms) with a high-pass/low-pass filter and a threshold.
2. When the filtered force exceeds `tri_min_hold…tri_max_hold`, the leveling MCU raises the
   sync pin, the main MCU stops.
3. The host receives the last N force samples and step positions. It filters the force
   again, normalises it, "rotates" the curve so that the first and last sample are level,
   and takes the minimum as the knee. The Z position at that time is interpolated from the
   step buffer.
4. This is done for every channel and averaged; repeated up to 5× and the median taken.

The weak spots: the knee depends on filter settings and on how steep the contact is, the
sampling interval is 0.036 mm of travel at 3 mm/s, and heater noise/drift goes straight into the
curve. See [1. The problem](01-the-problem.md) for the measured consequences.

## Our starting point

This project did **not** start from a factory-fresh printer. Before it began, our printer
already had:

* the [Creality Helper Script](https://github.com/Guilouz/Creality-Helper-Script) installed
  (Guppy Screen, Mainsail on port 4409, a few macro packages),
* probe `speed: 2` instead of the factory 3,
* a Python source of `prtouch_v2` in place of the compiled module (an earlier attempt of
  ours to modify the firmware), with two small changes:
  an extra `fine_speed` option for the precision taps (default = `speed`) and
  `COARSE_HOME_Z` switched to the full `run_G28_Z(True)`; `sensorless.cfg` called
  `COARSE_HOME_Z` instead of `G28 Z`. Net effect: the stock homing procedure, at 2 mm/s,
* a defensive change in `add_stepper` (no functional effect).

The measurements on [page 1](01-the-problem.md) labelled "stock" were taken with the stock
probing algorithm in this state, i.e. slower than factory (1–2 mm/s instead of 3 mm/s). Everything described as
"stock" on this page is the factory state (see the top of this page for how we verified it).
This repository installs over either state: it replaces the module and the Z homing macro.
