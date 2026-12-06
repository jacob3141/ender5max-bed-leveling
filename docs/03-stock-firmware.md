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

`prtouch_v2.py` is the heart: it talks to both MCUs, runs the probe moves, evaluates the
force curve and acts as the "probe" for Klipper's `bed_mesh`. Creality publishes only a
small loader for it (the real logic ships as a compiled library); the printer we worked on
carried the full Python source (`PR_VERSION = 307`, GPLv3 header by Creality), which is the
base of this project.

## Stock homing (`G28`)

```mermaid
flowchart TD
    A[G28] --> B{z_ready == 1?}
    B -- yes --> Z[Z is NOT probed again<br/>old zero is kept]
    B -- no --> C[park XY at centre]
    C --> D["COARSE_HOME_Z → run_G28_Z(accurate=False)"]
    D --> E[random spot 4–8 mm from centre]
    E --> F[move bed up at 2× probe speed<br/>trigger threshold ×2]
    F --> G{3 consistent taps?}
    G -- no, up to 20× --> F
    G -- yes --> H[Z = 0 at the coarse trigger point<br/>z_ready = 1]
```

Important details from the source:

* `COARSE_HOME_Z` calls `run_G28_Z(False)`: **only the coarse probe** is used for the zero.
  The more precise second stage in `run_G28_Z` is skipped.
* As long as `z_ready` is set, `G28` does not touch Z at all. Home cold, heat the bed, home
  again → the cold zero is still used.
* The bed heater keeps running during homing.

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
