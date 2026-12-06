# 1. What is wrong with the stock bed leveling?

The Ender 5 Max is a large CoreXY printer (400 × 400 mm bed). The bed moves in Z, the
toolhead moves only in X/Y. Z is measured with **load cells under the bed** ("PRTouch"):
the nozzle itself is the probe. In theory that is the best possible probe, because it
measures exactly the point where the plastic later meets the bed. In practice the stock
firmware gets a lot of it wrong.

## Symptoms

* The first layer is fine in one print and scratches in the next one, with exactly the same
  settings. People end up changing the Z offset all the time.
* Some spots of the bed are too close or too far, other spots are fine; this changes
  between meshes.
* After a few minutes of printing, the first layer gets worse even though nothing was
  changed.
* After some time the whole bed is slightly tilted to one side.

## Causes we found (measured, not guessed)

| # | Cause | Effect (measured on our printer) |
|---|---|---|
| 1 | **Dynamic probing**: the bed moves at 3 mm/s (factory `speed: 3`; coarse homing taps at 6 mm/s) while the load cells deliver one value every 12 ms. Contact is estimated afterwards from a filtered force curve. | 0.036 mm of travel per sample at 3 mm/s. Even with our slower setting at the time (1–2 mm/s) single hot probes scattered ±0.03 mm, outliers up to +0.07 mm. |
| 2 | **Bed heater disturbs the load cells.** The 230 V heater is switched by an SSR. Every switching pulse heats the load cells and the bed, so the force signal drifts strongly while the heater works. | Hot probing is ~10× noisier than cold. The drift can be larger than the contact signal itself (contact slope measured as *positive*). |
| 3 | **Cold homing, hot printing.** The stock `G28` homes Z with dynamic taps at a random spot near the centre while the heater works, typically when you press "home" (often cold), and **skips Z completely** if Z is already marked as homed. The mesh is measured at a different temperature than the print. | Cold vs. hot mesh differ by up to **0.2 mm** at the front corners. |
| 4 | **The bed keeps moving while it soaks.** Plate and bed expand for minutes after the target temperature is reached. | ~0.004–0.0055 mm per °C; prints started on an un-soaked bed needed +0.03 mm more offset after a few minutes. |
| 5 | **Two Z motors on one driver.** Both lead screws are driven by the same TMC2209. If one side loses steps (e.g. a fast Z move with a heavy glass plate), nothing notices it – the bed stays tilted. | We found the bed ~1 mm lower on one side (distance to the bottom stop: 0.5 mm left vs. 1.5 mm right). |
| 6 | **Springy bed mounting.** The plate sits on springs ~3 cm inside the load cells. At the edges the plate gives way under the probing force. | Coarse taps at the edge read up to 0.12 mm too deep. |
| 7 | **Mesh post-processing.** After probing, Creality adds a fixed "nozzle expansion" value (`noz_ex_com`) to every point and shifts the whole mesh so the centre is at least that value. | Not wrong as such, but invisible: the mesh you see is not what was measured. We keep it on purpose (+0.085 mm) and document it. |

On a stock printer cause 3 is built in: the factory leveling macros (`G29`,
`PRINT_CALIBRATION_EXT` in `gcode_macro.cfg`) pass the factory default bed temperature of
**45 °C** (`variable_default_bed_temp: 45`) as the bed limit to the nozzle cleaning step
before the mesh, and owners report that the screen's leveling waits until the bed has
cooled down to 45 °C ([Creality forum][f-warp]). The factory mesh is 8 × 8 points
(`probe_count: 8,8`). Most people print PETG/ABS at 70–90 °C.

Causes 1 and 2 make every single measurement noisy. Causes 3 and 4 make the *whole*
mesh wrong by a temperature-dependent amount. Cause 5 adds a tilt that slowly gets worse.
Cause 6 breaks the edges. Together they explain why "it worked yesterday" is so common
with this printer.

![Mechanics](img/mechanics.svg)

## What other owners report

The same symptoms come up again and again in the Creality forum's Ender 5 Max section:

* "auto levelling fixes nothing", the mesh looks "way off"; replies recommend leveling with a
  hot, soaked bed ([thread 53430][f-53430], [thread 34112][f-34112]),
* good and bad areas on the same first layer, nozzle digging into the plate in some spots
  ([thread 52066][f-52066]),
* "the first layer prints the best … but still not good" with a Z offset found by trial
  ([thread 37148][f-37148]),
* prints at 90 °C on a mesh measured at 45 °C ([thread 34044][f-warp]),
* the bed heater: it runs from mains and is switched about 10 times per second; a longer
  `pwm_cycle_time` (0.3 s) is a known community fix ([printer-hub.com][ph-mods]) – we use
  the same value for a different reason (fewer disturbances of the load cells).

The usual community fixes are physical (shims under the plate, PEI or aluminium plates) or a
different probe (Cartographer, Beacon). This project keeps the stock hardware and fixes the
measurement instead.

[f-warp]: https://forum.creality.com/t/5max-bed-warp/34044
[f-53430]: https://forum.creality.com/t/ender-5-max-bed-levelling-issues/53430
[f-34112]: https://forum.creality.com/t/ender-5-max-bed-leveling/34112
[f-52066]: https://forum.creality.com/t/ender-5-max-problem-with-uneven-first-layer/52066
[f-37148]: https://forum.creality.com/t/ender-5-max-bed-mesh-1st-layer-fix-question/37148
[ph-mods]: https://printer-hub.com/posts/creality-ender-5-max-best-mods

## What a good solution has to do

1. Measure contact **at standstill** with averaging, not while moving.
2. Measure **with the heater off** and at a **defined, repeatable temperature**.
3. **Home hot, every time**, at the same spot, with the same protocol as the mesh.
4. Measure the mesh **once, very carefully, hot**, store it and reuse it – do not re-probe
   before every print with a noisy method.
5. **Reject bad measurements** instead of averaging them in.
6. Make sure the bed is **square** before the mesh is measured.

How the hardware works is described in [2. Sensors](02-sensors.md), how the stock firmware
is built in [3. Firmware](03-stock-firmware.md), and what we changed in
[4. Our solution](04-our-solution.md).
