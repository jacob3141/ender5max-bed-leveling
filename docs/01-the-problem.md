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

Causes 1 and 2 make every single measurement noisy. Causes 3 and 4 make the *whole*
mesh wrong by a temperature-dependent amount. Cause 5 adds a tilt that slowly gets worse.
Cause 6 breaks the edges. Together they explain why "it worked yesterday" is so common
with this printer.

![Mechanics](img/mechanics.svg)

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
