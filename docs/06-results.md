# 6. Measured results

Everything on this page was measured on our printer (Ender 5 Max, Creality OS `V1.2.0.24`)
and taken from the Klipper log or Moonraker's print history. Nothing is estimated unless it
says so.

## 6.1 Prints

The real test is the first layer. From the moment the full setup was in place (hot static
homing, stored hot mesh, 5 min soak, Z offset 0.03 – 29 Nov 2026, evening) until the glass
plate broke (5 Dec 2026):

| Period | Prints started | Completed | Cancelled | Print time |
|---|---|---|---|---|
| 26–29 Nov, before the setup was complete (offset fiddling, test prints) | 20 | 8 | 10 (+2 interrupted) | – |
| 29 Nov evening – 5 Dec, full setup, glass plate | 11 | **10** | **0** (1 interrupted before the first move) | **≈ 105 h** |

Eight of the ten were the same 12.3 h PETG part (bed 70 °C), printed on different
days. **No Z offset was changed between
them.**

Not all cancellations in the week before were caused by the leveling: on 29 Nov we also
found that matte PETG was over-extruded (flow 0.88 needed), which had been hidden by raising
the Z offset.

## 6.2 Single measurement repeatability

| Method | Condition | Scatter |
|---|---|---|
| Stock dynamic tap (at 2 mm/s, slower than factory) | bed cold | ±0.01–0.02 mm (5 × homing + 5 points) |
| Stock dynamic tap (at 1–2 mm/s) | bed 70 °C, heater working | **±0.03 mm, outliers +0.07 mm** |
| Static probe | bed cold | σ ≈ **0.001 mm** |
| Static probe with thermal protocol | bed 70 °C | **0.002–0.006 mm** (repeat of the same point) |

### How far off is a stock-style tap?

Every `G28` first does a coarse tap with the stock algorithm (at 1 mm/s) and then the
static measurement at the same spot. The log prints the difference. All hot homings with
the thermal protocol from 1–6 Dec:

| Date | Coarse tap vs. exact contact |
|---|---|
| 01.12. 16:06 | 0.047 mm |
| 02.12. 09:21 | 0.048 mm |
| 02.12. 22:37 | 0.058 mm |
| 03.12. 17:44 | 0.038 mm |
| 04.12. 07:43 | 0.058 mm |
| 04.12. 22:12 | 0.055 mm |
| 05.12. 17:49 | 0.056 mm |
| 05.12. 18:42 | 0.030 mm |
| 05.12. 22:54 | 0.055 mm |
| 05.12. 23:23 | 0.061 mm |
| 05.12. 23:24 | 0.085 mm |
| 06.12. 00:48 | 0.045 mm |

The coarse tap always stops too late (the nozzle is already pressed into the bed), by
**0.030–0.085 mm, varying by 0.055 mm** from one homing to the next. A stock zero carries
this variation directly into the first layer; the static measurement removes it.

## 6.3 Temperature

| What | Measured |
|---|---|
| Cold vs. hot (70 °C) mesh | up to **0.2 mm** different at the front corners, centre 0.01–0.03 mm |
| Bed height vs. temperature (glass) | 0.004–0.0055 mm/°C |
| Bed height vs. temperature (resin plate, from the mesh fit) | 0.0107 mm/°C |
| Print started without soak | first layer fine, after a few minutes too close; needed +0.03 mm |
| Bed temperature while probing, old pulse control (`PULSE=2`) | oscillated **67–75 °C** |
| Bed temperature while probing, model-based pulses (`PULSE=4`) | **69.7–70.7 °C** |

Effect of the temperature term in the fit (two short test runs, resin plate): scatter of a
single measurement **0.021 mm without** temperature correction, **0.007 mm with** it.

## 6.4 Mechanics

| What | Measured |
|---|---|
| Bed tilt found before the recalibration (gap to the bottom stop) | left 0.5 mm, right 1.5 mm |
| Approach from 0.25 mm above the expected contact after a height jump | right edge read up to **0.3 mm too low** (plate pushed down on its springs); fixed with 0.6 mm |
| Coarse taps at the springy edges | up to 0.12 mm too deep |
| Drift correction with reference points (dropped idea) | scatter 0.0175 mm instead of 0.0075 mm without it |

## 6.5 Mesh calibration

### Resin plate, first calibration (5 Dec, 3 runs, before patches 27–29)

* Scatter of a single measurement after the fit: **0.0075 mm**
* Estimated error of the fitted mesh: **≈ 0.004 mm**
* Plate shape (range of the mesh): ≈ 0.39 mm (front middle low, right edge high)

This mesh turned out to be invalid afterwards because the bed was tilted (see 6.4) – it was
replaced by the calibration below.

### Resin plate, after squaring the bed (6 Dec, 2 runs, current version)

Full calibration with the current code (`BED_MESH_CALIBRATE`, `BED_ALIGN` first, 9 × 9, 2 runs,
`PULSE=4`, `ABOVE=0.6`, agreement rule):

| | Run 1 | Run 2 |
|---|---|---|
| Duration | 50.6 min | 52.6 min |
| Valid points | **81 / 81** | **81 / 81** |
| … of which valid by the agreement rule (soft spots at the edges) | 3 | 4 |
| Range of the measured surface | 0.446 mm | 0.461 mm |

Fit of both runs (`STATIC_MESH_AVG`):

| | Value |
|---|---|
| Scatter of a single measurement | **0.0041 mm** (with temperature term 0.0040 – not needed, the bed held 70 °C) |
| Offset between the runs | **±0.0001 mm** |
| Valid values per point | at least 2 (every point measured validly in both runs) |
| Estimated error of the fitted mesh | **≈ 0.003 mm** |
| Plate shape (range of the final mesh) | 0.454 mm |

Point-by-point comparison of the two runs (81 points):

| \|run 2 − run 1\| | Points |
|---|---|
| < 0.0025 mm | 27 |
| 0.0025 – 0.005 mm | 24 |
| 0.005 – 0.0075 mm | 11 |
| 0.0075 – 0.01 mm | 11 |
| 0.01 – 0.0125 mm | 6 |
| 0.0125 – 0.0153 mm | 2 |

rms difference 0.0058 mm (= 0.0041 mm × √2, consistent with the fit), mean difference
+0.0002 mm, largest 0.0153 mm at the front edge (102, 5).

**Open point.** In both runs the bed centre measured +0.047 mm relative to the homing zero
(0.0471 / 0.0474), almost exactly the size of the homing correction of that calibration
(0.0449 mm). With the glass plate the centre of the mesh matched the homing zero (≈ 0.004 mm).
The runs are stable against each other, so it is not drift during the runs. Not yet
clarified: whether the plate rose right after homing (this time the bed was heated from
33 °C after `BED_ALIGN` and soaked only 5 min) or whether the zero correction did not take
effect. A test (soak, `G28`, then repeated measurements at the centre) is planned; until
then, check the first layer of the first print carefully.
