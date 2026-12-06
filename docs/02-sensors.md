# 2. The sensors: how the Ender 5 Max measures Z

![Signal chain](img/signal_chain.svg)

## Hardware

| Part | What it is | Notes |
|---|---|---|
| Load cells | 4 strain-gauge load cells, one under each corner of the bed carrier | Channel mapping on our printer: CH0 rear-right, CH1 front-right, CH2 front-left, CH3 rear-left (verified with a 246 g test weight). |
| ADC | 4 × HX711, 24-bit | ≈ 80 samples/s → one value every 12 ms (`tri_acq_ms: 12`). The values are raw counts; a contact produces a few thousand counts. |
| `leveling_mcu` | GD32E230 (`CR-K1-MAX-LEVELING-V1.0.0`) | Reads the HX711s, filters, compares against a threshold, keeps a ring buffer, can average N samples on request (`DEAL_AVGS`). |
| `mcu` (main) | GD32F303 | During a probe move it generates the Z steps itself and stops when the leveling MCU raises the sync/trigger pin (`step_swap_pin` / `pres_swap_pin`). |
| Z drive | 2 stepper motors, **one** TMC2209 (`stepper_z`), 4 mm lead screws | No way to detect or correct a tilt in software. |
| Bed heater | 230 V AC, switched by an SSR | PID-controlled; every pulse is a sudden local heat input right above the load cells. |

## What the load cells actually see

The sum of the four channels is the total force on the bed. When the nozzle touches the plate
and the bed keeps moving up, the force rises linearly with the distance travelled ("contact
line"). Before contact the force should be constant ("baseline"). The contact point is where
the two lines meet.

In practice the baseline is **not** constant:

* **Heater pulses.** While the bed heater is working, the signal drifts and jumps. With the
  heater off, the signal becomes quiet after about 15 s. This was the single biggest noise
  source we measured.
* **Thermal drift after a pulse.** Even with the heater off, the heat of the last pulse
  travels through the bed into the load cells. The baseline then drifts by several hundred
  counts per µm of travel. A drift of −500…−800/µm is larger than a soft contact
  (−200…−300/µm) – the knee in the curve becomes invisible or fake.
* **Thermal expansion of the bed.** The plate surface moves by ≈ 0.004–0.0055 mm per °C.
  A measurement at 72 °C and one at 68 °C differ by ~0.02 mm just because of temperature.
* **Springs.** Near the edges the plate sits on springs. The contact line there is flatter
  (−30…−220/µm instead of −400…−1000/µm), and a fast approach pushes the plate down before
  the measurement even starts.

## Consequences for probing

* Any method that measures *while moving* inherits the 12 ms sampling (0.036 mm at the factory 3 mm/s)
  plus the filter lag.
* Any method that measures *while the heater works* inherits the heater noise.
* Any method that measures at an *uncontrolled temperature* inherits ~0.005 mm/°C.
* Any method that approaches too fast or from too low near the edges measures the spring,
  not the surface.

Our solution addresses all four: it measures at standstill, with the heater off, at a
controlled temperature, and always approaches from free air. See
[4. Our solution](04-our-solution.md).
