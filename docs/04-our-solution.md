# 4. Our solution in detail

The idea in one sentence: **measure rarely, but very carefully, hot and at standstill –
and make homing use exactly the same measurement.**

```mermaid
flowchart LR
    subgraph once["Once (after changing the plate, ~1¾ h)"]
        A[BED_MESH_CALIBRATE] --> A1[BED_ALIGN<br/>square the bed]
        A1 --> A2[heat 70 °C, soak 5 min]
        A2 --> A3[G28 = static hot homing]
        A3 --> A4[STATIC_MESH2 9×9<br/>run 1 and run 2]
        A4 --> A5[STATIC_MESH_AVG<br/>least-squares fit]
        A5 --> A6[profile 'heiss'<br/>SAVE_CONFIG]
    end
    subgraph every["Every print"]
        P[PRINT_START] --> P1[heat bed, soak 5 min]
        P1 --> P2[G28 = static hot homing]
        P2 --> P3[load profile 'heiss']
        P3 --> P5[print]
    end
    A6 -. stored mesh .-> P3
```

Everything below lives in three places:

| File | Role |
|---|---|
| `klippy/extras/prtouch_v2.py` | Creality's probe module plus our static probe, thermal protocol, commands `STATIC_HOME_Z`, `STATIC_MESH2`, `STATIC_MESH_AVG`, … |
| `klippy/extras/static_fit.py` | Small numpy module: least-squares averaging of several mesh runs. |
| `config/static_homing.cfg` | Replaces Creality's `_HOME_Z` / `homing_override`: every `G28` probes Z with the static method. |
| `config/static_mesh.cfg` | `BED_ALIGN` and the hard override of `BED_MESH_CALIBRATE`. |
| `printer.cfg` `[prtouch_v2]` | Switches the static probe on and sets its parameters. |

---

## 4.1 The static probe (`static_refine`)

![dynamic vs static](img/dynamic_vs_static.svg)

Every probe still starts with **one** stock-style tap, but slow (`static_coarse_speed:
0.5` mm/s). This only gives a rough contact height `approx`. Then the static measurement:

1. Lift to `approx + static_pre_mm` (here 0.08–0.15 mm above the expected contact).
2. Move the bed **5 µm** (`static_step_mm`) towards the nozzle, wait `static_settle_ms`,
   ask the leveling MCU for the **average of 4 samples** of all four channels.
3. Repeat. The first points form the **baseline**. A straight line is fitted through them –
   a line, not a constant, so a linear drift is absorbed.
4. Contact is detected when **3 points in a row** are clearly off the baseline
   (more than `max(static_contact_cnt, 6·σ_baseline)`).
5. A few more points are taken in contact (`static_need_pts`), a second line is fitted.
6. **Contact height = intersection of baseline and contact line.**
7. Always return exactly to the start height.

Safety exits: force limit (`static_force_limit`), travel limit (`static_post_mm`),
"contact too early" (the nozzle already touched at the start – the start is then moved
up and the measurement repeated once).

### Quality checks

A static measurement is accepted only if

* the intersection lies inside the measured range,
* it is within `static_max_dev` (0.15 mm) of the coarse value,
* the **contact slope is clearly negative**: steeper than `static_min_slope` (−250 counts/µm).

The last check was added after we found that ~25 % of the hot measurements in a full mesh
had a flat or even *positive* "contact" slope. That happens when the baseline drifts
strongly after a heater pulse: the fit then finds a knee that is not a contact.

If the slope check fails but the intersection itself is plausible, the value is kept as a
**candidate** (see 4.4).

---

## 4.2 Thermal protocol: measure with the heater off, at exactly 70 °C

![thermal cycle](img/thermal_cycle.svg)

The heater must be off while measuring, and it must have been off long enough for the
signal to settle. But the bed cools by ~0.035 °C/s when the heater is off, and the bed
height changes by ~0.005 mm/°C. So every point needs the **same temperature at the moment
of measurement**.

Per point (`_static_thermal_point`):

1. **Heat pulse** of computed length `p` (heater set to max, then off).
2. **Wait `MIN_OFF` = 12 s** with the heater off (signal settles).
3. Record the temperature `T`, lower the nozzle, coarse tap, static measurement.
4. Lift, move to the next point.

### How the pulse length is computed (`PULSE=4`)

We identified the bed's heating behaviour from measured data (functional test, 33 cycles):

```
T_n = T_{n-1} + R0·p_n + R1·p_{n-1} − L·Δt_n
R0 = 0.183 °C per pulse-second (heat that arrives in the same cycle)
R1 = 0.122 °C per pulse-second (heat that arrives one cycle later)
L  ≈ 0.036 °C/s heat loss (≈ 12 % duty to hold 70 °C)
```

The pulse is chosen so that the *next* measurement lands on 70 °C:

```
p = ( G·(T_MEAS − T_last) − R1·p_prev + L·(t_since_last + MIN_OFF + 1) ) / (R0 − L)
G = 0.6, p limited to 0…15 s
```

`L` is corrected after every point from the prediction error, so the model adapts to the
room and to the plate. Because the pulse depends on the **elapsed time**, a slow point or
a retry automatically gets a longer pulse – without the overshoot of a pure integrator.

| Controller | Measured bed temperature at the probe moments |
|---|---|
| `PULSE=2` (old: pulse length += 2 s per °C error) | 67 … 75 °C, oscillating |
| `PULSE=4` (model based, now) | 69.7 … 70.7 °C |

Simulation against the identified model (with ±30 % model error) gave ±0.2 °C rms for
`PULSE=4` versus ±1.6 °C for the old controller – matching what we then measured.

---

## 4.3 Approach height (`ABOVE`)

![approach height](img/approach_height.svg)

Between two points the nozzle is lowered quickly to *previous height + ABOVE*. With the old
`ABOVE = 0.25` mm the nozzle drove into the plate whenever the next point was more than
~0.2 mm higher – which happens at the springy edges. We measured the same edge point at
−0.13 mm with 0.25 and at +0.21 mm with 0.6. `ABOVE = 0.6` costs ~0.7 s per point.

---

## 4.4 Retries and the agreement rule (`_static_point_retry`)

Up to `TRIES` (4 in the mesh, 3 when homing) measurements per point:

```mermaid
flowchart TD
    S[measure point] --> Q{contact slope OK?}
    Q -- yes --> OK[valid → use it]
    Q -- no --> C{plausible intersection?}
    C -- yes --> K[keep as candidate]
    C -- no --> R
    K --> A{two candidates within 0.010 mm?}
    A -- yes --> OK2[valid → mean of the two]
    A -- no --> R{attempts left?}
    R -- yes --> S
    R -- no --> F[invalid → median of candidates,<br/>left out of the averaging]
```

Why the agreement rule: at soft spots the contact slope is naturally flat (−30…−220/µm), so
the slope limit rejects good values. Repeated measurements there agree to a few µm
(e.g. 0.2141 / 0.2147). Random drift artefacts do not agree. Two independent agreeing
measurements are therefore strong evidence.

**Homing never uses an invalid value.** If all attempts in the centre fail, `G28` aborts
with an error instead of setting a wrong zero.

---

## 4.5 Homing (`static_homing.cfg` → `STATIC_HOME_Z`)

```mermaid
flowchart TD
    A[G28] --> B[home X, Y]
    B --> C[park at bed centre]
    C --> D["STATIC_HOME_Z<br/>(no z_ready shortcut – Z is ALWAYS probed)"]
    D --> E["coarse: coarse stage of stock run_G28_Z at 1 mm/s"]
    E --> F[exact: thermal cycle + static measurement<br/>at the centre, up to 3 attempts]
    F --> G{valid?}
    G -- yes --> H[Z = 0 at the measured contact]
    G -- no --> X[abort with error]
```

Because homing uses the same point, the same temperature and the same measurement as the
mesh, the mesh's centre value and the homing zero agree by construction.

---

## 4.6 Mesh runs (`STATIC_MESH2`)

* 9 × 9 points from (5, 5) to (395, 395), serpentine order.
* Each point: thermal cycle + static measurement + retries/agreement (4.2–4.4).
* For each point the raw value, its measurement temperature and the valid flag are stored
  in memory for the averaging step.
* About 40 s per point, 50–60 min per run.

**Removed:** reference measurements at the centre every N points with "drift correction".
On real data this doubled the scatter (0.0175 mm vs. 0.0075 mm), because a single bad
reference value shifts a whole block of points.

---

## 4.7 Averaging several runs (`STATIC_MESH_AVG` + `static_fit.py`)

For every valid measurement the model is

```
z = m_point + o_run + c·(T − 70 °C)
```

* `m_point` – the height of the bed at that point (what we want),
* `o_run` – a constant offset per run (slow drift of the whole machine between runs),
* `c` – temperature coefficient of the bed height (≈ 0.004 mm/°C on the resin plate).

All parameters are solved together by least squares, invalid values are left out. The
temperature term is only used if it reduces the scatter noticeably (`TEMP=auto`). The
result is the mesh at 70 °C, at the mean level of all runs. A point without any valid value
gets the robust median of all its values. The command reports the single-measurement
scatter, the run offsets and how many valid values each point has, and warns if the
scatter exceeds 0.02 mm.

Finally Creality's `noz_ex_com` (+0.085 mm) is added (the same constant the stock firmware
adds) and the mesh is saved as profile `heiss` ("hot").

---

## 4.8 Squaring the bed (`BED_ALIGN`)

The two Z motors share one driver. `BED_ALIGN` squares them mechanically:

1. `G28`, move the bed to Z 400 (15 mm/s), then to Z 406 (2 mm/s).
2. Z motor current down from 1.5 A to **0.6 A**.
3. `FORCE_MOVE` 12 mm further at 1 mm/s against the bottom stop (≈ Z 412). The side that
   touches first slips, until the other side touches too.
4. Current back to 1.5 A, bed up to Z 15, `G28` again.

It runs automatically at the start of every `BED_MESH_CALIBRATE`. It is deliberately **not**
part of `PRINT_START` – stalling the motors against the stop for every print is not
necessary and not good for them. Run it manually when the first layer suddenly shows a
tilt.

---

## 4.9 Printing (`PRINT_START`)

`PRINT_START` is called from the slicer's start G-code (one line, see
[installation step 4](05-install.md#4-change-the-start-g-code-in-your-slicer)).

1. Heat the bed, nozzle only to 150 °C (no ooze), **soak 5 min**.
2. `G28` – static hot homing as above.
3. `BED_MESH_PROFILE LOAD=heiss` (aborts if the profile is missing).
4. `SET_GCODE_OFFSET Z=0` – no Z offset: the static homing measures the real contact, so Z = 0
   is the bed surface. This also clears babysteps left over from the previous print.
   (Until 6 Dec we used 0.03 mm, found in test prints on the glass plate.) `Z_OFFSET=…` can
   still be passed for tests.
5. Heat the nozzle to printing temperature while it rests on the bed at the priming start,
   prime line, go.

---

## 4.10 Results

| | Stock | Ours |
|---|---|---|
| Single hot measurement | ±0.03 mm, outliers +0.07 | ±0.002–0.006 mm (repeat of the same point) |
| Homing | dynamic taps (median of up to 5), heater on, skipped when already homed | static hot measurement every time |
| Mesh | dynamic taps, heater on, uncontrolled temperature | static, heater off, 70 ± 0.5 °C, quality checks, 2 runs fitted |
| Mesh error (estimated from the fit) | – | ≈ 0.003 mm (6 Dec calibration, see [6. Results](06-results.md)) |
| Bed tilt | undetected | squared before every calibration |

With the first version of this approach (glass plate, 6 × 6 mesh, before the
improvements of section 4.2–4.4 and 4.8) the first layer already stayed perfect over many
long prints without touching the Z offset. The current version was developed on a resin
plate; long-term print results with it are still being collected.

## 4.11 Things we tried and dropped

| Idea | Why it was dropped |
|---|---|
| Constant heater duty during probing (`static_bed_hold`) | 10× quieter than PID, but SSR zero-cross beating remained; heater-off window is better. |
| Reference points + drift correction | Doubled the scatter (one bad reference shifts many points). |
| Re-probing the mesh before every print (KAMP) | Every print would inherit the noise of a quick probe; a careful stored mesh plus exact hot homing is better. |
| `PULSE=2` heater control | Integrating controller + thermal delay → oscillation 67–75 °C. |
| Slope limit as the only check | Rejects good values at soft spots → agreement rule. |
