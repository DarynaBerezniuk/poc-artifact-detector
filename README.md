<h1 align="center">S.T.A.L.K.E.R. Artifact Detectors</h1>
<p align="center"><i>Principles of Computer Organisation & Embedded project</i></p>
<div align="center">
  <a href="https://github.com/DarynaBerezniuk">Daryna Berezniuk,</a>
<a href="https://github.com/Den-Kachanov">Denys Kachanov,</a>
  <a href="https://github.com/shyrokovapn-ai">Anastasiia Shyrokova</a>

<a href="https://github.com/DoktorTomato">Mentor: Ivan Shevchuk</a>

<a></a>
</div>  

---

This project is part of ***Principles of Computer Organisation*** and ***Embedded*** courses. It is a recreation of three artifact detectors from the game *S.T.A.L.K.E.R. 2: Heart of Chornobyl* using Ultra-Wideband (UWB) technology. Mentioned detectors are "**Echo**" detector (Відгук), "**Bear**" detector (Ведмідь) and "**Veles**" detector (Велес).

---

## Table of contents
- [Overview](#overview)
- [Features](#features)
- [Repository structure](#repository-structure)
- [Bill of materials](#bill-of-materials) _(in progress)_
- [Firmware](#firmware)
- [How it works](#how-it-works)
- [Usage](#usage)
- [Contact & support](#contact--support)
- [Acknowledgments](#acknowledgments)

---

## Overview

### What is our project about?
The goal of this project is to create three functional “artifact” detectors based on the game *S.T.A.L.K.E.R. 2: Heart of Chornobyl*. The detectors work by providing a more precise location of an artifact as the user approaches it. Since the game’s world is fictional, in the context of our project, an artifact is a small UWB board, a separate device that answers the detector’s radio requests so that the distance to it can be measured (read more in [features](#features) section). All detectors measure the distance with UWB single-sided two-way ranging (SS-TWR); they differ in how they use it: Echo turns it into a beep rate, while Bear and Veles combine it with the user’s movement to find a direction.

While this project is inspired by the game, our research will also be relevant in areas such as locating missing item that acts as a beacon.

### Detectors' properties
| Detector type  | Specification                                                                              |
|----------------|--------------------------------------------------------------------------------------------|
| Echo detector  | The closer we get to the “artifact,” the more frequently the detector beeps.               |
| Bear detector  | Shows the direction to the nearest “artifact” and also indicates the approximate distance. |
| Veles detector | Clearly indicates the position of the “artifact” relative to the user on the screen.       |

### Project status
- **Current Version:** v1.0.0.
- **Development Status:** Done.
- **Last Updated:** 12.12.2026.

### Work distribution
- [Daryna Berezniuk](https://github.com/DarynaBerezniuk) &#8212; hardware & documenting;
- [Denys Kachanov](https://github.com/Den-Kachanov) &#8212; main software;
- [Anastasiia Shyrokova](https://github.com/shyrokovapn-ai) &#8212; design & software help.
---
## Features

This project involves creating three devices, each with its own unique features, that point to a specific beacon.

| Detector type | Technology used | Components needed |
|---------------|-----------------|-------------------|
|Echo detector| UWB distance (SS-TWR) with crystal-offset correction; distance drives the beep rate | ESP32 WROOM dev board, BU01, passive buzzer, LED, power chain |
|Bear detector| UWB distance + step counting and compass heading + particle filter (direction from motion); arrow and range on a round display | ESP32 WROOM dev board, BU01, GY-521 (MPU-6050), GY-271 (HMC5883L), GC9A01 1.28" round display, power chain |
|Veles detector| Same sensing and navigation as Bear; top-down map with the artifact dot and uncertainty ellipse | ESP32 WROOM dev board, BU01, GY-521, GY-271, ST7735 1.8" 128x160 display, power chain |
|Artifact (beacon)| UWB responder, replies to a poll after a fixed 2800 UWB-µs (≈ 2.87 ms) delay | ESP32-C3, BU01, RGB LED, power chain |

### Hardware features
- UWB ranging on channel 2 (about 4 GHz), 64 MHz PRF, 6.8 Mbit/s, accuracy of tens of centimetres.
- Bear and Veles carry a 6-axis IMU (MPU-6050) and a magnetometer (HMC5883L) on a shared I²C bus, and a separate SPI bus for the display.
- Echo drives a passive buzzer with a 2.7 kHz PWM tone; its status LED is driven by GPIO2 of the BU01 module and lights while the radio is running.
- The artifact's RGB LED "breathes" (PWM on GPIO0, sine brightness with gamma correction).

### Software features
- Written in C for ESP-IDF (FreeRTOS tasks), only ESP-IDF and the Decawave DW1000 driver are used.
- SS-TWR ranging with **clock-offset correction** from the DW1000 carrier integrator (removes a metres-level error caused by crystal differences).
- Echo: distance filter (EMA), beep pause = 100 · distance ms (0.4–12 m), "signal lost" after 2.5 s.
- Bear/Veles: 9-DOF Madgwick orientation filter, online gyro-bias estimation, magnetometer calibration with Kalman filtering, step detector and dead reckoning.
- Bear/Veles: range filter (median, jump rejection, NLOS weighting) and a 300-particle filter that finds the artifact direction from circles taken along the walking path, detects the left/right mirror ambiguity and learns the user's step length.
- Navigation states `SEARCH`, `TRACK`, `CLOSE`, `LOST` with hysteresis; warmer/colder hint.
- Host tools (`sim`, `replay`) run the filters and replay recorded serial logs on a PC.

### Design features
- 3D-printed enclosures for all three detectors (STL files in `Build/CAD`).
- Bear: round green "radar" dial with a pulsing ring, rim marker for north and an arrow.
- Veles: logarithmic top-down map (rings at 1, 2, 5, 10, 20 m) with the artifact dot, uncertainty ellipse and mirror-point marker.
- Echo: single compact body (two halves) with a grille.

---
## Repository structure
```
.
├── README.md
├── Results
│   └── media
├── Build
│   ├── PCB
│   └── CAD
│       ├── bear
│       ├── echo
│       └── veles
├── Firmware
│   ├── artifact_1
│   ├── detector
│   ├── bear
│   │   ├── main
│   │   └── tools/host
│   └── veles
│       ├── main
│       └── tools/host

```

### Directory Descriptions

- **Build/**: All files needed to physically construct the hardware:
    - **CAD/**: 3D models (STL) of the Bear, Echo and Veles enclosures.
    - **PCB/**: Circuit schematics (images) of the artifact, Echo, Bear and Veles.
- **Firmware/**: All code related to the project.
    - **artifact_1/**: Artifact (responder) firmware for ESP32-C3.
    - **detector/**: Echo detector firmware for ESP32.
    - **bear/**: Bear detector firmware for ESP32, with host tests in `tools/host`.
    - **veles/**: Veles detector firmware for ESP32 (Bear firmware adapted to the ST7735 display and a map screen), with the same host tools in `tools/host`.
- **Results/**: Results of our work.
    - **media/**: pictures/videos of our results.

This README is the only documentation of the project; the bill of materials is below.

## Bill of Materials (BOM)


### Component Tables

Quantities are for the complete set: 1 artifact and 3 detectors (Echo, Bear, Veles). Prices have not been recorded yet.

| Category        | Component        | Specification                   | Quantity | Estimated Cost | Notes                     |
|-----------------|------------------|---------------------------------|----------|----------------|---------------------------|
| **Electronics** |                  |                                 |          |                |                           |
|                 | Microcontroller  | ESP32 WROOM dev board           | 3        | -              | Echo, Bear, Veles         |
|                 | Microcontroller  | ESP32-C3 dev board              | 1        | -              | Artifact                  |
|                 | UWB module       | Ai-Thinker BU01 (DW1000)        | 4        | -              | one per device            |
|                 | IMU              | GY-521 (MPU-6050)               | 2        | -              | Bear, Veles; I²C 0x68     |
|                 | Magnetometer     | GY-271 (HMC5883L)               | 2        | -              | Bear, Veles; I²C 0x1E     |
|                 | Display          | GC9A01 1.28" round, 240x240     | 1        | -              | Bear                      |
|                 | Display          | ST7735 1.8", 128x160            | 1        | -              | Veles                     |
|                 | Buzzer           | Passive buzzer                  | 1        | -              | Echo, driven with 2.7 kHz PWM |
|                 | LED              | 10 mm LED / RGB LED             | 2        | -              | Echo status LED (on BU01 GPIO2), artifact LED (on GPIO0, no resistor) |
|                 | Resistors        | 220 Ω, 100 Ω, 100 Ω             | 3        | -              | R5 220 Ω (Echo buzzer), R1 100 Ω (Echo LED), R13 100 Ω (artifact SPI clock line) |
|                 | Capacitors       | 220 µF electrolytic             | 8        | -              | two per device            |
| **Other**       |                  |                                 |          |                |                           |
|                 | Power Supply     | LiPo 3.7 V 1200 mAh             | 4        | -              | one per device            |
|                 | Charger          | TP4056 module with USB          | 4        | -              | one per device            |
|                 | Boost converter  | MT3608 (to 5 V)                 | 4        | -              | one per device            |
|                 | Switch           | MRS-101-15 slide switch         | 4        | -              | one per device            |
|                 | Enclosure        | 3D-printed parts (STL)          | 3 sets   | -              | see `Build/CAD`           |

**Total Estimated Cost**: to be estimated.

---

## Firmware

All firmware is written in C for **ESP-IDF** (version 6.1 was used) and is built with `idf.py`. Activate the ESP-IDF environment first (`. $IDF_PATH/export.sh`).

| Directory | Device | Target | Description |
|-----------|--------|--------|-------------|
| `Firmware/artifact_1` | Artifact | `esp32c3` | UWB responder: answers a poll after a fixed delay and writes its timestamps into the reply. |
| `Firmware/detector`   | Echo      | `esp32`   | UWB initiator with buzzer/LED feedback; beep pause grows with distance. |
| `Firmware/bear`       | Bear      | `esp32`   | UWB initiator + IMU/compass + particle filter, round GC9A01 display. |
| `Firmware/veles`      | Veles     | `esp32`   | Same as Bear with a 1.8" ST7735 display and map screen. |

### Build and flash

```bash
cd Firmware/bear                       # or Firmware/veles, Firmware/detector
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

For the artifact use `idf.py set-target esp32c3`.

### Bear and Veles layout

| File | Role |
|---|---|
| `madgwick.c` | 9-DOF orientation filter, heading output |
| `pdr.c` | step detector and dead reckoning |
| `range_filter.c` | median, jump rejection, smoothing, NLOS weight |
| `pf.c` | particle filter, two-cluster mirror detection |
| `motion.c` | IMU task, calibration, pose |
| `uwb_range.c` | SS-TWR ranging, first-path diagnostics |
| `nav.c` | UWB task (10 Hz), serial logs |
| `nav_core.c` | range filter + particle filter + screen states (no ESP-IDF calls, also used by `replay`) |
| `gyro_bias.c`, `mag_kf.c` | gyro bias refinement while still, magnetometer Kalman filter |
| `gc9a01.c` / `st7735.c`, `gfx.c`, `ui.c` | display driver, drawing, screens |
| `config.h`, `pins.h` | all tunable constants, all pin assignments |

### Pin assignments

| Signal | Artifact (ESP32-C3) | Echo | Bear | Veles |
|---|---|---|---|---|
| BU01 CS / MOSI / MISO / CLK | 7 / 6 / 5 / 4 | 5 / 23 / 19 / 18 | 5 / 23 / 19 / 18 | 5 / 23 / 19 / 18 |
| BU01 IRQ / RSTn | 3 / not wired (code: 1) | 4 / not wired (code: 2) | 4 / not wired | 4 / not wired |
| I²C SDA / SCL | - | - | 21 / 22 | 21 / 22 |
| Display SCL / SDA / CS / DC / RST | - | - | 14 / 13 / 26 / 27 / 16 | 14 / 13 / 26 / 27 / 16 |
| Display backlight | - | - | 32 on the schematic, not driven by firmware (stays on) | 32 in firmware, not drawn on the schematic |
| Buzzer / LED | LED 0 | 14 / BU01 GPIO2 (module pin 13) | - | - |


## How it works

### Radio settings (all boards)
Channel 2 (about 4 GHz), 64 MHz PRF, 6.8 Mbit/s, preamble 128, PAC 8, code 9. SPI mode 2, 0.5 MHz until the DW1000 is initialised, then 4 MHz. Antenna delay `16436` on every board.

### Distance (SS-TWR)
The detector sends a poll (function code `0xE0`) at `t0`. The artifact receives it at `t1`, answers (`0xE1`) after a fixed 2800 UWB-µs (≈ 2.87 ms) at `t2`, and writes `t1` and `t2` into the reply (bytes 10–13 and 14–17). The detector receives the reply at `t3`:

```
ToF = ((t3 - t0) - (1 - ε)(t2 - t1)) / 2        d = c · ToF + bias
```

`ε` is the frequency difference between the two crystals, read from the DW1000 carrier integrator. Without it 10 ppm would add ≈ 4 m. Distances below -0.5 m or above 30 m are dropped. The bias is 0 in Echo and -0.05 m in Bear/Veles.

### Artifact
ESP32-C3 + BU01. It only listens and answers; the distance is computed by the detector. The RGB LED on GPIO0 "breathes" (5 kHz, 12-bit PWM, sine with gamma 2.2, period ≈ 2.5 s, duty ≤ 1400/4095). Once per second it logs `DETECTOR LINKED: N polls/s …` or `NO DETECTOR`. `BEACON_MODE` must stay 0: the detectors do not react to blink frames.

### Echo
Every 40 ms one ranging exchange. The distance is smoothed, `d = 0.35·d_new + 0.65·d_old`, and between 0.4 and 12 m the pause between beeps is `1200 - 1160·(12 - d)/11.6` ms, which equals `100·d` ms. Each beep is 80 ms of a 2.7 kHz tone. Farther than 12 m, or no reply for 2.5 s: silent.

### Bear: direction from one UWB module
One range only puts the artifact on a circle around you. Bear stores every range together with your position at that moment; circles taken from different points of your path cross at the artifact.

1. **Heading** – Madgwick filter (gyro + accelerometer + magnetometer), β = 2 for the first 1.5 s, then 0.05. The gyro bias is measured at start (2 s, up to 5 tries, accepted if std < 0.08 rad/s) and refined whenever the device lies still for 1.5 s. The magnetometer is calibrated (min/max per axis, 20 s, saved in flash) and filtered by a Kalman filter predicted with the gyro; spikes with `|y|² > 16·S` are rejected. It is used only if fresh (< 100 ms) and within ±20 % of the calibrated field strength, and only while the accelerometer reads 0.7–1.3 g; otherwise the screen shows `MAG!`.
2. **Steps** – accelerometer magnitude minus gravity (1 s), 5 Hz low-pass; a step above 0.05 g, re-armed below 0.025 g, at least 250 ms apart. Each step moves the position by the step length along the heading.
3. **Range filter** – median of the last 5 ranges; jumps over 1.5 m are rejected unless 3 come in a row. For the screen the range is smoothed (α = 0.5); the trend compares it with the value 1.5 s ago (±0.15 m → `WARMER` / `COLDER` / `STEADY`).
4. **Particle filter** – 300 hypotheses of the artifact position, each with its own step-length scale (0.6–1.5), so the filter also learns your step length. Started on a ring of the first range; updated only after 0.4 m of movement or 3 s; Gaussian weight with `σ = √(0.6² + (0.07·walked)²)` m, ×1.5 without compass, ≤ 1.5 m, ×1…4 for a weak direct path (NLOS). Resampled when N_eff < 150; restarted every 15 m and when the estimate stops fitting the ranges for 4 s.
5. **Mirror ambiguity** – walking in a straight line leaves two solutions, symmetric about the path. The cloud is split into two groups; if both hold > 20 % of the weight and are separated by more than 3× their spread (≥ 1 m), the screen asks `MOVE SIDEWAYS`. A turn removes the wrong one.
6. **Arrow** – shown when spread/distance < 0.6 (hidden above 0.8) and the estimate is at least 1.2 m away (hidden under 1 m). The bearing is smoothed relative to north and your heading is subtracted afterwards, so the arrow turns with you immediately. The number on the screen is always the measured range.

### Veles: the same chain on a map
Veles runs the same code as Bear; only the output differs. The map is centred on you, up = where you face, with a fixed logarithmic scale up to 30 m (`r_px = R·ln(1 + r) / ln(31)`) and rings at 1, 2, 5, 10, 20 m. The dot is drawn when the cloud has two clusters (dominant one = dot, other one = mirror marker) or when spread/distance < 1; otherwise a dashed circle at the measured range shows that the direction is still unknown. The ellipse keeps the angular uncertainty (half-width `r_px · spread / range`, half of that along the line of sight).

Settings that differ from Bear (`Firmware/veles/main/config.h`):

| Setting | Bear | Veles |
|---|---|---|
| `IMU_AXIS_SIGN` | `{1, -1, -1}` | `{1, 1, 1}` |
| `MAG_DIP_GATE_DEG` | `0` (dip check off) | `12` (compass used only if the dip is within 12° of the usual value, starting at 66°) |
| `STEP_LENGTH_M` | `0.53` | `0.40` |
| `ST7735_ROTATION` | – | `1` (picture rotation in 90° clockwise steps; 1 or 3 = landscape with the side panel) |
| `SCREEN_ROT_OFFSET_DEG` | – | `90 · ST7735_ROTATION`, added to the heading |
| `NAV_DOT_UNC_MAX`, `NAV_DOT_ALPHA`, `NAV_DOT_TWO_SPREAD_M` | – | `1.0`, `0.3`, `1.0 m` |
| `AXIS_TEST` | – | `1` |

### Veles axis check
With `AXIS_TEST 1` the monitor prints an `AXISTEST` line every second:
1. Flat on a table, screen up: `up=+Z`. If not, change `IMU_AXIS_IDX` / `IMU_AXIS_SIGN`. Lift the top edge: `+Y` grows; lift the right edge: `+X` grows.
2. Turn the unit clockwise on the table: `psi` grows.
3. `dip` must read about +55…+75 (Lviv ≈ +66). If it is negative, flip the z sign in `MAG_AXIS_SIGN`.
4. Changing any axis setting invalidates the saved compass calibration, so the next boot asks you to rotate the unit for 20 s. Afterwards `|kf|/ref` should stay between 0.8 and 1.2 and `magok` should be 1 most of the time.

Set `AXIS_TEST 0` when everything matches.

### Serial log lines (Bear and Veles)

| Line | Fields |
|---|---|
| `CSV,t,x,y,r,nlos,psi` | time (ms), position (m), median range, NLOS (dB), heading (°) |
| `RNG,t,raw,med,scale,ppm,nlos,ci` | raw range, median, NLOS weight, clock offset (ppm), NLOS, carrier integrator |
| `EST,t,ax,ay,spread,two,step` | artifact estimate, spread, two clusters (1/0), learned step (m) |
| `NAV,t,STATE,…` | what the screen shows and why |
| `MOTION: AXES …` | accelerometer, gyro, raw and filtered magnetometer, dip, rejected samples, gyro bias |

---

## Usage

### 1. Echo detector
1. Switch Echo on. The serial monitor shows the DW1000 device ID, then `Artifact detected! Distance: ...`.
2. Walk toward the artifact. Between 12 m and 0.4 m the buzzer beeps (80 ms, 2.7 kHz tone) with a pause of **100 · distance** ms: 1.2 s at 12 m, 0.3 s at 3 m, 0.04 s at 0.4 m. The red LED stays on while the detector is running.
3. No sound means no artifact within 12 m, or no reply for 2.5 s (`Artifact not found`).

### 2. Bear and Veles detectors
1. **Hold the device still** while it measures the gyro bias (2 s) and aligns the filter (1.5 s).
2. **First boot only:** rotate it slowly in all directions for 20 s (`ROTATE ALL WAYS`). The compass calibration is stored in flash. To recalibrate later, switch on with the device upside down (screen facing down).
3. Hold the device **pointing forward** and walk. The first direction estimate appears after about 2 m of walking and a change of heading.
4. Read the screen:

| State | Meaning | What you see |
|-------|---------|--------------|
| `SEARCH` | direction not known yet or two possible solutions | range, `WARMER` / `COLDER` / `STEADY`, hint `MOVE SIDEWAYS` or `WALK AROUND` |
| `TRACK` | one cluster, spread under 1.5 m and at least 2 m walked | arrow and range (only range and trend while the direction is still uncertain) |
| `CLOSE` | closer than 2 m (left again at 2.4 m) | range and fast pulse, arrow if the direction is known, `VERY CLOSE` under 1 m |
| `LOST` | no reply for 3 s | `NO SIGNAL` (Bear also `SEARCHING`) |

   On **Veles** the screen is a map instead of an arrow: you are the green arrow in the centre (up = where you face), the red dot is the artifact, the dashed amber ellipse its uncertainty, the dotted amber circle the mirror solution, and the amber triangle on the rim is north. While the direction is unknown, a dashed red circle at the measured range is drawn instead of the dot. The 32 px panel on the right shows the trend (`WARM` / `COLD` / `SAME`), a short hint (`STEP SIDE`, `WALK ROUND`, `GO TO DOT`, `VERY CLOSE`) and `MAG!`. `MAG!` means the compass is not trusted (metal, magnets nearby).

### 4. Troubleshooting

| Symptom | Likely cause / fix |
|---------|--------------------|
| `UWB ERROR`, `Wrong/no device ID` | check BU01 wiring and 3.3 V; SPI pins are listed above |
| `IMU ERROR` | check I²C wiring (MPU-6050 at 0x68, HMC5883L at 0x1E) |
| Distance off by metres | `CLOCK_CORRECT` / `UWB_CLOCK_CORRECT` must be 1; adjust `RANGE_BIAS_M` and `UWB_ANT_DELAY` with a tape measure |
| Arrow points the wrong way | recalibrate the compass; check axis settings in `config.h`; `NAV_ARROW_INVERT 1` turns the arrow by 180° |
| Veles image has wrong colours, shifted or upside down | adjust `ST7735_ROTATION`, `ST7735_BGR`, `ST7735_X/Y_OFFSET`, `ST7735_INVERT` in `Firmware/veles/main/config.h` |
| Veles axes unverified | with `AXIS_TEST 1` (the current setting) follow the [Veles axis check](#veles-axis-check), then set it to 0 |

### 5. Tuning order
1. Heading alone: rotate 90° and check that the logged `psi` changes by 90° and returns.
2. Range alone: compare with a tape measure at 1, 3 and 5 m.
3. Walk to a known artifact position and record the serial log.
4. Replay the log on the PC and adjust `PF_SIGMA_*` and `STEP_LENGTH_M` (Bear 0.53 m, Veles 0.40 m).

### Known limitations
- Position from steps drifts, so keep the device pointing forward; metal and reflections degrade the compass and UWB indoors.
- Two detectors used at the same time can intercept each other's replies (the artifact does not copy the poll's sequence number into its reply).
- The ranging has no authentication: any device that answers a poll is taken as the artifact.

---

## Contact & support

### Developers
- [Daryna Berezniuk](https://github.com/DarynaBerezniuk) &#8212; Robotics student &#8212; [berezniuk.pn@ucu.edu.ua](mailto:berezniuk.pn@ucu.edu.ua);
- [Denys Kachanov](https://github.com/Den-Kachanov) &#8212; Robotics student &#8212; [kachanov.pn@ucu.edu.ua](mailto:kachanov.pn@ucu.edu.ua);
- [Anastasiia Shyrokova](https://github.com/shyrokovapn-ai) &#8212; Computer Science student &#8212; [shyrokova.pn@ucu.edu.ua](mailto:shyrokova.pn@ucu.edu.ua).

---

## Acknowledgments

### Support

We thank our mentor for providing full support in this project:
- [Ivan Shevchuk](https://github.com/DoktorTomato) &#8212; Computer Science student &#8212; [shevchuk.pn@ucu.edu.ua](mailto:shevchuk.pn@ucu.edu.ua).


This project is supported by Applied Science Faculty of Ukrainian Catholic University as part of the ***Principles of Computer Organization*** and ***Embedded*** courses. 

### Inspiration & References
This project is inspired by the game *[S.T.A.L.K.E.R. 2: Heart of Chornobyl](https://en.wikipedia.org/wiki/S.T.A.L.K.E.R._2:_Heart_of_Chornobyl)*.