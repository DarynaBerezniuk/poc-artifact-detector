<h1 align="center">S.T.A.L.K.E.R. Artifact Detectors</h1>
<p align="center"><i>Principles of Computer Organisation & Embedded project</i></p>
<div align="center">
<a href="https://github.com/DarynaBerezniuk">Daryna Berezniuk,</a>
<a href="https://github.com/Den-Kachanov">Denys Kachanov,</a>
<a href="https://github.com/shyrokovapn-ai">Anastasiia Shyrokova</a><br>
<a href="https://github.com/DoktorTomato">Mentor: Ivan Shevchuk</a>
</div>

---

A recreation of three artifact detectors from *S.T.A.L.K.E.R. 2: Heart of Chornobyl* — **Echo** (Відгук), **Bear** (Ведмідь) and **Veles** (Велес) — built with Ultra-Wideband (UWB) radio. The "artifact" is a small battery-powered UWB beacon that can be hidden and searched for.

## How it works

Every board uses an Ai-Thinker **BU01** UWB module (Decawave **DW1000**). The detector sends a poll, the artifact answers after a fixed 2.87 ms, and the detector turns the signal's travel time into a distance (≈10 cm precision; the crystal offset between the boards is corrected).

| Detector | Shows | How |
|----------|-------|-----|
| **Echo** | Beeps faster as you get closer | Distance only |
| **Bear** | Arrow + distance on a round display | Distance + walking (IMU, magnetometer, steps) + particle filter |
| **Veles** | Artifact as a dot on a map around you | Same as Bear, drawn as a map |

## Repository

```
Build/CAD/        3D-printable cases (bear, echo, veles)
Build/PCB/        schematics of every board
Firmware/
  artifact_1/     artifact  (ESP32-C3)
  detector/       Echo      (ESP32)
  bear/           Bear      (ESP32) + docs/, tools/host (PC simulation, log replay)
  veles/          Veles     (ESP32) + tools/host
```

## Hardware

Power (all boards): USB → TP4056 → LiPo 3.7 V 1200 mAh → switch → MT3608 (5 V) → dev board (3.3 V for the BU01 and sensors), with 220 µF capacitors next to the BU01.

| Board | BU01 (SPI) | Other |
|-------|------------|-------|
| Artifact (ESP32-C3) | CS 7, MOSI 6, MISO 5, CLK 4, IRQ 3 | RGB LED on GPIO0 |
| Echo (ESP32) | CS D5, MOSI D23, MISO D19, CLK D18, IRQ D4 | Passive buzzer D14, LED D12 |
| Bear (ESP32) | as Echo | GY-521 + GY-271 on I²C (D21/D22); GC9A01 1.28" display: SCL D14, SDA D13, CS D26, DC D27, RST D16, BLK D32 |
| Veles (ESP32) | as Echo | as Bear, with a 1.8" ST7735 display |

## Build and flash

ESP-IDF **v6.1**:

```bash
cd Firmware/<artifact_1|detector|bear|veles>
idf.py set-target esp32          # esp32c3 for artifact_1
idf.py build flash monitor
```

Navigation tests on a PC: `cd Firmware/veles/tools/host && make test`.

## Usage

1. **Artifact**: switch on and hide; the LED "breathes".
2. **Echo**: switch on; it beeps faster as you approach (silent beyond 12 m).
3. **Bear / Veles**:
   - Switch on screen up and hold still for 2 s.
   - To calibrate the compass: switch on screen down and rotate the device in all directions for 20 s.
   - Then walk: the direction appears after a few metres, faster if you turn.

## Troubleshooting

| Problem | Fix |
|---------|-----|
| `undefined reference to 'app_main'` | `rm -rf build sdkconfig`, then `idf.py set-target …` and build again |
| `UWB ok 0 fail 10` / artifact prints `NO DETECTOR` | Only one detector on; check BU01 power, solder and antenna |
| Permanent `MAG!` | Recalibrate the compass, keep away from metal |

## Team

- [Daryna Berezniuk](https://github.com/DarynaBerezniuk) — hardware & documenting — berezniuk.pn@ucu.edu.ua
- [Denys Kachanov](https://github.com/Den-Kachanov) — software — kachanov.pn@ucu.edu.ua
- [Anastasiia Shyrokova](https://github.com/shyrokovapn-ai) — design & software help — shyrokova.pn@ucu.edu.ua
- Mentor: [Ivan Shevchuk](https://github.com/DoktorTomato) — shevchuk.pn@ucu.edu.ua

Supported by the Applied Science Faculty, Ukrainian Catholic University. Inspired by *[S.T.A.L.K.E.R. 2: Heart of Chornobyl](https://en.wikipedia.org/wiki/S.T.A.L.K.E.R._2:_Heart_of_Chornobyl)*.
