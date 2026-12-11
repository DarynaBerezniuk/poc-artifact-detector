# Bear detector firmware

Handheld direction finder for the S.T.A.L.K.E.R. Artifact. One BU01 measures the distance to the artifact, the IMUs track where the user walked, and the ESP32 intersects the range circles taken along the path. The existing Artifact firmware (`../artifact_1`) is used unchanged.

## Hardware

| Part | ESP32 pins |
|---|---|
| BU01 (SPI2) | CS 5, MOSI 23, MISO 19, CLK 18, IRQ 4 (RSTn not wired, optional UWB_PIN_RST in pins.h) |
| GY-521 MPU-6050 + GY-271 HMC5883L (0x1E) (I2C) | SDA 21, SCL 22 |
| GC9A01 1.28" (SPI3) | SCL 14, SDA 13, CS 26, DC 27, RST 16 (no BLK pin, backlight always on) |

All pins live in `main/pins.h`. The display wiring was read from the schematic image and must be verified.

## Build

```bash
cd Firmware/bear
idf.py set-target esp32
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

## Boot sequence

1. Hold the unit still: gyro bias (2 s), then filter alignment (1.5 s).
2. First boot only: rotate the unit slowly in all directions for 20 s. The offsets are stored in flash.
3. To recalibrate the magnetometer, power on with the unit upside down (screen facing down).

## Layout

| File | Role |
|---|---|
| `madgwick.c` | 9-DOF orientation filter, heading output |
| `pdr.c` | step detector and dead reckoning |
| `range_filter.c` | median, jump rejection, smoothing, NLOS weight |
| `pf.c` | particle filter, two-cluster mirror detection |
| `motion.c` | IMU task, calibration, pose |
| `uwb_range.c` | SS-TWR ranging, first-path diagnostics |
| `nav.c` | UWB task, filter fusion, state machine |
| `gc9a01.c`, `gfx.c`, `ui.c` | display driver, drawing, screens |
| `config.h` | all tunable constants |

## States

| State | Condition | Screen |
|---|---|---|
| SEARCH | spread above 2 m, or two clusters | range, warmer/colder, move hint |
| TRACK | one cluster, spread under 1.5 m | arrow and range |
| CLOSE | range under 2 m | large range, fast pulse |
| LOST | no range for 3 s | no signal |

## Host tests

```bash
cd tools/host
make test
```

Runs a simulated heading, step and particle-filter test without hardware.

The firmware prints `CSV`, `RNG` and `NAV` lines over serial. Save the monitor output to a file and replay it through the same navigation code the device runs (`main/nav_core.c`):

```bash
make replay
./replay < walk.log        # summary: screen states, MOVE SIDEWAYS time, arrow time, arrow accuracy
./replay -v < walk.log     # plus one line per second
./replay -n 20 < walk.log  # average over 20 filter seeds (default 10)
make replay-log LOG=walk.log
```

The arrow accuracy check uses the moments the range was under 0.7 m as the artifact's true position. The summary also shows what the device itself reported in its `NAV` lines, so a settings change in `config.h` can be compared with the run that made the log.

## Tuning order

1. Heading alone: rotate 90 degrees and check the logged `psi` changes by 90 and returns.
2. Range alone: compare with a tape measure at 1, 3 and 5 m, then adjust `RANGE_BIAS_M` or `UWB_ANT_DELAY`.
3. Walk with a known artifact position and record the CSV.
4. Replay the log and adjust `PF_SIGMA_*` and `STEP_LENGTH_M` in `config.h`.
