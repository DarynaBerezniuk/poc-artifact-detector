# Veles detector firmware

Veles is the Bear firmware (`../bear`) adapted to a 1.8" ST7735 128x160 display with a backlight pin. Navigation code is the same.

Handheld direction finder for the S.T.A.L.K.E.R. Artifact. One BU01 measures the distance to the artifact, the IMUs track where the user walked, and the ESP32 intersects the range circles taken along the path. The existing Artifact firmware (`../artifact_1`) is used unchanged.

## Hardware

| Part | ESP32 pins |
|---|---|
| BU01 (SPI2) | CS 5, MOSI 23, MISO 19, CLK 18, IRQ 4 (RSTn not wired, optional UWB_PIN_RST in pins.h) |
| GY-521 MPU-6050 + GY-271 HMC5883L (0x1E) (I2C) | SDA 21, SCL 22 |
| ST7735 1.8" 128x160 (SPI3) | SCL 14, SDA 13, CS 26, DC 27, RST 16, BLK 32 |

All pins live in `main/pins.h`. If ST7735 colours are swapped, the image is shifted or upside down, adjust `ST7735_ROTATION` (0 portrait, 3 = 90 deg anticlockwise, landscape with a side panel), `ST7735_BGR`, `ST7735_X/Y_OFFSET` or `ST7735_INVERT` in `main/config.h`.

## Build

```bash
cd Firmware/veles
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
| `st7735.c`, `gfx.c`, `ui.c` | display driver, drawing, map screen |
| `config.h` | all tunable constants |

## Screen

Map view, top of the screen = where you are facing, you are the green arrow in the centre. The map uses one fixed logarithmic scale up to 30 m with rings at 1, 2, 5, 10 and 20 m, so the dot always moves outwards when the range grows.

- Red dot: estimated artifact position at the measured range, dashed amber ellipse = uncertainty.
- Dotted amber circle: the mirror point, shown while the filter cannot tell the two solutions apart. Step sideways to resolve it.
- Dashed red circle: direction still unknown, the artifact is somewhere on this circle. Walk around.
- Amber triangle on the rim: north. The big number is the range in metres; the bar below shows the hint, warmer/colder and `MAG!`.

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

## Axis check

Veles may have its sensors mounted differently from Bear. With `AXIS_TEST 1` in `config.h` the monitor prints an `AXISTEST` line every second:

1. Flat on a table, screen up: `up=+Z`. If not, change `IMU_AXIS_IDX` / `IMU_AXIS_SIGN` (the `sensor axis` field shows which raw axis sees gravity). Lift the top edge: `+Y` grows; lift the right edge: `+X` grows.
2. Turn the unit clockwise on the table: `psi` grows.
3. `dip` must read about +55..+75 (Lviv: about +66). If it is negative, flip the z sign in `MAG_AXIS_SIGN`.
4. Changing any axis setting invalidates the saved magnetometer calibration, so the next boot asks you to rotate the unit for 20 s. Afterwards `|kf|/ref` should stay between 0.8 and 1.2 and `magok` should be 1 most of the time.

Set `AXIS_TEST 0` when everything matches.

## Tuning order

1. Heading alone: rotate 90 degrees and check the logged `psi` changes by 90 and returns.
2. Range alone: compare with a tape measure at 1, 3 and 5 m, then adjust `RANGE_BIAS_M` or `UWB_ANT_DELAY`.
3. Walk with a known artifact position and record the CSV.
4. Replay the log and adjust `PF_SIGMA_*` and `STEP_LENGTH_M` in `config.h`.
