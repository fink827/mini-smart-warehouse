# Robot firmware

For the Adafruit ESP32 Feather V2 (Arduino, ESP32 core 3.x, no extra libraries).

| Path | Purpose |
| --- | --- |
| `robot/src/robot.cpp` | The robot's brain: line following, crossings, turns, lift, queue, failsafe |
| `robot/src/message.cpp` | Reads the Mac's messages (the protocol is described in `controller/protocol.py`) |
| `robot/src/config.h` | **Robot dimensions and tuning. Lines marked MEASURE need your real values** |
| `robot/pins.h` | **Which wire goes to which pin** |
| `robot/robot.ino` | Thin layer between the brain and the hardware |
| `test/` | A simulated robot with physics, and the tests that drive it |

Test on the Mac, no robot needed:

```bash
sh firmware/test/run.sh
```

Compile for the board (needs `arduino-cli` with `esp32:esp32@3.3.13`, and `robot/secrets.h` from the next section):

```bash
arduino-cli compile -b esp32:esp32:adafruit_feather_esp32_v2 firmware/robot
```

## Before the first upload

1. Copy `robot/secrets.example.h` to `robot/secrets.h` and fill in your Wi-Fi, the Mac's address and the robot's number. Git ignores that file.
2. Put your robot's dimensions into `robot/src/config.h` (it has those of the [reference design](../hardware/README.md)): `wheel_base_mm`, `wheel_diameter_mm`, `sensor_to_axle_mm` and `tape_mm`.

## First power-up

Lift the wheels off the table. Hold the Feather's user button (SW38, not Reset) while it starts, with the Serial Monitor open at 115200 baud. The motors stay off and it prints its readings:

1. Hold the line sensor over the white board, then over tape. Put typical readings into `white_us` and `black_us`.
2. Turn each wheel forwards by hand. Its count should go **up**. If not, swap that encoder's A and B in `pins.h`.
3. Check the battery voltage against a multimeter.

Then start it normally and give it one move. If a wheel runs backwards, swap its IN1 and IN2 in `pins.h`.

## Floor

Run every tape line about 50 mm past the outermost crossings. The line sensor sits ahead of the wheels, so at the edge of the grid it otherwise has nothing to follow for the last few centimetres. In simulation this cuts the stopping error from 5.3 to 2.8 mm at most, and 99% of stops are within 0.8 degrees instead of 4.9.

Robots can stop for picking at all six crossings of column 6, the column on the packing side. No extra tape or mark is needed there. Two robots may turn around next to each other with pods on top, so keep pods at most 112 mm square with 8 mm round corners. In simulation the closest two carried pods came was 6 mm.

## Speed

`config.h` asks for 250 mm/s between crossings, 600 mm/s² and turns at 3.5 rad/s. The gearmotors can do about 650 mm/s at 6 V, so there is room for a low battery. In simulated physics, 300 robots with wrong wheel sizes, uneven motors and noisy sensors drove 24,000 moves at these settings without losing the line. A real floor can be worse: if a robot loses the line or a pod wobbles, go back to 120 mm/s, 300 mm/s², 2.2 rad/s and a turn acceleration of 8 rad/s², then raise them step by step. Calibrate afterwards.

## Calibration

Once robot 0 follows lines reliably, measure its real timings. From the project folder:

```bash
.venv/bin/python3 -m controller.calibrate
```

It tells you what to put where, drives about four laps, shows the old and new numbers and asks before changing `warehouse/config.py`. The old file is kept in `backups/`. Add `--virtual` to rehearse without a robot. Picking times need at least 10 picks confirmed with the dashboard's Picked button; afterwards run it with `--picks-only`.
