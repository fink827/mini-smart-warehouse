# Robot firmware

For an ESP32 DevKitC with 38 pins (Arduino, ESP32 core 3.x, no extra libraries).

| Path | Purpose |
| --- | --- |
| `robot/src/robot.cpp` | The robot's brain: line following, crossings, turns, lift, queue, failsafe |
| `robot/src/message.cpp` | Reads the Mac's messages (the protocol is described in `controller/protocol.py`) |
| `robot/src/physical.h` | The robot's sizes and parts. Made from `hardware/config.py`: change them there |
| `robot/src/config.h` | How it drives: steering and speed control |
| `robot/pins.h` | **Which wire goes to which pin** |
| `robot/robot.ino` | Thin layer between the brain and the hardware |
| `test/` | A simulated robot with physics, and the tests that drive it |

Test on the Mac, no robot needed:

```bash
sh firmware/test/run.sh
```

Compile for the board (needs `arduino-cli` with `esp32:esp32@3.3.13`, and `robot/secrets.h` from the next section):

```bash
arduino-cli compile -b esp32:esp32:esp32 firmware/robot
```

## Before the first upload

1. Copy `robot/secrets.example.h` to `robot/secrets.h` and fill in your Wi-Fi, the Mac's address and the robot's number. Git ignores that file.
2. Put your robot's sizes into `hardware/config.py`: `WHEEL_BASE`, `WHEEL_DIAMETER`, `SENSOR_TO_AXLE` and `TAPE`. Then run `.venv/bin/python3 -m hardware.update` from the project folder. Do this after every change there, and upload again.

## First power-up

Leave the battery switched off and power the board over USB, with the wheels off the table. Open the Serial Monitor at 115200 baud, press the board's EN button, and within 3 seconds press BOOT. (Holding BOOT *while* it starts makes it wait for an upload instead.) The motors stay off and it prints its readings:

1. Hold the line sensor over the white board, then over tape. Put typical readings into `LINE_WHITE_US` and `LINE_BLACK_US` in `hardware/config.py`.
2. Turn each wheel forwards by hand. Its count should go **up**. If not, swap that encoder's A and B in `pins.h`. If it never changes, add 10k resistors from A and B to 3V3.
3. **Check the encoder count.** Turn one wheel exactly 10 times. The count should go up by about 12,000. If it goes up by about 28,000, set `COUNTS_PER_MOTOR_REV` to 28. The shop's page contradicts itself here, and a wrong number makes every distance wrong.
4. Unplug USB, switch the battery on, and measure it and GPIO 32 with a multimeter: the pin should have a third of the battery's voltage.

Then start it normally and give it one move. If a wheel runs backwards, swap its IN1 and IN2 in `pins.h`.

## Floor

Run every tape line about 50 mm past the outermost crossings. The line sensor sits ahead of the wheels, so at the edge of the grid it otherwise has nothing to follow for the last few centimetres. In simulation this cuts the stopping error from 4.6 to 3.7 mm at most, and 99% of stops are within 1.2 degrees instead of 4.2.

Robots can stop for picking at all six crossings of column 6, the column on the packing side. No extra tape or mark is needed there. The controller never lets two robots with pods turn side by side, because 120 mm pods would hit.

## Speed

`hardware/config.py` asks for 200 mm/s between crossings, 600 mm/s² and turns at 3.5 rad/s. The gearmotors only do about 310 mm/s at 6 V without a load, so there is little room: with the battery down to 6.6 V the simulated robots still kept up, at 6.0 V they began to stop less exactly. In simulated physics, 300 robots with wrong wheel sizes, uneven motors and noisy sensors drove 24,000 moves at these settings without losing the line. A real floor can be worse: if a robot loses the line or a pod wobbles, go back to 120 mm/s, 300 mm/s², 2.2 rad/s and a turn acceleration of 8 rad/s², then raise them step by step. Calibrate afterwards.

## Calibration

Once robot 0 follows lines reliably, measure its real timings. From the project folder:

```bash
.venv/bin/python3 -m controller.calibrate
```

It tells you what to put where, drives about four laps, shows the old and new numbers and asks before changing `warehouse/config.py`. The old file is kept in `backups/`. Add `--virtual` to rehearse without a robot. Picking times need at least 10 picks confirmed with the dashboard's Picked button; afterwards run it with `--picks-only`.
