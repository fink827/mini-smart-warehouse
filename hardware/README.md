# Building it

A reference design for the robot, the pods and the board. Use it as the starting point for your CAD: the sizes below are checked, the shapes of the printed parts are up to you. Nothing here has been built yet.

![Robot and pod, to scale](../docs/robot.svg)

| File | What it does |
| --- | --- |
| `design.py` | Every dimension, in one place |
| `check.py` | Fit inside the robot, clearances, weight, motors, lift, battery, board, camera |
| `fit.py` | Drives robots and pods of these shapes with the real firmware and measures every gap |
| `parts.py` | What to buy, with prices and sources |
| `prints.py` | Makes the printable test pieces in [prints/](prints) |
| `drawings.py` | Draws [robot.svg](../docs/robot.svg) and [board.svg](../docs/board.svg) to scale |

If your CAD ends up different, change `design.py` and run these from the project folder. The first takes a second, the second a few minutes:

```bash
.venv/bin/python3 -m hardware.check
```

```bash
.venv/bin/python3 -m hardware.fit
```

## What the design has to get right

**The robot must turn between a pod's legs.** After putting a pod down it turns on the spot to leave, and the corners of the battery swing past the legs. That needs a 62 mm turning radius, thin corner legs and 112 mm pods. In about 3,900 simulated pod trips nothing touched; the tightest moment left 3.3 mm. (That's `hardware.fit --seeds 10`, once with 4 robots and once with `--robots 2`.) So keep the robot inside the outline in the drawing, and keep each printed part within about 1 mm.

**The lift has to centre the pod.** A pod is put down where the robot happened to stop, up to 2 to 3 mm off, and the next robot is off by a different amount. With a flat plate the errors add up: in the simulation pods stood up to 3.9 mm off instead of 2.5, the gap at the legs shrank to 2.0 mm, and nothing would correct a pod that someone bumped. So the lift plate has sloped sides that fit a sloped recess in the pod, and the pod slides back to the middle each time. It catches a pod up to 7 mm off; the worst in the simulation was 3.7 mm. The recess is square, so a pod may arrive turned by 90°.

**The motors only just fit end to end.** Get the version with the encoder fitted and the *side* connector (Pololu 5165). With the back connector there is no room for the plug. The shaft ends sit flush with the outside of the wheels.

**It needs front skids.** With a full pod the weight is almost exactly over the axle. Items stacked towards one side, or a sudden stop, tip the robot onto its nose. Two slippery nubs (PTFE, or smooth print with PTFE tape) 0.5 mm above the board carry it then. Still, load pods evenly: their weight should be within 15 mm of the middle.

## What to buy for one robot

| Part | Number | Quantity | Price each |
| --- | --- | --- | --- |
| Gearmotor 100:1 HP 6 V with encoder, side connector | [Pololu 5165](https://www.pololu.com/product/5165) | 2 | $29.95 |
| Encoder cable, 6-pin JST SH, 12 cm | [Pololu 4762](https://www.pololu.com/product/4762) | 2 | $2.10 |
| Wheels 40 x 7 mm, pair | [Pololu 1452](https://www.pololu.com/product/1452) | 1 | $5.45 |
| Ball caster 3/8 inch, plastic ball | [Pololu 950](https://www.pololu.com/product/950) | 1 | $2.95 |
| Line sensor QTR-MD-05RC | [Pololu 4145](https://www.pololu.com/product/4145) | 1 | $7.02 |
| Motor driver TB6612FNG | [Pololu 713](https://www.pololu.com/product/713) | 1 | $4.95 |
| 5 V regulator D36V28F5 | [Pololu 3782](https://www.pololu.com/product/3782) | 1 | $31.95 |
| ESP32 Feather V2 | [Adafruit 5400](https://www.adafruit.com/product/5400) | 1 | $19.95 |
| Servo MG90D | [Adafruit 1143](https://www.adafruit.com/product/1143) | 1 | $9.95 |
| Holder for 6 AA, back to back (58 x 48 x 29 mm) | [Pololu 1156](https://www.pololu.com/product/1156) | 1 | $3.89 |
| AA NiMH cell, 1900 mAh (eneloop BK-3MCCE) | [any shop](https://www.panasonic.com/my/consumer/batteries/rechargeable/eneloop/bk-3mcce2bt7.specs.html) | 6 |  |
| Small parts: switch and slow 3 A fuse with holder, 1N5817 diode, 470 uF and 100 uF capacitors (10 V or more), 200k and 100k resistors, wire | any shop | 1 |  |
| Screws M1.6, M2, M2.5; two 3 mm steel rods, 30 mm long | any shop | 1 |  |
| Printed parts: base, motor clamp, servo holder, lift plate | printed | 1 |  |

That's about $150 without batteries, small parts and plastic. Prices are from 17 December 2026. Two things to know:

- The regulator is the dearest part and Pololu lists it as rationed. Any 5 V step-down regulator works if it delivers 2 A or more and still gives 5 V from a 6 V battery.
- Buy parts for **one** robot first. Its measurements may change the design.

## Wiring

Everything shares one ground. Wire colours differ between cables, so go by the pin names on the product pages.

| From | To |
| --- | --- |
| Battery + | **3 A fuse, right at the holder**, then the switch, then VMOT on the motor driver and VIN on the regulator |
| Regulator 5 V | Servo +, and through the 1N5817 diode (stripe towards the Feather) to the Feather's USB pin |
| Feather 3V | VCC of the motor driver, both encoders and the line sensor. **Never 5 V**: it damages the Feather |
| 470 µF capacitor | Across the servo's + and ground (mind the polarity) |
| 100 µF capacitor | Across VMOT and ground on the motor driver (mind the polarity) |
| Battery + after fuse and switch | 200k resistor to GPIO 32, and from there 100k to ground |

| Feather GPIO | To |
| --- | --- |
| 26, 25, 4 | Driver PWMA, AIN1, AIN2 (left motor on AO1, AO2) |
| 27, 33, 14 | Driver PWMB, BIN1, BIN2 (right motor on BO1, BO2) |
| 13 | Driver STBY |
| 34, 39 | Left encoder A, B |
| 36, 37 | Right encoder A, B |
| 5, 19, 21, 7, 8 | Line sensor outputs, from the robot's left to its right |
| 22 | Servo signal |
| 32 | Battery divider |

The diode keeps your Mac's USB port from powering the servo. Leave the line sensor's CTRL pin and GPIO 12 unconnected.

The fuse matters: six NiMH cells can push enough current through a short to burn thin wires. The motor driver has no protection against a battery put in backwards, so check the polarity before the first switch-on.

Before connecting the Feather, switch on with only the regulator wired and check with a multimeter that it gives 5 V.

## Steps

1. **Print [lift-plate.stl](prints/lift-plate.stl) and [pod-base.stl](prints/pod-base.stl)** (the pod base lies upside down; no supports). Stand the pod base on its legs, put a 400 g weight on it, and push it 4 mm off and 5° round. Then lift it with the plate from below. It should slide into place. If it sticks, sand the slopes or make them steeper.
2. **Print [motor-cradle.stl](prints/motor-cradle.stl)**, drop the motors in, put a zip tie round each side, and check that both motors, their plugs and the wheels fit within 86 mm. The encoder magnets end up close together, which I couldn't check beforehand: run one motor, and make sure that the other shaft stays still and its count doesn't change. If it does, widen the 1 mm gap between the motors; the robot may be up to 90 mm wide if `hardware.fit` still passes.
3. **Build the robot without the lift.** Wire it as above and follow "Before the first upload" and "First power-up" in [firmware/README.md](../firmware/README.md).
4. **Tape a small practice floor**: 3 × 3 lines, 160 mm apart, running 50 mm past the outer crossings. Use matt black tape, 19 mm (3/4 inch) wide, on a matt white surface.
5. **Measure the real robot**, update `firmware/robot/src/config.h`, then let it follow lines and turn.
6. **Add the lift and one pod.** Set the two servo positions in `firmware/robot/pins.h`. A full pod should stay under 500 g.
7. **Test the hard part**: lift the pod, drive a square, put it down, turn, drive off. Twenty times without touching a leg.
8. **Build the board** from the plan below, then the other 15 pods. The legs are thin: print them lying down, or use 3 mm steel pins.
9. **Calibrate** with `python3 -m controller.calibrate`, then rerun the experiments with real timings.
10. **Build robot 2.**

![Board plan](../docs/board.svg)

The outer rows are only 57 mm from the board's edge, so pods overhang it by up to 18 mm when they turn there. Leave that much free space around the board, with no rim higher than the pods' feet.

## What isn't certain

- Weights of printed parts, friction, current and battery life are estimates. `check.py` marks them.
- The simulation knows uneven wheels and motors, noisy sensors, a little slip and lost Wi-Fi. It doesn't know a bent plate, a loose wheel or a crooked tape line.
- Adafruit's page doesn't say outright that the Feather may be powered through its USB pin. It is the same line the USB-C socket feeds.
