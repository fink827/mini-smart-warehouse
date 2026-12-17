# Building it

The numbers behind the robot, the pods and the board. The CAD is made separately in Fusion 360; this folder follows it, so that the firmware, the camera and the simulations use the sizes that really get built. Nothing has been built yet.

![Robot and pod, to scale](../docs/robot.svg)

| File | What it does |
| --- | --- |
| `config.py` | **Every physical number, in one place. The only file to change** |
| `update.py` | Passes changed numbers on to the firmware, drawings and prints, then runs `check.py` |
| `design.py` | Shapes and sizes worked out from those numbers |
| `check.py` | Fit inside the robot, clearances, weight, motors, lift, battery, board, camera |
| `fit.py` | Drives robots and pods of these shapes with the real firmware and measures every gap |
| `parts.py` | What to buy, with prices and sources |
| `prints.py` | Makes the printable test pieces in [prints/](prints) |
| `drawings.py` | Draws [robot.svg](../docs/robot.svg) and [board.svg](../docs/board.svg) to scale |

When the CAD or a measured part gives a different number, change it in `config.py` and run these from the project folder. The first takes a second, the second a few minutes:

```bash
.venv/bin/python3 -m hardware.update
```

```bash
.venv/bin/python3 -m hardware.fit
```

Then upload the firmware to the robots again.

## What the design has to get right

**The robot must turn between a pod's legs.** After putting a pod down it turns on the spot to leave, and the corners of the battery swing past the legs. That takes a 62 mm turning radius, so keep the robot inside the outline in the drawing. Pods are 120 mm wide with 1/4 inch legs, and the simulation builds every one by hand: each leg and edge is up to 1.5 mm off. In about 3,900 simulated pod trips nothing touched; the tightest moment left 3.8 mm. (That's `hardware.fit --seeds 10`, once with 4 robots and once with `--robots 2`.)

**Robots must stop within 3 mm of a crossing.** With pods that are 1.5 mm off and robots that were up to 5 mm off at every crossing, a robot hit a leg 4 times in 4,180, and 13% of the lifts were further off than the slopes can catch. Up to 3 mm off, nothing touched and every lift was caught. The simulated firmware was at most 3.7 mm off in 24,000 moves; a real floor may be worse. Slopes that catch 11 mm would allow for more.

**Two pods can't turn side by side.** Their corners would overlap by 10 mm. The controller never lets two loaded robots turn at neighbouring crossings at the same time.

**The lift has to centre the pod.** A pod is put down where the robot happened to stop, up to 2 to 3 mm off, and the next robot is off by a different amount. With a flat plate the errors add up: in a shorter simulation pods ended up to 3.6 mm from their place instead of 2.9, and nothing would correct a pod that someone bumped. So the lift plate has sloped sides that fit a printed guide under the pod's lowest shelf, and the pod slides back to the middle each time. It catches a pod up to 7 mm off; the worst in the simulation was 5.6 mm. The guide is square, so a pod may arrive turned by 90°.

**The motors may only just fit end to end.** The shop gives 26 mm without saying whether that includes the encoder; similar motors are about 31 mm with it. The design leaves 32.5 mm for each, so that the shaft ends sit flush with the outside of the wheels. Measure one before finishing the CAD of the base.

**It needs front skids.** With a full pod the weight is almost exactly over the axle. Items stacked towards one side, or a sudden stop, tip the robot onto its nose. Two slippery nubs (PTFE, or smooth print with PTFE tape) 0.5 mm above the board carry it then. Still, load pods evenly: their weight should be within 15 mm of the middle.

## What to buy for one robot

| Part | Number | Quantity | Price each |
| --- | --- | --- | --- |
| Gearmotor 100:1 6 V with encoder and cable, 150 rpm | [E-S Motor 12SG-N20VA-100-EN](https://www.robotshop.com/products/e-s-motor-6v-1001-micro-metal-gearmotor-w-encoder-cable-150rpm) | 2 | $7.50 |
| Wheels 40 x 7 mm, pair | [Pololu 1452](https://www.pololu.com/product/1452) | 1 | $5.45 |
| Ball caster 3/8 inch, metal ball | [Pololu 951](https://www.pololu.com/product/951) | 1 | $2.95 |
| Line sensor QTR-MD-05RC | [Pololu 4145](https://www.pololu.com/product/4145) | 1 | $7.02 |
| Motor driver TB6612FNG | [Pololu 713](https://www.pololu.com/product/713) | 1 | $4.95 |
| Step-down regulator MP1584EN, set to 5.0 V | any shop | 1 | $3.93 |
| ESP32 DevKitC, 38 pins | [Adafruit 3269](https://www.adafruit.com/product/3269) | 1 | $15.00 |
| Servo MG90S | [Proto Supplies](https://protosupplies.com/product/servo-motor-micro-mg90s/) | 1 | $5.49 |
| Holder for 6 AA, back to back (58 x 48 x 29 mm) | [Pololu 1156](https://www.pololu.com/product/1156) | 1 | $3.89 |
| AA NiMH cell, 1900 mAh (eneloop BK-3MCCE) | [any shop](https://www.panasonic.com/my/consumer/batteries/rechargeable/eneloop/bk-3mcce2bt7.specs.html) | 6 |  |
| Small parts: switch and slow 3 A fuse with holder, 1N5817 diode, 470 uF and 100 uF capacitors (10 V or more), 200k and 100k resistors, wire | any shop | 1 |  |
| Screws M1.6, M2, M2.5; two 3 mm steel rods, 30 mm long | any shop | 1 |  |
| Printed parts: base, motor clamp, servo holder, lift plate | printed | 1 |  |

That's about $64 without batteries, small parts and plastic. Prices are from 17 December 2026. Three things to know:

- **Open the motor's specification on its shop page before ordering.** The page says both "12 counts per revolution" and "7 PPR" (which would be 28 counts) for the encoder, and doesn't give the length with the encoder. The count is easy to change in `config.py`; a motor longer than 32.5 mm wouldn't fit.
- Turn the regulator's screw until a multimeter shows 5.0 V **before** connecting anything to it. These modules don't come set to 5 V.
- Buy parts for **one** robot first. Its measurements may change the design.

## Wiring

Everything shares one ground. Wire colours differ between cables, so go by the pin names on the product pages.

| From | To |
| --- | --- |
| Battery + | **3 A fuse, right at the holder**, then the switch, then VMOT on the motor driver and VIN on the regulator |
| Regulator 5 V | Servo +, and through the 1N5817 diode (stripe towards the ESP32 board) to the board's 5V pin |
| ESP32 board 3V3 | VCC of the motor driver, both encoders and the line sensor. **Never 5 V**: it damages the ESP32 |
| 470 µF capacitor | Across the servo's + and ground (mind the polarity) |
| 100 µF capacitor | Across VMOT and ground on the motor driver (mind the polarity) |
| Battery + after fuse and switch | 200k resistor to GPIO 32, and from there 100k to ground |

| ESP32 GPIO | To |
| --- | --- |
| 26, 25, 4 | Driver PWMA, AIN1, AIN2 (left motor on AO1, AO2) |
| 27, 33, 14 | Driver PWMB, BIN1, BIN2 (right motor on BO1, BO2) |
| 13 | Driver STBY |
| 34, 35 | Left encoder A, B |
| 36, 39 | Right encoder A, B (marked VP and VN on the board) |
| 21, 19, 18, 17, 16 | Line sensor outputs, from the robot's left to its right |
| 22 | Servo signal |
| 32 | Battery divider |

**Switch the battery off before plugging in USB.** Espressif allows only one supply at a time, and the diode alone doesn't make both safe. Leave the line sensor's CTRL pin and GPIO 0, 2, 5, 6 to 12 and 15 unconnected.

Don't trust the colours of the encoder cable: on similar motors, black is ground on one and the supply on the other. Go by the motor's own specification.

The fuse matters: six NiMH cells can push enough current through a short to burn thin wires. The motor driver has no protection against a battery put in backwards, so check the polarity before the first switch-on.

Before connecting the ESP32 board, switch on with only the regulator wired and set it to 5.0 V with a multimeter.

## Steps

1. **Print [lift-plate.stl](prints/lift-plate.stl) and [pod-guide.stl](prints/pod-guide.stl)** (no supports; together about 50 g of plastic if printed solid). Build one pod's lowest shelf with its four legs, glue the guide under its middle with the wide opening down, put a 350 g weight on it, and push it 4 mm off and 5° round. Then lift it with the plate from below. It should slide into place. If it sticks, sand the slopes or make them steeper.
2. **Measure the motors with their encoders** and put the sizes into `config.py`. Only then print [motor-cradle.stl](prints/motor-cradle.stl), drop the motors in, put a zip tie round each side, and check that both motors, their plugs and the wheels fit within 86 mm. The encoder magnets end up close together, which I couldn't check beforehand: run one motor, and make sure that the other shaft stays still and its count doesn't change. If it does, widen the 1 mm gap between the motors; the robot may be up to 90 mm wide if `hardware.fit` still passes.
3. **Build the robot without the lift.** Wire it as above and follow "Before the first upload" and "First power-up" in [firmware/README.md](../firmware/README.md).
4. **Tape a small practice floor**: 3 × 3 lines, 160 mm apart, running 50 mm past the outer crossings. Use matt black tape, 19 mm (3/4 inch) wide, on a matt white surface.
5. **Measure the real robot**, update `config.py`, run `hardware.update`, upload again, then let it follow lines and turn.
6. **Add the lift and one pod.** Set the two servo positions in `config.py`. A full pod should stay under 450 g.
7. **Test the hard part**: lift the pod, drive a square, put it down, turn, drive off. Twenty times without touching a leg.
8. **Build the board** from the plan below, then the other 15 pods.
9. **Calibrate** with `python3 -m controller.calibrate`, then rerun the experiments with real timings.
10. **Build robot 2.**

![Board plan](../docs/board.svg)

The first column is only 70 mm from the board's left edge, so pods overhang it by up to 17 mm when they turn there. Leave that much free space on that side, with no rim higher than the pods' feet.

Hang the camera at least 1.1 m above the board, over the middle of the grid (550 mm from the left edge, not over the middle of the board), with a lens of at least 100° from corner to corner. In drawn pictures, anything lower or narrower either cut off a corner marker or lost robots behind the 200 mm pods.

## What isn't certain

- Weights of printed parts, friction, current and battery life are estimates. `check.py` marks them.
- The simulation knows uneven wheels and motors, noisy sensors, a little slip and lost Wi-Fi. It doesn't know a bent plate, a loose wheel or a crooked tape line.
- The motor's length with its encoder, and its encoder count (see above).
- Wide lenses bend straight lines, and the camera software doesn't correct that yet.
