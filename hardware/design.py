"""Shapes and sizes worked out from the numbers in config.py.

fit.py drives robots and pods of these shapes with the real firmware; check.py works out
clearances, weight, motors, lift and battery; drawings.py draws them to scale.

Robot frame: origin on the floor below the middle of the axle, x forward, y left, z up.
Pod frame: origin below the middle of the pod. Sources: see parts.py."""
import math

from .config import *       # noqa: F401,F403 (so that D.CELL works too)
from .config import (BEVEL_HEIGHT, BOARD, CAPTURE, CASTER_X, CELL, COLS, CRANK, CRANK_SWING, FIRST_CROSSING,
                     MOTOR_DEPTH, MOTOR_LENGTH, MOTOR_PLUG, MOTOR_SHAFT, MOTOR_SIDE, OUTLINE, PLATE_BOTTOM,
                     PLATE_GAP, PLATE_RIM, PLATE_TOP_SIDE, POD_LEG, POD_SIDE, ROWS, SENSOR_HEIGHT, SENSOR_TO_AXLE,
                     WHEEL_BASE, WHEEL_DIAMETER, WHEEL_WIDTH)

# ---------------------------------------------------------------- bought parts (from their drawings)
CASTER_HEIGHT = 10.1
CASTER_FOOTPRINT = (12.1, 19.1)
SENSOR_BOARD = (20.0, 37.0)         # x, y
SENSOR_TO_FRONT_EDGE = 7.85         # from the row of sensors to the board's front edge
SENSOR_BELOW_BOARD = 1.5 + 1.0      # sensor and board thickness
BATTERY = (48.0, 58.0, 29.0)        # 2 x 3 AA holder, Pololu 1156
SERVO = (28.5, 22.8, 12.2)          # lying down, shaft pointing backwards
ESP32 = (28.0, 54.3, 12.9)          # DevKitC with its pins, antenna end included
DRIVER = (15.2, 20.3, 5.0)          # Pololu 713: 0.6 x 0.8 inch
REGULATOR = (17.0, 22.0, 4.0)       # MP1584EN module

# ---------------------------------------------------------------- robot
HALF_WIDTH = (WHEEL_BASE + WHEEL_WIDTH) / 2
MOTOR_GAP = 2 * (HALF_WIDTH - MOTOR_LENGTH - MOTOR_SHAFT)       # between the motors; shafts end flush with the wheels
AXLE_HEIGHT = WHEEL_DIAMETER / 2
BASE_THICKNESS = 3.0        # the base plate, which the caster hangs from
BASE_BOTTOM = CASTER_HEIGHT
BASE_TOP = BASE_BOTTOM + BASE_THICKNESS
BATTERY_FRONT = -(MOTOR_DEPTH / 2 + 1.5)        # x of the holder's front side, just behind the motors
BATTERY_X = BATTERY_FRONT - BATTERY[0] / 2
BATTERY_TOP = BASE_TOP + BATTERY[2]
SERVO_AXIS_HEIGHT = 35.0    # clears the motors below it
SWEPT_RADIUS = max(math.hypot(*p) for p in OUTLINE)     # turning on the spot
ROD_X, ROD_Y, ROD_SLEEVE = 10.0, 30.0, 8.0      # two upright rods guide the plate; sleeve diameter

# ---------------------------------------------------------------- lift
SERVO_Y = -8.0              # the servo's shaft is off-centre so that the pin pushes the plate's middle
STROKE = 2 * CRANK * math.sin(math.radians(CRANK_SWING))
PLATE_SIDE = PLATE_TOP_SIDE + 2 * CAPTURE
PLATE_CORNER = 6.0          # corner radius of the rim
ROBOT_HEIGHT = PLATE_BOTTOM + PLATE_RIM + BEVEL_HEIGHT

# ---------------------------------------------------------------- pod
POD_CLEARANCE = ROBOT_HEIGHT + PLATE_GAP        # floor to the lowest part of the pod: the guide that centres it
SHELF_HEIGHT = POD_CLEARANCE + BEVEL_HEIGHT     # floor to the underside of the lowest shelf, which the guide is glued to
POD_RAISE = STROKE - PLATE_GAP - BEVEL_HEIGHT   # how high the feet get off the floor
POD_INNER = POD_SIDE - 2 * POD_LEG              # free width between the legs


def margins():
    """Board beyond the outermost crossings: left, right, top, bottom."""
    (x, y), (w, h) = FIRST_CROSSING, BOARD
    return x, w - x - (COLS - 1) * CELL, y, h - y - (ROWS - 1) * CELL


# ---------------------------------------------------------------- shapes: (convex core, radius around it)
def rounded_square(side, radius):
    h = side / 2 - radius
    return [(h, h), (-h, h), (-h, -h), (h, -h)], radius


ROBOT_SHAPE = (OUTLINE, 0.0)
POD_SHAPE = rounded_square(POD_SIDE, 0.0)


def leg_shapes():
    a, b = POD_INNER / 2, POD_SIDE / 2
    return [([(sx * a, sy * a), (sx * b, sy * a), (sx * b, sy * b), (sx * a, sy * b)], 0.0)
            for sx in (1, -1) for sy in (1, -1)]


def boxes():
    """Where the parts sit in the robot: name -> ((x0, x1), (y0, y1), (z0, z1))."""
    w, axle = HALF_WIDTH, AXLE_HEIGHT
    far = MOTOR_GAP / 2 + MOTOR_LENGTH
    up = (axle - MOTOR_SIDE / 2, axle + MOTOR_SIDE / 2)
    front = SENSOR_TO_AXLE + SENSOR_TO_FRONT_EDGE
    servo_z = (SERVO_AXIS_HEIGHT - SERVO[2] / 2, SERVO_AXIS_HEIGHT + SERVO[2] / 2)
    rod = (ROD_X - ROD_SLEEVE / 2, ROD_X + ROD_SLEEVE / 2)
    turn = CRANK * math.sin(math.radians(CRANK_SWING)) + 2.5
    out = {
        "left motor": ((-MOTOR_DEPTH / 2, MOTOR_DEPTH / 2), (MOTOR_GAP / 2, far), up),
        "right motor": ((-MOTOR_DEPTH / 2, MOTOR_DEPTH / 2), (-far, -MOTOR_GAP / 2), up),
        "encoder plugs": ((MOTOR_DEPTH / 2, MOTOR_DEPTH / 2 + MOTOR_PLUG + 6), (-10, 10), up),
        "left wheel": ((-axle, axle), (w - WHEEL_WIDTH, w), (0, WHEEL_DIAMETER)),
        "right wheel": ((-axle, axle), (-w, WHEEL_WIDTH - w), (0, WHEEL_DIAMETER)),
        "battery": ((BATTERY_FRONT - BATTERY[0], BATTERY_FRONT), (-BATTERY[1] / 2, BATTERY[1] / 2),
                    (BASE_TOP, BATTERY_TOP)),
        "ball caster": ((CASTER_X - CASTER_FOOTPRINT[0] / 2, CASTER_X + CASTER_FOOTPRINT[0] / 2),
                        (-CASTER_FOOTPRINT[1] / 2, CASTER_FOOTPRINT[1] / 2), (0, CASTER_HEIGHT)),
        "line sensor": ((front - SENSOR_BOARD[0], front), (-SENSOR_BOARD[1] / 2, SENSOR_BOARD[1] / 2),
                        (SENSOR_HEIGHT, SENSOR_HEIGHT + SENSOR_BELOW_BOARD)),
        # the shaft is near one end of the servo, so the body is off-centre; 32 mm with its ears
        "servo": ((2, 2 + SERVO[0]), (SERVO_Y - 10.5, SERVO_Y + 21.5), servo_z),
        "servo crank": ((-2, 2), (SERVO_Y - 3, SERVO_Y + CRANK + 3), (SERVO_AXIS_HEIGHT - turn, SERVO_AXIS_HEIGHT + turn)),
        "ESP32": ((24, 24 + ESP32[0]), (-ESP32[1] / 2, ESP32[1] / 2), (15, 15 + ESP32[2])),
        "motor driver": ((15, 15 + DRIVER[0]), (14, 14 + DRIVER[1]), (28, 28 + DRIVER[2])),
        "5 V regulator": ((33, 33 + REGULATOR[0]), (-REGULATOR[1] / 2, REGULATOR[1] / 2), (30, 30 + REGULATOR[2])),
    }
    for side, y in (("left", ROD_Y), ("right", -ROD_Y)):
        out[side + " guide rod"] = rod, (y - ROD_SLEEVE / 2, y + ROD_SLEEVE / 2), (BASE_TOP, PLATE_BOTTOM)
    return out
