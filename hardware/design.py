"""Every dimension of the physical build in one place, in millimetres and grams.

This is a reference design to start your CAD from. fit.py drives robots and pods of these
shapes with the real firmware; check.py works out clearances, weight, motors, lift and
battery; drawings.py draws them to scale. Change a number here, then run check.py again.

Robot frame: origin on the floor below the middle of the axle, x forward, y left, z up.
Pod frame: origin below the middle of the pod. Sources: see parts.py."""
import math

# ---------------------------------------------------------------- bought parts (from their drawings)
MOTOR_LENGTH = 32.5         # gearbox face to the back of the encoder, at most (Pololu 5165)
MOTOR_SHAFT = 10.0          # beyond the gearbox face
MOTOR_SIDE = 12.0           # 10 x 12 mm gearbox; the 12 mm side stands upright
MOTOR_DEPTH = 10.0
MOTOR_PLUG = 4.0            # the encoder's connector sticks out this much, towards the front
WHEEL_DIAMETER, WHEEL_WIDTH = 40.0, 7.0
CASTER_HEIGHT = 10.1
CASTER_FOOTPRINT = (12.1, 19.1)
SENSOR_BOARD = (20.0, 37.0)         # x, y
SENSOR_TO_FRONT_EDGE = 7.85         # from the row of sensors to the board's front edge
SENSOR_BELOW_BOARD = 1.5 + 1.0      # sensor and board thickness
BATTERY = (48.0, 58.0, 29.0)        # 2 x 3 AA holder, Pololu 1156
SERVO = (28.5, 22.8, 12.2)          # lying down, shaft pointing backwards
FEATHER = (22.8, 52.3, 7.2)
DRIVER = (15.2, 20.3, 5.0)          # Pololu 713: 0.6 x 0.8 inch
REGULATOR = (17.8, 20.3, 8.8)

# ---------------------------------------------------------------- robot
MOTOR_GAP = 1.0             # between the backs of the two motors
HALF_WIDTH = MOTOR_GAP / 2 + MOTOR_LENGTH + MOTOR_SHAFT     # shaft ends flush with the wheels
WHEEL_BASE = 2 * HALF_WIDTH - WHEEL_WIDTH
AXLE_HEIGHT = WHEEL_DIAMETER / 2
SENSOR_TO_AXLE = 45.0
SENSOR_HEIGHT = 5.0         # sensors above the board, what Pololu recommends
BASE_THICKNESS = 3.0        # the base plate, which the caster hangs from
BASE_BOTTOM = CASTER_HEIGHT
BASE_TOP = BASE_BOTTOM + BASE_THICKNESS
CASTER_X = -46.0
BATTERY_FRONT = -(MOTOR_DEPTH / 2 + 1.5)        # x of the holder's front side, just behind the motors
BATTERY_X = BATTERY_FRONT - BATTERY[0] / 2
BATTERY_TOP = BASE_TOP + BATTERY[2]
SERVO_AXIS_HEIGHT = 35.0    # clears the motors below it
PLATE_BOTTOM = 43.5         # underside of the lift plate when it is down
# Robot seen from above (everything below the lift plate), as a convex outline
OUTLINE = [(54, 26.5), (20, HALF_WIDTH), (-20, HALF_WIDTH), (-55, 29.5),
           (-55, -29.5), (-20, -HALF_WIDTH), (20, -HALF_WIDTH), (54, -26.5)]
SWEPT_RADIUS = max(math.hypot(*p) for p in OUTLINE)     # turning on the spot

SKID_X, SKID_GAP = 44.0, 0.5        # two slippery nubs under the front, this far above the board
ROD_X, ROD_Y, ROD_SLEEVE = 10.0, 30.0, 8.0      # two upright rods guide the plate; sleeve diameter

# ---------------------------------------------------------------- lift: a square plate with sloped sides
SERVO_Y = -8.0              # the servo's shaft is off-centre so that the pin pushes the plate's middle
CRANK = 9.0                 # servo shaft to the pin that pushes the plate up
CRANK_SWING = 40.0          # degrees below and above level
STROKE = 2 * CRANK * math.sin(math.radians(CRANK_SWING))
PLATE_TOP_SIDE = 64.0       # flat top: the robot's camera marker
CAPTURE = 7.0               # the pod may be this far off and still slides into place
BEVEL_HEIGHT = 4.5
PLATE_RIM = 1.5             # thickness below the bevel
PLATE_SIDE = PLATE_TOP_SIDE + 2 * CAPTURE
PLATE_CORNER = 6.0          # corner radius of the rim
ROBOT_HEIGHT = PLATE_BOTTOM + PLATE_RIM + BEVEL_HEIGHT
PLATE_GAP = 2.0             # between the lowered plate and a standing pod
PLATE_PLAY = 0.5            # the pod's recess is this much wider than the plate, per side

# ---------------------------------------------------------------- pod
POD_SIDE = 112.0
POD_CORNER = 8.0            # outside corner radius
POD_LEG = 6.0               # square corner posts
LEG_CHAMFER = 2.0           # on the leg's corner that points at the robot
POD_CLEARANCE = ROBOT_HEIGHT + PLATE_GAP        # floor to the pod's underside
POD_RAISE = STROKE - PLATE_GAP - BEVEL_HEIGHT   # how high the feet get off the floor
POD_HEIGHT = 150.0
POD_INNER = POD_SIDE - 2 * POD_LEG              # free width between the legs

# ---------------------------------------------------------------- board
CELL = 160.0
COLS, ROWS = 7, 6
BOARD = (1219.0, 914.0)     # 4 x 3 ft
TAPE = 19.0
TAPE_TAIL = 50.0            # tape beyond the outermost crossings


def margins():
    """Board beyond the outermost crossings, in x and y."""
    return (BOARD[0] - (COLS - 1) * CELL) / 2, (BOARD[1] - (ROWS - 1) * CELL) / 2


# ---------------------------------------------------------------- shapes: (convex core, radius around it)
def rounded_square(side, radius):
    h = side / 2 - radius
    return [(h, h), (-h, h), (-h, -h), (h, -h)], radius


ROBOT_SHAPE = (OUTLINE, 0.0)
POD_SHAPE = rounded_square(POD_SIDE, POD_CORNER)


def leg_shapes():
    a, b, k = POD_INNER / 2, POD_SIDE / 2, LEG_CHAMFER
    c = b - POD_CORNER * (2 - math.sqrt(2))     # the outside corner, rounded like the pod's
    return [([(sx * (a + k), sy * a), (sx * b, sy * a), (sx * b, sy * c), (sx * c, sy * b), (sx * a, sy * b),
              (sx * a, sy * (a + k))], 0.0) for sx in (1, -1) for sy in (1, -1)]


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
        "Feather": ((31, 31 + FEATHER[0]), (-FEATHER[1] / 2, FEATHER[1] / 2), (16, 16 + FEATHER[2])),
        "motor driver": ((15, 15 + DRIVER[0]), (14, 14 + DRIVER[1]), (28, 28 + DRIVER[2])),
        "5 V regulator": ((33, 33 + REGULATOR[0]), (-REGULATOR[1] / 2, REGULATOR[1] / 2), (26, 26 + REGULATOR[2])),
    }
    for side, y in (("left", ROD_Y), ("right", -ROD_Y)):
        out[side + " guide rod"] = rod, (y - ROD_SLEEVE / 2, y + ROD_SLEEVE / 2), (BASE_TOP, PLATE_BOTTOM)
    return out
