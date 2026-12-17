"""Every physical number of the build in one place: millimetres, grams, seconds, volts.

Change a number here, then run

    python3 -m hardware.update

That writes the numbers into the firmware (firmware/robot/src/physical.h), redraws the
drawings, remakes the printable pieces and checks that everything still fits. The camera and
the simulations read this file directly. Afterwards upload the firmware to the robots again.

CAD: to be confirmed from the CAD model.  MEASURE: to be measured on the real part.
How long robots take (seconds per cell and so on) is in warehouse/config.py, because
controller/calibrate.py measures that."""

# ---------------------------------------------------------------- board (from its top left corner)
BOARD = (1270.0, 1016.0)            # across, down
FIRST_CROSSING = (70.0, 108.0)      # the middle of crossing (0, 0)
CELL = 160.0                        # between two tape lines
COLS, ROWS = 7, 6
TAPE = 19.0                         # tape width: MEASURE
TAPE_TAIL = 50.0                    # tape beyond the outermost crossings
CORNER_MARKERS_OUT = 76.0           # camera markers: this far above row 0 and below row 5

# ---------------------------------------------------------------- robot
WHEEL_BASE = 79.0                   # between the middles of the two wheels: CAD
SENSOR_TO_AXLE = 45.0               # line sensor to the wheel axle, along the robot: CAD
WHEEL_DIAMETER, WHEEL_WIDTH = 40.0, 7.0         # MEASURE the diameter
# Seen from above, everything below the lift plate, x forward and y left: CAD
OUTLINE = [(54.0, 26.5), (20.0, 43.0), (-20.0, 43.0), (-55.0, 29.5),
           (-55.0, -29.5), (-20.0, -43.0), (20.0, -43.0), (54.0, -26.5)]
SENSOR_HEIGHT = 5.0                 # sensors above the board, what Pololu recommends
SENSOR_PITCH = 8.0                  # between neighbouring sensors
CASTER_X = -46.0
SKID_X, SKID_GAP = 44.0, 0.5        # two slippery nubs under the front, this far above the board

# ---------------------------------------------------------------- motors: E-S Motor 12SG-N20VA-100-EN
GEAR_RATIO = 100.0
# MEASURE (firmware/README.md says how). The shop's page says both "12 counts per revolution" and
# "7 PPR", which would be 28. A wrong number here makes every distance wrong.
COUNTS_PER_MOTOR_REV = 12.0
MOTOR_RPM = 150.0                   # at 6 V without a load
MOTOR_STALL, MOTOR_STALL_A, MOTOR_IDLE_A = 1.75, 0.55, 0.04     # kg cm, amps
# The shop gives 26 mm without saying whether that includes the encoder. Similar motors are
# 31 +-1 mm with it, so this leaves room for that: MEASURE
MOTOR_LENGTH = 32.5                 # gearbox face to the back of the encoder, at most
MOTOR_SHAFT = 10.0
MOTOR_SIDE, MOTOR_DEPTH = 12.0, 10.0            # the 12 mm side stands upright
MOTOR_PLUG = 4.0                    # the encoder's connector sticks out this much: MEASURE

# ---------------------------------------------------------------- driving
SPEED = 200.0                       # mm/s between crossings. These motors can't hold 250 with a pod
ACCEL = 600.0                       # mm/s2
TURN_SPEED, TURN_ACCEL = 3.5, 15.0  # rad/s, rad/s2
MAX_POWER = 0.8                     # of the battery's voltage, so that 6 V motors don't get 8

# ---------------------------------------------------------------- line sensor: MEASURE, see firmware/README.md
LINE_WHITE_US = 250.0               # reading above the white board
LINE_BLACK_US = 1800.0              # reading above the tape

# ---------------------------------------------------------------- lift: a square plate with sloped sides, CAD
SERVO_DOWN_US, SERVO_UP_US = 1050, 1950         # MEASURE; an MG90S accepts 1000 to 2000
LIFT_SECONDS = 0.6                  # to raise or lower a pod smoothly
CRANK = 9.0                         # servo shaft to the pin that pushes the plate up
CRANK_SWING = 40.0                  # degrees below and above level
SERVO_STALL = 1.8                   # kg cm at 4.8 V
PLATE_BOTTOM = 43.5                 # underside of the lift plate when it is down
PLATE_TOP_SIDE = 64.0               # flat top: the robot's camera marker
PLATE_RIM = 1.5                     # thickness below the slopes
BEVEL_HEIGHT = 4.5                  # height of the slopes
CAPTURE = 7.0                       # the pod may be this far off and still slides into place
PLATE_GAP = 2.0                     # between the lowered plate and a standing pod
PLATE_PLAY = 0.5                    # the pod's guide is this much wider than the plate, per side

# ---------------------------------------------------------------- pods: square wood legs, four hardboard shelves
POD_SIDE = 120.0
POD_LEG = 6.35                      # 1/4 inch
SHELF = 3.2                         # 1/8 inch hardboard
SHELVES = 4
POD_BUILD_ERROR = 1.5               # built by hand: how far each leg and edge may be off
GUIDE_SIDE = 84.0                   # the printed part under the lowest shelf that centres the pod
POD_HEIGHT = 200.0                  # board to the marker on the roof: MEASURE
POD_MAX = 450.0                     # grams, the most a full pod may weigh

# ---------------------------------------------------------------- power
# Six NiMH cells, in volts: fresh from the charger, most of the time, nearly empty
BATTERY_FULL, BATTERY_USUAL, BATTERY_LOW = 8.7, 7.2, 6.6
BATTERY_DIVIDER = 3.0               # 200k and 100k

# ---------------------------------------------------------------- camera
# Lower than 1.1 m, or with a narrower lens, it can't see everything or the pods hide the robots
CAMERA_HEIGHT = 1100.0              # lens above the board: MEASURE
CAMERA_VIEW = 100.0                 # degrees from corner to corner of a 16:9 picture, at least
MARKER = 40.0                       # black square of a printed marker
