"""The warehouse's settings: layout, timing, demand. Sizes come from hardware/config.py.

Timing values are placeholders. Once a real robot drives, measure them
(stopwatch + the overhead camera) and replace these. That calibration step
is what turns this model into a real digital twin.
"""
from hardware import design as _D

# ---- Floor layout ----
GRID_COLS = _D.COLS    # tape columns, numbered 0..6 left to right
GRID_ROWS = _D.ROWS    # tape rows, numbered 0..5 top to bottom

# Four 2x2 blocks of shelf pods. Key = block letter, value = top-left node.
POD_BLOCKS = {"A": (1, 1), "B": (4, 1), "C": (1, 3), "D": (4, 3)}

# Robot home docks (one per robot), bottom-left of the board
DOCKS = [(1, 5), (0, 5)]

# The packing station's pick point sits on column 6, halfway between rows 2 and 3
PICK_BETWEEN = ((6, 2), (6, 3))

# ---- Robot timing (seconds) — CALIBRATE THESE ----
# What to expect from the firmware at 200 mm/s: controller/calibrate.py measured 0.81, 1.13, 1.6,
# 1.0 and 1.2 seconds on robots with simulated physics. So straight driving has no room to spare
# here, and turns and lifts do.
SECONDS_PER_CELL = 0.8     # one grid cell (16 cm)
TURN_SECONDS = 1.6         # extra time for each 90-degree turn
UTURN_SECONDS = 2.4        # extra time for turning around (only used when every turn is counted)
LIFT_SECONDS = 1.6         # servo raises a pod, and the robot gets up to speed
LOWER_SECONDS = 1.6        # the robot brakes, and the servo lowers a pod
PICK_SECONDS_BASE = 4.0    # picker reaches into the pod
PICK_SECONDS_PER_UNIT = 2.0
# Live controller only (the twins ignore these):
SETUP_SECONDS = 2.0        # part of PICK_SECONDS_BASE the picker can do before the pod arrives
REFILL_SECONDS_PER_UNIT = 1.0   # restocking the station shelf, per item taken from it
REACH_SECONDS_PER_CELL = 0.25   # moving on to a pick spot one cell further along
SHELF_BATCH = 3            # most orders picked from the station shelf in one go

# ---- Overhead camera (millimetres) — change these in hardware/config.py ----
CELL_MM = _D.CELL                       # between two tape lines
CAMERA_HEIGHT_MM = _D.CAMERA_HEIGHT     # camera lens above the board
ROBOT_MARKER_MM = _D.ROBOT_HEIGHT       # top of the robot above the board
POD_MARKER_MM = _D.POD_HEIGHT           # top of a pod above the board, standing on the floor

# ---- Demand ----
SKUS_PER_POD = 3           # bins per pod
ZIPF_S = 1.1               # demand skew: higher = a few items get most orders
LINES_PER_ORDER = {1: 0.50, 2: 0.35, 3: 0.15}   # probability of 1, 2, 3 distinct items
UNITS_PER_LINE = {1: 0.7, 2: 0.3}

# ---- Experiment defaults ----
N_ORDERS = 50
N_ROBOTS = 2
SEEDS = [1, 2, 3, 4, 5]
