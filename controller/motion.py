"""Motion compiler: node-to-node moves -> what a line-following robot can do.

The planner thinks in nodes ("go from (3,2) to (3,3)"). A robot only knows how to
  1. turn in place by 0, +90, -90 or 180 degrees, then
  2. follow the line until the next intersection, or until the pick-point marker.
To translate, the Mac has to remember which way each robot is facing.

Conventions (the firmware must use the same ones)
  * headings are degrees seen from above: 0 = east, 90 = north, 180 = west, 270 = south
    (north = towards row 0, the top of the board; east = towards the packing station)
  * a positive turn is counter-clockwise, i.e. to the robot's LEFT
"""
from warehouse import fleet as F
from warehouse.layout import PICK

EAST, NORTH, WEST, SOUTH = 0, 90, 180, 270
DOCK_HEADING = NORTH        # place robots on their docks facing into the board

INTERSECTION, MARKER = "intersection", "marker"


def heading_between(a, b):
    """Compass heading when driving from node a to neighbouring node b.
    (In the bay layout the pick point is always entered eastbound and left
    westbound, which is how fleet.axis() already counts those turns.)"""
    (ax, ay), (bx, by) = F.node_xy(a), F.node_xy(b)
    if abs(bx - ax) > 1e-9:
        return EAST if bx > ax else WEST
    return SOUTH if by > ay else NORTH      # rows are numbered from the top down


def relative_turn(old, new):
    """Turn that takes heading `old` to `new`: 0, 90 (left), -90 (right) or 180."""
    d = (new - old) % 360
    return d - 360 if d == 270 else d


def compile_move(heading, a, b):
    """-> (turn, until, new heading) for driving from node a to its neighbour b."""
    new = heading_between(a, b)
    return relative_turn(heading, new), (MARKER if b == PICK else INTERSECTION), new
