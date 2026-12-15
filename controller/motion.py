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
from warehouse.fleet import (DOCK_HEADING, EAST, NORTH, SOUTH, WEST,  # noqa: F401 (for the others)
                             heading_between, relative_turn)
from warehouse.layout import PICK

INTERSECTION, MARKER = "intersection", "marker"


def compile_move(heading, a, b):
    """-> (turn, until, new heading) for driving from node a to its neighbour b."""
    new = heading_between(a, b)
    return relative_turn(heading, new), (MARKER if b == PICK else INTERSECTION), new
