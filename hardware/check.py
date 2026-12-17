"""Checks the design by calculation: does everything fit, and is it strong enough?

    python3 -m hardware.check

Estimates (friction, printed weight, pod weight) are marked. fit.py checks the driving."""
import math
import sys

from warehouse import config as C
from . import design as D, parts as P

G = 9.81
POD_EMPTY, POD_ITEMS = 250.0, 150.0     # grams, estimates: keep a full pod under POD_MAX
POD_MAX = 500.0
SPEED, ACCEL, TURN_ACCEL = 0.25, 0.6, 15.0      # firmware/robot/src/config.h, in metres
MOTOR_RPM, MOTOR_STALL, MOTOR_STALL_A, MOTOR_IDLE_A = 310.0, 1.7, 1.6, 0.10     # at 6 V; kg cm
SERVO_STALL = 2.1                       # kg cm at 4.8 V
UNEVEN = 15.0                           # mm: how far off-centre a pod's load may be
COAST = 0.06                            # seconds in which a robot without power stops (estimate)
FULL_BATTERY = 8.7                      # volts, fresh from the charger
ROLLING = 0.03                          # estimate: rolling resistance
CELLS_MAH = 1900.0


def overlap(one, two):
    return min(min(a[1], b[1]) - max(a[0], b[0]) for a, b in zip(one, two))


def inside_outline(box):
    """How far the box is inside the robot's outline, seen from above."""
    worst = math.inf
    for i, a in enumerate(D.OUTLINE):
        b = D.OUTLINE[i - 1]                    # the outline runs counter-clockwise from b to a
        n = math.dist(a, b)
        for x in box[0]:
            for y in box[1]:
                worst = min(worst, ((a[0] - b[0]) * (y - b[1]) - (a[1] - b[1]) * (x - b[0])) / n)
    return worst


def balance(pod, ahead=0.0):
    """Centre of mass with this pod, whose own is `ahead` mm in front of the axle:
    (mm ahead of the axle, mm above the board, grams)."""
    robot = P.robot_grams()
    x = sum(p.grams * p.count * p.x for p in P.PARTS) / (robot + pod) + pod * ahead / (robot + pod)
    pod_z = D.POD_CLEARANCE + D.POD_RAISE + 0.5 * (D.POD_HEIGHT - D.POD_CLEARANCE)
    return x, (robot * 27 + pod * pod_z) / (robot + pod), robot + pod


def checks():
    """Yields (what, value, limit, unit, ok, note)."""
    def at_least(what, value, limit, unit, note=""):
        return what, value, limit, unit, value >= limit - 1e-9, note

    def at_most(what, value, limit, unit, note=""):
        return what, value, limit, unit, value <= limit + 1e-9, note

    boxes = D.boxes()
    names = list(boxes)
    worst = max((overlap(boxes[a], boxes[b]), a, b) for i, a in enumerate(names) for b in names[:i])
    yield at_most("parts don't overlap", worst[0], 0, "mm", f"closest pair: {worst[1]} and {worst[2]}")
    tight = min((inside_outline(b), n) for n, b in boxes.items())
    yield at_least("parts inside the outline", tight[0], 0, "mm", tight[1])
    top = max((b[2][1], n) for n, b in boxes.items() if "guide" not in n and "crank" not in n)
    yield at_least("free height under the lift plate", D.PLATE_BOTTOM - top[0], 1, "mm", f"above the {top[1]}")
    yield at_most("robot width", 2 * D.HALF_WIDTH, 90, "mm")
    yield at_least("pod legs, each side", (D.POD_INNER - 2 * D.HALF_WIDTH) / 2, 6, "mm", "driving straight")
    leg = (D.POD_INNER / 2) * math.sqrt(2) + D.LEG_CHAMFER / math.sqrt(2)
    yield at_least("pod legs, turning under it", leg - D.SWEPT_RADIUS, 8, "mm", "before any driving error")
    pod_r = (D.POD_SIDE / 2 - D.POD_CORNER) * math.sqrt(2) + D.POD_CORNER
    yield at_least("two pods turning side by side", D.CELL - 2 * pod_r, 8, "mm", "before any driving error")
    yield at_least("pod feet off the floor", D.POD_RAISE, 4, "mm")

    mx, my = D.margins()
    yield at_least("board beyond the outer rows", my, abs(D.CASTER_X) + 8, "mm", "the caster must stay on it")
    yield at_least("board beyond the tape ends", min(mx, my) - D.TAPE_TAIL, 5, "mm")
    half_marker = 30
    yield at_least("room for the camera's corner markers", mx - D.CELL / 2 - half_marker, 5, "mm")
    yield at_least("robot marker fits on the lift plate", D.PLATE_TOP_SIDE, 60, "mm")

    x, z, m = balance(POD_MAX)
    yield at_least("braking without tipping forwards", -x * G / z, ACCEL * 0.7, "m/s2",
                   "with the load in the pod's middle")
    tilted, high, _ = balance(POD_MAX, UNEVEN)
    sudden = SPEED / COAST
    yield at_most("sudden stop, uneven pod", tilted + high * sudden / G, D.SKID_X, "mm",
                  f"load {UNEVEN:.0f} mm forward: the front nubs must catch it")
    on_wheels = 1 - max(tilted / D.SKID_X, -balance(POD_MAX, -UNEVEN)[0] / -D.CASTER_X)
    yield at_least("weight on the wheels, uneven pod", 100 * on_wheels, 50, "%", "the rest is on the caster or nubs")
    grip = 0.5 * on_wheels * G      # estimate: rubber on a painted board
    yield at_least("grip", grip, 2 * ACCEL, "m/s2", "friction 0.5 is an estimate")
    push = m / 1000 * (ACCEL + ROLLING * G)
    torque = push / 2 * D.WHEEL_DIAMETER / 2000 / (G / 100)
    yield at_most("motor torque, speeding up", torque, MOTOR_STALL / 4, "kg cm", "Pololu: at most a quarter of stall")
    inertia = (POD_MAX * 2 * D.POD_SIDE ** 2 + P.robot_grams() * (109 ** 2 + 86 ** 2)) / 12 * 1e-9
    spin = inertia * TURN_ACCEL / (D.WHEEL_BASE / 1000) * D.WHEEL_DIAMETER / 2000 / (G / 100)
    yield at_most("motor torque, turning", spin + torque * ROLLING * G / (ACCEL + ROLLING * G), MOTOR_STALL / 4, "kg cm")
    rpm = SPEED * 1000 / (math.pi * D.WHEEL_DIAMETER) * 60
    yield at_most("motor speed", rpm, 0.8 * MOTOR_RPM * 0.8, "rpm", "80% power, slowest motor Pololu allows")
    lift = (POD_MAX + 25) / 1000 * D.CRANK / 10 * 1.3
    yield at_most("servo torque", lift, SERVO_STALL / 3, "kg cm", f"pod of {POD_MAX:.0f} g, 30% friction (estimate)")
    slope = math.degrees(math.atan(D.BEVEL_HEIGHT / D.CAPTURE))
    yield at_least("slope of the plate's sides", slope, 25, "degrees", "a pod slides from about 20 (estimate)")

    motor_a = MOTOR_IDLE_A + torque / MOTOR_STALL * (MOTOR_STALL_A - MOTOR_IDLE_A)
    amps = 2 * motor_a + 0.35                   # estimate: electronics, sensor and servo, at the battery
    yield at_least("battery life, driving nonstop", 0.8 * CELLS_MAH / 1000 / amps, 2, "hours",
                   f"about {amps:.1f} A (estimate)")
    yield at_least("motor driver, driving", 1.0, motor_a, "A", "continuous rating per motor")
    yield at_least("motor driver, blocked wheel", 3.0, MOTOR_STALL_A * 0.8 * FULL_BATTERY / 6, "A",
                   "peak rating; the firmware cuts the motors after a second")
    high = D.BOARD[0] / 2 / (C.CAMERA_HEIGHT_MM - D.POD_HEIGHT)
    yield at_most("camera's view, the long way", 2 * math.degrees(math.atan(high)), 65, "degrees",
                  "must see the pods' tops at the board's edge")


def main():
    rows = list(checks())
    for what, value, limit, unit, ok, note in rows:
        print(f"{'ok  ' if ok else 'FAIL'}  {what:38} {value:7.2f}  (limit {limit:.2f}) {unit}" + (f"   {note}" if note else ""))
    print(f"\nRobot {P.robot_grams():.0f} g, {2 * D.HALF_WIDTH:.0f} mm wide, {D.ROBOT_HEIGHT:.1f} mm high; "
          f"${P.robot_price():.0f} plus batteries, small parts and plastic")
    return not all(r[4] for r in rows)


if __name__ == "__main__":
    sys.exit(main())
