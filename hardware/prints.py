"""Printable test pieces, made from the numbers in design.py.

    python3 -m hardware.prints      # writes hardware/prints/*.stl

lift-plate.stl    the robot's lift plate, without its servo slot and guide sleeves
pod-guide.stl     glued under a pod's lowest shelf: the plate's slopes push it, and the pod, to the middle
motor-cradle.stl  holds both motors end to end; a zip tie on each side keeps them in. Don't print it before
                  measuring the motors: their length with the encoder isn't known yet"""
import math
import struct
from pathlib import Path

from . import design as D

OUT = Path(__file__).resolve().parent / "prints"
ARC = 8                     # pieces per rounded corner
PLAY = 0.2                  # extra room around a motor, for printing
BITE = 0.5                  # parts of one piece reach this far into each other


def ring(side, radius, z):
    """A rounded square, counter-clockwise from above. Always the same number of points."""
    h = side / 2 - radius
    return [(sx * h + radius * math.cos(a), sy * h + radius * math.sin(a), z)
            for n, (sx, sy) in enumerate(((1, 1), (-1, 1), (-1, -1), (1, -1)))
            for a in [(n + i / ARC) * math.pi / 2 for i in range(ARC + 1)]]


def skin(rings):
    """A closed solid through these outlines: caps on the first and last, walls between."""
    out, n = [], len(rings[0])
    for a, b in zip(rings, rings[1:]):
        for i in range(n):
            j = (i + 1) % n
            out += [(a[i], a[j], b[j]), (a[i], b[j], b[i])]
    first, last = rings[0], rings[-1]
    for i in range(1, n - 1):
        out += [(first[0], first[i + 1], first[i]), (last[0], last[i], last[i + 1])]
    return out


def frame(rings):
    """A closed solid with a hole: walls from each outline to the next, and from the last to the first."""
    out, n = [], len(rings[0])
    for a, b in zip(rings, rings[1:] + rings[:1]):
        for i in range(n):
            j = (i + 1) % n
            out += [(a[i], a[j], b[j]), (a[i], b[j], b[i])]
    return out


def prism(points, z0, z1):
    if sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(points, points[1:] + points[:1])) < 0:
        points = points[::-1]
    return skin([[(x, y, z) for x, y in points] for z in (z0, z1)])


def box(x, y, z):
    return prism([(x[0], y[0]), (x[1], y[0]), (x[1], y[1]), (x[0], y[1])], *z)


def lift_plate():
    return [skin([ring(D.PLATE_SIDE, D.PLATE_CORNER, 0), ring(D.PLATE_SIDE, D.PLATE_CORNER, D.PLATE_RIM),
                  ring(D.PLATE_TOP_SIDE, 2, D.PLATE_RIM + D.BEVEL_HEIGHT)])]


def pod_guide():
    """Upside down: the side that gets glued to the shelf lies on the printer."""
    play, high = 2 * D.PLATE_PLAY, D.BEVEL_HEIGHT
    return [frame([ring(D.GUIDE_SIDE, D.PLATE_CORNER + 2, 0), ring(D.GUIDE_SIDE, D.PLATE_CORNER + 2, high),
                   ring(D.PLATE_SIDE + play, D.PLATE_CORNER, high), ring(D.PLATE_TOP_SIDE + play, 2, 0)])]


def motor_cradle():
    """x forward, y left. z = 0 is the bottom of the robot's base plate."""
    floor = D.AXLE_HEIGHT - D.MOTOR_SIDE / 2 - D.BASE_BOTTOM - PLAY / 2
    top = floor + D.MOTOR_SIDE
    half = D.MOTOR_DEPTH / 2 + PLAY / 2
    back, front = D.BATTERY_FRONT, D.ROD_X - D.ROD_SLEEVE / 2 - 0.1
    end = D.MOTOR_GAP / 2 + D.MOTOR_LENGTH + PLAY / 2
    encoder = 9.5               # the encoders are 13.6 mm tall and their plugs stick out to the front
    parts = [box((back, front), (-end - 2, end + 2), (0, floor - 1)),
             box((back, -half), (-end - 2, end + 2), (BITE, top))]
    for s in (1, -1):
        def side(a, b):
            return tuple(sorted((s * a, s * b)))
        parts += [box((back + BITE, front), side(encoder, end + 2), (BITE, floor)),
                  box((half, half + 2.4), side(encoder, D.ROD_Y - D.ROD_SLEEVE / 2 - 0.5), (0, top)),
                  # end walls with a slot that the shaft's collar drops into
                  box((back + BITE / 2, -2.4), side(end, end + 2), (2 * BITE, top)),
                  box((2.4, front), side(end, end + 2), (2 * BITE, top))]
    return parts


PIECES = {"lift-plate": lift_plate, "pod-guide": pod_guide, "motor-cradle": motor_cradle}


def stl(solids):
    faces = [f for solid in solids for f in solid]
    out = [b"Mini Smart Warehouse".ljust(80), struct.pack("<I", len(faces))]
    for f in faces:
        out.append(struct.pack("<12fH", 0, 0, 0, *(v for p in f for v in p), 0))
    return b"".join(out)


def main():
    OUT.mkdir(exist_ok=True)
    for name, make in PIECES.items():
        (OUT / f"{name}.stl").write_bytes(stl(make()))
        print(f"wrote hardware/prints/{name}.stl")


if __name__ == "__main__":
    main()
