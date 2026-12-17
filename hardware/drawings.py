"""Draws the design to scale.

    python3 -m hardware.drawings      # writes docs/robot.svg and docs/board.svg"""
import math
from pathlib import Path

from warehouse.config import DOCKS
from warehouse.layout import PODS
from warehouse.twin import EXTRA_DOCKS
from . import design as D

DOCS = Path(__file__).resolve().parent.parent / "docs"
INK, GRAY, FAINT = "#1f2933", "#66727f", "#c9d1d9"
BLUE, ORANGE, GREEN, TAPE = "#2f6fab", "#c8641b", "#3c7a4e", "#22272e"
FILL = {"motor": "#d9e6f2", "wheel": "#4a5561", "battery": "#f3e2cf", "caster": "#e3e7eb", "line": "#dcebdf",
        "servo": "#e6def0", "ESP32": "#dcebdf", "regulator": "#dcebdf", "driver": "#dcebdf",
        "plugs": "#eef2f5", "rod": "#b9c2cb"}


class View:
    """Draws in mm. x right, y up, origin at (ox, oy) on the page."""

    def __init__(self, page, ox, oy, scale):
        self.page, self.ox, self.oy, self.k = page, ox, oy, scale

    def at(self, x, y):
        return self.ox + x * self.k, self.oy - y * self.k

    def poly(self, points, fill="none", stroke=INK, width=1.2, dash="", opacity=1):
        pts = " ".join("%.1f,%.1f" % self.at(*p) for p in points)
        self.page.append(f'<polygon points="{pts}" fill="{fill}" stroke="{stroke}" stroke-width="{width}" '
                         f'stroke-dasharray="{dash}" fill-opacity="{opacity}" stroke-linejoin="round"/>')

    def rect(self, x, y, r=0.0, **how):
        (x0, x1), (y0, y1) = x, y
        left, top = self.at(x0, y1)
        style = {"fill": "none", "stroke": INK, "stroke-width": 1.2} | {k.replace("_", "-"): v for k, v in how.items()}
        self.page.append(f'<rect x="{left:.1f}" y="{top:.1f}" width="{(x1 - x0) * self.k:.1f}" '
                         f'height="{(y1 - y0) * self.k:.1f}" rx="{r * self.k:.1f}" '
                         + " ".join(f'{k}="{v}"' for k, v in style.items()) + "/>")

    def circle(self, x, y, r, stroke=INK, fill="none", width=1.2, dash=""):
        cx, cy = self.at(x, y)
        self.page.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r * self.k:.1f}" fill="{fill}" stroke="{stroke}" '
                         f'stroke-width="{width}" stroke-dasharray="{dash}"/>')

    def text(self, x, y, words, size=12, color=INK, anchor="middle", dx=0, dy=0, weight="400", turn=0):
        px, py = self.at(x, y)
        px, py = px + dx, py + dy
        spin = f' transform="rotate({turn} {px:.1f} {py:.1f})"' if turn else ""
        self.page.append(f'<text x="{px:.1f}" y="{py:.1f}" font-size="{size}" fill="{color}" text-anchor="{anchor}" '
                         f'font-weight="{weight}"{spin}>{words}</text>')

    def line(self, a, b, color=INK, width=1.0, dash="", arrows=False):
        (x0, y0), (x1, y1) = self.at(*a), self.at(*b)
        ends = ' marker-start="url(#a)" marker-end="url(#a)"' if arrows else ""
        self.page.append(f'<line x1="{x0:.1f}" y1="{y0:.1f}" x2="{x1:.1f}" y2="{y1:.1f}" stroke="{color}" '
                         f'stroke-width="{width}" stroke-dasharray="{dash}"{ends}/>')

    def across(self, x0, x1, y, edge=None, words=None, side=1):
        """A horizontal dimension at height y, with lines from the part's edge at height `edge`."""
        for x in (x0, x1):
            if edge is not None:
                self.line((x, edge), (x, y + side * 1.5), GRAY, 0.7)
        self.line((x0, y), (x1, y), GRAY, 0.9, arrows=True)
        self.text((x0 + x1) / 2, y, words or f"{abs(x1 - x0):g}", 12, dy=-5 if side > 0 else 15)

    def upright(self, y0, y1, x, edge=None, words=None, side=1):
        for y in (y0, y1):
            if edge is not None:
                self.line((edge, y), (x + side * 1.5, y), GRAY, 0.7)
        self.line((x, y0), (x, y1), GRAY, 0.9, arrows=True)
        self.text(x, (y0 + y1) / 2, words or f"{abs(y1 - y0):g}", 12, dx=side * 7, dy=4,
                  anchor="start" if side > 0 else "end")


def svg(page, w, h, label):
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" role="img" aria-label="{label}" '
            'font-family="-apple-system, Helvetica, Arial, sans-serif">\n'
            '<defs><marker id="a" viewBox="0 0 10 10" refX="10" refY="5" markerWidth="7" markerHeight="7" '
            f'orient="auto-start-reverse"><path d="M0 1.8 10 5 0 8.2z" fill="{GRAY}"/></marker></defs>\n'
            f'<rect width="{w}" height="{h}" fill="#fff"/>\n' + "\n".join(page) + "\n</svg>\n")


def color(name):
    return next(c for key, c in FILL.items() if key in name)


def robot():
    page, w, h = [], 1180, 1000
    boxes = D.boxes()
    side = D.PLATE_SIDE / 2

    # ---- from above
    v = View(page, 300, 285, 3.9)
    v.text(0, 0, "Robot from above, lift plate dashed", 15, dy=-245, weight="600")
    v.poly(D.OUTLINE, "#fafbfc")
    for name in ("ball caster", "line sensor", "battery", "left motor", "right motor", "encoder plugs", "left wheel",
                 "right wheel", "ESP32", "motor driver", "5 V regulator", "servo", "left guide rod", "right guide rod"):
        x, y, _ = boxes[name]
        if name == "ball caster":
            continue
        if "rod" in name:
            v.circle(sum(x) / 2, sum(y) / 2, D.ROD_SLEEVE / 2, fill=color(name))
        else:
            v.rect(x, y, 0.8, fill=color(name))
    v.circle(D.CASTER_X, 0, 4.8, GRAY, dash="3 3")
    v.rect((-side, side), (-side, side), D.PLATE_CORNER, stroke=BLUE, stroke_dasharray="7 4", stroke_width=1.5)
    v.text(-30.5, 12, "6 AA cells")
    v.text(-30.5, -14, "caster below", 11, GRAY)
    v.text(0, 20, "motor", 11, turn=-90, dx=4)
    v.text(0, -20, "motor", 11, turn=-90, dx=4)
    v.text(16, -4, "servo", 12)
    v.text(22.6, 23, "driver", 11)
    v.text(42, 2, "5 V", 11)
    v.text(40, -20, "ESP32", 11)
    v.text(0, 39.5, "wheel", 11, "#fff", dy=4)
    v.text(0, -39.5, "wheel", 11, "#fff", dy=4)
    v.line((54, 0), (63, 0), ORANGE, 2, arrows=False)
    v.text(64, 0, "front", 12, ORANGE, "start", dy=4)
    front = D.SENSOR_TO_AXLE
    v.line((front, -18.5), (front, 18.5), GREEN, 1.6, "2 3")
    v.across(0, front, -50, -19, f"{front:g} axle to sensors", -1)
    v.across(-55, 54, 50, 30, "109")
    v.upright(-D.HALF_WIDTH, D.HALF_WIDTH, -64, -20, f"{2 * D.HALF_WIDTH:g}", -1)
    b = D.WHEEL_BASE / 2
    v.upright(-b, b, 61, 20, f"{D.WHEEL_BASE:g}", 1)
    page[-1] = page[-1].replace(f">{D.WHEEL_BASE:g}<", "><")
    v.text(62.5, 25, f"{D.WHEEL_BASE:g} between wheels", 12, anchor="start")

    # ---- from the side, under a pod
    v = View(page, 300, 900, 3.9)
    v.text(0, 0, "From the side, below a standing pod", 15, dy=-375, weight="600")
    p, under, leg = D.POD_SIDE / 2, D.POD_CLEARANCE, D.POD_LEG
    top = 78
    shelf, g = D.SHELF_HEIGHT, D.GUIDE_SIDE / 2
    for s in (1, -1):
        v.poly([(s * p, 0), (s * p, top), (s * (p - leg), top), (s * (p - leg), 0)], "#f7efe2", ORANGE, 1.3)
        v.poly([(s * g, under), (s * g, shelf), (s * (D.PLATE_TOP_SIDE / 2 + D.PLATE_PLAY), shelf),
                (s * (D.PLATE_SIDE / 2 + D.PLATE_PLAY), under)], "#f3cfa6", ORANGE, 1.1)
    v.rect((-p, p), (shelf, shelf + D.SHELF), fill="#e8d2b4", stroke=ORANGE)
    v.text(0, 66, "lowest shelf, with the printed guide below it", 12, ORANGE)
    v.line((-72, 0), (72, 0), INK, 2)
    v.rect((-55, 54), (D.BASE_BOTTOM, D.BASE_TOP), fill="#e9edf1")
    for name in ("ball caster", "line sensor", "battery", "ESP32", "5 V regulator", "motor driver", "servo",
                 "left guide rod", "left motor"):
        x, _, z = boxes[name]
        if name == "ball caster":
            z = (3, z[1])
            v.circle(D.CASTER_X, 4.8, 4.76, fill="#fff")
        v.rect(x, z, 0.8, fill=color(name))
    v.circle(0, D.AXLE_HEIGHT, 20, GRAY, dash="5 4")
    v.rect((D.SKID_X - 3, D.SKID_X + 3), (D.SKID_GAP, D.BASE_BOTTOM), 1, fill="none", stroke=BLUE)
    t, r, z0 = D.PLATE_TOP_SIDE / 2, D.PLATE_SIDE / 2, D.PLATE_BOTTOM
    v.poly([(-r, z0), (-r, z0 + D.PLATE_RIM), (-t, D.ROBOT_HEIGHT), (t, D.ROBOT_HEIGHT), (r, z0 + D.PLATE_RIM), (r, z0)],
           "#cfe0f0", BLUE, 1.4)
    v.circle(0, D.SERVO_AXIS_HEIGHT, D.CRANK, BLUE, dash="2 3")
    v.text(-30.5, 26, "6 AA cells")
    v.text(16, 33.5, "servo")
    v.text(0, 12, "motor", 11, dy=-18)
    v.upright(0, D.ROBOT_HEIGHT, 63, 32, f"{D.ROBOT_HEIGHT:g} robot")
    v.upright(0, under, -63, -50, f"{under:g}", -1)
    v.text(0, 0, f"The plate rises {D.STROKE:.1f} mm: {D.PLATE_GAP:g} to the pod, {D.BEVEL_HEIGHT:g} to seat, "
                 f"{D.POD_RAISE:.0f} off the floor.", 12, GRAY, dy=24)
    v.text(0, 0, f"Blue nubs, {D.SKID_GAP:g} mm above the board, catch uneven loads and sudden stops.", 12, GRAY, dy=41)

    # ---- pod from below
    v = View(page, 880, 285, 3.4)
    v.text(0, 0, "Pod from below, with a robot turning", 15, dy=-245, weight="600")
    v.rect((-p, p), (-p, p), fill="#f7efe2", stroke=ORANGE)
    v.rect((-g, g), (-g, g), D.PLATE_CORNER + 2, fill="#f3cfa6", stroke=ORANGE, stroke_width=1)
    for half, dash in ((r + D.PLATE_PLAY, ""), (t + D.PLATE_PLAY, "")):
        v.rect((-half, half), (-half, half), D.PLATE_CORNER if half > 35 else 2, stroke=ORANGE, stroke_width=1)
    for c in (1, -1):
        for s in (1, -1):
            e = half = t + D.PLATE_PLAY
            v.line((c * e, s * half), (c * (r - 1.3), s * (r - 1.3)), ORANGE, 1)
    for points, _ in D.leg_shapes():
        v.poly(points, ORANGE, ORANGE)
    turned = math.radians(17)
    v.poly([(x * math.cos(turned) - y * math.sin(turned), x * math.sin(turned) + y * math.cos(turned)) for x, y in D.OUTLINE],
           "#d9e6f2", BLUE, 1.3, opacity=0.45)
    v.circle(0, 0, D.SWEPT_RADIUS, BLUE, dash="6 4")
    v.across(-p, p, 66, p, f"{D.POD_SIDE:g}")
    i = D.POD_INNER / 2
    v.across(-i, i, -66, -54, f"{D.POD_INNER:g} between the legs", -1)
    v.text(0, 3, f"printed guide, opening {D.PLATE_SIDE + 2 * D.PLATE_PLAY:g} wide below,", 12)
    v.text(0, -3, f"{D.PLATE_TOP_SIDE + 2 * D.PLATE_PLAY:g} above, {D.BEVEL_HEIGHT:g} deep", 12, dy=6)

    # ---- notes
    notes = [("Sizes that matter most (mm)", None), ("Robot width", f"{2 * D.HALF_WIDTH:g}"),
             ("Between the wheels' middles", f"{D.WHEEL_BASE:g}"), ("Line sensors ahead of the axle", f"{D.SENSOR_TO_AXLE:g}"),
             ("Line sensors above the board", f"{D.SENSOR_HEIGHT:g}"),
             ("Turning circle of the robot, radius", f"{D.SWEPT_RADIUS:.1f}"),
             ("Lift plate: flat top / with slopes", f"{D.PLATE_TOP_SIDE:g} / {D.PLATE_SIDE:g}"),
             ("Servo crank / swing", f"{D.CRANK:g} / ±{D.CRANK_SWING:g}°"),
             ("Pod, outside", f"{D.POD_SIDE:g}"),
             ("Pod leg / shelf thickness", f"{D.POD_LEG:g} / {D.SHELF:g}"),
             ("Pod height", f"{D.POD_HEIGHT:g}")]
    for n, (what, value) in enumerate(notes):
        y = 610 + n * 27
        if value is None:
            page.append(f'<text x="680" y="{y}" font-size="15" font-weight="600" fill="{INK}">{what}</text>')
            continue
        page.append(f'<line x1="680" y1="{y + 8}" x2="1080" y2="{y + 8}" stroke="{FAINT}" stroke-width="0.8"/>')
        page.append(f'<text x="680" y="{y}" font-size="13" fill="{INK}">{what}</text>')
        page.append(f'<text x="1080" y="{y}" font-size="13" text-anchor="end" font-weight="600" fill="{INK}">{value}</text>')
    return svg(page, w, h, "Scale drawing of the robot and the pod with their main dimensions")


def board():
    page, w, h = [], 1180, 980
    k = 0.78
    left, right, above, below = D.margins()
    v = View(page, 100 + left * k, 100 + above * k, k)       # origin: crossing (0, 0); y up, so rows go down
    W, H, t = (D.COLS - 1) * D.CELL, (D.ROWS - 1) * D.CELL, D.TAPE / 2
    v.rect((-left, W + right), (-H - below, above), fill="#fbfbf9", stroke_width=1.6)
    tail = D.TAPE_TAIL
    for c in range(D.COLS):
        v.rect((c * D.CELL - t, c * D.CELL + t), (-H - tail, tail), fill=TAPE, stroke="none")
    for r in range(D.ROWS):
        v.rect((-tail, W + tail), (-r * D.CELL - t, -r * D.CELL + t), fill=TAPE, stroke="none")
    p = D.POD_SIDE / 2
    for name, (c, r) in sorted(PODS.items()):
        x, y = c * D.CELL, -r * D.CELL
        v.rect((x - p, x + p), (y - p, y + p), fill="#f7e3c8", stroke=ORANGE, fill_opacity=0.93)
        v.text(x, y, name, 14, dy=5, weight="600")
    docks = [x for x in list(DOCKS) + [e for e in EXTRA_DOCKS if e not in DOCKS]][:4]
    for n, (c, r) in enumerate(docks):
        v.circle(c * D.CELL, -r * D.CELL, 43, BLUE, "#e6eff8", 1.6)
        v.text(c * D.CELL, -r * D.CELL, f"robot {n}", 12, BLUE, dy=4)
    for r in range(D.ROWS):
        v.circle(W, -r * D.CELL, 26, GREEN, "#e4f0e7", 1.6)
        v.text(W, -r * D.CELL, "pick", 11, GREEN, dy=4)
    m = D.MARKER / 2
    for x in (D.CELL / 2, W - D.CELL / 2):
        for y in (D.CORNER_MARKERS_OUT, -H - D.CORNER_MARKERS_OUT):
            v.rect((x - m - 10, x + m + 10), (y - m - 10, y + m + 10), fill="#fff", stroke=GRAY, stroke_dasharray="4 3")
            v.rect((x - m, x + m), (y - m, y + m), fill=INK, stroke="none")
    v.across(-left, W + right, above + 62, above, f"{D.BOARD[0]:g}")
    for c in range(D.COLS):
        v.text(c * D.CELL, above + 12, f"{left + c * D.CELL:g}", 12, dy=-1)
    for r in range(D.ROWS):
        v.text(-left - 10, -r * D.CELL, f"{above + r * D.CELL:g}", 12, anchor="end", dy=4)
    v.upright(-H - below, above, W + right + 28, W + right, f"{D.BOARD[1]:g}")
    middle = (right + left + W) / 2 - left
    v.text(middle, -H - below, f"Numbers along the edges: middle of each {D.TAPE:g} mm tape line, in mm from the board's "
           f"top left corner. Lines are {D.CELL:g} mm apart.", 13, dy=34)
    v.text(middle, -H - below, f"Tape runs {tail:g} mm past the outer crossings. Black squares: camera markers 40 to 43, "
           f"{D.CORNER_MARKERS_OUT:g} mm outside rows 0 and {D.ROWS - 1}, halfway between two columns.", 13, GRAY, dy=54)
    return svg(page, w, h, "Scale plan of the board: tape lines, pods, robot docks, pick spots and camera markers")


def main():
    for name, draw in (("robot", robot), ("board", board)):
        (DOCS / f"{name}.svg").write_text(draw())
        print(f"wrote docs/{name}.svg")


if __name__ == "__main__":
    main()
