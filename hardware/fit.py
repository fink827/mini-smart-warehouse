"""Does it all fit while driving?

Robots and pods with the shapes from design.py move over the simulated floor: the real
firmware in robots with uneven wheels and motors and noisy sensors, under the real
controller. Every 20 ms this measures how close they get to each other and to the pods' legs.

Pods are built by hand, so every leg and edge is up to POD_BUILD_ERROR off.

It also follows where each pod really stands. A pod is put down wherever the robot stopped,
a few millimetres off, and picked up again by a robot that is a few other millimetres off.
With a flat lift plate those errors add up. The plate's sloped sides push
the pod back to the middle each time; --flat shows what happens without them.

    python3 -m hardware.fit               # 4 robots, 200 orders, 5 sets of robots
    python3 -m hardware.fit --flat"""
import argparse
import math
import random
import sys
import tempfile

from controller.clock import SimClock
from controller.server import FleetServer
from controller.source import PoissonSource
from controller.virtual import MemoryNetwork, Noise, VirtualPicker
from firmware.simulated import STEP, FirmwareRobot, load
from warehouse import fleet as F
from warehouse.layout import PODS
from warehouse.orders import get_slotting
from warehouse.twin import docks
from . import design as D


def place(shape, pose):
    """The shape in board coordinates. pose: x, y in mm (y up) and heading in radians."""
    (points, radius), (x, y, th) = shape, pose
    c, s = math.cos(th), math.sin(th)
    return [(x + c * a - s * b, y + s * a + c * b) for a, b in points], radius


def _to_segment(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = 0 if n == 0 else max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _separated(p, q):
    """Is there a gap between two convex polygons?"""
    for poly in (p, q):
        for i, a in enumerate(poly):
            b = poly[i - 1]
            nx, ny = b[1] - a[1], a[0] - b[0]
            u = [nx * x + ny * y for x, y in p]
            v = [nx * x + ny * y for x, y in q]
            if max(u) < min(v) or max(v) < min(u):
                return True
    return False


def gap(one, two):
    """Smallest distance between two placed shapes; 0 or less if they touch."""
    (p, r), (q, s) = one, two
    if not _separated(p, q):
        return -(r + s)
    near = min(min(_to_segment(a, q[i - 1], q[i]) for a in p for i in range(len(q))),
               min(_to_segment(b, p[i - 1], p[i]) for b in q for i in range(len(p))))
    return near - r - s


def off_by(pod, robot):
    """How far (mm) the plate's top edges are outside the matching square in the pod."""
    h = D.PLATE_TOP_SIDE / 2
    th = robot[2] - pod[2]
    th -= round(th / (math.pi / 2)) * math.pi / 2       # the pod fits in any of four ways
    c, s = math.cos(-pod[2]), math.sin(-pod[2])
    dx, dy = robot[0] - pod[0], robot[1] - pod[1]
    dx, dy = c * dx - s * dy, s * dx + c * dy
    reach = h * (abs(math.cos(th)) + abs(math.sin(th)))
    return max(abs(dx), abs(dy)) + reach - h


POD_RADIUS = (D.POD_SIDE / 2 + D.POD_BUILD_ERROR) * math.sqrt(2)


def built(rng):
    """A pod as built by hand: its outline, and its legs with the middle of each."""
    off = lambda: rng.uniform(-D.POD_BUILD_ERROR, D.POD_BUILD_ERROR)        # noqa: E731
    h = D.POD_SIDE / 2
    x0, x1, y0, y1 = -h + off(), h + off(), -h + off(), h + off()
    legs = []
    for points, radius in D.leg_shapes():
        dx, dy = off(), off()
        points = [(x + dx, y + dy) for x, y in points]
        legs.append(((points, radius), tuple(sum(v) / len(points) for v in zip(*points))))
    return ([(x1, y1), (x0, y1), (x0, y0), (x1, y0)], 0.0), legs


class Floor:
    """Where every pod really is."""

    def __init__(self, robots, centring, rng):
        self.robots, self.centring, self.rng = robots, centring, rng
        self.pods = {p: (F.node_xy(n)[0] * D.CELL, -F.node_xy(n)[1] * D.CELL, 0.0) for p, n in PODS.items()}
        self.home = dict(self.pods)
        self.built = {p: built(rng) for p in PODS}
        self.held = {}                          # robot -> (pod, its pose on the robot)
        self.closest = {}                       # what -> (mm, time, pose of the robot)
        self.offsets = []                       # what the plate had to correct
        self.missed = 0                         # times the pod was too far off for the plate
        self.trips = 0
        self.worst_drift = 0.0

    @staticmethod
    def pose(robot):
        return robot.x * D.CELL, -robot.y * D.CELL, math.radians(robot.heading)

    def note(self, what, one, two, pose, now):
        """Remember the smallest gap. Shapes whose circles are further apart can't beat it."""
        best = self.closest.get(what, (math.inf,))[0]
        (shape, at, r), (other, there, s) = one, two
        if math.dist(at[:2], there[:2]) - r - s < best:
            mm = gap(place(shape, at), place(other, there))
            if mm < best:
                self.closest[what] = mm, now, pose

    def look(self, now):
        poses = [self.pose(r) for r in self.robots]
        for i, (robot, pose) in enumerate(zip(self.robots, poses)):
            if robot.lift > 0.5 and i not in self.held:
                self.lift(i, pose)
            elif robot.lift < 0.5 and i in self.held:
                self.lower(i, pose)
            if i in self.held:
                pod, (dx, dy, dth) = self.held[i]
                c, s = math.cos(pose[2]), math.sin(pose[2])
                self.pods[pod] = pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy, pose[2] + dth
        carried = {pod for pod, _ in self.held.values()}
        for i, pose in enumerate(poses):
            mine = self.held[i][0] if i in self.held else None
            me = D.ROBOT_SHAPE, pose, D.SWEPT_RADIUS
            for j in range(i):
                self.note("robot to robot", me, (D.ROBOT_SHAPE, poses[j], D.SWEPT_RADIUS), pose, now)
            for pod, where in self.pods.items():
                if pod == mine or math.dist(pose[:2], where[:2]) > 190:
                    continue
                if mine:
                    self.note("carried pod to " + ("carried pod" if pod in carried else "standing pod"),
                              (self.built[mine][0], self.pods[mine], POD_RADIUS),
                              (self.built[pod][0], where, POD_RADIUS), pose, now)
                c, s = math.cos(where[2]), math.sin(where[2])
                for leg, (lx, ly) in self.built[pod][1]:
                    # the leg's own middle, for the quick test; the shape is placed with the pod
                    middle = where[0] + c * lx - s * ly, where[1] + s * lx + c * ly
                    if math.dist(pose[:2], middle) - D.SWEPT_RADIUS - D.POD_LEG < self.closest.get(
                            "robot to a pod's legs", (math.inf,))[0]:
                        self.note("robot to a pod's legs", me, (leg, where, 1000), pose, now)

    def lift(self, i, pose):
        pod = min(self.pods, key=lambda p: math.dist(self.pods[p][:2], pose[:2]))
        was = self.pods[pod]
        off = off_by(was, pose)
        self.offsets.append(off)
        quarter = round((was[2] - pose[2]) / (math.pi / 2)) * math.pi / 2
        if self.centring and off <= D.CAPTURE:
            slack = lambda: self.rng.uniform(-D.PLATE_PLAY, D.PLATE_PLAY)      # noqa: E731
            on = slack(), slack(), quarter + slack() / (D.PLATE_SIDE / 2)
        else:
            self.missed += 1
            c, s = math.cos(-pose[2]), math.sin(-pose[2])
            dx, dy = was[0] - pose[0], was[1] - pose[1]
            on = c * dx - s * dy, s * dx + c * dy, was[2] - pose[2]
        self.held[i] = pod, on

    def lower(self, i, pose):
        pod, _ = self.held.pop(i)
        self.trips += 1
        self.worst_drift = max(self.worst_drift, math.dist(self.pods[pod][:2], self.home[pod][:2]))


def run(lib, n_robots=4, n_orders=200, rate=300, seed=1, centring=True, tail=D.TAPE_TAIL):
    lib.floor_tail(tail)
    clock = SimClock()
    noise = Noise(0.25, 0.0, drops_per_hr=6)
    picker = VirtualPicker(clock, noise, seed)
    server = picker.server = FleetServer(get_slotting("abc", seed), n_robots, clock, picker)
    net = MemoryNetwork(clock, server, noise, seed)
    robots = [FirmwareRobot(lib, r, node, clock, net.connect, seed=seed) for r, node in enumerate(docks(n_robots))]
    for robot in robots:
        net.connect(robot)
    source = PoissonSource(clock, server.ctl.add_order, rate, seed, limit=n_orders)
    floor = Floor(robots, centring, random.Random(seed))

    def look():
        floor.look(clock.now())
        clock.call_later(STEP, look)
    look()
    while source.sent < n_orders or not server.ctl.finished():
        clock.step()
        if server.faults or clock.now() > 3600 * n_orders / rate + 1200:
            raise RuntimeError(f"robots got stuck: {server.faults}")
    for robot in robots:
        lib.robot_free(robot.body)
    lib.floor_tail(0)
    return floor


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robots", type=int, default=4)
    ap.add_argument("--orders", type=int, default=200)
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--flat", action="store_true", help="a flat lift plate that doesn't centre the pod")
    a = ap.parse_args(argv)
    closest, offsets, trips, missed, drift = {}, [], 0, 0, 0.0
    with tempfile.TemporaryDirectory() as folder:
        lib = load(folder)
        for seed in range(1, a.seeds + 1):
            f = run(lib, a.robots, a.orders, seed=seed, centring=not a.flat)
            for what, (mm, *_) in f.closest.items():
                closest[what] = min(mm, closest.get(what, math.inf))
            offsets += f.offsets
            trips, missed, drift = trips + f.trips, missed + f.missed, max(drift, f.worst_drift)
    offsets.sort()
    print(f"{trips} pod trips, {a.robots} robots, {'flat' if a.flat else 'centring'} lift plate")
    for what, mm in sorted(closest.items()):
        print(f"  closest {what:28} {mm:6.1f} mm" + ("   TOUCHING" if mm <= 0 else ""))
    print(f"  pod off the plate's middle   half under {offsets[len(offsets) // 2]:.1f}, worst {offsets[-1]:.1f} mm"
          f" (the sloped sides catch {D.CAPTURE:.0f})")
    print(f"  a pod put down at most {drift:.1f} mm from its place")
    return min(closest.values()) <= 0 or (missed and not a.flat)


if __name__ == "__main__":
    sys.exit(main())
