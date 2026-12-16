"""Tests for the overhead camera.   Run:  python3 -m unittest tests.test_camera"""
import asyncio
import contextlib
import io
import math
import random
import re
import tempfile
import unittest
from collections import namedtuple
from pathlib import Path

from camera.watch import HOLD_S, TOLERANCE, UNSEEN_S, Expected, Watch, distance
from controller import compare, live, runlog
from controller.clock import SimClock
from controller.desk import Desk, StationPicker
from controller.server import FleetServer
from controller.source import PoissonSource
from controller.virtual import NO_NOISE, MemoryNetwork, Noise, VirtualRobot
from warehouse import config as C, fleet as F
from warehouse.layout import PODS
from warehouse.orders import get_slotting
from warehouse.twin import docks

try:
    import cv2
    from camera import check, markers as M
    from camera.feed import Feed, Scene, VirtualCamera
    from camera.tracker import Tracker, to_board
except ImportError:
    cv2 = None
needs_cv2 = unittest.skipUnless(cv2, "OpenCV isn't installed (requirements-camera.txt)")

Seen = namedtuple("Seen", "robots pods missing trouble", defaults=({}, {}, [], None))
PARKED = {pod: (*node, 90) for pod, node in PODS.items()}


class Watching(unittest.TestCase):
    """Only the rules, with made-up positions."""

    def setUp(self):
        self.events = []
        self.watch = Watch(lambda kind, info: self.events.append(kind))

    def look(self, t, place, want, pods=None):
        self.watch.check(t, Seen({0: place} if place else {}, pods or {}), {0: want})

    def test_robot_on_its_way_is_fine_anywhere_on_the_line(self):
        want = Expected([((1, 5), (1, 4))])
        for i in range(50):
            self.look(i * 0.2, (1.1, 5 - i / 49, 90), want)
        self.assertEqual(self.events, [])

    def test_warns_after_a_moment_and_takes_it_back(self):
        want = Expected([((1, 5), (1, 4))])
        self.look(0, (2, 4.5, 90), want)
        self.look(HOLD_S - 0.1, (2, 4.5, 90), want)
        self.assertEqual(self.events, [])
        self.look(HOLD_S, (2, 4.5, 90), want)
        self.look(5, (2, 4.5, 90), want)
        self.assertEqual((self.events, self.watch.astray), (["astray"], {0: "place"}))
        self.look(6, (1, 4.5, 90), want)
        self.look(6 + HOLD_S, (1, 4.5, 90), want)
        self.assertEqual((self.events, self.watch.astray), (["astray", "on_track"], {}))

    def test_one_odd_picture_is_ignored(self):
        want = Expected([((1, 5), (1, 5))])
        for i in range(40):
            self.look(i * 0.2, (5 if i % 4 == 0 else 1, 5, 90), want)
        self.assertEqual(self.events, [])

    def test_facing_the_wrong_way_counts_only_while_standing(self):
        for heading, expected in ((90, {0: "heading"}), (None, {})):
            self.setUp()
            for t in range(3):
                self.look(t, (1, 5, 270), Expected([((1, 5), (1, 5))], heading))
            self.assertEqual(self.watch.astray, expected)
        self.look(9, (1, 5, 355), Expected([((1, 5), (1, 5))], 10))     # 15 degrees apart, not 345
        self.assertEqual(self.watch.astray, {})

    def test_a_carried_pod_stands_in_for_its_robot(self):
        want = Expected([((4, 4), (4, 4))], pod="B4")
        for t in range(3):
            self.look(t, None, want, {"B4": (2, 2, 0), "A1": (4, 4, 0)})
        self.assertEqual(self.watch.astray, {0: "place"})

    def test_missing_robot(self):
        under_pod, outside = Expected([((1, 1), (1, 1))], hidden=True), Expected([((0, 1), (0, 1))])
        for t in range(20):
            self.look(t, None, under_pod)
        self.assertEqual(self.watch.unseen, set())
        for t in range(20, 27):
            self.look(t, None, outside)
        self.assertGreater(7, UNSEEN_S)
        self.assertEqual((self.watch.unseen, self.events), ({0}, []))
        self.look(27, (0, 1, 90), outside)
        self.assertEqual(self.watch.unseen, set())


class CameraDesk(unittest.TestCase):
    """The whole system in simulated time, filmed from above."""

    def start(self, n_robots=2, noise=NO_NOISE, rate=300, seed=1, station="aisle"):
        self.addCleanup(F.set_station, "aisle")
        self.clock, self.events = SimClock(), []
        picker = StationPicker(self.clock, noise, seed, auto=True)
        self.server = picker.server = FleetServer(
            get_slotting("abc", 1), n_robots, self.clock, picker, station=station,
            on_event=lambda kind, info: self.events.append((kind, info)))
        source = PoissonSource(self.clock, self.server.ctl.add_order, 0, seed)
        self.image = None
        self.desk = Desk(self.server, picker, source, rate, True, camera=lambda: self.image)
        self.net = MemoryNetwork(self.clock, self.server, noise, seed)
        self.robots = [VirtualRobot(r, node, self.clock, self.net.connect, noise, seed)
                       for r, node in enumerate(docks(n_robots))]
        for robot in self.robots:
            self.net.connect(robot)
        self.pushed = {}

    def places(self):
        robots, pods = {}, dict(PARKED)
        for r in self.robots:
            (x, y, heading), (dx, dy) = r.pose(), self.pushed.get(r.rid, (0, 0))
            robots[r.rid] = x + dx, y + dy, heading
            if r.carrying:
                pods[r.carrying] = robots[r.rid]
        return robots, pods

    def film(self, seconds, see=None, every=0.2, late=0.3):
        """See the floor every now and then, `late` seconds after it looked like that."""
        see = see or self.perfect_eyes
        until, old = self.clock.now() + seconds, []
        while self.clock.now() < until:
            tick = self.clock.now() + every
            self.clock.call_later(every, lambda: None)
            while self.clock.now() < tick:
                self.clock.step()
            old.append((self.clock.now(), self.places()))
            while len(old) > 1 and old[1][0] <= self.clock.now() - late:
                old.pop(0)
            self.image = late, see(*old[0][1])
            self.snap = self.desk.snapshot()

    @staticmethod
    def perfect_eyes(robots, pods):
        """What can be seen from above: robots under a pod can't."""
        covered = [r for r, a in robots.items() if any(math.dist(a[:2], b[:2]) < 0.5 for b in pods.values())]
        return Seen({r: p for r, p in robots.items() if r not in covered}, pods)

    def kinds(self, *kinds):
        return [kind for kind, _ in self.events if kind in kinds]

    def test_no_false_alarms(self):
        """Uneven speeds, robots that get stuck, lost connections: none of that is being in the wrong place."""
        for n, station in ((2, "aisle"), (4, "bay")):
            with self.subTest(robots=n):
                self.start(n, Noise(drops_per_hr=30), station=station)
                self.desk.command({"do": "start"})
                self.film(3600)
                self.assertGreater(len(self.kinds("order_done")), 200)
                self.assertGreater(len(self.kinds("offline")), 20)
                self.assertEqual(self.kinds("astray"), [])
                self.assertFalse(any(r["unseen"] for r in self.snap["robots"]))

    def test_pushed_robot_is_found_at_any_moment(self):
        rng = random.Random(1)
        self.start(2)
        self.desk.command({"do": "start"})
        for _ in range(25):
            self.film(rng.uniform(3, 40))
            angle = rng.uniform(0, 2 * math.pi)
            self.pushed = {0: (1.5 * math.cos(angle), 1.5 * math.sin(angle))}
            wrong = 0                   # how many looks in a row it was clearly off its route
            for _ in range(15):
                self.film(0.2)
                (x, y, _), visible = self.places()[0][0], 0 in self.image[1].robots or self.robots[0].carrying
                off = min(distance((x, y), leg) for leg in self.desk._expected(0).legs)
                wrong = wrong + 1 if visible and off > TOLERANCE + 0.1 else 0
                if wrong > 10:          # 2 s: a second's patience, and pictures come late
                    self.assertIsNotNone(self.snap["robots"][0]["astray"])
            self.pushed = {}
            self.film(4)
            self.assertIsNone(self.snap["robots"][0]["astray"])
        self.assertGreater(len(self.kinds("astray")), 15)
        self.assertEqual(self.kinds("astray"), self.kinds("astray")[:len(self.kinds("on_track"))])

    def test_idle_robot_put_down_the_wrong_way_round(self):
        self.start(2)
        self.robots[1].heading = 270
        self.film(3)
        astray = self.snap["robots"][1]["astray"]
        self.assertIn("facing south", astray["why"])
        self.assertEqual(astray["fix"], "put it on column 0, row 5, facing north (top of the board)")
        self.assertIsNone(self.snap["robots"][0]["astray"])

    def test_restarted_robot_put_back_in_the_wrong_place(self):
        self.start(1)
        self.server.ctl.add_order([(next(s for s, p in self.server.ctl.slotting.items() if p == "B4"), 1)])
        self.desk.command({"do": "start"})
        self.film(6)
        self.pushed = {0: (0, -1.5)}
        self.robots[0].restart()
        self.film(4)
        robot = self.snap["robots"][0]
        self.assertIn("restarted", robot["fault"]["why"])
        self.assertIn("the camera sees it at", robot["astray"]["why"])
        self.pushed = {}
        self.robots[0].put_back(self.server.faults[0])
        self.film(3)
        self.assertIsNone(self.snap["robots"][0]["astray"])

    def test_camera_trouble_is_shown_and_stops_the_watching(self):
        self.start(1)
        self.assertEqual(self.desk.snapshot()["camera"], {"trouble": "starting"})
        self.pushed = {0: (2, 0)}
        self.film(3, lambda *_: Seen(trouble="can't see the corner marker top left"))
        self.assertIn("top left", self.snap["camera"]["trouble"])
        self.assertIsNone(self.snap["robots"][0]["astray"])
        self.image = 10, Seen()
        self.assertIn("no new pictures", self.desk.snapshot()["camera"]["trouble"])
        self.desk.camera = None
        self.assertIsNone(self.desk.snapshot()["camera"])

    @needs_cv2
    def test_with_real_pictures(self):
        scene, tracker, n = Scene(noise=5), Tracker(), []

        def see(robots, pods):
            seen = tracker.look(scene.draw(robots, pods))
            self.assertIsNone(seen.trouble)
            n.append(len(seen.robots))
            return seen
        self.start(2)
        self.desk.command({"do": "start"})
        self.film(90, see, every=0.6)
        self.assertEqual(self.kinds("astray"), [])
        self.assertGreater(sum(n), 30)
        self.assertTrue(any(r.carrying or r.log for r in self.robots))


@needs_cv2
class Tracking(unittest.TestCase):
    def test_positions_from_drawn_pictures(self):
        """Robots and raised pods, for several ways to hang the camera."""
        rng = random.Random(2)
        for size, tilt, off in (((1280, 720), (2, -1.5, 3), (.3, -.2)), ((1920, 1080), (4, 3, 180), (-.4, .3)),
                                ((1920, 1080), (-3, 2, -5), (.2, .3))):
            scene, tracker = Scene(size, tilt=tilt, off=off, noise=6), Tracker()
            for i in range(6):
                with self.subTest(size=size, tilt=tilt, i=i):
                    robots = {0: (rng.uniform(0, 2.4), rng.uniform(0, 5), rng.uniform(0, 360)),
                              3: (rng.uniform(3.6, 6), rng.uniform(0, 5), rng.uniform(0, 360))}
                    for real, seen in ((robots, tracker.look(scene.draw(robots, {})).robots),
                                       ({"D2": robots[3]}, tracker.look(scene.draw({}, {"D2": robots[3]})).pods)):
                        self.assertEqual(seen.keys(), real.keys())
                        for name, (x, y, heading) in real.items():
                            self.assertLess(math.dist((x, y), seen[name][:2]) * C.CELL_MM, 4)       # mm
                            self.assertLess(abs((seen[name][2] - heading + 180) % 360 - 180), 4)    # degrees

    def test_robots_in_the_aisles_are_not_hidden_by_pods(self):
        scene, tracker = Scene(), Tracker()
        for col in range(C.GRID_COLS):
            for row in range(C.GRID_ROWS):
                if (col, row) not in PODS.values():
                    seen = tracker.look(scene.draw({0: (col, row, 90)}, PARKED))
                    self.assertIn(0, seen.robots, (col, row))
                    self.assertLess(math.dist((col, row), seen.robots[0][:2]), 0.05)
        self.assertEqual(tracker.cut_off(scene.size), [])

    def test_camera_that_does_not_see_the_whole_grid(self):
        scene, tracker = Scene(off=(0, 0.6), tilt=(0, 0, 0)), Tracker()
        self.assertIsNone(tracker.look(scene.draw({}, {})).trouble)
        self.assertEqual(tracker.cut_off(scene.size), ["top left", "top right"])

    def test_wrong_camera_height_matters_little(self):
        """Measured 10 cm too low: still far below watch.TOLERANCE."""
        seen = Tracker(camera_mm=C.CAMERA_HEIGHT_MM - 100).look(Scene().draw({}, PARKED))
        self.assertEqual(len(seen.pods), len(PODS))
        for pod, (x, y, _) in seen.pods.items():
            self.assertLess(math.dist((x, y), PODS[pod]), 0.1)

    def test_hidden_and_moved_corner_markers(self):
        scene, tracker = Scene(), Tracker()
        found = tracker.find(scene.draw({0: (3, 0, 90)}, {}))
        less = {i: q for i, q in found.items() if i != 40}
        self.assertIn("top left", Tracker().locate(less, scene.size).trouble)
        before = tracker.locate(found, scene.size)
        self.assertEqual((before.missing, before.trouble), ([], None))
        after = tracker.locate(less, scene.size)                    # a hand over one corner
        self.assertEqual((after.robots, after.missing), (before.robots, ["top left"]))
        moved = tracker.locate({i: q + 40 for i, q in less.items()}, scene.size)
        self.assertIn("moved", moved.trouble)
        self.assertEqual(moved.robots, {})
        swapped = {**found, 40: found[41], 41: found[40]}
        self.assertIn("right places", tracker.locate(swapped, scene.size).trouble)

    def test_empty_picture(self):
        seen = Tracker().look(Scene().draw({}, {}) * 0)
        self.assertEqual(len(seen.missing), 4)

    def test_corner_markers_are_clear_of_tape_and_robots(self):
        half = M.CUT_MM / 2 / C.CELL_MM
        for _, (x, y) in M.CORNERS.values():
            for col in range(C.GRID_COLS):
                for row in range(C.GRID_ROWS):
                    gap = max(abs(x - col), abs(y - row)) - half        # from the paper to the node
                    self.assertGreater(gap * C.CELL_MM, 45, (x, y, col, row))


@needs_cv2
class Sheet(unittest.TestCase):
    def test_every_marker_is_printed_at_the_right_size(self):
        """Draw the PDF's rectangles again and look for the markers."""
        pdf, found, scale = M.sheet().decode("ascii"), {}, 8
        for page in re.findall(r"stream\n(.*?)\nendstream", pdf, re.S):
            import numpy as np
            w, h = (round(v * scale) for v in M.PAGE_MM)
            image, gray = np.full((h, w), 255, np.uint8), 0
            for op in page.splitlines():
                if op in ("0 g", "1 g"):
                    gray = 255 * int(op[0])
                elif op.endswith(" re f"):
                    x, y, dx, dy = (float(v) / M.MM * scale for v in op.split()[:4])
                    image[round(h - y - dy):round(h - y), round(x):round(x + dx)] = gray
            for i, quad in Tracker().find(image).items():
                self.assertNotIn(i, found)
                found[i] = np.linalg.norm(quad[1] - quad[0]) / scale
                self.assertLess(abs(quad[0][1] - quad[1][1]), 2)        # upright: front is up
        self.assertEqual(found.keys(), {*M.CORNERS, *M.ROBOTS, *M.POD_IDS})
        for size in found.values():
            self.assertAlmostEqual(size, M.SIZE_MM, delta=0.3)

    def test_pdf_is_well_formed_and_up_to_date(self):
        pdf = M.sheet()
        start = int(pdf.rsplit(b"startxref\n", 1)[1].split()[0])
        self.assertTrue(pdf[start:].startswith(b"xref"))
        for n, at in enumerate(re.findall(rb"(\d{10}) 00000 n", pdf), 1):
            self.assertTrue(pdf[int(at):].startswith(b"%d 0 obj" % n))
        self.assertEqual(pdf, (Path(__file__).parents[1] / "docs/markers.pdf").read_bytes())


@needs_cv2
class Running(unittest.TestCase):
    def test_check_tool(self):
        with tempfile.TemporaryDirectory() as folder:
            picture, out = f"{folder}/board.png", f"{folder}/out/check.jpg"
            scene = Scene()
            cv2.imwrite(picture, scene.draw({0: (1, 5, 90)}, PARKED))
            text = io.StringIO()
            with contextlib.redirect_stdout(text):
                code = check.main(["--picture", picture, "--out", out])
                self.assertEqual(check.main(["--picture", __file__, "--out", out]), 1)
            self.assertEqual(code, 0)
            self.assertIn("corner markers: 4 of 4", text.getvalue())
            self.assertRegex(text.getvalue(), r"robot 0: column (1\.0|0\.9)\d, row (5\.0|4\.9)\d, facing (8|9)\d")
            self.assertEqual(cv2.imread(out).shape[:2], scene.size[::-1])

    def test_feed_survives_a_broken_camera(self):
        class Broken:
            closed = False

            def read(self):
                raise RuntimeError("unplugged")

            def close(self):
                self.closed = True
        camera = Broken()
        feed = Feed(camera)
        while feed.latest is None:
            pass
        self.assertIn("unplugged", feed.latest[1].trouble)
        feed.stop()
        feed.thread.join(5)
        self.assertTrue(camera.closed)

    def test_live_run_with_the_virtual_camera(self):
        """Over TCP with the dashboard: robot 0 is pushed away and comes back."""
        self.addCleanup(F.set_station, "aisle")

        async def both(folder):
            started = asyncio.get_running_loop().create_future()
            run = asyncio.ensure_future(live.run(2, None, 0, noise=NO_NOISE, port=0, web_port=0, log_dir=folder,
                                                 say=lambda line: None, on_ready=started.set_result,
                                                 camera="virtual", push=1))
            desk = (await asyncio.wait_for(started, 10)).desk
            seen = []
            try:
                desk.command({"do": "start"})
                for _ in range(120):
                    await asyncio.sleep(0.1)
                    seen.append(bool(desk.snapshot()["robots"][0]["astray"]))
                    if seen[-1] and desk.snapshot()["camera"]["trouble"] is None:
                        break
                self.assertTrue(seen[-1])
            finally:
                run.cancel()
                await asyncio.gather(run, return_exceptions=True)
        with tempfile.TemporaryDirectory() as folder:
            asyncio.run(both(folder))
            _, events = runlog.read(next(Path(folder).glob("*.jsonl")))
            self.assertIn("astray", [e["kind"] for e in events])


class Stopping(unittest.TestCase):
    def test_robots_leaving_at_the_end_are_not_lost_connections(self):
        with tempfile.TemporaryDirectory() as folder:
            log = runlog.RunLog(folder, robots=1, station="aisle", virtual=True)
            for t, kind in ((1, "online"), (5, "offline"), (6, "online"), (9, "offline")):
                log.write(t, kind, {"robot": 0})
            log.close()
            _, events, seconds = compare.load(log.path)
        self.assertEqual([e["kind"] for e in events], ["online", "offline", "online"])
        self.assertEqual(seconds, 6)


if __name__ == "__main__":
    unittest.main()
