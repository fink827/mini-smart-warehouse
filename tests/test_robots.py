"""Tests for the robot protocol, the server and the virtual robots.

Run:  python3 -m unittest discover tests"""
import asyncio
import json
import random
import unittest

from controller import live, protocol as P
from controller.clock import SimClock
from controller.server import FleetServer
from controller.simulate import run
from controller.virtual import NO_NOISE, MemoryNetwork, Noise, VirtualPicker, VirtualRobot
from warehouse import fleet as F
from warehouse.layout import PODS
from warehouse.orders import get_slotting
from warehouse.twin import docks


class Messages(unittest.TestCase):
    def test_round_trip(self):
        line = P.encode("hello", robot=1, session=None, done=-1, err=None)
        self.assertNotIn("\n", line)
        self.assertEqual(P.decode(line, P.FROM_ROBOT), {"t": "hello", "robot": 1, "session": None, "done": -1, "err": None})

    def test_bad_lines_are_refused(self):
        for line in ("", "hi", "[]", "{}", "7", '{"t":[]}', '{"t":"fly"}', '{"t":"done"}', '{"t":"done","seq":"1"}',
                     '{"t":"done","seq":true}', '{"t":"act","seq":1,"op":"lift"}', '{"t":"hello","robot":0,"done":1}',
                     '{"t":"done","seq":1}' + " " * P.MAX_LINE, "[" * 1000):
            with self.assertRaises(P.ProtocolError, msg=line[:40]):
                P.decode(line, P.FROM_ROBOT)


class Wire:
    """A link that just remembers what the server sent."""

    def __init__(self, server):
        self.server, self.sent, self.is_open = server, [], True
        server.connected(self)

    def send(self, line):
        self.sent.append(json.loads(line))

    def close(self):
        self.is_open = False

    def say(self, kind, **fields):
        self.server.received(self, P.encode(kind, **fields))

    def take(self, kind=None):
        """Everything sent so far (of one kind), and forget it."""
        got, self.sent = self.sent, []
        return [m for m in got if kind is None or m["t"] == kind]


class FloorCase(unittest.TestCase):
    def setUp(self):
        self.addCleanup(F.set_station, "aisle")
        self.clock, self.events = SimClock(), []

    def make_server(self, n_robots=2, **options):
        self.picker = VirtualPicker(self.clock)
        self.slot = get_slotting("abc", 1)
        self.server = self.picker.server = FleetServer(
            self.slot, n_robots, self.clock, self.picker, lambda kind, info: self.events.append((kind, info)),
            **options)
        return self.server

    def make_floor(self, n_robots=2, **options):
        """A server with perfect virtual robots connected to it."""
        self.make_server(n_robots, **options)
        self.net = MemoryNetwork(self.clock, self.server)
        self.robots = [VirtualRobot(r, node, self.clock, self.net.connect) for r, node in enumerate(docks(n_robots))]
        for robot in self.robots:
            self.net.connect(robot)
        self.wait(1)

    def wait(self, seconds):
        until = self.clock.now() + seconds
        self.clock.call_later(seconds, lambda: None)
        while self.clock.now() < until:
            self.clock.step()

    def wait_for(self, condition, limit=600):
        until = self.clock.now() + limit
        while not condition():
            self.assertLess(self.clock.now(), until, "waited too long")
            self.clock.step()

    def item(self, pod):
        return min(s for s, p in self.slot.items() if p == pod)

    def order(self, pod):
        return self.server.ctl.add_order([(self.item(pod), 1)])

    def kinds(self, *wanted):
        return [k for k, _ in self.events if k in wanted]


class Server(FloorCase):
    def test_hello_comes_first_and_only_once(self):
        server = self.make_server()
        early, twice, ghost = Wire(server), Wire(server), Wire(server)
        early.say("done", seq=0)
        twice.say("hello", robot=0, session=None, done=-1, err=None)
        twice.say("hello", robot=0, session=None, done=-1, err=None)
        ghost.say("hello", robot=7, session=None, done=-1, err=None)
        self.assertEqual([w.is_open for w in (early, twice, ghost)], [False] * 3)
        self.assertEqual(server.online, {})

    def test_greeting_then_work_then_go(self):
        server = self.make_server(1)
        self.order("B4")
        wire = Wire(server)
        self.assertEqual(wire.sent, [])
        wire.say("hello", robot=0, session=None, done=-1, err=None)
        kinds = [m["t"] for m in wire.take()]
        self.assertEqual(kinds, ["welcome", "go", "act", "act", "act"])

    def test_moves_say_whether_the_lift_is_up(self):
        server = self.make_server(1, station="aisle")
        wire = Wire(server)
        wire.say("hello", robot=0, session=None, done=-1, err=None)
        self.order("B4")
        moves = []
        while server.ctl.active:
            wire.say("state", battery=7.5, queue=0)
            for act in wire.take("act"):
                if act["op"] == "move":
                    moves.append((act["up"], act["dist"]))
                wire.say("done", seq=act["seq"])
            self.clock.step()
        ups = [up for up, _ in moves]
        self.assertEqual(ups, sorted(ups))          # empty on the way there, then carrying
        self.assertEqual((ups[0], ups[-1]), (0, 1))
        self.assertEqual([d for _, d in moves].count(0.5), 2)   # into and out of the pick point

    def test_wrong_done_drops_the_connection_and_changes_nothing(self):
        server = self.make_server(1)
        wire = Wire(server)
        wire.say("hello", robot=0, session=None, done=-1, err=None)
        self.order("B4")
        todo = list(server.ctl.graph.todo[0])
        wire.say("done", seq=5)
        self.assertFalse(wire.is_open)
        self.assertEqual(server.ctl.graph.todo[0], todo)

    def test_reconnect_catches_up_on_lost_messages(self):
        server = self.make_server(1)
        wire = Wire(server)
        wire.say("hello", robot=0, session=None, done=-1, err=None)
        session = wire.take("welcome")[0]["session"]
        self.order("B4")
        self.assertEqual([m["seq"] for m in wire.take("act")], [0, 1, 2])
        again = Wire(server)                # the robot did #0 and #1, but the Mac never heard
        again.say("hello", robot=0, session=session, done=1, err=None)
        self.assertFalse(wire.is_open)
        self.assertEqual([m["seq"] for m in again.take("act")], [2, 3, 4])

    def test_delayed_greeting_from_an_older_connection_is_ignored(self):
        """Found by a random stress run: a robot reconnects and then restarts, and its two
        greetings arrive in the wrong order."""
        server = self.make_server(1)
        first = Wire(server)
        first.say("hello", robot=0, session=None, done=-1, err=None)
        self.order("B4")
        older, newer = Wire(server), Wire(server)
        newer.say("hello", robot=0, session=None, done=-1, err=None)
        fault = server.faults[0]
        older.say("hello", robot=0, session=server.session, done=0, err=None)
        self.assertEqual((older.is_open, newer.is_open), (False, True))
        self.assertEqual(server.ctl.graph.todo[0][0].seq, fault["seq"])

    def test_silent_robot_goes_offline_and_gets_no_work(self):
        server = self.make_server(1)
        wire = Wire(server)
        wire.say("hello", robot=0, session=None, done=-1, err=None)
        self.wait(P.OFFLINE_S + 1)
        self.assertFalse(wire.is_open)
        self.order("B4")
        self.assertEqual((len(server.ctl.queue), len(server.ctl.active)), (1, 0))

    def test_garbage_never_crashes_the_server(self):
        server = self.make_server(2)
        self.order("B4")
        rng = random.Random(1)
        values = [0, 1, -1, 2, 10 ** 30, 1.5, None, True, "x", [], {}]
        for _ in range(3000):
            wire = Wire(server)
            if rng.random() < 0.7:
                wire.say("hello", robot=rng.choice((0, 1)), session=rng.choice((None, server.session)),
                         done=rng.choice((-1, 0)),
                         err=rng.choice((None, "stuck")))
            for _ in range(rng.randint(1, 4)):
                msg = {"t": rng.choice(list(P.FROM_ROBOT) + ["act", 3])}
                for field in ("robot", "session", "done", "err", "seq", "why", "battery", "queue"):
                    if rng.random() < 0.7:
                        msg[field] = rng.choice(values)
                server.received(wire, json.dumps(msg)[:rng.choice((10, 2000))])
        self.assertLessEqual(len(server.online), 2)


class Trouble(FloorCase):
    def finish(self):
        """Let everything finish, then check nothing was skipped and all is where it should be."""
        self.wait_for(self.server.ctl.finished)
        for robot in self.robots:
            self.assertEqual(robot.node, self.server.ctl.here[robot.rid])

    def start_trip(self, pod="B4", **options):
        """Order something and wait until robot `r` is between two nodes on its way."""
        self.make_floor(**options)
        self.order(pod)
        self.wait_for(lambda: any(r.moving for r in self.robots))
        robot = next(r for r in self.robots if r.moving)
        self.wait_for(lambda: len(robot.log) == 2)
        self.wait(0.5)
        self.assertTrue(robot.moving)
        return robot

    def test_robot_stops_by_itself_without_wifi_and_continues_afterwards(self):
        robot = self.start_trip()
        done_before, action = len(robot.log), robot.queue[0]
        robot.link.cut()
        self.net.connect, reconnect = (lambda r: None), self.net.connect
        robot.connect = self.net.connect            # no Wi-Fi to come back to yet
        cut_at = self.clock.now()
        self.wait_for(lambda: not robot.moving)
        self.assertLessEqual(self.clock.now() - cut_at, P.FAILSAFE_S + 0.01)
        self.wait(60)
        self.assertFalse(robot.moving)
        self.assertNotIn(robot.rid, self.server.online)
        robot.connect = reconnect
        reconnect(robot)
        self.finish()
        self.assertEqual(self.kinds("fault"), [])
        self.assertLess(done_before, len(robot.log))
        self.assertEqual(sum(d.op == "lift" for d in robot.log), 1)     # nothing was done twice
        self.assertLessEqual(action["seq"], robot.done)

    def test_restart_in_the_middle_of_a_trip_needs_a_person(self):
        robot = self.start_trip()
        robot.restart()
        self.wait(30)
        self.assertFalse(robot.moving)
        fault = self.server.faults[robot.rid]
        self.assertEqual((fault["node"], fault["heading"]), (robot.node, robot.heading))
        self.assertIn(f"column {robot.node[0]}, row {robot.node[1]}", fault["fix"])
        self.server.resume(robot.rid)
        self.finish()
        self.assertEqual(sum(d.op == "lift" for d in robot.log), 1)

    def test_restart_while_idle_is_fine(self):
        self.make_floor()
        self.robots[0].restart()
        self.wait(5)
        self.assertEqual((self.server.faults, set(self.server.online)), ({}, {0, 1}))
        self.order("B4")
        self.finish()

    def test_robot_that_loses_the_line_waits_for_help(self):
        robot = self.start_trip()
        robot.jam = "lost the line"
        self.wait_for(lambda: self.server.faults)
        self.wait(30)
        self.assertFalse(robot.moving)
        robot.link.cut()                            # a reconnect must not hide the fault
        self.wait(10)
        self.assertIn(robot.rid, self.server.online)
        self.assertFalse(robot.moving)
        self.server.resume(robot.rid)
        self.finish()

    def test_lost_error_report_still_stops_the_robot(self):
        """Found by a random stress run: the Wi-Fi drops before the error gets out."""
        robot = self.start_trip()
        robot.jam = "lost the line"
        robot.link.send = lambda line: None
        self.wait_for(lambda: robot.err)
        self.assertEqual(self.server.faults, {})
        robot.link.cut()
        self.wait(15)
        self.assertEqual(self.server.faults[robot.rid]["why"], "lost the line")
        self.assertEqual((robot.moving, robot.queue), (False, []))
        self.server.resume(robot.rid)
        self.finish()

    def test_failed_robot_ignores_instructions_until_cleared(self):
        robot = self.start_trip()
        robot.jam = "lost the line"
        self.wait_for(lambda: robot.err)
        for line in (P.encode("act", seq=99, op="lift"), P.encode("go")):
            robot.received(robot.link, line)
        self.assertEqual((robot.moving, robot.queue), (False, []))

    def test_restart_cancels_what_the_robot_was_doing(self):
        robot = self.start_trip()
        finished = len(robot.log)
        robot.restart()
        self.wait(60)
        self.assertEqual(len(robot.log), finished)

    def test_other_robot_works_on_until_it_meets_the_faulty_one(self):
        """With one pick point the faulty robot keeps its turn there, so the other one can fetch
        its pod but then waits for it. Once that's fixed, both trips finish."""
        robot = self.start_trip("A1", station="aisle")
        robot.restart()
        self.order("D4")
        self.wait(120)
        other = self.robots[1 - robot.rid]
        self.assertEqual([d.op for d in other.log].count("lift"), 1)
        self.assertEqual((self.server.ctl.trips, other.moving), ([], False))
        self.server.resume(robot.rid)
        self.finish()
        self.assertEqual([t.robot for t in self.server.ctl.trips], [robot.rid, other.rid])

    def test_several_pick_spots_let_the_other_robot_pass_the_faulty_one(self):
        robot = self.start_trip("A1")
        robot.restart()
        self.order("D4")
        self.wait(120)
        self.assertEqual([t.pod for t in self.server.ctl.trips], ["D4"])
        self.server.resume(robot.rid)
        self.finish()

    def test_pod_waits_for_the_offline_robot_parked_under_it(self):
        self.make_floor()
        self.order("B4")
        self.finish()
        robot = next(r for r in self.robots if r.node == PODS["B4"])
        robot.connect = lambda r: None
        robot.link.cut()
        self.wait(10)
        self.order("B4")
        self.wait(30)
        self.assertEqual(len(self.server.ctl.queue), 1)
        self.net.connect(robot)
        self.finish()

    def test_stop_and_go(self):
        robot = self.start_trip()
        self.server.stop()
        self.wait(0.1)
        self.assertFalse(robot.moving)
        robot.link.cut()                            # reconnecting must not undo the stop
        self.wait(30)
        self.assertFalse(robot.moving)
        self.server.go()
        self.finish()

    def test_restarted_mac_starts_from_scratch(self):
        self.make_floor()
        robot = self.robots[0]
        robot.session, robot.done = 12345, 57       # worked for an earlier run of the program
        robot.link.close()
        robot.closed(robot.link)
        self.wait(5)
        self.assertEqual((robot.session, robot.done), (self.server.session, -1))

    def test_resume_is_refused_when_it_makes_no_sense(self):
        self.make_floor()
        with self.assertRaises(ValueError):
            self.server.resume(0)
        with self.assertRaises(ValueError):
            self.server.picked(0)


class EndToEnd(FloorCase):
    def test_hundreds_of_orders_with_everything_going_wrong(self):
        """Slow robots, stalls, Wi-Fi drop-outs, reboots and lost lines, with a person
        who puts faulty robots back after a while."""
        for n_robots, rate in ((2, 200), (4, 300)):
            with self.subTest(robots=n_robots):
                faults = []

                def trouble(server, robots, clock, rng=random.Random(n_robots)):
                    def strike():
                        robot = rng.choice(robots)
                        if rng.random() < 0.5:
                            robot.restart()
                        else:
                            robot.jam = "lost the line"
                        clock.call_later(rng.uniform(60, 240), strike)

                    def help_out():
                        for rid in list(server.faults):
                            if rid in server.online:
                                fault = server.faults[rid]
                                faults.append(fault["why"])
                                robots[rid].put_back(fault)
                                server.resume(rid)
                        clock.call_later(30, help_out)
                    strike()
                    help_out()
                r = run(n_robots, 200, rate, 1, Noise(0.5, 0.03, (5, 60), (0, 0.5), 60), hook=trouble)
                self.assertEqual((r["collisions"], r["shared_pods"], r["problems"]), (0, 0, []))
                self.assertEqual(sum(o["picked"] is not None for o in r["controller"].orders.values()), 200)
                self.assertEqual(r["report"]["trips"], r["trips"])
                self.assertGreater(r["drops"], 10)
                self.assertEqual(len(set(faults)), 2)       # both kinds really happened

    def test_over_real_sockets(self):
        lines = []
        r = asyncio.run(live.run(2, 4, 3000, speed=10, noise=NO_NOISE, port=0, say=lines.append))
        self.assertEqual((r["orders"], r["collisions"], r["shared_pods"], r["problems"]), (4, 0, 0, []))
        self.assertEqual(r["report"]["trips"], r["trips"])
        self.assertTrue(any("is at packing with pod" in line for line in lines))


if __name__ == "__main__":
    unittest.main()
