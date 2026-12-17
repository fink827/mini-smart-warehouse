"""Tests for the live fleet controller.   Run:  python3 -m unittest discover tests"""
import unittest
from unittest import mock

from controller import adg, motion
from controller.clock import SimClock
from controller.core import Controller
from controller.simulate import Deadlock, run
from controller.source import PoissonSource
from controller.virtual import NO_NOISE, Noise
from warehouse import config as C, fleet as F
from warehouse.layout import PICK, PODS
from warehouse.orders import get_slotting
from warehouse.twin import poisson_orders


class LayoutCase(unittest.TestCase):
    """fleet.py's station layout is global, so put it back after every test."""

    def setUp(self):
        self.addCleanup(F.set_station, "aisle")
        F.set_station("aisle")


class Motion(LayoutCase):
    def test_relative_turns(self):
        for old, new, turn in ((90, 90, 0), (90, 180, 90), (90, 0, -90), (90, 270, 180), (270, 90, 180),
                               (0, 270, -90), (270, 0, 90)):
            self.assertEqual(motion.relative_turn(old, new), turn, (old, new))

    def test_square_lap_is_four_right_turns(self):
        heading, turns = motion.WEST, []
        for a, b in (((3, 3), (3, 2)), ((3, 2), (4, 2)), ((4, 2), (4, 3)), ((4, 3), (3, 3))):
            turn, until, heading = motion.compile_move(heading, a, b)
            turns.append(turn)
            self.assertEqual(until, motion.INTERSECTION)
        self.assertEqual((turns, heading), ([-90] * 4, motion.WEST))

    def test_stops_on_marker_only_at_the_pick_point(self):
        up, down = C.PICK_BETWEEN
        self.assertEqual(motion.compile_move(motion.SOUTH, up, PICK), (0, "marker", motion.SOUTH))
        self.assertEqual(motion.compile_move(motion.SOUTH, PICK, down), (0, "intersection", motion.SOUTH))
        self.assertEqual(motion.compile_move(motion.SOUTH, PICK, up), (180, "intersection", motion.NORTH))

    def test_bay_is_entered_east_and_left_west(self):
        F.set_station("bay")
        for node in C.PICK_BETWEEN:
            self.assertEqual(motion.heading_between(node, PICK), motion.EAST)
            self.assertEqual(motion.heading_between(PICK, node), motion.WEST)

    def test_driving_the_turns_reaches_the_planned_nodes(self):
        """Virtual robots steer only by the turns they're told, so ending up where the
        controller thinks they are means the turns were right."""
        r = run(2, 40, 200, 3, NO_NOISE)
        for robot in r["robots"]:
            self.assertGreater(len(robot.log), 50)
            self.assertEqual(robot.node, r["controller"].here[robot.rid])
            self.assertEqual(robot.heading, r["controller"].graph.heading[robot.rid])


class DependencyGraph(LayoutCase):
    def two_robots_one_crossing(self):
        """Robot 0 drives (3,1)->(3,2)->(3,3); robot 1 crosses (3,2) afterwards."""
        g = adg.Graph()
        g.add_robot(0, (3, 1))
        g.add_robot(1, (2, 2))
        first = g.add_plan(0, [("move", (3, 1), (3, 2), 0, 4, 0, 0), ("move", (3, 2), (3, 3), 4, 8, 0, 0)])
        second = g.add_plan(1, [("wait", (2, 2), (2, 2), 0, 8, 0), ("move", (2, 2), (3, 2), 8, 12, 0, 0),
                                ("move", (3, 2), (4, 2), 12, 16, 0, 0)])
        return g, first, second

    def test_waits_are_not_actions(self):
        _, _, second = self.two_robots_one_crossing()
        self.assertEqual([a.op for a in second], ["move", "move"])

    def test_second_robot_waits_for_the_first_to_leave(self):
        g, first, second = self.two_robots_one_crossing()
        self.assertEqual(second[0].deps, {first[1]})
        self.assertIsNone(g.releasable(1))
        for act in first:
            self.assertIs(g.releasable(0), act)
            g.release(act)
        g.complete(0, first[0].seq)         # robot 0 is ON the crossing
        self.assertIsNone(g.releasable(1))
        g.complete(0, first[1].seq)         # robot 0 has left it
        self.assertIs(g.releasable(1), second[0])

    def test_later_plan_may_go_first_if_planned_earlier_in_time(self):
        """The 'and the reverse' case: the new plan uses the node before an existing one."""
        g = adg.Graph()
        g.add_robot(0, (2, 2))
        g.add_robot(1, (3, 1))
        late = g.add_plan(0, [("wait", (2, 2), (2, 2), 0, 20, 0), ("move", (2, 2), (3, 2), 20, 24, 0, 0)])
        early = g.add_plan(1, [("move", (3, 1), (3, 2), 0, 4, 0, 0), ("move", (3, 2), (3, 3), 4, 8, 0, 0)])
        self.assertEqual(late[0].deps, {early[1]})

    def test_clearance_around_the_pick_point(self):
        g = adg.Graph()
        near, far = C.PICK_BETWEEN
        g.add_robot(0, PICK)
        g.add_robot(1, (6, 1))
        out = g.add_plan(0, [("move", PICK, far, 0, 2, 0, 0), ("move", far, (6, 4), 2, 6, 0, 0)])
        into = g.add_plan(1, [("wait", (6, 1), (6, 1), 0, 6, 0), ("move", (6, 1), near, 6, 10, 0, 0)])
        self.assertIn(out[0], into[0].deps)

    def test_lookahead_limits_what_a_robot_holds(self):
        g = adg.Graph(lookahead=2)
        g.add_robot(0, (0, 0))
        acts = g.add_plan(0, [("move", (c, 0), (c + 1, 0), 4 * c, 4 * c + 4, 0, 0) for c in range(5)])
        for act in acts[:2]:
            self.assertIs(g.releasable(0), act)
            g.release(act)
        self.assertIsNone(g.releasable(0))
        g.complete(0, 0)
        self.assertIs(g.releasable(0), acts[2])

    def test_refuses_plans_before_the_frontier_and_overlapping_plans(self):
        g, first, _ = self.two_robots_one_crossing()
        g.release(first[0])
        with self.assertRaisesRegex(RuntimeError, "frontier"):
            g.add_plan(1, [("move", (4, 2), (4, 1), 0, 4, 0, 0)])
        g.add_robot(2, (3, 0))
        with self.assertRaisesRegex(RuntimeError, "overlap"):
            g.add_plan(2, [("move", (3, 0), (3, 1), 4, 8, 0, 0), ("move", (3, 1), (3, 2), 8, 12, 0, 0)])

    def test_rejects_wrong_done_messages(self):
        g, first, _ = self.two_robots_one_crossing()
        with self.assertRaises(ValueError):
            g.complete(0, 0)                # never released
        g.release(first[0])
        with self.assertRaises(ValueError):
            g.complete(0, 1)                # wrong number
        g.complete(0, 0)
        with self.assertRaises(ValueError):
            g.complete(0, 0)                # reported twice


class Dispatch(LayoutCase):
    def controller(self, n_robots=1, **kw):
        self.clock, self.sent, self.events = SimClock(), [], []
        self.slot = get_slotting("abc", 1)
        return Controller(self.slot, n_robots, self.clock, lambda rid, act: self.sent.append((rid, act)),
                          on_event=lambda kind, info: self.events.append((kind, info)), **kw)

    def items(self, pod):
        return sorted(s for s, p in self.slot.items() if p == pod)

    def drive_until(self, ctl, op):
        """Report everything done, in order, until `op` has been sent but not finished."""
        while True:
            rid, act = self.sent.pop(0)
            if act.op == op:
                return rid, act
            ctl.done(rid, act.seq)

    def test_late_lines_join_until_the_pick_is_finished(self):
        more = []
        ctl = self.controller(more=lambda act, units: more.append((act.rid, units)))
        a, b, c = self.items("B4")
        ctl.add_order([(a, 1)])
        rid, pick = self.drive_until(ctl, "pick")
        self.assertIn(pick.a, F.SPOTS)
        ctl.add_order([(b, 2)])                 # the picker is told, and takes these too
        self.assertEqual((more, pick.units, ctl.queue), ([(rid, 2)], 3, []))
        ctl.done(rid, pick.seq)
        self.assertIsNotNone(ctl.orders[1]["picked"])
        ctl.add_order([(c, 1)])                 # too late: needs its own trip
        self.assertEqual([t.pod for t in ctl.queue], ["B4"])

    def test_trip_that_completes_more_orders_goes_first_but_nobody_waits_forever(self):
        def first(age, **options):
            ctl = self.controller(**options)
            ctl.add_order([(self.items("A1")[0], 1)])       # keeps the only robot busy
            ctl.add_order([(self.items("C1")[0], 1)])
            self.clock.call_later(age, lambda: None)
            self.clock.step()
            for sku in self.items("B4"):
                ctl.add_order([(sku, 1)])
            rid, lower = self.drive_until(ctl, "lower")
            ctl.done(rid, lower.seq)
            return next(iter(ctl.active))
        self.assertEqual(first(1), "B4")
        self.assertEqual(first(1, rule="fifo"), "C1")
        self.assertEqual(first(300), "C1")

    def test_late_lines_join_until_the_pick_starts(self):
        ctl = self.controller(pick_pooling=False)
        a, b, c = self.items("B4")
        ctl.add_order([(a, 1)])
        rid, lift = self.drive_until(ctl, "lift")
        ctl.add_order([(b, 2)])                 # robot already under way: joins
        self.assertEqual(ctl.queue, [])
        ctl.done(rid, lift.seq)
        rid, pick = self.drive_until(ctl, "pick")
        self.assertEqual(pick.units, 3)
        ctl.add_order([(c, 1)])                 # picker has started: needs its own trip
        self.assertEqual([t.pod for t in ctl.queue], ["B4"])
        self.assertEqual(pick.units, 3)
        ctl.done(rid, pick.seq)
        self.assertIsNotNone(ctl.orders[0]["picked"])
        self.assertIsNotNone(ctl.orders[1]["picked"])
        self.assertIsNone(ctl.orders[2]["picked"])

    def test_nothing_is_sent_past_an_unfinished_pick(self):
        ctl = self.controller()
        ctl.add_order([(self.items("B4")[0], 1)])
        rid, pick = self.drive_until(ctl, "pick")
        self.assertEqual(self.sent, [])
        ctl.done(rid, pick.seq)
        self.assertEqual(self.sent[0][1].op, "move")

    def test_one_robot_per_pod_even_with_a_free_robot(self):
        ctl = self.controller(2, late_pooling=False)
        a, b, _ = self.items("B4")
        ctl.add_order([(a, 1)])
        ctl.add_order([(b, 1)])
        self.assertEqual((len(ctl.active), len(ctl.queue), len(ctl.idle)), (1, 1, 1))

    def test_robot_parked_under_the_pod_gets_the_trip(self):
        ctl = self.controller(2)
        sku = self.items("C1")[0]
        ctl.add_order([(sku, 1)])
        first = self.sent[0][0]
        rid, lower = self.drive_until(ctl, "lower")
        ctl.done(rid, lower.seq)
        self.assertEqual(ctl.here[first], PODS["C1"])
        ctl.add_order([(sku, 1)])
        self.assertEqual((self.sent[0][0], self.sent[0][1].op), (first, "lift"))

    def test_order_across_pods_is_done_after_its_last_pick(self):
        ctl = self.controller()
        ctl.add_order([(self.items("B4")[0], 1), (self.items("A1")[0], 1)])
        rid, pick = self.drive_until(ctl, "pick")
        ctl.done(rid, pick.seq)
        self.assertIsNone(ctl.orders[0]["picked"])
        rid, pick = self.drive_until(ctl, "pick")
        ctl.done(rid, pick.seq)
        self.assertIsNotNone(ctl.orders[0]["picked"])

    def test_bad_orders_are_refused(self):
        ctl = self.controller()
        for lines in ([], [("S99", 1)], [("S01", 0)], [("S01", 1.5)], [("S01", 1), ("S02", -1)]):
            with self.assertRaises(ValueError):
                ctl.add_order(lines)
        self.assertEqual((ctl.orders, ctl.queue, self.sent), ({}, [], []))

    def test_retries_when_no_route_is_found(self):
        ctl = self.controller()
        with mock.patch.object(F, "plan", return_value=None):
            ctl.add_order([("S01", 1)])
        self.assertEqual((ctl.plan_failures, self.sent), (1, []))
        self.assertTrue(self.clock.step())      # the retry
        self.assertTrue(self.sent)


class Source(unittest.TestCase):
    def test_same_orders_and_times_as_the_twin(self):
        clock, got = SimClock(), []
        PoissonSource(clock, lambda lines: got.append((clock.now(), lines)), 150, seed=4, limit=100)
        while clock.step():
            pass
        want = poisson_orders(150, 4 * 3600, 4)[:100]
        self.assertEqual([x for _, x in got], [x for _, x in want])
        for (a, _), (b, _) in zip(got, want):
            self.assertAlmostEqual(a, b)

    def test_rate_can_be_changed_and_switched_off(self):
        clock, got = SimClock(), []
        source = PoissonSource(clock, got.append, 100, seed=1)
        source.set_rate(0)
        while clock.step():
            pass
        self.assertEqual(got, [])
        source.set_rate(50)
        clock.step()
        self.assertEqual(len(got), 1)


class EndToEnd(LayoutCase):
    ROUGH = Noise(spread=0.8, stall_chance=0.05, stall_s=(5, 120), delay_s=(0, 0.8), drops_per_hr=40)

    def assert_clean(self, r, n_orders):
        self.assertEqual(sum(o["picked"] is not None for o in r["controller"].orders.values()), n_orders)
        self.assertEqual((r["collisions"], r["shared_pods"], r["problems"]), (0, 0, []))
        self.assertEqual(r["report"]["trips"], r["trips"])
        self.assertEqual(r["plan_failures"], 0)

    def test_hundreds_of_orders_without_collisions_or_deadlocks(self):
        for robots, rate in ((2, 200), (4, 300)):
            for noise in (Noise(), self.ROUGH):
                with self.subTest(robots=robots, spread=noise.spread):
                    self.assert_clean(run(robots, 200, rate, 1, noise), 200)

    def test_bay_station(self):
        self.assert_clean(run(4, 150, 300, 2, self.ROUGH, station="bay"), 150)

    def test_checker_notices_when_dependencies_are_ignored(self):
        """Same noise without the graph's protection must crash, or the tests above prove nothing."""
        real = adg.Graph.releasable

        def reckless(graph, rid):
            for act in graph.todo[rid]:
                act.deps.clear()
            return real(graph, rid)
        with mock.patch.object(adg.Graph, "releasable", reckless):
            for station in ("column", "aisle"):
                r = run(4, 200, 420, 1, station=station)
                self.assertGreater(r["report"]["node_conflicts"], 0)
        self.assertGreater(r["report"]["clearance_conflicts"], 0)

    def test_two_pods_never_turn_side_by_side(self):
        from controller.simulate import Executed
        from warehouse.validate import check

        def side_by_side(**options):
            r = run(4, 200, 300, 1, self.ROUGH, **options)
            driven = Executed(r["robots"], r["picker"], "column", r["server"].clock.now(), turns_apart=True)
            return check(driven, exact_timing=False)["turn_conflicts"]
        self.assertEqual(side_by_side(), 0)
        self.assertGreater(side_by_side(turns_apart=False), 0)      # or the line above proves nothing

    def test_planner_waits_for_the_pod_next_door_to_turn(self):
        def plan(rid, start, apart, loaded=True):
            c, r = start
            legs = [F.Leg(start, False, 1, "lift")] if loaded else []
            return F.plan(res, rid, start, 0, legs + [F.Leg((c, 5), loaded, 1, "stop")], heading=F.EAST, apart=apart)

        def turn(steps):
            return next((s[3], s[3] + s[6]) for s in steps if s[0] == "move" and s[6])
        res = F.Reservations()
        F.book_plan(res, 0, plan(0, (2, 4), True), True)            # a pod turns at (2, 4) ...
        self.assertEqual(turn(plan(1, (3, 4), False)), turn(plan(0, (2, 4), False)))
        self.assertGreaterEqual(turn(plan(1, (3, 4), True))[0], 1 + F.TURN)    # ... so the one next to it waits
        self.assertEqual(turn(plan(1, (3, 4), True, loaded=False))[0], 0)      # without a pod there is room
        self.assertEqual(turn(plan(1, (4, 4), True))[0], 1)         # and so there is two crossings away

    def test_pods_wait_next_to_the_one_being_picked(self):
        """The reason for several pick spots: the next pod is already there. One picker all the same."""
        r = run(4, 200, 420, 1, self.ROUGH)
        self.assert_clean(r, 200)
        picks = sorted((d for d in r["picker"].log if d.op == "pick"), key=lambda d: d.start)
        self.assertGreater(len({d.a for d in picks}), 2)
        self.assertLessEqual({d.a for d in picks}, set(F.LAYOUTS["column"]))
        for a, b in zip(picks, picks[1:]):
            self.assertLessEqual(a.end, b.start)
        waited = 0
        for robot in r["robots"]:
            for pick in (d for d in picks if d.robot == robot.rid):
                here = max(d.end for d in robot.log if d.end <= pick.start + 1e-9)
                waited += any(other.start < here < other.end for other in picks)
        self.assertGreater(waited, 20)

    def test_a_real_deadlock_is_reported(self):
        with mock.patch.object(adg.Graph, "releasable", lambda graph, rid: None):
            with self.assertRaises(Deadlock):
                run(2, 20, 200, 1)

    def test_lookahead_keeps_a_lone_robot_rolling(self):
        """With 1 robot nothing is in the way, so it should never pause between moves."""
        def pauses(lookahead):
            log = run(1, 30, 60, 1, Noise(0.25, 0, drops_per_hr=0), lookahead=lookahead,
                      station="aisle")["robots"][0].log
            return sum(a.op == b.op == "move" and a.b != PICK and b.start - a.end > 1e-6
                       for a, b in zip(log, log[1:]))
        self.assertGreater(pauses(1), 0)
        self.assertEqual(pauses(3), 0)


if __name__ == "__main__":
    unittest.main()
