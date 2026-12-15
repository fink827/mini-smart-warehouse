"""Drive the controller with simulated robots that are late, uneven and sometimes stuck.

    python3 -m controller.simulate                         # 2 robots, 300 orders
    python3 -m controller.simulate --robots 4 --rate 300 --station bay

Every robot keeps its own log of what it really did and when. That log, not the
controller's opinion, is what goes through warehouse/validate.py afterwards.
"""
import argparse
import random
import statistics

from warehouse import config as C, fleet as F
from warehouse.orders import get_slotting
from warehouse.validate import check
from .clock import SimClock
from .core import Controller
from .source import PoissonSource


class Deadlock(RuntimeError):
    pass


class Noise:
    """How far the simulated robots stray from config.py's timings."""

    def __init__(self, spread=0.25, stall_chance=0.01, stall_s=(5, 30), delay_s=(0.005, 0.15)):
        self.spread = spread                # std. dev. of the log of each duration
        self.stall_chance = stall_chance    # chance per action that the robot gets stuck for a while
        self.stall_s = stall_s
        self.delay_s = delay_s              # network delay of each message


NO_NOISE = Noise(0, 0, (0, 0), (0, 0))


class SimRobot:
    def __init__(self, rid, clock, report, noise, seed, planned_turns=False):
        self.rid, self.clock, self.report, self.noise = rid, clock, report, noise
        self.planned_turns = planned_turns  # True: charge turns as fleet.py does, not as really driven
        self.rng = random.Random(f"{seed}/{rid}")
        self.queue, self.busy = [], False
        self.log = []                       # (action, real start, real end)
        self._arrives = [0.0, 0.0]          # messages in each direction stay in order, as on TCP

    def _deliver(self, direction, fn, *args):
        at = max(self.clock.now() + self.rng.uniform(*self.noise.delay_s), self._arrives[direction])
        self._arrives[direction] = at
        self.clock.call_later(at - self.clock.now(), fn, *args)

    def send(self, act):
        self._deliver(0, self._receive, act)

    def _receive(self, act):
        self.queue.append(act)
        if not self.busy:
            self._next()

    def _seconds(self, act):
        if act.op == "move":
            travel = F.edge_ticks(act.a, act.b) * F.TICK
            if self.planned_turns:
                s = (act.te - act.ts) * F.TICK
            else:
                s = travel + abs(act.turn) / 90 * C.TURN_SECONDS
        elif act.op == "pick":
            s = C.PICK_SECONDS_BASE + C.PICK_SECONDS_PER_UNIT * act.units
        else:
            s = C.LIFT_SECONDS if act.op == "lift" else C.LOWER_SECONDS
        if self.noise.spread:
            s *= self.rng.lognormvariate(0, self.noise.spread)
        if self.rng.random() < self.noise.stall_chance:
            s += self.rng.uniform(*self.noise.stall_s)
        return s

    def _next(self):
        self.busy = bool(self.queue)
        if self.busy:
            act = self.queue.pop(0)
            self.clock.call_later(self._seconds(act), self._finish, act, self.clock.now())

    def _finish(self, act, start):
        self.log.append((act, start, self.clock.now()))
        self._deliver(1, self.report, self.rid, act.seq)
        self._next()


class Executed:
    """What the robots really did, in the form validate.check() reads: each trip's
    actions as steps in (fractional) ticks, with a wait wherever a robot stood still.
    A move is counted as occupying both its nodes from start to finish."""

    def __init__(self, robots, station, end_s):
        self.n_robots, self.station = len(robots), station
        self.env = type("Env", (), {"now": end_s})
        self.plans = {}
        for r in robots:
            trips, current = [], None
            for act, start, end in r.log:
                ts, te = start / F.TICK, end / F.TICK
                if act.trip is not current:
                    current = act.trip
                    trips.append({"pod": act.trip.pod, "visit": act.trip.id, "steps": []})
                steps = trips[-1]["steps"]
                if steps and steps[-1][4] < ts:
                    steps.append(("wait", act.a, act.a, steps[-1][4], ts, 0))
                steps.append((act.op, act.a, act.b, ts, te, 0, 0))
            if trips:
                self.plans[r.rid] = trips


def run(n_robots=2, n_orders=300, rate_per_hr=200, seed=1, noise=None, station="aisle",
        slotting="abc", lookahead=3, late_pooling=True, planned_turns=False):
    """Run until `n_orders` are picked and every pod is home. Raises Deadlock if that
    stops making progress. Returns metrics, the controller and the executed log."""
    noise = noise or Noise()
    clock = SimClock()
    robots = []
    ctl = Controller(get_slotting(slotting, seed), n_robots, clock, lambda rid, act: robots[rid].send(act),
                     station=station, lookahead=lookahead, late_pooling=late_pooling, record=True)
    robots += [SimRobot(r, clock, ctl.done, noise, seed, planned_turns) for r in range(n_robots)]
    source = PoissonSource(clock, ctl.add_order, rate_per_hr, seed, limit=n_orders)
    still_since = None      # since when there has been work but no robot moving
    while source.sent < n_orders or not ctl.finished():
        if not clock.step():
            raise Deadlock(f"nothing left to happen at t={clock.now():.0f}s, "
                           f"{len(ctl.queue)} trips waiting, {len(ctl.active)} under way")
        if ctl.finished() or any(r.busy for r in robots):
            still_since = None
        elif still_since is None:
            still_since = clock.now()
        elif clock.now() - still_since > 60:    # far longer than any message or planning retry takes
            raise Deadlock(f"work left, but every robot has stood still for a minute at t={clock.now():.0f}s")
    resp = sorted(o["picked"] - o["arrive"] for o in ctl.orders.values())
    return {
        "orders": len(resp), "trips": len(ctl.trips), "hours": clock.now() / 3600,
        "resp_mean_min": statistics.mean(resp) / 60,
        "resp_p95_min": resp[int(0.95 * (len(resp) - 1))] / 60,
        "late_lines": sum(t.late_lines for t in ctl.trips),
        "plan_failures": ctl.plan_failures,
        "controller": ctl, "robots": robots,
        "executed": Executed(robots, station, clock.now()),
    }


def violations(report):
    """Total number of rule violations in a validate.check() report."""
    return (report["node_conflicts"] + report["pod_conflicts"] + report["station_conflicts"]
            + report["clearance_conflicts"] + len(report["problems"]))


def main():
    ap = argparse.ArgumentParser(description="Stress-test the fleet controller with simulated robots.")
    ap.add_argument("--robots", type=int, default=2)
    ap.add_argument("--orders", type=int, default=300)
    ap.add_argument("--rate", type=float, default=200, help="orders per hour")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--station", choices=("aisle", "bay"), default="aisle")
    a = ap.parse_args()
    r = run(a.robots, a.orders, a.rate, a.seed, station=a.station)
    rep = check(r["executed"], exact_timing=False)
    print(f"\n{a.robots} robots, {a.station} station, {r['orders']} orders at {a.rate:g}/hr "
          f"({r['hours']:.1f} simulated hours)")
    print(f"  pod trips:             {r['trips']}")
    print(f"  order response time:   {r['resp_mean_min']:.2f} min average, {r['resp_p95_min']:.2f} min 95th percentile")
    print(f"  lines pooled late:     {r['late_lines']}")
    print(f"  collisions:            {rep['node_conflicts'] + rep['clearance_conflicts'] + rep['station_conflicts']}")
    print(f"  shared pods:           {rep['pod_conflicts']}")
    print(f"  other rule violations: {len(rep['problems'])}")
    for p in rep["problems"][:5]:
        print(f"    {p}")
    return 1 if violations(rep) else 0


if __name__ == "__main__":
    raise SystemExit(main())
