"""Run the whole system in simulated time: controller, server, protocol, virtual robots.

    python3 -m controller.simulate                         # 2 robots, 300 orders
    python3 -m controller.simulate --robots 4 --rate 300
    python3 -m controller.simulate --shelf 3               # the 3 best sellers on a shelf at the station

Nothing here uses real time or real sockets, so an hour of work takes a few seconds.
controller/live.py runs the same thing in real time over TCP.
"""
import argparse
import statistics

from warehouse import fleet as F
from warehouse.layout import PODS
from warehouse.orders import MAX_ON_SHELF, get_slotting, slot_with_shelf
from warehouse.twin import docks
from warehouse.validate import check
from .clock import SimClock
from .server import FleetServer
from .source import PoissonSource, ReplaySource
from .virtual import MemoryNetwork, Noise, VirtualPicker, VirtualRobot


class Deadlock(RuntimeError):
    pass


class Executed:
    """What robots and picker really did, in the form validate.check() reads: each trip's
    actions as steps in (fractional) ticks, with a wait wherever a robot stood still.
    Built from their own logs only. A move counts as occupying both its nodes throughout."""

    def __init__(self, robots, picker, station, end_s, turns_apart=False):
        self.n_robots, self.station, self.turns_apart = len(robots), station, turns_apart
        self.env = type("Env", (), {"now": end_s})
        self.plans = {}
        pod_at = {node: pod for pod, node in PODS.items()}
        for robot in robots:
            trips, steps = [], []
            log = robot.log + [d for d in picker.log if d.robot == robot.rid]
            for d in sorted(log, key=lambda d: d.start):
                ts, te = d.start / F.TICK, d.end / F.TICK
                if steps and steps[-1][4] < ts:
                    steps.append(("wait", steps[-1][2], steps[-1][2], steps[-1][4], ts, 0))
                steps.append((d.op, d.a, d.b, ts, te, 0, 0))
                if d.op == "lower":
                    lifted = next(s[1] for s in steps if s[0] == "lift")
                    trips.append({"pod": pod_at[lifted], "steps": steps})
                    steps = []
            if trips:
                self.plans[robot.rid] = trips


def results(server, robots, picker):
    """Metrics of a finished run, plus the checker's verdict on what was really driven."""
    ctl = server.ctl
    resp = sorted(o["picked"] - o["arrive"] for o in ctl.orders.values())
    report = check(Executed(robots, picker, ctl.station, server.clock.now(), ctl.turns_apart),
                   exact_timing=False)
    return {
        "orders": len(resp), "trips": len(ctl.trips), "hours": server.clock.now() / 3600,
        "resp_mean_min": statistics.mean(resp) / 60,
        "resp_p95_min": resp[int(0.95 * (len(resp) - 1))] / 60,
        "shelf_picks": len(ctl.shelf_picks),
        "late_lines": sum(t.late_lines for t in ctl.trips),
        "plan_failures": ctl.plan_failures,
        "collisions": report["node_conflicts"] + report["clearance_conflicts"] + report["station_conflicts"]
        + report["turn_conflicts"],
        "shared_pods": report["pod_conflicts"], "problems": report["problems"], "report": report,
        "server": server, "controller": ctl, "robots": robots, "picker": picker,
    }


def run(n_robots=2, n_orders=300, rate_per_hr=200, seed=1, noise=None, station="column",
        slotting="abc", shelf=0, early_setup=True, on_event=None, hook=None, orders=None, **controller_options):
    """Run until `n_orders` are picked and every pod is home. Raises Deadlock if that stops
    making progress. `shelf` best sellers are kept on a shelf at the station (then slotting is
    ABC); `early_setup` is explained at VirtualPicker. `hook(server, robots, clock)` can schedule trouble beforehand.
    `orders`, a list of (seconds, lines), replaces the random ones (n_orders and rate_per_hr)."""
    noise = noise or Noise()
    clock = SimClock()
    picker = VirtualPicker(clock, noise, seed, early_setup)
    slots = slot_with_shelf(shelf) if shelf else get_slotting(slotting, seed)
    server = picker.server = FleetServer(slots, n_robots, clock, picker, on_event,
                                         station=station, **controller_options)
    net = MemoryNetwork(clock, server, noise, seed)
    robots = [VirtualRobot(r, node, clock, net.connect, noise, seed) for r, node in enumerate(docks(n_robots))]
    for robot in robots:
        net.connect(robot)
    if orders is None:
        source = PoissonSource(clock, server.ctl.add_order, rate_per_hr, seed, limit=n_orders)
    else:
        source, n_orders = ReplaySource(clock, server.ctl.add_order, orders), len(orders)
    if hook:
        hook(server, robots, clock)
    still_since = None      # since when there has been work but nobody doing any
    waiting = False         # for a person to help a robot
    while source.sent < n_orders or not server.ctl.finished():
        clock.step()
        helped, waiting = waiting and not server.faults, bool(server.faults)
        if server.ctl.finished() or picker.job or helped or any(r.moving for r in robots):
            still_since = None
        elif still_since is None:
            still_since = clock.now()
        # A minute is far longer than reconnecting or replanning takes; a person may need more.
        elif clock.now() - still_since > (600 if server.faults else 60):
            raise Deadlock(f"work left, but nothing is moving at t={clock.now():.0f}s; "
                           f"faults: {server.faults}")
    return {**results(server, robots, picker), "drops": net.drops}


def print_report(r):
    print(f"  pod trips:             {r['trips']}")
    if r["shelf_picks"]:
        print(f"  picks from the shelf:  {r['shelf_picks']}")
    print(f"  order response time:   {r['resp_mean_min']:.2f} min average, {r['resp_p95_min']:.2f} min 95th percentile")
    print(f"  lines pooled late:     {r['late_lines']}")
    if "drops" in r:
        print(f"  Wi-Fi drop-outs:       {r['drops']}")
    print(f"  collisions:            {r['collisions']}")
    print(f"  shared pods:           {r['shared_pods']}")
    print(f"  other rule violations: {len(r['problems'])}")
    for p in r["problems"][:5]:
        print(f"    {p}")


def main():
    ap = argparse.ArgumentParser(description="Stress-test the whole system in simulated time.")
    ap.add_argument("--robots", type=int, default=2)
    ap.add_argument("--orders", type=int, default=300)
    ap.add_argument("--rate", type=float, default=200, help="orders per hour")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--station", choices=F.LAYOUTS, default="column",
                    help="where robots stand for picking, see warehouse/fleet.py")
    ap.add_argument("--shelf", type=int, default=0, choices=range(MAX_ON_SHELF + 1), metavar="N",
                    help=f"keep the N best sellers on a shelf at the station (0 to {MAX_ON_SHELF})")
    ap.add_argument("--no-early-setup", action="store_true", help="the picker doesn't get ready for the next pod")
    a = ap.parse_args()
    r = run(a.robots, a.orders, a.rate, a.seed, station=a.station, shelf=a.shelf, early_setup=not a.no_early_setup)
    print(f"\n{a.robots} robots, {a.station} station, {r['orders']} orders at {a.rate:g}/hr "
          f"({r['hours']:.1f} simulated hours)")
    print_report(r)
    return 1 if r["collisions"] or r["shared_pods"] or r["problems"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
