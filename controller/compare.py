"""Did the twin predict what really happened? Replays a live run on the twin.

    python3 -m controller.compare                     # the newest run in logs/
    python3 -m controller.compare logs/run-*.jsonl    # several runs: one line each, and the average

The same orders arrive at the same moments, and everything takes as long as config.py says now.
There are two predictions:
    twin          warehouse/twin.py with pooling and every turn counted: the model behind
                  the results in docs/results.md. It doesn't know the station shelf.
    perfect run   the live controller itself, with robots and a picker that keep exactly to
                  config.py. It knows everything the live controller does.
So `actual` minus `perfect run` is what robots and people did differently from config.py, and
`perfect run` minus `twin` is what the live controller does differently from the twin.

Time during which the dashboard was paused is left out everywhere.
"""
import argparse
import math
import statistics
from collections import defaultdict
from pathlib import Path

from warehouse import config as C, fleet as F
from warehouse.layout import PICK
from warehouse.orders import get_slotting
from warehouse.twin import Twin
from . import runlog, simulate
from .virtual import NO_NOISE

MIN_ORDERS = 30     # with fewer, a single slow order decides the result


class Run:
    """What a run, real or predicted, comes down to. Times are in seconds."""

    def __init__(self, arrive, done, visits):
        self.arrive, self.done = arrive, done   # order -> when
        self.visits = visits                    # when each pod's pick was finished

    def response(self, orders):
        return sorted(self.done[o] - self.arrive[o] for o in orders)


class Timeline:
    """Turns times in a log into seconds of running, leaving out pauses."""

    def __init__(self, events):
        self.spans, since = [], None    # (from, to) of each pause
        for e in events:
            if e["kind"] == "paused" and since is None:
                since = e["t"]
            elif e["kind"] == "started" and since is not None:
                self.spans.append((since, e["t"]))
                since = None
        if since is not None:
            self.spans.append((since, math.inf))

    def __call__(self, t):
        return t - sum(min(t, b) - a for a, b in self.spans if a < t)


# ---------------------------------------------------------------- reading a log
def from_events(events):
    run = Run({}, {}, [])
    for e in events:
        if e["kind"] == "order":
            run.arrive[e["order"]] = e["t"]
        elif e["kind"] == "order_done":
            run.done[e["order"]] = e["t"]
        elif e["kind"] == "picked":
            run.visits.append(e["t"])
    return run


def load(path):
    """-> (description, events without the pauses, seconds the run lasted)."""
    about, events = runlog.read(path)
    while events and events[-1]["kind"] == "offline":       # that was only the program stopping
        events.pop()
    running = Timeline(events)
    events = [{**e, "t": running(e["t"]), "clock": e["t"]} for e in events]
    for e in events:
        if "sent" in e:
            e["sent"] = running(e["sent"])
        if e["kind"] == "picked":       # somebody may or may not have worked through a pause
            e["paused"] = e["t"] - running(e["clock"] - e["seconds"]) < e["seconds"] - 0.01
    return about, events, events[-1]["t"] if events else 0.0


def work(events, station="aisle"):
    """What each kind of work took: {name: (how often, average seconds, config.py's average)}.
    Leaves out what was interrupted by a fault, a lost connection or (picks) a pause."""
    F.set_station(station)              # the way to the pick point is longer in the bay layout
    out = defaultdict(list)
    last = {}                           # robot -> when its last action finished
    interrupted = set()
    for e in events:
        rid = e.get("robot")
        if e["kind"] in ("offline", "fault"):
            interrupted.add(rid)
        elif e["kind"] == "picked" and not e.get("paused"):
            out["pick"].append((e["seconds"], C.PICK_SECONDS_BASE - e.get("prepared", 0)
                                + C.PICK_SECONDS_PER_UNIT * e["units"]))
        elif e["kind"] == "action":
            start = max(last.get(rid, 0.0), e.get("sent", math.inf))    # older logs don't say
            last[rid] = e["t"]
            if rid in interrupted:
                interrupted.discard(rid)
            elif start < math.inf and e["op"] != "pick":
                if e["op"] == "move":
                    a, b = (x if x == PICK else tuple(x) for x in (e["from"], e["to"]))
                    expected = F.edge_ticks(a, b) * F.TICK + F.turn_seconds(e["turn"])
                else:
                    expected = {"lift": C.LIFT_SECONDS, "lower": C.LOWER_SECONDS}[e["op"]]
                out[{"move": "drive one cell"}.get(e["op"], e["op"])].append((e["t"] - start, expected))
    return {name: (len(out[name]), *(statistics.mean(x) for x in zip(*out[name])))
            for name in ("drive one cell", "lift", "lower", "pick") if out[name]}


# ---------------------------------------------------------------- the two predictions
def run_twin(orders, n_robots, station):
    """`orders`: a list of (seconds, lines)."""
    tw = Twin(get_slotting("abc", 1), n_robots, release="pool", order_done="pick", station=station, real_turns=True)
    finished = tw.env.event()
    left = [len(orders)]

    def on_order_done(_):
        left[0] -= 1
        if not left[0]:
            finished.succeed()
    tw.on_order_done = on_order_done

    def source():
        for oid, (t, lines) in enumerate(orders):
            yield tw.env.timeout(max(0.0, t - tw.env.now))
            tw.add_order(oid, lines)
    tw.env.process(source())
    tw.env.run(until=finished)
    return Run({oid: o["arrive"] for oid, o in tw.orders.items()},
               {oid: o["done"] for oid, o in tw.orders.items()}, [t["pick_end"] for t in tw.trips])


def run_perfect(orders, n_robots, station, shelf):
    events, clocks = [], []
    simulate.run(n_robots, noise=NO_NOISE, station=station, shelf=shelf, orders=orders,
                 hook=lambda server, robots, clock: clocks.append(clock),
                 on_event=lambda kind, info: events.append({"t": clocks[0].now(), "kind": kind, **info}))
    return from_events(events)


# ---------------------------------------------------------------- comparing
class Comparison:
    def __init__(self, path):
        self.name = Path(path).stem
        self.about, self.events, self.seconds = load(path)
        self.shelf = self.about.get("shelf", 0)
        actual = from_events(self.events)
        self.compared = sorted(actual.done)
        if not self.compared:
            raise ValueError(f"{path}: no order was finished in this run")
        orders = [(e["t"], [tuple(x) for x in e["lines"]]) for e in self.events if e["kind"] == "order"]
        self.unfinished = len(orders) - len(self.compared)
        n, station = self.about["robots"], self.about["station"]
        self.runs = {"actual": actual}
        if not self.shelf:
            self.runs["twin"] = run_twin(orders, n, station)
        self.runs["perfect run"] = run_perfect(orders, n, station, self.shelf)
        self.numbers = {name: self._numbers(run) for name, run in self.runs.items()}
        self.work = work(self.events, station)

    def _numbers(self, run):
        resp = run.response(self.compared)
        out = {"average response": statistics.mean(resp), "median": statistics.median(resp),
               "95th percentile": resp[math.ceil(0.95 * len(resp)) - 1]}
        # A run that was cut short has no later visits, so later predicted ones don't count.
        out["pod visits"] = sum(t <= self.seconds or not self.unfinished for t in run.visits)
        return out

    def error(self, name, what="average response"):
        """How far off a prediction was: +0.1 means it said 10% more than what happened."""
        actual = self.numbers["actual"][what]
        return self.numbers[name][what] / actual - 1 if actual else math.nan

    def typical_miss(self, name):
        """Median over the orders of how many seconds the prediction for that order was off."""
        a, b = self.runs["actual"], self.runs[name]
        return statistics.median(abs((a.done[o] - a.arrive[o]) - (b.done[o] - b.arrive[o])) for o in self.compared)

    def notes(self):
        out = []
        if self.about["virtual"]:
            out.append("The robots were virtual, so this says nothing about real ones yet.")
        if len(self.compared) < MIN_ORDERS:
            out.append(f"Only {count(len(self.compared), 'finished order')}: too few to judge the twin "
                       f"({MIN_ORDERS} or more is better).")
        if self.unfinished:
            out.append(f"The run was stopped with {count(self.unfinished, 'order')} unfinished. Those are left out of "
                       "the response times, which makes all columns look faster.")
        if self.shelf:
            out.append("The twin doesn't know the station shelf, so there is only the perfect run.")
        old = [k for k, v in self.about["timings"].items() if abs(getattr(C, k) - v) > 1e-9]
        if old:
            out.append("config.py has changed since this run (" + ", ".join(old) + "). "
                       "The predictions use the new numbers.")
        faults, offline = (sum(e["kind"] == k for e in self.events) for k in ("fault", "offline"))
        if faults or offline:
            out.append(f"Robots needed help {count(faults, 'time')} and lost their connection {count(offline, 'time')}. "
                       "The predictions have neither.")
        if not self.about["virtual"]:
            out.append("In config.py, lifting and lowering include the braking and starting around them, which the "
                       "table counts as driving. So lift and lower look too long there and driving too short; "
                       "the three together are what counts.")
        return out


def percent(x):
    return f"{round(100 * x) + 0:+d}%"


def count(n, what):
    return f"{n} {what}{'' if n == 1 else 's'}"


def print_one(c):
    a, names = c.about, [n for n in c.runs if n != "actual"]
    print(f"\n{c.name}: {count(a['robots'], 'virtual robot' if a['virtual'] else 'real robot')}, {a['station']} station, "
          f"{count(len(c.compared), 'order')} finished in {c.seconds / 60:.0f} min\n")
    print(f"  {'':<24}{'actual':>10}" + "".join(f"{n:>20}" for n in names))
    for what, actual in c.numbers["actual"].items():
        unit = "" if what == "pod visits" else " s"
        print(f"  {what:<24}{f'{actual:.0f}{unit}':>10}" + "".join(
            f"{f'{c.numbers[n][what]:.0f}{unit}':>12}{f'({percent(c.error(n, what))})' if actual else '':>8}"
            for n in names))
    print(f"  {'typical miss per order':<24}{'':>10}" + "".join(f"{f'{c.typical_miss(n):.0f} s':>12}{'':>8}" for n in names))
    if "twin" in c.runs:
        mean = {n: c.numbers[n]["average response"] for n in c.runs}
        rules, reality = mean["perfect run"] - mean["twin"], mean["actual"] - mean["perfect run"]
        print(f"\n  Why the average isn't the twin's {mean['twin']:.0f} s:")
        print(f"    {rules:+5.0f} s  what the live controller does differently (early setup, late pooling)")
        print(f"    {reality:+5.0f} s  robots and people that don't keep to config.py")
    if c.work:
        print(f"\n  {'seconds on average':<24}{'actual':>10}{'config.py':>12}{'':>8}{'measured':>10}")
        for name, (n, actual, expected) in c.work.items():
            print(f"  {name:<24}{actual:>10.2f}{expected:>12.2f}{f'({percent(expected / actual - 1)})':>8}{n:>9}x")
    print("\n  (%) = how far the prediction is above or below what happened")
    for note in c.notes():
        print(f"  Note: {note}")


def print_many(comparisons):
    print(f"\n  {'average response':<28}{'robots':>8}{'orders':>8}{'actual':>10}{'twin':>18}{'perfect run':>18}")
    errors = defaultdict(list)
    for c in comparisons:
        cells = ""
        for name in ("twin", "perfect run"):
            if name in c.runs:
                errors[name].append(c.error(name))
                cells += f"{c.numbers[name]['average response']:>9.0f} s ({percent(errors[name][-1]):>4})"
            else:
                cells += f"{'-':>18}"
        who = f"{c.about['robots']} {'virt.' if c.about['virtual'] else 'real'}"
        print(f"  {c.name:<28}{who:>8}{len(c.compared):>8}{c.numbers['actual']['average response']:>8.0f} s{cells}")
    print()
    for name, e in errors.items():
        print(f"  {name}: off by {100 * statistics.mean(map(abs, e)):.0f}% on average over {count(len(e), 'run')}, "
              f"{percent(statistics.mean(e))} if too high and too low may cancel out")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Compare live runs with what the twin predicts for the same orders.")
    ap.add_argument("logs", nargs="*", help="run logs (default: the newest one in logs/)")
    a = ap.parse_args(argv)
    paths = a.logs or sorted(Path("logs").glob("run-*.jsonl"), key=lambda p: p.stat().st_mtime)[-1:]
    if not paths:
        print("There are no logs in logs/ yet. Do a run first: python3 -m controller.live --virtual --dashboard")
        return 1
    done = []
    for path in paths:
        try:
            done.append(Comparison(path))
        except (OSError, ValueError) as e:
            print(f"skipped: {e}")
    if not done:
        return 1
    if len(done) == 1:
        print_one(done[0])
    else:
        print_many(done)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
