"""Measure how fast a real robot is and put that into warehouse/config.py.

    python3 -m controller.calibrate --virtual      # rehearsal with a virtual robot, changes nothing
    python3 -m controller.calibrate                # real robot 0 drives the test course
    python3 -m controller.calibrate --picks-only   # only picking times, from the logs of earlier runs

The course runs along the outside aisles, so only robot 0 may be on the board, with pod C1
in its place. The robot fetches C1, drives it round the board in both directions with some
turning around, and takes it back, a few times over.

What the planner's numbers mean on a robot that has to brake before a turn:
    SECONDS_PER_CELL   one cell at full speed, without stopping at either end
    TURN_SECONDS       everything a 90-degree turn adds to that: braking, turning, speeding up
    UTURN_SECONDS      the same for turning around
    LIFT_SECONDS       lifting, and speeding up afterwards (which takes as long as braking)
    LOWER_SECONDS      lowering, and braking before it and before the pick
Picking times come from the "Picked" button, as logged by controller.live in logs/.
"""
import argparse
import asyncio
import datetime
import os
import re
import shutil
import statistics
from collections import namedtuple
from pathlib import Path

from warehouse import config as C, fleet as F
from warehouse.layout import PICK, PODS
from warehouse.orders import get_slotting
from warehouse.twin import docks
from . import protocol as P, runlog
from .clock import LiveClock, SimClock
from .core import Trip
from .server import FleetServer
from .tcp import TcpNetwork
from .virtual import MemoryNetwork, Noise, VirtualPicker, VirtualRobot

CONFIG = Path(C.__file__)
POD = "C1"
MIN_PICKS = 10

# One finished action and how long it took. `rolled_in`: it began at full speed;
# `rolled_out`: it ended at full speed, because the next action is a move straight on.
Timed = namedtuple("Timed", "op turn cells rolled_in rolled_out seconds")


# ---------------------------------------------------------------- the course
def _lap(clockwise):
    """Nodes from the pod's home all the way round and back, past the packing station."""
    down_6 = [(6, r) for r in range(6)]
    if F.STATION == "aisle":
        down_6.insert(3, PICK)
    loop = ([(0, 3), (0, 2), (0, 1)] + [(c, 0) for c in range(6)] + down_6
            + [(c, 5) for c in range(5, -1, -1)] + [(0, 4), (0, 3)])
    shuttle = [(0, 2), (0, 1), (0, 2), (0, 3), (0, 4), (0, 3)]      # turn around, twice
    return [PODS[POD]] + (loop if clockwise else loop[::-1]) + shuttle + [PODS[POD]]


class Course:
    """Feeds robot 0 the course, a lap at a time, and times it. `timed` fills up."""

    def __init__(self, clock, laps=4, station="column"):
        self.clock, self.laps_left = clock, laps
        self.timed, self.finished, self.trouble = [], False, None
        self.server = FleetServer(get_slotting("abc", 1), 1, clock, None, self.on_event, station=station,
                                  lookahead=5)
        self._last = None               # (when the last action finished, did it end rolling?)
        self._ops = {}                  # seq -> (op, turn, cells, rolls_out)
        self._started = False

    def _lap(self, before, clockwise):
        ctl = self.server.ctl
        t = max(F.to_ticks(self.clock.now()) + 1, ctl.graph.frontier)
        home = PODS[POD]
        steps = []

        def add(op, a, b, ticks):
            nonlocal t
            steps.append((op, a, b, t, t + ticks, 0, 0))
            t += ticks

        def drive(nodes):
            for a, b in zip(nodes, nodes[1:]):
                add("move", a, b, F.edge_ticks(a, b))
        drive(before + [home])
        add("lift", home, home, F.LIFT)
        drive(_lap(clockwise))
        add("lower", home, home, F.LOWER)
        trip = Trip(self.laps_left, POD, self.clock.now())
        trip.robot = 0
        ctl.idle.discard(0)
        ctl.active[POD], ctl.here[0] = trip, home
        acts = ctl.graph.add_plan(0, steps, trip)
        for act, after in zip(acts, acts[1:] + [None]):
            cells = F.edge_ticks(act.a, act.b) / F.CELL if act.op == "move" else 0
            rolls = bool(act.op == "move" and after and after.op == "move" and after.turn == 0)
            self._ops[act.seq] = (act.op, act.turn, cells, rolls)
        self.laps_left -= 1
        self._clockwise = clockwise

    def on_event(self, kind, info):
        now = self.clock.now()
        if kind == "action":
            op, turn, cells, rolls = self._ops.pop(info["seq"])
            if self._last is not None:
                self.timed.append(Timed(op, turn, cells, self._last[1] and turn == 0, rolls, now - self._last[0]))
            self._last = (now, rolls)
        elif kind == "trip_done":
            self._last = None           # it waits a moment for the next lap, so the next lap's
                                        # first action can't be timed: a short drive, not the lift
            if self.laps_left:
                self._lap([PODS[POD], (0, 3)], not self._clockwise)
            else:
                self.finished = True
        elif kind in ("offline", "online"):
            self._last = None           # it stopped on the way: don't count that action
            if not self._started:
                self._started = True
                self._lap([self.server.ctl.here[0], (1, 4)], True)
        elif kind == "fault":
            self.trouble = info["why"]


# ---------------------------------------------------------------- the numbers
def estimate(timed):
    """Timings from a driven course. Medians, so that a hiccup doesn't matter."""
    def median(what, values):
        values = list(values)
        if len(values) < 3:
            raise ValueError(f"not enough measurements of {what} ({len(values)}): drive more laps")
        return statistics.median(values)
    full = [x for x in timed if x.op == "move" and x.cells == 1]
    cell = median("driving straight", (x.seconds for x in full if x.rolled_in and x.rolled_out))
    brake = median("stopping", (x.seconds - cell for x in full if x.rolled_in and not x.rolled_out))


    def turn(angle):
        return brake + median(f"{angle}-degree turns", (
            x.seconds - cell - (0 if x.rolled_out else brake) for x in full if abs(x.turn) == angle))
    half = None                     # only the aisle station has its pick point between two rows
    if any(x.cells == 0.5 for x in timed):
        half = median("the pick point", (x.seconds for x in timed if x.cells == 0.5 and x.rolled_in and x.rolled_out))
    return {"SECONDS_PER_CELL": cell, "TURN_SECONDS": turn(90), "UTURN_SECONDS": turn(180),
            "LIFT_SECONDS": brake + median("lifting", (x.seconds for x in timed if x.op == "lift")),
            "LOWER_SECONDS": 2 * brake + median("lowering", (x.seconds for x in timed if x.op == "lower"))}, half


def picks_from_logs(folder):
    """(units, seconds) of every pick that a person did, in all logs of runs with real robots.
    What they did before the pod arrived is added: PICK_SECONDS_BASE is for a picker who didn't."""
    out = []
    for path in sorted(Path(folder).glob("*.jsonl")):
        about, events = runlog.read(path)
        if not about["virtual"]:
            out += [(e["units"], e["seconds"] + e.get("prepared", 0)) for e in events if e["kind"] == "picked" and not e["auto"]]
    return out


def estimate_picks(picks):
    """Seconds per pod and per unit: a straight line through the picks (Theil-Sen, which
    ignores the odd pick during which somebody went for coffee)."""
    if len(picks) < MIN_PICKS:
        raise ValueError(f"only {len(picks)} real picks logged, {MIN_PICKS} needed")
    slopes = [(s2 - s1) / (u2 - u1) for i, (u1, s1) in enumerate(picks) for u2, s2 in picks[i + 1:] if u1 != u2]
    if not slopes:
        raise ValueError("all logged picks had the same number of units")
    per_unit = statistics.median(slopes)
    base = statistics.median(s - per_unit * u for u, s in picks)
    if per_unit <= 0 or base <= 0:
        raise ValueError(f"the logged picks don't fit a fixed time plus a time per unit ({len(picks)} picks)")
    return {"PICK_SECONDS_BASE": base, "PICK_SECONDS_PER_UNIT": per_unit}


# ---------------------------------------------------------------- config.py
def write_config(values, path=CONFIG, backups="backups"):
    """Replace the numbers in config.py, keeping everything else. Returns the backup's path."""
    text = Path(path).read_text()
    for name, value in values.items():
        if not 0.05 <= value <= 60:
            raise ValueError(f"{name} = {value:.2f} s can't be right")
        text, n = re.subn(rf"^({name} *= *)[\d.]+", rf"\g<1>{value:.5g}", text, flags=re.M)
        if n != 1:
            raise ValueError(f"{path} should set {name} exactly once")
    Path(backups).mkdir(parents=True, exist_ok=True)
    stamp = f"{datetime.datetime.now():%Y%m%d-%H%M%S}"
    n = 1
    while (backup := Path(backups) / f"config-{stamp}{f'-{n}' if n > 1 else ''}.py").exists():
        n += 1
    shutil.copy2(path, backup)
    new = Path(path).with_suffix(".new")
    new.write_text(text)
    os.replace(new, path)               # all or nothing
    return backup


def fit_to_ticks(values):
    """The planner needs every timing to be a whole number of ticks. Find a tick (an 8th to a
    16th of a cell) that changes the measured values as little as possible, and round to it.
    Returns all timings, because those that weren't measured have to fit as well."""
    if "SECONDS_PER_CELL" not in values:        # only picking times: they join the others
        return {name: max(1, round(v / F.TICK)) * F.TICK for name, v in values.items()}
    values = {name: values.get(name, getattr(C, name)) for name in runlog.TIMINGS}
    often = {"TURN_SECONDS": 5, "PICK_SECONDS_PER_UNIT": 2}     # in a typical trip; the others once

    def fit(n):
        tick = round(values["SECONDS_PER_CELL"] / n, 3)
        return {name: max(1, round(v / tick)) * tick for name, v in values.items()}
    return min(map(fit, (8, 10, 12, 14, 16)),
               key=lambda new: sum(often.get(name, 1) * abs(new[name] - values[name]) for name in values))


def print_values(values):
    print(f"\n  {'':<24}{'now':>8}{'measured':>10}")
    for name, value in values.items():
        print(f"  {name:<24}{getattr(C, name):>8.2f}{value:>10.2f}")


# ---------------------------------------------------------------- running it
def drive_virtual(laps, seed=1, station="column"):
    clock = SimClock()
    course = Course(clock, laps, station)
    noise = Noise(spread=0.05, stall_chance=0.01)
    net = MemoryNetwork(clock, course.server, noise, seed)
    net.connect(VirtualRobot(0, docks(1)[0], clock, net.connect, noise, seed))
    while not course.finished:
        clock.step()
        if course.trouble:
            raise RuntimeError(course.trouble)
    return course.timed


async def drive_real(laps, port, host="0.0.0.0", say=print, on_ready=None, speed=1.0, station="column"):
    clock = LiveClock(speed)        # speed: for tests with virtual robots
    crashed = asyncio.get_running_loop().create_future()

    def on_crash(_, context):
        if not crashed.done():
            crashed.set_exception(context.get("exception") or RuntimeError(context["message"]))
    asyncio.get_running_loop().set_exception_handler(on_crash)
    course = Course(clock, laps, station)
    net = TcpNetwork(course.server)
    await net.listen(host, port)
    say(f"waiting for robot 0 on port {net.port} ...")
    if on_ready:
        on_ready(clock, net)
    try:
        here = False
        while not course.finished and not course.trouble:
            await asyncio.wait([crashed], timeout=0.05)
            if crashed.done():
                crashed.result()
            if not here and 0 in course.server.online:
                here = True
                say("robot 0 is here and driving")
        return course
    finally:
        await net.close()


def main():
    ap = argparse.ArgumentParser(description="Measure the robot's timings and write them into warehouse/config.py.")
    ap.add_argument("--virtual", action="store_true", help="rehearse with a virtual robot; changes nothing")
    ap.add_argument("--picks-only", action="store_true", help="only picking times, from logs/")
    ap.add_argument("--laps", type=int, default=4)
    ap.add_argument("--port", type=int, default=P.PORT)
    ap.add_argument("--station", choices=F.LAYOUTS, default="column",
                    help="aisle: the board has a mark across the tape between rows 2 and 3 of column 6")
    a = ap.parse_args()
    if a.laps < 3:
        ap.error("--laps must be at least 3: it takes 3 lifts to see whether they agree")
    values = {}
    try:
        if not a.picks_only:
            if a.virtual:
                timed = drive_virtual(a.laps, station=a.station)
            else:
                print(f"1. Take every robot except robot 0 off the board. Pod {POD} must be in its place.\n"
                      f"2. Put robot 0 on its dock, column 1, row 5, facing into the board.")
                input("3. Press Enter. The robot starts as soon as it connects. ")
                course = asyncio.run(drive_real(a.laps, a.port, station=a.station))
                if course.trouble:
                    print(f"\nThe robot needs help: {course.trouble}. Nothing was changed. "
                          "Put it back on its dock and the pod in its place, then start again.")
                    return 1
                timed = course.timed
            values, half = estimate(timed)
            print(f"\n{len(timed)} actions timed")
            if half and abs(2 * half / values["SECONDS_PER_CELL"] - 1) > 0.1:
                print(f"Note: the two halves around the pick point take {2 * half:.2f} s together, not "
                      f"{values['SECONDS_PER_CELL']:.2f} s like other cells. Is the mark in the middle?")
        if not a.virtual:
            try:
                picks = picks_from_logs("logs")
                values.update(estimate_picks(picks))
                print(f"{len(picks)} picks found in logs/")
            except ValueError as e:
                print(f"Picking times stay as they are: {e}.")
        if not values:
            return 1
        values = fit_to_ticks(values)
        print_values(values)
        if a.virtual:
            print("\nThat was a rehearsal: config.py is unchanged.")
            return 0
        if input("\nWrite these into warehouse/config.py? [y/N] ").strip().lower() not in ("y", "yes"):
            print("Nothing was changed.")
            return 0
        backup = write_config(values)
    except (KeyboardInterrupt, EOFError):
        print("\nstopped, nothing was changed")
        return 1
    except (OSError, ValueError) as e:
        print(f"\nNothing was changed: {e}")
        return 1
    print(f"\nDone. To go back to the old numbers:\n  cp {backup} {os.path.relpath(CONFIG)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
