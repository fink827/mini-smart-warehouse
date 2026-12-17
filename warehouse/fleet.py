"""Fleet manager: collision-free multi-robot route planning on the tape grid.

The original twin (sim.py) lets robots pass through each other, lets two robots
hold the same pod, and lets robots stack on the packing point. Real robots
can't. This module plans every trip in *space and time* so none of that happens.

How it works (prioritized planning with a reservation table)
------------------------------------------------------------
Time is cut into short ticks. Every node on the grid has a calendar of which
robot occupies it at which tick. When a robot gets a trip, it searches for the
fastest route through (node, heading, time) space that never uses a node another
robot has already booked, then books its own route. Waiting in place is a legal
move, so congestion and queueing at the packing station emerge on their own.

Rules enforced by the booking calendar
  * one robot per node per tick
  * a robot crossing an edge books BOTH end nodes for the whole crossing, so
    two robots can never swap places or tailgate closer than one cell
  * a robot that has finished a trip keeps its node booked (it's parked there)
    until it gets its next trip
  * loaded robots stay in the aisles (same rule as layout.py)
  * the pick point sits ON the tape between (6,2) and (6,3), so a robot driving
    along column 6 must pass through it (no shortcut past a robot that is
    picking), and while a robot is at the pick point nobody may stand half a
    cell away at (6,2) or (6,3): robot bodies are about one cell wide
  * with `apart` (the live controller's default), two loaded robots never turn at
    neighbouring crossings at the same time: the corners of two 120 mm pods would hit

Timing uses the same model as sim.py: SECONDS_PER_CELL per cell, half a cell
to and from the pick point, TURN_SECONDS for each change between horizontal
and vertical travel and UTURN_SECONDS for turning around. Pass plan() the robot's
`heading` to count every turn, including the first one of each leg, as real robots
must (the twin and the live controller both do). Without a heading, turns at the
start of a leg and turning around are free: the original model, kept for comparison.
"""
import heapq
from collections import defaultdict
from functools import lru_cache

from . import config as C
from .layout import PICK, POD_SPOTS, neighbors, coords


# ---------------------------------------------------------------- time base
def _pick_tick():
    """Largest tick that divides every timing constant exactly. (calibrate.py makes its
    measurements fit a fraction of a cell, so that there always is one.)"""
    consts = [C.SECONDS_PER_CELL, C.SECONDS_PER_CELL / 2, C.TURN_SECONDS, C.UTURN_SECONDS, C.LIFT_SECONDS,
              C.LOWER_SECONDS, C.PICK_SECONDS_BASE, C.PICK_SECONDS_PER_UNIT]
    for tick in (0.4, 0.2, 0.1, 0.05, *(C.SECONDS_PER_CELL / n for n in (8, 10, 12, 14, 16))):
        if all(abs(round(c / tick) * tick - c) < 1e-9 for c in consts):
            return tick
    raise ValueError("Timing constants need to be multiples of 0.05 s, SECONDS_PER_CELL "
                     "of 0.1 s, or come from controller.calibrate")


TICK = _pick_tick()


def to_ticks(seconds):
    return int(round(seconds / TICK))


CELL = to_ticks(C.SECONDS_PER_CELL)
HALF = to_ticks(C.SECONDS_PER_CELL / 2)
TURN = to_ticks(C.TURN_SECONDS)
UTURN = to_ticks(C.UTURN_SECONDS)
LIFT = to_ticks(C.LIFT_SECONDS)
LOWER = to_ticks(C.LOWER_SECONDS)


def pick_ticks(units):
    return to_ticks(C.PICK_SECONDS_BASE + C.PICK_SECONDS_PER_UNIT * units)


_PAIR = frozenset(C.PICK_BETWEEN)

# Where robots stand while the picker takes items from their pod:
#   "column" (the current design): on any of the six intersections of column 6. The picker
#           works along that edge of the board, on one pod at a time, so the next pods can
#           already be standing there.
#   "column:4", "column:2": the same with only the middle 4 or 2 intersections.
#   "aisle" (the first design): one pick point ON the column-6 tape, halfway between (6,2)
#           and (6,3). Traffic along column 6 must pass through it, and nobody may stand
#           half a cell away while a robot is picking (robot bodies are ~1 cell wide).
#   "bay":  one pick point in a side bay one cell east of column 6, reached from (6,2) or
#           (6,3). Column 6 stays open while a robot is picking.
LAYOUTS = {"column": tuple((6, r) for r in range(6)), "column:4": tuple((6, r) for r in range(1, 5)),
           "column:2": ((6, 2), (6, 3)), "aisle": (PICK,), "bay": (PICK,)}
STATION = "aisle"
SPOTS = (PICK,)         # where a robot can stand to be picked from
CLEARANCE = {}          # node -> nodes too close for a second robot at the same time
PICKER = "picker"       # the person, who is booked like a node: one pod at a time


def set_station(kind):
    """Switch the pick-point layout (see LAYOUTS) for all planning that follows."""
    global STATION, SPOTS
    if kind not in LAYOUTS:
        raise ValueError(f"unknown station layout {kind!r}")
    STATION, SPOTS = kind, LAYOUTS[kind]
    CLEARANCE.clear()
    if kind == "aisle":
        CLEARANCE[PICK] = tuple(C.PICK_BETWEEN)
        for n in C.PICK_BETWEEN:
            CLEARANCE[n] = (PICK,)
    lower_bound.cache_clear()
    roads.cache_clear()


def pick_xy():
    (c1, r1), (c2, r2) = C.PICK_BETWEEN
    x, y = (c1 + c2) / 2, (r1 + r2) / 2
    return (x + 1, y) if STATION == "bay" else (x, y)


def node_xy(node):
    return pick_xy() if node == PICK else coords(node)


def fleet_neighbors(node):
    """Grid neighbours for planning. In the aisle layout the direct (6,2)-(6,3)
    segment is replaced by the two half-segments through the pick point, because
    that is where the pick point physically is. In the bay layout the column
    stays intact and the pick point hangs off it. The column layouts don't have it."""
    for m, w in neighbors(node):
        if m == PICK and PICK not in SPOTS:
            continue
        if STATION == "aisle" and frozenset((node, m)) == _PAIR:
            continue
        yield m, w


def edge_ticks(a, b):
    if PICK in (a, b):
        return HALF if STATION == "aisle" else CELL
    return CELL


EAST, NORTH, WEST, SOUTH = 0, 90, 180, 270     # headings in degrees, counter-clockwise from above
DOCK_HEADING = NORTH        # robots start on their docks facing into the board


def heading_between(a, b):
    """Compass heading when driving from node a to neighbouring node b.
    (In the bay layout the pick point is always entered eastbound and left
    westbound, which is how axis() counts those turns too.)"""
    (ax, ay), (bx, by) = node_xy(a), node_xy(b)
    if abs(bx - ax) > 1e-9:
        return EAST if bx > ax else WEST
    return SOUTH if by > ay else NORTH      # rows are numbered from the top down


def relative_turn(old, new):
    """Turn that takes heading `old` to `new`: 0, 90 (left), -90 (right) or 180."""
    d = (new - old) % 360
    return d - 360 if d == 270 else d


def turn_seconds(turn):
    return {0: 0.0, 90: C.TURN_SECONDS, 180: C.UTURN_SECONDS}[abs(turn)]


def turn_ticks(turn):
    return {0: 0, 90: TURN, 180: UTURN}[abs(turn)]


@lru_cache(maxsize=None)
def beside(node):
    """What a loaded robot books while it turns at `node`: the space it shares with each of
    the neighbouring crossings (always on the grid, whatever the station looks like)."""
    if node == PICK:
        return ()
    c, r = node
    return tuple(("turning", frozenset((node, m))) for m in ((c + 1, r), (c - 1, r), (c, r + 1), (c, r - 1))
                 if 0 <= m[0] < C.GRID_COLS and 0 <= m[1] < C.GRID_ROWS)


def last_heading(heading, steps):
    """Which way a robot faces after driving `steps`, having started at `heading`."""
    for s in steps:
        if s[0] == "move":
            heading = heading_between(s[1], s[2])
    return heading


def axis(a, b):
    (ax, ay), (bx, by) = node_xy(a), node_xy(b)
    return "H" if abs(bx - ax) > 1e-9 else "V"


@lru_cache(maxsize=None)
def roads(node):
    """Everything plan() needs to know about the tape leaving `node`:
    [(neighbour, ticks to get there, heading, axis)]."""
    return [(m, edge_ticks(node, m), heading_between(node, m), axis(node, m)) for m, _ in fleet_neighbors(node)]


ALL_NODES = [(c, r) for c in range(C.GRID_COLS) for r in range(C.GRID_ROWS)] + [PICK]


@lru_cache(maxsize=None)
def lower_bound(goal, loaded):
    """Ticks from every node to `goal`, ignoring turns and other robots
    (an admissible heuristic for the search). Loaded robots may not pass
    through pod spots other than the goal. `goal` can be a frozenset: the nearest one."""
    goals = goal if isinstance(goal, frozenset) else (goal,)
    dist = dict.fromkeys(goals, 0)
    pq = [(0, i, g) for i, g in enumerate(goals)]
    seq = len(pq)
    while pq:
        d, _, n = heapq.heappop(pq)
        if d > dist[n]:
            continue
        if loaded and n in POD_SPOTS and n not in goals:
            continue  # a loaded robot may start here, but not pass through
        for m, _ in fleet_neighbors(n):
            nd = d + edge_ticks(n, m)
            if nd < dist.get(m, 1 << 30):
                dist[m] = nd
                seq += 1
                heapq.heappush(pq, (nd, seq, m))
    return dist


set_station("aisle")


# ---------------------------------------------------------------- bookings
class Reservations:
    """Who occupies which node at which tick.

    Every robot has one whole number per node whose binary digits are ticks: bit k is
    set when it has the node at tick `start + k`. That makes "is it free from here to
    there?" a single operation, however long the stretch."""

    def __init__(self):
        self.start = 0                  # tick of bit 0; earlier bookings are forgotten
        self.bits = defaultdict(dict)   # node -> {robot: bookings}
        self.park = {}                  # node -> (robot, from_tick)  (open-ended booking)
        self.parked_at = {}             # robot -> node

    def taken(self, node, rid, t0):
        """When others have `node` or a node within clearance of it: bit k is tick t0 + k.
        Negative (endless ones) if somebody is or will be parked there."""
        out, skip = 0, t0 - self.start
        for n in (node,) + tuple(CLEARANCE.get(node, ())):
            for other, bits in self.bits[n].items():
                if other != rid:
                    out |= bits >> skip if skip >= 0 else bits << -skip
            p = self.park.get(n)
            if p is not None and p[0] != rid:
                out |= -1 << max(0, p[1] - t0)
        return out

    def free(self, node, t0, t1, rid):
        """True if `node` (and every node within clearance of it) is free for
        robot `rid` during ticks [t0, t1)."""
        return not self.taken(node, rid, t0) & ((1 << (t1 - t0)) - 1)

    def free_forever(self, node, t0, rid):
        """True if nobody else has booked `node` (or a node within clearance) at any tick >= t0."""
        return not self.taken(node, rid, t0)

    def release(self, rid):
        """Drop every booking robot `rid` holds (before it re-plans)."""
        for robots in self.bits.values():
            robots.pop(rid, None)
        node = self.parked_at.pop(rid, None)
        if node is not None and self.park.get(node, (None,))[0] == rid:
            del self.park[node]

    def book(self, rid, node, t0, t1):
        t0 = max(t0, self.start)
        if t1 <= t0:
            return
        new = ((1 << (t1 - t0)) - 1) << (t0 - self.start)
        for other, bits in self.bits[node].items():
            if other != rid and bits & new:
                raise RuntimeError(f"double booking at {node} during ticks {t0} to {t1}: {other} vs {rid}")
        self.bits[node][rid] = self.bits[node].get(rid, 0) | new

    def park_at(self, rid, node, t0):
        p = self.park.get(node)
        if p is not None and p[0] != rid:
            raise RuntimeError(f"robot {rid} cannot park at {node}: robot {p[0]} is parked there")
        self.park[node] = (rid, t0)
        self.parked_at[rid] = node

    def prune(self, before):
        """Forget bookings in the past (keeps the calendar small)."""
        skip = before - self.start
        if skip <= 0:
            return
        self.start = before
        for robots in self.bits.values():
            for rid, bits in list(robots.items()):
                if bits >> skip:
                    robots[rid] = bits >> skip
                else:
                    del robots[rid]


# ---------------------------------------------------------------- planner
class Leg:
    """Drive to `goal` (loaded or empty), then stay there `dwell` ticks. The goal of a pick
    can be a frozenset of nodes: whichever gets the trip done soonest."""
    __slots__ = ("goal", "goals", "loaded", "dwell", "name")

    def __init__(self, goal, loaded, dwell, name):
        self.goal, self.loaded, self.dwell, self.name = goal, loaded, dwell, name
        self.goals = goal if isinstance(goal, frozenset) else frozenset((goal,))


def plan(res, rid, start, t0, legs, horizon=None, heading=None, apart=False):
    """Fastest collision-free plan through every leg, ending parked at the last goal.

    Returns a list of steps (kind, node_from, node_to, t_start, t_end, leg_index)
    where kind is 'wait', 'turn', 'move' or a leg name ('lift', 'pick', 'lower').
    Returns None if no plan exists within `horizon` ticks (default: 10 minutes).

    With `heading` (which way the robot faces now) every turn takes time, including
    the first turn of each leg and turning around. Without it, see the top of this file.
    `apart`: don't turn with a pod next to another robot that does (needs `heading`).
    """
    horizon = horizon or to_ticks(600)
    n_legs = len(legs)
    rest = [0] * (n_legs + 1)
    for i in range(n_legs - 1, -1, -1):
        rest[i] = legs[i].dwell + (rest[i + 1] if i + 1 < n_legs else 0)
        if i + 1 < n_legs:
            onward = lower_bound(legs[i + 1].goal, legs[i + 1].loaded)
            rest[i] += min(onward.get(g, 1 << 20) for g in legs[i].goals)
    bounds = [lower_bound(L.goal, L.loaded) for L in legs]
    taken = {}                                  # node -> Reservations.taken() from t0 on

    def busy(node):
        if node not in taken:
            taken[node] = res.taken(node, rid, t0)
        return taken[node]

    t_max = t0 + horizon
    start_state = (0, start, heading, t0)       # third: the heading, or just the axis
    seen = {start_state: None}
    pq = [(t0 + bounds[0].get(start, 1 << 20) + rest[0], -t0, 0, start_state)]
    tie = 0
    while pq:
        _, _, _, state = heapq.heappop(pq)
        leg, n, ax, t = state
        L = legs[leg]
        succ = []
        here = busy(n) >> (t - t0)              # bit k: somebody else needs this node k ticks from now

        if n in L.goals and not here & ((1 << L.dwell) - 1) and not (
                L.name == "pick" and busy(PICKER) >> (t - t0) & ((1 << L.dwell) - 1)):
            if leg == n_legs - 1:
                if not here >> L.dwell:
                    # done: rebuild the plan
                    steps = [(L.name, n, n, t, t + L.dwell, leg)]
                    s = state
                    while seen[s] is not None:
                        s, step = seen[s]
                        steps.append(step)
                    return steps[::-1]
            else:
                succ.append(((leg + 1, n, None if heading is None else ax, t + L.dwell), (L.name, n, n, t, t + L.dwell, leg)))

        if t + 1 <= t_max and not here & 1:
            succ.append(((leg, n, ax, t + 1), ("wait", n, n, t, t + 1, leg)))

        for m, c, way, line in roads(n):
            if L.loaded and m in POD_SPOTS and m not in L.goals:
                continue
            if heading is None:
                nax = line
                turn = TURN if (ax is not None and nax != ax) else 0
            else:
                nax = way
                turn = 0 if way == ax else UTURN if (way - ax) % 360 == 180 else TURN
            te = t + turn + c
            if te > t_max:
                continue
            if apart and turn and L.loaded and any(busy(k) >> (t - t0) & ((1 << turn) - 1) for k in beside(n)):
                continue
            if not here & ((1 << (turn + c)) - 1) and not busy(m) >> (t + turn - t0) & ((1 << c) - 1):
                succ.append(((leg, m, nax, te), ("move", n, m, t, te, leg, turn)))

        for ns, step in succ:
            if ns in seen:
                continue
            seen[ns] = (state, step)
            tie += 1
            nleg, nn, _, nt = ns
            heapq.heappush(pq, (nt + bounds[nleg].get(nn, 1 << 20) + rest[nleg], -nt, tie, ns))
    return None


def book_plan(res, rid, steps, apart=False):
    """Commit a plan's bookings and park the robot at its final node."""
    loaded = False
    for step in steps:
        kind, a, b, ts, te = step[:5]
        if kind in ("lift", "lower"):
            loaded = kind == "lift"
        if kind == "move":
            turn = step[6]
            res.book(rid, a, ts, te)
            res.book(rid, b, ts + turn, te)
            if apart and loaded and turn:
                for space in beside(a):
                    res.book(rid, space, ts, ts + turn)
        else:
            res.book(rid, a, ts, te)
        if kind == "pick":
            res.book(rid, PICKER, ts, te)
    last = steps[-1]
    res.park_at(rid, last[2], last[4])


def occupancy(steps):
    """(node, t0, t1) intervals a plan occupies — rebuilt straight from the steps,
    independent of the booking table, so validation can cross-check it."""
    out = []
    for step in steps:
        kind, a, b, ts, te = step[:5]
        if kind == "move":
            out.append((a, ts, te))
            out.append((b, ts + step[6], te))
        else:
            out.append((a, ts, te))
    return out
