"""Is every robot where the controller thinks it is?

Needs no OpenCV: it only compares positions. Desk calls check() a few times per second.
"""
import math

TOLERANCE = 0.4         # cells. Half a cell off is closer to another route.
TURNED = 45             # degrees
HOLD_S = 1.0            # a robot has to be off this long, as messages and pictures come late
UNSEEN_S = 5.0          # then say that the camera can't see it
STALE_S = 3.0           # no new picture for this long: the camera has stopped


class Expected:
    """Where a robot should be: anywhere on one of the `legs` [((x, y), (x, y)), ...].
    `heading` is None while it may be turning. `pod` is what it carries.
    `hidden`: it may be under a pod that stands on the floor."""

    def __init__(self, legs, heading=None, pod=None, hidden=False):
        self.legs, self.heading, self.pod, self.hidden = legs, heading, pod, hidden


def distance(point, leg):
    """From a point to the nearest spot on a leg."""
    (x, y), ((ax, ay), (bx, by)) = point, leg
    dx, dy = bx - ax, by - ay
    long = dx * dx + dy * dy
    t = min(1.0, max(0.0, ((x - ax) * dx + (y - ay) * dy) / long)) if long else 0.0
    return math.hypot(x - ax - t * dx, y - ay - t * dy)


class Watch:
    def __init__(self, on_event=None):
        self.on_event = on_event or (lambda kind, info: None)
        self.astray = {}        # robot -> "place" or "heading", what's wrong with it
        self.where = {}         # robot -> (x, y, heading) as last seen. Under a pod: heading None
        self.unseen = set()     # robots that should be visible but aren't
        self._changing = {}     # robot -> since when it has looked different from `astray`
        self._last_seen = {}

    def check(self, now, seen, expected):
        """`seen` is a tracker.Seen, `expected` {robot: Expected}."""
        for rid, want in expected.items():
            place = seen.robots.get(rid)
            if place is None and want.pod in seen.pods:     # a pod may stand on its robot any way round
                place = (*seen.pods[want.pod][:2], None)
            if place or want.hidden:
                self._last_seen[rid] = now
                self.unseen.discard(rid)
            if place is None and want.hidden:
                self._judge(now, rid, None)     # as it should be
            elif place is None:
                self._changing.pop(rid, None)
                if now - self._last_seen.setdefault(rid, now) > UNSEEN_S:
                    self.unseen.add(rid)
            else:
                self.where[rid] = place
                self._judge(now, rid, self._wrong(place, want))

    @staticmethod
    def _wrong(place, want):
        x, y, heading = place
        if min(distance((x, y), leg) for leg in want.legs) > TOLERANCE:
            return "place"
        if None not in (heading, want.heading) and abs((heading - want.heading + 180) % 360 - 180) > TURNED:
            return "heading"
        return None

    def _judge(self, now, rid, wrong):
        if wrong == self.astray.get(rid):
            self._changing.pop(rid, None)
        elif now - self._changing.setdefault(rid, now) >= HOLD_S:
            del self._changing[rid]
            if wrong:
                self.astray[rid] = wrong
                x, y, heading = self.where[rid]
                self.on_event("astray", {"robot": rid, "wrong": wrong, "x": round(x, 2), "y": round(y, 2),
                                         "heading": None if heading is None else round(heading)})
            else:
                del self.astray[rid]
                self.on_event("on_track", {"robot": rid})
