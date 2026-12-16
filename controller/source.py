"""Orders arriving over time: random ones (Poisson), or those of an earlier run again."""
import random

from warehouse.orders import generate_orders


class PoissonSource:
    """Sends controller.add_order() random orders at `rate_per_hr`.

    At a constant rate it produces exactly the orders and arrival times of
    twin.poisson_orders() for the same seed, so live runs and twin runs can be
    compared order by order. The rate can be changed while running (0 = off)."""

    def __init__(self, clock, add_order, rate_per_hr, seed=1, limit=None):
        self.clock, self.add_order, self.limit = clock, add_order, limit
        self.times = random.Random(seed * 7919 + 13)
        self.content_seed = seed + 100_000
        self.contents = []
        self.sent = 0
        self._timer = 0             # bumping this cancels the scheduled arrival
        self.set_rate(rate_per_hr)

    def set_rate(self, rate_per_hr):
        if rate_per_hr < 0:
            raise ValueError("order rate can't be negative")
        self.rate = rate_per_hr
        self._timer += 1
        self._schedule()

    def _schedule(self):
        if self.rate > 0 and (self.limit is None or self.sent < self.limit):
            self.clock.call_later(self.times.expovariate(self.rate / 3600.0), self._arrive, self._timer)

    def _arrive(self, timer):
        if timer != self._timer:
            return
        if self.sent == len(self.contents):     # a longer list starts with the same orders
            self.contents = generate_orders(max(64, 2 * self.sent), self.content_seed)
        lines = self.contents[self.sent]
        self.sent += 1
        self._schedule()
        self.add_order(lines)


class ReplaySource:
    """Sends the given orders, a list of (seconds, lines), at the given times."""

    def __init__(self, clock, add_order, orders):
        self.add_order, self.sent = add_order, 0
        for t, lines in orders:
            clock.call_later(t - clock.now(), self._arrive, lines)

    def _arrive(self, lines):
        self.sent += 1
        self.add_order(lines)
