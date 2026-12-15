"""Simulated time and real time. Everything else only uses now() and call_later(), so it
doesn't know whether it's running in a test (hours in a few seconds) or live."""
import asyncio
import heapq


class SimClock:
    def __init__(self):
        self._now, self._heap, self._n = 0.0, [], 0

    def now(self):
        return self._now

    def call_later(self, delay, fn, *args):
        """Run fn(*args) `delay` seconds from now."""
        self._n += 1
        heapq.heappush(self._heap, (self._now + max(0.0, delay), self._n, fn, args))

    def step(self):
        """Jump to the next scheduled call and run it. False if nothing is scheduled."""
        if not self._heap:
            return False
        self._now, _, fn, args = heapq.heappop(self._heap)
        fn(*args)
        return True


class LiveClock:
    """Real time on the running asyncio loop. speed=5 makes everything run 5x faster
    than life, which only makes sense with virtual robots."""

    def __init__(self, speed=1.0):
        self.loop, self.speed = asyncio.get_running_loop(), speed
        self._start = self.loop.time()

    def now(self):
        return (self.loop.time() - self._start) * self.speed

    def call_later(self, delay, fn, *args):
        self.loop.call_later(max(0.0, delay) / self.speed, fn, *args)
