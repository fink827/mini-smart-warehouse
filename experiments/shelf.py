"""Getting ready for the next pod, and keeping the best sellers on a shelf at the station.

    python3 -m experiments.shelf              # about 5 minutes on 8 cores
    python3 -m experiments.shelf --seeds 4 --orders 200

Runs the live controller (controller/simulate.py) with virtual robots whose timing varies.
Every case sees the same orders at the same times. Response time is from an order's arrival
to its last item being picked; the first tenth of the orders is left out (warm-up).
"""
import argparse
import os
import statistics
from concurrent.futures import ProcessPoolExecutor
from itertools import product

from controller.simulate import run
from controller.virtual import Noise

LOADS = ((2, 150), (4, 300))        # robots, orders per hour
CASES = (("no early setup, no shelf", dict(early_setup=False)), ("early setup", {}),
         ("early setup + 3 on the shelf", dict(shelf=3)), ("early setup + 6 on the shelf", dict(shelf=6)))
T95 = {3: 4.303, 4: 3.182, 5: 2.776, 6: 2.571, 8: 2.365, 10: 2.262, 12: 2.201, 20: 2.093}


def one(job):
    (robots, rate), (_, options), seed, n_orders = job
    r = run(robots, n_orders, rate, seed, noise=Noise(0.25, 0, drops_per_hr=0), **options)
    if r["collisions"] or r["shared_pods"] or r["problems"]:
        raise RuntimeError(f"invalid run: {job}")
    resp = sorted(o["picked"] - o["arrive"] for i, o in r["controller"].orders.items() if i >= n_orders // 10)
    return statistics.mean(resp), resp[int(0.95 * (len(resp) - 1))], 100 * r["trips"] / n_orders


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seeds", type=int, default=12, choices=sorted(T95))
    ap.add_argument("--orders", type=int, default=600)
    ap.add_argument("--workers", type=int, default=os.cpu_count())
    a = ap.parse_args()
    jobs = list(product(LOADS, CASES, range(1, a.seeds + 1), [a.orders]))
    with ProcessPoolExecutor(a.workers) as pool:
        out = dict(zip(((j[0], j[1][0], j[2]) for j in jobs), pool.map(one, jobs)))
    for load in LOADS:
        print(f"\n{load[0]} robots, {load[1]} orders/hr: average response, change (95% CI), 95th percentile, "
              f"pod trips per 100 orders")
        for name, _ in CASES:
            rows = [out[load, name, s] for s in range(1, a.seeds + 1)]
            change = [100 * (x[0] / out[load, CASES[0][0], s][0] - 1) for s, x in enumerate(rows, 1)]
            mean, p95, trips = (statistics.mean(c) for c in zip(*rows))
            ci = T95[a.seeds] * statistics.stdev(change) / a.seeds ** 0.5
            print(f"  {name:30}{mean:6.1f} s  {statistics.mean(change):+6.1f}% ± {ci:.1f}  {p95:6.1f} s  {trips:5.1f}")


if __name__ == "__main__":
    main()
