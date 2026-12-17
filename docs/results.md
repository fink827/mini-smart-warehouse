# Results in detail

Every number here comes from simulation. Robot timings are estimates in `warehouse/config.py` until the first robot is measured, so expect the sizes to change. The [README](../README.md) has the short version, and [twin-lab.html](twin-lab.html) has charts and a replay (download it and open it in a browser).

Run the commands from the project folder with the virtual environment active ([how to set it up](../README.md#run-it-yourself)). Each experiment uses fixed random seeds, so you get the same numbers.

| Command | What it reproduces |
| --- | --- |
| `python -m experiments.slotting` | First result |
| `python -m experiments.batching` | Second result |
| `python -m experiments.audit` | Third result: impossible events in the original twin |
| `python -m experiments.fidelity` | Third result: both twins, 1 to 4 robots |
| `python -m experiments.spread` | Fourth result |
| `python -m experiments.streaming` | Fifth result, 2 robots (over an hour on 3 cores) |
| `python -m experiments.fleet4` | Fifth result, 4 robots |
| `python -m experiments.station` | Sixth result |
| `python -m experiments.shelf` | Seventh result (about 5 min) |
| `python -m experiments.control` | Eighth result (about 10 min); `--slow` uses the old robot timings |
| `python -m warehouse.validate` | Independent check for collisions and shared pods |
| `python -m experiments.export_replay`, then `python -m experiments.build_page` | `docs/twin-lab.html`, from the saved results of the others |

## How the twins count turns

A robot has to turn to face its next tape segment, including at the start of a trip and when it turns around under a pod or at the station. The first versions of both twins charged time only for turns in the middle of a route: the first turn of each leg and every U-turn were free. Since December 2026 every turn takes time in both twins, as it does on the real floor and in the live controller. That made the simulated warehouse 12 to 14% slower at the time and changed some of the conclusions. Pass `real_turns=False` to `sim.run`, `twin.run_static` or `twin.run_stream` to get the original model back.

## Robot timings

On 17 December 2026 the estimates in `warehouse/config.py` changed, and every result below was rerun. The firmware now drives at 250 mm/s instead of 120, accelerates and turns faster, and lifts in 0.6 s. The chosen gearmotors can do about 650 mm/s at 6 V without load, and in simulated physics robots with wrong wheel sizes, uneven motors and noisy sensors never lost the line at the new speed.

| Seconds | Before | Now | Firmware on simulated physics |
| --- | ---: | ---: | ---: |
| Drive one cell (160 mm) | 1.6 | 0.8 | 0.66 |
| Quarter turn | 1.2 | 1.6 | 1.29 |
| Turn around | 2.4 | 2.4 | 2.05 |
| Lift a pod | 2.0 | 1.6 | 1.17 |
| Lower a pod | 2.0 | 1.6 | 1.37 |

The right-hand column is what `controller.calibrate` measures on the simulated robots, including starting and stopping. The values in use are 17 to 37% slower than that, to leave room for a real floor. (The old quarter turn was too optimistic.) They stay estimates until robot 1 is measured.

Results 1 to 6 use the first station design, with one pick point, unless they say otherwise. The eighth result covers the current design.

## First result: slotting

Where you store items matters. **ABC slotting** puts the most-ordered items in the pods closest to packing; the alternative is random placement.

Simulated on the original twin with 50 orders, 2 robots and 5 paired replications (re-checked on the traffic-aware twin in the third result: at 2 robots the gain is +27%):

| Metric | Random slotting | ABC slotting | Change |
| --- | ---: | ---: | ---: |
| Throughput (orders/hr) | 118.1 ± 3.0 | 161.7 ± 9.4 | **+37%** |
| Robot travel per order (grid cells) | 29.2 ± 1.3 | 14.5 ± 1.4 | **−50%** |
| Average order completion (min) | 13.2 ± 1.1 | 9.8 ± 1.4 | **−26%** |

± values are 95% confidence intervals. All three differences are statistically significant (paired t-test, 5% level). Robot timings are estimates until the first robot is measured; the physical runs will test whether the predicted gain holds.

## Second result: order batching

If several orders need the same pod, one trip can serve all of them. With ABC slotting, 50 orders, 2 robots and 5 paired replications:

| Batch size | Throughput (orders/hr) | Pod trips per order | Avg order completion (min) |
| ---: | ---: | ---: | ---: |
| 1 (no batching) | 161.7 | 1.5 | 9.8 |
| 2 | 180.6 (+12%) | 1.3 | 8.8 |
| 3 | 196.2 (+21%) | 1.2 | 8.1 |
| 5 | 224.0 (+39%) | 0.9 | 7.1 |

Every change from batch size 1 is statistically significant. Combined with ABC slotting, batches of 5 raise throughput by 90% over the random, unbatched baseline (118.1 → 224.0 orders/hr).

One limit of this test: all 50 orders are released at once, so no order ever waits for batch-mates. Experiment 3 below tests batching with orders arriving over time.

## Third result: the first twin was too optimistic, and it gets worse with more robots

The original twin (`warehouse/sim.py`) treats robots as timers, not objects. An audit (`python -m experiments.audit`) that replays its exact logic found, over 5 runs with 2 robots and ABC slotting:

- 33 times a pod was "held" by two robots at once (equal to 9% of the trip count)
- 26 times two robots occupied the same tape intersection
- 100 times two robots sat on the packing point together

With 4 robots, shared-pod events number 30% of the trip count. None of that can happen on the real floor.

The **traffic-aware twin** (`warehouse/twin.py` + `warehouse/fleet.py`) fixes this. A fleet manager plans each trip through space *and* time with a reservation table:

- one robot per tape intersection per 0.4 s tick
- a robot crossing a tape segment books both ends, so robots can't swap places or tailgate
- one robot per pod
- the pick point sits on the column-6 tape, so traffic along column 6 passes through it, and no robot may stand half a cell from a robot that is picking

Waiting is a legal move, so queueing at packing happens on its own. An independent checker (`python -m warehouse.validate`) rebuilds every path from the plan log and finds zero violations. Mutation tests show it catches robot collisions and the pick-point shortcut described next; a planner without pod locking stops with a deadlock error instead. (A code review caught that an early version of the planner let robots cut past a robot at the pick point. It's fixed, the checker now tests for it, and every number below comes from the fixed version.)

Same orders, same timings, 20 paired replications (`python -m experiments.fidelity`):

| Robots | ABC throughput, original twin | ABC throughput, traffic-aware twin | Original over-predicts by | ABC gain over random (traffic-aware) |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 87.1 | 89.7 | −2.9% | +39% ± 4% |
| 2 | 167.6 | 155.6 | +7.7% | +27% ± 3% |
| 3 | 239.8 | 177.1 | +36% | +5% ± 3% |
| 4 | 296.0 | 178.1 | **+67%** | **−5% ± 3%** |

At 1 robot the two twins agree within 4%, which validates the timing model; the new one is slightly faster because it picks routes that need fewer turns, while the original takes the shortest route by distance. At 2 robots the slotting result holds, at a smaller size. With more robots the original twin badly overstates both throughput and the value of ABC slotting: with one pick point, a 4th robot adds almost nothing, and ABC is even slightly worse than random placement unless orders are batched. (With the current station and controller ABC is clearly best again: see the eighth result.)

**Why:** two bottlenecks the original twin can't see. ABC puts the three best sellers in the single pod closest to packing (B4), which is needed on 42% of trips, and only one robot can hold it. And every pick blocks column 6. With 4 robots on ABC, robots spend 17% of their time yielding in traffic (mostly near packing) and 25% idle because the pod they need is out.

## Fourth result: with more robots, spread the fast movers out (unless you batch)

A new slotting policy, `spread:W`, deals the fast movers round-robin across the W pods closest to packing instead of filling the closest pod first (`spread:1` is plain ABC). Throughput change vs plain ABC, no batching, 20 paired replications (`python -m experiments.spread`):

| Robots | Best W (point estimate) | Gain at that W (traffic-aware twin) | Original twin's prediction at that W |
| ---: | ---: | ---: | ---: |
| 2 | 1 (plain ABC) | — | — |
| 3 | 3 | +5.4% ± 2.6% | −2.9% |
| 4 | 6 | **+10.1% ± 2.1%** | −4.9% |

The best width is only a point estimate: at 3 robots W = 3 to 6 and at 4 robots W = 3 to 16 give nearly the same. The original twin points the wrong way: it says spreading always hurts, because it can't see the pod bottleneck. With batches of 5, plain ABC is best again at every fleet size, since batching already relieves the hot pod. With orders arriving over time and pooling (below), spreading is also slightly slower than plain ABC (4 robots: +0.03 ± 0.02 min average response at 180 orders/hr). So: pool, and keep ABC.

## Fifth result: batching with orders arriving over time (Experiment 3)

Orders arrive at random (Poisson) over a 4-hour shift; a 30-minute warm-up is dropped; 10 paired replications per point; 2 robots, ABC slotting (`python -m experiments.streaming`). Response time is arrival to last item picked. Seven release policies:

- **No batching**: release each order immediately
- **Batch of k**: hold orders until k have arrived
- **Every T s**: release whatever has arrived every T seconds
- **Pool at the pod**: release immediately; if a trip to the same pod is still waiting for a robot, add the new lines to it

| Policy | Stable up to | 95% of orders within 5 min | Mean response at 120 orders/hr |
| --- | ---: | ---: | ---: |
| No batching | 120/hr | up to 120/hr | 1.16 min |
| Batch of 3 | 180/hr | 80–150/hr | 1.36 min |
| Batch of 5 | 210/hr | 80–180/hr | 1.92 min |
| Every 30 s | 150/hr | up to 150/hr | 1.04 min |
| Every 60 s | 210/hr | up to 180/hr | 1.23 min |
| Every 120 s | 240/hr | up to 210/hr | 1.83 min |
| **Pool at the pod** | **600/hr+** | **up to 360/hr** | **0.72 min** |

Rates tested: 40 to 600 orders/hr. "Stable" means the queue stays bounded in at least 8 of 10 runs; "+" means still stable at the highest rate tested.

- **Pooling is never slower than no batching** (paired difference at 120/hr: −0.44 ± 0.14 min; at 40/hr −0.01 min) and holds the 5-minute service level to 3× the order rate.
- **Fixed batches show the predicted trade-off.** At 40 orders/hr a batch of 5 makes the average order wait 3.78 min instead of 0.45, because it sits waiting for batch-mates. That's why fixed batches miss the 5-minute target at low volume.
- **Pooling batches automatically:** 1.48 trips per order at 40/hr, falling to 0.62 at 300/hr, as more new lines find a trip already waiting.
- **It is not free at extreme rates.** Pooling never runs out of robots, because a busier floor just means fuller trips, but at 600/hr a trip serves about 6 orders and the average order waits 6.9 min. The twin also assumes a bin never runs out of stock, so very large trips are optimistic.

### Experiment 3 with 4 robots

Same method, 4 robots, 5 paired replications of a 2-hour shift, rates 180 to 420 orders/hr (`python -m experiments.fleet4`):

| Release | Station · slotting | 95% within 5 min up to | Mean response at 300/hr |
| --- | --- | ---: | ---: |
| No batching | aisle · ABC | at no tested rate | unstable |
| No batching | aisle · spread over 3 | at no tested rate | unstable |
| No batching | bay · ABC | at no tested rate | unstable |
| No batching | column · ABC | 240/hr | unstable |
| Pooling | aisle · ABC | 420/hr+ | 1.42 min |
| Pooling | aisle · spread over 3 | 420/hr+ | 1.49 min |
| Pooling | bay · ABC | 420/hr+ | 1.42 min |
| **Pooling** | **column · ABC** | **420/hr+** | **0.65 min** |

The sixth result explains the stations. With one pick point (aisle or bay) and no batching, 4 robots can't meet the 5-minute target even at 180 orders/hr (lower rates weren't tested): extra robots mostly add congestion at packing. Pooling fixes that, and the two one-point stations are then nearly tied. Letting robots stop anywhere on column 6 cuts the average by another 0.36 ± 0.03 min at 180/hr and 1.32 ± 0.11 min at 420/hr, about half.

## Sixth result: let robots stop anywhere along the packing side

The first design had one pick point on the column-6 tape (**aisle**). While a robot is picking there, nobody else can use that stretch of column 6 or wait right beside it, so the picker stands idle while one robot leaves and the next one drives up. Two alternatives:

- **bay**: one pick point one cell east of column 6. Every trip takes a short detour, but column 6 stays open.
- **column**: robots stop at any of the six intersections of column 6. There is still one picker, who takes one pod at a time, but the next pods are already there.

Throughput against the aisle station, 50 orders, ABC slotting, 20 paired replications (`python -m experiments.station`):

| Robots | Bay, no batching | Bay, batches of 5 | Column, no batching | Column, batches of 5 |
| ---: | ---: | ---: | ---: | ---: |
| 1 | −2.1% ± 0.6% | −5.8% ± 0.4% | **+23.3% ± 0.3%** | **+21.5% ± 0.3%** |
| 2 | −1.6% ± 1.4% | −6.2% ± 0.5% | **+32.3% ± 1.3%** | **+24.8% ± 0.7%** |
| 3 | +3.1% ± 1.4% | −1.8% ± 0.9% | **+42.2% ± 1.6%** | **+33.6% ± 1.8%** |
| 4 | +6.0% ± 0.6% | −0.2% ± 0.6% (tie) | **+42.0% ± 1.6%** | **+40.1% ± 1.5%** |

Even one robot gains, because it stops at the nearest row instead of driving to the middle of the column. The column station needs no extra tape, only room for the picker to reach all 80 cm of that side. It is now the default in the live controller. This table doesn't count the picker's own movement between rows; the eighth result does.

## Seventh result: get ready early, and keep the best sellers at the station

Two changes at the packing station, tested with the live controller and virtual robots whose timing varies (`python -m experiments.shelf`):

- **Early setup**: the dashboard shows which pod comes next and what to take from it, so a picker with nothing to do can do 2 of the 4 seconds of fixed work per pod before it arrives.
- **Station shelf**: the 3 or 6 best sellers sit on a small shelf next to the picker and never need a robot. The picker takes them when no pod is waiting, or when an order for the shelf is older than the waiting pod's oldest. Each item taken costs 1 extra second for restocking.

Average response time (order arrival to last item picked), 12 paired replications of 600 orders:

| | 2 robots, 150 orders/hr | 4 robots, 300 orders/hr |
| --- | ---: | ---: |
| Neither | 31.9 s | 35.6 s |
| Early setup | 26.9 s (−16% ± 1%) | 32.2 s (−10% ± 2%) |
| Early setup + 3 products on the shelf | 23.3 s (−27% ± 1%) | 39.8 s (**+12% ± 6%**) |
| Early setup + 6 products on the shelf | 21.0 s (−34% ± 1%) | 38.3 s (+7% ± 7%, a tie) |

**Use the shelf with 2 robots, not with 4.** With 2 robots the picker has time to spare. With 4 robots and the current station, the picker is the limit: picking each best seller by hand from the shelf takes longer than picking many of them from one pod. (With the old station the shelf helped there too, because the picker was often waiting.) The 2 seconds of setup and 1 second of restocking are assumptions until they are measured, and the model never lets the shelf run out. Results 1 to 6 don't include either change.

## Eighth result: the station and the controller together

Three changes to how the live controller runs the floor, tested with virtual robots that are uneven, stall and lose their Wi-Fi now and then (`python -m experiments.control`):

1. **Pick anywhere on column 6** (sixth result). Here the picker also needs 0.25 s per cell to move to the next pod.
2. **Add items during a pick.** A new order for a pod that is being picked right now joins that pick. Before, it needed another trip.
3. **Most valuable trip first.** A free robot takes the trip that finishes the most orders per second of work, and trips gain priority as their orders get older. Before, it took the oldest trip.

Average response time (order arrival to last item picked), each row adding to the one above, 20 paired replications of 300 orders, all at the new robot speed:

| | 2 robots, 150/hr | 2 robots, 240/hr | 4 robots, 300/hr | 4 robots, 420/hr |
| --- | ---: | ---: | ---: | ---: |
| First design | 55.1 s | 98.2 s | 86.7 s | 156.9 s |
| + pick anywhere on column 6 | 34.9 s | 59.0 s | 46.4 s | 88.9 s |
| + add items during a pick | 32.9 s | 52.4 s | 38.9 s | 71.7 s |
| + most valuable trip first | **31.7 s** | **49.4 s** | **39.3 s** | **66.6 s** |
| Change | −42% ± 2% | −49% ± 2% | −54% ± 2% | −57% ± 3% |
| 95% of orders within, before → after | 123 → 75 s | 191 → 120 s | 168 → 90 s | 285 → 155 s |

No run had a collision or a pod shared by two robots.

Every row keeps two loaded robots from turning side by side, because the corners of two 120 mm pods would hit. In 64 other paired runs that rule made the average order about 2% slower.

- **The gain doesn't depend on the faster robots.** With the old timings (`--slow`) the same changes cut the average by 48, 52, 61 and 61%. Those timings start from 86, 162, 117 and 208 s, so faster robots and the new control together cut the average by 63 to 69%.
- **All six spots are worth having.** With only the middle four, the average is 9 to 20% higher than with all six; with two, 30 to 46% higher.
- **ABC slotting stays.** With the new station and controller, random placement makes the average order 51 to 81% slower in all four cases, also with 4 robots.
- **It holds up when the assumptions are worse.** In a smaller check, before the turning rule, a picker who needs 1 s per cell instead of 0.25 still left the average 43 to 47% lower. With much rougher robots (frequent stalls of up to 2 minutes and dropped messages) it was 55 to 61% lower.
- **Tried and dropped, no confirmed gain:** extra parking spots beside the station, turning pods around, keeping a popular pod at the station, letting the picker choose which pod to take first, spreading the best sellers over several pods, and standing the pods in long rows instead of four blocks (slightly better with 2 robots, 5 to 8% worse with 4).

The limits: the virtual picker never makes a mistake, robots never run out of battery, and the bins never run empty.

## Checking the twin against live runs

Every live run is logged in `logs/`: each order, trip, robot action and pick. `python -m controller.compare` replays the newest log, with the same orders arriving at the same moments, and puts what happened next to two predictions:

- **Twin**: `warehouse/twin.py` with pooling, the model behind results 1 to 6. It knows the station in use, but not early setup, adding items to a trip that is already on its way or being picked, the most-valuable-first rule or the station shelf.
- **Perfect run**: the live controller itself, with robots and a picker that keep exactly to `config.py`. It knows everything the live controller does.

The report shows response times, pod visits, and how long driving, lifting, lowering and picking really took compared to `config.py`. It also splits the twin's miss into two parts, because they can cancel out: the live controller is smarter than the twin, while real robots are slower than `config.py`. A twin that matches for that reason isn't right, so judge the model by the perfect run once `config.py` has measured timings. After calibrating, run the comparison on an old log again: it uses the new timings.

For a clean comparison, aim for 30 orders or more. At the end set the order rate to 0, wait until every order is finished, then press Ctrl+C. Time during which the dashboard was paused is left out.

So far this has only been tried with virtual robots.
