# Mini Smart Warehouse

**A tabletop autonomous fulfillment center: small robots carry shelf pods to a packing station, and a digital twin finds the best way to run it.**

![Robot R1 fetching a pod and delivering it to the packing station](docs/demo.gif)

*Concept animation of the planned system. The physical build is in progress.*

---

## The idea

Large fulfillment centers don't send people walking to shelves. Robots bring the shelves to the people. This project rebuilds that system at 4 × 3 ft scale, then uses industrial engineering to make it faster:

- **Robots** (ESP32, line sensor, lift servo) follow a taped grid, drive under a shelf pod, lift it and carry it to packing.
- **A fleet manager** assigns each order to a robot and plans its route, keeping loaded robots in the aisles.
- **An overhead camera** tracks every robot with ArUco tags, and every event is logged.
- **A SimPy digital twin** predicts throughput before each physical test, then gets checked against what the real floor does. A traffic-aware version plans every robot's route in space and time, so simulated robots can't collide or share a pod, just like real ones.

## How the twins count turns

A robot has to turn to face its next tape segment, including at the start of a trip and when it turns around under a pod or at the station. The first versions of both twins charged time only for turns in the middle of a route: the first turn of each leg and every U-turn were free. Since December 2026 every turn takes time in both twins, as it does on the real floor and in the live controller. That made the simulated warehouse 12 to 14% slower and changed some of the conclusions below. Pass `real_turns=False` to `sim.run`, `twin.run_static` or `twin.run_stream` to get the original model back.

## First result: slotting

Where you store items matters. **ABC slotting** puts the most-ordered items in the pods closest to packing; the alternative is random placement.

Simulated on the original twin with 50 orders, 2 robots and 5 paired replications (re-checked on the traffic-aware twin in the third result: at 2 robots the gain holds at +39%):

| Metric | Random slotting | ABC slotting | Change |
| --- | ---: | ---: | ---: |
| Throughput (orders/hr) | 87.9 ± 1.5 | 132.4 ± 8.2 | **+51%** |
| Robot travel per order (grid cells) | 29.2 ± 1.2 | 14.5 ± 1.3 | **−50%** |
| Average order completion (min) | 17.7 ± 1.5 | 12.0 ± 1.8 | **−32%** |

± values are 95% confidence intervals. All three differences are statistically significant (paired t-test, 5% level). Robot timings are estimates until the first robot is measured; the physical runs will test whether the predicted gain holds.

## Second result: order batching

If several orders need the same pod, one trip can serve all of them. With ABC slotting, 50 orders, 2 robots and 5 paired replications:

| Batch size | Throughput (orders/hr) | Pod trips per order | Avg order completion (min) |
| ---: | ---: | ---: | ---: |
| 1 (no batching) | 132.4 | 1.5 | 12.0 |
| 2 | 147.9 (+12%) | 1.3 | 10.8 |
| 3 | 159.1 (+20%) | 1.2 | 10.0 |
| 5 | 180.5 (+36%) | 0.9 | 8.8 |

Every change from batch size 1 is statistically significant. Combined with ABC slotting, batches of 5 more than double throughput over the random, unbatched baseline (87.9 → 180.5 orders/hr).

One limit of this test: all 50 orders are released at once, so no order ever waits for batch-mates. Experiment 3 below tests batching with orders arriving over time.

## Third result: the first twin was too optimistic, and it gets worse with more robots

The original twin (`warehouse/sim.py`) treats robots as timers, not objects. An audit (`python -m experiments.audit`) that replays its exact logic found, over 5 runs with 2 robots and ABC slotting:

- 31 times a pod was "held" by two robots at once (equal to 8% of the trip count)
- 21 times two robots occupied the same tape intersection
- 82 times two robots sat on the packing point together

With 4 robots, shared-pod events number 28% of the trip count. None of that can happen on the real floor.

The **traffic-aware twin** (`warehouse/twin.py` + `warehouse/fleet.py`) fixes this. A fleet manager plans each trip through space *and* time with a reservation table:

- one robot per tape intersection per 0.4 s tick
- a robot crossing a tape segment books both ends, so robots can't swap places or tailgate
- one robot per pod
- the pick point sits on the column-6 tape, so traffic along column 6 passes through it, and no robot may stand half a cell from a robot that is picking

Waiting is a legal move, so queueing at packing happens on its own. An independent checker (`python -m warehouse.validate`) rebuilds every path from the plan log and finds zero violations. Mutation tests show it catches robot collisions and the pick-point shortcut described next; a planner without pod locking stops with a deadlock error instead. (A code review caught that an early version of the planner let robots cut past a robot at the pick point. It's fixed, the checker now tests for it, and every number below comes from the fixed version.)

Same orders, same timings, 20 paired replications (`python -m experiments.fidelity`):

| Robots | ABC throughput, original twin | ABC throughput, traffic-aware twin | Original over-predicts by | ABC gain over random (traffic-aware) |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 70.7 | 71.9 | −1.7% | +51% ± 5% |
| 2 | 137.5 | 125.2 | +9.8% | +39% ± 4% |
| 3 | 199.3 | 148.0 | +35% | +19% ± 4% |
| 4 | 252.1 | 152.0 | **+66%** | +7% ± 5% |

At 1 robot the two twins agree within 2%, which validates the timing model; the new one is 1.7% faster because it picks routes that need fewer turns, while the original takes the shortest route by distance. At 2 robots the slotting result holds, at a smaller size. With more robots the original twin badly overstates both throughput and the value of ABC slotting: a 4th robot adds only about 4 orders/hr, and at 4 robots ABC beats random by just 7%.

**Why:** two bottlenecks the original twin can't see. ABC puts the three best sellers in the single pod closest to packing (B4), which is needed on 42% of trips, and only one robot can hold it. And every pick blocks column 6. With 4 robots on ABC, robots spend 17% of their time yielding in traffic (mostly near packing) and 23% idle because the pod they need is out.

## Fourth result: with more robots, spread the fast movers out (unless you batch)

A new slotting policy, `spread:W`, deals the fast movers round-robin across the W pods closest to packing instead of filling the closest pod first (`spread:1` is plain ABC). Throughput change vs plain ABC, no batching, 20 paired replications (`python -m experiments.spread`):

| Robots | Best W (point estimate) | Gain at that W (traffic-aware twin) | Original twin's prediction at that W |
| ---: | ---: | ---: | ---: |
| 2 | 1 (plain ABC) | — | — |
| 3 | 3 | +3.0% ± 2.7% | −3.2% |
| 4 | 6 | **+7.4% ± 2.4%** | −6.3% |

The best width is only a point estimate: at 3 robots W = 2 to 6 and at 4 robots W = 3 to 8 are statistically tied, so any modest spread helps. The original twin points the wrong way: it says spreading always hurts, because it can't see the pod bottleneck. With batches of 5, plain ABC is best again at every fleet size, since batching already relieves the hot pod. With orders arriving over time and pooling (below), spreading is also slightly slower than plain ABC (4 robots: +0.07 ± 0.02 min average response at 180 orders/hr). So: pool, and keep ABC.

## Fifth result: batching with orders arriving over time (Experiment 3)

Orders arrive at random (Poisson) over a 4-hour shift; a 30-minute warm-up is dropped; 10 paired replications per point; 2 robots, ABC slotting (`python -m experiments.streaming`). Response time is arrival to last item picked. Seven release policies:

- **No batching**: release each order immediately
- **Batch of k**: hold orders until k have arrived
- **Every T s**: release whatever has arrived every T seconds
- **Pool at the pod**: release immediately; if a trip to the same pod is still waiting for a robot, add the new lines to it

| Policy | Stable up to | 95% of orders within 5 min | Mean response at 80 orders/hr |
| --- | ---: | ---: | ---: |
| No batching | 80/hr | up to 80/hr | 0.98 min |
| Batch of 3 | 120/hr | 80–120/hr | 1.66 min |
| Batch of 5 | 150/hr | 120/hr only | 2.54 min |
| Every 30 s | 120/hr | up to 120/hr | 1.06 min |
| Every 60 s | 150/hr | up to 120/hr | 1.26 min |
| Every 120 s | 180/hr | up to 150/hr | 1.84 min |
| **Pool at the pod** | **600/hr+** | **up to 240/hr** | **0.78 min** |

Rates tested: 40 to 600 orders/hr. "Stable" means the queue stays bounded in at least 8 of 10 runs; "+" means still stable at the highest rate tested. The mean-response column moved from 120 to 80 orders/hr because, with every turn timed, no batching is no longer stable at 120/hr (6 of 10 runs).

- **Pooling is never slower than no batching** (paired difference at 80/hr: −0.20 ± 0.08 min; at 40/hr −0.01 ± 0.01, a tie) and holds the 5-minute service level to 3× the order rate.
- **Fixed batches show the predicted trade-off.** At 40 orders/hr a batch of 5 makes the average order wait 3.95 min instead of 0.58, because it sits waiting for batch-mates. That's why fixed batches miss the 5-minute target at low volume.
- **Pooling batches automatically:** 1.48 trips per order at 40/hr, falling to 0.44 at 300/hr, as more new lines find a trip already waiting.
- **It is not free at extreme rates.** Pooling never runs out of robots, because a busier floor just means fuller trips, but at 600/hr a trip serves about 8 orders and the average order waits 9.7 min. The twin also assumes a bin never runs out of stock, so very large trips are optimistic.

### Experiment 3 with 4 robots

Same method, 4 robots, 5 paired replications of a 2-hour shift, rates 180 to 420 orders/hr (`python -m experiments.fleet4`):

| Release | Station · slotting | 95% within 5 min up to | Mean response at 300/hr |
| --- | --- | ---: | ---: |
| No batching | aisle · ABC | at no tested rate (unstable from 180/hr) | unstable |
| No batching | aisle · spread over 3 | at no tested rate (unstable from 180/hr) | unstable |
| No batching | bay · ABC | at no tested rate (unstable from 180/hr) | unstable |
| **Pooling** | **aisle · ABC** | **360/hr** | **2.03 min** |
| **Pooling** | aisle · spread over 3 | 360/hr | 2.07 min |
| **Pooling** | bay · ABC | 360/hr | 2.02 min |

Without batching, 4 robots can't keep up with 180 orders/hr on either layout (rates below 180 weren't tested): extra robots mostly add congestion at packing. With pooling, 4 robots stay stable at every rate tested and meet the 5-minute target up to 360/hr. The three layouts are nearly tied with pooling. The bay is 0.04 ± 0.02 min faster than the aisle station at 180/hr and statistically tied from 300/hr on; spreading is 0.07 ± 0.02 min slower at 180/hr and tied from 300/hr on.

## Sixth result: keep packing on the aisle

The pick point sits on the column-6 tape. While a robot is picking, nobody else can use that stretch of column 6 or wait right beside it. The alternative is a **bay**: the pick point one cell east of column 6, reached from (6,2) or (6,3). Every trip takes a short detour, but column 6 stays open. Throughput, 50 orders, ABC slotting, 20 paired replications (`python -m experiments.station`):

| Robots | No batching: bay vs aisle | Batches of 5: bay vs aisle |
| ---: | ---: | ---: |
| 1 | −4.0% ± 0.3% | −5.7% ± 0.2% |
| 2 | −2.4% ± 0.6% | −5.4% ± 0.5% |
| 3 | +0.7% ± 1.1% (tie) | −3.4% ± 0.8% |
| 4 | **+2.5% ± 0.8%** | −0.0% ± 0.9% (tie) |

Every difference is statistically significant except the two marked as ties. With your current 2 robots, keep the station on the aisle. Without batching the bay wins only at 4 robots, and by less than before: leaving a bay costs a U-turn, which the first version of the twin didn't charge. With batches of 5 the bay never wins at up to 4 robots. With pooling it was tested only at 4 robots, where it is about tied with the aisle station (previous table). Practical takeaway for the build: keep the station on the aisle. Mounting it so it can slide one cell (about 16 cm) east is cheap insurance for a 4-robot fleet that doesn't pool, but it is no longer worth planning around. The tape grid spans about 96 cm of the board's 122 cm width, so check the margin when you lay out the tape.


## Seventh result: get ready early, and keep the best sellers at the station

Two changes at the packing station, tested with the live controller and virtual robots whose timing varies (`python -m experiments.shelf`):

- **Early setup**: the dashboard shows which pod comes next and what to take from it, so a picker with nothing to do can do 2 of the 4 seconds of fixed work per pod before it arrives.
- **Station shelf**: the 3 or 6 best sellers sit on a small shelf next to the picker and never need a robot. The picker takes them when no pod is waiting. Each item taken costs 1 extra second for restocking.

Average response time (order arrival to last item picked), 12 paired replications of 600 orders:

| | 2 robots, 150 orders/hr | 4 robots, 300 orders/hr |
| --- | ---: | ---: |
| Neither | 83 s | 124 s |
| Early setup | 72 s (−13% ± 2%) | 90 s (−27% ± 3%) |
| Early setup + 3 products on the shelf | 42 s (−49% ± 2%) | 72 s (−42% ± 3%) |
| Early setup + 6 products on the shelf | 32 s (−62% ± 2%) | 56 s (−55% ± 2%) |

With 4 robots, 3 products on the shelf improve the average but not the slowest 5% of orders (95th percentile 174 s, against 167 s with early setup alone). The 2 seconds of setup and 1 second of restocking are assumptions until they are measured, and the model never lets the shelf run out. Results 1 to 6 don't include either change.

## Checking the twin against live runs

Every live run is logged in `logs/`: each order, trip, robot action and pick. `python -m controller.compare` replays the newest log, with the same orders arriving at the same moments, and puts what happened next to two predictions:

- **Twin**: `warehouse/twin.py` with pooling, the model behind results 1 to 6. It doesn't know early setup, late pooling (adding items to a trip that is already on its way) or the station shelf.
- **Perfect run**: the live controller itself, with robots and a picker that keep exactly to `config.py`. It knows everything the live controller does.

The report shows response times, pod visits, and how long driving, lifting, lowering and picking really took compared to `config.py`. It also splits the twin's miss into two parts, because they can cancel out: the live controller is smarter than the twin, while real robots are slower than `config.py`. A twin that matches for that reason isn't right, so judge the model by the perfect run once `config.py` has measured timings. After calibrating, run the comparison on an old log again: it uses the new timings.

For a clean comparison, aim for 30 orders or more. At the end set the order rate to 0, wait until every order is finished, then press Ctrl+C. Time during which the dashboard was paused is left out.

So far this has only been tried with virtual robots.

## Overhead camera

A camera above the board checks that every robot is where the controller thinks it is. The dashboard warns when a robot is more than 0.4 cells (64 mm) off its route, or stands facing the wrong way, for a second. It only warns: robots keep driving until you press Pause.

It uses printed ArUco markers ([docs/markers.pdf](docs/markers.pdf)):

| Markers | Where |
| --- | --- |
| 4 corners | On the board: 80 mm outside columns 0 and 6, halfway between rows 0 and 1 (top) and rows 4 and 5 (bottom) |
| 1 per robot | On top, centred above the wheel axle, "FRONT" towards the front |
| 1 per pod | On top, in the middle. A pod hides the robot under it, so the pod's marker stands in for a robot that carries one |

The corner markers show how the board lies in the picture. Raised markers look shifted away from the middle (a pod near the edge by almost half a cell); knowing the camera's height corrects that.

Setting it up:

1. `pip install -r requirements-camera.txt` (OpenCV, about 100 MB; nothing else needs it)
2. Print the sheet at 100% and check its 100 mm line with a ruler. Cut along the gray lines and keep the white border: the camera needs it.
3. Measure the four values under "Overhead camera" in `warehouse/config.py`.
4. `python -m camera.check` takes a picture and says what it sees. In `results/camera-check.jpg`, the green lines must lie on the tape.
5. `python -m controller.live --camera 0`

In drawn pictures of the board the positions are right to within 4 mm. In 16 simulated hours with uneven speeds, stuck robots and about 1,500 lost connections there was no false alarm. It hasn't seen a real board yet, and lens distortion isn't corrected.

## Run the simulation

Requires Python 3.10+.

```bash
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
pip install -r requirements.txt

python -m warehouse.layout         # floor map and an example route
python -m experiments.slotting     # the slotting experiment
python -m experiments.slotting --robots 3 --orders 200
python -m experiments.batching     # the batching experiment

python -m experiments.audit        # count impossible events in the original twin
python -m warehouse.validate       # physics check of the traffic-aware twin
python -m experiments.fidelity     # experiments 1-2 on both twins, 1-4 robots
python -m experiments.spread       # congestion-aware slotting sweep
python -m experiments.streaming    # experiment 3 (about 25 min on 2 cores)
python -m experiments.streaming --part fleet
python -m experiments.station    # aisle vs bay packing station
python -m experiments.shelf        # early setup and the station shelf (about 5 min)
python -m experiments.export_replay && python -m experiments.build_page   # docs/twin-lab.html

python -m controller.live --virtual --dashboard            # run it live: you are the picker
python -m controller.live --virtual --dashboard --shelf 3  # with the 3 best sellers on a shelf

python -m controller.live --virtual --dashboard --camera virtual --push 20   # a virtual camera sees robot 0 get pushed
python -m controller.compare                               # the newest live run vs the twin
python -m controller.compare logs/*.jsonl                  # all runs, one line each

python -m unittest discover tests  # tests
```

Open `docs/twin-lab.html` in a browser for a side-by-side replay of both twins and charts of every result.

## How the code is organized

| Path | Purpose |
| --- | --- |
| `warehouse/config.py` | Layout, robot timings and demand settings |
| `warehouse/layout.py` | The tape grid as a graph and aisle-aware route planning |
| `warehouse/orders.py` | Pareto-style demand, order generation, slotting policies |
| `warehouse/sim.py` | Original SimPy model (robots as timers; kept for comparison) |
| `warehouse/fleet.py` | Fleet manager: space-time route planning with a reservation table |
| `warehouse/twin.py` | Traffic-aware twin: pod locking, dispatching, static or streaming orders, release policies |
| `warehouse/validate.py` | Independent physics checker for traffic-aware runs |
| `experiments/slotting.py` | Random vs ABC slotting with confidence intervals |
| `experiments/batching.py` | Batch sizes 1, 2, 3 and 5, each compared with no batching |
| `experiments/audit.py` | Finds collisions and shared pods in the original twin |
| `experiments/fidelity.py` | Experiments 1 and 2 on both twins, 1 to 4 robots |
| `experiments/spread.py` | Congestion-aware slotting sweep |
| `experiments/streaming.py` | Experiment 3: release policies under Poisson arrivals |
| `experiments/station.py` | Packing station on the aisle vs in a side bay |
| `experiments/shelf.py` | Early setup and a shelf for the best sellers at the station |
| `experiments/export_replay.py`, `build_page.py` | Build the interactive results page |
| `controller/compare.py` | Replays a live run on the twin and reports predicted vs actual |
| `camera/markers.py`, `docs/markers.pdf` | The camera's markers and the sheet to print them |
| `camera/tracker.py`, `camera/watch.py` | Positions from a picture; which robots aren't where they should be |
| `camera/feed.py`, `camera/check.py` | Real and virtual camera; the setup check |
| `tests/test_twin.py` | Planner, twin and slotting tests |

## Roadmap

- [x] Floor layout, route planner and order generator
- [x] SimPy digital twin
- [x] Experiment 1: slotting
- [x] Experiment 2: order batching
- [x] Traffic-aware twin: collision-free route planning and pod locking
- [x] Experiment 3: batching with orders arriving over time
- [x] Congestion-aware slotting
- [ ] Build robot 1 and calibrate the twin with measured timings
- [ ] Overhead camera tracking and live dashboard
- [ ] Second robot, running the fleet manager's planned routes
- [ ] Packing bay layout (only if a 4th robot runs without batching)
- [ ] Physical experiments vs simulation predictions

## Tech

Python · SimPy · ESP32 (Arduino) · MQTT · OpenCV · Grafana

---

An Industrial & Systems Engineering project at the University of Florida.
