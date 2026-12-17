# Mini Smart Warehouse

[![tests](https://github.com/fink827/mini-smart-warehouse/actions/workflows/tests.yml/badge.svg)](https://github.com/fink827/mini-smart-warehouse/actions/workflows/tests.yml)

**A tabletop robot warehouse: small robots carry shelf pods to a packing station, and a digital twin finds the best way to run it.**

![Robot R1 fetching a pod and delivering it to the packing station](docs/demo.gif)

*Concept animation. The software runs today with virtual robots; the physical robots aren't built yet.*

## The idea

Large fulfillment centers don't send people walking to shelves. Robots bring the shelves to the people. This project rebuilds that system on a 4 × 3 ft board and uses industrial engineering to make it faster.

- **Robots** follow black tape on a 7 × 6 grid, drive under one of 16 shelf pods, lift it and carry it to packing.
- **A fleet controller** on a laptop groups orders into trips, plans collision-free routes and sends them to the robots over Wi-Fi.
- **A dashboard** shows the floor live and tells the picker what to take from each pod.
- **An overhead camera** checks that every robot is where the controller thinks it is.
- **A digital twin** tests ideas in simulation first, and is then compared with what really happened.

## Where it stands

| Part | Status |
| --- | --- |
| Digital twin and seven experiments | Done |
| Live fleet controller, dashboard, virtual robots | Done, runs in real time with virtual robots |
| Robot firmware (ESP32) | Written, compiles for the board, tested against simulated physics. Not yet run on a robot |
| Calibration, and comparing live runs with the twin | Done, tried with virtual robots only |
| Overhead camera | Done, tested on drawn pictures of the board. Not yet used with a real camera |
| Physical robots, pods and board | Next |

## What the twin found

All of this is simulated, with estimated robot timings until the first robot is measured.

| Question | Answer |
| --- | --- |
| Where should the best sellers go? | In the pods closest to packing (ABC slotting): **39% more orders per hour** than random placement with 2 robots |
| How should orders be batched? | By pooling: new items join a trip to the same pod that is still waiting for a robot. 2 robots then finish 95% of orders within 5 minutes at up to **240 orders/hr, instead of 80** |
| Can a simple simulation be trusted? | Not with more robots. One that ignores traffic is 10% too optimistic with 2 robots and **66% with 4** |
| Where should the packing station go? | On the aisle. A side bay only helps 4 robots that don't batch orders, by 2.5% |
| What should the picker do while waiting? | Get ready for the next pod, and keep the 3 best sellers on a shelf at the station: average response time falls **49%** with 2 robots |

The [detailed results](docs/results.md) have confidence intervals, methods, limits and the command behind each number. For charts and a side-by-side replay, download [docs/twin-lab.html](docs/twin-lab.html) and open it in a browser.

## How it works

```mermaid
flowchart LR
    orders[Orders] --> controller
    subgraph laptop [Laptop]
        controller["Fleet controller<br>trips, routes, safe order of moves"]
        dashboard[Dashboard]
        log[(Run log)]
        twin[Digital twin]
        controller <--> dashboard
        controller --> log --> twin
    end
    controller <-->|JSON over Wi-Fi| robots[Robots]
    picker[Picker] <--> dashboard
    camera[Overhead camera] --> controller
```

- **Planning.** The controller plans each route through space and time with a reservation table, so two robots never book the same spot at the same moment.
- **Driving.** Real robots are never exactly on time. Before a robot enters a spot, it waits until the robot planned ahead of it has really left (an [action dependency graph](https://doi.org/10.1109/LRA.2019.2894217)). One slow robot delays others but can't cause a crash.
- **Robots.** Each ESP32 handles its own line following, turning and lifting. It stops by itself when it loses the laptop.
- **Checking.** A separate validator looks for collisions and shared pods in simulated shifts with uneven, stalling robots. It checks the routes they really drove, not just the planned ones.

![The dashboard: live floor map on the left, what to pick on the right](docs/dashboard.png)

*The dashboard with three virtual robots and a shelf for the best sellers.*

## Run it yourself

You need Python 3.10 or newer. No robots or other hardware.

```bash
git clone https://github.com/fink827/mini-smart-warehouse.git
cd mini-smart-warehouse
python3 -m venv .venv
source .venv/bin/activate          # Windows: .venv\Scripts\activate
python -m pip install -r requirements.txt
```

Start the warehouse with two virtual robots. The dashboard opens in your browser: press **Start**, and you are the picker. Press Ctrl+C in the terminal to stop.

```bash
python -m controller.live --virtual --dashboard
```

More to try:

| Command | What it does |
| --- | --- |
| `python -m controller.live --virtual --dashboard --robots 4 --shelf 3` | Four robots, and the 3 best sellers on a shelf at packing |
| `python -m controller.simulate` | 300 orders in a few seconds, with a check for collisions |
| `python -m controller.compare` | Compares your last live run with the twin |
| `python -m controller.calibrate --virtual` | Rehearses measuring a robot's timings |
| `python -m experiments.slotting` | The slotting experiment ([all experiments](docs/results.md)) |
| `python -m controller.live --virtual --dashboard --camera virtual --push 20` | A virtual camera notices that robot 0 was pushed (needs `requirements-camera.txt`) |

Run the tests (they take a few minutes; the camera's are skipped without OpenCV, the firmware's without a C++ compiler):

```bash
python -m unittest discover tests
sh firmware/test/run.sh
```

GitHub runs all of them on every pull request.

## Hardware

One robot, at most 90 mm wide. The parts aren't bought yet.

| Part | Choice |
| --- | --- |
| Controller | Adafruit ESP32 Feather V2 |
| Drive | 2 × Pololu 100:1 HP 6 V micro metal gearmotors with encoders, TB6612 driver, 40 × 7 mm wheels, 3/8" ball caster |
| Line sensor | Pololu QTR-MD-05RC |
| Lift | MG90D servo, about 10 mm |
| Power | 6 × AA NiMH, Pololu D36V28F5 5 V regulator |

## Where everything is

| Path | Purpose |
| --- | --- |
| `warehouse/` | Layout, orders, route planner (`fleet.py`), both twins (`sim.py`, `twin.py`) and the validator. All settings are in `config.py` |
| `experiments/` | One script per experiment |
| `controller/` | The live system: controller, robot protocol, virtual robots, dashboard, calibration, comparison with the twin |
| `camera/` | Finding the robots in the camera's picture, and the printable markers ([setup](docs/camera.md)) |
| `firmware/` | The robots' code and its tests ([wiring, first power-up and calibration](firmware/README.md)) |
| `tests/` | Python tests, including whole shifts with virtual robots |
| `docs/` | [Detailed results](docs/results.md), [camera setup](docs/camera.md), the interactive results page and the marker sheet |

## Roadmap

- [x] Digital twin with traffic, and seven experiments
- [x] Live controller, dashboard, robot firmware, calibration and overhead camera, tested without hardware
- [ ] Build robot 1 and measure its real timings
- [ ] Rerun the experiments with those timings
- [ ] Build the board and pods, mount the camera, add robot 2
- [ ] Run the physical experiments and compare them with the twin's predictions

---

An Industrial & Systems Engineering project at the University of Florida. Built with Python, SimPy, OpenCV and C++ (Arduino) for the ESP32.
