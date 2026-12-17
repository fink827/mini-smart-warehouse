# Mini Smart Warehouse

[![tests](https://github.com/fink827/mini-smart-warehouse/actions/workflows/tests.yml/badge.svg)](https://github.com/fink827/mini-smart-warehouse/actions/workflows/tests.yml)

**A tabletop robot warehouse: small robots carry shelf pods to a packing station, and a digital twin finds the best way to run it.**

![Robot R1 fetching a pod and delivering it to the packing station](docs/demo.gif)

*Concept animation. The software runs today with virtual robots; the physical robots aren't built yet.*

## The idea

Large fulfillment centers don't send people walking to shelves. Robots bring the shelves to the people. This project rebuilds that system on a 127 × 102 cm board and uses industrial engineering to make it faster.

- **Robots** follow black tape on a 7 × 6 grid, drive under one of 16 shelf pods, lift it and carry it to packing.
- **A fleet controller** on a laptop groups orders into trips, plans collision-free routes and sends them to the robots over Wi-Fi.
- **A dashboard** shows the floor live and tells the picker what to take from each pod.
- **An overhead camera** checks that every robot is where the controller thinks it is.
- **A digital twin** tests ideas in simulation first, and is then compared with what really happened.

## Where it stands

| Part | Status |
| --- | --- |
| Digital twin and eight experiments | Done |
| Live fleet controller, dashboard, virtual robots | Done, runs in real time with virtual robots |
| Robot firmware (ESP32) | Written, compiles for the board, tested against simulated physics. Not yet run on a robot |
| Calibration, and comparing live runs with the twin | Done, tried with virtual robots only |
| Overhead camera | Done, tested on drawn pictures of the board. Not yet used with a real camera |
| Design of the robot, pods and board | Dimensions, parts list, wiring and build steps done and checked by simulation ([build guide](hardware/README.md)) |
| Physical robots, pods and board | Next |

## What the twin found

All of this is simulated, with estimated robot timings until the first robot is measured.

| Question | Answer |
| --- | --- |
| Where should the best sellers go? | In the pods closest to packing (ABC slotting): **27% more orders per hour** than random placement with 2 robots |
| How should orders be batched? | By pooling: new items join a trip to the same pod that is still waiting for a robot. 2 robots then finish 95% of orders within 5 minutes at up to **360 orders/hr, instead of 120** |
| Can a simple simulation be trusted? | Not with more robots. One that ignores traffic is 8% too optimistic with 2 robots and **67% with 4** |
| Where should robots stop for picking? | At any of the six crossings along the packing side, not at one fixed point: **32% more orders per hour** with 2 robots, 42% with 4 |
| What else can the controller do? | Add new orders to a pod while it is being picked, and fetch the most valuable pod first. Together with the new station, the average order is done **42 to 57% sooner** |
| What should the picker do while waiting? | Get ready for the next pod, and with 2 robots keep the 3 best sellers on a shelf at the station: 27% faster. With 4 robots that shelf slows things down |

The [detailed results](docs/results.md) have confidence intervals, methods, limits and the command behind each number. For charts and a side-by-side replay, download [docs/twin-lab.html](docs/twin-lab.html) and open it in a browser.

## How it works

![Orders and the overhead camera feed the fleet controller on the laptop. It exchanges messages with the robots over Wi-Fi, runs the dashboard for the picker, and keeps a log that the digital twin replays](docs/how-it-works.svg)

- **Planning.** The controller plans each route through space and time with a reservation table, so two robots never book the same spot at the same moment, and two carried pods never turn side by side.
- **Driving.** Real robots are never exactly on time. Before a robot enters a spot, it waits until the robot planned ahead of it has really left (an [action dependency graph](https://doi.org/10.1109/LRA.2019.2894217)). One slow robot delays others but can't cause a crash.
- **Robots.** Each ESP32 handles its own line following, turning and lifting. It stops by itself when it loses the laptop.
- **Checking.** A separate validator looks for collisions and shared pods in simulated shifts with uneven, stalling robots. It checks the routes they really drove, not just the planned ones.

![The dashboard: live floor map on the left, what to pick on the right](docs/dashboard.png)

*The dashboard with four virtual robots. Pod B1 is being picked while B2 already waits next to it.*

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
| `python -m controller.live --virtual --dashboard --robots 4` | Four robots |
| `python -m controller.live --virtual --dashboard --shelf 3` | Two robots, and the 3 best sellers on a shelf at packing |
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

One robot is 86 mm wide, weighs about 360 g and costs about $64 plus batteries, small parts and plastic. The parts aren't bought yet.

![Scale drawing of the robot and a pod](docs/robot.svg)

| Part | Choice |
| --- | --- |
| Controller | ESP32 DevKitC, 38 pins |
| Drive | 2 × E-S Motor 100:1 6 V micro gearmotors with encoders, TB6612 driver, 40 × 7 mm wheels, 3/8" ball caster |
| Line sensor | Pololu QTR-MD-05RC |
| Lift | MG90S servo, about 12 mm. The plate's sloped sides centre the pod each time |
| Power | 6 × AA NiMH, MP1584EN regulator set to 5 V |
| Pods | 120 mm square, 1/4 inch wood legs, four hardboard shelves, one small printed part |

The [build guide](hardware/README.md) has every dimension, the wiring and the steps. The design was tested by driving its real outlines with the real firmware in simulation: in about 3,900 pod trips nothing touched, even with pods built up to 1.5 mm off.

## Where everything is

| Path | Purpose |
| --- | --- |
| `warehouse/` | Layout, orders, route planner (`fleet.py`), both twins (`sim.py`, `twin.py`) and the validator. Its settings are in `config.py` |
| `experiments/` | One script per experiment |
| `controller/` | The live system: controller, robot protocol, virtual robots, dashboard, calibration, comparison with the twin |
| `camera/` | Finding the robots in the camera's picture, and the printable markers ([setup](docs/camera.md)) |
| `firmware/` | The robots' code and its tests ([wiring, first power-up and calibration](firmware/README.md)) |
| `hardware/` | Every physical number (`config.py`), parts list, checks and drawings of the robot, pods and board ([build guide](hardware/README.md)) |
| `tests/` | Python tests, including whole shifts with virtual robots |
| `docs/` | [Detailed results](docs/results.md), [camera setup](docs/camera.md), the interactive results page and the marker sheet |

## Roadmap

- [x] Digital twin with traffic, and eight experiments
- [x] Live controller, dashboard, robot firmware, calibration and overhead camera, tested without hardware
- [x] Design of the robot, pods and board, checked in simulation
- [ ] Build robot 1 and measure its real timings
- [ ] Rerun the experiments with those timings
- [ ] Build the board and pods, mount the camera, add robot 2
- [ ] Run the physical experiments and compare them with the twin's predictions

---

An Industrial & Systems Engineering project at the University of Florida. Built with Python, SimPy, OpenCV and C++ (Arduino) for the ESP32.
