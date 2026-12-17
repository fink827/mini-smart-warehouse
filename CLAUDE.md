# Mini Smart Warehouse

## Project context
- Tabletop Kiva-style warehouse on a 4 × 3 ft board, built as a resume/LinkedIn project (I'm an Industrial & Systems Engineering student at UF). Small robots follow black tape on a white board, drive under shelf pods, lift them and bring them to a packing station. It must look polished.
- Floor: 7 × 6 tape grid, 160 mm spacing. 16 pods in four 2×2 blocks (A–D). Pick point on column 6 between rows 2 and 3 (a short tape mark crosses the line there). Config is in warehouse/config.py.
- Robot hardware (not bought yet): Adafruit ESP32 Feather V2, TB6612 motor driver, 2× Pololu 100:1 HP 6V micro metal gearmotors with the magnetic encoder kit (12 CPR; check the exact gear ratio on Pololu's page), 40 × 7 mm wheels, 3/8" ball caster, Pololu QTR-MD-05RC line sensor (RC type), MG90D servo for the lift, 6× AA NiMH through a Pololu D36V28F5 5 V regulator. Robot ≤ 90 mm wide. Lift stroke ~10 mm.
- The Mac runs the fleet manager. There's no Raspberry Pi.
- What exists: a SimPy digital twin. warehouse/sim.py is the original model. warehouse/fleet.py is a space-time planner (reservation table, 0.4 s ticks, pick-point clearance). warehouse/twin.py is the traffic-aware twin with pod locking, Poisson orders and release policies including "pool". warehouse/validate.py is an independent collision checker. controller/ runs the robots live, camera/ watches them from above, and firmware/ is the robots' code (with virtual robots for all of it; no hardware yet). There are also experiments/ and tests in tests/; GitHub Actions runs them on every pull request. Don't break any of it: `python3 -m unittest discover tests` must keep passing, and the results in README.md and docs/results.md must still reproduce.
- Key results so far (placeholder timings, every turn charged since Dec 2026): pooling orders at the pod is the best release policy. Keep ABC slotting. Keep the packing station on the aisle: a bay one cell east only helps at 4 robots without batching (+2.5%), and is about tied with pooling.
- Both twins charge every turn by default (real_turns=True), including the first turn of each leg and U-turns; real_turns=False gives the original model.

## How to work with me
- I'm new to terminal and Git; I'm experienced in CAD. Give me numbered steps with exact commands and what I should see.
- On my Mac it's `python3` and `python3 -m pip`. The project has a .venv.
- Handle Git yourself: commit to a new branch for each step, then push it, open the pull request and merge it once the tests pass (I OK'd this after step 1). I use GitHub Desktop to look at the result. Never force-push or commit straight to master.
- Ask before installing anything big (Homebrew packages, toolchains).
- Keep Python dependencies minimal (stdlib + simpy where possible).
