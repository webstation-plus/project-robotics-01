# Project Robotics 01 — 2D Path Planning

A Python-based robotics simulation project for learning and developing autonomous navigation algorithms.

## Overview

The goal of Project 01 is to simulate a robot navigating a known 2D occupancy grid, reaching a target position, and returning to its starting position.

Version 1.0.0 completes this project scope. Future projects may extend toward autonomous exploration, localization, mapping, and observation tasks.

## Current Features

- Binary 2D occupancy grid with input validation and independent data copies.
- Shortest-path planning using breadth-first search (BFS) and A* with Manhattan distance.
- Four-connected movement with unit movement costs.
- Detection of unreachable goals and invalid endpoints.
- Optional search traces for BFS and A*.
- Matplotlib visualization of search order and shortest paths.
- Reproducible BFS and A* performance benchmarks with configurable maps and endpoints.
- CSV export, JSON experiment metadata, and benchmark plots that can be regenerated from saved results.
- Point-robot movement with validated four-connected steps and immutable history snapshots.
- Independent outbound and return planning with selectable BFS or A*.
- Mission status, per-leg movement counts, and static visualization of outbound and return paths.
- Step-based mission execution with immutable state snapshots and a shared batch execution engine.
- Interactive motion visualization with run, pause, step, reset, and adjustable timer intervals.
- Headless GIF export using the same drawing logic as the GUI.
- Console and graphical examples and automated unit tests.

## Development Environment

- Ubuntu 24.04 LTS (WSL2)
- Python 3.13.2 (pyenv)
- NumPy
- Matplotlib
- Pillow
- pytest
- Ruff
- VS Code
- Git / GitHub

## Setup

Create and activate a virtual environment if one is not already available.

```bash
python -m venv .venv
source .venv/bin/activate
```

Install the package and development dependencies.

```bash
python -m pip install -e ".[dev]"
```

## Run Tests

```bash
python -m pytest -v
```

## Code Quality

```bash
python -m ruff check .
python -m ruff format --check .
```

## Run Examples

```bash
python examples/run_grid_map.py
python examples/run_bfs.py
python examples/run_astar.py
python examples/run_visualization.py
python examples/run_round_trip.py --planner astar --mode three
python examples/run_motion_animation.py --planner astar
```

For headless PNG output:

```bash
MPLBACKEND=Agg python examples/run_visualization.py --save /tmp/path_planning.png --no-show
```

## GridMap API

Coordinates are represented as `(row, col)`.

Cell values:

- `0`: Free space
- `1`: Obstacle

The `GridMap` class provides:

- `GridMap(grid)`: Copies and validates a non-empty binary 2D array.
- `shape`: Returns the map dimensions.
- `in_bounds(pos)`: Checks whether a position is inside the map.
- `is_free(pos)`: Checks whether a position is inside the map and passable.
- `neighbors(pos)`: Returns passable 4-connected neighbors.
- `to_numpy()`: Returns an independent copy of the grid.

## Path Planning API

```python
from robotics.planner import astar, bfs

bfs_path = bfs(grid_map, start, goal)
astar_path = astar(grid_map, start, goal)
```

- `grid_map`: A `GridMap` instance.
- `start`, `goal`: Integer coordinate tuples `(row, col)`.
- Returns a shortest path including both endpoints, or `None` if the goal is unreachable.
- Returns `[start]` if both endpoints are the same valid cell.
- Raises `ValueError` if either endpoint is outside the map or blocked.
- Does not modify the grid map.

Both algorithms find a shortest path under the current assumptions: a static, known occupancy grid, a point robot, four-connected movement, and unit movement costs. Neither simulates physical robot movement.

A* uses Manhattan distance and a min-heap ordered by `(f, h, position)`. It updates costs and parents when a shorter route is discovered and skips stale heap entries. Equal-cost shortest paths may differ between BFS and A*.

### Example Output

Running `python examples/run_bfs.py` produces:

```text
start = (2, 1)
goal = (2, 5)
path = [(2, 1), (1, 1), (0, 1), (0, 2), (0, 3), (0, 4), (1, 4), (2, 4), (2, 5)]
moves = 8
. * * * * . .
. * . # * . .
. S . # * G .
. . . # . . .
. . . . . . .
```

`S`: start, `G`: goal, `#`: obstacle, `*`: path, `.`: free space.

### A* Example Output

Running `python examples/run_astar.py` produces:

```text
start = (2, 1)
goal = (2, 5)
path = [(2, 1), (2, 2), (1, 2), (0, 2), (0, 3), (0, 4), (0, 5), (1, 5), (2, 5)]
moves = 8
. . * * * * .
. . * # . * .
. S * # . G .
. . . # . . .
. . . . . . .
```

Both examples find a shortest path of eight moves.

## Search Trace and Visualization API

```python
from robotics.planner import bfs_with_trace, astar_with_trace
from robotics.visualizer import plot_search

result = astar_with_trace(grid_map, start, goal)
ax = plot_search(grid_map, start, goal, result, show_order=True)
ax.figure.savefig("path_planning.png")
```

Both trace functions return a frozen `SearchResult` with a tuple path (or `None`),
a tuple `visited_order`, and a derived `visited_count`. The count includes valid
queue or heap removals, including the goal when reached, but excludes stale heap
entries. The original path-only API is unchanged.

`plot_search` draws a completed search, not an animation. Supply a result from
the same map and endpoints and an unused Axes if providing `ax`. The example
map yields 29 recorded cells for BFS and 13 for A*, with eight moves for both.
These counts do not establish a runtime advantage.

## Performance Evaluation

Run the default benchmark suite from the project root:

```bash
MPLBACKEND=Agg python examples/run_benchmark.py \
    --csv /tmp/benchmark_results_v2.csv \
    --metadata /tmp/benchmark_results_v2.json \
    --save /tmp/benchmark_results_v2.png \
    --no-show
```

The default suite covers 297 cases:

- Grid sizes: 20, 50, and 100 cells per side.
- Scenarios: open, detour, random, and unreachable.
- Endpoint layouts: horizontal, diagonal, and offset.
- Random obstacle probabilities: 0.1, 0.2, and 0.3, with seeds 0 through 9.
- Two warm-up runs and 20 measured runs per algorithm per case.

Search traces provide visited counts separately from timing. Normal path-only
searches are timed in alternating order, and reachability and path lengths are
checked for agreement. Timing excludes map generation, trace recording,
result validation, plotting, and file output.

The CSV stores individual timing samples, medians, quartiles, minima, maxima,
and interquartile ranges, together with search counts and case parameters.
JSON metadata records the experiment conditions, environment, and Git state.
Results can be aggregated across maps, separating reachable and unreachable cases.

For a small smoke test:

```bash
MPLBACKEND=Agg python examples/run_benchmark.py \
    --sizes 5 --scenarios open --positions horizontal \
    --repeats 2 --warmups 1 --csv /tmp/benchmark_smoke.csv --no-show
```

Regenerate plots without running the searches again:

```bash
MPLBACKEND=Agg python examples/plot_benchmark.py \
    /tmp/benchmark_results_v2.csv \
    --save /tmp/benchmark_results_v2_replot.png --no-show
```

Use `python examples/run_benchmark.py --help` for configurable options.

### Benchmark Results

In the reported WSL2 experiment on December 21, 2026 (Intel Core i7-9750H,
Python 3.13.2, NumPy 2.5.4, Matplotlib 3.11.2):

- All 297 cases agreed on reachability and shortest-path length when reachable.
- 263 cases were reachable and 34 were unreachable.
- A* had a lower median runtime in 260 cases (87.5%).
- The median per-case speedup (BFS runtime / A* runtime) among reachable cases was 6.59.
- All 34 unreachable cases had equal visited counts for both algorithms.

These results describe this implementation and experiment, not a universal
runtime advantage. Timings depend on the environment and map distribution.
The measurement was made with the benchmark files not yet committed; the
subsequent formatting fixes did not change the measurement logic.

The original dataset and reproduction instructions are available in
[results/v0.5.0](results/v0.5.0/README.md).

## Robot Movement and Round-Trip Simulation

```python
from robotics.planner import astar, bfs
from robotics.robot import Robot
from robotics.simulator import simulate_round_trip
from robotics.mission_visualizer import plot_mission

result = simulate_round_trip(grid_map, start, goal, planner=astar)
ax = plot_mission(grid_map, result, mode="all")
ax.figure.savefig("round_trip.png")
```

- `Robot(grid_map, start)` manages `position` and `history`. Its `move(target)`
  method accepts only a free four-connected neighbor. Invalid moves raise
  `ValueError` without changing position or history.
- `history` returns a tuple snapshot of the recorded positions.
- `simulate_round_trip(grid_map, start, goal, planner=astar)` plans and executes
  the outbound leg, then independently plans and executes the return leg.
  Pass `planner=bfs` to select BFS.
- Each planned path is validated before executing that leg. Invalid endpoints
  or invalid paths raise `ValueError`; path validation does not prove optimality.
- The frozen `MissionResult` contains `start`, `goal`, `status`, `outbound_path`,
  `return_path`, and `history`, with derived `final_position`, `outbound_moves`,
  `return_moves`, and `moves`.
- `MissionStatus` distinguishes `COMPLETED`, `OUTBOUND_UNREACHABLE`, and
  `RETURN_UNREACHABLE`. An unavailable path is `None`. A valid mission with
  identical start and goal completes with zero moves.
- `plot_mission` draws recorded results in `all`, `outbound`, or `return` mode.
  Supply the corresponding map and an unused Axes if providing `ax`.

### Round-Trip Examples

```bash
python examples/run_round_trip.py --planner astar --mode three
python examples/run_round_trip.py --planner bfs --mode three
python examples/run_round_trip.py --planner astar --size 50 --scenario detour --mode three
MPLBACKEND=Agg python examples/run_round_trip.py --planner astar --mode three --save /tmp/round_trip.png --no-show
```

Use `python examples/run_round_trip.py --help` for all options. The default
map is 5 rows by 7 columns; `--size` selects a square map of at least 5 cells
per side. Scenarios are `detour`, `open`, `random`, and `unreachable`.
Use `--start ROW COL` and `--goal ROW COL` to specify endpoints, and `--rate`
and `--seed` to configure random maps. The CLI's `three` mode displays all
three views together.

Reported WSL2 results:

| Map / scenario | Planner | Outbound | Return | Total | Status |
| --- | --- | ---: | ---: | ---: | --- |
| 5 x 7 detour | BFS / A* | 8 | 8 | 16 | completed |
| 50 x 50 detour | BFS / A* | 95 | 95 | 190 | completed |
| 50 x 50 open | A* | 47 | 47 | 94 | completed |
| 50 x 50 random (rate 0.2, seed 0) | A* | 61 | 61 | 122 | completed |
| 50 x 50 unreachable | A* | 0 | 0 | 0 | outbound_unreachable |

Both planners returned to the starting position in the successful cases.
The current model assumes a static known grid, a point robot, and unit
movement costs. It does not model physical motion, sensors, changing maps,
or execution-time replanning. On this undirected grid, a reachable outbound
goal also has a return path; return failure is tested using an injected
planner. Each planning event is synchronous, even when the mission is executed step by step.

## Step-Based Mission Execution and Animation

```python
from robotics.planner import astar
from robotics.simulator import RoundTripSimulator

sim = RoundTripSimulator(grid_map, start, goal, planner=astar)
initial = sim.snapshot
while not sim.is_finished:
    snapshot = sim.step()
result = sim.result()
```

- `step()` performs one complete planning event or one legal cell movement and returns a `MissionSnapshot`.
- `snapshot` provides the current phase, status, position, history, planned paths, and actual per-leg movement counts. Snapshots are frozen and paths and histories are tuples.
- `MissionPhase` distinguishes `OUTBOUND_PLANNING`, `OUTBOUND_MOVING`, `RETURN_PLANNING`, `RETURN_MOVING`, and `FINISHED`.
- `status` is `None` until the mission finishes; `is_finished` indicates completion of execution, including unreachable outcomes.
- `result()` returns the final `MissionResult` and raises `RuntimeError` before termination.
- `reset()` restores the initial state. Calls to `step()` after termination leave the state unchanged.
- `run()` completes the remaining mission without generating intermediate snapshots. The existing `simulate_round_trip()` API uses the same execution logic.

### Interactive Visualization

```bash
python examples/run_motion_animation.py --planner astar
python examples/run_motion_animation.py --planner bfs
python examples/run_motion_animation.py --planner astar --size 50 --scenario detour --interval 100
```

The GUI uses `MotionAnimation` and its shared drawing base, `MotionView`.
A graphical Matplotlib backend is required for interactive operation.

| Control | Action |
| --- | --- |
| Run | Start automatic execution |
| Pause | Stop automatic execution |
| Step | Pause and advance one step |
| Reset | Restore the initial state |
| Interval slider | Adjust the timer interval in milliseconds |
| Space / Right arrow / r | Toggle run/pause / step / reset |

Outbound paths are teal and return paths are orange. Dashed lines show planned
paths and solid lines show movement history. Overlapping lines may obscure one
another. Planning is synchronous; the GUI cannot interrupt an ongoing search.
Timer intervals do not represent physical robot speed or guarantee real-time execution.

The round-trip and motion examples share map generation and map arguments.
Use `python examples/run_motion_animation.py --help` for available options.

### GIF Export

```bash
MPLBACKEND=Agg python examples/run_motion_animation.py \
    --planner astar --interval 300 \
    --save /tmp/round_trip_astar.gif --no-show
```

`save_motion_gif()` resets and executes the supplied simulator, uses `MotionView`
without GUI controls, and returns the final mission result and frame-grab count.
The initial and final states are held for approximately one second at the
example intervals. Identical images may be merged into a single GIF frame.

Reported WSL2 results using the Agg backend:

| Map / planner | Interval (ms) | Moves | Steps | Frame grabs | Elapsed (s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 5 x 7 detour / A* | 300 | 16 | 18 | 23 | 3.642 |
| 5 x 7 detour / BFS | 300 | 16 | 18 | 23 | 3.280 |
| 50 x 50 detour / A* | 100 | 190 | 192 | 211 | 27.715 |

The 50 x 50 GIF contained 193 frames with a playback duration of 21.1 seconds.
Each elapsed time is a single measurement including startup, planning, movement,
rendering, and file output; these are not isolated rendering or search benchmarks.

## Development Roadmap

- [x] Grid map implementation
- [x] Grid map unit tests
- [x] BFS path planning
- [x] BFS unit tests
- [x] A* path planning
- [x] A* unit tests
- [x] Path visualization
- [x] Search trace and visualization tests
- [x] Performance evaluation
- [x] Benchmark and benchmark plotting tests
- [x] Robot movement simulation
- [x] Return-to-start navigation
- [x] Round-trip simulation and visualization tests
- [x] Step-based mission execution and animation
- [x] State transition, batch equivalence, GUI control, and GIF export tests

### Future Development

Potential extensions beyond Project 01 include unknown occupancy cells, sensor
models, autonomous exploration, localization, map updates, replanning, and
observation tasks. These are not implemented in version 1.0.0.

## Related Articles

Development articles (in Japanese):

- [Introduction to robot path planning](https://webstation-plus.com/robot-path-planning/)
- [Implementing a 2D grid map in Python](https://webstation-plus.com/robot-grid-map/)
- [Shortest-path planning using breadth-first search (BFS)](https://webstation-plus.com/robot-bfs/)
- [Efficient path planning using A*](https://webstation-plus.com/robot-astar/)
- [Visualizing robot path planning using Matplotlib](https://webstation-plus.com/robot-path-visualization/)
- [Comparing BFS and A* search performance](https://webstation-plus.com/robot-path-benchmark/)
- [Simulating robot movement and return-to-start navigation](https://webstation-plus.com/robot-round-trip/)
- [Visualizing robot movement using animation and step-based execution](https://webstation-plus.com/robot-motion-animation/)
- [Building a 2D robot path planning simulator: from GridMap, BFS, and A* to round-trip navigation](https://webstation-plus.com/robot-path-planning-summary/)

## Project Status

Project 01 scope complete — version 1.0.0.

The simulator supports known static 2D grids, shortest-path planning, search
visualization, reproducible performance evaluation, round-trip movement,
step-based execution, interactive animation, and GIF export.

Release verification (2026-12-23, WSL2, Python 3.13.2):

| Check | Existing environment | Fresh virtual environment |
| --- | --- | --- |
| NumPy | 2.5.4 | 2.5.5 |
| Matplotlib | 3.11.2 | 3.11.2 |
| Pillow | 13.0.0 | 13.0.0 |
| pytest | 9.2.0 | 9.2.0 |
| Ruff | 0.17.7 | 0.17.8 |
| Package version | 1.0.0 | 1.0.0 |
| Dependency check | Passed | Passed |
| Ruff format check | 32 files formatted | 32 files formatted |
| Ruff lint | Passed | Passed |
| Tests | 209 passed (7.06 s) | 209 passed (5.92 s) |

- The fresh environment was installed using `pip install -e ".[dev]"`.
- All 209 tests passed (17 more than v0.6.0).
- Grid mapping, BFS, A*, static visualization, a one-case benchmark,
  CSV-based plot regeneration, round-trip execution on 5 x 7 and 50 x 50
  maps, and 5 x 7 GIF export were verified in the fresh environment.
- The GUI example was launched without reported errors; automated tests
  cover its control logic, not backend-specific interactive behavior.
- GIF export on a 50 x 50 map and the full 297-case benchmark were verified
  during earlier development, not repeated in the release smoke test.

The Python requirement is >=3.10; the reported verification environment is
Python 3.13.2, not a test matrix covering every supported Python version.
This is a discrete simulation, not a physical robot controller.

## License

This project is licensed under the MIT License.
See the [LICENSE](LICENSE) file for details.

The source code in the historical GridMap version (v0.1.0)
is also made available under the MIT License.

Copyright (c) 2026 webstation-plus
