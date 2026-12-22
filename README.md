# Project Robotics 01 — 2D Path Planning

A Python-based robotics simulation project for learning and developing autonomous navigation algorithms.

## Overview

The initial goal is to simulate a robot navigating a known 2D occupancy grid, reaching a target position, and returning to its starting position.

The project will gradually extend toward autonomous exploration, localization, mapping, and observation tasks.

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
- Console and graphical examples and automated unit tests.

## Development Environment

- Ubuntu 24.04 LTS (WSL2)
- Python 3.13.2 (pyenv)
- NumPy
- Matplotlib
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
planner. Execution is currently synchronous, not step-based or animated.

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
- [ ] Step-based mission execution and animation

## Related Articles

Development articles (in Japanese):

- [Introduction to robot path planning](https://webstation-plus.com/robot-path-planning/)
- [Implementing a 2D grid map in Python](https://webstation-plus.com/robot-grid-map/)
- [Shortest-path planning using breadth-first search (BFS)](https://webstation-plus.com/robot-bfs/)
- [Efficient path planning using A*](https://webstation-plus.com/robot-astar/)
- [Visualizing robot path planning using Matplotlib](https://webstation-plus.com/robot-path-visualization/)
- [Comparing BFS and A* search performance](https://webstation-plus.com/robot-path-benchmark/)

- [Simulating robot movement and return-to-start navigation](https://webstation-plus.com/robot-round-trip/)

## Project Status

Under development — version 0.6.0.

The current implementation provides a binary occupancy grid, BFS and A* path
planning, search traces, static graphical visualization, performance evaluation,
and round-trip robot movement simulation.

Latest reported results in the development environment (Python 3.13.2):

- 192 tests passed in 2.84 seconds (160 existing tests, 29 round-trip tests, and 3 mission visualization tests).
- Ruff lint and format checks passed (27 Python files already formatted).
- GUI display and headless PNG output were verified in WSL2.
- Round-trip execution was verified on 5 x 7 and 50 x 50 maps.

The 297-case benchmark and CSV-based plot regeneration were previously verified
in WSL2. Step-based mission execution and animation are planned next.

## License

This project is licensed under the MIT License.
See the [LICENSE](LICENSE) file for details.

The source code in the historical GridMap version (v0.1.0)
is also made available under the MIT License.

Copyright (c) 2026 webstation-plus
