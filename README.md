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

## Development Roadmap

- [x] Grid map implementation
- [x] Grid map unit tests
- [x] BFS path planning
- [x] BFS unit tests
- [x] A* path planning
- [x] A* unit tests
- [x] Path visualization
- [x] Search trace and visualization tests
- [ ] Performance evaluation
- [ ] Robot movement simulation
- [ ] Return-to-start navigation

## Related Articles

Development articles (in Japanese):

- [Introduction to robot path planning](https://webstation-plus.com/robot-path-planning/)
- [Implementing a 2D grid map in Python](https://webstation-plus.com/robot-grid-map/)
- [Shortest-path planning using breadth-first search (BFS)](https://webstation-plus.com/robot-bfs/)
- [Efficient path planning using A*](https://webstation-plus.com/robot-astar/)
- [Visualizing robot path planning using Matplotlib](https://webstation-plus.com/robot-path-visualization/)

## Project Status

Under development — version 0.4.1.

The current implementation provides a binary occupancy grid, BFS and A* path
planning, search traces, and static graphical visualization.

Latest reported results in the development environment (Python 3.13.2):

- 131 tests passed (26 GridMap, 23 BFS, 45 A*, 31 search trace, and 6 visualization tests).
- Ruff lint and format checks passed (14 Python files formatted).
- GUI display and headless PNG output were verified in WSL2.

Performance evaluation and robot movement simulation are planned.

## License

This project is licensed under the MIT License.
See the [LICENSE](LICENSE) file for details.

The source code in the historical GridMap version (v0.1.0)
is also made available under the MIT License.

Copyright (c) 2026 webstation-plus
