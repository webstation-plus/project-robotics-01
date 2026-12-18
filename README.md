# Project Robotics 01 — 2D Path Planning

A Python-based robotics simulation project for learning and developing autonomous navigation algorithms.

## Overview

The initial goal is to simulate a robot navigating a known 2D occupancy grid, reaching a target position, and returning to its starting position.

The project will gradually extend toward autonomous exploration, localization, mapping, and observation tasks.

## Current Features

- Binary 2D occupancy grid with input validation and independent data copies.
- Shortest-path planning using breadth-first search (BFS).
- Four-connected movement with unit movement costs.
- Detection of unreachable goals and invalid endpoints.
- Console examples and automated unit tests.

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

## BFS API

```python
from robotics.planner import bfs

path = bfs(grid_map, start, goal)
```

- `grid_map`: A `GridMap` instance.
- `start`, `goal`: Integer coordinate tuples `(row, col)`.
- Returns a shortest path including both endpoints, or `None` if the goal is unreachable.
- Returns `[start]` if both endpoints are the same valid cell.
- Raises `ValueError` if either endpoint is outside the map or blocked.
- Does not modify the grid map.

BFS finds a shortest path under the current assumptions: a static, known occupancy grid, a point robot, four-connected movement, and unit movement costs. It does not simulate physical robot movement.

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

## Development Roadmap

- [x] Grid map implementation
- [x] Grid map unit tests
- [x] BFS path planning
- [x] BFS unit tests
- [ ] A* path planning
- [ ] Path visualization
- [ ] Robot movement simulation
- [ ] Return-to-start navigation
- [ ] Performance evaluation

## Related Articles

Development articles (in Japanese):

- [Introduction to robot path planning](https://webstation-plus.com/robot-path-planning/)
- [Implementing a 2D grid map in Python](https://webstation-plus.com/robot-grid-map/)
- [Shortest-path planning using breadth-first search (BFS)](https://webstation-plus.com/robot-bfs/)

## Project Status

Under development.

The current implementation provides a binary occupancy grid and BFS path planning.

Latest verified results in the development environment:

- 49 tests passed (26 GridMap tests and 23 BFS tests).
- Ruff lint checks passed.
- All 8 Python files passed the Ruff format check.
- Both console examples ran successfully.

A* path planning, graphical visualization, and robot movement simulation are planned.

## License

This project is licensed under the MIT License.
See the [LICENSE](LICENSE) file for details.

The source code in the historical GridMap version (v0.1.0)
is also made available under the MIT License.

Copyright (c) 2026 webstation-plus
