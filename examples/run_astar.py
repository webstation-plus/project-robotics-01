"""Run a small A* example and print the resulting path."""

import numpy as np

from robotics.map import GridMap
from robotics.planner import astar


def main() -> None:
    grid = np.zeros((5, 7), dtype=np.uint8)
    grid[1:4, 3] = 1
    grid_map = GridMap(grid)
    start, goal = (2, 1), (2, 5)
    path = astar(grid_map, start, goal)

    print(f"start = {start}")
    print(f"goal = {goal}")
    print(f"path = {path}")
    if path is None:
        print("No path found.")
        return

    print(f"moves = {len(path) - 1}")
    display = np.where(grid_map.to_numpy() == 1, "#", ".")
    for pos in path:
        display[pos] = "*"
    display[start] = "S"
    display[goal] = "G"
    for row in display:
        print(" ".join(row))


if __name__ == "__main__":
    main()
