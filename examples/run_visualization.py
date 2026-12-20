"""Compare BFS and A* on the same grid."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from robotics.map import GridMap
from robotics.planner import astar_with_trace, bfs_with_trace
from robotics.visualizer import plot_search


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--save", type=Path)
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()
    grid = np.zeros((5, 7), dtype=np.uint8)
    grid[1:4, 3] = 1
    grid_map = GridMap(grid)
    start, goal = (2, 1), (2, 5)
    fig, axes = plt.subplots(1, 2, figsize=(10, 5), layout="constrained")
    for ax, name, search in zip(
        axes, ("BFS", "A*"), (bfs_with_trace, astar_with_trace)
    ):
        result = search(grid_map, start, goal)
        plot_search(grid_map, start, goal, result, ax=ax, title=name, show_order=True)
        print(f"{name}: visited={result.visited_count}, path={result.path}")
    if args.save is not None:
        fig.savefig(args.save, dpi=150)
    if not args.no_show:
        plt.show()
    plt.close(fig)


if __name__ == "__main__":
    main()
