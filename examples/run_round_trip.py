"""Run and optionally save a round-trip simulation."""

import argparse

import matplotlib.pyplot as plt
import numpy as np

from robotics.map import GridMap
from robotics.mission_visualizer import plot_mission
from robotics.planner import astar, bfs
from robotics.simulator import simulate_round_trip


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--planner", choices=("bfs", "astar"), default="astar")
    parser.add_argument("--size", type=int, help="Square map size (minimum 5)")
    parser.add_argument(
        "--scenario",
        choices=("detour", "open", "unreachable", "random"),
        default="detour",
    )
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--rate", type=float, default=0.2)
    parser.add_argument("--start", type=int, nargs=2, metavar=("ROW", "COL"))
    parser.add_argument("--goal", type=int, nargs=2, metavar=("ROW", "COL"))
    parser.add_argument(
        "--mode", choices=("all", "outbound", "return", "three"), default="all"
    )
    parser.add_argument("--save")
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()
    if args.size is not None and args.size < 5:
        parser.error("size must be at least 5")
    if not 0 <= args.rate <= 1 or args.seed < 0:
        parser.error("rate must be in [0, 1] and seed must be nonnegative")
    h, w = (5, 7) if args.size is None else (args.size, args.size)
    grid = np.zeros((h, w), dtype=np.uint8)
    if args.scenario == "detour":
        grid[1 : h - 1, w // 2] = 1
    elif args.scenario == "unreachable":
        grid[:, w // 2] = 1
    elif args.scenario == "random":
        grid = (np.random.default_rng(args.seed).random((h, w)) < args.rate).astype(
            np.uint8
        )
    start = tuple(args.start) if args.start is not None else (h // 2, 1)
    goal = tuple(args.goal) if args.goal is not None else (h // 2, w - 2)
    for pos in (start, goal):
        if not (0 <= pos[0] < h and 0 <= pos[1] < w):
            parser.error("endpoint outside map")
        if args.scenario == "random":
            grid[pos] = 0
    grid_map = GridMap(grid)
    try:
        result = simulate_round_trip(
            grid_map, start, goal, planner={"bfs": bfs, "astar": astar}[args.planner]
        )
    except ValueError as exc:
        parser.error(str(exc))
    print(f"shape = {grid_map.shape} | scenario = {args.scenario}")
    print(f"outbound_moves = {result.outbound_moves}")
    print(f"return_moves = {result.return_moves}")
    print(f"status = {result.status.value}")
    print(f"outbound = {result.outbound_path}")
    print(f"return = {result.return_path}")
    print(f"final_position = {result.final_position}")
    print(f"moves = {result.moves}")
    if args.save or not args.no_show:
        if args.mode == "three":
            fig, axes = plt.subplots(1, 3, figsize=(15, 6), layout="constrained")
            for ax, mode in zip(axes, ("outbound", "return", "all")):
                plot_mission(grid_map, result, ax=ax, mode=mode)
        else:
            ax = plot_mission(grid_map, result, mode=args.mode)
            fig = ax.figure
        if args.save:
            fig.savefig(args.save, bbox_inches="tight")
        if not args.no_show:
            plt.show()
        plt.close(fig)


if __name__ == "__main__":
    main()
