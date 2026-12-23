"""Run and optionally save a round-trip simulation."""

import argparse

import matplotlib.pyplot as plt

from robotics.mission_visualizer import plot_mission
from robotics.planner import astar, bfs
from robotics.scenarios import add_map_arguments, map_from_args
from robotics.simulator import simulate_round_trip


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--planner", choices=("bfs", "astar"), default="astar")
    add_map_arguments(parser)
    parser.add_argument(
        "--mode", choices=("all", "outbound", "return", "three"), default="all"
    )
    parser.add_argument("--save")
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()
    grid_map, start, goal = map_from_args(parser, args)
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
