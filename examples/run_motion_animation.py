"""Run a live mission or export its successive states as a GIF."""

import argparse

import matplotlib.pyplot as plt

from robotics.motion_animation import MotionAnimation, save_motion_gif
from robotics.planner import astar, bfs
from robotics.scenarios import add_map_arguments, map_from_args
from robotics.simulator import RoundTripSimulator


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--planner", choices=["bfs", "astar"], default="astar")
    add_map_arguments(parser)
    parser.add_argument("--interval", type=int, default=300)
    parser.add_argument("--save", help="GIF output path")
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()
    if args.interval <= 0:
        parser.error("interval must be positive")
    grid_map, start, goal = map_from_args(parser, args)
    simulator = RoundTripSimulator(
        grid_map, start, goal, planner=astar if args.planner == "astar" else bfs
    )
    if args.save:
        result, grabs = save_motion_gif(
            grid_map, start, goal, simulator, args.save, interval=args.interval
        )
        print(result)
        print(f"frame grabs = {grabs}")
        simulator.reset()
    if not args.no_show:
        view = MotionAnimation(grid_map, start, goal, simulator, interval=args.interval)
        plt.show()
        plt.close(view.figure)


if __name__ == "__main__":
    main()
