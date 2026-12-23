"""Shared command-line map scenarios."""

import numpy as np

from .map import GridMap


def add_map_arguments(parser):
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


def map_from_args(parser, args):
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
    return grid_map, start, goal
