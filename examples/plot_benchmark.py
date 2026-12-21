"""Regenerate plots from a saved CSV."""

import argparse
from pathlib import Path

import matplotlib.pyplot as plt

from robotics.benchmark import load_csv
from robotics.benchmark_plot import plot_benchmark


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("csv", type=Path)
    p.add_argument("--save", type=Path)
    p.add_argument("--no-show", action="store_true")
    args = p.parse_args()
    fig = plot_benchmark(load_csv(args.csv))
    if args.save:
        fig.savefig(args.save, dpi=150)
    if not args.no_show:
        plt.show()
    plt.close(fig)


if __name__ == "__main__":
    main()
