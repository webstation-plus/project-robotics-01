"""Run reproducible benchmark cases and save results."""

import argparse
from datetime import datetime, timezone
from pathlib import Path

from robotics.benchmark import (
    POSITIONS,
    SCENARIOS,
    BenchmarkCase,
    run_case,
    save_csv,
    save_metadata,
)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sizes", nargs="+", type=int, default=[20, 50, 100])
    p.add_argument("--scenarios", nargs="+", choices=SCENARIOS, default=list(SCENARIOS))
    p.add_argument("--positions", nargs="+", choices=POSITIONS, default=list(POSITIONS))
    p.add_argument("--rates", nargs="+", type=float, default=[0.1, 0.2, 0.3])
    p.add_argument("--seeds", nargs="+", type=int, default=list(range(10)))
    p.add_argument("--repeats", type=int, default=20)
    p.add_argument("--warmups", type=int, default=2)
    p.add_argument("--csv", type=Path)
    p.add_argument("--metadata", type=Path)
    p.add_argument("--save", type=Path)
    p.add_argument("--no-show", action="store_true")
    args = p.parse_args()
    started = datetime.now(timezone.utc).isoformat()
    try:
        cases = [
            BenchmarkCase(s, n, r, k, pos)
            for s in args.scenarios
            for n in args.sizes
            for pos in args.positions
            for r in (args.rates if s == "random" else [0.0])
            for k in (args.seeds if s == "random" else [0])
        ]
        if len(set(cases)) != len(cases):
            raise ValueError("duplicate cases")
        results = []
        for i, c in enumerate(cases, 1):
            r = run_case(c, repeats=args.repeats, warmups=args.warmups)
            results.append(r)
            print(
                f"{i}/{len(cases)} {c} "
                f"moves={r.moves} "
                f"nodes={r.bfs_visited}/{r.astar_visited} "
                f"ms={r.bfs_ms:.3f}/{r.astar_ms:.3f}",
                flush=True,
            )
    except ValueError as exc:
        p.error(str(exc))
    if args.csv:
        save_csv(results, args.csv)
    metadata = args.metadata or (args.csv.with_suffix(".json") if args.csv else None)
    if metadata:
        save_metadata(
            metadata,
            conditions={
                k: v
                for k, v in vars(args).items()
                if k
                in (
                    "sizes",
                    "scenarios",
                    "positions",
                    "rates",
                    "seeds",
                    "repeats",
                    "warmups",
                )
            },
            started_at=started,
        )
    if args.save or not args.no_show:
        import matplotlib.pyplot as plt

        from robotics.benchmark_plot import plot_benchmark

        fig = plot_benchmark(results)
        if args.save:
            fig.savefig(args.save, dpi=150)
        if not args.no_show:
            plt.show()
        plt.close(fig)


if __name__ == "__main__":
    main()
