"""Plot saved benchmark results without rerunning searches."""

import matplotlib.pyplot as plt
import numpy as np

from .benchmark import aggregate

COLORS = ("#183B56", "#247F85")


def plot_benchmark(results):
    if not results:
        raise ValueError("empty results")
    fig, axes = plt.subplots(2, 2, figsize=(12, 9), layout="constrained")
    for i, a in enumerate(("bfs", "astar")):
        for reachable, marker in ((True, "o"), (False, "x")):
            subset = [r for r in results if (r.moves is not None) == reachable]
            axes[0, 0].scatter(
                [getattr(r, a + "_visited") for r in subset],
                [getattr(r, a + "_ms") for r in subset],
                color=COLORS[i],
                marker=marker,
                alpha=0.65,
                label=f"{a.upper()} {'reachable' if reachable else 'unreachable'}",
            )
    axes[0, 0].set(xlabel="Visited nodes", ylabel="Median time (ms)")
    axes[0, 0].legend(fontsize=8)
    for reachable, marker in ((True, "o"), (False, "x")):
        subset = [
            r
            for r in results
            if (r.moves is not None) == reachable and r.speedup is not None
        ]
        axes[0, 1].scatter(
            [100 * r.reduction for r in subset],
            [r.speedup for r in subset],
            marker=marker,
            label=str(reachable),
        )
    axes[0, 1].axhline(1, color="gray", linestyle="--")
    axes[0, 1].set(xlabel="Node reduction (%)", ylabel="Speedup")
    axes[0, 1].legend(title="Reachable")
    groups = [g for g in aggregate(results) if g["count"] and g["scenario"] == "random"]
    if not groups:
        groups = [g for g in aggregate(results) if g["count"]]
    x = np.arange(len(groups))
    for i, a in enumerate(("bfs", "astar")):
        axes[1, 0].bar(
            x + (i - 0.5) * 0.4,
            [g[a + "_ms"] for g in groups],
            0.4,
            color=COLORS[i],
            label=a.upper(),
        )
    axes[1, 0].set(
        ylabel="Median of map medians (ms)", xlabel="Group index (sorted conditions)"
    )
    axes[1, 0].legend()
    r = results[0]
    axes[1, 1].boxplot(
        [np.array(r.bfs_times_ns) / 1e6, np.array(r.astar_times_ns) / 1e6],
        whis=(0, 100),
    )
    axes[1, 1].set(
        xticks=[1, 2],
        xticklabels=["BFS", "A*"],
        ylabel="Time (ms)",
        title=f"First case: {r.case.scenario}, {r.case.size}, {r.case.position}",
    )
    return fig
