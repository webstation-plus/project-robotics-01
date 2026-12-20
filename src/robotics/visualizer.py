"""Draw a completed search without running the planner."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.axes import Axes
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

from .map import GridMap, GridPosition
from .planner import SearchResult


def plot_search(
    grid_map: GridMap,
    start: GridPosition,
    goal: GridPosition,
    result: SearchResult,
    *,
    ax: Axes | None = None,
    title: str = "Path planning",
    show_order: bool = False,
) -> Axes:
    """Draw a matching search result and return its Axes.

    Create an Axes if none is supplied. Optionally label valid pop order.
    The map is not modified; result validity is assumed.
    """
    if ax is None:
        _, ax = plt.subplots()
    height, width = grid_map.shape
    cells = grid_map.to_numpy()
    for pos in result.visited_order:
        cells[pos] = 2
    ax.imshow(
        cells,
        cmap=ListedColormap(["white", "#77838D", "#CDE7E5"]),
        vmin=0,
        vmax=2,
        origin="upper",
        interpolation="nearest",
    )
    if result.path is not None:
        rows, cols = zip(*result.path)
        ax.plot(cols, rows, color="#247F85", linewidth=2.5)
    if show_order:
        for index, (row, col) in enumerate(result.visited_order, start=1):
            if (row, col) not in (start, goal):
                ax.text(
                    col - 0.4,
                    row - 0.4,
                    str(index),
                    ha="left",
                    va="top",
                    fontsize=8,
                    zorder=3,
                )
    endpoints = [(start, "S", "#183B56"), (goal, "G", "#D97706")]
    if start == goal:
        endpoints = [(start, "SG", "#183B56")]
    for (row, col), label, color in endpoints:
        ax.scatter(col, row, color=color, s=160, zorder=4)
        ax.text(col, row, label, color="white", ha="center", va="center", zorder=5)
    ax.set_xticks(np.arange(width))
    ax.set_yticks(np.arange(height))
    ax.set_xticks(np.arange(-0.5, width, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, height, 1), minor=True)
    ax.grid(which="minor", color="#D4DCE2")
    ax.tick_params(which="minor", bottom=False, left=False)
    ax.set_xlim(-0.5, width - 0.5)
    ax.set_ylim(height - 0.5, -0.5)
    ax.set_aspect("equal")
    ax.set_xlabel("Column")
    ax.set_ylabel("Row")
    moves = "unreachable" if result.path is None else str(len(result.path) - 1)
    ax.set_title(f"{title} | visited: {result.visited_count} | moves: {moves}")
    handles = [
        Patch(facecolor="white", edgecolor="#D4DCE2", label="Unrecorded free"),
        Patch(facecolor="#77838D", label="Obstacle"),
        Patch(facecolor="#CDE7E5", label="Visited"),
        Line2D([], [], color="#247F85", linewidth=2.5, label="Path"),
        Line2D([], [], marker="o", color="#183B56", linestyle="none", label="S / SG"),
        Line2D([], [], marker="o", color="#D97706", linestyle="none", label="G"),
    ]
    ax.legend(
        handles=handles,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.18),
        ncol=3,
        fontsize=8,
        frameon=False,
    )
    return ax
