"""Draw recorded movement without running the simulator again."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.axes import Axes
from matplotlib.colors import ListedColormap

from .map import GridMap
from .simulator import MissionResult


def plot_mission(
    grid_map: GridMap,
    result: MissionResult,
    *,
    ax: Axes | None = None,
    mode: str = "all",
) -> Axes:
    """Draw a matching mission on an empty Axes; robot marks the selected leg end."""
    if mode not in ("all", "outbound", "return"):
        raise ValueError("invalid display mode")
    if ax is None:
        _, ax = plt.subplots()
    height, width = grid_map.shape
    ax.imshow(
        grid_map.to_numpy(),
        cmap=ListedColormap(["white", "#77838D"]),
        vmin=0,
        vmax=1,
        origin="upper",
        interpolation="nearest",
    )
    for leg, path, label, color, style in (
        ("outbound", result.outbound_path, "Outbound", "#247F85", "-"),
        ("return", result.return_path, "Return", "#D97706", "--"),
    ):
        if path is None or mode not in ("all", leg):
            continue
        rows, cols = zip(*path)
        ax.plot(cols, rows, color=color, linestyle=style, label=label)
        # Limit arrow density on long paths; always show the final direction.
        stride = max(1, (len(path) - 1 + 19) // 20)
        indices = set(range(0, len(path) - 1, stride))
        if len(path) > 1:
            indices.add(len(path) - 2)
        for i in sorted(indices):
            a, b = path[i], path[i + 1]
            ax.annotate(
                "",
                xy=(b[1], b[0]),
                xytext=(a[1], a[0]),
                arrowprops=dict(
                    arrowstyle="->", color=color, lw=1.2, shrinkA=3, shrinkB=3
                ),
            )
    endpoints = (
        ((result.start, "S/G"),)
        if result.start == result.goal
        else ((result.start, "S"), (result.goal, "G"))
    )
    for pos, label in endpoints:
        ax.annotate(
            label,
            (pos[1], pos[0]),
            xytext=(0, 9),
            textcoords="offset points",
            ha="center",
        )
    position = result.final_position
    if mode == "outbound":
        position = result.outbound_path[-1] if result.outbound_path else result.start
    row, col = position
    ax.scatter(col, row, color="#183B56", label="Robot", zorder=5)
    ax.set_xticks(np.arange(0, width, max(1, width // 10)))
    ax.set_yticks(np.arange(0, height, max(1, height // 10)))
    ax.set_xticks(np.arange(-0.5, width, 1), minor=True)
    ax.set_yticks(np.arange(-0.5, height, 1), minor=True)
    ax.grid(which="minor", color="#BCC8D2", linewidth=0.4)
    ax.tick_params(which="minor", length=0)
    ax.set(
        xlim=(-0.5, width - 0.5),
        ylim=(height - 0.5, -0.5),
        xlabel="Column",
        ylabel="Row",
        aspect="equal",
        title=f"{mode} | {result.status.value}\n"
        f"Outbound: {result.outbound_moves} | Return: {result.return_moves}"
        f" | Total: {result.moves}",
    )
    if mode == "return" and result.return_path is None:
        ax.set_title(ax.get_title() + "\nReturn path unavailable")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.18), ncol=3)
    return ax
