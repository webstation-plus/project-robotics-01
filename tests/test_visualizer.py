import matplotlib
import numpy as np
import pytest

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from robotics.map import GridMap  # noqa: E402
from robotics.planner import (  # noqa: E402
    astar_with_trace,
    bfs_with_trace,
)
from robotics.visualizer import plot_search  # noqa: E402


@pytest.mark.parametrize("traced", [bfs_with_trace, astar_with_trace])
@pytest.mark.parametrize("same", [True, False])
def test_plot_edge_cases(traced, same):
    grid_map = GridMap(np.array([[0, 1, 0]]))
    start = (0, 0)
    goal = start if same else (0, 2)
    result = traced(grid_map, start, goal)
    ax = plot_search(grid_map, start, goal, result)
    try:
        assert len(ax.lines) == int(same)
        assert len(ax.collections) == (1 if same else 2)
    finally:
        plt.close(ax.figure)


def test_plot_coordinates(tmp_path):
    grid_map = GridMap(np.array([[0, 0, 1], [0, 0, 0]]))
    before = grid_map.to_numpy()
    start, goal = (0, 0), (1, 2)
    result = astar_with_trace(grid_map, start, goal)
    ax = plot_search(grid_map, start, goal, result, show_order=True)
    try:
        rows, cols = zip(*result.path)
        np.testing.assert_array_equal(ax.lines[0].get_xdata(), cols)
        np.testing.assert_array_equal(ax.lines[0].get_ydata(), rows)
        assert ax.get_ylim() == (1.5, -0.5)
        expected = before.copy()
        for pos in result.visited_order:
            expected[pos] = 2
        np.testing.assert_array_equal(ax.images[0].get_array(), expected)
        numbers = {
            text.get_text(): text.get_position()
            for text in ax.texts
            if text.get_text().isdigit()
        }
        assert numbers == {
            str(i): (col - 0.4, row - 0.4)
            for i, (row, col) in enumerate(result.visited_order, 1)
            if (row, col) not in (start, goal)
        }
        assert [text.get_text() for text in ax.get_legend().get_texts()] == [
            "Unrecorded free",
            "Obstacle",
            "Visited",
            "Path",
            "S / SG",
            "G",
        ]
        np.testing.assert_array_equal(grid_map.to_numpy(), before)
        output = tmp_path / "search.png"
        ax.figure.savefig(output)
        assert output.stat().st_size > 0
    finally:
        plt.close(ax.figure)


def test_hide_order_and_reuse_axes():
    grid_map = GridMap(np.zeros((2, 3), dtype=np.uint8))
    start, goal = (0, 0), (1, 2)
    result = bfs_with_trace(grid_map, start, goal)
    fig, ax = plt.subplots()
    try:
        assert plot_search(grid_map, start, goal, result, ax=ax) is ax
        assert {text.get_text() for text in ax.texts} == {"S", "G"}
    finally:
        plt.close(fig)
