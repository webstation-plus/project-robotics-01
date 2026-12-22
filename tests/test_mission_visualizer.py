import matplotlib
import numpy as np

matplotlib.use("Agg")

import matplotlib.pyplot as plt

from robotics.map import GridMap
from robotics.mission_visualizer import plot_mission
from robotics.simulator import simulate_round_trip


def test_plot_mission(tmp_path):
    grid_map = GridMap(np.zeros((3, 3), dtype=np.uint8))
    result = simulate_round_trip(grid_map, (0, 0), (2, 2))
    fig, ax = plt.subplots()
    try:
        assert plot_mission(grid_map, result, ax=ax) is ax
        assert len(ax.lines) == 2
        assert len(ax.collections) == 1
        assert ax.get_ylim() == (2.5, -0.5)
        path = tmp_path / "mission.png"
        fig.savefig(path)
        assert path.stat().st_size > 0
    finally:
        plt.close(fig)


def test_failure_modes_and_same_endpoint(tmp_path):
    from robotics.planner import astar

    grid_map = GridMap(np.zeros((3, 3), dtype=np.uint8))
    blocked = GridMap(np.array([[0, 1, 0]]))
    cases = [
        (blocked, simulate_round_trip(blocked, (0, 0), (0, 2)), []),
        (
            grid_map,
            simulate_round_trip(
                grid_map,
                (0, 0),
                (2, 2),
                planner=lambda g, s, t: None if s == (2, 2) else astar(g, s, t),
            ),
            ["Outbound"],
        ),
        (
            grid_map,
            simulate_round_trip(grid_map, (0, 0), (0, 0)),
            ["Outbound", "Return"],
        ),
    ]
    for i, (g, result, labels) in enumerate(cases):
        ax = plot_mission(g, result)
        try:
            assert [line.get_label() for line in ax.lines] == labels
            assert result.status.value in ax.get_title()
            assert (
                tuple(ax.collections[0].get_offsets()[0]) == result.final_position[::-1]
            )
            if result.start == result.goal:
                assert [t.get_text() for t in ax.texts] == ["S/G"]
            path = tmp_path / f"case-{i}.png"
            ax.figure.savefig(path)
            assert path.stat().st_size > 0
        finally:
            plt.close(ax.figure)


def test_display_modes():
    grid_map = GridMap(np.zeros((3, 3), dtype=np.uint8))
    result = simulate_round_trip(grid_map, (0, 0), (2, 2))
    for mode, labels, position in (
        ("all", ["Outbound", "Return"], result.start),
        ("outbound", ["Outbound"], result.goal),
        ("return", ["Return"], result.start),
    ):
        ax = plot_mission(grid_map, result, mode=mode)
        try:
            assert [line.get_label() for line in ax.lines] == labels
            assert tuple(ax.collections[0].get_offsets()[0]) == position[::-1]
            assert any(t.arrow_patch is not None for t in ax.texts)
            assert len(ax.get_xticks(minor=True)) == 4
        finally:
            plt.close(ax.figure)
