import numpy as np
import pytest

from robotics.map import GridMap
from robotics.planner import astar, astar_with_trace, bfs, bfs_with_trace


@pytest.mark.parametrize(
    "plain,traced,count", [(bfs, bfs_with_trace, 29), (astar, astar_with_trace, 13)]
)
def test_trace(plain, traced, count):
    grid = np.zeros((5, 7), dtype=np.uint8)
    grid[1:4, 3] = 1
    grid_map = GridMap(grid)
    start, goal = (2, 1), (2, 5)
    result = traced(grid_map, start, goal)
    assert result.path == tuple(plain(grid_map, start, goal))
    assert result.visited_count == count
    assert result.visited_order[0] == start
    assert result.visited_order[-1] == goal
    assert len(set(result.visited_order)) == count
    assert all(grid_map.is_free(pos) for pos in result.visited_order)


@pytest.mark.parametrize("traced", [bfs_with_trace, astar_with_trace])
@pytest.mark.parametrize("same", [True, False])
def test_edge_cases(traced, same):
    grid_map = GridMap(np.array([[0, 1, 0]]))
    start = (0, 0)
    goal = start if same else (0, 2)
    result = traced(grid_map, start, goal)
    assert result.path == (((0, 0),) if same else None)
    assert result.visited_order == ((0, 0),)


def test_trace_excludes_stale_entries():
    grid_map = GridMap(
        np.array(
            [
                [0, 0, 1, 0, 0],
                [0, 0, 1, 1, 1],
                [0, 0, 1, 1, 0],
                [1, 0, 0, 1, 0],
            ]
        )
    )
    result = astar_with_trace(grid_map, (0, 0), (3, 4))
    assert result.path is None
    assert result.visited_order.count((2, 0)) == 1
    assert result.visited_count == 8


@pytest.mark.parametrize("traced", [bfs_with_trace, astar_with_trace])
@pytest.mark.parametrize("endpoint", ["start", "goal"])
@pytest.mark.parametrize("pos", [(-1, 0), (0, -1), (3, 0), (0, 4), (1, 1)])
def test_invalid_endpoint(traced, endpoint, pos):
    grid = np.zeros((3, 4), dtype=np.uint8)
    grid[1, 1] = 1
    start, goal = (0, 0), (2, 3)
    if endpoint == "start":
        start = pos
    else:
        goal = pos
    reason = "blocked" if pos == (1, 1) else "out of bounds"
    with pytest.raises(ValueError, match=f"{endpoint} is {reason}"):
        traced(GridMap(grid), start, goal)


@pytest.mark.parametrize("traced", [bfs_with_trace, astar_with_trace])
@pytest.mark.parametrize("pos", [(0, 1), (-1, 0)])
def test_same_invalid_endpoint(traced, pos):
    with pytest.raises(ValueError, match="start is"):
        traced(GridMap(np.array([[0, 1]])), pos, pos)
