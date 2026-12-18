"""Tests for breadth-first search."""
import numpy as np
import pytest

from robotics.map import GridMap
from robotics.planner import bfs


def assert_valid_path(grid_map, path, start, goal, moves):
    assert path is not None
    assert path[0] == start
    assert path[-1] == goal
    assert len(path) - 1 == moves
    assert all(grid_map.is_free(pos) for pos in path)
    assert len(set(path)) == len(path)
    for (r1, c1), (r2, c2) in zip(path, path[1:]):
        assert abs(r1 - r2) + abs(c1 - c2) == 1


def test_open_grid():
    grid_map = GridMap(np.zeros((3, 4), dtype=np.uint8))
    path = bfs(grid_map, (0, 0), (2, 3))
    assert_valid_path(grid_map, path, (0, 0), (2, 3), 5)


def test_detour():
    grid = np.zeros((5, 7), dtype=np.uint8)
    grid[1:4, 3] = 1
    grid_map = GridMap(grid)
    path = bfs(grid_map, (2, 1), (2, 5))
    assert_valid_path(grid_map, path, (2, 1), (2, 5), 8)


def test_unreachable():
    grid_map = GridMap(np.array([[0, 1, 0], [0, 1, 0]]))
    assert bfs(grid_map, (0, 0), (0, 2)) is None


def test_diagonal_is_not_allowed():
    grid_map = GridMap(np.array([[0, 1], [1, 0]]))
    assert bfs(grid_map, (0, 0), (1, 1)) is None


def test_same_start_and_goal():
    grid_map = GridMap(np.zeros((3, 3), dtype=np.uint8))
    assert bfs(grid_map, (1, 1), (1, 1)) == [(1, 1)]


@pytest.mark.parametrize("pos", [(-1, 0), (0, -1), (3, 0), (0, 4)])
@pytest.mark.parametrize("endpoint", ["start", "goal"])
def test_out_of_bounds(pos, endpoint):
    grid_map = GridMap(np.zeros((3, 4), dtype=np.uint8))
    start, goal = (0, 0), (2, 3)
    if endpoint == "start":
        start = pos
    else:
        goal = pos
    with pytest.raises(ValueError, match=f"{endpoint} is out of bounds"):
        bfs(grid_map, start, goal)


@pytest.mark.parametrize("endpoint", ["start", "goal"])
def test_blocked_endpoint(endpoint):
    grid_map = GridMap(np.array([[0, 1, 0]]))
    start, goal = (0, 0), (0, 2)
    if endpoint == "start":
        start = (0, 1)
    else:
        goal = (0, 1)
    with pytest.raises(ValueError, match=f"{endpoint} is blocked"):
        bfs(grid_map, start, goal)


@pytest.mark.parametrize("pos", [(0, 1), (-1, 0)])
def test_same_invalid_endpoint(pos):
    grid_map = GridMap(np.array([[0, 1]]))
    with pytest.raises(ValueError):
        bfs(grid_map, pos, pos)


@pytest.mark.parametrize(
    "shape,start,goal,moves",
    [((1, 1), (0, 0), (0, 0), 0),
     ((1, 5), (0, 0), (0, 4), 4),
     ((5, 1), (4, 0), (0, 0), 4)],
)
def test_special_shapes(shape, start, goal, moves):
    grid_map = GridMap(np.zeros(shape, dtype=np.uint8))
    assert_valid_path(grid_map, bfs(grid_map, start, goal), start, goal, moves)


def test_unique_shortest_path():
    grid_map = GridMap(np.array([[0, 0, 1], [1, 0, 0]]))
    assert bfs(grid_map, (0, 0), (1, 2)) == [
        (0, 0), (0, 1), (1, 1), (1, 2)
    ]


def test_multiple_shortest_paths():
    grid_map = GridMap(np.zeros((2, 2), dtype=np.uint8))
    assert_valid_path(grid_map, bfs(grid_map, (0, 0), (1, 1)),
                      (0, 0), (1, 1), 2)


def test_grid_is_unchanged():
    grid = np.array([[0, 1, 0], [0, 0, 0]], dtype=np.uint8)
    grid_map = GridMap(grid)
    before = grid_map.to_numpy()
    bfs(grid_map, (0, 0), (0, 2))
    np.testing.assert_array_equal(grid_map.to_numpy(), before)
    np.testing.assert_array_equal(grid, before)
