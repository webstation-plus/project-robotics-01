"""Tests for A* search."""

import numpy as np
import pytest

from robotics import planner
from robotics.map import GridMap
from robotics.planner import astar, bfs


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
    path = astar(grid_map, (0, 0), (2, 3))
    assert_valid_path(grid_map, path, (0, 0), (2, 3), 5)


def test_detour():
    grid = np.zeros((5, 7), dtype=np.uint8)
    grid[1:4, 3] = 1
    grid_map = GridMap(grid)
    path = astar(grid_map, (2, 1), (2, 5))
    assert_valid_path(grid_map, path, (2, 1), (2, 5), 8)


def test_unreachable():
    grid_map = GridMap(np.array([[0, 1, 0], [0, 1, 0]]))
    assert astar(grid_map, (0, 0), (0, 2)) is None


def test_diagonal_is_not_allowed():
    grid_map = GridMap(np.array([[0, 1], [1, 0]]))
    assert astar(grid_map, (0, 0), (1, 1)) is None


def test_same_start_and_goal():
    grid_map = GridMap(np.zeros((3, 3), dtype=np.uint8))
    assert astar(grid_map, (1, 1), (1, 1)) == [(1, 1)]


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
        astar(grid_map, start, goal)


@pytest.mark.parametrize("endpoint", ["start", "goal"])
def test_blocked_endpoint(endpoint):
    grid_map = GridMap(np.array([[0, 1, 0]]))
    start, goal = (0, 0), (0, 2)
    if endpoint == "start":
        start = (0, 1)
    else:
        goal = (0, 1)
    with pytest.raises(ValueError, match=f"{endpoint} is blocked"):
        astar(grid_map, start, goal)


@pytest.mark.parametrize("pos", [(0, 1), (-1, 0)])
def test_same_invalid_endpoint(pos):
    grid_map = GridMap(np.array([[0, 1]]))
    with pytest.raises(ValueError):
        astar(grid_map, pos, pos)


@pytest.mark.parametrize(
    "shape,start,goal,moves",
    [
        ((1, 1), (0, 0), (0, 0), 0),
        ((1, 5), (0, 0), (0, 4), 4),
        ((5, 1), (4, 0), (0, 0), 4),
    ],
)
def test_special_shapes(shape, start, goal, moves):
    grid_map = GridMap(np.zeros(shape, dtype=np.uint8))
    assert_valid_path(grid_map, astar(grid_map, start, goal), start, goal, moves)


def test_unique_shortest_path():
    grid_map = GridMap(np.array([[0, 0, 1], [1, 0, 0]]))
    assert astar(grid_map, (0, 0), (1, 2)) == [(0, 0), (0, 1), (1, 1), (1, 2)]


def test_multiple_shortest_paths():
    grid_map = GridMap(np.zeros((2, 2), dtype=np.uint8))
    assert_valid_path(grid_map, astar(grid_map, (0, 0), (1, 1)), (0, 0), (1, 1), 2)


def test_grid_is_unchanged():
    grid = np.array([[0, 1, 0], [0, 0, 0]], dtype=np.uint8)
    grid_map = GridMap(grid)
    before = grid_map.to_numpy()
    astar(grid_map, (0, 0), (0, 2))
    np.testing.assert_array_equal(grid_map.to_numpy(), before)
    np.testing.assert_array_equal(grid, before)


@pytest.mark.parametrize("seed", range(20))
def test_matches_bfs_on_random_maps(seed):
    rng = np.random.default_rng(seed)
    grid = (rng.random((10, 12)) < 0.3).astype(np.uint8)
    start, goal = (0, 0), (9, 11)
    grid[start] = grid[goal] = 0
    grid_map = GridMap(grid)
    expected = bfs(grid_map, start, goal)
    actual = astar(grid_map, start, goal)
    if expected is None:
        assert actual is None
    else:
        assert_valid_path(grid_map, actual, start, goal, len(expected) - 1)


def test_improves_cost_and_parent(monkeypatch):
    grid_map = GridMap(
        np.array(
            [
                [0, 0, 0, 0, 0],
                [0, 1, 0, 0, 0],
                [0, 0, 0, 0, 0],
                [1, 1, 0, 1, 1],
                [0, 0, 0, 0, 0],
            ]
        )
    )
    target = (2, 2)
    costs = []
    original_push = planner.heappush

    def record_push(heap, item):
        f, h, pos = item
        if pos == target:
            costs.append(f - h)
        original_push(heap, item)

    monkeypatch.setattr(planner, "heappush", record_push)
    path = astar(grid_map, (0, 0), (4, 4))

    assert costs == [6, 4]
    assert_valid_path(grid_map, path, (0, 0), (4, 4), 8)
    assert path[path.index(target) - 1] == (1, 2)


def test_skips_stale_heap_entry(monkeypatch):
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
    target = (2, 0)
    popped_costs = []
    expanded_costs = []
    original_pop = planner.heappop
    original_neighbors = grid_map.neighbors

    def record_pop(heap):
        item = original_pop(heap)
        f, h, pos = item
        if pos == target:
            popped_costs.append(f - h)
        return item

    def record_neighbors(pos):
        if pos == target:
            expanded_costs.append(popped_costs[-1])
        return original_neighbors(pos)

    monkeypatch.setattr(planner, "heappop", record_pop)
    monkeypatch.setattr(grid_map, "neighbors", record_neighbors)

    assert astar(grid_map, (0, 0), (3, 4)) is None
    assert popped_costs == [2, 4]
    assert expanded_costs == [2]
