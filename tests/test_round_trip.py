import numpy as np
import pytest

from robotics.map import GridMap
from robotics.planner import astar, bfs
from robotics.robot import Robot
from robotics.simulator import MissionStatus, simulate_round_trip


@pytest.fixture
def grid_map():
    grid = np.zeros((5, 7), dtype=np.uint8)
    grid[1:4, 3] = 1
    return GridMap(grid)


@pytest.mark.parametrize("planner", [bfs, astar])
def test_round_trip(grid_map, planner):
    start, goal = (2, 1), (2, 5)
    result = simulate_round_trip(grid_map, start, goal, planner=planner)
    assert result.status is MissionStatus.COMPLETED
    assert result.final_position == start
    assert result.moves == 16
    assert result.outbound_moves == result.return_moves == 8
    assert result.outbound_path is not None
    assert result.return_path is not None
    assert result.outbound_path[-1] == goal
    assert result.history == result.outbound_path + result.return_path[1:]
    assert all(
        b in grid_map.neighbors(a) for a, b in zip(result.history, result.history[1:])
    )


@pytest.mark.parametrize("target", [(2, 3), (0, 2), (1, 1), (-1, 2), (2, 2)])
def test_invalid_move(grid_map, target):
    robot = Robot(grid_map, (2, 2))
    with pytest.raises(ValueError):
        robot.move(target)
    assert robot.history == ((2, 2),)
    assert robot.position == (2, 2)


def test_move(grid_map):
    robot = Robot(grid_map, (2, 2))
    robot.move((1, 2))
    assert robot.position == (1, 2)
    assert robot.history == ((2, 2), (1, 2))


@pytest.mark.parametrize("planner", [bfs, astar])
def test_same_endpoint(grid_map, planner):
    result = simulate_round_trip(grid_map, (0, 0), (0, 0), planner=planner)
    assert result.status is MissionStatus.COMPLETED
    assert result.moves == 0
    assert result.outbound_moves == result.return_moves == 0
    assert result.history == ((0, 0),)


@pytest.mark.parametrize("planner", [bfs, astar])
def test_unreachable(planner):
    grid_map = GridMap(np.array([[0, 1, 0]]))
    result = simulate_round_trip(grid_map, (0, 0), (0, 2), planner=planner)
    assert result.status is MissionStatus.OUTBOUND_UNREACHABLE
    assert result.outbound_path is None
    assert result.return_path is None
    assert result.moves == 0
    assert result.outbound_moves == result.return_moves == 0


@pytest.mark.parametrize(
    "start,goal",
    [((2, 3), (0, 0)), ((0, 0), (2, 3)), ((-1, 0), (0, 0)), ((0, 0), (5, 0))],
)
def test_invalid_endpoints(grid_map, start, goal):
    with pytest.raises(ValueError):
        simulate_round_trip(grid_map, start, goal)


def test_independent_return_planning(grid_map):
    calls = []

    def planner(grid, start, goal):
        calls.append((start, goal))
        return astar(grid, start, goal)

    simulate_round_trip(grid_map, (2, 1), (2, 5), planner=planner)
    assert calls == [((2, 1), (2, 5)), ((2, 5), (2, 1))]


def test_return_failure(grid_map):
    def planner(grid, start, goal):
        return None if start == (2, 5) else astar(grid, start, goal)

    result = simulate_round_trip(grid_map, (2, 1), (2, 5), planner=planner)
    assert result.status is MissionStatus.RETURN_UNREACHABLE
    assert result.final_position == (2, 5)
    assert result.moves == 8
    assert result.outbound_moves == 8
    assert result.return_moves == 0
    assert result.return_path is None


@pytest.mark.parametrize(
    "path", [[], [(2, 5)], [(2, 1), (2, 5)], [(2, 1), (2, 2), (2, 3), (2, 5)]]
)
def test_invalid_planner_path(grid_map, path):
    with pytest.raises(ValueError):
        simulate_round_trip(grid_map, (2, 1), (2, 5), planner=lambda *_: path)


def test_history_snapshot(grid_map):
    robot = Robot(grid_map, (2, 2))
    snapshot = robot.history
    robot.move((1, 2))
    assert snapshot == ((2, 2),)
    assert robot.history == ((2, 2), (1, 2))


@pytest.mark.parametrize(
    "path", [[], [(2, 5)], [(2, 1), (2, 2), (2, 3), (2, 5)], [(2, 1), (1, 1), (2, 5)]]
)
def test_invalid_path_no_movement(grid_map, path):
    from robotics.simulator import RoundTripSimulator

    sim = RoundTripSimulator(grid_map, (2, 1), (2, 5), planner=lambda *_: path)
    before = sim.snapshot
    with pytest.raises(ValueError):
        sim.step()
    assert sim.snapshot == before


@pytest.mark.parametrize("planner", [bfs, astar])
def test_large_round_trip(planner):
    grid = np.zeros((50, 50), dtype=np.uint8)
    grid[1:-1, 25] = 1
    grid_map = GridMap(grid)
    result = simulate_round_trip(grid_map, (25, 1), (25, 48), planner=planner)
    assert result.status is MissionStatus.COMPLETED
    assert result.outbound_moves == result.return_moves == 95
    assert result.moves == 190
    assert result.final_position == (25, 1)
    assert all(
        b in grid_map.neighbors(a) for a, b in zip(result.history, result.history[1:])
    )
