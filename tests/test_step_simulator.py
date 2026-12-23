import numpy as np
import pytest

from robotics.map import GridMap
from robotics.planner import astar, bfs
from robotics.simulator import MissionPhase, MissionStatus, RoundTripSimulator


@pytest.mark.parametrize("planner", [bfs, astar])
@pytest.mark.parametrize("size", [5, 50])
def test_steps(planner, size):
    grid = np.zeros((size, size), dtype=np.uint8)
    grid[1:-1, size // 2] = 1
    m = GridMap(grid)
    start, goal = (size // 2, 0), (size // 2, size - 1)
    sim = RoundTripSimulator(m, start, goal, planner=planner)
    initial = sim.snapshot
    with pytest.raises(RuntimeError):
        sim.result()
    while not sim.is_finished:
        old = sim.snapshot
        new = sim.step()
        assert new.moves - old.moves in (0, 1)
        if new.moves > old.moves:
            assert new.position in m.neighbors(old.position)
        assert new.moves == len(new.history) - 1
    outbound = tuple(planner(m, start, goal))
    returning = tuple(planner(m, goal, start))
    assert sim.result().history == outbound + returning[1:]
    assert sim.result().status is MissionStatus.COMPLETED
    assert sim.step() == sim.snapshot
    sim.reset()
    assert sim.snapshot == initial


def test_planning_events():
    m = GridMap(np.zeros((1, 2)))
    sim = RoundTripSimulator(m, (0, 0), (0, 1))
    assert sim.step().phase is MissionPhase.OUTBOUND_MOVING
    assert sim.snapshot.moves == 0
    assert sim.step().phase is MissionPhase.RETURN_PLANNING
    assert sim.step().phase is MissionPhase.RETURN_MOVING
    assert sim.snapshot.moves == 1
    assert sim.step().status is MissionStatus.COMPLETED


def test_invalid_path():
    m = GridMap(np.zeros((1, 3)))
    sim = RoundTripSimulator(m, (0, 0), (0, 2), planner=lambda *_: [(0, 0), (0, 2)])
    old = sim.snapshot
    with pytest.raises(ValueError):
        sim.step()
    assert sim.snapshot == old


def test_return_failure():
    m = GridMap(np.zeros((1, 2)))

    def planner(grid, start, goal):
        return None if start == (0, 1) else astar(grid, start, goal)

    sim = RoundTripSimulator(m, (0, 0), (0, 1), planner=planner)
    for _ in range(3):
        sim.step()
    assert sim.result().status is MissionStatus.RETURN_UNREACHABLE
    assert sim.result().history == ((0, 0), (0, 1))


@pytest.mark.parametrize("planner", [bfs, astar])
@pytest.mark.parametrize("goal", [(0, 0), (0, 2), (2, 0)])
def test_batch_equivalence(planner, goal):
    from robotics.simulator import simulate_round_trip

    m = GridMap(np.array([[0, 0, 0], [1, 1, 1], [0, 0, 0]]))
    sim = RoundTripSimulator(m, (0, 0), goal, planner=planner)
    initial = sim.snapshot
    while not sim.is_finished:
        sim.step()
    assert sim.result() == simulate_round_trip(m, (0, 0), goal, planner=planner)
    assert initial.history == ((0, 0),)
    assert initial.moves == 0
    sim.reset()
    assert sim.snapshot == initial


def test_invalid_return_preserves_snapshot():
    m = GridMap(np.zeros((1, 3)))
    sim = RoundTripSimulator(
        m,
        (0, 0),
        (0, 2),
        planner=lambda m, s, g: astar(m, s, g) if s == (0, 0) else [s, g],
    )
    for _ in range(3):
        sim.step()
    before = sim.snapshot
    with pytest.raises(ValueError):
        sim.step()
    assert sim.snapshot == before
