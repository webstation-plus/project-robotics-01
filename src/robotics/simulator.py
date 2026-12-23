"""Plan and execute outbound and return journeys independently."""

from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum

from .map import GridMap, GridPosition
from .planner import astar
from .robot import Robot

Planner = Callable[[GridMap, GridPosition, GridPosition], list[GridPosition] | None]


class MissionStatus(str, Enum):
    COMPLETED = "completed"
    OUTBOUND_UNREACHABLE = "outbound_unreachable"
    RETURN_UNREACHABLE = "return_unreachable"


@dataclass(frozen=True)
class MissionResult:
    start: GridPosition
    goal: GridPosition
    status: MissionStatus
    outbound_path: tuple[GridPosition, ...] | None
    return_path: tuple[GridPosition, ...] | None
    history: tuple[GridPosition, ...]

    @property
    def final_position(self) -> GridPosition:
        return self.history[-1]

    @property
    def outbound_moves(self) -> int:
        return 0 if self.outbound_path is None else len(self.outbound_path) - 1

    @property
    def return_moves(self) -> int:
        return 0 if self.return_path is None else len(self.return_path) - 1

    @property
    def moves(self) -> int:
        return len(self.history) - 1


def _plan(
    robot: Robot, grid_map: GridMap, target: GridPosition, planner: Planner
) -> tuple[GridPosition, ...] | None:
    path = planner(grid_map, robot.position, target)
    if path is None:
        return None
    if not path or path[0] != robot.position or path[-1] != target:
        raise ValueError("planner returned invalid path endpoints")
    if any(b not in grid_map.neighbors(a) for a, b in zip(path, path[1:])):
        raise ValueError("planner returned an invalid move")
    return tuple(path)


class MissionPhase(str, Enum):
    OUTBOUND_PLANNING = "outbound_planning"
    OUTBOUND_MOVING = "outbound_moving"
    RETURN_PLANNING = "return_planning"
    RETURN_MOVING = "return_moving"
    FINISHED = "finished"


@dataclass(frozen=True)
class MissionSnapshot:
    phase: MissionPhase
    status: MissionStatus | None
    position: GridPosition
    history: tuple[GridPosition, ...]
    outbound_path: tuple[GridPosition, ...] | None
    return_path: tuple[GridPosition, ...] | None
    outbound_moves: int
    return_moves: int

    @property
    def moves(self) -> int:
        return self.outbound_moves + self.return_moves


class RoundTripSimulator:
    """Advance one planning event or one legal movement per step."""

    def __init__(
        self,
        grid_map: GridMap,
        start: GridPosition,
        goal: GridPosition,
        *,
        planner: Planner = astar,
    ) -> None:
        self._map = grid_map
        self._start = start
        self._goal = goal
        self._planner = planner
        if not grid_map.is_free(goal):
            raise ValueError("goal must be a free cell")
        self.reset()

    def reset(self) -> None:
        self._robot = Robot(self._map, self._start)
        self._phase = MissionPhase.OUTBOUND_PLANNING
        self._status = None
        self._outbound = None
        self._return = None
        self._index = 1
        self._outbound_moves = 0
        self._return_moves = 0

    @property
    def is_finished(self) -> bool:
        return self._phase is MissionPhase.FINISHED

    @property
    def snapshot(self) -> MissionSnapshot:
        return MissionSnapshot(
            self._phase,
            self._status,
            self._robot.position,
            self._robot.history,
            self._outbound,
            self._return,
            self._outbound_moves,
            self._return_moves,
        )

    def _finish(self, status: MissionStatus) -> None:
        self._status = status
        self._phase = MissionPhase.FINISHED

    def step(self) -> MissionSnapshot:
        self._advance()
        return self.snapshot

    def _advance(self) -> None:
        if self.is_finished:
            return
        if self._phase is MissionPhase.OUTBOUND_PLANNING:
            self._outbound = _plan(self._robot, self._map, self._goal, self._planner)
            if self._outbound is None:
                self._finish(MissionStatus.OUTBOUND_UNREACHABLE)
            elif len(self._outbound) == 1:
                self._phase = MissionPhase.RETURN_PLANNING
            else:
                self._phase = MissionPhase.OUTBOUND_MOVING
        elif self._phase is MissionPhase.RETURN_PLANNING:
            self._return = _plan(self._robot, self._map, self._start, self._planner)
            self._index = 1
            if self._return is None:
                self._finish(MissionStatus.RETURN_UNREACHABLE)
            elif len(self._return) == 1:
                self._finish(MissionStatus.COMPLETED)
            else:
                self._phase = MissionPhase.RETURN_MOVING
        elif self._phase is MissionPhase.OUTBOUND_MOVING:
            assert self._outbound is not None
            self._robot.move(self._outbound[self._index])
            self._outbound_moves += 1
            self._index += 1
            if self._index == len(self._outbound):
                self._phase = MissionPhase.RETURN_PLANNING
        elif self._phase is MissionPhase.RETURN_MOVING:
            assert self._return is not None
            self._robot.move(self._return[self._index])
            self._return_moves += 1
            self._index += 1
            if self._index == len(self._return):
                self._finish(MissionStatus.COMPLETED)

    def run(self) -> MissionResult:
        while not self.is_finished:
            self._advance()
        return self.result()

    def result(self) -> MissionResult:
        if not self.is_finished:
            raise RuntimeError("mission is not finished")
        assert self._status is not None
        return MissionResult(
            self._start,
            self._goal,
            self._status,
            self._outbound,
            self._return,
            self._robot.history,
        )


def simulate_round_trip(
    grid_map: GridMap,
    start: GridPosition,
    goal: GridPosition,
    *,
    planner: Planner = astar,
) -> MissionResult:
    simulator = RoundTripSimulator(grid_map, start, goal, planner=planner)
    return simulator.run()
