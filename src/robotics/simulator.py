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


def _follow(
    robot: Robot,
    grid_map: GridMap,
    target: GridPosition,
    planner: Planner,
) -> tuple[GridPosition, ...] | None:
    path = planner(grid_map, robot.position, target)
    if path is None:
        return None
    # Validate the entire path before executing any movement.
    if not path or path[0] != robot.position or path[-1] != target:
        raise ValueError("planner returned invalid path endpoints")
    if any(b not in grid_map.neighbors(a) for a, b in zip(path, path[1:])):
        raise ValueError("planner returned an invalid move")
    for cell in path[1:]:
        robot.move(cell)
    return tuple(path)


def simulate_round_trip(
    grid_map: GridMap,
    start: GridPosition,
    goal: GridPosition,
    *,
    planner: Planner = astar,
) -> MissionResult:
    """Run one mission; invalid endpoints raise ValueError."""
    robot = Robot(grid_map, start)
    if not grid_map.is_free(goal):
        raise ValueError("goal must be a free cell")
    outbound = _follow(robot, grid_map, goal, planner)
    returning = None
    if outbound is None:
        status = MissionStatus.OUTBOUND_UNREACHABLE
    else:
        returning = _follow(robot, grid_map, start, planner)
        status = (
            MissionStatus.RETURN_UNREACHABLE
            if returning is None
            else MissionStatus.COMPLETED
        )
    return MissionResult(start, goal, status, outbound, returning, robot.history)
