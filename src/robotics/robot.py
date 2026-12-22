"""Point robot moving on a static occupancy grid."""

from .map import GridMap, GridPosition


class Robot:
    def __init__(self, grid_map: GridMap, start: GridPosition) -> None:
        if not grid_map.is_free(start):
            raise ValueError("start must be a free cell")
        self._map = grid_map
        self._position = start
        self._history = [start]

    @property
    def position(self) -> GridPosition:
        return self._position

    @property
    def history(self) -> tuple[GridPosition, ...]:
        return tuple(self._history)

    def move(self, target: GridPosition) -> None:
        """Move exactly one legal step; reject invalid moves without mutation."""
        if target not in self._map.neighbors(self._position):
            raise ValueError("target must be a free four-connected neighbor")
        self._position = target
        self._history.append(target)
