"""Occupancy-grid map for Project Robotics 01.

Coordinates are always (row, col). Cell values: 0 = free, 1 = blocked.
"""

from __future__ import annotations

import numpy as np

GridPosition = tuple[int, int]


class GridMap:
    """An immutable, rectangular, non-empty binary occupancy grid.

    The constructor and ``to_numpy`` both copy data, so callers cannot
    accidentally change the internal grid.
    """

    def __init__(self, grid: np.ndarray) -> None:
        data = np.asarray(grid)
        if data.ndim != 2 or 0 in data.shape:
            raise ValueError("grid must be a non-empty 2D array")
        if not np.all(np.isin(data, (0, 1))):
            raise ValueError("grid values must be 0 (free) or 1 (blocked)")
        self._grid = np.array(data, dtype=np.uint8, copy=True)

    @property
    def shape(self) -> tuple[int, int]:
        """Return (height, width)."""
        return self._grid.shape

    def in_bounds(self, pos: GridPosition) -> bool:
        """Return whether (row, col) lies inside the grid."""
        row, col = pos
        height, width = self.shape
        return 0 <= row < height and 0 <= col < width

    def is_free(self, pos: GridPosition) -> bool:
        """Return False for both obstacles and out-of-bounds cells."""
        return self.in_bounds(pos) and bool(self._grid[pos] == 0)

    def neighbors(self, pos: GridPosition) -> list[GridPosition]:
        """Return free 4-neighbors in up, down, left, right order.

        An out-of-bounds or blocked origin has no neighbors.
        """
        if not self.is_free(pos):
            return []
        row, col = pos
        candidates = ((row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1))
        return [candidate for candidate in candidates if self.is_free(candidate)]

    def to_numpy(self) -> np.ndarray:
        """Return an independent copy of the occupancy grid."""
        return self._grid.copy()
