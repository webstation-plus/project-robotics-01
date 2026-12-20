"""Path planning on a binary occupancy grid."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from heapq import heappop, heappush

from .map import GridMap, GridPosition


@dataclass(frozen=True)
class SearchResult:
    """Shortest path (including endpoints), or None, and valid pop order."""

    path: tuple[GridPosition, ...] | None
    visited_order: tuple[GridPosition, ...]

    @property
    def visited_count(self) -> int:
        """Count valid pops, including the goal if reached."""
        return len(self.visited_order)


def _validate_endpoint(grid_map: GridMap, pos: GridPosition, name: str) -> None:
    """Reject out-of-bounds or blocked endpoints."""
    if not grid_map.in_bounds(pos):
        raise ValueError(f"{name} is out of bounds: {pos}")
    if not grid_map.is_free(pos):
        raise ValueError(f"{name} is blocked: {pos}")


def _reconstruct_path(
    parents: dict[GridPosition, GridPosition | None], goal: GridPosition
) -> list[GridPosition]:
    """Follow parent links from goal to start, then reverse the path."""
    path = []
    current: GridPosition | None = goal
    while current is not None:
        path.append(current)
        current = parents[current]
    path.reverse()
    return path


def bfs(
    grid_map: GridMap, start: GridPosition, goal: GridPosition
) -> list[GridPosition] | None:
    """Return a shortest 4-neighbor path, or None if unreachable.

    Both endpoints are included. Each move has unit cost.
    Raise ValueError if either endpoint is out of bounds or blocked.
    """
    return _bfs(grid_map, start, goal)


def bfs_with_trace(
    grid_map: GridMap, start: GridPosition, goal: GridPosition
) -> SearchResult:
    """Return the BFS path and queue pop order.

    Both endpoints are included in the path if reachable.
    Each move has unit cost.
    Raise ValueError if either endpoint is out of bounds or blocked.
    """
    visited: list[GridPosition] = []
    path = _bfs(grid_map, start, goal, visited)
    return SearchResult(None if path is None else tuple(path), tuple(visited))


def _bfs(
    grid_map: GridMap,
    start: GridPosition,
    goal: GridPosition,
    visited: list[GridPosition] | None = None,
) -> list[GridPosition] | None:
    _validate_endpoint(grid_map, start, "start")
    _validate_endpoint(grid_map, goal, "goal")

    queue = deque([start])
    parents: dict[GridPosition, GridPosition | None] = {start: None}

    while queue:
        current = queue.popleft()
        if visited is not None:
            visited.append(current)
        if current == goal:
            return _reconstruct_path(parents, goal)

        for neighbor in grid_map.neighbors(current):
            if neighbor in parents:
                continue
            parents[neighbor] = current
            queue.append(neighbor)

    return None


def _manhattan_distance(pos: GridPosition, goal: GridPosition) -> int:
    """Estimate remaining cost for four-connected unit-cost movement."""
    return abs(pos[0] - goal[0]) + abs(pos[1] - goal[1])


def astar(
    grid_map: GridMap, start: GridPosition, goal: GridPosition
) -> list[GridPosition] | None:
    """Return a shortest 4-neighbor path, or None if unreachable.

    Both endpoints are included. Each move has unit cost.
    Raise ValueError if either endpoint is out of bounds or blocked.
    """
    return _astar(grid_map, start, goal)


def astar_with_trace(
    grid_map: GridMap, start: GridPosition, goal: GridPosition
) -> SearchResult:
    """Return the A* path and valid heap pop order.

    Both endpoints are included in the path if reachable.
    Each move has unit cost; stale heap entries are excluded.
    Raise ValueError if either endpoint is out of bounds or blocked.
    """
    visited: list[GridPosition] = []
    path = _astar(grid_map, start, goal, visited)
    return SearchResult(None if path is None else tuple(path), tuple(visited))


def _astar(
    grid_map: GridMap,
    start: GridPosition,
    goal: GridPosition,
    visited: list[GridPosition] | None = None,
) -> list[GridPosition] | None:
    _validate_endpoint(grid_map, start, "start")
    _validate_endpoint(grid_map, goal, "goal")

    # Heap entries: (f, h, position). Smaller h breaks equal-f ties.
    start_h = _manhattan_distance(start, goal)
    open_heap = [(start_h, start_h, start)]
    g_scores = {start: 0}
    parents: dict[GridPosition, GridPosition | None] = {start: None}

    while open_heap:
        f, h, current = heappop(open_heap)
        current_g = f - h
        if current_g != g_scores[current]:
            continue
        if visited is not None:
            visited.append(current)
        if current == goal:
            return _reconstruct_path(parents, goal)

        for neighbor in grid_map.neighbors(current):
            tentative_g = current_g + 1
            if neighbor in g_scores and tentative_g >= g_scores[neighbor]:
                continue
            g_scores[neighbor] = tentative_g
            parents[neighbor] = current
            neighbor_h = _manhattan_distance(neighbor, goal)
            heappush(open_heap, (tentative_g + neighbor_h, neighbor_h, neighbor))

    return None
