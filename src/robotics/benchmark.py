"""Reproducible comparisons of BFS and A* on occupancy grids."""

from __future__ import annotations

import csv
import json
import os
import platform
import subprocess
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from statistics import median
from time import get_clock_info, perf_counter_ns

import numpy as np

from .map import GridMap, GridPosition
from .planner import astar, astar_with_trace, bfs, bfs_with_trace

POSITIONS = ("horizontal", "diagonal", "offset")
SCENARIOS = ("open", "detour", "random", "unreachable")


@dataclass(frozen=True)
class BenchmarkCase:
    scenario: str
    size: int
    obstacle_rate: float = 0.2
    seed: int = 0
    position: str = "horizontal"

    def __post_init__(self) -> None:
        if self.position not in POSITIONS:
            raise ValueError("unknown position")
        if self.scenario not in SCENARIOS:
            raise ValueError("unknown scenario")
        if self.size < 5:
            raise ValueError("size must be at least 5")
        if not 0 <= self.obstacle_rate <= 1:
            raise ValueError("obstacle_rate must be between 0 and 1")
        if self.seed < 0:
            raise ValueError("seed must be non-negative")


@dataclass(frozen=True)
class BenchmarkResult:
    case: BenchmarkCase
    actual_obstacle_rate: float
    moves: int | None
    bfs_visited: int
    astar_visited: int
    bfs_times_ns: tuple[int, ...]
    astar_times_ns: tuple[int, ...]

    @property
    def bfs_ms(self) -> float:
        return median(self.bfs_times_ns) / 1_000_000

    @property
    def astar_ms(self) -> float:
        return median(self.astar_times_ns) / 1_000_000

    @property
    def reduction(self) -> float:
        return 1 - self.astar_visited / self.bfs_visited

    @property
    def speedup(self) -> float | None:
        return self.bfs_ms / self.astar_ms if self.astar_ms else None


def make_map(case: BenchmarkCase) -> tuple[GridMap, GridPosition, GridPosition]:
    """Use identical endpoints for all scenarios; do not filter random maps."""
    n = case.size
    start, goal = (n // 2, 0), (n // 2, n - 1)
    if case.position == "diagonal":
        start, goal = (0, 0), (n - 1, n - 1)
    elif case.position == "offset":
        start, goal = (3 * n // 4, n // 5), (n // 5, n - 1 - n // 5)
    grid = np.zeros((n, n), dtype=np.uint8)
    if case.scenario == "detour":
        grid[1:, n // 2] = 1
    elif case.scenario == "unreachable":
        grid[:, n // 2] = 1
    elif case.scenario == "random":
        rng = np.random.default_rng(case.seed)
        grid = (rng.random((n, n)) < case.obstacle_rate).astype(np.uint8)
    grid[start] = grid[goal] = 0
    return GridMap(grid), start, goal


def run_case(
    case: BenchmarkCase, *, repeats: int = 20, warmups: int = 2
) -> BenchmarkResult:
    """Measure normal search calls separately from trace collection."""
    if repeats < 1 or warmups < 0:
        raise ValueError("repeats must be positive and warmups non-negative")
    grid, start, goal = make_map(case)
    traces = [
        search(grid, start, goal) for search in (bfs_with_trace, astar_with_trace)
    ]
    moves = [None if t.path is None else len(t.path) - 1 for t in traces]
    if moves[0] != moves[1]:
        raise RuntimeError("BFS and A* disagree on reachability or path length")
    searches = (bfs, astar)
    times: list[list[int]] = [[], []]
    for i in range(warmups + repeats):
        order = (0, 1) if i % 2 == 0 else (1, 0)
        for j in order:
            before = perf_counter_ns()
            path = searches[j](grid, start, goal)
            elapsed = perf_counter_ns() - before
            if (None if path is None else len(path) - 1) != moves[j]:
                raise RuntimeError("normal search disagrees with trace")
            if i >= warmups:
                times[j].append(elapsed)
    return BenchmarkResult(
        case,
        float(grid.to_numpy().mean()),
        moves[0],
        traces[0].visited_count,
        traces[1].visited_count,
        tuple(times[0]),
        tuple(times[1]),
    )


@dataclass(frozen=True)
class TimingStats:
    minimum: float
    q1: float
    median: float
    q3: float
    maximum: float

    @property
    def iqr(self) -> float:
        return self.q3 - self.q1

    @classmethod
    def from_values(cls, values) -> TimingStats:
        if len(values) == 0:
            raise ValueError("empty samples")
        return cls(
            *(
                float(v)
                for v in np.quantile(values, [0, 0.25, 0.5, 0.75, 1], method="linear")
            )
        )


def aggregate(results: list[BenchmarkResult]) -> list[dict]:
    groups = {}
    for r in results:
        c = r.case
        key = (
            c.scenario,
            c.size,
            c.obstacle_rate if c.scenario == "random" else 0.0,
            c.position,
        )
        groups.setdefault(key, []).append(r)
    rows = []
    for key, group in sorted(groups.items()):
        for reachable in (True, False):
            subset = [r for r in group if (r.moves is not None) == reachable]
            row = dict(zip(("scenario", "size", "rate", "position"), key))
            row.update(reachable=reachable, count=len(subset), total=len(group))
            for attr in (
                "moves",
                "bfs_visited",
                "astar_visited",
                "bfs_ms",
                "astar_ms",
                "reduction",
                "speedup",
            ):
                values = [
                    getattr(r, attr) for r in subset if getattr(r, attr) is not None
                ]
                row[attr] = median(values) if values else None
            rows.append(row)
    return rows


def save_csv(results: list[BenchmarkResult], path: Path) -> None:
    fields = [
        "scenario",
        "size",
        "seed",
        "position",
        "requested_obstacle_rate",
        "actual_obstacle_rate",
        "reachable",
        "moves",
        "bfs_visited",
        "astar_visited",
        "bfs_ms",
        "astar_ms",
        "reduction",
        "speedup",
        "bfs_times_ns",
        "astar_times_ns",
    ]
    stats = ("minimum", "q1", "median", "q3", "maximum", "iqr")
    fields += [f"{a}_{s}_ms" for a in ("bfs", "astar") for s in stats]
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for r in results:
            c = r.case
            row = dict(
                scenario=c.scenario,
                size=c.size,
                seed=c.seed,
                position=c.position,
                requested_obstacle_rate=c.obstacle_rate,
                actual_obstacle_rate=r.actual_obstacle_rate,
                reachable=r.moves is not None,
                moves=r.moves,
            )
            for attr in (
                "bfs_visited",
                "astar_visited",
                "bfs_ms",
                "astar_ms",
                "reduction",
                "speedup",
            ):
                row[attr] = getattr(r, attr)
            for a in ("bfs", "astar"):
                samples = getattr(r, f"{a}_times_ns")
                row[f"{a}_times_ns"] = ";".join(map(str, samples))
                summary = TimingStats.from_values(samples)
                for stat in stats:
                    row[f"{a}_{stat}_ms"] = getattr(summary, stat) / 1_000_000
            writer.writerow(row)


def load_csv(path: Path) -> list[BenchmarkResult]:
    results = []
    with path.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            try:
                c = BenchmarkCase(
                    row["scenario"],
                    int(row["size"]),
                    float(row["requested_obstacle_rate"]),
                    int(row["seed"]),
                    row["position"],
                )
                samples = [
                    tuple(map(int, row[f"{a}_times_ns"].split(";")))
                    for a in ("bfs", "astar")
                ]
                moves = int(row["moves"]) if row["moves"] else None
                r = BenchmarkResult(
                    c,
                    float(row["actual_obstacle_rate"]),
                    moves,
                    int(row["bfs_visited"]),
                    int(row["astar_visited"]),
                    *samples,
                )
                if (
                    not 0 <= r.actual_obstacle_rate <= 1
                    or min(r.bfs_visited, r.astar_visited) < 1
                    or len(samples[0]) != len(samples[1])
                    or min(samples[0] + samples[1]) < 0
                    or (moves is not None and moves < 0)
                    or row["reachable"] != str(moves is not None)
                ):
                    raise ValueError("invalid result")
                for attr in ("bfs_ms", "astar_ms", "reduction", "speedup"):
                    value = getattr(r, attr)
                    if (value is None and row[attr] != "") or (
                        value is not None
                        and not np.isclose(
                            float(row[attr]), value, rtol=1e-10, atol=1e-12
                        )
                    ):
                        raise ValueError("inconsistent derived value")
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"invalid CSV row {len(results) + 2}") from exc
            for a in ("bfs", "astar"):
                stats = TimingStats.from_values(getattr(r, f"{a}_times_ns"))
                for name in ("minimum", "q1", "median", "q3", "maximum", "iqr"):
                    try:
                        valid = np.isclose(
                            float(row[f"{a}_{name}_ms"]),
                            getattr(stats, name) / 1e6,
                            rtol=1e-10,
                            atol=1e-12,
                        )
                    except (KeyError, TypeError, ValueError) as exc:
                        raise ValueError("invalid timing statistics") from exc
                    if not valid:
                        raise ValueError("inconsistent timing statistics")
            results.append(r)
    if not results:
        raise ValueError("empty CSV")
    return results


def save_metadata(path: Path, *, conditions: dict, started_at: str) -> None:
    def git(*args):
        try:
            return subprocess.check_output(
                ["git", *args],
                cwd=Path(__file__).resolve().parent,
                text=True,
                stderr=subprocess.DEVNULL,
            ).strip()
        except (OSError, subprocess.CalledProcessError):
            return None

    import matplotlib

    status = git("status", "--porcelain")
    cpu = platform.processor()
    if not cpu and Path("/proc/cpuinfo").exists():
        cpu = next(
            (
                line.split(":", 1)[1].strip()
                for line in Path("/proc/cpuinfo").read_text().splitlines()
                if line.startswith("model name")
            ),
            "",
        )
    data = dict(
        started_at=started_at,
        finished_at=datetime.now(timezone.utc).isoformat(),
        python=platform.python_version(),
        implementation=platform.python_implementation(),
        os=platform.system(),
        kernel=platform.release(),
        architecture=platform.machine(),
        cpu=cpu,
        logical_cpus=os.cpu_count(),
        numpy=np.__version__,
        matplotlib=matplotlib.__version__,
        git_commit=git("rev-parse", "HEAD"),
        git_dirty=None if status is None else bool(status),
        clock=vars(get_clock_info("perf_counter")),
        conditions=conditions,
    )
    path.write_text(json.dumps(data, indent=2), encoding="utf-8")
