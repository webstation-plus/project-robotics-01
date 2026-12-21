import csv

import numpy as np
import pytest

from robotics import benchmark
from robotics.benchmark import BenchmarkCase, make_map, run_case, save_csv
from robotics.planner import astar_with_trace, bfs_with_trace


@pytest.mark.parametrize("scenario", benchmark.SCENARIOS)
def test_map(scenario):
    case = BenchmarkCase(scenario, 10)
    grid, start, goal = make_map(case)
    assert grid.shape == (10, 10)
    assert grid.is_free(start) and grid.is_free(goal)
    np.testing.assert_array_equal(grid.to_numpy(), make_map(case)[0].to_numpy())


@pytest.mark.parametrize(
    "scenario,moves", [("open", 9), ("detour", 19), ("unreachable", None)]
)
def test_known_cases(scenario, moves):
    result = run_case(BenchmarkCase(scenario, 10), repeats=2, warmups=0)
    assert result.moves == moves
    assert len(result.bfs_times_ns) == len(result.astar_times_ns) == 2
    assert min(result.bfs_times_ns + result.astar_times_ns) >= 0


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_random_trace(seed):
    case = BenchmarkCase("random", 10, 0.3, seed)
    grid, start, goal = make_map(case)
    result = run_case(case, repeats=1)
    assert result.bfs_visited == bfs_with_trace(grid, start, goal).visited_count
    assert result.astar_visited == astar_with_trace(grid, start, goal).visited_count
    assert result.actual_obstacle_rate == grid.to_numpy().mean()


@pytest.mark.parametrize("rate", [0, 1])
def test_random_extremes(rate):
    result = run_case(BenchmarkCase("random", 5, rate), repeats=1)
    assert result.moves == (4 if rate == 0 else None)


@pytest.mark.parametrize(
    "args",
    [
        ("bad", 5),
        ("open", 4),
        ("random", 5, -0.1),
        ("random", 5, 1.1),
        ("random", 5, 0.2, -1),
    ],
)
def test_invalid_case(args):
    with pytest.raises(ValueError):
        BenchmarkCase(*args)


@pytest.mark.parametrize("repeats,warmups", [(0, 1), (1, -1)])
def test_invalid_measurement(repeats, warmups):
    with pytest.raises(ValueError):
        run_case(BenchmarkCase("open", 5), repeats=repeats, warmups=warmups)


def test_timing_order_and_median(monkeypatch):
    calls = []
    for name in ("bfs", "astar"):
        original = getattr(benchmark, name)

        def wrapped(*args, name=name, original=original):
            calls.append(name)
            return original(*args)

        monkeypatch.setattr(benchmark, name, wrapped)
    durations = [99, 99, 4, 10, 20, 6, 8, 30]
    ticks = iter([t for d in durations for t in (0, d)])
    monkeypatch.setattr(benchmark, "perf_counter_ns", lambda: next(ticks))
    result = run_case(BenchmarkCase("open", 5), repeats=3, warmups=1)
    assert calls == ["bfs", "astar", "astar", "bfs"] * 2
    assert result.bfs_times_ns == (10, 20, 30)
    assert result.astar_times_ns == (4, 6, 8)
    assert result.bfs_ms == 20 / 1_000_000
    assert result.astar_ms == 6 / 1_000_000
    assert result.speedup == pytest.approx(20 / 6)
    assert result.reduction == pytest.approx(
        1 - result.astar_visited / result.bfs_visited
    )


def test_csv(tmp_path):
    result = run_case(BenchmarkCase("unreachable", 5), repeats=2)
    path = tmp_path / "results.csv"
    save_csv([result], path)
    with path.open(newline="", encoding="utf-8") as stream:
        row = next(csv.DictReader(stream))
    assert row["reachable"] == "False"
    assert row["moves"] == ""
    assert int(row["bfs_visited"]) == result.bfs_visited
    assert row["bfs_times_ns"] == ";".join(map(str, result.bfs_times_ns))


def test_stats():
    s = benchmark.TimingStats.from_values([0, 10, 20, 30, 40])
    assert (s.minimum, s.q1, s.median, s.q3, s.maximum, s.iqr) == (
        0,
        10,
        20,
        30,
        40,
        20,
    )


@pytest.mark.parametrize("position", benchmark.POSITIONS)
def test_positions(position):
    r = run_case(BenchmarkCase("unreachable", 5, position=position), repeats=2)
    assert r.moves is None


def test_roundtrip_and_aggregate(tmp_path):
    results = [run_case(BenchmarkCase("random", 5, rate), repeats=2) for rate in (0, 1)]
    path = tmp_path / "results.csv"
    save_csv(results, path)
    assert benchmark.load_csv(path) == results
    groups = benchmark.aggregate(results)
    assert len(groups) == 4
    assert sum(g["count"] for g in groups) == 2
    assert all(g["moves"] is None for g in groups if not g["reachable"])
    path.write_text("scenario\ninvalid\n")
    with pytest.raises(ValueError):
        benchmark.load_csv(path)


def test_metadata(tmp_path):
    import json

    path = tmp_path / "meta.json"
    benchmark.save_metadata(path, conditions={"repeats": 2}, started_at="test")
    data = json.loads(path.read_text())
    assert data["conditions"] == {"repeats": 2}
    assert data["clock"]["monotonic"]


def test_even_order(monkeypatch):
    calls = []
    for name in ("bfs", "astar"):
        original = getattr(benchmark, name)

        def wrapped(*args, name=name, original=original):
            calls.append(name)
            return original(*args)

        monkeypatch.setattr(benchmark, name, wrapped)
    run_case(BenchmarkCase("open", 5), repeats=4, warmups=2)
    assert calls[4::2].count("bfs") == calls[4::2].count("astar") == 2
