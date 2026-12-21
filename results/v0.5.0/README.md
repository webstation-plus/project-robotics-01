# BFS and A* benchmark results — v0.5.0

## Dataset

This directory contains the original full benchmark recorded on December 21, 2026 (UTC). The CSV and JSON are unchanged apart from their filenames.

- `benchmark_results.csv`: 297 cases, including individual timing samples, search counts, path lengths, and summary statistics.
- `benchmark_metadata.json`: original experiment conditions, environment, clock information, and Git state.

## Experiment conditions

- Grid sizes: 20, 50, 100; four-connected movement with unit costs.
- Scenarios: open, detour, random, unreachable.
- Endpoint layouts: horizontal, diagonal, offset.
- Random obstacle probabilities: 0.1, 0.2, 0.3; seeds 0–9.
- Two warm-up runs and 20 measured runs per algorithm per case, with alternating execution order.
- 11,880 measured search calls in total. Search traces are collected separately from timing.

Environment: Intel Core i7-9750H (reported separately by the developer), Ubuntu 24.04 LTS on WSL2, CPython 3.13.2, NumPy 2.5.4, Matplotlib 3.11.2. The original metadata reports the CPU field as `x86_64`, not the processor model.

## Results

- Reachable: 263 cases; unreachable: 34 cases.
- A* had a lower median runtime in 260 of 297 cases (87.5%).
- Median per-case speedup among reachable cases: 6.59 (BFS median runtime / A* median runtime).
- All unreachable cases had equal visited counts for both algorithms.

These results are specific to the implementation, environment, and selected maps. Runtime measurements will vary between runs.

## Replot the original data

From the repository root, after installing the package as described in the [project README](../../README.md):

```bash
MPLBACKEND=Agg python examples/plot_benchmark.py \
    results/v0.5.0/benchmark_results.csv \
    --save /tmp/benchmark_v050_replot.png --no-show
```

## Run a new experiment

```bash
MPLBACKEND=Agg python examples/run_benchmark.py \
    --csv /tmp/benchmark_new.csv \
    --metadata /tmp/benchmark_new.json \
    --save /tmp/benchmark_new.png --no-show
```

Use the v0.5.0 source version for comparison. New outputs are written outside this directory to preserve the original dataset. The default conditions match the recorded experiment; exact runtimes are not expected to match.

## Source provenance

The original measurement was made on base commit `dd93d9443cd6272dffc6d5eaf85b0540a8f90c6f` with uncommitted benchmark files (`git_dirty: true`). Subsequent Ruff fixes split a long output string and adjusted import spacing without changing the measurement logic. The dataset is associated with the v0.5.0 release, but the original metadata is not a clean checkout identifier and does not independently reconstruct the exact measured working tree.

The release quality check reported 160 passing tests (2.06 seconds), successful Ruff lint and format checks, and successful execution of a separate five-case smoke benchmark and CSV-based plot regeneration. The smoke data is not included here.
