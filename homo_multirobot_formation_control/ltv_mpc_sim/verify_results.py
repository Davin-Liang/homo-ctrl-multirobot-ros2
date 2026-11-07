#!/usr/bin/env python3
"""Read-only audit of generated numerical experiment artifacts."""

import argparse
import csv
from pathlib import Path

import numpy as np


def _rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def verify_results(root):
    root = Path(root)
    metric_files = sorted(root.rglob("metrics.csv"))
    if not metric_files:
        raise ValueError("no metrics.csv files found")
    checked = 0
    required_solver = {"build_ms", "osqp_update_ms", "solve_ms", "total_ms", "iterations", "status", "fallback"}
    for metrics_path in metric_files:
        metric_rows = _rows(metrics_path)
        if len(metric_rows) != 1:
            raise ValueError(f"{metrics_path}: expected one metric row")
        for value in metric_rows[0].values():
            if not np.isfinite(float(value)):
                raise ValueError(f"{metrics_path}: non-finite metric")
        series = _rows(metrics_path.with_name("timeseries.csv"))
        times = np.asarray([float(row["time_s"]) for row in series])
        if len(times) == 0 or np.any(np.diff(times) <= 0.0):
            raise ValueError(f"{metrics_path}: invalid time sequence")
        solver = _rows(metrics_path.with_name("solver_statistics.csv"))
        if solver and not required_solver <= set(solver[0]):
            raise ValueError(f"{metrics_path}: missing solver columns")
        fallback = sum(int(row["fallback"]) for row in solver)
        if fallback != int(float(metric_rows[0]["fallback_count"])):
            raise ValueError(f"{metrics_path}: fallback count mismatch")
        checked += len(series)
    if not (root / "experiment_summary.csv").is_file():
        raise ValueError("missing experiment_summary.csv")
    return {"cases": len(metric_files), "timeseries_rows": checked}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("path", type=Path, nargs="?")
    parser.add_argument("--latest", action="store_true")
    args = parser.parse_args()
    if args.latest:
        root = Path(__file__).resolve().parent / "results"
        candidates = sorted(path for path in root.iterdir() if path.is_dir())
        if not candidates:
            raise SystemExit("no result directories")
        path = candidates[-1]
    elif args.path:
        path = args.path
    else:
        raise SystemExit("provide PATH or --latest")
    result = verify_results(path)
    print(f"verified cases={result['cases']} timeseries_rows={result['timeseries_rows']}")


if __name__ == "__main__":
    main()
