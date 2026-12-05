#!/usr/bin/env python3
"""Offline JSONL telemetry log analyzer for post-run lane tracking diagnostics."""

from __future__ import annotations

import argparse
import json
import pathlib
import statistics
import sys


def _load_jsonl_rows(log_path: pathlib.Path) -> list[dict[str, object]]:
    rows = [
        json.loads(clean)
        for raw_line in log_path.read_text(encoding="utf-8").splitlines()
        if (clean := raw_line.strip())
    ]
    if not rows:
        raise ValueError(f"Telemetry log {log_path} contains no records")
    return rows


def summarize_telemetry(log_path: pathlib.Path) -> dict[str, float | int]:
    """Compute tracking stability and safety summary metrics from a JSONL telemetry file."""
    rows = _load_jsonl_rows(log_path)
    errs = [abs(float(r.get("err_px", 0.0))) for r in rows]  # type: ignore[arg-type]
    curvs = [abs(float(r.get("curvature_px", 0.0))) for r in rows]  # type: ignore[arg-type]
    recentres = sum(1 for r in rows if r.get("mode") == "RECENTRE")
    obstacle_stops = sum(1 for r in rows if "OBSTACLE" in str(r.get("status", "")))
    low_conf = sum(1 for r in rows if r.get("lighting_warning") == "LOW CONFIDENCE")

    return {
        "frames": len(rows),
        "mean_abs_err_px": round(statistics.mean(errs), 2),
        "max_abs_err_px": round(max(errs), 2),
        "max_curvature_px": round(max(curvs), 2),
        "recentre_frames": recentres,
        "obstacle_stops": obstacle_stops,
        "low_confidence_frames": low_conf,
    }


def main(argv: list[str] | None = None) -> int:
    """CLI entrypoint printing telemetry run summary JSON to stdout."""
    ap = argparse.ArgumentParser(description="Analyze a robot JSONL telemetry session log")
    ap.add_argument("log_file", help="Path to .jsonl telemetry file recorded via --telemetry-log")
    args = ap.parse_args(argv)
    path = pathlib.Path(args.log_file)
    if not path.is_file():
        print(f"Error: log file not found: {path}", file=sys.stderr)
        return 1
    summary = summarize_telemetry(path)
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
