#!/usr/bin/env python3
"""Generate an accessible shields-style SVG coverage badge from coverage.json."""

from __future__ import annotations

import argparse
import json
import pathlib
from collections.abc import Sequence

_GREEN_MIN = 90.0
_YELLOW_MIN = 75.0


def pick_badge_color(pct: float) -> str:
    """Choose semantic green/amber/red hex color matching branch coverage percentage."""
    if pct >= _GREEN_MIN:
        return "#16a34a"
    if pct >= _YELLOW_MIN:
        return "#d97706"
    return "#dc2626"


def render_badge_svg(pct: float) -> str:
    """Render SVG badge string displaying branch+line coverage percentage."""
    label = f"{pct:.1f}%"
    color = pick_badge_color(pct)
    return (
        '<svg xmlns="http://www.w3.org/2000/svg" width="124" height="20" '
        f'role="img" aria-label="coverage: {label}">'
        f"<title>coverage: {label}</title>"
        '<rect width="68" height="20" fill="#1e293b"/>'
        f'<rect x="68" width="56" height="20" fill="{color}"/>'
        '<g fill="#ffffff" text-anchor="middle" '
        'font-family="Verdana,Geneva,DejaVu Sans,sans-serif" font-size="11">'
        '<text x="34" y="14">coverage</text>'
        f'<text x="96" y="14">{label}</text>'
        "</g></svg>\n"
    )


def main(argv: Sequence[str] | None = None) -> int:
    """Read coverage.json and write generated SVG badge to target path."""
    ap = argparse.ArgumentParser(description="Generate SVG coverage badge from coverage.json")
    ap.add_argument("coverage_json", help="Path to coverage JSON produced by pytest-cov")
    ap.add_argument("output_svg", help="Output path for generated SVG badge")
    args = ap.parse_args(argv)

    data = json.loads(pathlib.Path(args.coverage_json).read_text(encoding="utf-8"))
    pct = float(data["totals"]["percent_covered"])
    out_path = pathlib.Path(args.output_svg)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(render_badge_svg(pct), encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
