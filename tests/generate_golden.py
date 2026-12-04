"""Regenerate or verify tests/fixtures/golden_master.json deterministically."""

from __future__ import annotations

import argparse
import json
import pathlib
import sys

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "tests"))
sys.path.insert(0, str(REPO_ROOT / "pi"))

from helpers import make_tape_frame  # noqa: E402
from robot.config import RobotConfig  # noqa: E402
from robot.control import step_fsm  # noqa: E402
from robot.vision import VisionTracker  # noqa: E402

FIXTURE_PATH = REPO_ROOT / "tests" / "fixtures" / "golden_master.json"
SCENARIOS: list[tuple[str, int | None]] = [
    ("blank", None),
    ("left_80", 80),
    ("left_40", 120),
    ("left_15", 145),
    ("center", 160),
    ("right_15", 175),
    ("right_40", 200),
    ("right_80", 240),
]


def build_cases() -> list[dict[str, object]]:
    """Compute golden-master vision and FSM expectations across standard track offsets."""
    cfg = RobotConfig()
    tracker = VisionTracker(cfg)
    rows: list[dict[str, object]] = []
    for name, cx in SCENARIOS:
        found, err, _, conf = tracker.detect(make_tape_frame(cx))
        mode, act, status, _ = step_fsm("GO", 2 if found else 0, err, 0.0, None, cfg=cfg)
        rows.append(
            {
                "name": name,
                "cx": cx,
                "found": found,
                "err": round(err, 6),
                "conf": conf,
                "mode": str(mode),
                "action": [str(a) if i == 0 else a for i, a in enumerate(act)] if act else None,
                "status": status,
            }
        )
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description="Verify or regenerate golden_master.json")
    ap.add_argument("--write", action="store_true", help="Overwrite golden_master.json on disk")
    args = ap.parse_args()
    generated = json.dumps(build_cases(), indent=2) + "\n"
    if args.write:
        FIXTURE_PATH.write_text(generated, encoding="utf-8", newline="\n")
        return 0
    existing = FIXTURE_PATH.read_text(encoding="utf-8")
    if json.loads(existing) != json.loads(generated):
        sys.stderr.write("golden_master.json is out of sync; run --write to regenerate\n")
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
