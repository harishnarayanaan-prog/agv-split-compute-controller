"""Shared test helpers and path setup for AGV controller test suites."""

from __future__ import annotations

import pathlib
import sys

import numpy as np

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
PI_DIR = REPO_ROOT / "pi"
if str(PI_DIR) not in sys.path:
    sys.path.insert(0, str(PI_DIR))

import green_go  # noqa: E402


def make_tape_frame(tape_cx: int | None = None, bg: int = 235) -> np.ndarray:
    """Build a synthetic 320x240 BGR frame with optional vertical green tape."""
    frame = np.full((green_go.H, green_go.W, 3), bg, dtype=np.uint8)
    if tape_cx is not None:
        x0 = max(0, int(tape_cx - 14))
        x1 = min(green_go.W, int(tape_cx + 15))
        frame[:, x0:x1] = (40, 200, 40)
    return frame
