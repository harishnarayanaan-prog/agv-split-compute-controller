#!/usr/bin/env python3
"""Offline HSV threshold suggestion helper (never edits repository configuration files)."""

from __future__ import annotations

import argparse
import json
import pathlib
import sys

import cv2
import numpy as np

_SAT_MIN = 40
_MIN_SAT_PIXELS = 20
_ROI_PARTS = 4


def suggest_hsv_bounds(
    tape_bgr: np.ndarray,
    bg_bgr: np.ndarray | None = None,
    roi: tuple[int, int, int, int] | None = None,
) -> dict[str, list[int]]:
    """Compute conservative OpenCV HSV [lo, hi] bounds from a sample green tape image."""
    patch = tape_bgr
    if roi is not None:
        x, y, w, h = roi
        patch = tape_bgr[y : y + h, x : x + w]
    if patch.size == 0:
        raise ValueError("Selected tape ROI is empty")

    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    # Focus on saturated/bright pixels when whole-frame photo includes background
    sat_mask = hsv[:, :, 1] >= _SAT_MIN
    samples = hsv[sat_mask] if np.count_nonzero(sat_mask) >= _MIN_SAT_PIXELS else hsv.reshape(-1, 3)

    lo_p = np.percentile(samples, 5, axis=0)
    hi_p = np.percentile(samples, 95, axis=0)

    h_lo = max(0, int(lo_p[0]) - 5)
    s_lo = max(30, int(lo_p[1]) - 15)
    v_lo = max(25, int(lo_p[2]) - 15)
    h_hi = min(179, int(hi_p[0]) + 5)

    if bg_bgr is not None and bg_bgr.size > 0:
        bg_hsv = cv2.cvtColor(bg_bgr, cv2.COLOR_BGR2HSV).reshape(-1, 3)
        bg_s_95 = int(np.percentile(bg_hsv[:, 1], 95))
        if bg_s_95 + 10 < int(hi_p[1]):
            s_lo = max(s_lo, bg_s_95 + 10)

    return {
        "green_lo": [h_lo, min(255, s_lo), min(255, v_lo)],
        "green_hi": [max(h_lo + 1, h_hi), 255, 255],
    }


def main(argv: list[str] | None = None) -> int:
    """CLI entrypoint printing suggested green_lo/green_hi JSON to stdout."""
    ap = argparse.ArgumentParser(description="Suggest OpenCV HSV bounds from tape sample images")
    ap.add_argument("--tape", required=True, help="Path to image containing green tape")
    ap.add_argument("--bg", default=None, help="Optional background image without tape")
    ap.add_argument("--roi", default=None, help="Optional crop x,y,w,h in tape image")
    args = ap.parse_args(argv)

    tape_img = cv2.imread(str(pathlib.Path(args.tape)))
    if tape_img is None:
        print(f"Error: cannot read tape image {args.tape!r}", file=sys.stderr)
        return 1
    bg_img = cv2.imread(str(pathlib.Path(args.bg))) if args.bg else None
    roi_tuple = None
    if args.roi:
        parts = [int(p.strip()) for p in args.roi.split(",")]
        if len(parts) != _ROI_PARTS:
            print("Error: --roi must be x,y,w,h", file=sys.stderr)
            return 1
        roi_tuple = (parts[0], parts[1], parts[2], parts[3])

    bounds = suggest_hsv_bounds(tape_img, bg_img, roi_tuple)
    print(json.dumps(bounds, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
