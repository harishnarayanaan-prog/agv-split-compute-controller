"""ROI-optimized OpenCV HSV dual-band connected-component line detector."""

from __future__ import annotations

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig

_DEFAULT_CFG = RobotConfig()
_DEFAULT_KERNEL = np.ones((3, 3), np.uint8)
_TWO_COMPONENTS = 2
_ONE_BAND_CONFIDENCE = 0.65


def band_cx(
    mask: NDArray[np.uint8],
    top: int,
    bot: int,
    min_area: int = _DEFAULT_CFG.band_min_area,
) -> tuple[float | None, int]:
    """Return (cx, area) of the largest connected green component in mask[top:bot]."""
    band = mask[top:bot, :]
    if cv2.countNonZero(band) < min_area:
        return None, 0
    num_labels, _, stats, centroids = cv2.connectedComponentsWithStats(band, connectivity=8)
    if num_labels <= 1:
        return None, 0
    if num_labels == _TWO_COMPONENTS:
        area = int(stats[1, cv2.CC_STAT_AREA])
        return (float(centroids[1][0]), area) if area >= min_area else (None, 0)
    areas = stats[1:, cv2.CC_STAT_AREA]
    rel_idx = int(np.argmax(areas))
    best_area = int(areas[rel_idx])
    if best_area < min_area:
        return None, 0
    return float(centroids[rel_idx + 1][0]), best_area


def _compute_lighting_warning(cfg: RobotConfig, mean_v: float, mask_ratio: float) -> str:
    too_dark = mean_v < cfg.lighting_v_low
    too_bright = mean_v > cfg.lighting_v_high
    flooded = mask_ratio > cfg.lighting_max_mask_ratio
    return "LOW CONFIDENCE" if (too_dark or too_bright or flooded) else ""


def _resolve_bands(
    near_cx: float | None,
    far_cx: float | None,
) -> tuple[float, float, bool, float]:
    both_bands = near_cx is not None and far_cx is not None
    curvature = float(far_cx - near_cx) if (near_cx is not None and far_cx is not None) else 0.0
    resolved_near = far_cx if near_cx is None else near_cx
    resolved_far = near_cx if far_cx is None else far_cx
    assert resolved_near is not None and resolved_far is not None
    return resolved_near, resolved_far, both_bands, curvature


class VisionTracker:
    """Pre-allocated ROI-only HSV tracker to minimize per-frame CPU and memory churn."""

    def __init__(self, cfg: RobotConfig | None = None) -> None:
        """Allocate reusable ROI frame, HSV, morphology, and debug mask buffers."""
        self.cfg = cfg or _DEFAULT_CFG
        self.roi_top = self.cfg.far_top
        self.roi_bot = self.cfg.near_bot
        roi_h = self.roi_bot - self.roi_top
        self._kernel = _DEFAULT_KERNEL
        self._lo = np.array(self.cfg.green_lo, dtype=np.uint8)
        self._hi = np.array(self.cfg.green_hi, dtype=np.uint8)

        self._blur_buf = np.empty((roi_h, self.cfg.width, 3), dtype=np.uint8)
        self._hsv_buf = np.empty((roi_h, self.cfg.width, 3), dtype=np.uint8)
        self._mask_roi = np.empty((roi_h, self.cfg.width), dtype=np.uint8)
        self._morph_tmp = np.empty((roi_h, self.cfg.width), dtype=np.uint8)
        self._full_mask = np.zeros((self.cfg.height, self.cfg.width), dtype=np.uint8)
        self.last_mean_v: float = 0.0
        self.last_mask_ratio: float = 0.0
        self.last_lighting_warning: str = ""
        self.last_curvature_px: float = 0.0

    def _segment_roi(
        self, frame: NDArray[np.uint8], copy_full_mask: bool
    ) -> tuple[int, NDArray[np.uint8] | None]:
        src = frame
        if frame.shape[0] != self.cfg.height or frame.shape[1] != self.cfg.width:
            src = np.asarray(cv2.resize(frame, (self.cfg.width, self.cfg.height)), dtype=np.uint8)
        roi = src[self.roi_top : self.roi_bot, : self.cfg.width]

        cv2.GaussianBlur(roi, (5, 5), 0, dst=self._blur_buf)
        cv2.cvtColor(self._blur_buf, cv2.COLOR_BGR2HSV, dst=self._hsv_buf)
        cv2.inRange(self._hsv_buf, self._lo, self._hi, dst=self._mask_roi)
        cv2.morphologyEx(self._mask_roi, cv2.MORPH_OPEN, self._kernel, dst=self._morph_tmp)
        cv2.morphologyEx(
            self._morph_tmp, cv2.MORPH_CLOSE, self._kernel, dst=self._mask_roi, iterations=2
        )

        out_mask: NDArray[np.uint8] | None = None
        if copy_full_mask:
            self._full_mask[self.roi_top : self.roi_bot, :] = self._mask_roi
            out_mask = self._full_mask

        roi_nz = cv2.countNonZero(self._mask_roi)
        mean_v = float(np.mean(self._hsv_buf[:, :, 2]))
        mask_ratio = float(roi_nz) / max(1.0, float(self._mask_roi.size))
        self.last_mean_v = mean_v
        self.last_mask_ratio = mask_ratio
        self.last_lighting_warning = _compute_lighting_warning(self.cfg, mean_v, mask_ratio)
        return roi_nz, out_mask

    def detect(
        self, frame: NDArray[np.uint8] | None, copy_full_mask: bool = True
    ) -> tuple[bool, float, NDArray[np.uint8] | None, float]:
        """Return (found, error_px, full_mask, confidence) using ROI-only processing."""
        if frame is None or frame.size == 0:
            return False, 0.0, None, 0.0

        roi_nz, out_mask = self._segment_roi(frame, copy_full_mask)
        if roi_nz < self.cfg.min_pixels:
            self.last_curvature_px = 0.0
            return False, 0.0, out_mask, 0.0

        near_cx, near_area = band_cx(
            self._mask_roi,
            self.cfg.near_top - self.roi_top,
            self.cfg.near_bot - self.roi_top,
            self.cfg.band_min_area,
        )
        far_cx, far_area = band_cx(
            self._mask_roi,
            self.cfg.far_top - self.roi_top,
            self.cfg.far_bot - self.roi_top,
            self.cfg.band_min_area,
        )
        if near_cx is None and far_cx is None:
            self.last_curvature_px = 0.0
            return False, 0.0, out_mask, 0.0

        r_near, r_far, both_bands, self.last_curvature_px = _resolve_bands(near_cx, far_cx)
        half_w = self.cfg.width / 2.0
        err = (
            self.cfg.near_weight * (r_near - half_w)
            + self.cfg.far_weight * (r_far - half_w)
            - self.cfg.center_offset
        )
        dominance = min(1.0, (near_area + far_area) / max(1.0, float(roi_nz)))
        band_scale = 1.0 if both_bands else _ONE_BAND_CONFIDENCE
        confidence = round(max(0.0, min(1.0, dominance * band_scale)), 2)
        return True, float(err), out_mask, confidence


_SHARED_TRACKER = VisionTracker(_DEFAULT_CFG)


def find_tape_detailed(
    frame: NDArray[np.uint8] | None,
) -> tuple[bool, float, NDArray[np.uint8] | None, float]:
    """Return (found, error_px, mask, confidence) using shared ROI tracker."""
    return _SHARED_TRACKER.detect(frame)


def find_tape(
    frame: NDArray[np.uint8] | None,
) -> tuple[bool, float, NDArray[np.uint8] | None]:
    """Return (found, error_px, mask). error > 0 means the tape is to the right."""
    found, err, mask, _ = _SHARED_TRACKER.detect(frame)
    return found, err, mask
