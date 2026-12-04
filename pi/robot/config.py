"""Configuration dataclasses, typed defaults, and strict input validators."""

from __future__ import annotations

import json
import pathlib
import re
from dataclasses import dataclass, field
from typing import Any

DEFAULT_CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / "config.json"
_PORT_RE = re.compile(r"^(?:auto|/dev/tty(?:ACM|USB|S|AMA)\d+|/dev/pts/\d+|COM\d+)$")
_HSV_COMPONENTS = 3
_MAX_CAMERA_INDEX = 16
_MAX_FRAME_W = 1920
_MAX_FRAME_H = 1080
_MIN_FRAME_DIM = 64
_MAX_PWM = 255
_MAX_WATCHDOG_MS = 500
_MAX_PORT = 65535
_MIN_JPEG_Q = 10
_MAX_JPEG_Q = 95


@dataclass(frozen=True)
class PidConfig:
    """PID steering controller parameters."""

    kp: float = 0.28
    ki: float = 0.015
    kd: float = 0.08
    integral_limit: float = 180.0


def _validate_dimensions_and_bands(cfg: RobotConfig) -> None:
    if not (
        _MIN_FRAME_DIM <= cfg.width <= _MAX_FRAME_W and _MIN_FRAME_DIM <= cfg.height <= _MAX_FRAME_H
    ):
        raise ValueError("Invalid frame dimensions")
    if not (0 <= cfg.far_top < cfg.far_bot <= cfg.near_top < cfg.near_bot <= cfg.height):
        raise ValueError("Invalid band boundaries")
    if cfg.fps <= 0 or cfg.buffer_size < 1:
        raise ValueError("Camera fps and buffer_size must be positive")
    if cfg.pixel_format not in {"MJPG", "YUYV"}:
        raise ValueError("pixel_format must be MJPG or YUYV")


def _validate_pwm_and_timing(cfg: RobotConfig) -> None:
    if not (0 <= cfg.min_pwm <= cfg.max_pwm <= _MAX_PWM):
        raise ValueError("Invalid PWM limits")
    if not (1 <= cfg.cmd_ms <= _MAX_WATCHDOG_MS):
        raise ValueError("cmd_ms must be within 1..500 ms watchdog")
    if not (1 <= cfg.web_port <= _MAX_PORT):
        raise ValueError("web_port must be 1..65535")
    if not (_MIN_JPEG_Q <= cfg.hud_jpeg_quality <= _MAX_JPEG_Q):
        raise ValueError("hud_jpeg_quality must be 10..95")
    if cfg.hud_min_interval_s <= 0.0 or cfg.approach_slowdown_cm < cfg.stop_cm:
        raise ValueError("Invalid HUD interval or slowdown distance threshold")


@dataclass(frozen=True)
class RobotConfig:
    """Complete immutable configuration for vision, control, safety, and diagnostics HUD."""

    green_lo: tuple[int, int, int] = (35, 55, 45)
    green_hi: tuple[int, int, int] = (95, 255, 255)
    width: int = 320
    height: int = 240
    fps: int = 30
    buffer_size: int = 1
    pixel_format: str = "MJPG"
    near_top: int = 170
    near_bot: int = 240
    far_top: int = 90
    far_bot: int = 170
    near_weight: float = 0.6
    far_weight: float = 0.4
    min_pixels: int = 300
    band_min_area: int = 80
    center_offset: float = 0.0
    out_tol_px: float = 30.0
    in_tol_px: float = 15.0
    forward_pwm: int = 150
    max_pwm: int = 175
    min_pwm: int = 130
    pivot_pwm: int = 135
    max_pwm_step: int = 40
    pid: PidConfig = field(default_factory=PidConfig)
    settle_s: float = 0.35
    recentre_timeout_s: float = 12.0
    recover_timeout_s: float = 1.5
    line_loss_grace_frames: int = 2
    stop_cm: int = 20
    approach_slowdown_cm: int = 60
    curvature_threshold_px: float = 18.0
    curve_slowdown_factor: float = 0.78
    lighting_v_low: float = 45.0
    lighting_v_high: float = 240.0
    lighting_max_mask_ratio: float = 0.55
    cmd_ms: int = 200
    frame_timeout_s: float = 0.5
    web_host: str = "127.0.0.1"
    web_port: int = 8080
    hud_jpeg_quality: int = 60
    hud_min_interval_s: float = 0.1

    def __post_init__(self) -> None:
        """Validate frame geometry, camera capture, PWM bounds, and network limits."""
        _validate_dimensions_and_bands(self)
        _validate_pwm_and_timing(self)


def _parse_hsv_bounds(raw: dict[str, Any]) -> tuple[tuple[int, int, int], tuple[int, int, int]]:
    lo = tuple(int(x) for x in raw.get("green_lo", [35, 55, 45]))
    hi = tuple(int(x) for x in raw.get("green_hi", [95, 255, 255]))
    if len(lo) != _HSV_COMPONENTS or len(hi) != _HSV_COMPONENTS:
        raise ValueError("green_lo and green_hi must have 3 HSV components")
    return (lo[0], lo[1], lo[2]), (hi[0], hi[1], hi[2])


def load_config(path: str | pathlib.Path | None = None) -> RobotConfig:
    """Load and validate RobotConfig from JSON file."""
    cfg_path = pathlib.Path(path) if path else DEFAULT_CONFIG_PATH
    with cfg_path.open(encoding="utf-8") as fh:
        raw: dict[str, Any] = json.load(fh)
    pid_raw = raw.get("pid", {})
    pid = PidConfig(
        kp=float(pid_raw.get("kp", 0.28)),
        ki=float(pid_raw.get("ki", 0.015)),
        kd=float(pid_raw.get("kd", 0.08)),
        integral_limit=float(pid_raw.get("integral_limit", 180.0)),
    )
    lo, hi = _parse_hsv_bounds(raw)
    return RobotConfig(
        green_lo=lo,
        green_hi=hi,
        width=int(raw.get("width", 320)),
        height=int(raw.get("height", 240)),
        fps=int(raw.get("fps", 30)),
        buffer_size=int(raw.get("buffer_size", 1)),
        pixel_format=str(raw.get("pixel_format", "MJPG")).upper(),
        near_top=int(raw.get("near_top", 170)),
        near_bot=int(raw.get("near_bot", 240)),
        far_top=int(raw.get("far_top", 90)),
        far_bot=int(raw.get("far_bot", 170)),
        min_pixels=int(raw.get("min_pixels", 300)),
        band_min_area=int(raw.get("band_min_area", 80)),
        center_offset=float(raw.get("center_offset", 0.0)),
        out_tol_px=float(raw.get("out_tol_px", 30.0)),
        in_tol_px=float(raw.get("in_tol_px", 15.0)),
        forward_pwm=int(raw.get("forward_pwm", 150)),
        max_pwm=int(raw.get("max_pwm", 175)),
        min_pwm=int(raw.get("min_pwm", 130)),
        pivot_pwm=int(raw.get("pivot_pwm", 135)),
        max_pwm_step=int(raw.get("max_pwm_step", 40)),
        pid=pid,
        settle_s=float(raw.get("settle_s", 0.35)),
        recentre_timeout_s=float(raw.get("recentre_timeout_s", 12.0)),
        line_loss_grace_frames=int(raw.get("line_loss_grace_frames", 2)),
        stop_cm=int(raw.get("stop_cm", 20)),
        cmd_ms=int(raw.get("cmd_ms", 200)),
        frame_timeout_s=float(raw.get("frame_timeout_s", 0.5)),
        web_host=str(raw.get("web_host", "127.0.0.1")),
        web_port=int(raw.get("web_port", 8080)),
    )


def _validate_url_or_v4l2(cleaned: str, original: str) -> str | None:
    if cleaned.startswith(("http://127.0.0.1", "http://localhost")):
        if any(ch in cleaned for ch in ("@", "?", "#", " ")):
            raise ValueError(f"Unsafe query/credential characters in camera URL: {original!r}")
        return cleaned
    if cleaned.startswith(("/dev/v4l/", "/dev/video")):
        if ".." in cleaned or any(ch in cleaned for ch in (" ", ";", "&", "|", "$")):
            raise ValueError(f"Unsafe characters in V4L2 device path: {original!r}")
        return cleaned
    return None


def sanitize_log_text(value: str) -> str:
    """Strip CR/LF and ASCII control characters to prevent log injection."""
    return "".join(" " if ord(ch) < 32 or ord(ch) == 127 else ch for ch in value)  # noqa: PLR2004


def validate_camera_source(camera: str) -> int | str:
    """Validate camera index, V4L2 device, test video file, or local HTTP MJPEG stream."""
    if any(ord(ch) < 32 or ord(ch) == 127 for ch in camera):  # noqa: PLR2004
        raise ValueError("Camera source contains control characters")
    cleaned = camera.strip()
    if not cleaned:
        raise ValueError("Camera source cannot be empty")
    if cleaned.isdigit():
        idx = int(cleaned)
        if not (0 <= idx <= _MAX_CAMERA_INDEX):
            raise ValueError("Camera index must be 0..16")
        return idx
    special = _validate_url_or_v4l2(cleaned, camera)
    if special is not None:
        return special
    p = pathlib.Path(cleaned)
    if p.suffix.lower() in {".avi", ".mp4", ".mkv", ".mjpg"} and ".." not in p.parts:
        return cleaned
    raise ValueError(f"Unsupported or unsafe camera source: {camera!r}")


def validate_serial_port(port: str) -> str:
    """Validate serial port identifier against safe device naming patterns."""
    if any(ord(ch) < 32 or ord(ch) == 127 for ch in port):  # noqa: PLR2004
        raise ValueError("Serial port contains control characters")
    cleaned = port.strip()
    if not _PORT_RE.match(cleaned):
        raise ValueError(f"Invalid serial port format: {port!r}")
    return cleaned


def validate_log_path(log_path: str) -> pathlib.Path:
    """Validate optional JSONL telemetry log path without traversal, symlinks, or control chars."""
    if any(ord(ch) < 32 or ord(ch) == 127 for ch in log_path):  # noqa: PLR2004
        raise ValueError("Telemetry log path contains control characters")
    cleaned = log_path.strip()
    if not cleaned:
        raise ValueError("Telemetry log path cannot be empty")
    p = pathlib.Path(cleaned)
    if ".." in p.parts or p.suffix.lower() != ".jsonl" or p.is_symlink():
        raise ValueError(f"Telemetry log must be a safe non-symlink .jsonl path: {log_path!r}")
    return p
