"""Explainable context-aware decision layer and ultrasonic median/hysteresis filter."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

from robot.config import RobotConfig
from robot.control import Action, step_fsm
from robot.enums import DriveAction, FaultState, RobotMode

_MIN_CONFIRM_FRAMES = 2
_MIN_APPROACH_SCALE = 0.35


@dataclass(frozen=True)
class DecisionContext:
    """Immutable snapshot of robot perception, safety, and state context."""

    connected: bool
    fault_state: str
    frame_valid: bool
    frame_age_s: float
    green_count: int
    found: bool
    error_px: float
    confidence: float
    dist_cm: int
    filtered_dist_cm: int
    mode: str
    recentre_elapsed_s: float
    steer_corr: float | None = None
    last_known_err: float = 0.0
    recover_elapsed_s: float = 0.0
    curvature_px: float = 0.0
    approach_slowdown: bool = False
    curve_slowdown: bool = False
    recover_lost: bool = False
    recover_timeout_s: float = 1.5
    cfg: RobotConfig = field(default_factory=RobotConfig)


@dataclass(frozen=True)
class Decision:
    """Explicit motion/stop command paired with a human-readable explanation."""

    action: Action
    left: float
    right: float
    ms: int
    next_mode: str
    status: str
    reason: str
    extra_sleep_s: float = 0.0


class UltrasonicFilter:
    """Median filter over recent valid readings plus hysteresis for Pi-side display/slowdown."""

    def __init__(self, window: int = 5, stop_cm: int = 20, hysteresis_cm: int = 3) -> None:
        """Configure median filter window size, stop threshold, and clear hysteresis."""
        self.window = max(1, int(window))
        self.stop_cm = int(stop_cm)
        self.hysteresis_cm = max(0, int(hysteresis_cm))
        self._samples: deque[int] = deque(maxlen=self.window)
        self.blocked = False

    def update(self, raw_cm: int) -> int:
        """Ingest raw distance (cm) and return median-filtered distance (-1 on fault)."""
        if raw_cm < 0:
            self.blocked = True
            return -1
        self._samples.append(int(raw_cm))
        ordered = sorted(self._samples)
        med = ordered[len(ordered) // 2]
        if med < self.stop_cm:
            self.blocked = True
        elif med >= self.stop_cm + self.hysteresis_cm:
            self.blocked = False
        return med


def _stop_decision(next_mode: str, status: str, reason: str) -> Decision:
    return Decision((DriveAction.STOP,), 0.0, 0.0, 0, next_mode, status, reason)


def _decide_safety(ctx: DecisionContext, cfg: RobotConfig) -> Decision | None:
    if not ctx.connected:
        return _stop_decision(
            RobotMode.GO, "SERIAL DISCONNECTED - STOPPED", "STOP: Arduino serial disconnected"
        )
    if ctx.fault_state != FaultState.OK:
        return _stop_decision(
            RobotMode.GO,
            f"LATCHED {ctx.fault_state} - STOPPED",
            f"STOP: Arduino fault {ctx.fault_state} requires explicit reset",
        )
    if not ctx.frame_valid or ctx.frame_age_s > cfg.frame_timeout_s:
        return _stop_decision(
            RobotMode.GO,
            "NO FRAME - STOPPED",
            f"STOP: camera frame missing or stale ({ctx.frame_age_s:.2f}s)",
        )
    if ctx.dist_cm < 0:
        return _stop_decision(
            RobotMode.GO,
            "SENSOR FAULT (-1) - STOPPED",
            "STOP: HC-SR04 timeout/out-of-range (-1 fail-safe)",
        )
    if ctx.dist_cm < cfg.stop_cm:
        return _stop_decision(
            RobotMode.GO,
            f"OBSTACLE {ctx.dist_cm}cm - STOPPED",
            f"STOP: raw distance {ctx.dist_cm}cm < {cfg.stop_cm}cm threshold",
        )
    return None


def _decide_line_lost(ctx: DecisionContext, cfg: RobotConfig) -> Decision | None:
    if ctx.found or not ctx.recover_lost or ctx.last_known_err == 0.0:
        return None
    if ctx.recover_elapsed_s >= ctx.recover_timeout_s:
        return None
    direction = 1 if ctx.last_known_err > 0 else -1
    side = "right" if direction > 0 else "left"
    return Decision(
        (DriveAction.MOVE, cfg.pivot_pwm * direction, -cfg.pivot_pwm * direction, cfg.cmd_ms),
        cfg.pivot_pwm * direction,
        -cfg.pivot_pwm * direction,
        cfg.cmd_ms,
        RobotMode.RECOVER,
        f"RECOVER {side} last_err={ctx.last_known_err:+.0f}",
        f"RECOVER: line lost, turning {side} toward last error {ctx.last_known_err:+.0f}px",
    )


def _compute_forward_speed_scale(ctx: DecisionContext, cfg: RobotConfig) -> tuple[float, str]:
    scale = 1.0
    notes: list[str] = []
    if ctx.approach_slowdown and cfg.stop_cm <= ctx.filtered_dist_cm < cfg.approach_slowdown_cm:
        span = float(cfg.approach_slowdown_cm - cfg.stop_cm)
        scale = min(
            scale, max(_MIN_APPROACH_SCALE, float(ctx.filtered_dist_cm - cfg.stop_cm) / span)
        )
        notes.append(f"approach={ctx.filtered_dist_cm}cm")
    if ctx.curve_slowdown and abs(ctx.curvature_px) > cfg.curvature_threshold_px:
        scale = min(scale, cfg.curve_slowdown_factor)
        notes.append(f"curve={ctx.curvature_px:+.0f}px")
    return scale, (" (" + ", ".join(notes) + ")" if notes else "")


def _format_drive_reason(next_mode: str, ctx: DecisionContext, speed_note: str) -> str:
    if next_mode == RobotMode.RECENTRE:
        return (
            f"RECENTRE: |err|={abs(ctx.error_px):.0f}px, "
            f"dist={ctx.dist_cm}cm, conf={ctx.confidence:.2f}"
        )
    if next_mode == RobotMode.GO:
        prefix = "SLOWDOWN" if speed_note else "FOLLOW"
        return (
            f"{prefix}: err={ctx.error_px:+.0f}px, conf={ctx.confidence:.2f}, "
            f"dist={ctx.dist_cm}cm{speed_note}"
        )
    return "STOP: waiting on green confirmation"


def decide(ctx: DecisionContext) -> Decision:
    """Pure explainable decision function; reproduces default behavior when flags are off."""
    cfg = ctx.cfg
    safety_dec = _decide_safety(ctx, cfg)
    if safety_dec is not None:
        return safety_dec

    lost_dec = _decide_line_lost(ctx, cfg)
    if lost_dec is not None:
        return lost_dec

    next_mode, action, status, extra_sleep = step_fsm(
        ctx.mode, ctx.green_count, ctx.error_px, ctx.recentre_elapsed_s, ctx.steer_corr, cfg=cfg
    )
    if action is None:
        return Decision(
            None, 0.0, 0.0, 0, next_mode, status, "RESUMING: error back inside tolerance"
        )
    if action[0] == DriveAction.STOP:
        if ctx.green_count < _MIN_CONFIRM_FRAMES:
            reason = "STOP: lost green line or awaiting 2-frame confirmation"
        elif next_mode == RobotMode.RECENTRE and ctx.recentre_elapsed_s > cfg.recentre_timeout_s:
            reason = "STOP: recentre timed out"
        else:
            reason = status
        return Decision(action, 0.0, 0.0, 0, next_mode, status, reason, extra_sleep)

    left = float(action[1])
    right = float(action[2])
    ms = int(action[3])
    speed_note = ""
    if next_mode == RobotMode.GO:
        scale, speed_note = _compute_forward_speed_scale(ctx, cfg)
        if scale < 1.0:
            left *= scale
            right *= scale

    return Decision(
        action,
        left,
        right,
        ms,
        next_mode,
        status,
        _format_drive_reason(next_mode, ctx, speed_note),
        extra_sleep,
    )
