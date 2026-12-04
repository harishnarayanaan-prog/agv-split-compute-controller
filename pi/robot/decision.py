"""Explainable context-aware decision layer and ultrasonic median/hysteresis filter."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

from robot.config import RobotConfig
from robot.control import Action, step_fsm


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
    cfg: RobotConfig = RobotConfig()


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


def decide(ctx: DecisionContext) -> Decision:
    """Pure explainable decision function; reproduces default behavior when flags are off."""
    cfg = ctx.cfg
    if not ctx.connected:
        return Decision(
            ("STOP",),
            0.0,
            0.0,
            0,
            "GO",
            "SERIAL DISCONNECTED - STOPPED",
            "STOP: Arduino serial disconnected",
        )
    if ctx.fault_state != "OK":
        return Decision(
            ("STOP",),
            0.0,
            0.0,
            0,
            "GO",
            f"ARDUINO {ctx.fault_state} - LATCHED STOP",
            f"STOP: Arduino safety latch active ({ctx.fault_state})",
        )
    if not ctx.frame_valid or ctx.frame_age_s > cfg.frame_timeout_s:
        return Decision(
            ("STOP",),
            0.0,
            0.0,
            0,
            "GO",
            "NO FRAME from camera - STOPPED",
            f"STOP: camera frame stale ({ctx.frame_age_s:.2f}s > {cfg.frame_timeout_s:.2f}s)",
        )
    if ctx.dist_cm < 0:
        return Decision(
            ("STOP",),
            0.0,
            0.0,
            0,
            "GO",
            "SENSOR FAULT - STOPPED",
            "STOP: HC-SR04 returned -1 sensor fault",
        )
    if ctx.dist_cm < cfg.stop_cm:
        return Decision(
            ("STOP",),
            0.0,
            0.0,
            0,
            "GO",
            f"OBSTACLE {ctx.dist_cm} cm - STOPPED",
            f"STOP: obstacle {ctx.dist_cm} cm < {cfg.stop_cm} cm",
        )

    if not ctx.found and ctx.recover_lost and ctx.recover_elapsed_s <= ctx.recover_timeout_s:
        direction = 1 if ctx.last_known_err >= 0 else -1
        side = "right" if direction > 0 else "left"
        return Decision(
            ("MOVE", cfg.pivot_pwm * direction, -cfg.pivot_pwm * direction, 80),
            float(cfg.pivot_pwm * direction),
            float(-cfg.pivot_pwm * direction),
            80,
            "RECOVER",
            f"RECOVER {side} ({ctx.recover_elapsed_s:.1f}s/{ctx.recover_timeout_s:.1f}s)",
            f"RECOVER: line lost, turning {side} toward last error {ctx.last_known_err:+.0f} px",
        )

    next_mode, action, status, extra_sleep = step_fsm(
        ctx.mode,
        ctx.green_count,
        ctx.error_px,
        ctx.recentre_elapsed_s,
        ctx.steer_corr,
        cfg=cfg,
    )

    if action is None:
        return Decision(
            None,
            0.0,
            0.0,
            0,
            next_mode,
            status,
            f"RESUME: error {ctx.error_px:+.0f} px <= {cfg.in_tol_px:.0f} px",
            extra_sleep,
        )
    if action[0] == "STOP":
        if ctx.green_count < 2:
            reason = "STOP: green tape not detected (< 2 frames)"
        elif ctx.mode == "RECENTRE" and ctx.recentre_elapsed_s > cfg.recentre_timeout_s:
            reason = (
                f"STOP: recentre timed out "
                f"({ctx.recentre_elapsed_s:.1f}s > {cfg.recentre_timeout_s:.0f}s)"
            )
        else:
            reason = f"RECENTRE: error {ctx.error_px:+.0f} px > {cfg.out_tol_px:.0f} px"
        return Decision(action, 0.0, 0.0, 0, next_mode, status, reason, extra_sleep)

    left, right, ms = float(action[1]), float(action[2]), int(action[3])
    reason = f"FOLLOW: error {ctx.error_px:+.0f} px (conf {ctx.confidence:.2f})"
    if next_mode == "RECENTRE":
        reason = f"RECENTRE: error {ctx.error_px:+.0f} px > {cfg.out_tol_px:.0f} px"
    else:
        target_fwd = float(cfg.forward_pwm)
        slow_reasons: list[str] = []
        if ctx.approach_slowdown and cfg.stop_cm <= ctx.filtered_dist_cm < 60:
            scale = max(0.0, min(1.0, (ctx.filtered_dist_cm - cfg.stop_cm) / (60.0 - cfg.stop_cm)))
            approach_fwd = cfg.min_pwm + scale * (cfg.forward_pwm - cfg.min_pwm)
            if approach_fwd < target_fwd:
                target_fwd = approach_fwd
                slow_reasons.append(f"obstacle {ctx.filtered_dist_cm} cm")
        if ctx.curve_slowdown and abs(ctx.curvature_px) > 18.0:
            trim = min(float(cfg.forward_pwm - cfg.min_pwm), (abs(ctx.curvature_px) - 18.0) * 0.65)
            curve_fwd = float(cfg.forward_pwm) - trim
            if curve_fwd < target_fwd:
                target_fwd = curve_fwd
                slow_reasons.append(f"bend {ctx.curvature_px:+.0f} px ahead")
        if target_fwd < cfg.forward_pwm:
            corr = left - cfg.forward_pwm
            left = target_fwd + corr
            right = target_fwd - corr
            action = ("MOVE", left, right, ms)
            reason = f"SLOWDOWN ({', '.join(slow_reasons)}): {target_fwd:.0f} PWM"

    return Decision(action, left, right, ms, next_mode, status, reason, extra_sleep)
