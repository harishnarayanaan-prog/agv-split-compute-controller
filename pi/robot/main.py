"""Main controller loop combining Cam, VisionTracker, PidController, Uno, and HudServer."""

from __future__ import annotations

import argparse
import contextlib
import json
import logging
import os
import pathlib
import sys
import threading
import time
from collections.abc import Sequence
from dataclasses import dataclass
from typing import IO, Protocol, Self

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import (
    RobotConfig,
    load_config,
    sanitize_log_text,
    validate_camera_source,
    validate_log_path,
)
from robot.control import PidController, ramp_pwm
from robot.decision import Decision, DecisionContext, UltrasonicFilter, decide
from robot.enums import DriveAction, FaultState, PixelFormat, RobotMode
from robot.hud import HudHandler, start_hud_server, update_state
from robot.serial_link import DummyUno, Uno
from robot.vision import VisionTracker

LOG = logging.getLogger("robot.main")
_DEFAULT_DT_S = 0.033
_POLL_INTERVAL_S = 0.12
_PRINT_INTERVAL_S = 0.3
_LOOP_SLEEP_S = 0.01
_IDLE_FRAME_SLEEP_S = 0.005
_MIN_CONFIRM_FRAMES = 2


class CameraLike(Protocol):
    """Minimal frame-source protocol satisfied by Cam and synthetic test doubles."""

    def read(self) -> tuple[NDArray[np.uint8] | None, float]:
        """Return latest captured BGR frame and monotonic timestamp."""


class UnoLike(Protocol):
    """Minimal motor/sonar controller protocol satisfied by Uno and DummyUno."""

    dist: int
    fault_state: str
    connected: bool

    def poll(self) -> None:
        """Poll ultrasonic range and latched fault status from hardware."""

    def stop(self) -> None:
        """Command an immediate motor stop."""

    def move(self, left: float, right: float, ms: int | None = None) -> None:
        """Command clamped differential motor PWM for pulse duration ms."""


@dataclass(frozen=True)
class LoopOptions:
    """Bundled control-loop tuning and opt-in safety-assist flags."""

    max_iterations: int | None = None
    controller_mode: str = "p"
    approach_slowdown: bool = False
    curve_slowdown: bool = False
    recover_lost: bool = False
    sonar_window: int = 5
    telemetry_sink: IO[str] | None = None


class Cam:
    """Threaded OpenCV camera reader configured for deterministic low-latency frame capture."""

    def __init__(
        self,
        src: int | str,
        width: int = 320,
        height: int = 240,
        *,
        fps: int = 30,
        pixel_format: str = PixelFormat.MJPG,
        buffer_size: int = 1,
    ) -> None:
        """Open video device with fixed geometry, FPS target, pixel format, and 1-frame buffer."""
        use_v4l2 = isinstance(src, int) and sys.platform.startswith("linux")
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if use_v4l2 else cv2.VideoCapture(src)
        fourcc_code = pixel_format.upper()
        if fourcc_code in {PixelFormat.MJPG, PixelFormat.YUYV}:
            fourcc_fn = cv2.VideoWriter_fourcc  # type: ignore[attr-defined]
            self.cap.set(cv2.CAP_PROP_FOURCC, fourcc_fn(*fourcc_code))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, buffer_size)
        if not self.cap.isOpened():
            sys.exit("Camera not found.")
        self.frame: NDArray[np.uint8] | None = None
        self.stamp: float = 0.0
        self.ok: bool = True
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def __enter__(self) -> Self:
        """Enter context manager returning active camera reader."""
        return self

    def __exit__(self, *_: object) -> None:
        """Stop capture thread and release camera handle on context exit."""
        self.close()

    def _run(self) -> None:
        while self.ok:
            ret, frame = self.cap.read()
            if ret and frame is not None:
                arr = np.asarray(frame, dtype=np.uint8)
                with self.lock:
                    self.frame, self.stamp = arr, time.monotonic()
            else:
                time.sleep(0.05)

    def read(self) -> tuple[NDArray[np.uint8] | None, float]:
        """Return latest frame copy and capture timestamp, or (None, 0.0)."""
        with self.lock:
            if self.frame is None:
                return None, 0.0
            return self.frame.copy(), self.stamp

    def read_if_new(self, last_stamp: float) -> tuple[NDArray[np.uint8] | None, float, bool]:
        """Return (frame_ref, stamp, is_new) without copying when no new frame has arrived."""
        with self.lock:
            if self.frame is None:
                return None, 0.0, False
            if self.stamp == last_stamp:
                return self.frame, self.stamp, False
            return self.frame, self.stamp, True

    def close(self) -> None:
        """Stop capture thread and release camera handle."""
        self.ok = False
        time.sleep(0.1)
        self.cap.release()


def _add_network_and_logging_args(ap: argparse.ArgumentParser, cfg: RobotConfig) -> None:
    ap.add_argument(
        "--hud-host",
        "--host",
        dest="host",
        default=cfg.web_host,
        help="HTTP/HTTPS HUD bind host (default: 127.0.0.1)",
    )
    ap.add_argument(
        "--hud-port",
        "--web",
        dest="web",
        type=int,
        default=cfg.web_port,
        help="MJPEG live-view port (default: 8080)",
    )
    ap.add_argument(
        "--hud-token",
        "--token",
        dest="token",
        default=os.environ.get("HUD_TOKEN"),
        help="Optional Bearer / X-HUD-Token secret for HUD authentication",
    )
    ap.add_argument("--hud-tls-cert", default=None, help="Optional TLS certificate path for HUD")
    ap.add_argument("--hud-tls-key", default=None, help="Optional TLS private key path for HUD")
    ap.add_argument(
        "--hud-jpeg-quality",
        type=int,
        default=cfg.hud_jpeg_quality,
        help="JPEG encoding quality 10..95 for MJPEG HUD (default: 60)",
    )
    ap.add_argument(
        "--no-hud",
        action="store_true",
        help="Disable HTTP HUD server (selects low-CPU YUYV capture when --pixel-format is auto)",
    )
    ap.add_argument(
        "--log-level",
        default="INFO",
        choices=["DEBUG", "INFO", "WARNING", "ERROR"],
        help="Logging verbosity level (default: INFO)",
    )


def parse_args(
    argv: Sequence[str] | None = None, default_cfg: RobotConfig | None = None
) -> argparse.Namespace:
    """Parse and validate CLI arguments."""
    cfg = default_cfg or RobotConfig()
    ap = argparse.ArgumentParser(description="4WD Green Line Follower Robot controller")
    ap.add_argument("--config", default=None, help="Path to JSON config (default: pi/config.json)")
    ap.add_argument("--camera", default="0", help="Camera index or V4L2 device path (default: 0)")
    ap.add_argument("--fps", type=int, default=None, help="Override camera capture FPS target")
    ap.add_argument(
        "--pixel-format",
        choices=["auto", "mjpg", "yuyv"],
        default="auto",
        help="Camera FOURCC pixel format ('auto': YUYV with --no-hud, MJPG otherwise)",
    )
    ap.add_argument("--buffer-size", type=int, default=None, help="OpenCV capture buffer size")
    ap.add_argument("--port", default="auto", help="Arduino serial port or 'auto'")
    ap.add_argument(
        "--controller",
        choices=["p", "pid"],
        default="p",
        help="Steering controller mode: proportional 'p' (default) or 'pid'",
    )
    ap.add_argument("--kp", type=float, default=None, help="Override proportional gain Kp")
    ap.add_argument("--ki", type=float, default=None, help="Override integral gain Ki")
    ap.add_argument("--kd", type=float, default=None, help="Override derivative gain Kd")
    ap.add_argument(
        "--approach-slowdown",
        action="store_true",
        help="Linearly slow down forward speed between 60 cm and 20 cm",
    )
    ap.add_argument(
        "--curve-slowdown",
        action="store_true",
        help="Proactively trim forward speed when far-band lookahead detects a sharp bend",
    )
    ap.add_argument(
        "--telemetry-log",
        default=None,
        help="Optional safe .jsonl path to record per-cycle telemetry for post-run analysis",
    )
    ap.add_argument(
        "--recover-lost",
        action="store_true",
        help="Briefly turn toward last known error side when line is lost",
    )
    ap.add_argument(
        "--sonar-window",
        type=int,
        default=5,
        help="Median filter window for Pi-side ultrasonic display/slowdown (default: 5)",
    )
    ap.add_argument(
        "--dry-run", action="store_true", help="Run vision + live view without an Arduino connected"
    )
    _add_network_and_logging_args(ap, cfg)
    args = ap.parse_args(argv)
    if not (1 <= int(args.web) <= 65535):  # noqa: PLR2004
        ap.error("--web must be between 1 and 65535")
    return args


class _ControlRunner:
    """Stateful execution coordinator isolating safety checks, vision, actuation, and logging."""

    def __init__(
        self,
        cam: CameraLike,
        uno: UnoLike,
        tracker: VisionTracker,
        pid: PidController,
        *,
        cfg: RobotConfig,
        opts: LoopOptions,
    ) -> None:
        self.cam = cam
        self.uno = uno
        self.tracker = tracker
        self.pid = pid
        self.cfg = cfg
        self.opts = opts
        self.mode = RobotMode.GO
        self.recentre_start = 0.0
        self.green_count = 0
        self.miss_streak = 0
        self.last_stamp = 0.0
        self.last_good_stamp = 0.0
        self.last_known_err = 0.0
        self.recover_start = 0.0
        self.prev_l = 0
        self.prev_r = 0
        self.t_poll = 0.0
        self.t_print = 0.0
        self.status = "starting"
        self.reason = ""
        self.last_tag = ""
        self.sonar_filter = UltrasonicFilter(window=opts.sonar_window, stop_cm=cfg.stop_cm)

    def _poll_hardware(self, now: float) -> tuple[NDArray[np.uint8] | None, float, int]:
        read_if_new = getattr(self.cam, "read_if_new", None)
        if read_if_new is not None:
            frame, stamp, _is_new = read_if_new(self.last_stamp)
        else:
            frame, stamp = self.cam.read()
        if frame is not None and stamp > 0.0:
            self.last_good_stamp = stamp
        if now - self.t_poll > _POLL_INTERVAL_S:
            self.uno.poll()
            self.t_poll = now
        filtered_dist = self.sonar_filter.update(self.uno.dist)
        fields: dict[str, object] = {
            "dist": self.uno.dist,
            "fault": self.uno.fault_state,
            "connected": self.uno.connected,
        }
        if frame is not None:
            fields["frame"] = frame
        update_state(**fields)
        return frame, stamp, filtered_dist

    def _safety_tripped(self, frame_valid: bool, frame_age: float) -> bool:
        return (
            not self.uno.connected
            or self.uno.fault_state != FaultState.OK
            or not frame_valid
            or frame_age > self.cfg.frame_timeout_s
            or self.uno.dist < 0
            or self.uno.dist < self.cfg.stop_cm
        )

    def _apply_safety_stop(self, frame_valid: bool, frame_age: float, filtered_dist: int) -> None:
        dec = decide(
            DecisionContext(
                connected=self.uno.connected,
                fault_state=self.uno.fault_state,
                frame_valid=frame_valid,
                frame_age_s=frame_age,
                green_count=self.green_count,
                found=False,
                error_px=0.0,
                confidence=0.0,
                dist_cm=self.uno.dist,
                filtered_dist_cm=filtered_dist,
                mode=self.mode,
                recentre_elapsed_s=0.0,
                cfg=self.cfg,
            )
        )
        if self.uno.connected:
            self.uno.stop()
        self.prev_l = self.prev_r = 0
        self.green_count = 0
        self.mode = RobotMode.GO
        self.pid.reset()
        self.status, self.reason = dec.status, dec.reason

    def _dispatch_action(self, dec: Decision) -> None:
        if dec.action is None:
            return
        if dec.action[0] == DriveAction.STOP:
            self.uno.stop()
            self.prev_l = self.prev_r = 0
            return
        self.prev_l = ramp_pwm(
            self.prev_l, dec.left, self.cfg.max_pwm_step, self.cfg.min_pwm, self.cfg.max_pwm
        )
        self.prev_r = ramp_pwm(
            self.prev_r, dec.right, self.cfg.max_pwm_step, self.cfg.min_pwm, self.cfg.max_pwm
        )
        self.uno.move(self.prev_l, self.prev_r, dec.ms)

    def _write_telemetry(self, now: float, filtered_dist: int) -> None:
        update_state(pwm_l=self.prev_l, pwm_r=self.prev_r, status=self.status, reason=self.reason)
        if self.opts.telemetry_sink is not None:
            self.opts.telemetry_sink.write(
                json.dumps(
                    {
                        "t": round(now, 4),
                        "mode": str(self.mode),
                        "status": self.status,
                        "reason": self.reason,
                        "err_px": round(self.last_known_err, 2),
                        "curvature_px": round(
                            float(getattr(self.tracker, "last_curvature_px", 0.0)), 2
                        ),
                        "dist_cm": self.uno.dist,
                        "filtered_dist_cm": filtered_dist,
                        "pwm_l": self.prev_l,
                        "pwm_r": self.prev_r,
                        "lighting_warning": getattr(self.tracker, "last_lighting_warning", ""),
                    }
                )
                + "\n"
            )
        tag = self.status.split(" error=")[0]
        if tag != self.last_tag or now - self.t_print > _PRINT_INTERVAL_S:
            LOG.info(
                "%s (%s)  dist=%dcm",
                sanitize_log_text(self.status),
                sanitize_log_text(self.reason),
                self.uno.dist,
            )
            self.t_print = now
            self.last_tag = tag

    def _update_tracking_streak(self, found: bool, err: float, now: float) -> bool:
        if found:
            self.green_count += 1
            self.miss_streak = 0
            self.last_known_err = err
            self.recover_start = 0.0
            return False

        self.miss_streak += 1
        in_grace = (
            self.green_count >= _MIN_CONFIRM_FRAMES
            and self.miss_streak <= self.cfg.line_loss_grace_frames
        )
        if in_grace:
            self.uno.stop()
            self.prev_l = self.prev_r = 0
            self.status = f"LINE GAP ({self.miss_streak}/{self.cfg.line_loss_grace_frames}) - HOLD"
            self.reason = "HOLD: brief line gap within grace window"
            update_state(status=self.status, reason=self.reason, pwm_l=0, pwm_r=0)
            time.sleep(_LOOP_SLEEP_S)
            return True

        if self.green_count > 0 and self.recover_start == 0.0:
            self.recover_start = now
        self.green_count = 0
        return False

    def _compute_steer_corr(self, err: float, dt: float) -> float | None:
        if (
            self.opts.controller_mode == "pid"
            and self.mode == RobotMode.GO
            and self.green_count >= _MIN_CONFIRM_FRAMES
        ):
            return self.pid.update(err, dt)
        if self.mode != RobotMode.GO:
            self.pid.reset()
        return None

    def _build_decision_context(
        self,
        *,
        now: float,
        frame_age: float,
        filtered_dist: int,
        found: bool,
        err: float,
        conf: float,
        curvature: float,
        steer_corr: float | None,
    ) -> DecisionContext:
        rec_elapsed = (
            (now - self.recover_start) if (not found and self.recover_start > 0.0) else 0.0
        )
        return DecisionContext(
            connected=self.uno.connected,
            fault_state=self.uno.fault_state,
            frame_valid=True,
            frame_age_s=frame_age,
            green_count=self.green_count,
            found=found,
            error_px=err,
            confidence=conf,
            dist_cm=self.uno.dist,
            filtered_dist_cm=filtered_dist,
            mode=self.mode,
            recentre_elapsed_s=now - self.recentre_start,
            steer_corr=steer_corr,
            last_known_err=self.last_known_err,
            recover_elapsed_s=rec_elapsed,
            curvature_px=curvature,
            approach_slowdown=self.opts.approach_slowdown,
            curve_slowdown=self.opts.curve_slowdown,
            recover_lost=self.opts.recover_lost and self.recover_start > 0.0,
            cfg=self.cfg,
        )

    def _apply_vision_decision(self, dec: Decision, now: float) -> bool:
        prev_mode = self.mode
        self.mode = RobotMode.GO if dec.next_mode == RobotMode.RECOVER else RobotMode(dec.next_mode)
        self.status, self.reason = dec.status, dec.reason
        if prev_mode == RobotMode.GO and self.mode == RobotMode.RECENTRE:
            self.recentre_start = now
            self.pid.reset()
        self._dispatch_action(dec)
        update_state(pwm_l=self.prev_l, pwm_r=self.prev_r, reason=self.reason)
        if dec.extra_sleep_s > 0.0:
            update_state(status=self.status, reason=self.reason)
            LOG.info("%s (%s)  dist=%dcm", self.status, self.reason, self.uno.dist)
            time.sleep(dec.extra_sleep_s)
            return True
        return False

    def _step_vision(
        self,
        frame: NDArray[np.uint8],
        stamp: float,
        now: float,
        frame_age: float,
        filtered_dist: int,
    ) -> bool:
        dt = _DEFAULT_DT_S if self.last_stamp == 0.0 else (stamp - self.last_stamp)
        self.last_stamp = stamp
        found, err, mask, conf = self.tracker.detect(
            frame, copy_full_mask=HudHandler.has_active_streams()
        )
        light_warn = getattr(self.tracker, "last_lighting_warning", "")
        curvature = float(getattr(self.tracker, "last_curvature_px", 0.0))
        update_state(
            mask=mask, err=err, curvature_px=curvature, confidence=conf, lighting_warning=light_warn
        )
        if self._update_tracking_streak(found, err, now):
            return True
        steer_corr = self._compute_steer_corr(err, dt)
        dec = decide(
            self._build_decision_context(
                now=now,
                frame_age=frame_age,
                filtered_dist=filtered_dist,
                found=found,
                err=err,
                conf=conf,
                curvature=curvature,
                steer_corr=steer_corr,
            )
        )
        return self._apply_vision_decision(dec, now)

    def run(self) -> None:
        """Execute control cycles until max_iterations is reached or interrupted."""
        iters = 0
        while self.opts.max_iterations is None or iters < self.opts.max_iterations:
            iters += 1
            now = time.monotonic()
            frame, stamp, filtered_dist = self._poll_hardware(now)
            frame_valid = frame is not None
            frame_age = (
                now - self.last_good_stamp if frame_valid else self.cfg.frame_timeout_s + 1.0
            )

            if self._safety_tripped(frame_valid, frame_age):
                self._apply_safety_stop(frame_valid, frame_age, filtered_dist)
            elif stamp == self.last_stamp:
                time.sleep(_IDLE_FRAME_SLEEP_S)
                continue
            elif frame is not None and self._step_vision(
                frame, stamp, now, frame_age, filtered_dist
            ):
                continue

            self._write_telemetry(now, filtered_dist)
            time.sleep(_LOOP_SLEEP_S)


def run_loop(
    cam: CameraLike,
    uno: UnoLike,
    tracker: VisionTracker,
    pid: PidController,
    cfg: RobotConfig,
    *,
    max_iterations: int | None = None,
    controller_mode: str = "p",
    approach_slowdown: bool = False,
    curve_slowdown: bool = False,
    recover_lost: bool = False,
    sonar_window: int = 5,
    telemetry_sink: IO[str] | None = None,
    options: LoopOptions | None = None,
) -> None:
    """Run main vision-to-serial safety control loop (optionally bounded for tests)."""
    opts = options or LoopOptions(
        max_iterations=max_iterations,
        controller_mode=controller_mode,
        approach_slowdown=approach_slowdown,
        curve_slowdown=curve_slowdown,
        recover_lost=recover_lost,
        sonar_window=sonar_window,
        telemetry_sink=telemetry_sink,
    )
    _ControlRunner(cam, uno, tracker, pid, cfg=cfg, opts=opts).run()


def _resolve_pixel_format(arg_val: str, no_hud: bool, cfg: RobotConfig) -> str:
    if arg_val == "yuyv":
        return PixelFormat.YUYV
    if arg_val == "mjpg":
        return PixelFormat.MJPG
    return PixelFormat.YUYV if no_hud else cfg.pixel_format


def _configure_runtime_sinks(
    args: argparse.Namespace,
    log_path: pathlib.Path | None,
    stack: contextlib.ExitStack,
) -> IO[str] | None:
    if not args.no_hud:
        srv = start_hud_server(
            args.web,
            host=args.host,
            token=args.token,
            jpeg_quality=args.hud_jpeg_quality,
            tls_cert=args.hud_tls_cert,
            tls_key=args.hud_tls_key,
        )
        stack.callback(srv.server_close)
        stack.callback(srv.shutdown)
    if log_path is None:
        return None
    return stack.enter_context(log_path.open("a", encoding="utf-8"))


def main(argv: Sequence[str] | None = None) -> None:
    """Run vision tracking, PID control loop, Arduino serial safety, and live HTTP/HTTPS HUD."""
    args = parse_args(argv)
    logging.basicConfig(
        level=getattr(logging, args.log_level),
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )
    cfg = load_config(args.config)
    try:
        src = validate_camera_source(args.camera)
        log_path: pathlib.Path | None = (
            validate_log_path(args.telemetry_log) if args.telemetry_log else None
        )
    except ValueError as exc:
        sys.exit(str(exc))

    pid = PidController(
        cfg.pid.kp if args.kp is None else args.kp,
        cfg.pid.ki if args.ki is None else args.ki,
        cfg.pid.kd if args.kd is None else args.kd,
        cfg.pid.integral_limit,
    )
    tracker = VisionTracker(cfg)
    pix_fmt = _resolve_pixel_format(args.pixel_format, args.no_hud, cfg)
    fps = cfg.fps if args.fps is None else int(args.fps)
    buf_size = cfg.buffer_size if args.buffer_size is None else int(args.buffer_size)

    uno: Uno | DummyUno = DummyUno() if args.dry_run else Uno(args.port, cfg=cfg)
    with contextlib.ExitStack() as stack:
        stack.callback(uno.close)
        cam = Cam(
            src,
            width=cfg.width,
            height=cfg.height,
            fps=fps,
            pixel_format=pix_fmt,
            buffer_size=buf_size,
        )
        stack.callback(cam.close)
        telemetry_fh = _configure_runtime_sinks(args, log_path, stack)
        LOG.info(
            "Controller running (mode=%s, fourcc=%s, fps=%d). Press Ctrl+C to stop.",
            args.controller,
            pix_fmt,
            fps,
        )
        with contextlib.suppress(KeyboardInterrupt):
            run_loop(
                cam,
                uno,
                tracker,
                pid,
                cfg,
                options=LoopOptions(
                    controller_mode=args.controller,
                    approach_slowdown=args.approach_slowdown,
                    curve_slowdown=args.curve_slowdown,
                    recover_lost=args.recover_lost,
                    sonar_window=args.sonar_window,
                    telemetry_sink=telemetry_fh,
                ),
            )
    LOG.info("Stopped.")
