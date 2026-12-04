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
from typing import IO, Any

import cv2
import numpy as np
from numpy.typing import NDArray

from robot.config import RobotConfig, load_config, validate_camera_source, validate_log_path
from robot.control import PidController, ramp_pwm
from robot.decision import DecisionContext, UltrasonicFilter, decide
from robot.hud import HudHandler, start_hud_server, update_state
from robot.serial_link import DummyUno, Uno
from robot.vision import VisionTracker

LOG = logging.getLogger("robot.main")


class Cam:
    """Threaded OpenCV camera reader retaining only the newest frame."""

    def __init__(self, src: int | str, width: int = 320, height: int = 240) -> None:
        use_v4l2 = isinstance(src, int) and sys.platform.startswith("linux")
        self.cap = cv2.VideoCapture(src, cv2.CAP_V4L2) if use_v4l2 else cv2.VideoCapture(src)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))  # type: ignore[attr-defined]
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            sys.exit("Camera not found.")
        self.frame: NDArray[np.uint8] | None = None
        self.stamp: float = 0.0
        self.ok: bool = True
        self.lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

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


def parse_args(
    argv: Sequence[str] | None = None, default_cfg: RobotConfig | None = None
) -> argparse.Namespace:
    """Parse and validate CLI arguments."""
    cfg = default_cfg or RobotConfig()
    ap = argparse.ArgumentParser(description="4WD Green Line Follower Robot controller")
    ap.add_argument("--config", default=None, help="Path to JSON config (default: pi/config.json)")
    ap.add_argument("--camera", default="0", help="Camera index or V4L2 device path (default: 0)")
    ap.add_argument("--port", default="auto", help="Arduino serial port or 'auto'")
    ap.add_argument(
        "--hud-host",
        "--host",
        dest="host",
        default=cfg.web_host,
        help="HTTP HUD bind host (default: 127.0.0.1)",
    )
    ap.add_argument(
        "--hud-port",
        "--web",
        dest="web",
        type=int,
        default=cfg.web_port,
        help="MJPEG live-view HTTP port (default: 8080)",
    )
    ap.add_argument(
        "--hud-token",
        "--token",
        dest="token",
        default=os.environ.get("HUD_TOKEN"),
        help="Optional Bearer/query auth token for HTTP HUD",
    )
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
        "--hud-jpeg-quality",
        type=int,
        default=60,
        help="JPEG encoding quality 10..95 for MJPEG HUD (default: 60)",
    )
    ap.add_argument(
        "--log-level",
        default="INFO",
        choices=["DEBUG", "INFO", "WARNING", "ERROR"],
        help="Logging verbosity level (default: INFO)",
    )
    ap.add_argument(
        "--dry-run", action="store_true", help="Run vision + live view without an Arduino connected"
    )
    args = ap.parse_args(argv)
    if not (1 <= int(args.web) <= 65535):
        ap.error("--web must be between 1 and 65535")
    return args


def run_loop(
    cam: Any,
    uno: Any,
    tracker: VisionTracker,
    pid: PidController,
    cfg: RobotConfig,
    max_iterations: int | None = None,
    controller_mode: str = "p",
    approach_slowdown: bool = False,
    curve_slowdown: bool = False,
    recover_lost: bool = False,
    sonar_window: int = 5,
    telemetry_sink: IO[str] | None = None,
) -> None:
    """Run main vision-to-serial safety control loop (optionally bounded for tests)."""
    mode, recentre_start = "GO", 0.0
    green_count, miss_streak, last_stamp = 0, 0, 0.0
    last_known_err, recover_start = 0.0, 0.0
    prev_l, prev_r = 0, 0
    t_poll = t_print = 0.0
    status = "starting"
    reason = ""
    last_tag = ""
    iters = 0
    sonar_filter = UltrasonicFilter(window=sonar_window, stop_cm=cfg.stop_cm)

    read_if_new = getattr(cam, "read_if_new", None)
    last_good_stamp = 0.0
    while max_iterations is None or iters < max_iterations:
        iters += 1
        now = time.monotonic()
        if read_if_new is not None:
            frame, stamp, _is_new = read_if_new(last_stamp)
        else:
            frame, stamp = cam.read()
        if frame is not None and stamp > 0.0:
            last_good_stamp = stamp
        if now - t_poll > 0.12:
            uno.poll()
            t_poll = now
        filtered_dist = sonar_filter.update(uno.dist)
        update_fields: dict[str, Any] = {
            "dist": uno.dist,
            "fault": uno.fault_state,
            "connected": uno.connected,
        }
        if frame is not None:
            update_fields["frame"] = frame
        update_state(**update_fields)

        frame_valid = frame is not None
        frame_age = now - last_good_stamp if frame_valid else cfg.frame_timeout_s + 1.0
        safety_tripped = (
            not uno.connected
            or uno.fault_state != "OK"
            or not frame_valid
            or frame_age > cfg.frame_timeout_s
            or uno.dist < 0
            or uno.dist < cfg.stop_cm
        )
        if safety_tripped:
            dec = decide(
                DecisionContext(
                    connected=uno.connected,
                    fault_state=uno.fault_state,
                    frame_valid=frame_valid,
                    frame_age_s=frame_age,
                    green_count=green_count,
                    found=False,
                    error_px=0.0,
                    confidence=0.0,
                    dist_cm=uno.dist,
                    filtered_dist_cm=filtered_dist,
                    mode=mode,
                    recentre_elapsed_s=0.0,
                    cfg=cfg,
                )
            )
            if uno.connected:
                uno.stop()
            prev_l = prev_r = 0
            green_count = 0
            mode = "GO"
            pid.reset()
            status, reason = dec.status, dec.reason
        elif stamp == last_stamp:
            time.sleep(0.005)
            continue
        else:
            dt = 0.033 if last_stamp == 0.0 else (stamp - last_stamp)
            last_stamp = stamp
            found, err, mask, conf = tracker.detect(
                frame, copy_full_mask=HudHandler.has_active_streams()
            )
            light_warn = getattr(tracker, "last_lighting_warning", "")
            curvature = float(getattr(tracker, "last_curvature_px", 0.0))
            update_state(
                mask=mask,
                err=err,
                curvature_px=curvature,
                confidence=conf,
                lighting_warning=light_warn,
            )

            if found:
                green_count += 1
                miss_streak = 0
                last_known_err = err
                recover_start = 0.0
            else:
                miss_streak += 1
                if green_count >= 2 and miss_streak <= cfg.line_loss_grace_frames:
                    uno.stop()
                    prev_l = prev_r = 0
                    status = f"LINE GAP ({miss_streak}/{cfg.line_loss_grace_frames}) - HOLD"
                    reason = "HOLD: brief line gap within grace window"
                    update_state(status=status, reason=reason, pwm_l=0, pwm_r=0)
                    time.sleep(0.01)
                    continue
                if green_count > 0 and recover_start == 0.0:
                    recover_start = now
                green_count = 0

            prev_mode = mode
            steer_corr: float | None = None
            if controller_mode == "pid" and mode == "GO" and green_count >= 2:
                steer_corr = pid.update(err, dt)
            elif mode != "GO":
                pid.reset()

            rec_elapsed = (now - recover_start) if (not found and recover_start > 0.0) else 0.0
            dec = decide(
                DecisionContext(
                    connected=uno.connected,
                    fault_state=uno.fault_state,
                    frame_valid=True,
                    frame_age_s=frame_age,
                    green_count=green_count,
                    found=found,
                    error_px=err,
                    confidence=conf,
                    dist_cm=uno.dist,
                    filtered_dist_cm=filtered_dist,
                    mode=mode,
                    recentre_elapsed_s=now - recentre_start,
                    steer_corr=steer_corr,
                    last_known_err=last_known_err,
                    recover_elapsed_s=rec_elapsed,
                    curvature_px=curvature,
                    approach_slowdown=approach_slowdown,
                    curve_slowdown=curve_slowdown,
                    recover_lost=recover_lost and recover_start > 0.0,
                    cfg=cfg,
                )
            )
            mode = "GO" if dec.next_mode == "RECOVER" else dec.next_mode
            status, reason = dec.status, dec.reason
            if prev_mode == "GO" and mode == "RECENTRE":
                recentre_start = now
                pid.reset()

            if dec.action is not None:
                if dec.action[0] == "STOP":
                    uno.stop()
                    prev_l = prev_r = 0
                else:
                    prev_l = ramp_pwm(prev_l, dec.left, cfg.max_pwm_step, cfg.min_pwm, cfg.max_pwm)
                    prev_r = ramp_pwm(prev_r, dec.right, cfg.max_pwm_step, cfg.min_pwm, cfg.max_pwm)
                    uno.move(prev_l, prev_r, dec.ms)
            update_state(pwm_l=prev_l, pwm_r=prev_r, reason=reason)

            if dec.extra_sleep_s > 0.0:
                update_state(status=status, reason=reason)
                LOG.info("%s (%s)  dist=%dcm", status, reason, uno.dist)
                time.sleep(dec.extra_sleep_s)
                continue

        update_state(pwm_l=prev_l, pwm_r=prev_r, status=status, reason=reason)
        if telemetry_sink is not None:
            telemetry_sink.write(
                json.dumps(
                    {
                        "t": round(now, 4),
                        "mode": mode,
                        "status": status,
                        "reason": reason,
                        "err_px": round(last_known_err, 2),
                        "curvature_px": round(float(getattr(tracker, "last_curvature_px", 0.0)), 2),
                        "dist_cm": uno.dist,
                        "filtered_dist_cm": filtered_dist,
                        "pwm_l": prev_l,
                        "pwm_r": prev_r,
                        "lighting_warning": getattr(tracker, "last_lighting_warning", ""),
                    }
                )
                + "\n"
            )
        tag = status.split(" error=")[0]
        if tag != last_tag or now - t_print > 0.3:
            LOG.info("%s (%s)  dist=%dcm", status, reason, uno.dist)
            t_print = now
            last_tag = tag
        time.sleep(0.01)


def main(argv: Sequence[str] | None = None) -> None:
    """Run vision tracking, PID control loop, Arduino serial safety, and live HTTP HUD."""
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

    kp = cfg.pid.kp if args.kp is None else args.kp
    ki = cfg.pid.ki if args.ki is None else args.ki
    kd = cfg.pid.kd if args.kd is None else args.kd
    pid = PidController(kp, ki, kd, cfg.pid.integral_limit)
    tracker = VisionTracker(cfg)
    uno: Uno | DummyUno = DummyUno() if args.dry_run else Uno(args.port, cfg=cfg)
    try:
        cam = Cam(src, width=cfg.width, height=cfg.height)
    except SystemExit:
        uno.close()
        raise

    srv = start_hud_server(
        args.web, host=args.host, token=args.token, jpeg_quality=args.hud_jpeg_quality
    )
    LOG.info("Controller running (mode=%s). Press Ctrl+C to stop.", args.controller)
    with contextlib.ExitStack() as stack:
        telemetry_fh: IO[str] | None = (
            stack.enter_context(log_path.open("a", encoding="utf-8"))
            if log_path is not None
            else None
        )
        try:
            run_loop(
                cam,
                uno,
                tracker,
                pid,
                cfg,
                controller_mode=args.controller,
                approach_slowdown=args.approach_slowdown,
                curve_slowdown=args.curve_slowdown,
                recover_lost=args.recover_lost,
                sonar_window=args.sonar_window,
                telemetry_sink=telemetry_fh,
            )
        except KeyboardInterrupt:
            pass
        finally:
            srv.shutdown()
            srv.server_close()
            uno.close()
            cam.close()
            LOG.info("Stopped.")
