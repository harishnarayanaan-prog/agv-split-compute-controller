"""CLI parsing, Cam capture, run_loop coordinator, and offline diagnostic tools tests."""

from __future__ import annotations

import pathlib
import sys
import tempfile
import time
import unittest
from unittest import mock

import cv2
import green_go
import numpy as np
from helpers import REPO_ROOT, make_tape_frame
from robot.config import RobotConfig
from robot.control import PidController
from robot.hud import STATE
from robot.main import LoopOptions, _resolve_pixel_format, run_loop
from robot.vision import VisionTracker


class CliLoopAndToolsTests(unittest.TestCase):
    def test_parse_args_and_pixel_format_resolution(self) -> None:
        args = green_go.parse_args(
            [
                "--dry-run",
                "--web",
                "9090",
                "--hud-token",
                "abc",
                "--fps",
                "30",
                "--buffer-size",
                "1",
            ]
        )
        self.assertTrue(args.dry_run)
        self.assertEqual(args.web, 9090)
        self.assertEqual(args.token, "abc")
        self.assertEqual(args.fps, 30)
        self.assertEqual(args.buffer_size, 1)

        cfg = RobotConfig()
        self.assertEqual(_resolve_pixel_format("yuyv", False, cfg), "YUYV")
        self.assertEqual(_resolve_pixel_format("mjpg", True, cfg), "MJPG")
        self.assertEqual(_resolve_pixel_format("auto", True, cfg), "YUYV")
        self.assertEqual(_resolve_pixel_format("auto", False, cfg), "MJPG")

        with self.assertRaises(SystemExit):
            green_go.parse_args(["--web", "70000"])

    def test_cam_reads_video_file_and_context_exits(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            vid_path = pathlib.Path(tmpdir) / "test.avi"
            fourcc = cv2.VideoWriter_fourcc(*"MJPG")  # type: ignore[attr-defined]
            writer = cv2.VideoWriter(str(vid_path), fourcc, 15.0, (green_go.W, green_go.H))
            self.assertTrue(writer.isOpened())
            for _ in range(10):
                writer.write(make_tape_frame(green_go.W // 2))
            writer.release()

            with green_go.Cam(str(vid_path), fps=30, pixel_format="MJPG", buffer_size=1) as cam:
                frame = None
                for _ in range(100):
                    frame, _ = cam.read()
                    if frame is not None:
                        break
                    time.sleep(0.03)
                self.assertIsNotNone(frame)
                _, ts, is_new = cam.read_if_new(-1.0)
                self.assertTrue(is_new)
                _, _, same_new = cam.read_if_new(ts)
                self.assertFalse(same_new)

        with self.assertRaises(SystemExit):
            green_go.Cam("nonexistent_cam_file.avi")

    def test_run_loop_branches_and_telemetry(self) -> None:
        cfg = RobotConfig(settle_s=0.0, line_loss_grace_frames=1)
        pid = PidController(cfg.pid.kp, cfg.pid.ki, cfg.pid.kd, cfg.pid.integral_limit)
        tracker = VisionTracker(cfg)

        f_center = make_tape_frame(cfg.width // 2)
        f_right = make_tape_frame(cfg.width // 2 + 75)
        f_blank = make_tape_frame(None)

        class FakeCam:
            def __init__(self) -> None:
                self.idx = 0
                self.seq: list[tuple[np.ndarray | None, float]] = [
                    (None, 0.0),
                    (f_center, 100.0),
                    (f_center, 100.03),
                    (f_blank, 100.06),
                    (f_center, 100.09),
                    (f_right, 100.12),
                    (f_right, 100.15),
                    (f_center, 100.18),
                    (f_center, 100.21),
                ]

            def read(self) -> tuple[np.ndarray | None, float]:
                if self.idx >= len(self.seq):
                    return self.seq[-1]
                item = self.seq[self.idx]
                self.idx += 1
                return item

        class FakeUno:
            def __init__(self) -> None:
                self.dist = 85
                self.fault_state = "OK"
                self.connected = True
                self.stops = 0
                self.moves: list[tuple[float, float, int | None]] = []

            def poll(self) -> None:
                pass

            def stop(self) -> None:
                self.stops += 1

            def move(self, left: float, right: float, ms: int | None = None) -> None:
                self.moves.append((left, right, ms))

        cam = FakeCam()
        uno = FakeUno()

        with (
            mock.patch("robot.main.time.sleep", return_value=None),
            mock.patch(
                "robot.main.time.monotonic", side_effect=[100.0 + i * 0.03 for i in range(40)]
            ),
        ):
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=8)
            self.assertGreaterEqual(len(uno.moves), 2)
            self.assertGreaterEqual(uno.stops, 2)

            uno.dist = 10
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("OBSTACLE", STATE["status"])

            uno.dist = -1
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("SENSOR FAULT", STATE["status"])

            uno.dist = 85
            uno.fault_state = "FAULT_OBSTACLE"
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("FAULT_OBSTACLE", STATE["status"])

            uno.connected = False
            run_loop(cam, uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("SERIAL DISCONNECTED", STATE["status"])

        class PidCam:
            def __init__(self) -> None:
                self.t = 200.0

            def read_if_new(self, last_stamp: float) -> tuple[np.ndarray, float, bool]:
                self.t += 0.03
                return f_center, self.t, self.t != last_stamp

        pid_uno = mock.MagicMock()
        pid_uno.dist = 85
        pid_uno.fault_state = "OK"
        pid_uno.connected = True
        with tempfile.TemporaryDirectory() as tmpdir:
            log_file = pathlib.Path(tmpdir) / "run.jsonl"
            with (
                mock.patch("robot.main.time.sleep", return_value=None),
                mock.patch(
                    "robot.main.time.monotonic", side_effect=[200.1 + i * 0.03 for i in range(12)]
                ),
                log_file.open("w", encoding="utf-8") as fh,
            ):
                run_loop(
                    PidCam(),
                    pid_uno,
                    VisionTracker(cfg),
                    PidController(0.28, 0.015, 0.08),
                    cfg,
                    options=LoopOptions(
                        max_iterations=3,
                        controller_mode="pid",
                        approach_slowdown=True,
                        curve_slowdown=True,
                        recover_lost=True,
                        telemetry_sink=fh,
                    ),
                )
            sys.path.insert(0, str(REPO_ROOT / "tools"))
            import analyze_run
            import calibrate_hsv

            summary = analyze_run.summarize_telemetry(log_file)
            self.assertEqual(summary["frames"], 3)
            self.assertEqual(analyze_run.main([str(log_file)]), 0)
            self.assertEqual(analyze_run.main([str(pathlib.Path(tmpdir) / "missing.jsonl")]), 1)

            tape_img = make_tape_frame(160, bg=220)
            bg_img = make_tape_frame(None, bg=220)
            bounds = calibrate_hsv.suggest_hsv_bounds(tape_img, bg_img, roi=(146, 90, 29, 150))
            self.assertLessEqual(bounds["green_lo"][0], 60)
            img_path = pathlib.Path(tmpdir) / "tape.png"
            cv2.imwrite(str(img_path), tape_img)
            self.assertEqual(calibrate_hsv.main(["--tape", str(img_path), "--roi", "1,2,3"]), 1)
            self.assertEqual(
                calibrate_hsv.main(["--tape", str(img_path), "--roi", "146,90,29,150"]), 0
            )

    def test_main_wiring_and_no_hud_mode(self) -> None:
        cam_mock = mock.MagicMock()
        with (
            mock.patch("robot.main.Cam", return_value=cam_mock) as mock_cam_cls,
            mock.patch("robot.main.run_loop", side_effect=KeyboardInterrupt),
            mock.patch("robot.main.start_hud_server") as mock_srv,
        ):
            green_go.main(["--dry-run", "--web", "18123"])
            mock_srv.assert_called_once()
            cam_mock.close.assert_called_once()
            self.assertEqual(mock_cam_cls.call_args.kwargs["pixel_format"], "MJPG")

        with (
            mock.patch("robot.main.Cam", return_value=cam_mock) as mock_cam_cls,
            mock.patch("robot.main.run_loop", return_value=None),
            mock.patch("robot.main.start_hud_server") as mock_srv,
        ):
            green_go.main(["--dry-run", "--no-hud"])
            mock_srv.assert_not_called()
            self.assertEqual(mock_cam_cls.call_args.kwargs["pixel_format"], "YUYV")

        with self.assertRaises(SystemExit):
            green_go.main(["--dry-run", "--camera", "../evil.avi"])


if __name__ == "__main__":
    unittest.main()
