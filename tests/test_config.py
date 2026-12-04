"""Configuration validation, CLI input validators, and golden-master fixture tests."""

from __future__ import annotations

import json
import pathlib
import tempfile
import unittest

import green_go
from generate_golden import FIXTURE_PATH, build_cases
from helpers import make_tape_frame
from robot.config import (
    RobotConfig,
    load_config,
    sanitize_log_text,
    validate_camera_source,
    validate_serial_port,
)
from robot.vision import VisionTracker


class ConfigValidationTests(unittest.TestCase):
    def test_load_config_and_validation_errors(self) -> None:
        cfg = load_config()
        self.assertEqual(cfg.web_host, "127.0.0.1")
        self.assertEqual(cfg.max_pwm, 175)
        self.assertEqual(cfg.fps, 30)
        self.assertEqual(cfg.buffer_size, 1)
        self.assertEqual(cfg.pixel_format, "MJPG")

        for bad_kw in (
            {"width": 10},
            {"cmd_ms": 999},
            {"far_top": 200, "far_bot": 100},
            {"min_pwm": 200, "max_pwm": 150},
            {"web_port": 70000},
            {"fps": 0},
            {"buffer_size": 0},
            {"pixel_format": "RAW"},
            {"hud_jpeg_quality": 2},
            {"hud_min_interval_s": 0.0},
            {"approach_slowdown_cm": 5, "stop_cm": 20},
        ):
            with self.assertRaises(ValueError):
                RobotConfig(**bad_kw)

        with tempfile.TemporaryDirectory() as tmpdir:
            bad_cfg = pathlib.Path(tmpdir) / "bad_hsv.json"
            bad_cfg.write_text(
                json.dumps({"green_lo": [1, 2], "green_hi": [95, 255, 255]}), encoding="utf-8"
            )
            with self.assertRaises(ValueError):
                load_config(bad_cfg)

    def test_camera_serial_and_log_path_validators(self) -> None:
        self.assertEqual(validate_camera_source("0"), 0)
        self.assertEqual(validate_camera_source("/dev/video0"), "/dev/video0")
        self.assertEqual(
            validate_camera_source("http://127.0.0.1:8080/mjpg"), "http://127.0.0.1:8080/mjpg"
        )
        self.assertEqual(validate_camera_source("sample.mp4"), "sample.mp4")
        for bad_cam in (
            "",
            "99",
            "../evil.avi",
            "http://evil.example/cam",
            "http://127.0.0.1:8080/?q=1",
            "/dev/video0;id",
            "bad.exe",
            "0\ncmd",
        ):
            with self.assertRaises(ValueError):
                validate_camera_source(bad_cam)

        self.assertEqual(validate_serial_port("auto"), "auto")
        self.assertEqual(validate_serial_port("/dev/ttyACM0"), "/dev/ttyACM0")
        for bad_port in ("", "/etc/passwd", "COM1;rm -rf", "COM1\r\n"):
            with self.assertRaises(ValueError):
                validate_serial_port(bad_port)

        self.assertEqual(
            str(green_go.validate_log_path("logs/run.jsonl")), str(pathlib.Path("logs/run.jsonl"))
        )
        for bad_log in ("", "../evil.jsonl", "logs/run.txt", "logs/evil\n.jsonl"):
            with self.assertRaises(ValueError):
                green_go.validate_log_path(bad_log)

        self.assertEqual(sanitize_log_text("OK\nFAKE: line\r\x00"), "OK FAKE: line  ")

    def test_golden_master_fixture_matches_generator(self) -> None:
        expected_cases = json.loads(FIXTURE_PATH.read_text(encoding="utf-8"))
        self.assertEqual(expected_cases, build_cases())
        cfg = RobotConfig()
        tracker = VisionTracker(cfg)
        for case in expected_cases:
            found, err, _, conf = tracker.detect(make_tape_frame(case["cx"]))
            mode, act, status, _ = green_go.step_fsm(
                "GO", 2 if found else 0, err, 0.0, None, cfg=cfg
            )
            self.assertEqual(found, case["found"], case["name"])
            self.assertAlmostEqual(err, case["err"], places=5, msg=case["name"])
            self.assertAlmostEqual(conf, case["conf"], places=2, msg=case["name"])
            self.assertEqual(mode, case["mode"], msg=case["name"])
            self.assertEqual(list(act) if act else None, case["action"], msg=case["name"])
            self.assertEqual(status, case["status"], msg=case["name"])


if __name__ == "__main__":
    unittest.main()
