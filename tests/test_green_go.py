"""Automated unit, property-fuzzing, config, security, and HUD server tests."""

from __future__ import annotations

import json
import pathlib
import sys
import tempfile
import threading
import time
import types
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from unittest import mock

import cv2
import numpy as np
from hypothesis import given, settings
from hypothesis import strategies as st

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "pi"))

import green_go  # noqa: E402
from robot import serial_link  # noqa: E402
from robot.config import RobotConfig, load_config, validate_camera_source, validate_serial_port  # noqa: E402
from robot.control import PidController  # noqa: E402
from robot.hud import STATE, start_hud_server  # noqa: E402
from robot.main import run_loop  # noqa: E402
from robot.vision import VisionTracker  # noqa: E402


def make_tape_frame(tape_cx: int | None = None, bg: int = 235) -> np.ndarray:
    """Build a synthetic 320x240 BGR frame with optional vertical green tape."""
    frame = np.full((green_go.H, green_go.W, 3), bg, dtype=np.uint8)
    if tape_cx is not None:
        x0 = max(0, int(tape_cx - 14))
        x1 = min(green_go.W, int(tape_cx + 15))
        frame[:, x0:x1] = (40, 200, 40)
    return frame


class VisionAndControlTests(unittest.TestCase):
    def test_config_validation_and_cli_validators(self) -> None:
        cfg = load_config()
        self.assertEqual(cfg.web_host, "127.0.0.1")
        self.assertEqual(cfg.max_pwm, 175)
        with self.assertRaises(ValueError):
            RobotConfig(width=10)
        with self.assertRaises(ValueError):
            RobotConfig(cmd_ms=999)
        with self.assertRaises(ValueError):
            RobotConfig(far_top=200, far_bot=100)
        with self.assertRaises(ValueError):
            RobotConfig(min_pwm=200, max_pwm=150)
        with self.assertRaises(ValueError):
            RobotConfig(web_port=70000)

        self.assertEqual(validate_camera_source("0"), 0)
        self.assertEqual(validate_camera_source("/dev/video0"), "/dev/video0")
        self.assertEqual(
            validate_camera_source("http://127.0.0.1:8080/mjpg"), "http://127.0.0.1:8080/mjpg"
        )
        for bad_cam in (
            "",
            "99",
            "../evil.avi",
            "http://evil.example/cam",
            "http://127.0.0.1:8080/?q=1",
            "/dev/video0;id",
        ):
            with self.assertRaises(ValueError):
                validate_camera_source(bad_cam)

        with self.assertRaises(ValueError):
            start_hud_server(8080, host="0.0.0.0", token=None)
        with (
            mock.patch("robot.hud.ThreadingHTTPServer", side_effect=OSError("Address in use")),
            self.assertRaises(SystemExit),
        ):
            start_hud_server(8080, host="127.0.0.1")

        self.assertEqual(validate_serial_port("auto"), "auto")
        self.assertEqual(validate_serial_port("/dev/ttyACM0"), "/dev/ttyACM0")
        for bad_port in ("", "/etc/passwd", "COM1;rm -rf"):
            with self.assertRaises(ValueError):
                validate_serial_port(bad_port)
        self.assertEqual(
            str(green_go.validate_log_path("logs/run.jsonl")), str(pathlib.Path("logs/run.jsonl"))
        )
        for bad_log in ("", "../evil.jsonl", "logs/run.txt"):
            with self.assertRaises(ValueError):
                green_go.validate_log_path(bad_log)

    def test_clamp_and_ramp_pwm(self) -> None:
        self.assertEqual(green_go.clamp_pwm(0), 0)
        self.assertEqual(green_go.clamp_pwm(45), green_go.MIN_PWM)
        self.assertEqual(green_go.clamp_pwm(-45), -green_go.MIN_PWM)
        self.assertEqual(green_go.clamp_pwm(160), 160)
        self.assertEqual(green_go.clamp_pwm(999), green_go.MAX_PWM)
        self.assertEqual(green_go.clamp_pwm(-999), -green_go.MAX_PWM)

        self.assertEqual(green_go.ramp_pwm(150, -150), 0)
        self.assertEqual(green_go.ramp_pwm(0, 170), green_go.MIN_PWM)
        self.assertEqual(green_go.ramp_pwm(130, 175, max_step=25), 155)
        self.assertEqual(green_go.ramp_pwm(150, 0), 0)

    def test_pid_controller_and_anti_windup(self) -> None:
        pid = green_go.PidController(kp=0.3, ki=0.1, kd=0.1, integral_limit=10.0)
        out1 = pid.update(20.0, dt=0.1)
        self.assertAlmostEqual(out1, 0.3 * 20.0 + 0.1 * 2.0, places=3)
        for _ in range(50):
            pid.update(50.0, dt=0.1)
        self.assertLessEqual(pid.integral, 10.0)
        pid.reset()
        self.assertEqual(pid.integral, 0.0)
        self.assertIsNone(pid.prev_err)

    def test_find_tape_blank_aligned_shifted_and_lighting(self) -> None:
        found_blank, err_blank, _ = green_go.find_tape(make_tape_frame(None))
        self.assertFalse(found_blank)
        self.assertEqual(err_blank, 0.0)

        for bg in (120, 235):
            found_c, err_c, _, conf = green_go.find_tape_detailed(
                make_tape_frame(green_go.W // 2, bg=bg)
            )
            self.assertTrue(found_c)
            self.assertLess(abs(err_c), 2.0)
            self.assertGreater(conf, 0.8)

        found_right, err_right, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 + 75))
        self.assertTrue(found_right)
        self.assertGreater(err_right, 65.0)

        found_left, err_left, _ = green_go.find_tape(make_tape_frame(green_go.W // 2 - 75))
        self.assertTrue(found_left)
        self.assertLess(err_left, -65.0)

        # VIS-1: 640x480 camera frame must be scaled, not top-left cropped
        big = np.full((480, 640, 3), 235, dtype=np.uint8)
        big[:, 306:335] = (40, 200, 40)
        found_big, err_big, _ = green_go.find_tape(big)
        self.assertTrue(found_big)
        self.assertLess(abs(err_big), 2.5)

    def test_find_tape_ignores_stray_reflection(self) -> None:
        frame = make_tape_frame(green_go.W // 2)
        frame[green_go.NEAR_TOP + 10 : green_go.NEAR_TOP + 22, 298:312] = (40, 200, 40)
        found, err, _ = green_go.find_tape(frame)
        self.assertTrue(found)
        self.assertLess(abs(err), 3.0)

        tracker = VisionTracker()
        found_nomask, err_nomask, mask_none, conf_nomask = tracker.detect(
            frame, copy_full_mask=False
        )
        self.assertTrue(found_nomask)
        self.assertIsNone(mask_none)
        self.assertLess(abs(err_nomask), 3.0)
        self.assertGreater(conf_nomask, 0.7)

    def test_find_tape_partial_band_and_dummy_uno(self) -> None:
        frame = make_tape_frame(None)
        cx = green_go.W // 2 + 40
        frame[green_go.NEAR_TOP : green_go.NEAR_BOT, cx - 14 : cx + 15] = (40, 200, 40)
        found, err, _, conf = green_go.find_tape_detailed(frame)
        self.assertTrue(found)
        self.assertAlmostEqual(err, 40.0, delta=1.5)
        self.assertLessEqual(conf, 0.7)

        dummy = green_go.DummyUno()
        self.assertEqual(dummy.dist, 200)
        self.assertEqual(dummy.fault_state, "OK")
        dummy.move(150, 150, 200)
        dummy.poll()
        dummy.estop()
        self.assertEqual(dummy.fault_state, "FAULT_ESTOP")
        self.assertTrue(dummy.reset_fault())
        dummy.close()

    def test_find_tape_none_or_empty_and_step_fsm_transitions(self) -> None:
        found_none, err_none, mask_none = green_go.find_tape(None)
        self.assertFalse(found_none)
        self.assertEqual(err_none, 0.0)
        self.assertIsNone(mask_none)

        mode, act, status, _ = green_go.step_fsm("GO", 1, 0.0, 0.0)
        self.assertEqual((mode, act, status), ("GO", ("STOP",), "NO GREEN - STOPPED"))

        mode, act, status, slp = green_go.step_fsm("GO", 2, 10.0, 0.0)
        self.assertEqual(mode, "GO")
        self.assertIsNotNone(act)
        assert act is not None
        self.assertEqual(act[0], "MOVE")
        self.assertIn("ON TAPE - FORWARD", status)
        self.assertEqual(slp, 0.0)

        mode, act, status, _ = green_go.step_fsm("GO", 3, 45.0, 0.0)
        self.assertEqual((mode, act), ("RECENTRE", ("STOP",)))
        self.assertIn("OFF CENTRE", status)

        mode, act, status, slp = green_go.step_fsm("RECENTRE", 3, 45.0, 1.0)
        self.assertEqual(mode, "RECENTRE")
        self.assertEqual(act, ("MOVE", green_go.PIVOT_PWM, -green_go.PIVOT_PWM, 71))
        self.assertIn("NUDGE", status)
        self.assertGreater(slp, 0.35)

        mode, act, status, _ = green_go.step_fsm("RECENTRE", 3, 10.0, 1.5)
        self.assertEqual((mode, act), ("GO", None))
        self.assertIn("CENTRED", status)

        mode, act, status, _ = green_go.step_fsm("RECENTRE", 3, 45.0, 13.0)
        self.assertEqual((mode, act, status), ("RECENTRE", ("STOP",), "CANNOT RECENTRE - STOPPED"))

    def test_render_mjpeg_status_auth_ratelimit_and_404(self) -> None:
        frame = make_tape_frame(green_go.W // 2)
        found, err, mask, conf = green_go.find_tape_detailed(frame)
        self.assertTrue(found)

        green_go.STATE.update(
            {
                "frame": frame,
                "mask": mask,
                "err": err,
                "confidence": conf,
                "status": "ON TAPE - FORWARD error=+0",
                "dist": 85,
                "fault": "OK",
                "pwm_l": 150,
                "pwm_r": 150,
                "connected": True,
            }
        )
        jpg = green_go.render()
        self.assertIsNotNone(jpg)
        assert jpg is not None
        self.assertTrue(jpg.startswith(b"\xff\xd8"))

        test_tok = "secret123"
        green_go.Handler.auth_token = test_tok
        green_go.Handler._ip_conns.clear()
        ThreadingHTTPServer.daemon_threads = True
        srv = ThreadingHTTPServer(("127.0.0.1", 0), green_go.Handler)
        port = srv.server_address[1]
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        try:
            with self.assertRaises(urllib.error.HTTPError) as unauth:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/status.json", timeout=3)
            self.assertEqual(unauth.exception.code, 401)
            unauth.exception.close()

            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/status.json",
                headers={"Authorization": f"Bearer {test_tok}"},
            )
            with urllib.request.urlopen(req, timeout=3) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("X-Content-Type-Options"), "nosniff")
                self.assertEqual(resp.headers.get("X-Frame-Options"), "DENY")
                data = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(data["dist_cm"], 85)
                self.assertEqual(data["fault"], "OK")

            # Query-string ?token= must be rejected to prevent secret leakage in logs/URLs
            with self.assertRaises(urllib.error.HTTPError) as query_tok_err:
                urllib.request.urlopen(f"http://127.0.0.1:{port}/?token={test_tok}", timeout=3)
            self.assertEqual(query_tok_err.exception.code, 401)
            query_tok_err.exception.close()

            hdr_auth = {"X-HUD-Token": test_tok}
            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/", headers=hdr_auth), timeout=3
            ) as resp:
                self.assertEqual(resp.status, 200)
                self.assertIn("style-src 'self'", resp.headers.get("Content-Security-Policy", ""))
                self.assertIn("/stream", resp.read().decode("utf-8"))

            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/hud.css", headers=hdr_auth),
                timeout=3,
            ) as resp:
                self.assertEqual(resp.status, 200)
                self.assertIn("max-width:960px", resp.read().decode("utf-8"))

            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/stream", headers=hdr_auth),
                timeout=3,
            ) as resp:
                chunk = resp.read(4096)
                self.assertIn(b"Content-Type: image/jpeg", chunk)
                self.assertIn(b"\xff\xd8", chunk)

            with urllib.request.urlopen(
                urllib.request.Request(f"http://127.0.0.1:{port}/status.json", headers=hdr_auth),
                timeout=3,
            ) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.headers.get("Cache-Control"), "no-store")

            head_req = urllib.request.Request(
                f"http://127.0.0.1:{port}/status.json", headers=hdr_auth, method="HEAD"
            )
            with urllib.request.urlopen(head_req, timeout=3) as resp:
                self.assertEqual(resp.status, 200)
                self.assertEqual(resp.read(), b"")

            post_req = urllib.request.Request(
                f"http://127.0.0.1:{port}/status.json",
                headers=hdr_auth,
                data=b"{}",
                method="POST",
            )
            with self.assertRaises(urllib.error.HTTPError) as m405:
                urllib.request.urlopen(post_req, timeout=3)
            self.assertEqual(m405.exception.code, 405)
            m405.exception.close()

            with self.assertRaises(urllib.error.HTTPError) as ctx:
                urllib.request.urlopen(
                    urllib.request.Request(f"http://127.0.0.1:{port}/unknown", headers=hdr_auth),
                    timeout=3,
                )
            self.assertEqual(ctx.exception.code, 404)
            ctx.exception.close()

            # Rate-limit check when IP connection table is above cap
            green_go.Handler._ip_conns["127.0.0.1"] = 99
            with self.assertRaises(urllib.error.HTTPError) as rl:
                urllib.request.urlopen(
                    urllib.request.Request(
                        f"http://127.0.0.1:{port}/status.json", headers=hdr_auth
                    ),
                    timeout=3,
                )
            self.assertEqual(rl.exception.code, 429)
            rl.exception.close()
        finally:
            green_go.Handler._ip_conns.clear()
            green_go.Handler.auth_token = None
            srv.shutdown()
            srv.server_close()

    def test_uno_serial_protocol_faults_and_disconnect(self) -> None:
        fake_ser = mock.MagicMock()
        fake_ser.readline.side_effect = [b"PONG\n", b"OK,RESET\n"]
        fake_ser.in_waiting = 32
        fake_ser.read.return_value = b"D,14,FAULT_OBSTACLE\r\n"
        fake_serial_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=fake_ser))

        with (
            mock.patch.object(serial_link, "serial", fake_serial_mod),
            mock.patch.object(serial_link.time, "sleep", return_value=None),
        ):
            uno = green_go.Uno(port="/dev/ttyACM0")
            fake_ser.write.assert_any_call(b"P\n")
            uno.move(40, 260, 150)
            fake_ser.write.assert_any_call(b"M,130,175,150\n")
            uno.move(150, 150, 9999)
            fake_ser.write.assert_any_call(b"M,150,150,500\n")
            uno.move(150, 150, -5)
            fake_ser.write.assert_any_call(b"M,150,150,1\n")
            uno.poll()
            self.assertEqual(uno.dist, 14)
            self.assertEqual(uno.fault_state, "FAULT_OBSTACLE")
            self.assertTrue(uno.reset_fault())
            self.assertEqual(uno.fault_state, "OK")
            uno.estop()
            self.assertEqual(uno.fault_state, "FAULT_ESTOP")

            fake_ser.write.side_effect = OSError("USB disconnected")
            uno.poll()
            self.assertFalse(uno.connected)
            self.assertEqual(uno.fault_state, "SERIAL_DISCONNECTED")
            uno.close()
            fake_ser.close.assert_called_once()

    def test_uno_handshake_failure_and_split_line_buffering(self) -> None:
        # SER-1: Missing PONG must fail closed with SystemExit and close port
        bad_ser = mock.MagicMock()
        bad_ser.readline.return_value = b""
        bad_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=bad_ser))
        with (
            mock.patch.object(serial_link, "serial", bad_mod),
            mock.patch.object(serial_link.time, "sleep", return_value=None),
        ):
            with self.assertRaises(SystemExit):
                green_go.Uno(port="/dev/ttyACM0")
            bad_ser.close.assert_called_once()

        # SER-2: Split 'D,185,OK\r\n' across two reads must not misparse 'D,1' as dist=1 cm
        split_ser = mock.MagicMock()
        split_ser.readline.return_value = b"PONG\n"
        split_ser.in_waiting = 16
        split_ser.read.side_effect = [b"D,1", b"85,OK\r\n"]
        split_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=split_ser))
        with (
            mock.patch.object(serial_link, "serial", split_mod),
            mock.patch.object(serial_link.time, "sleep", return_value=None),
        ):
            uno = green_go.Uno(port="/dev/ttyACM0")
            uno.poll()
            self.assertEqual(uno.dist, 200)
            uno.poll()
            self.assertEqual(uno.dist, 185)

        # A2: Oversized lines ignored; repeated malformed lines trigger safe stop
        self.assertEqual(green_go.parse_uno_line("D," + "9" * 80), (None, None))
        bad_line_ser = mock.MagicMock()
        bad_line_ser.readline.return_value = b"PONG\n"
        bad_line_ser.in_waiting = 64
        bad_line_ser.read.return_value = b"GARBAGE\n" * 6
        bad_line_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=bad_line_ser))
        with (
            mock.patch.object(serial_link, "serial", bad_line_mod),
            mock.patch.object(serial_link.time, "sleep", return_value=None),
        ):
            uno = green_go.Uno(port="/dev/ttyACM0")
            uno.poll()
            self.assertEqual(uno.fault_state, "SERIAL_PARSE_ERROR")
            bad_line_ser.write.assert_any_call(b"S\n")

    def test_parse_args_and_cam_reads_video_file(self) -> None:
        args = green_go.parse_args(["--dry-run", "--web", "9090", "--hud-token", "abc"])
        self.assertTrue(args.dry_run)
        self.assertEqual(args.web, 9090)
        self.assertEqual(args.token, "abc")
        args_alias = green_go.parse_args(["--hud-host", "127.0.0.1", "--hud-port", "8181"])
        self.assertEqual(args_alias.host, "127.0.0.1")
        self.assertEqual(args_alias.web, 8181)

        with tempfile.TemporaryDirectory() as tmpdir:
            vid_path = pathlib.Path(tmpdir) / "test.avi"
            fourcc = cv2.VideoWriter_fourcc(*"MJPG")  # type: ignore[attr-defined]
            writer = cv2.VideoWriter(str(vid_path), fourcc, 15.0, (green_go.W, green_go.H))
            self.assertTrue(writer.isOpened())
            for _ in range(10):
                writer.write(make_tape_frame(green_go.W // 2))
            writer.release()

            cam = green_go.Cam(str(vid_path))
            try:
                frame = None
                for _ in range(40):
                    frame, _ = cam.read()
                    if frame is not None:
                        break
                    time.sleep(0.02)
                self.assertIsNotNone(frame)
                found, err, _ = green_go.find_tape(frame)
                self.assertTrue(found)
                self.assertLess(abs(err), 2.0)
            finally:
                cam.close()

    def test_controller_run_loop_branches(self) -> None:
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
                    (None, 0.0),  # NO FRAME
                    (f_center, 100.0),  # green_count=1 -> NO GREEN
                    (f_center, 100.03),  # green_count=2 -> ON TAPE FORWARD
                    (f_blank, 100.06),  # miss_streak=1 -> LINE GAP HOLD
                    (f_center, 100.09),  # green_count=3 -> ON TAPE FORWARD
                    (f_right, 100.12),  # OFF CENTRE -> RECENTRE
                    (f_right, 100.15),  # NUDGE
                    (f_center, 100.18),  # CENTRED - RESUMING
                    (f_center, 100.21),  # OBSTACLE (dist=10)
                    (f_center, 100.24),  # SENSOR FAULT (dist=-1)
                    (f_center, 100.27),  # ARDUINO FAULT_OBSTACLE
                    (f_center, 100.30),  # SERIAL DISCONNECTED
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
                self.polls = 0

            def poll(self) -> None:
                self.polls += 1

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

        # Stale camera frame (> 0.5 s) -> stop
        class StaleCam:
            def read(self) -> tuple[np.ndarray | None, float]:
                return f_center, 100.0

        stale_uno = FakeUno()
        with (
            mock.patch("robot.main.time.sleep", return_value=None),
            mock.patch("robot.main.time.monotonic", side_effect=[100.6, 100.7]),
        ):
            run_loop(StaleCam(), stale_uno, tracker, pid, cfg, max_iterations=1)
            self.assertIn("NO FRAME", STATE["status"])
            self.assertGreaterEqual(stale_uno.stops, 1)

        # Exercise main() wiring and KeyboardInterrupt clean shutdown
        with (
            mock.patch("robot.main.Cam", return_value=cam),
            mock.patch("robot.main.run_loop", side_effect=KeyboardInterrupt),
            mock.patch("robot.main.start_hud_server") as mock_srv,
        ):
            cam.close = mock.MagicMock()  # type: ignore[attr-defined]
            green_go.main(["--dry-run", "--web", "18123"])
            mock_srv.assert_called_once()
            cam.close.assert_called_once()


class PropertyFuzzTests(unittest.TestCase):
    @given(st.text(max_size=120))
    @settings(max_examples=80)
    def test_fuzz_parse_uno_line_never_crashes(self, text: str) -> None:
        dist_val, state_val = green_go.parse_uno_line(text)
        if dist_val is not None:
            self.assertGreaterEqual(dist_val, -1)
            self.assertLessEqual(dist_val, 400)
        if state_val is not None:
            self.assertTrue(2 <= len(state_val) <= 24)

    @given(st.integers(-1000, 1000), st.integers(-1000, 1000))
    @settings(max_examples=80)
    def test_fuzz_clamp_and_ramp_invariants(self, prev: int, target: int) -> None:
        c = green_go.clamp_pwm(target)
        self.assertLessEqual(abs(c), green_go.MAX_PWM)
        if c != 0:
            self.assertGreaterEqual(abs(c), green_go.MIN_PWM)
        r = green_go.ramp_pwm(prev, target)
        self.assertLessEqual(abs(r), green_go.MAX_PWM)
        if prev != 0 and target != 0 and (prev > 0) != (target > 0):
            self.assertEqual(r, 0)


class GoldenMasterTests(unittest.TestCase):
    def test_golden_master_behavior(self) -> None:
        fixture = REPO_ROOT / "tests" / "fixtures" / "golden_master.json"
        expected_cases = json.loads(fixture.read_text(encoding="utf-8"))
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


class SmartDecisionAndFeaturesTests(unittest.TestCase):
    def test_decision_explainable_and_optin_flags(self) -> None:
        cfg = RobotConfig()
        base_ctx = green_go.DecisionContext(
            connected=True,
            fault_state="OK",
            frame_valid=True,
            frame_age_s=0.03,
            green_count=3,
            found=True,
            error_px=10.0,
            confidence=0.95,
            dist_cm=40,
            filtered_dist_cm=40,
            mode="GO",
            recentre_elapsed_s=0.0,
            cfg=cfg,
        )
        d_norm = green_go.decide(base_ctx)
        self.assertIn("FOLLOW", d_norm.reason)
        self.assertAlmostEqual(d_norm.left, cfg.forward_pwm + cfg.pid.kp * 10.0)

        # F4: Approach slowdown scales forward speed between 60 cm and 20 cm
        slow_ctx = green_go.DecisionContext(**{**base_ctx.__dict__, "approach_slowdown": True})
        d_slow = green_go.decide(slow_ctx)
        self.assertIn("SLOWDOWN", d_slow.reason)
        self.assertLess(d_slow.left, d_norm.left)

        # F5: Opt-in line-lost recovery turns toward last known error sign
        rec_ctx = green_go.DecisionContext(
            **{
                **base_ctx.__dict__,
                "found": False,
                "green_count": 0,
                "last_known_err": -45.0,
                "recover_lost": True,
                "recover_elapsed_s": 0.4,
            }
        )
        d_rec = green_go.decide(rec_ctx)
        self.assertEqual(d_rec.next_mode, "RECOVER")
        self.assertLess(d_rec.left, 0)
        self.assertGreater(d_rec.right, 0)
        self.assertIn("turning left", d_rec.reason)

    def test_ultrasonic_filter_and_lighting_warning(self) -> None:
        filt = green_go.UltrasonicFilter(window=5, stop_cm=20, hysteresis_cm=3)
        for v in (100, 12, 95, 90, 92):
            med = filt.update(v)
        self.assertEqual(med, 92)
        self.assertFalse(filt.blocked)
        for v in (15, 16, 17):
            filt.update(v)
        self.assertTrue(filt.blocked)
        # Hysteresis keeps blocked=True at 21 cm until >= 23 cm
        for _ in range(5):
            filt.update(21)
        self.assertTrue(filt.blocked)
        for _ in range(5):
            filt.update(24)
        self.assertFalse(filt.blocked)
        self.assertEqual(filt.update(-1), -1)
        self.assertTrue(filt.blocked)

        # F6: Lighting-quality warning on dark frame (warning only)
        tracker = VisionTracker()
        dark = make_tape_frame(None, bg=10)
        found, _, _, _ = tracker.detect(dark)
        self.assertFalse(found)
        self.assertEqual(tracker.last_lighting_warning, "LOW CONFIDENCE")

    def test_pid_lpf_and_calibrate_hsv_tool(self) -> None:
        pid = PidController(kp=0.3, ki=0.05, kd=0.1, integral_limit=5.0, deriv_alpha=0.5)
        u1 = pid.update(20.0, dt=0.1)
        u2 = pid.update(10.0, dt=0.1)  # Error shrinking -> negative derivative
        self.assertLess(u2, u1)
        pid.reset()
        self.assertEqual(pid.filtered_deriv, 0.0)

        sys.path.insert(0, str(REPO_ROOT / "tools"))
        import calibrate_hsv

        tape_img = make_tape_frame(160, bg=220)
        bg_img = make_tape_frame(None, bg=220)
        bounds = calibrate_hsv.suggest_hsv_bounds(tape_img, bg_img, roi=(146, 90, 29, 150))
        self.assertLessEqual(bounds["green_lo"][0], 60)
        self.assertGreaterEqual(bounds["green_hi"][0], 60)

        # Cover recentre timeout reason, HUD cache/empty frame, and PID run_loop mode
        cfg = RobotConfig(settle_s=0.0, line_loss_grace_frames=1)
        to_dec = green_go.decide(
            green_go.DecisionContext(
                connected=True,
                fault_state="OK",
                frame_valid=True,
                frame_age_s=0.02,
                green_count=3,
                found=True,
                error_px=45.0,
                confidence=0.9,
                dist_cm=85,
                filtered_dist_cm=85,
                mode="RECENTRE",
                recentre_elapsed_s=13.0,
                cfg=cfg,
            )
        )
        self.assertIn("timed out", to_dec.reason)

        # HUD render edge cases: frame is None & min_interval_s cache hit
        self.assertIsNone(
            green_go.render(
                {
                    "frame": None,
                    "mask": None,
                    "err": 0.0,
                    "confidence": 0.0,
                    "status": "",
                    "reason": "",
                    "lighting_warning": "",
                    "dist": -1,
                    "fault": "OK",
                    "pwm_l": 0,
                    "pwm_r": 0,
                    "connected": False,
                }
            )
        )
        f_ok = make_tape_frame(160)
        green_go.STATE["frame"] = f_ok
        jpg1 = green_go.render(min_interval_s=0.0)
        jpg2 = green_go.render(min_interval_s=60.0)
        self.assertIsNotNone(jpg1)
        self.assertEqual(jpg1, jpg2)

        # Exercise PID mode inside run_loop with read_if_new
        class PidCam:
            def __init__(self) -> None:
                self.t = 200.0

            def read_if_new(self, last_stamp: float) -> tuple[np.ndarray, float, bool]:
                self.t += 0.03
                return f_ok, self.t, self.t != last_stamp

        pid_uno = mock.MagicMock()
        pid_uno.dist = 85
        pid_uno.fault_state = "OK"
        pid_uno.connected = True
        with tempfile.TemporaryDirectory() as tmpdir:
            log_file = pathlib.Path(tmpdir) / "run.jsonl"
            with (
                mock.patch("robot.main.time.sleep", return_value=None),
                mock.patch(
                    "robot.main.time.monotonic", side_effect=[200.1 + i * 0.03 for i in range(10)]
                ),
                log_file.open("w", encoding="utf-8") as fh,
            ):
                run_loop(
                    PidCam(),
                    pid_uno,
                    VisionTracker(cfg),
                    PidController(0.28, 0.015, 0.08),
                    cfg,
                    max_iterations=3,
                    controller_mode="pid",
                    approach_slowdown=True,
                    curve_slowdown=True,
                    recover_lost=True,
                    telemetry_sink=fh,
                )
                self.assertGreaterEqual(pid_uno.move.call_count, 1)

            sys.path.insert(0, str(REPO_ROOT / "tools"))
            import analyze_run

            summary = analyze_run.summarize_telemetry(log_file)
            self.assertEqual(summary["frames"], 3)

        # Curve preview slowdown unit check + VisionTracker.last_curvature_px
        curved_frame = make_tape_frame(None)
        curved_frame[cfg.near_top : cfg.near_bot, 146:175] = (40, 200, 40)
        curved_frame[cfg.far_top : cfg.far_bot, 186:215] = (40, 200, 40)
        tracker = VisionTracker(cfg)
        found_cv, _, _, _ = tracker.detect(curved_frame)
        self.assertTrue(found_cv)
        self.assertGreater(tracker.last_curvature_px, 30.0)
        curve_dec = green_go.decide(
            green_go.DecisionContext(
                connected=True,
                fault_state="OK",
                frame_valid=True,
                frame_age_s=0.02,
                green_count=3,
                found=True,
                error_px=12.0,
                confidence=0.95,
                dist_cm=85,
                filtered_dist_cm=85,
                mode="GO",
                recentre_elapsed_s=0.0,
                curvature_px=tracker.last_curvature_px,
                curve_slowdown=True,
                cfg=cfg,
            )
        )
        self.assertIn("SLOWDOWN", curve_dec.reason)
        self.assertLess(curve_dec.left, cfg.forward_pwm + cfg.pid.kp * 12.0)


if __name__ == "__main__":
    unittest.main()
