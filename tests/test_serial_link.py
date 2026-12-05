"""Serial transport validation, handshake failure, split packet, and Hypothesis fuzz tests."""

from __future__ import annotations

import types
import unittest
from unittest import mock

import green_go
from hypothesis import given, settings
from hypothesis import strategies as st
from robot import serial_link


class SerialLinkTests(unittest.TestCase):
    def test_uno_context_manager_faults_and_oserror_paths(self) -> None:
        fake_ser = mock.MagicMock()
        fake_ser.readline.side_effect = [b"PONG\n", b"OK,RESET\n"]
        fake_ser.in_waiting = 32
        fake_ser.read.return_value = b"D,14,FAULT_OBSTACLE\r\n"
        fake_serial_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=fake_ser))

        with (
            mock.patch.object(serial_link, "serial", fake_serial_mod),
            mock.patch.object(serial_link.time, "sleep", return_value=None),
            green_go.Uno(port="/dev/ttyACM0") as uno,
        ):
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

            fake_ser.readline.side_effect = OSError("reset read err")
            self.assertFalse(uno.reset_fault())
            self.assertFalse(uno.connected)
            self.assertFalse(uno.reset_fault())
            uno.connected = True

            fake_ser.write.side_effect = OSError("USB disconnected")
            uno.poll()
            self.assertFalse(uno.connected)
            self.assertEqual(uno.fault_state, "SERIAL_DISCONNECTED")
        fake_ser.close.assert_called_once()

    def test_uno_handshake_split_line_and_error_handling(self) -> None:
        with mock.patch.object(serial_link, "serial", None), self.assertRaises(SystemExit):
            green_go.Uno(port="/dev/ttyACM0")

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

        split_ser = mock.MagicMock()
        split_ser.readline.return_value = b"PONG\n"
        split_ser.in_waiting = 16
        split_ser.read.side_effect = [b"D,1", b"85,OK\r\n\r\n"]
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

            # Read OSError disconnects cleanly
            split_ser.read.side_effect = OSError("read drop")
            uno.poll()
            self.assertFalse(uno.connected)
            split_ser.close.side_effect = OSError("close err")
            uno.close()

        self.assertEqual(green_go.parse_uno_line(""), (None, None))
        self.assertEqual(green_go.parse_uno_line(123), (None, None))  # type: ignore[arg-type]
        self.assertEqual(green_go.parse_uno_line("D,9999"), (None, None))
        self.assertEqual(green_go.parse_uno_line("D," + "9" * 80), (None, None))

        bad_line_ser = mock.MagicMock()
        bad_line_ser.readline.return_value = b"PONG\n"
        bad_line_ser.in_waiting = 64
        bad_line_ser.read.return_value = b"GARBAGE\x1b[31m\x00\n" * 6
        bad_line_mod = types.SimpleNamespace(Serial=mock.MagicMock(return_value=bad_line_ser))
        with (
            mock.patch.object(serial_link, "serial", bad_line_mod),
            mock.patch.object(serial_link.time, "sleep", return_value=None),
            self.assertLogs("robot.serial", level="WARNING") as serial_logs,
        ):
            uno = green_go.Uno(port="/dev/ttyACM0")
            uno.poll()
            self.assertEqual(uno.fault_state, "SERIAL_PARSE_ERROR")
            bad_line_ser.write.assert_any_call(b"S\n")
        joined_logs = "\n".join(serial_logs.output)
        self.assertNotIn("\x1b", joined_logs)
        self.assertNotIn("\x00", joined_logs)

    def test_dummy_uno_context_manager(self) -> None:
        with green_go.DummyUno() as dummy:
            self.assertEqual(dummy.dist, 200)
            dummy.move(150, 150, 200)
            dummy.poll()
            dummy.estop()
            self.assertEqual(dummy.fault_state, "FAULT_ESTOP")
            self.assertTrue(dummy.reset_fault())

    @given(st.text(max_size=120))
    @settings(max_examples=80)
    def test_fuzz_parse_uno_line_never_crashes(self, text: str) -> None:
        dist_val, state_val = green_go.parse_uno_line(text)
        if dist_val is not None:
            self.assertGreaterEqual(dist_val, -1)
            self.assertLessEqual(dist_val, 400)
        if state_val is not None:
            self.assertTrue(2 <= len(state_val) <= 24)


if __name__ == "__main__":
    unittest.main()
