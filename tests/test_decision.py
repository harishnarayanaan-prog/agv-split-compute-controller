"""Unit and property fuzz tests for PID control, PWM clamping, ultrasonic filter, and decide()."""

from __future__ import annotations

import unittest

import green_go
from hypothesis import HealthCheck, given, settings
from hypothesis import strategies as st
from robot.config import RobotConfig
from robot.control import PidController


class ControlAndDecisionTests(unittest.TestCase):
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

    def test_pid_controller_and_lpf(self) -> None:
        pid = PidController(kp=0.3, ki=0.05, kd=0.1, integral_limit=5.0, deriv_alpha=0.5)
        u1 = pid.update(20.0, dt=0.1)
        u2 = pid.update(10.0, dt=0.1)
        self.assertLess(u2, u1)
        for _ in range(50):
            pid.update(50.0, dt=0.1)
        self.assertLessEqual(pid.integral, 5.0)
        pid.reset()
        self.assertEqual(pid.integral, 0.0)
        self.assertIsNone(pid.prev_err)
        self.assertEqual(pid.filtered_deriv, 0.0)

    def test_step_fsm_transitions(self) -> None:
        self.assertEqual(
            green_go.step_fsm("GO", 1, 0.0, 0.0)[:3], ("GO", ("STOP",), "NO GREEN - STOPPED")
        )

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

    def test_decision_safety_slowdown_recentre_and_recover(self) -> None:
        cfg = RobotConfig()
        base_kw = {
            "connected": True,
            "fault_state": "OK",
            "frame_valid": True,
            "frame_age_s": 0.03,
            "green_count": 3,
            "found": True,
            "error_px": 10.0,
            "confidence": 0.95,
            "dist_cm": 40,
            "filtered_dist_cm": 40,
            "mode": "GO",
            "recentre_elapsed_s": 0.0,
            "cfg": cfg,
        }
        d_norm = green_go.decide(green_go.DecisionContext(**base_kw))
        self.assertIn("FOLLOW", d_norm.reason)
        self.assertAlmostEqual(d_norm.left, cfg.forward_pwm + cfg.pid.kp * 10.0)

        d_slow = green_go.decide(green_go.DecisionContext(**{**base_kw, "approach_slowdown": True}))
        self.assertIn("SLOWDOWN", d_slow.reason)
        self.assertLess(d_slow.left, d_norm.left)

        d_curve = green_go.decide(
            green_go.DecisionContext(
                **{
                    **base_kw,
                    "dist_cm": 85,
                    "filtered_dist_cm": 85,
                    "curvature_px": 30.0,
                    "curve_slowdown": True,
                }
            )
        )
        self.assertIn("SLOWDOWN", d_curve.reason)
        self.assertLess(d_curve.left, d_norm.left)

        d_rec_left = green_go.decide(
            green_go.DecisionContext(
                **{
                    **base_kw,
                    "found": False,
                    "green_count": 0,
                    "last_known_err": -45.0,
                    "recover_lost": True,
                    "recover_elapsed_s": 0.4,
                }
            )
        )
        self.assertEqual(d_rec_left.next_mode, "RECOVER")
        self.assertLess(d_rec_left.left, 0)
        self.assertIn("turning left", d_rec_left.reason)

        # Recover expired -> stop with confirmation reason
        d_rec_exp = green_go.decide(
            green_go.DecisionContext(
                **{
                    **base_kw,
                    "found": False,
                    "green_count": 0,
                    "last_known_err": 45.0,
                    "recover_lost": True,
                    "recover_elapsed_s": 3.0,
                }
            )
        )
        self.assertEqual(d_rec_exp.action, ("STOP",))

        # Recentre active & timeout paths
        d_rc = green_go.decide(
            green_go.DecisionContext(
                **{**base_kw, "mode": "RECENTRE", "error_px": 45.0, "recentre_elapsed_s": 1.0}
            )
        )
        self.assertIn("RECENTRE:", d_rc.reason)
        d_to = green_go.decide(
            green_go.DecisionContext(
                **{**base_kw, "mode": "RECENTRE", "error_px": 45.0, "recentre_elapsed_s": 13.0}
            )
        )
        self.assertIn("timed out", d_to.reason)

    def test_ultrasonic_filter_median_and_hysteresis(self) -> None:
        filt = green_go.UltrasonicFilter(window=5, stop_cm=20, hysteresis_cm=3)
        for v in (100, 12, 95, 90, 92):
            med = filt.update(v)
        self.assertEqual(med, 92)
        self.assertFalse(filt.blocked)
        for v in (15, 16, 17):
            filt.update(v)
        self.assertTrue(filt.blocked)
        for v in (21, 21, 21):
            filt.update(v)
        self.assertTrue(filt.blocked)
        for v in (25, 25, 25):
            filt.update(v)
        self.assertFalse(filt.blocked)
        self.assertEqual(filt.update(-1), -1)
        self.assertTrue(filt.blocked)

    @given(st.integers(-1000, 1000), st.integers(-1000, 1000))
    @settings(max_examples=80, suppress_health_check=[HealthCheck.differing_executors])
    def test_fuzz_clamp_and_ramp_invariants(self, prev: int, target: int) -> None:
        c = green_go.clamp_pwm(target)
        self.assertLessEqual(abs(c), green_go.MAX_PWM)
        if c != 0:
            self.assertGreaterEqual(abs(c), green_go.MIN_PWM)
        r = green_go.ramp_pwm(prev, target)
        self.assertLessEqual(abs(r), green_go.MAX_PWM)
        if prev != 0 and target != 0 and (prev > 0) != (target > 0):
            self.assertEqual(r, 0)


if __name__ == "__main__":
    unittest.main()
