"""Cross-language Python <-> JavaScript simulator parity and syntax checks."""

from __future__ import annotations

import json
import pathlib
import shutil
import subprocess
import unittest

from robot.config import RobotConfig
from robot.control import clamp_pwm, ramp_pwm
from robot.decision import DecisionContext, decide

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
WEB_APP_JS = REPO_ROOT / "web" / "app.js"
CONSTANTS_JSON = REPO_ROOT / "web" / "robot_constants.json"
NODE_BIN = shutil.which("node")


class JavaScriptParityTests(unittest.TestCase):
    def test_robot_constants_json_matches_robot_config(self) -> None:
        cfg = RobotConfig()
        data = json.loads(CONSTANTS_JSON.read_text(encoding="utf-8"))
        self.assertEqual(data["width"], cfg.width)
        self.assertEqual(data["height"], cfg.height)
        self.assertEqual(data["nearTop"], cfg.near_top)
        self.assertEqual(data["nearBot"], cfg.near_bot)
        self.assertEqual(data["farTop"], cfg.far_top)
        self.assertEqual(data["farBot"], cfg.far_bot)
        self.assertEqual(data["outTolPx"], cfg.out_tol_px)
        self.assertEqual(data["inTolPx"], cfg.in_tol_px)
        self.assertEqual(data["forwardPwm"], cfg.forward_pwm)
        self.assertEqual(data["maxPwm"], cfg.max_pwm)
        self.assertEqual(data["minPwm"], cfg.min_pwm)
        self.assertEqual(data["pivotPwm"], cfg.pivot_pwm)
        self.assertEqual(data["maxPwmStep"], cfg.max_pwm_step)
        self.assertEqual(data["steerGain"], cfg.pid.kp)
        self.assertEqual(data["stopCm"], cfg.stop_cm)
        self.assertEqual(data["approachSlowdownCm"], cfg.approach_slowdown_cm)
        self.assertEqual(data["curvatureThresholdPx"], cfg.curvature_threshold_px)
        self.assertEqual(data["curveSlowdownFactor"], cfg.curve_slowdown_factor)
        self.assertEqual(data["cmdMs"], cfg.cmd_ms)
        self.assertEqual(data["greenLo"], list(cfg.green_lo))
        self.assertEqual(data["greenHi"], list(cfg.green_hi))

    @unittest.skipIf(NODE_BIN is None, "Node.js not available in environment")
    def test_js_syntax_and_python_actuation_parity(self) -> None:
        assert NODE_BIN is not None
        chk = subprocess.run(
            [NODE_BIN, "--check", str(WEB_APP_JS)], check=False, capture_output=True, text=True
        )
        self.assertEqual(chk.returncode, 0, chk.stderr)

        script = r"""
const sim = require(process.argv[1]);
const st = sim.createSimState();

// 1. clampPwm & rampPwm samples
const clampCases = [-250, -175, -90, 0, 50, 150, 220].map((v) => sim.clampPwm(v));
const rampCases = [
  [0, 150],
  [150, -150],
  [140, 250],
  [-130, -175],
].map(([p, t]) => sim.rampPwm(p, t));

// 2. Decision scenarios starting from fresh state per vector
function runScenario(fn) {
  const s = sim.createSimState();
  return fn(s);
}

const follow = runScenario((s) => sim.evaluateDecision(s, true, 10, 85, 0.95, 4, {}));
const curveSlow = runScenario((s) =>
  sim.evaluateDecision(s, true, 10, 85, 0.95, 25, { curveSlowdown: true })
);
const approachSlow = runScenario((s) =>
  sim.evaluateDecision(s, true, 10, 40, 0.95, 4, { approachSlowdown: true })
);
const recentreSeq = runScenario((s) => {
  const off = sim.evaluateDecision(s, true, 45, 85, 0.9, 5, {});
  const nudge = sim.evaluateDecision(s, true, 45, 85, 0.9, 5, {});
  const back = sim.evaluateDecision(s, true, 5, 85, 0.95, 0, {});
  return { off, nudge, back };
});
const obstacle = runScenario((s) => sim.evaluateDecision(s, true, 0, 12, 0.95, 0, {}));

console.log(
  JSON.stringify({ clampCases, rampCases, follow, curveSlow, approachSlow, recentreSeq, obstacle })
);
"""
        proc = subprocess.run(
            [NODE_BIN, "-e", script, str(WEB_APP_JS)],
            capture_output=True,
            text=True,
            check=True,
        )
        res = json.loads(proc.stdout)

        # Verify clamp_pwm exact parity
        self.assertEqual(
            res["clampCases"],
            [clamp_pwm(v) for v in (-250, -175, -90, 0, 50, 150, 220)],
        )
        # Verify ramp_pwm exact parity
        self.assertEqual(
            res["rampCases"],
            [ramp_pwm(p, t) for p, t in ((0, 150), (150, -150), (140, 250), (-130, -175))],
        )

        # Verify decision outputs match Python decide() + ramp_pwm()
        cfg = RobotConfig()
        base_kw = {
            "connected": True,
            "fault_state": "OK",
            "frame_valid": True,
            "frame_age_s": 0.02,
            "green_count": 3,
            "found": True,
            "confidence": 0.95,
            "cfg": cfg,
        }
        d_follow = decide(
            DecisionContext(
                error_px=10.0,
                dist_cm=85,
                filtered_dist_cm=85,
                mode="GO",
                recentre_elapsed_s=0.0,
                **base_kw,
            )
        )
        self.assertEqual(res["follow"]["left"], ramp_pwm(0, d_follow.left))
        self.assertEqual(res["follow"]["right"], ramp_pwm(0, d_follow.right))

        d_curve = decide(
            DecisionContext(
                error_px=10.0,
                dist_cm=85,
                filtered_dist_cm=85,
                mode="GO",
                recentre_elapsed_s=0.0,
                curvature_px=25.0,
                curve_slowdown=True,
                **base_kw,
            )
        )
        self.assertEqual(res["curveSlow"]["left"], ramp_pwm(0, d_curve.left))
        self.assertEqual(res["curveSlow"]["right"], ramp_pwm(0, d_curve.right))

        d_app = decide(
            DecisionContext(
                error_px=10.0,
                dist_cm=40,
                filtered_dist_cm=40,
                mode="GO",
                recentre_elapsed_s=0.0,
                approach_slowdown=True,
                **base_kw,
            )
        )
        self.assertEqual(res["approachSlow"]["left"], ramp_pwm(0, d_app.left))
        self.assertEqual(res["approachSlow"]["right"], ramp_pwm(0, d_app.right))

        self.assertEqual(res["recentreSeq"]["off"]["serial"], "S")
        self.assertEqual(res["recentreSeq"]["nudge"]["left"], cfg.pivot_pwm)
        self.assertEqual(res["recentreSeq"]["nudge"]["right"], -cfg.pivot_pwm)
        self.assertEqual(res["recentreSeq"]["back"]["cls"], "ok")
        self.assertEqual(res["obstacle"]["left"], 0)
        self.assertIn("FAULT_OBSTACLE", res["obstacle"]["serial"])
