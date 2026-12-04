import assert from "node:assert/strict";
import { createRequire } from "node:module";
import test from "node:test";

const require = createRequire(import.meta.url);
const sim = require("../../web/app.js");

test("clampPwm enforces deadzone and symmetric MAX_PWM limit", () => {
  assert.equal(sim.clampPwm(0), 0);
  assert.equal(sim.clampPwm(40), sim.CONSTANTS.minPwm);
  assert.equal(sim.clampPwm(-40), -sim.CONSTANTS.minPwm);
  assert.equal(sim.clampPwm(155), 155);
  assert.equal(sim.clampPwm(250), sim.CONSTANTS.maxPwm);
  assert.equal(sim.clampPwm(-250), -sim.CONSTANTS.maxPwm);
});

test("rampPwm rate-limits steps and zeroes before sign reversals", () => {
  assert.equal(sim.rampPwm(150, -150), 0);
  assert.equal(sim.rampPwm(0, 175), sim.CONSTANTS.minPwm);
  assert.equal(sim.rampPwm(130, 175), 170);
  assert.equal(sim.rampPwm(150, 0), 0);
});

test("rgbToOpenCvHsv maps green RGB pixels inside green HSV bounds", () => {
  const [h, s, v] = sim.rgbToOpenCvHsv(40, 200, 40);
  const [hLo, sLo, vLo] = sim.CONSTANTS.greenLo;
  const [hHi, sHi, vHi] = sim.CONSTANTS.greenHi;
  assert.ok(h >= hLo && h <= hHi, `H=${h}`);
  assert.ok(s >= sLo && s <= sHi, `S=${s}`);
  assert.ok(v >= vLo && v <= vHi, `V=${v}`);
});

test("bandCx detects wide green band centroid and ignores narrow noise", () => {
  const w = sim.CONSTANTS.width;
  const h = sim.CONSTANTS.height;
  const mask = new Uint8Array(w * h);
  for (let y = sim.CONSTANTS.nearTop; y < sim.CONSTANTS.nearBot; y++) {
    for (let x = 146; x < 175; x++) {
      mask[y * w + x] = 1;
    }
  }
  const [cx, score] = sim.bandCx(mask, sim.CONSTANTS.nearTop, sim.CONSTANTS.nearBot);
  assert.ok(cx !== null && Math.abs(cx - 160) < 1.5);
  assert.ok(score >= sim.CONSTANTS.bandMinArea);

  const emptyMask = new Uint8Array(w * h);
  assert.deepEqual(sim.bandCx(emptyMask, sim.CONSTANTS.nearTop, sim.CONSTANTS.nearBot), [null, 0]);
});

test("evaluateDecision covers forward, slowdown, recentre, lost, and latched fault", () => {
  const st = sim.createSimState();
  sim.evaluateDecision(st, true, 0, 85, 0.98, 0, {});
  const fwd = sim.evaluateDecision(st, true, 0, 85, 0.98, 0, {});
  assert.equal(fwd.cls, "ok");
  assert.equal(fwd.left, 150);
  assert.match(fwd.serial, /^M,\d+,\d+,200$/);

  const slow = sim.evaluateDecision(st, true, 0, 40, 0.95, 30, {
    approachSlowdown: true,
    curveSlowdown: true,
  });
  assert.match(slow.reason, /^SLOWDOWN/);
  assert.ok(slow.left < fwd.left);

  const off = sim.evaluateDecision(st, true, 60, 85, 0.95, 5, {});
  assert.equal(st.fsmMode, "RECENTRE");
  assert.equal(off.serial, "S");

  const nudge = sim.evaluateDecision(st, true, 60, 85, 0.95, 5, {});
  assert.equal(nudge.cls, "warn");
  assert.equal(nudge.left, sim.CONSTANTS.pivotPwm);
  assert.equal(nudge.right, -sim.CONSTANTS.pivotPwm);

  const resume = sim.evaluateDecision(st, true, 5, 85, 0.98, 0, {});
  assert.equal(st.fsmMode, "GO");
  assert.equal(resume.cls, "ok");

  const lost = sim.evaluateDecision(st, false, 0, 85, 0, 0, {});
  assert.equal(lost.serial, "S");

  const obs = sim.evaluateDecision(st, true, 0, 12, 0.98, 0, {});
  assert.equal(st.latchedFault, "FAULT_OBSTACLE");
  assert.equal(obs.serial, "ERR,LATCHED,FAULT_OBSTACLE");
  const blocked = sim.evaluateDecision(st, true, 0, 85, 0.98, 0, {});
  assert.equal(blocked.serial, "ERR,LATCHED,FAULT_OBSTACLE");
});
