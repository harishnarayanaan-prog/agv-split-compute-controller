"use strict";

// Client-side simulator mirroring pi/robot/vision.py, decision.py, and robot_slave.ino
const offsetEl = document.getElementById("tapeOffset");
const curveEl = document.getElementById("tapeCurve");
const distEl = document.getElementById("obstacleDist");
const presentEl = document.getElementById("tapePresent");
const curveSlowEl = document.getElementById("curveSlowdownToggle");
const approachSlowEl = document.getElementById("approachSlowdownToggle");
const autoBtn = document.getElementById("autoDemoBtn");
const webcamBtn = document.getElementById("webcamBtn");
const resetFaultBtn = document.getElementById("resetFaultBtn");
const webcamVideo = document.getElementById("webcamFeed");

const offsetOut = document.getElementById("offsetReadout");
const curveOut = document.getElementById("curveReadout");
const distOut = document.getElementById("distReadout");

const simErr = document.getElementById("simErr");
const simCurv = document.getElementById("simCurv");
const simConf = document.getElementById("simConf");
const simState = document.getElementById("simState");
const simReason = document.getElementById("simReason");
const simFault = document.getElementById("simFault");
const simSerial = document.getElementById("simSerial");
const simPwm = document.getElementById("simPwm");

const canvas = document.getElementById("hudCanvas");
const ctx = canvas.getContext("2d", { willReadFrequently: true });

const W = 320;
const H = 240;
const NEAR_TOP = 170;
const NEAR_BOT = 240;
const FAR_TOP = 90;
const FAR_BOT = 170;
const MIN_PIXELS = 300;
const BAND_MIN = 80;
const OUT_TOL = 30;
const IN_TOL = 15;
const FORWARD_PWM = 150;
const MAX_PWM = 175;
const MIN_PWM = 130;
const PIVOT_PWM = 135;
const STEER_GAIN = 0.28;
const STOP_CM = 20;

let webcamStream = null;
let webcamRaf = null;
let webcamMaskImg = null;
let sweepTimer = null;
let fsmMode = "GO";
let latchedFault = "OK";
let prevL = 0;
let prevR = 0;

function clampPwm(v) {
  const iv = Math.max(-MAX_PWM, Math.min(MAX_PWM, Math.round(v)));
  if (iv === 0) return 0;
  return Math.abs(iv) >= MIN_PWM ? iv : (iv > 0 ? MIN_PWM : -MIN_PWM);
}

function rampPwm(prev, target, maxStep = 40) {
  const tInt = Math.round(target);
  if (tInt === 0) return 0;
  if (prev !== 0 && (prev > 0) !== (tInt > 0)) return 0;
  const delta = tInt - prev;
  if (Math.abs(delta) <= maxStep) return clampPwm(tInt);
  return clampPwm(prev + (delta > 0 ? maxStep : -maxStep));
}

function rgbToOpenCvHsv(r, g, b) {
  const rf = r / 255;
  const gf = g / 255;
  const bf = b / 255;
  const max = Math.max(rf, gf, bf);
  const min = Math.min(rf, gf, bf);
  const d = max - min;
  let h = 0;
  if (d !== 0) {
    if (max === rf) h = 60 * (((gf - bf) / d) % 6);
    else if (max === gf) h = 60 * ((bf - rf) / d + 2);
    else h = 60 * ((rf - gf) / d + 4);
  }
  if (h < 0) h += 360;
  const s = max === 0 ? 0 : (d / max) * 255;
  return [h / 2, s, max * 255];
}

function bandCx(mask, top, bot) {
  let nz = 0;
  const colSums = new Uint16Array(W);
  for (let y = top; y < bot; y++) {
    const rowOff = y * W;
    for (let x = 0; x < W; x++) {
      if (mask[rowOff + x]) {
        nz++;
        colSums[x]++;
      }
    }
  }
  if (nz < BAND_MIN) return [null, 0];
  const thresh = (bot - top) * 0.25;
  let bestStart = -1;
  let bestEnd = -1;
  let bestScore = 0;
  let curStart = -1;
  let curScore = 0;

  for (let x = 0; x <= W; x++) {
    if (x < W && colSums[x] > thresh) {
      if (curStart === -1) curStart = x;
      curScore += colSums[x];
    } else if (curStart !== -1) {
      if (curScore > bestScore && x - curStart >= 6) {
        bestScore = curScore;
        bestStart = curStart;
        bestEnd = x - 1;
      }
      curStart = -1;
      curScore = 0;
    }
  }
  if (bestStart === -1) return [null, 0];
  return [(bestStart + bestEnd) / 2, bestScore];
}

function evaluateDecision(found, err, dist, conf, curvaturePx) {
  if (dist < STOP_CM) latchedFault = "FAULT_OBSTACLE";

  if (latchedFault !== "OK") {
    fsmMode = "GO";
    prevL = 0;
    prevR = 0;
    return {
      status: `LATCHED ${latchedFault} - RESET (R) REQUIRED`,
      reason: `STOP: ultrasonic ${dist} cm < ${STOP_CM} cm (latched)`,
      serial: `ERR,LATCHED,${latchedFault}`,
      cls: "danger",
    };
  }
  if (!found) {
    fsmMode = "GO";
    prevL = 0;
    prevR = 0;
    return {
      status: "NO GREEN - STOPPED",
      reason: "STOP: green tape not detected",
      serial: "S",
      cls: "danger",
    };
  }
  if (fsmMode === "GO") {
    if (Math.abs(err) > OUT_TOL) {
      fsmMode = "RECENTRE";
      prevL = 0;
      prevR = 0;
      return {
        status: `OFF CENTRE error=${err >= 0 ? "+" : ""}${Math.round(err)} - STOP`,
        reason: `RECENTRE: |error| ${Math.abs(Math.round(err))} px > ${OUT_TOL} px`,
        serial: "S",
        cls: "warn",
      };
    }
    let targetFwd = FORWARD_PWM;
    const notes = [];
    if (approachSlowEl.checked && dist >= STOP_CM && dist < 60) {
      const scale = (dist - STOP_CM) / (60 - STOP_CM);
      const appFwd = MIN_PWM + scale * (FORWARD_PWM - MIN_PWM);
      if (appFwd < targetFwd) {
        targetFwd = appFwd;
        notes.push(`obstacle ${dist} cm`);
      }
    }
    if (curveSlowEl.checked && Math.abs(curvaturePx) > 18) {
      const trim = Math.min(FORWARD_PWM - MIN_PWM, (Math.abs(curvaturePx) - 18) * 0.65);
      const curvFwd = FORWARD_PWM - trim;
      if (curvFwd < targetFwd) {
        targetFwd = curvFwd;
        notes.push(`bend ${curvaturePx >= 0 ? "+" : ""}${Math.round(curvaturePx)} px ahead`);
      }
    }
    const corr = STEER_GAIN * err;
    prevL = rampPwm(prevL, targetFwd + corr);
    prevR = rampPwm(prevR, targetFwd - corr);
    return {
      status: `ON TAPE - FORWARD error=${err >= 0 ? "+" : ""}${Math.round(err)}`,
      reason:
        targetFwd < FORWARD_PWM
          ? `SLOWDOWN (${notes.join(", ")}): ${Math.round(targetFwd)} PWM`
          : `FOLLOW: error ${err >= 0 ? "+" : ""}${Math.round(err)} px (conf ${conf.toFixed(2)})`,
      serial: `M,${prevL},${prevR},200`,
      cls: "ok",
    };
  }

  if (Math.abs(err) <= IN_TOL) {
    fsmMode = "GO";
    const corr = STEER_GAIN * err;
    prevL = rampPwm(prevL, FORWARD_PWM + corr);
    prevR = rampPwm(prevR, FORWARD_PWM - corr);
    return {
      status: `CENTRED error=${err >= 0 ? "+" : ""}${Math.round(err)} - RESUMING`,
      reason: `RESUME: error ${err >= 0 ? "+" : ""}${Math.round(err)} px <= ${IN_TOL} px`,
      serial: `M,${prevL},${prevR},200`,
      cls: "ok",
    };
  }
  const d = err > 0 ? 1 : -1;
  const ms = Math.min(100, Math.round(35 + 0.8 * Math.abs(err)));
  prevL = PIVOT_PWM * d;
  prevR = -PIVOT_PWM * d;
  return {
    status: `NUDGE error=${err >= 0 ? "+" : ""}${Math.round(err)} ${d > 0 ? "right" : "left"}`,
    reason: `RECENTRE: pivot ${d > 0 ? "right" : "left"} (${ms} ms)`,
    serial: `M,${prevL},${prevR},${ms}`,
    cls: "warn",
  };
}

function renderHud(found, err, dist, conf, curvaturePx) {
  ctx.strokeStyle = "rgba(56, 189, 248, 0.85)";
  ctx.lineWidth = 1;
  [FAR_TOP, NEAR_TOP, NEAR_BOT - 1].forEach((y) => {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(W, y);
    ctx.stroke();
  });
  ctx.strokeStyle = "rgba(250, 204, 21, 0.85)";
  ctx.beginPath();
  ctx.moveTo(W / 2, 0);
  ctx.lineTo(W / 2, H);
  ctx.stroke();

  const out = evaluateDecision(found, err, dist, conf, curvaturePx);

  ctx.fillStyle = "rgba(7, 11, 18, 0.82)";
  ctx.fillRect(0, 0, W, 24);
  ctx.fillRect(0, H - 24, W, 24);
  ctx.font = "bold 11px monospace";
  ctx.fillStyle = out.cls === "danger" ? "#f87171" : out.cls === "warn" ? "#fbbf24" : "#4ade80";
  ctx.fillText(out.status.slice(0, 44), 8, 16);
  ctx.fillStyle = "#fde047";
  ctx.fillText(`err=${err >= 0 ? "+" : ""}${Math.round(err)}px curv=${Math.round(curvaturePx)}px d=${dist}cm`, 8, H - 8);

  simErr.textContent = `${err >= 0 ? "+" : ""}${err.toFixed(1)} px`;
  simCurv.textContent = `${curvaturePx >= 0 ? "+" : ""}${curvaturePx.toFixed(1)} px`;
  simConf.textContent = conf.toFixed(2);
  simState.textContent = out.status;
  simState.className = out.cls;
  simReason.textContent = out.reason;
  simFault.textContent = latchedFault === "OK" ? "OK" : latchedFault;
  simFault.className = latchedFault === "OK" ? "ok" : "danger";
  simSerial.textContent = out.serial;
  simPwm.textContent = `L: ${prevL} | R: ${prevR}`;

  offsetEl.setAttribute("aria-valuenow", offsetEl.value);
  curveEl.setAttribute("aria-valuenow", curveEl.value);
  distEl.setAttribute("aria-valuenow", distEl.value);
}

function updateSyntheticSim() {
  if (webcamStream) return;
  const nearOff = parseInt(offsetEl.value, 10);
  const curve = parseInt(curveEl.value, 10);
  const dist = parseInt(distEl.value, 10);
  const visible = presentEl.checked;

  offsetOut.textContent = `${nearOff >= 0 ? "+" : ""}${nearOff} px`;
  curveOut.textContent = `${curve >= 0 ? "+" : ""}${curve} px`;
  distOut.textContent = `${dist} cm`;

  const nearCx = W / 2 + nearOff;
  const farCx = Math.max(20, Math.min(W - 20, nearCx + curve));
  const err = visible ? 0.6 * (nearCx - W / 2) + 0.4 * (farCx - W / 2) : 0;
  const curv = visible ? farCx - nearCx : 0;

  ctx.fillStyle = "#d9dde2";
  ctx.fillRect(0, 0, W, H);
  ctx.fillStyle = "#0a0e14";
  ctx.fillRect(W, 0, W, H);

  if (visible) {
    ctx.strokeStyle = "#22c55e";
    ctx.lineWidth = 28;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(farCx, 0);
    ctx.lineTo(nearCx, H);
    ctx.stroke();

    ctx.strokeStyle = "#ffffff";
    ctx.beginPath();
    ctx.moveTo(W + farCx, 0);
    ctx.lineTo(W + nearCx, H);
    ctx.stroke();
  }

  renderHud(visible, err, dist, visible ? 0.98 : 0.0, curv);
}

function processWebcamFrame() {
  if (!webcamStream) return;
  if (webcamVideo.readyState >= 2) {
    ctx.drawImage(webcamVideo, 0, 0, W, H);
    const camImg = ctx.getImageData(0, 0, W, H);
    const data = camImg.data;
    if (!webcamMaskImg) webcamMaskImg = ctx.createImageData(W, H);
    const mOut = webcamMaskImg.data;
    const bin = new Uint8Array(W * H);

    let totalGreen = 0;
    for (let i = 0, p = 0; i < data.length; i += 4, p++) {
      const [h, s, v] = rgbToOpenCvHsv(data[i], data[i + 1], data[i + 2]);
      if (h >= 35 && h <= 95 && s >= 55 && v >= 45) {
        bin[p] = 1;
        mOut[i] = 255;
        mOut[i + 1] = 255;
        mOut[i + 2] = 255;
        mOut[i + 3] = 255;
        if (p >= FAR_TOP * W && p < NEAR_BOT * W) totalGreen++;
      } else {
        mOut[i] = 10;
        mOut[i + 1] = 14;
        mOut[i + 2] = 20;
        mOut[i + 3] = 255;
      }
    }
    ctx.putImageData(webcamMaskImg, W, 0);

    let found = false;
    let err = 0;
    let conf = 0;
    let curv = 0;
    if (totalGreen >= MIN_PIXELS) {
      let [near, nearArea] = bandCx(bin, NEAR_TOP, NEAR_BOT);
      let [far, farArea] = bandCx(bin, FAR_TOP, FAR_BOT);
      if (near !== null || far !== null) {
        const both = near !== null && far !== null;
        if (both) curv = far - near;
        if (near === null) near = far;
        if (far === null) far = near;
        err = 0.6 * (near - W / 2) + 0.4 * (far - W / 2);
        conf = Math.min(1.0, ((nearArea + farArea) / Math.max(1, totalGreen)) * (both ? 1.0 : 0.65));
        found = true;
      }
    }
    const dist = parseInt(distEl.value, 10);
    distOut.textContent = `${dist} cm`;
    renderHud(found, err, dist, conf, curv);
  }
  webcamRaf = requestAnimationFrame(processWebcamFrame);
}

function stopWebcam() {
  if (webcamRaf) cancelAnimationFrame(webcamRaf);
  webcamRaf = null;
  if (webcamStream) {
    webcamStream.getTracks().forEach((t) => t.stop());
    webcamStream = null;
  }
  webcamBtn.setAttribute("aria-pressed", "false");
  webcamBtn.textContent = "Use Laptop Webcam";
  requestAnimationFrame(updateSyntheticSim);
}

webcamBtn.addEventListener("click", async () => {
  if (webcamStream) {
    stopWebcam();
    return;
  }
  if (sweepTimer) {
    clearInterval(sweepTimer);
    sweepTimer = null;
    autoBtn.setAttribute("aria-pressed", "false");
    autoBtn.textContent = "Auto-Drive Sweep";
  }
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    alert("Webcam API requires HTTPS or localhost.");
    return;
  }
  try {
    webcamStream = await navigator.mediaDevices.getUserMedia({ video: { width: 320, height: 240 }, audio: false });
    webcamVideo.srcObject = webcamStream;
    await webcamVideo.play();
    webcamBtn.setAttribute("aria-pressed", "true");
    webcamBtn.textContent = "Stop Webcam";
    processWebcamFrame();
  } catch (err) {
    alert("Could not open webcam: " + (err.message || err));
    stopWebcam();
  }
});

resetFaultBtn.addEventListener("click", () => {
  if (parseInt(distEl.value, 10) >= STOP_CM) {
    latchedFault = "OK";
    fsmMode = "GO";
  }
  requestAnimationFrame(updateSyntheticSim);
});

const PRESETS = {
  forward: { offset: 8, curve: 10, dist: 85, visible: true },
  curve: { offset: 10, curve: 42, dist: 85, visible: true },
  drift: { offset: 72, curve: 32, dist: 85, visible: true },
  obstacle: { offset: 0, curve: 0, dist: 12, visible: true },
  lost: { offset: 0, curve: 0, dist: 85, visible: false },
};

document.querySelectorAll("[data-preset]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const p = PRESETS[btn.getAttribute("data-preset")];
    if (!p) return;
    if (webcamStream) stopWebcam();
    if (sweepTimer) {
      clearInterval(sweepTimer);
      sweepTimer = null;
      autoBtn.setAttribute("aria-pressed", "false");
      autoBtn.textContent = "Auto-Drive Sweep";
    }
    if (p.dist >= STOP_CM) latchedFault = "OK";
    fsmMode = "GO";
    offsetEl.value = p.offset;
    curveEl.value = p.curve;
    distEl.value = p.dist;
    presentEl.checked = p.visible;
    requestAnimationFrame(updateSyntheticSim);
  });
});

[offsetEl, curveEl, distEl, presentEl, curveSlowEl, approachSlowEl].forEach((el) => {
  if (el) el.addEventListener("input", updateSyntheticSim);
});

autoBtn.addEventListener("click", () => {
  if (webcamStream) stopWebcam();
  if (sweepTimer) {
    clearInterval(sweepTimer);
    sweepTimer = null;
    autoBtn.setAttribute("aria-pressed", "false");
    autoBtn.textContent = "Auto-Drive Sweep";
    return;
  }
  latchedFault = "OK";
  autoBtn.setAttribute("aria-pressed", "true");
  autoBtn.textContent = "Stop Sweep";
  let tick = 0;
  sweepTimer = setInterval(() => {
    tick += 0.08;
    if (parseInt(distEl.value, 10) >= STOP_CM && latchedFault !== "OK") latchedFault = "OK";
    offsetEl.value = Math.round(52 * Math.sin(tick));
    curveEl.value = Math.round(35 * Math.cos(tick * 1.3));
    distEl.value = tick % 12 > 9.5 ? 14 : 85;
    requestAnimationFrame(updateSyntheticSim);
  }, 50);
});

document.addEventListener("visibilitychange", () => {
  if (!document.hidden) return;
  if (sweepTimer) {
    clearInterval(sweepTimer);
    sweepTimer = null;
    autoBtn.setAttribute("aria-pressed", "false");
    autoBtn.textContent = "Auto-Drive Sweep";
  }
  if (webcamStream) stopWebcam();
});

requestAnimationFrame(updateSyntheticSim);
