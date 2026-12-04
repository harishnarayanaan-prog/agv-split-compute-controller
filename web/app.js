// @ts-check
"use strict";

/**
 * Shared simulator constants synchronized with pi/robot/config.py (RobotConfig).
 * @typedef {Object} RobotConstants
 * @property {number} width
 * @property {number} height
 * @property {number} nearTop
 * @property {number} nearBot
 * @property {number} farTop
 * @property {number} farBot
 * @property {number} nearWeight
 * @property {number} farWeight
 * @property {number} minPixels
 * @property {number} bandMinArea
 * @property {number} outTolPx
 * @property {number} inTolPx
 * @property {number} forwardPwm
 * @property {number} maxPwm
 * @property {number} minPwm
 * @property {number} pivotPwm
 * @property {number} maxPwmStep
 * @property {number} steerGain
 * @property {number} stopCm
 * @property {number} approachSlowdownCm
 * @property {number} curvatureThresholdPx
 * @property {number} curveSlowdownFactor
 * @property {number} minApproachScale
 * @property {number} cmdMs
 * @property {[number, number, number]} greenLo
 * @property {[number, number, number]} greenHi
 */

/**
 * Mutable state snapshot tracked across simulator frames.
 * @typedef {Object} SimState
 * @property {"GO" | "RECENTRE"} fsmMode
 * @property {"OK" | "FAULT_OBSTACLE"} latchedFault
 * @property {number} prevL
 * @property {number} prevR
 */

/**
 * Decision result returned by evaluateDecision.
 * @typedef {Object} DecisionOutput
 * @property {number} left
 * @property {number} right
 * @property {string} status
 * @property {string} reason
 * @property {string} serial
 * @property {"ok" | "warn" | "danger"} cls
 */

/** @type {RobotConstants} */
const DEFAULT_CONSTANTS =
  typeof require === "function" && typeof module !== "undefined"
    ? require("./robot_constants.json")
    : {
        width: 320,
        height: 240,
        nearTop: 170,
        nearBot: 240,
        farTop: 90,
        farBot: 170,
        nearWeight: 0.6,
        farWeight: 0.4,
        minPixels: 300,
        bandMinArea: 80,
        outTolPx: 30,
        inTolPx: 15,
        forwardPwm: 150,
        maxPwm: 175,
        minPwm: 130,
        pivotPwm: 135,
        maxPwmStep: 40,
        steerGain: 0.28,
        stopCm: 20,
        approachSlowdownCm: 60,
        curvatureThresholdPx: 18,
        curveSlowdownFactor: 0.78,
        minApproachScale: 0.35,
        cmdMs: 200,
        greenLo: [35, 55, 45],
        greenHi: [95, 255, 255],
      };

/** @type {RobotConstants} */
const CONSTANTS = Object.assign({}, DEFAULT_CONSTANTS);

/**
 * Create an initialized simulator state machine snapshot.
 * @returns {SimState}
 */
function createSimState() {
  return {
    fsmMode: "GO",
    latchedFault: "OK",
    prevL: 0,
    prevR: 0,
  };
}

/**
 * Clamp target PWM to [-maxPwm, maxPwm] and apply minPwm deadzone.
 * Mirrors pi/robot/control.py clamp_pwm().
 * @param {number} value
 * @param {number} [minPwm]
 * @param {number} [maxPwm]
 * @returns {number}
 */
function clampPwm(value, minPwm = CONSTANTS.minPwm, maxPwm = CONSTANTS.maxPwm) {
  const iv = Math.max(-maxPwm, Math.min(maxPwm, Math.round(value)));
  if (iv === 0) return 0;
  return Math.abs(iv) >= minPwm ? iv : iv > 0 ? minPwm : -minPwm;
}

/**
 * Enforce PWM slew rate and force zero-crossing before reversing motor direction.
 * Mirrors pi/robot/control.py ramp_pwm().
 * @param {number} prev
 * @param {number} target
 * @param {number} [maxStep]
 * @param {number} [minPwm]
 * @param {number} [maxPwm]
 * @returns {number}
 */
function rampPwm(
  prev,
  target,
  maxStep = CONSTANTS.maxPwmStep,
  minPwm = CONSTANTS.minPwm,
  maxPwm = CONSTANTS.maxPwm
) {
  const tInt = Math.round(target);
  if (tInt === 0) return 0;
  if (prev !== 0 && prev > 0 !== tInt > 0) return 0;
  const delta = tInt - prev;
  if (Math.abs(delta) <= maxStep) return clampPwm(tInt, minPwm, maxPwm);
  return clampPwm(prev + (delta > 0 ? maxStep : -maxStep), minPwm, maxPwm);
}

/**
 * Convert sRGB bytes [0..255] to OpenCV HSV scale (H: 0..179, S: 0..255, V: 0..255).
 * @param {number} r
 * @param {number} g
 * @param {number} b
 * @returns {[number, number, number]}
 */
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

/**
 * Estimate dominant green tape x-centroid in mask[top:bot].
 * @param {Uint8Array} mask
 * @param {number} top
 * @param {number} bot
 * @returns {[number | null, number]}
 */
function bandCx(mask, top, bot) {
  const w = CONSTANTS.width;
  let nz = 0;
  const colSums = new Uint16Array(w);
  for (let y = top; y < bot; y++) {
    const rowOff = y * w;
    for (let x = 0; x < w; x++) {
      if (mask[rowOff + x]) {
        nz++;
        colSums[x]++;
      }
    }
  }
  if (nz < CONSTANTS.bandMinArea) return [null, 0];
  const thresh = (bot - top) * 0.25;
  let bestStart = -1;
  let bestEnd = -1;
  let bestScore = 0;
  let curStart = -1;
  let curScore = 0;

  for (let x = 0; x <= w; x++) {
    if (x < w && colSums[x] > thresh) {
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

/**
 * Pure simulator decision & actuation step synchronized with pi/robot/decision.py.
 * @param {SimState} state
 * @param {boolean} found
 * @param {number} err
 * @param {number} dist
 * @param {number} conf
 * @param {number} curvaturePx
 * @param {{ approachSlowdown?: boolean, curveSlowdown?: boolean }} [opts]
 * @returns {DecisionOutput}
 */
function evaluateDecision(state, found, err, dist, conf, curvaturePx, opts = {}) {
  const approachOn = Boolean(opts.approachSlowdown);
  const curveOn = Boolean(opts.curveSlowdown);

  if (dist < CONSTANTS.stopCm) state.latchedFault = "FAULT_OBSTACLE";

  if (state.latchedFault !== "OK") {
    state.fsmMode = "GO";
    state.prevL = 0;
    state.prevR = 0;
    return {
      left: 0,
      right: 0,
      status: `LATCHED ${state.latchedFault} - RESET (R) REQUIRED`,
      reason: `STOP: ultrasonic ${dist} cm < ${CONSTANTS.stopCm} cm (latched)`,
      serial: `ERR,LATCHED,${state.latchedFault}`,
      cls: "danger",
    };
  }
  if (!found) {
    state.fsmMode = "GO";
    state.prevL = 0;
    state.prevR = 0;
    return {
      left: 0,
      right: 0,
      status: "NO GREEN - STOPPED",
      reason: "STOP: green tape not detected",
      serial: "S",
      cls: "danger",
    };
  }
  if (state.fsmMode === "GO") {
    if (Math.abs(err) > CONSTANTS.outTolPx) {
      state.fsmMode = "RECENTRE";
      state.prevL = 0;
      state.prevR = 0;
      return {
        left: 0,
        right: 0,
        status: `OFF CENTRE error=${err >= 0 ? "+" : ""}${Math.round(err)} - STOP`,
        reason: `RECENTRE: |error| ${Math.abs(Math.round(err))} px > ${CONSTANTS.outTolPx} px`,
        serial: "S",
        cls: "warn",
      };
    }

    const corr = CONSTANTS.steerGain * err;
    let rawL = CONSTANTS.forwardPwm + corr;
    let rawR = CONSTANTS.forwardPwm - corr;
    let scale = 1.0;
    /** @type {string[]} */
    const notes = [];

    if (approachOn && dist >= CONSTANTS.stopCm && dist < CONSTANTS.approachSlowdownCm) {
      const span = CONSTANTS.approachSlowdownCm - CONSTANTS.stopCm;
      const appScale = Math.max(CONSTANTS.minApproachScale, (dist - CONSTANTS.stopCm) / span);
      scale = Math.min(scale, appScale);
      notes.push(`approach=${dist}cm`);
    }
    if (curveOn && Math.abs(curvaturePx) > CONSTANTS.curvatureThresholdPx) {
      scale = Math.min(scale, CONSTANTS.curveSlowdownFactor);
      notes.push(`curve=${curvaturePx >= 0 ? "+" : ""}${Math.round(curvaturePx)}px`);
    }
    if (scale < 1.0) {
      rawL *= scale;
      rawR *= scale;
    }

    state.prevL = rampPwm(state.prevL, rawL);
    state.prevR = rampPwm(state.prevR, rawR);
    return {
      left: state.prevL,
      right: state.prevR,
      status: `ON TAPE - FORWARD error=${err >= 0 ? "+" : ""}${Math.round(err)}`,
      reason:
        notes.length > 0
          ? `SLOWDOWN (${notes.join(", ")}): scale=${scale.toFixed(2)}`
          : `FOLLOW: error ${err >= 0 ? "+" : ""}${Math.round(err)} px (conf ${conf.toFixed(2)})`,
      serial: `M,${state.prevL},${state.prevR},${CONSTANTS.cmdMs}`,
      cls: "ok",
    };
  }

  if (Math.abs(err) <= CONSTANTS.inTolPx) {
    state.fsmMode = "GO";
    return {
      left: state.prevL,
      right: state.prevR,
      status: `CENTRED error=${err >= 0 ? "+" : ""}${Math.round(err)} - RESUMING`,
      reason: `RESUMING: error ${err >= 0 ? "+" : ""}${Math.round(err)} px <= ${CONSTANTS.inTolPx} px`,
      serial: "S",
      cls: "ok",
    };
  }
  const dir = err > 0 ? 1 : -1;
  const ms = Math.min(100, Math.round(35 + 0.8 * Math.abs(err)));
  state.prevL = CONSTANTS.pivotPwm * dir;
  state.prevR = -CONSTANTS.pivotPwm * dir;
  return {
    left: state.prevL,
    right: state.prevR,
    status: `NUDGE error=${err >= 0 ? "+" : ""}${Math.round(err)} ${dir > 0 ? "right" : "left"}`,
    reason: `RECENTRE: pivot ${dir > 0 ? "right" : "left"} (${ms} ms)`,
    serial: `M,${state.prevL},${state.prevR},${ms}`,
    cls: "warn",
  };
}

/**
 * Mount interactive DOM controls when running in a browser context.
 */
function initBrowserSimulator() {
  const offsetEl = /** @type {HTMLInputElement | null} */ (document.getElementById("tapeOffset"));
  const curveEl = /** @type {HTMLInputElement | null} */ (document.getElementById("tapeCurve"));
  const distEl = /** @type {HTMLInputElement | null} */ (document.getElementById("obstacleDist"));
  const presentEl = /** @type {HTMLInputElement | null} */ (document.getElementById("tapePresent"));
  const curveSlowEl = /** @type {HTMLInputElement | null} */ (
    document.getElementById("curveSlowdownToggle")
  );
  const approachSlowEl = /** @type {HTMLInputElement | null} */ (
    document.getElementById("approachSlowdownToggle")
  );
  const autoBtn = /** @type {HTMLButtonElement | null} */ (document.getElementById("autoDemoBtn"));
  const webcamBtn = /** @type {HTMLButtonElement | null} */ (document.getElementById("webcamBtn"));
  const resetFaultBtn = /** @type {HTMLButtonElement | null} */ (
    document.getElementById("resetFaultBtn")
  );
  const webcamVideo = /** @type {HTMLVideoElement | null} */ (
    document.getElementById("webcamFeed")
  );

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
  const canvas = /** @type {HTMLCanvasElement | null} */ (document.getElementById("hudCanvas"));
  if (
    !canvas ||
    !offsetEl ||
    !curveEl ||
    !distEl ||
    !presentEl ||
    !autoBtn ||
    !webcamBtn ||
    !resetFaultBtn ||
    !webcamVideo
  ) {
    return;
  }
  const ctx = canvas.getContext("2d", { willReadFrequently: true });
  if (!ctx) return;

  const state = createSimState();
  /** @type {MediaStream | null} */
  let webcamStream = null;
  /** @type {number | null} */
  let webcamRaf = null;
  /** @type {ImageData | null} */
  let webcamMaskImg = null;
  /** @type {number | null} */
  let sweepTimer = null;

  if (typeof fetch === "function") {
    fetch("robot_constants.json")
      .then((r) => (r.ok ? r.json() : null))
      .then((json) => {
        if (json) Object.assign(CONSTANTS, json);
      })
      .catch(() => {});
  }

  /**
   * Draw HUD guides and update ARIA live telemetry readouts.
   * @param {boolean} found
   * @param {number} err
   * @param {number} dist
   * @param {number} conf
   * @param {number} curvaturePx
   */
  function renderHud(found, err, dist, conf, curvaturePx) {
    const w = CONSTANTS.width;
    const h = CONSTANTS.height;
    ctx.strokeStyle = "rgba(56, 189, 248, 0.85)";
    ctx.lineWidth = 1;
    [CONSTANTS.farTop, CONSTANTS.nearTop, CONSTANTS.nearBot - 1].forEach((y) => {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    });
    ctx.strokeStyle = "rgba(250, 204, 21, 0.85)";
    ctx.beginPath();
    ctx.moveTo(w / 2, 0);
    ctx.lineTo(w / 2, h);
    ctx.stroke();

    const out = evaluateDecision(state, found, err, dist, conf, curvaturePx, {
      approachSlowdown: Boolean(approachSlowEl && approachSlowEl.checked),
      curveSlowdown: Boolean(curveSlowEl && curveSlowEl.checked),
    });

    ctx.fillStyle = "rgba(7, 11, 18, 0.82)";
    ctx.fillRect(0, 0, w, 24);
    ctx.fillRect(0, h - 24, w, 24);
    ctx.font = "bold 11px monospace";
    ctx.fillStyle = out.cls === "danger" ? "#f87171" : out.cls === "warn" ? "#fbbf24" : "#4ade80";
    ctx.fillText(out.status.slice(0, 44), 8, 16);
    ctx.fillStyle = "#fde047";
    ctx.fillText(
      `err=${err >= 0 ? "+" : ""}${Math.round(err)}px curv=${Math.round(curvaturePx)}px d=${dist}cm`,
      8,
      h - 8
    );

    if (simErr) simErr.textContent = `${err >= 0 ? "+" : ""}${err.toFixed(1)} px`;
    if (simCurv) simCurv.textContent = `${curvaturePx >= 0 ? "+" : ""}${curvaturePx.toFixed(1)} px`;
    if (simConf) simConf.textContent = conf.toFixed(2);
    if (simState) {
      simState.textContent = out.status;
      simState.className = out.cls;
    }
    if (simReason) simReason.textContent = out.reason;
    if (simFault) {
      simFault.textContent = state.latchedFault;
      simFault.className = state.latchedFault === "OK" ? "ok" : "danger";
    }
    if (simSerial) simSerial.textContent = out.serial;
    if (simPwm) simPwm.textContent = `L: ${state.prevL} | R: ${state.prevR}`;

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
    const w = CONSTANTS.width;
    const h = CONSTANTS.height;

    if (offsetOut) offsetOut.textContent = `${nearOff >= 0 ? "+" : ""}${nearOff} px`;
    if (curveOut) curveOut.textContent = `${curve >= 0 ? "+" : ""}${curve} px`;
    if (distOut) distOut.textContent = `${dist} cm`;

    const nearCx = w / 2 + nearOff;
    const farCx = Math.max(20, Math.min(w - 20, nearCx + curve));
    const err = visible
      ? CONSTANTS.nearWeight * (nearCx - w / 2) + CONSTANTS.farWeight * (farCx - w / 2)
      : 0;
    const curv = visible ? farCx - nearCx : 0;

    ctx.fillStyle = "#d9dde2";
    ctx.fillRect(0, 0, w, h);
    ctx.fillStyle = "#0a0e14";
    ctx.fillRect(w, 0, w, h);

    if (visible) {
      ctx.strokeStyle = "#22c55e";
      ctx.lineWidth = 28;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(farCx, 0);
      ctx.lineTo(nearCx, h);
      ctx.stroke();

      ctx.strokeStyle = "#ffffff";
      ctx.beginPath();
      ctx.moveTo(w + farCx, 0);
      ctx.lineTo(w + nearCx, h);
      ctx.stroke();
    }

    renderHud(visible, err, dist, visible ? 0.98 : 0.0, curv);
  }

  function processWebcamFrame() {
    if (!webcamStream) return;
    const w = CONSTANTS.width;
    const h = CONSTANTS.height;
    if (webcamVideo.readyState >= 2) {
      ctx.drawImage(webcamVideo, 0, 0, w, h);
      const camImg = ctx.getImageData(0, 0, w, h);
      const data = camImg.data;
      if (!webcamMaskImg) webcamMaskImg = ctx.createImageData(w, h);
      const mOut = webcamMaskImg.data;
      const bin = new Uint8Array(w * h);
      const [hLo, sLo, vLo] = CONSTANTS.greenLo;
      const [hHi, sHi, vHi] = CONSTANTS.greenHi;

      let totalGreen = 0;
      for (let i = 0, p = 0; i < data.length; i += 4, p++) {
        const [hv, sv, vv] = rgbToOpenCvHsv(data[i], data[i + 1], data[i + 2]);
        if (hv >= hLo && hv <= hHi && sv >= sLo && sv <= sHi && vv >= vLo && vv <= vHi) {
          bin[p] = 1;
          mOut[i] = 255;
          mOut[i + 1] = 255;
          mOut[i + 2] = 255;
          mOut[i + 3] = 255;
          if (p >= CONSTANTS.farTop * w && p < CONSTANTS.nearBot * w) totalGreen++;
        } else {
          mOut[i] = 10;
          mOut[i + 1] = 14;
          mOut[i + 2] = 20;
          mOut[i + 3] = 255;
        }
      }
      ctx.putImageData(webcamMaskImg, w, 0);

      let found = false;
      let err = 0;
      let conf = 0;
      let curv = 0;
      if (totalGreen >= CONSTANTS.minPixels) {
        const [nearRaw, nearArea] = bandCx(bin, CONSTANTS.nearTop, CONSTANTS.nearBot);
        const [farRaw, farArea] = bandCx(bin, CONSTANTS.farTop, CONSTANTS.farBot);
        if (nearRaw !== null || farRaw !== null) {
          const both = nearRaw !== null && farRaw !== null;
          if (both) curv = /** @type {number} */ (farRaw) - /** @type {number} */ (nearRaw);
          const near = nearRaw === null ? /** @type {number} */ (farRaw) : nearRaw;
          const far = farRaw === null ? /** @type {number} */ (nearRaw) : farRaw;
          err = CONSTANTS.nearWeight * (near - w / 2) + CONSTANTS.farWeight * (far - w / 2);
          conf = Math.min(
            1.0,
            ((nearArea + farArea) / Math.max(1, totalGreen)) * (both ? 1.0 : 0.65)
          );
          found = true;
        }
      }
      const dist = parseInt(distEl.value, 10);
      if (distOut) distOut.textContent = `${dist} cm`;
      renderHud(found, err, dist, conf, curv);
    }
    webcamRaf = requestAnimationFrame(processWebcamFrame);
  }

  function stopWebcam() {
    if (webcamRaf !== null) cancelAnimationFrame(webcamRaf);
    webcamRaf = null;
    if (webcamStream) {
      webcamStream.getTracks().forEach((t) => t.stop());
      webcamStream = null;
    }
    webcamBtn.setAttribute("aria-pressed", "false");
    webcamBtn.textContent = "Use Laptop Webcam";
    requestAnimationFrame(updateSyntheticSim);
  }

  function stopSweep() {
    if (sweepTimer !== null) {
      window.clearInterval(sweepTimer);
      sweepTimer = null;
      autoBtn.setAttribute("aria-pressed", "false");
      autoBtn.textContent = "Auto-Drive Sweep";
    }
  }

  webcamBtn.addEventListener("click", async () => {
    if (webcamStream) {
      stopWebcam();
      return;
    }
    stopSweep();
    if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
      window.alert("Webcam API requires HTTPS or localhost.");
      return;
    }
    try {
      webcamStream = await navigator.mediaDevices.getUserMedia({
        video: { width: CONSTANTS.width, height: CONSTANTS.height },
        audio: false,
      });
      webcamVideo.srcObject = webcamStream;
      await webcamVideo.play();
      webcamBtn.setAttribute("aria-pressed", "true");
      webcamBtn.textContent = "Stop Webcam";
      processWebcamFrame();
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      window.alert("Could not open webcam: " + msg);
      stopWebcam();
    }
  });

  resetFaultBtn.addEventListener("click", () => {
    if (parseInt(distEl.value, 10) >= CONSTANTS.stopCm) {
      state.latchedFault = "OK";
      state.fsmMode = "GO";
    }
    requestAnimationFrame(updateSyntheticSim);
  });

  /** @type {Record<string, { offset: number, curve: number, dist: number, visible: boolean }>} */
  const presets = {
    forward: { offset: 8, curve: 10, dist: 85, visible: true },
    curve: { offset: 10, curve: 42, dist: 85, visible: true },
    drift: { offset: 72, curve: 32, dist: 85, visible: true },
    obstacle: { offset: 0, curve: 0, dist: 12, visible: true },
    lost: { offset: 0, curve: 0, dist: 85, visible: false },
  };

  document.querySelectorAll("[data-preset]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const key = btn.getAttribute("data-preset") || "";
      const p = presets[key];
      if (!p) return;
      if (webcamStream) stopWebcam();
      stopSweep();
      if (p.dist >= CONSTANTS.stopCm) state.latchedFault = "OK";
      state.fsmMode = "GO";
      offsetEl.value = String(p.offset);
      curveEl.value = String(p.curve);
      distEl.value = String(p.dist);
      presentEl.checked = p.visible;
      requestAnimationFrame(updateSyntheticSim);
    });
  });

  [offsetEl, curveEl, distEl, presentEl, curveSlowEl, approachSlowEl].forEach((el) => {
    if (el) el.addEventListener("input", updateSyntheticSim);
  });

  autoBtn.addEventListener("click", () => {
    if (webcamStream) stopWebcam();
    if (sweepTimer !== null) {
      stopSweep();
      return;
    }
    state.latchedFault = "OK";
    autoBtn.setAttribute("aria-pressed", "true");
    autoBtn.textContent = "Stop Sweep";
    let tick = 0;
    sweepTimer = window.setInterval(() => {
      tick += 0.08;
      if (parseInt(distEl.value, 10) >= CONSTANTS.stopCm && state.latchedFault !== "OK") {
        state.latchedFault = "OK";
      }
      offsetEl.value = String(Math.round(52 * Math.sin(tick)));
      curveEl.value = String(Math.round(35 * Math.cos(tick * 1.3)));
      distEl.value = String(tick % 12 > 9.5 ? 14 : 85);
      requestAnimationFrame(updateSyntheticSim);
    }, 50);
  });

  document.addEventListener("keydown", (event) => {
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    const target = /** @type {HTMLElement | null} */ (event.target);
    if (target && (target.tagName === "TEXTAREA" || target.isContentEditable)) return;
    if (event.key === "r" || event.key === "R") {
      resetFaultBtn.click();
    }
  });

  document.addEventListener("visibilitychange", () => {
    if (!document.hidden) return;
    stopSweep();
    if (webcamStream) stopWebcam();
  });

  requestAnimationFrame(updateSyntheticSim);
}

if (typeof document !== "undefined") {
  initBrowserSimulator();
}

if (typeof module !== "undefined" && module.exports) {
  module.exports = {
    CONSTANTS,
    bandCx,
    clampPwm,
    createSimState,
    evaluateDecision,
    rampPwm,
    rgbToOpenCvHsv,
  };
}
