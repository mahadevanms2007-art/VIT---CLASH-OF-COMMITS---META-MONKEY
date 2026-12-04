"use strict";

const SIM_CONSTANTS = Object.freeze({
  W: 320,
  H: 240,
  NEAR_TOP: 170,
  NEAR_BOT: 240,
  FAR_TOP: 90,
  FAR_BOT: 170,
  MIN_PIXELS: 300,
  BAND_MIN: 80,
  OUT_TOL: 30,
  IN_TOL: 15,
  FORWARD_PWM: 150,
  MAX_PWM: 175,
  STEER_GAIN: 0.28,
  PIVOT_PWM: 135,
  MIN_PWM: 130,
  STOP_CM: 20,
});

const PRESETS = Object.freeze({
  forward: { offset: 12, curve: 18, dist: 85, visible: true },
  drift: { offset: 72, curve: 35, dist: 85, visible: true },
  obstacle: { offset: 0, curve: 0, dist: 12, visible: true },
  lost: { offset: 0, curve: 0, dist: 85, visible: false },
});

function clampPwm(v) {
  const rounded = Math.max(-SIM_CONSTANTS.MAX_PWM, Math.min(SIM_CONSTANTS.MAX_PWM, Math.round(v)));
  if (rounded === 0) return 0;
  return Math.abs(rounded) >= SIM_CONSTANTS.MIN_PWM
    ? rounded
    : (rounded > 0 ? SIM_CONSTANTS.MIN_PWM : -SIM_CONSTANTS.MIN_PWM);
}

function rampPwm(prev, target, maxStep = 40) {
  const targetInt = Math.round(target);
  if (targetInt === 0) return 0;
  if (prev !== 0 && (prev > 0) !== (targetInt > 0)) return 0;
  const delta = targetInt - prev;
  if (Math.abs(delta) <= maxStep) return clampPwm(targetInt);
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
  const v = max * 255;
  return [h / 2, s, v];
}

function bandCx(mask, top, bot) {
  const { W, BAND_MIN } = SIM_CONSTANTS;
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
      if (curScore > bestScore && (x - curStart) >= 6) {
        bestScore = curScore;
        bestStart = curStart;
        bestEnd = x - 1;
      }
      curStart = -1;
      curScore = 0;
    }
  }
  if (bestStart === -1) return [null, 0];
  return [(bestStart + bestEnd) / 2.0, bestScore];
}

function computeNextSimState(state, found, err, dist) {
  const next = { ...state };
  if (dist < SIM_CONSTANTS.STOP_CM) {
    next.latchedFault = "FAULT_OBSTACLE";
  }

  const roundedErr = Math.round(err);
  const errSign = roundedErr >= 0 ? "+" : "";

  if (next.latchedFault !== "OK") {
    next.fsmMode = "GO";
    next.prevL = 0;
    next.prevR = 0;
    return {
      state: next,
      status: `LATCHED ${next.latchedFault} - RESET (R) REQUIRED`,
      serialCmd: `ERR,LATCHED,${next.latchedFault}`,
      cls: "danger",
    };
  }
  if (!found) {
    next.fsmMode = "GO";
    next.prevL = 0;
    next.prevR = 0;
    return {
      state: next,
      status: "NO GREEN - STOPPED",
      serialCmd: "S",
      cls: "danger",
    };
  }
  if (next.fsmMode === "GO") {
    if (Math.abs(err) > SIM_CONSTANTS.OUT_TOL) {
      next.fsmMode = "RECENTRE";
      next.prevL = 0;
      next.prevR = 0;
      return {
        state: next,
        status: `OFF CENTRE error=${errSign}${roundedErr} - STOP`,
        serialCmd: "S",
        cls: "warn",
      };
    }
    const corr = SIM_CONSTANTS.STEER_GAIN * err;
    next.prevL = rampPwm(next.prevL, SIM_CONSTANTS.FORWARD_PWM + corr);
    next.prevR = rampPwm(next.prevR, SIM_CONSTANTS.FORWARD_PWM - corr);
    return {
      state: next,
      status: `ON TAPE - FORWARD error=${errSign}${roundedErr}`,
      serialCmd: `M,${next.prevL},${next.prevR},200`,
      cls: "ok",
    };
  }
  if (Math.abs(err) <= SIM_CONSTANTS.IN_TOL) {
    next.fsmMode = "GO";
    const corr = SIM_CONSTANTS.STEER_GAIN * err;
    next.prevL = rampPwm(next.prevL, SIM_CONSTANTS.FORWARD_PWM + corr);
    next.prevR = rampPwm(next.prevR, SIM_CONSTANTS.FORWARD_PWM - corr);
    return {
      state: next,
      status: `CENTRED error=${errSign}${roundedErr} - RESUMING`,
      serialCmd: `M,${next.prevL},${next.prevR},200`,
      cls: "ok",
    };
  }
  const d = err > 0 ? 1 : -1;
  const ms = Math.min(100, Math.round(35 + 0.8 * Math.abs(err)));
  next.prevL = SIM_CONSTANTS.PIVOT_PWM * d;
  next.prevR = -SIM_CONSTANTS.PIVOT_PWM * d;
  return {
    state: next,
    status: `NUDGE error=${errSign}${roundedErr} ${d > 0 ? "right" : "left"}`,
    serialCmd: `M,${next.prevL},${next.prevR},${ms}`,
    cls: "warn",
  };
}

function initApp() {
  const video = document.getElementById("demoVideo");
  const unmuteBtn = document.getElementById("unmuteBtn");
  const chapterBtns = Array.from(document.querySelectorAll("[data-seek]"));
  const presetBtns = Array.from(document.querySelectorAll("[data-preset]"));

  if (unmuteBtn && video) {
    unmuteBtn.addEventListener("click", () => {
      video.muted = !video.muted;
      unmuteBtn.setAttribute("aria-pressed", String(!video.muted));
      unmuteBtn.innerHTML = video.muted
        ? '<span aria-hidden="true">🔊</span> Unmute Voice &amp; Music'
        : '<span aria-hidden="true">🔇</span> Mute Voice &amp; Music';
      video.play().catch(() => {});
    });
  }

  chapterBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      if (!video) return;
      const t = parseFloat(btn.getAttribute("data-seek") || "");
      if (!Number.isNaN(t)) {
        chapterBtns.forEach((b) => b.setAttribute("aria-pressed", String(b === btn)));
        video.currentTime = t;
        video.play().catch(() => {});
      }
    });
  });

  const offsetEl = document.getElementById("tapeOffset");
  const curveEl = document.getElementById("tapeCurve");
  const distEl = document.getElementById("obstacleDist");
  const presentEl = document.getElementById("tapePresent");
  const autoBtn = document.getElementById("autoDemoBtn");
  const webcamBtn = document.getElementById("webcamBtn");
  const resetFaultBtn = document.getElementById("resetFaultBtn");
  const webcamVideo = document.getElementById("webcamFeed");
  const simNotice = document.getElementById("simNotice");
  const simLiveAnnouncement = document.getElementById("simLiveAnnouncement");

  const offsetOut = document.getElementById("offsetReadout");
  const curveOut = document.getElementById("curveReadout");
  const distOut = document.getElementById("distReadout");
  const simErr = document.getElementById("simErr");
  const simConf = document.getElementById("simConf");
  const simState = document.getElementById("simState");
  const simFault = document.getElementById("simFault");
  const simSerial = document.getElementById("simSerial");
  const simPwm = document.getElementById("simPwm");
  const canvas = document.getElementById("hudCanvas");

  if (!canvas || !offsetEl || !curveEl || !distEl || !presentEl) return;
  const ctx = canvas.getContext("2d", { willReadFrequently: true });
  if (!ctx) return;

  let webcamStream = null;
  let webcamRaf = null;
  let sweepTimer = null;
  let lastLiveTag = "";
  let simStateObj = { fsmMode: "GO", latchedFault: "OK", prevL: 0, prevR: 0 };

  function showNotice(msg) {
    if (!simNotice) return;
    simNotice.textContent = msg;
    simNotice.classList.remove("is-hidden");
  }

  function clearNotice() {
    if (!simNotice) return;
    simNotice.textContent = "";
    simNotice.classList.add("is-hidden");
  }

  function drawHudCanvas(status, cls, err, dist, conf) {
    const { W, H, FAR_TOP, NEAR_TOP, NEAR_BOT } = SIM_CONSTANTS;
    ctx.strokeStyle = "rgba(0, 200, 255, 0.85)";
    ctx.lineWidth = 1;
    [FAR_TOP, NEAR_TOP, NEAR_BOT - 1].forEach((y) => {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(W, y);
      ctx.stroke();
    });
    ctx.strokeStyle = "rgba(255, 255, 0, 0.85)";
    ctx.beginPath();
    ctx.moveTo(W / 2, 0);
    ctx.lineTo(W / 2, H);
    ctx.stroke();

    ctx.fillStyle = "rgba(8, 12, 18, 0.78)";
    ctx.fillRect(0, 0, W, 26);
    ctx.fillRect(0, H - 26, W, 26);
    ctx.font = "bold 11px monospace";
    ctx.fillStyle = cls === "danger" ? "#f87171" : (cls === "warn" ? "#fbbf24" : "#00ff66");
    ctx.fillText(status.slice(0, 44), 8, 17);
    ctx.fillStyle = "#fde047";
    ctx.fillText(`err=${err >= 0 ? "+" : ""}${Math.round(err)}px conf=${conf.toFixed(2)} d=${dist}cm`, 8, H - 9);
  }

  function applyFsmAndHud(found, err, dist, conf) {
    const step = computeNextSimState(simStateObj, found, err, dist);
    simStateObj = step.state;
    drawHudCanvas(step.status, step.cls, err, dist, conf);

    const icon = step.cls === "danger" ? "⛔ " : (step.cls === "warn" ? "⚠ " : "✓ ");
    simErr.textContent = `${err >= 0 ? "+" : ""}${err.toFixed(1)} px`;
    simConf.textContent = conf.toFixed(2);
    simState.textContent = icon + step.status;
    simState.className = step.cls;
    simFault.textContent = simStateObj.latchedFault === "OK" ? "✓ OK" : `⛔ ${simStateObj.latchedFault}`;
    simFault.className = simStateObj.latchedFault === "OK" ? "ok" : "danger";
    simSerial.textContent = step.serialCmd;
    simPwm.textContent = `L: ${simStateObj.prevL} | R: ${simStateObj.prevR}`;

    offsetEl.setAttribute("aria-valuenow", offsetEl.value);
    offsetEl.setAttribute("aria-valuetext", `${offsetEl.value} pixels`);
    curveEl.setAttribute("aria-valuenow", curveEl.value);
    curveEl.setAttribute("aria-valuetext", `${curveEl.value} pixels`);
    distEl.setAttribute("aria-valuenow", distEl.value);
    distEl.setAttribute("aria-valuetext", `${distEl.value} centimeters`);

    const tag = `${simStateObj.latchedFault}:${step.cls}:${step.status.split(" error=")[0]}`;
    if (simLiveAnnouncement && tag !== lastLiveTag) {
      lastLiveTag = tag;
      simLiveAnnouncement.textContent = `Simulator state: ${step.status}, fault ${simStateObj.latchedFault}`;
    }
  }

  function stopSweep() {
    if (!sweepTimer) return;
    clearInterval(sweepTimer);
    sweepTimer = null;
    if (autoBtn) {
      autoBtn.setAttribute("aria-pressed", "false");
      autoBtn.textContent = "Auto-Drive Sweep";
    }
  }

  function updateSyntheticSim() {
    if (webcamStream) return;
    const { W, H } = SIM_CONSTANTS;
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

    ctx.fillStyle = "#d9dde2";
    ctx.fillRect(0, 0, W, H);
    ctx.fillStyle = "#0a0e14";
    ctx.fillRect(W, 0, W, H);

    if (visible) {
      ctx.strokeStyle = "#26c42d";
      ctx.lineWidth = 28;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(farCx, 0);
      ctx.lineTo(nearCx, H);
      ctx.stroke();

      ctx.strokeStyle = "#ffffff";
      ctx.lineWidth = 28;
      ctx.beginPath();
      ctx.moveTo(W + farCx, 0);
      ctx.lineTo(W + nearCx, H);
      ctx.stroke();
    }

    applyFsmAndHud(visible, err, dist, visible ? 0.98 : 0.0);
  }

  function processWebcamFrame() {
    if (!webcamStream) return;
    const { W, H, FAR_TOP, FAR_BOT, NEAR_TOP, NEAR_BOT, MIN_PIXELS } = SIM_CONSTANTS;
    if (webcamVideo && webcamVideo.readyState >= 2) {
      ctx.drawImage(webcamVideo, 0, 0, W, H);
      const camImg = ctx.getImageData(0, 0, W, H);
      const data = camImg.data;
      const maskImg = ctx.createImageData(W, H);
      const mOut = maskImg.data;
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
      ctx.putImageData(maskImg, W, 0);

      let found = false;
      let err = 0.0;
      let conf = 0.0;
      if (totalGreen >= MIN_PIXELS) {
        let [near, nearArea] = bandCx(bin, NEAR_TOP, NEAR_BOT);
        let [far, farArea] = bandCx(bin, FAR_TOP, FAR_BOT);
        if (near !== null || far !== null) {
          const both = near !== null && far !== null;
          if (near === null) near = far;
          if (far === null) far = near;
          err = 0.6 * (near - W / 2) + 0.4 * (far - W / 2);
          conf = Math.min(1.0, ((nearArea + farArea) / Math.max(1, totalGreen)) * (both ? 1.0 : 0.65));
          found = true;
        }
      }
      const dist = parseInt(distEl.value, 10);
      distOut.textContent = `${dist} cm`;
      applyFsmAndHud(found, err, dist, conf);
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
    if (webcamBtn) {
      webcamBtn.setAttribute("aria-pressed", "false");
      webcamBtn.textContent = "Use Laptop Webcam";
    }
    updateSyntheticSim();
  }

  if (webcamBtn) {
    webcamBtn.addEventListener("click", async () => {
      clearNotice();
      if (webcamStream) {
        stopWebcam();
        return;
      }
      stopSweep();
      if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
        showNotice("Webcam API requires HTTPS or localhost in a modern browser.");
        return;
      }
      try {
        webcamStream = await navigator.mediaDevices.getUserMedia({ video: { width: 320, height: 240 }, audio: false });
        if (webcamVideo) {
          webcamVideo.srcObject = webcamStream;
          await webcamVideo.play();
        }
        webcamBtn.setAttribute("aria-pressed", "true");
        webcamBtn.textContent = "Stop Webcam";
        processWebcamFrame();
      } catch (e) {
        showNotice(`Could not access laptop webcam in browser: ${e && e.message ? e.message : String(e)}`);
        stopWebcam();
      }
    });
  }

  if (resetFaultBtn) {
    resetFaultBtn.addEventListener("click", () => {
      clearNotice();
      const dist = parseInt(distEl.value, 10);
      if (dist >= SIM_CONSTANTS.STOP_CM) {
        simStateObj.latchedFault = "OK";
        simStateObj.fsmMode = "GO";
      } else {
        showNotice("Reset blocked (ERR,RESET_BLOCKED): ultrasonic distance is still < 20 cm.");
      }
      updateSyntheticSim();
    });
  }

  presetBtns.forEach((btn) => {
    btn.addEventListener("click", () => {
      clearNotice();
      const p = PRESETS[btn.getAttribute("data-preset") || ""];
      if (!p) return;
      if (webcamStream) stopWebcam();
      stopSweep();
      presetBtns.forEach((b) => b.setAttribute("aria-pressed", String(b === btn)));
      if (p.dist >= SIM_CONSTANTS.STOP_CM) simStateObj.latchedFault = "OK";
      simStateObj.fsmMode = "GO";
      offsetEl.value = String(p.offset);
      curveEl.value = String(p.curve);
      distEl.value = String(p.dist);
      presentEl.checked = p.visible;
      updateSyntheticSim();
    });
  });

  [offsetEl, curveEl, distEl, presentEl].forEach((el) => {
    el.addEventListener("input", () => {
      presetBtns.forEach((b) => b.setAttribute("aria-pressed", "false"));
      updateSyntheticSim();
    });
  });

  if (autoBtn) {
    autoBtn.addEventListener("click", () => {
      clearNotice();
      if (webcamStream) stopWebcam();
      if (sweepTimer) {
        stopSweep();
        return;
      }
      presetBtns.forEach((b) => b.setAttribute("aria-pressed", "false"));
      simStateObj.latchedFault = "OK";
      autoBtn.setAttribute("aria-pressed", "true");
      autoBtn.textContent = "Stop Sweep";
      let tick = 0;
      sweepTimer = setInterval(() => {
        tick += 0.08;
        if (parseInt(distEl.value, 10) >= SIM_CONSTANTS.STOP_CM && simStateObj.latchedFault !== "OK") {
          simStateObj.latchedFault = "OK";
        }
        offsetEl.value = String(Math.round(55 * Math.sin(tick)));
        curveEl.value = String(Math.round(30 * Math.cos(tick * 1.3)));
        distEl.value = String(tick % 12 > 9.5 ? 14 : 85);
        updateSyntheticSim();
      }, 50);
    });
  }

  updateSyntheticSim();
}

if (typeof document !== "undefined") {
  initApp();
}

if (typeof module !== "undefined" && module.exports) {
  module.exports = {
    SIM_CONSTANTS,
    PRESETS,
    clampPwm,
    rampPwm,
    rgbToOpenCvHsv,
    bandCx,
    computeNextSimState,
  };
}
