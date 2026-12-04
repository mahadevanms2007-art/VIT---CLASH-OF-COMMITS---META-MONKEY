import assert from "node:assert/strict";
import { createRequire } from "node:module";

const require = createRequire(import.meta.url);
const sim = require("../web/app.js");

const { SIM_CONSTANTS, clampPwm, rampPwm, rgbToOpenCvHsv, bandCx, computeNextSimState } = sim;

// 1. PWM clamping and deadband floor
assert.equal(clampPwm(0), 0);
assert.equal(clampPwm(45), SIM_CONSTANTS.MIN_PWM);
assert.equal(clampPwm(-45), -SIM_CONSTANTS.MIN_PWM);
assert.equal(clampPwm(160), 160);
assert.equal(clampPwm(250), SIM_CONSTANTS.MAX_PWM);
assert.equal(clampPwm(-250), -SIM_CONSTANTS.MAX_PWM);

// 2. Slew-rate ramping and zero-crossing reversal guard
assert.equal(rampPwm(150, -150), 0);
assert.equal(rampPwm(150, 0), 0);
assert.equal(rampPwm(0, 170), SIM_CONSTANTS.MIN_PWM);
assert.equal(rampPwm(130, 175, 25), 155);

// 3. RGB -> OpenCV HSV conversion
const [hGreen, sGreen, vGreen] = rgbToOpenCvHsv(0, 255, 0);
assert.equal(Math.round(hGreen), 60);
assert.equal(Math.round(sGreen), 255);
assert.equal(Math.round(vGreen), 255);
const [hBlack, sBlack, vBlack] = rgbToOpenCvHsv(0, 0, 0);
assert.deepEqual([hBlack, sBlack, vBlack], [0, 0, 0]);

// 4. Band centroid tracker
const emptyMask = new Uint8Array(SIM_CONSTANTS.W * SIM_CONSTANTS.H);
assert.deepEqual(bandCx(emptyMask, SIM_CONSTANTS.NEAR_TOP, SIM_CONSTANTS.NEAR_BOT), [null, 0]);

const stripeMask = new Uint8Array(SIM_CONSTANTS.W * SIM_CONSTANTS.H);
for (let y = SIM_CONSTANTS.NEAR_TOP; y < SIM_CONSTANTS.NEAR_BOT; y++) {
  for (let x = 150; x < 171; x++) {
    stripeMask[y * SIM_CONSTANTS.W + x] = 1;
  }
}
const [cx, area] = bandCx(stripeMask, SIM_CONSTANTS.NEAR_TOP, SIM_CONSTANTS.NEAR_BOT);
assert.ok(cx !== null && Math.abs(cx - 160) < 0.1);
assert.ok(area > 0);

// 5. FSM + latched obstacle fault transitions
let st = { fsmMode: "GO", latchedFault: "OK", prevL: 0, prevR: 0 };
let res = computeNextSimState(st, true, 5, 85);
assert.equal(res.cls, "ok");
assert.match(res.serialCmd, /^M,\d+,\d+,200$/);

st = res.state;
res = computeNextSimState(st, true, 65, 85);
assert.equal(res.state.fsmMode, "RECENTRE");
assert.equal(res.serialCmd, "S");

res = computeNextSimState(res.state, true, 65, 85);
assert.match(res.status, /^NUDGE/);
assert.equal(res.state.prevL, SIM_CONSTANTS.PIVOT_PWM);
assert.equal(res.state.prevR, -SIM_CONSTANTS.PIVOT_PWM);

res = computeNextSimState(res.state, true, 10, 85);
assert.equal(res.state.fsmMode, "GO");
assert.match(res.status, /^CENTRED/);

res = computeNextSimState(res.state, true, 0, 12);
assert.equal(res.state.latchedFault, "FAULT_OBSTACLE");
assert.equal(res.serialCmd, "ERR,LATCHED,FAULT_OBSTACLE");

// Remains latched even when distance returns >= 20cm
res = computeNextSimState(res.state, true, 0, 85);
assert.equal(res.state.latchedFault, "FAULT_OBSTACLE");
assert.equal(res.cls, "danger");

console.log("WEB_SIM_JS_TESTS_PASS (5/5 suites)");
