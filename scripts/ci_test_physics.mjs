#!/usr/bin/env node
/**
 * CI Gate 3: Headless 6-DoF Three.js Physics, FDI & Dual-Propulsion Verification.
 * Runs visualization/web/live_physics.js directly in Node.js (no browser needed)
 * across Nadir capture, Chemical Hohmann burn, Electric Ion spiral, and FDI fault isolation.
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  LiveCubeSatEngine,
  quatToDcm,
  eulerZyxToQuat,
  dcmToQuat,
  quatAngleErrDeg,
} from '../visualization/web/live_physics.js';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const ROOT = path.resolve(__dirname, '..');

function assert(cond, msg) {
  if (!cond) {
    console.error(`  [FAIL] ${msg}`);
    process.exit(1);
  }
}

// 1. Quaternion / DCM passive equivalence sanity check
{
  const q = eulerZyxToQuat(0.35, -0.42, 0.78);
  const qNorm = Math.hypot(q[0], q[1], q[2], q[3]);
  assert(Math.abs(qNorm - 1.0) < 1e-14, `Quaternion unit norm violated: ${qNorm}`);
  const A = quatToDcm(q);
  const qBack = dcmToQuat(A);
  const errDeg = quatAngleErrDeg(q, qBack);
  assert(errDeg < 1e-11, `Quaternion <-> DCM round-trip error too large: ${errDeg} deg`);
  console.log(`  [PASS] Quaternion <-> DCM passive round-trip: err = ${errDeg.toExponential(2)} deg`);
}

// 2. Load default 1U LEO 512 km scenario & verify Nadir capture + unit norm + finite states
const defaultScen = JSON.parse(fs.readFileSync(path.join(ROOT, 'scenarios', 'default_1u_leo_512km.json'), 'utf8'));
const eng = new LiveCubeSatEngine();
eng.applyScenario(defaultScen);
eng.setUseC99Sil(false);

const snap0 = eng.getSnapshot();
assert(snap0.target_err_deg > 30.0, `Expected initial tumble > 30 deg, got ${snap0.target_err_deg}`);

for (let k = 0; k < 500; k++) {
  eng.stepOnce();
}
const snapNadir = eng.getSnapshot();
assert(Number.isFinite(snapNadir.target_err_deg) && snapNadir.target_err_deg < 1.0,
  `Nadir lock failed to settle < 1.0 deg after 50 s (got ${snapNadir.target_err_deg.toFixed(3)} deg)`);
assert(Number.isFinite(snapNadir.att_err_deg) && snapNadir.att_err_deg < 2.0,
  `MEKF attitude error too large after 50 s: ${snapNadir.att_err_deg.toFixed(3)} deg`);
const qTrueNorm = Math.hypot(...snapNadir.q_true);
assert(Math.abs(qTrueNorm - 1.0) < 1e-10, `q_true norm drift: ${qTrueNorm}`);
console.log(`  [PASS] 50 s Nadir Capture: targetErr = ${snapNadir.target_err_deg.toFixed(4)} deg, MEKF = ${snapNadir.att_err_deg.toFixed(4)} deg`);

// 3. Chemical Hohmann +138 km burn: verify < 2 deg gate, apogee climb, and Tsiolkovsky depletion
const fuelBefore = snapNadir.m_prop_kg;
const apoBefore = snapNadir.apogee_km;
eng.setPropulsionType('chemical');
eng.startManeuver('hohmann');

let burnedSteps = 0;
let maxAlignDuringBurn = 0;
for (let k = 0; k < 500; k++) {
  eng.stepOnce();
  const s = eng.getSnapshot();
  if (s.throttle > 0.01) {
    burnedSteps++;
    if (s.burn_align_err_deg > maxAlignDuringBurn) maxAlignDuringBurn = s.burn_align_err_deg;
  }
}
const snapHoh = eng.getSnapshot();
assert(burnedSteps > 20, `Chemical Hohmann did not ignite (burnedSteps=${burnedSteps})`);
assert(maxAlignDuringBurn <= 2.05, `Burn alignment gate violated: ${maxAlignDuringBurn.toFixed(3)} deg`);
assert(snapHoh.apogee_km > apoBefore + 15.0,
  `Expected apogee climb > +15 km during Hohmann burn (before=${apoBefore.toFixed(1)}, after=${snapHoh.apogee_km.toFixed(1)})`);
assert(snapHoh.m_prop_kg < fuelBefore, `Propellant did not deplete (${fuelBefore} -> ${snapHoh.m_prop_kg})`);
assert(snapHoh.dv_used_m_s > 5.0, `Expected dv_used > 5 m/s, got ${snapHoh.dv_used_m_s}`);
console.log(
  `  [PASS] Chemical Hohmann Burn: Apogee ${apoBefore.toFixed(1)} -> ${snapHoh.apogee_km.toFixed(1)} km, ` +
  `dv=${snapHoh.dv_used_m_s.toFixed(2)} m/s, maxAlign=${maxAlignDuringBurn.toFixed(3)} deg`
);

// 4. Electric Ion Spiral: switch engine and confirm lower mass flow + active ion burn
const dvBeforeIon = snapHoh.dv_used_m_s;
eng.setPropulsionType('electric');
eng.startManeuver('spiral');
let ionSteps = 0;
for (let k = 0; k < 300; k++) {
  eng.stepOnce();
  if (eng.getSnapshot().throttle > 0.01) ionSteps++;
}
const snapIon = eng.getSnapshot();
assert(ionSteps > 10, `Electric Ion spiral did not ignite (ionSteps=${ionSteps})`);
assert(snapIon.dv_used_m_s > dvBeforeIon, `Electric Ion did not accumulate dv`);
console.log(`  [PASS] Electric Ion Spiral: active steps=${ionSteps}, dv=${snapIon.dv_used_m_s.toFixed(2)} m/s, fuel=${snapIon.m_prop_kg.toFixed(4)} kg`);

// 5. FDI Fault Injection Test: +25 uT bias on X-axis must be detected & isolated
eng.startManeuver('none');
eng.setFdiEnabled(true);
eng.setFault(0, 'bias');
let detected = false;
for (let k = 0; k < 60; k++) {
  eng.stepOnce();
  const s = eng.getSnapshot();
  if (s.fault_flags && s.fault_flags[0]) {
    detected = true;
    break;
  }
}
assert(detected, 'FDI failed to detect and isolate injected +25 uT magnetometer X-axis bias');
console.log('  [PASS] Live Magnetometer FDI: +25 uT X-axis bias detected and isolated cleanly');

// 6. Verify 3U SSO scenario loads cleanly and matches 600 km / 97.8 deg
const ssoScen = JSON.parse(fs.readFileSync(path.join(ROOT, 'scenarios', '3u_sso_earth_obs.json'), 'utf8'));
eng.applyScenario(ssoScen);
eng.stepOnce();
const snap3u = eng.getSnapshot();
assert(Math.abs(snap3u.alt_km - 600.0) < 5.0, `3U SSO altitude mismatch: ${snap3u.alt_km}`);
assert(Math.abs(snap3u.inc_deg - 97.8) < 0.5, `3U SSO inclination mismatch: ${snap3u.inc_deg}`);
console.log(`  [PASS] 3U SSO Scenario Apply: h=${snap3u.alt_km.toFixed(2)} km, i=${snap3u.inc_deg.toFixed(2)} deg`);

console.log('\nHeadless 6-DoF physics & propulsion verification PASSED.');
