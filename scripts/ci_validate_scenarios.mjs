#!/usr/bin/env node
/**
 * CI Gate 2: Unified Parametric Scenario Schema & Physical Validity Auditor.
 * Validates every scenarios/*.json file against schema_version 1, SPD inertia,
 * orbital bounds, sensor/actuator sanity, fault schedules, and propulsion blocks.
 */

import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const SCENARIOS_DIR = path.resolve(__dirname, '..', 'scenarios');
const ID_RE = /^[a-zA-Z0-9_-]{1,64}$/;

function assert(cond, msg) {
  if (!cond) throw new Error(msg);
}

function isFiniteNum(v) {
  return typeof v === 'number' && Number.isFinite(v);
}

function assertVec3(v, name) {
  assert(Array.isArray(v) && v.length === 3 && v.every(isFiniteNum), `${name} must be a finite 3-element array`);
}

function isSymmetricPositiveDefinite3x3(diag, off) {
  const [jxx, jyy, jzz] = diag;
  const [jxy, jxz, jyz] = off;
  // Sylvester's criterion on symmetric 3x3 inertia tensor J
  const m1 = jxx;
  const m2 = jxx * jyy - jxy * jxy;
  const m3 =
    jxx * (jyy * jzz - jyz * jyz) -
    jxy * (jxy * jzz - jyz * jxz) +
    jxz * (jxy * jyz - jyy * jxz);
  return m1 > 0 && m2 > 0 && m3 > 0;
}

const files = fs.readdirSync(SCENARIOS_DIR).filter((f) => f.endsWith('.json')).sort();
assert(files.length >= 4, `Expected at least 4 scenario presets, found ${files.length}`);

let passed = 0;
for (const file of files) {
  const fullPath = path.join(SCENARIOS_DIR, file);
  const raw = fs.readFileSync(fullPath, 'utf8');
  let scen;
  try {
    scen = JSON.parse(raw);
  } catch (err) {
    throw new Error(`${file}: invalid JSON (${err.message})`);
  }

  const stem = file.replace(/\.json$/, '');
  assert(scen.schema_version === 1, `${file}: schema_version must be 1`);
  assert(typeof scen.id === 'string' && ID_RE.test(scen.id), `${file}: invalid id "${scen.id}"`);
  assert(scen.id === stem, `${file}: id "${scen.id}" must match filename stem "${stem}"`);
  assert(typeof scen.name === 'string' && scen.name.trim().length > 0, `${file}: missing name`);

  // Orbit block
  const o = scen.orbit;
  assert(o && typeof o === 'object', `${file}: missing orbit block`);
  assert(isFiniteNum(o.alt_km) && o.alt_km >= 160 && o.alt_km <= 36000, `${file}: alt_km out of range (${o.alt_km})`);
  assert(isFiniteNum(o.inc_deg) && o.inc_deg >= 0 && o.inc_deg <= 180, `${file}: inc_deg out of range (${o.inc_deg})`);
  assert(isFiniteNum(o.dt_s) && o.dt_s > 0 && o.dt_s <= 1.0, `${file}: dt_s out of range (${o.dt_s})`);
  assert(isFiniteNum(o.duration_s) && o.duration_s >= 60, `${file}: duration_s must be >= 60 s`);
  assertVec3(o.sun_eci, `${file}: orbit.sun_eci`);
  const sunNorm = Math.hypot(...o.sun_eci);
  assert(Math.abs(sunNorm - 1.0) < 1e-3, `${file}: orbit.sun_eci must be unit vector (norm=${sunNorm})`);
  assert(o.rho_atm_override === null || (isFiniteNum(o.rho_atm_override) && o.rho_atm_override >= 0),
    `${file}: orbit.rho_atm_override must be null or >= 0`);

  // Spacecraft block
  const s = scen.spacecraft;
  assert(s && typeof s === 'object', `${file}: missing spacecraft block`);
  assert(['1U', '3U', '6U'].includes(s.class), `${file}: spacecraft.class must be 1U, 3U, or 6U`);
  assertVec3(s.J_diag_kgm2, `${file}: spacecraft.J_diag_kgm2`);
  assertVec3(s.J_offdiag_kgm2, `${file}: spacecraft.J_offdiag_kgm2`);
  assert(isSymmetricPositiveDefinite3x3(s.J_diag_kgm2, s.J_offdiag_kgm2),
    `${file}: inertia tensor J is NOT symmetric positive definite!`);
  assert(isFiniteNum(s.sat_area_m2) && s.sat_area_m2 > 0, `${file}: sat_area_m2 must be > 0`);
  assert(isFiniteNum(s.C_D) && s.C_D > 0 && s.C_D <= 5.0, `${file}: C_D out of physical range`);

  // Initial & sensors & actuators & control_estimation
  assert(scen.initial && typeof scen.initial === 'object', `${file}: missing initial block`);
  assertVec3(scen.initial.live_euler_deg, `${file}: initial.live_euler_deg`);
  assertVec3(scen.initial.live_w_deg_s, `${file}: initial.live_w_deg_s`);

  const sens = scen.sensors;
  assert(sens && typeof sens === 'object', `${file}: missing sensors block`);
  assertVec3(sens.mag_bias_uT, `${file}: sensors.mag_bias_uT`);
  assert(isFiniteNum(sens.mag_sigma_uT) && sens.mag_sigma_uT >= 0, `${file}: mag_sigma_uT must be >= 0`);

  const f = scen.faults;
  assert(f && Array.isArray(f.schedule), `${file}: faults.schedule must be an array`);
  for (const item of f.schedule) {
    assert([1, 2, 3].includes(item.axis), `${file}: fault axis must be 1, 2, or 3`);
    assert(['bias', 'stuck', 'noise'].includes(item.type), `${file}: invalid fault type "${item.type}"`);
    assert(isFiniteNum(item.t_start) && isFiniteNum(item.t_end) && item.t_end >= item.t_start,
      `${file}: invalid fault window [${item.t_start}, ${item.t_end}]`);
  }

  const act = scen.actuators;
  assert(act && isFiniteNum(act.mtq_m_max_Am2) && act.mtq_m_max_Am2 > 0, `${file}: invalid mtq_m_max_Am2`);
  assert(isFiniteNum(act.rw_T_max_mNm) && act.rw_T_max_mNm > 0, `${file}: invalid rw_T_max_mNm`);
  assert(isFiniteNum(act.rw_h_max_mNms) && act.rw_h_max_mNms > 0, `${file}: invalid rw_h_max_mNms`);

  const ce = scen.control_estimation;
  assert(ce && isFiniteNum(ce.pd_kp) && ce.pd_kp > 0 && isFiniteNum(ce.pd_kd) && ce.pd_kd > 0,
    `${file}: invalid control gains`);

  // Phase 7 propulsion block
  const p = scen.propulsion;
  assert(p && typeof p === 'object', `${file}: missing propulsion block`);
  assert(['chemical', 'electric'].includes(p.type), `${file}: propulsion.type must be chemical or electric`);
  assert(isFiniteNum(p.m_dry_kg) && p.m_dry_kg > 0, `${file}: m_dry_kg must be > 0`);
  assert(isFiniteNum(p.m_prop_kg) && p.m_prop_kg >= 0, `${file}: m_prop_kg must be >= 0`);
  assert(isFiniteNum(p.chem_thrust_N) && p.chem_thrust_N > 0, `${file}: chem_thrust_N must be > 0`);
  assert(isFiniteNum(p.chem_isp_s) && p.chem_isp_s > 0, `${file}: chem_isp_s must be > 0`);
  assert(isFiniteNum(p.elec_thrust_N) && p.elec_thrust_N > 0, `${file}: elec_thrust_N must be > 0`);
  assert(isFiniteNum(p.elec_isp_s) && p.elec_isp_s > 0, `${file}: elec_isp_s must be > 0`);
  assertVec3(p.nozzle_dir_b, `${file}: propulsion.nozzle_dir_b`);
  assertVec3(p.r_thr_offset_m, `${file}: propulsion.r_thr_offset_m`);
  assert(isFiniteNum(p.burn_align_tol_deg) && p.burn_align_tol_deg > 0 && p.burn_align_tol_deg <= 45,
    `${file}: burn_align_tol_deg out of range`);

  passed++;
  console.log(`  [PASS] ${file} (${s.class}, h=${o.alt_km} km, i=${o.inc_deg} deg, prop=${p.type})`);
}

console.log(`\nScenario schema validation PASSED (${passed}/${files.length} presets).`);
