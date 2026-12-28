/**
 * Parametric CubeSat ADCS — Real-Time Browser Physics Engine & Flight Software Core
 *
 * Pure browser-compatible ES module (zero Node imports, zero external deps).
 * 100% parametrically driven by Schema-v1 Scenario JSON (1U / 3U / 6U, arbitrary
 * LEO orbit, full 3x3 SPD inertia tensor, custom sensors, actuators, faults &
 * control/estimation gains), with exact backwards compatibility for default 1U
 * 512 km polar LEO (`default_1u_leo_512km`).
 *
 * Every physical constant, coordinate frame, quaternion convention, RK4
 * dynamics equation, sensor model, Star Tracker KOZ rule, and 9-state MEKF +
 * FDI flight software equation is matched bit-for-bit to the verified MATLAB
 * Problem 1–5, Phase 2 ADCS, Phase 3 ANSI C99 SIL, and Phase 6 Scenario Engine:
 *   - src/config_params.m, src/sim_p4_magnetic_field.m
 *   - adcs/adcs_config.m, adcs/adcs_space_environment.m, adcs/adcs_active_control.m
 *   - advanced_adcs/adv_config.m, advanced_adcs/adv_star_tracker.m, advanced_adcs/fsw_adcs_step.m
 *   - load_scenario.m
 *
 * Orientation Convention:
 *   - Scalar-first unit quaternion q = [q1, q2, q3, q4] = [qs, qx, qy, qz]
 *   - Passive Orbit->Body DCM: A(q) = (qs^2 - |qv|^2)*I + 2*qv*qv' - 2*qs*skew(qv)
 *   - Composition: A(q1 (x) q2) = A(q2) * A(q1)
 *   - Active Body->Orbit rotation for Three.js: THREE.Quaternion(q2, q3, q4, q1)
 *   - Exact LVLH kinematics: w_bo = w_bi + w0 * A(:, 2)
 */

const DEG2RAD = Math.PI / 180.0;
const RAD2DEG = 180.0 / Math.PI;

// ============================================================================
// Verified 1U CubeSat & 512 km Polar LEO Constants (MATLAB exact match)
// ============================================================================
const DT = 0.1; // 10 Hz FSW & RK4 plant step [s]

const J_DIAG = [2.1e-3, 2.0e-3, 1.9e-3]; // [kg*m^2]
const INV_J = [1.0 / 2.1e-3, 1.0 / 2.0e-3, 1.0 / 1.9e-3];
const J_MIN = 1.9e-3;

const R_E_KM = 6378.140;
const ALT_KM = 512.0;
const R0_KM = R_E_KM + ALT_KM; // 6890.140 km
const R_E_M = R_E_KM * 1000.0;
const R0_M = R0_KM * 1000.0;

const MU = 3.98601e14; // [m^3/s^2]
const W0 = Math.sqrt(MU / (R0_M * R0_M * R0_M)); // ~0.00110389336 rad/s
const V_ORB = W0 * R0_M;
const WE = 7.29e-5; // Earth rotation rate [rad/s] (P4 dipole / GMST parity)
const WE_ROT = 7.292115e-5; // WGS-84 Earth rotation rate [rad/s] for co-rotating drag
const G0 = 9.80665; // Standard gravity [m/s^2] for Tsiolkovsky propellant flow
const J2_ZONAL = 1.08262668e-3;
const J3_ZONAL = -2.53265648e-6;
const J4_ZONAL = -1.61962159e-6;
const REENTRY_FLOOR_KM = 65.0; // Safety floor to prevent NaN after deep re-entry

const INC_DEG = 83.0;
const INC_RAD = INC_DEG * DEG2RAD;
const RAAN_DEG = 25.0;
const RAAN_RAD = RAAN_DEG * DEG2RAD;
const GMST0_DEG = 15.0;
const GMST0_RAD = GMST0_DEG * DEG2RAD;

const DIP_TILT_DEG = 11.7;
const DIP_TILT_RAD = DIP_TILT_DEG * DEG2RAD;
const ME = 7.943e15; // [Wb*m]
const B0_T = ME / (R0_M * R0_M * R0_M); // Characteristic dipole field [T]

const C_RAAN = Math.cos(RAAN_RAD);
const S_RAAN = Math.sin(RAAN_RAD);
const C_INC = Math.cos(INC_RAD);
const S_INC = Math.sin(INC_RAD);
const C_EP = Math.cos(DIP_TILT_RAD);
const S_EP = Math.sin(DIP_TILT_RAD);

const _sunRaw = [0.78, 0.35, 0.518];
const _sunNorm = Math.hypot(_sunRaw[0], _sunRaw[1], _sunRaw[2]);
const SUN_ECI = [_sunRaw[0] / _sunNorm, _sunRaw[1] / _sunNorm, _sunRaw[2] / _sunNorm];

// Environmental disturbance constants (adcs_config.m & adcs_active_control.m)
const GG_COEFF = (3.0 * MU) / (R0_M * R0_M * R0_M);
const SAT_AREA = 0.01; // [m^2]
const R_CP = [0.008, -0.006, 0.005]; // [m]
const RHO_ATM = 5.0e-13; // [kg/m^3]
const C_D = 2.2;
const AERO_FORCE = 0.5 * RHO_ATM * V_ORB * V_ORB * C_D * SAT_AREA;
const P_SUN = 4.56e-6; // [N/m^2]
const Q_REFL = 0.35;
const SRP_FORCE = P_SUN * (1.0 + Q_REFL) * SAT_AREA;
const M_RESIDUAL = [1.0e-4, -0.8e-4, 0.5e-4]; // [A*m^2]

// Actuator limits
const RW_T_MAX = 1.0e-3; // [N*m]
const RW_H_MAX = 15.0e-3; // [N*m*s]
const MTQ_M_MAX = 0.20; // [A*m^2]

// Sensor parameters (config_params.m, adcs_config.m, adv_config.m)
const BM_TRUE_INIT = [3.0, 5.0, 6.0]; // [uT]
const SIGMA_M_UT = 1.66; // [uT]
const SIGMA_SUN_RAD = 0.5 * DEG2RAD;
const SUN_STRIDE = 10; // 1 Hz @ dt = 0.1 s

const BG_TRUE_INIT = [0.0020, -0.0015, 0.0010]; // [rad/s]
const GYRO_SIGMA_ARW = 2.0e-4; // [rad/s]
const GYRO_SIGMA_RRW = 1.0e-6; // [rad/s^(3/2)]

const ST_SIGMA_XY_RAD = (10.0 / 3600.0) * DEG2RAD;
const ST_SIGMA_Z_RAD = (50.0 / 3600.0) * DEG2RAD;
const ST_STRIDE = 5; // 2 Hz @ dt = 0.1 s
const ST_SUN_KOZ_DEG = 30.0;
const ST_EARTH_KOZ_DEG = 25.0;
const ST_EARTH_HALF_CONE_DEG = Math.asin(Math.max(-1.0, Math.min(1.0, R_E_M / R0_M))) * RAD2DEG;
const ST_EARTH_EXCL_DEG = ST_EARTH_HALF_CONE_DEG + ST_EARTH_KOZ_DEG; // ~92.77 deg
const ST_RATE_MAX_DEG_S = 1.5;

// MEKF & FDI constants (fsw_adcs_step.m)
const MEKF_Q_G = 6.25e-8; // (2.5e-4)^2 [rad^2/s]
const MEKF_Q_BG = 4.0e-12; // (2.0e-6)^2 [rad^2/s^3]
const MEKF_Q_BM = 1.0e-8; // (1.0e-4)^2 [uT^2/s]
const FDI_Z_THRESH_DEFAULT = 3.5;
const FDI_R_INFLATE_DEFAULT = 1.0e6;
const FAULT_BIAS_UT = 25.0;
const FAULT_NOISE_STD_UT = 25.0;

// Star Tracker-safe slew rate limit
const SLEW_W_MAX_DEG_S = 2.5;
const SLEW_W_MAX_RAD_S = SLEW_W_MAX_DEG_S * DEG2RAD;

// Rolling history buffer (last 300 s @ 0.5 s cadence -> 600 points)
const HISTORY_STRIDE_STEPS = 5; // 0.5 s @ dt = 0.1 s
const HISTORY_WINDOW_S = 300.0;
const HISTORY_MAX_LEN = 601;

export const ORBIT_CONSTANTS = Object.freeze({
  DT,
  J_DIAG: Object.freeze([...J_DIAG]),
  R_E_KM,
  ALT_KM,
  R0_KM,
  W0,
  WE,
  INC_DEG,
  RAAN_DEG,
  GMST0_DEG,
  DIP_TILT_DEG,
  ME,
  SUN_ECI: Object.freeze([...SUN_ECI]),
  RW_T_MAX,
  RW_H_MAX,
  MTQ_M_MAX,
  BM_TRUE_INIT: Object.freeze([...BM_TRUE_INIT]),
  ST_SUN_KOZ_DEG,
  ST_EARTH_EXCL_DEG,
  ST_RATE_MAX_DEG_S,
  SLEW_W_MAX_DEG_S,
  G0,
  J2_ZONAL,
  J3_ZONAL,
  J4_ZONAL,
});

// Class-aware propulsion defaults (exact match to Phase 7 Schema-v1 propulsion block)
const PROPULSION_CLASS_DEFAULTS = Object.freeze({
  '1U': Object.freeze({
    type: 'chemical',
    m_dry_kg: 1.0,
    m_prop_kg: 0.35,
    chem_thrust_N: 0.50,
    chem_isp_s: 220.0,
    elec_thrust_N: 0.005,
    elec_isp_s: 1500.0,
    nozzle_dir_b: Object.freeze([-1.0, 0.0, 0.0]),
    r_thr_offset_m: Object.freeze([0.0, 0.0015, -0.0010]),
    burn_align_tol_deg: 2.0,
    j2_j3_j4_enabled: true,
    reentry_alt_km: 120.0,
  }),
  '3U': Object.freeze({
    type: 'chemical',
    m_dry_kg: 3.2,
    m_prop_kg: 0.80,
    chem_thrust_N: 1.20,
    chem_isp_s: 225.0,
    elec_thrust_N: 0.012,
    elec_isp_s: 1600.0,
    nozzle_dir_b: Object.freeze([-1.0, 0.0, 0.0]),
    r_thr_offset_m: Object.freeze([0.0, 0.0020, -0.0015]),
    burn_align_tol_deg: 2.0,
    j2_j3_j4_enabled: true,
    reentry_alt_km: 120.0,
  }),
  '6U': Object.freeze({
    type: 'chemical',
    m_dry_kg: 7.0,
    m_prop_kg: 1.80,
    chem_thrust_N: 2.50,
    chem_isp_s: 230.0,
    elec_thrust_N: 0.025,
    elec_isp_s: 1700.0,
    nozzle_dir_b: Object.freeze([-1.0, 0.0, 0.0]),
    r_thr_offset_m: Object.freeze([0.0, 0.0025, -0.0020]),
    burn_align_tol_deg: 2.0,
    j2_j3_j4_enabled: true,
    reentry_alt_km: 120.0,
  }),
});

// ============================================================================
// Exact Schema-v1 Default Scenario (`default_1u_leo_512km`) & Auto-Derivation
// ============================================================================
export const DEFAULT_SCENARIO = Object.freeze({
  schema_version: 1,
  id: 'default_1u_leo_512km',
  name: '1U LEO Nominal (512 km, 83 deg)',
  description:
    'Baseline 1U CubeSat in 512 km 83 deg polar LEO with 3-axis RW + MTQ + 9-state MEKF + FDI.',
  orbit: Object.freeze({
    alt_km: 512.0,
    inc_deg: 83.0,
    raan_deg: 25.0,
    gmst0_deg: 15.0,
    eps_deg: 11.7,
    sun_eci: Object.freeze([...SUN_ECI]),
    igrf_year: 2024.5,
    dt_s: 0.1,
    duration_s: 5400.0,
    rho_atm_override: null,
  }),
  spacecraft: Object.freeze({
    class: '1U',
    J_diag_kgm2: Object.freeze([0.0021, 0.0020, 0.0019]),
    J_offdiag_kgm2: Object.freeze([0.0, 0.0, 0.0]),
    sat_area_m2: 0.01,
    r_cp_m: Object.freeze([0.008, -0.006, 0.005]),
    C_D: 2.2,
    q_refl: 0.35,
    m_residual_Am2: Object.freeze([0.0001, -0.00008, 0.00005]),
    NT_const_Nm: 3.6e-10,
    disturbances_enabled: true,
  }),
  initial: Object.freeze({
    n_seed: 6,
    open_loop_euler_deg: Object.freeze([-1.2605, 1.2605, 0.9740]),
    open_loop_w_deg_s: Object.freeze([0.04584, 0.05157, 0.05730]),
    ctrl_euler_deg: Object.freeze([45.0, -35.0, 60.0]),
    ctrl_w_deg_s: Object.freeze([4.5837, -3.4377, 2.8648]),
    live_euler_deg: Object.freeze([35.0, -25.0, 45.0]),
    live_w_deg_s: Object.freeze([2.0, -1.5, 1.0]),
    live_mode: 'nadir',
    h_rw_init_mNms: Object.freeze([0.0, 0.0, 0.0]),
  }),
  sensors: Object.freeze({
    rng_seed: 42,
    mag_bias_uT: Object.freeze([3.0, 5.0, 6.0]),
    mag_sigma_uT: 1.66,
    mag_bias_dc: Object.freeze([0.04, 0.06, 0.08]),
    mag_sigma_dc: 0.008,
    sun_sigma_deg: 0.5,
    gyro_bias_deg_s: Object.freeze([0.11459155902616465, -0.08594366926962348, 0.057295779513082325]),
    gyro_sigma_arw_rad_s: 0.0002,
    gyro_sigma_rrw: 1.0e-6,
    st_boresight_b: Object.freeze([0.0, 0.0, -1.0]),
    st_sigma_xy_arcsec: 10.0,
    st_sigma_z_arcsec: 50.0,
    st_rate_hz: 2.0,
    st_sun_koz_deg: 30.0,
    st_earth_koz_deg: 25.0,
    st_rate_max_deg_s: 1.5,
  }),
  faults: Object.freeze({
    enabled: true,
    schedule: Object.freeze([
      Object.freeze({ axis: 1, type: 'bias', t_start: 1200.0, t_end: 1600.0, magnitude: 25.0 }),
      Object.freeze({ axis: 2, type: 'stuck', t_start: 2400.0, t_end: 2800.0, magnitude: 0.0 }),
      Object.freeze({ axis: 3, type: 'noise', t_start: 4200.0, t_end: 4600.0, magnitude: 25.0 }),
    ]),
  }),
  actuators: Object.freeze({
    mtq_m_max_Am2: 0.20,
    rw_T_max_mNm: 1.0,
    rw_h_max_mNms: 15.0,
  }),
  control_estimation: Object.freeze({
    t_switch_s: 2200.0,
    bdot_gain: 2.0e-5,
    pd_kp: 2.2e-4,
    pd_kd: 1.2e-3,
    dump_gain: 1.5e-3,
    slew_w_max_deg_s: 2.5,
    rate_limit_enabled: true,
    mekf_init_err_deg: Object.freeze([15.0, -10.0, 20.0]),
    fdi_enabled: true,
    fdi_axis_z_thresh: 3.5,
    fdi_r_inflate: 1.0e6,
  }),
  propulsion: PROPULSION_CLASS_DEFAULTS['1U'],
});

function numOr(val, fallback) {
  const n = Number(val);
  return val !== null && val !== undefined && val !== '' && Number.isFinite(n) ? n : fallback;
}

function posNumOr(val, fallback, minVal = 1.0e-12) {
  const n = numOr(val, fallback);
  return n >= minVal ? n : fallback;
}

function vec3Or(val, fallback) {
  if (Array.isArray(val) && val.length >= 3) {
    return [
      numOr(val[0], fallback[0]),
      numOr(val[1], fallback[1]),
      numOr(val[2], fallback[2]),
    ];
  }
  return [fallback[0], fallback[1], fallback[2]];
}

function normalizeUnitVec3(v, fallback) {
  const nrm = Math.hypot(v[0], v[1], v[2]);
  if (nrm > 1.0e-12) {
    return [v[0] / nrm, v[1] / nrm, v[2] / nrm];
  }
  return [fallback[0], fallback[1], fallback[2]];
}

function mat3MulVec(M, v) {
  return [
    M[0] * v[0] + M[1] * v[1] + M[2] * v[2],
    M[3] * v[0] + M[4] * v[1] + M[5] * v[2],
    M[6] * v[0] + M[7] * v[1] + M[8] * v[2],
  ];
}

function dcmTransposeMulVec(A, v) {
  return [
    A[0] * v[0] + A[3] * v[1] + A[6] * v[2],
    A[1] * v[0] + A[4] * v[1] + A[7] * v[2],
    A[2] * v[0] + A[5] * v[1] + A[8] * v[2],
  ];
}

function buildSpdInertia(jDiagIn, jOffdiagIn) {
  const jx = posNumOr(jDiagIn[0], J_DIAG[0], 1.0e-8);
  const jy = posNumOr(jDiagIn[1], J_DIAG[1], 1.0e-8);
  const jz = posNumOr(jDiagIn[2], J_DIAG[2], 1.0e-8);
  let jxy = numOr(jOffdiagIn[0], 0.0);
  let jxz = numOr(jOffdiagIn[1], 0.0);
  let jyz = numOr(jOffdiagIn[2], 0.0);

  let c00 = jy * jz - jyz * jyz;
  let c01 = jxz * jyz - jz * jxy;
  let c02 = jxy * jyz - jy * jxz;
  let c11 = jx * jz - jxz * jxz;
  let c12 = jxy * jxz - jx * jyz;
  let c22 = jx * jy - jxy * jxy;
  let det = jx * c00 + jxy * c01 + jxz * c02;

  // Enforce strict symmetric positive definiteness (Sylvester's criterion)
  if (!(jx > 0.0 && c22 > 0.0 && det > 1.0e-30)) {
    jxy = 0.0;
    jxz = 0.0;
    jyz = 0.0;
    c00 = jy * jz;
    c01 = 0.0;
    c02 = 0.0;
    c11 = jx * jz;
    c12 = 0.0;
    c22 = jx * jy;
    det = jx * jy * jz;
  }

  const invDet = 1.0 / det;
  const J_mat = [
    jx, jxy, jxz,
    jxy, jy, jyz,
    jxz, jyz, jz,
  ];
  const J_inv = [
    c00 * invDet, c01 * invDet, c02 * invDet,
    c01 * invDet, c11 * invDet, c12 * invDet,
    c02 * invDet, c12 * invDet, c22 * invDet,
  ];
  return {
    J_diag: [jx, jy, jz],
    J_offdiag: [jxy, jxz, jyz],
    J_mat,
    J_inv,
    J_min: Math.min(jx, jy, jz),
  };
}

/**
 * Normalizes and deep-clones any partial or complete Schema-v1 scenario JSON
 * with safe defaults matching `default_1u_leo_512km`.
 */
export function normalizeScenario(scenJson = null) {
  const s = scenJson && typeof scenJson === 'object' ? scenJson : {};
  const d = DEFAULT_SCENARIO;
  const o = s.orbit && typeof s.orbit === 'object' ? s.orbit : {};
  const sc = s.spacecraft && typeof s.spacecraft === 'object' ? s.spacecraft : {};
  const init = s.initial && typeof s.initial === 'object' ? s.initial : {};
  const sens = s.sensors && typeof s.sensors === 'object' ? s.sensors : {};
  const flt = s.faults && typeof s.faults === 'object' ? s.faults : {};
  const act = s.actuators && typeof s.actuators === 'object' ? s.actuators : {};
  const ce = s.control_estimation && typeof s.control_estimation === 'object' ? s.control_estimation : {};
  const prop = s.propulsion && typeof s.propulsion === 'object' ? s.propulsion : {};

  const sunEci = normalizeUnitVec3(vec3Or(o.sun_eci, d.orbit.sun_eci), d.orbit.sun_eci);
  const rhoOverrideRaw = o.rho_atm_override;
  const rhoOverride =
    rhoOverrideRaw !== null &&
    rhoOverrideRaw !== undefined &&
    rhoOverrideRaw !== '' &&
    Number.isFinite(Number(rhoOverrideRaw)) &&
    Number(rhoOverrideRaw) > 0
      ? Number(rhoOverrideRaw)
      : null;

  const rawClass = typeof sc.class === 'string' ? sc.class.trim().toUpperCase() : d.spacecraft.class;
  const spacecraftClass = rawClass === '1U' || rawClass === '3U' || rawClass === '6U' ? rawClass : '1U';
  const dp = PROPULSION_CLASS_DEFAULTS[spacecraftClass] || PROPULSION_CLASS_DEFAULTS['1U'];
  const rawPropType = typeof prop.type === 'string' ? prop.type.trim().toLowerCase() : dp.type;
  const propType =
    rawPropType === 'electric' || rawPropType === 'ion' || rawPropType === 'elec'
      ? 'electric'
      : 'chemical';
  const nozzleDir = normalizeUnitVec3(vec3Or(prop.nozzle_dir_b, dp.nozzle_dir_b), dp.nozzle_dir_b);

  const inertia = buildSpdInertia(
    vec3Or(sc.J_diag_kgm2, d.spacecraft.J_diag_kgm2),
    vec3Or(sc.J_offdiag_kgm2, d.spacecraft.J_offdiag_kgm2)
  );

  const rawMode = typeof init.live_mode === 'string' ? init.live_mode.trim().toLowerCase() : d.initial.live_mode;
  const liveMode =
    rawMode === 'free' || rawMode === 'bdot' || rawMode === 'nadir' || rawMode === 'custom'
      ? rawMode
      : 'nadir';

  const scheduleSource = Array.isArray(flt.schedule) ? flt.schedule : d.faults.schedule;
  const schedule = scheduleSource.map((entry, idx) => {
    const e = entry && typeof entry === 'object' ? entry : {};
    const axNum = Math.round(numOr(e.axis, (idx % 3) + 1));
    const axis = axNum >= 1 && axNum <= 3 ? axNum : (idx % 3) + 1;
    const rawType = typeof e.type === 'string' ? e.type.trim().toLowerCase() : 'none';
    const type =
      rawType === 'bias' || rawType === 'stuck' || rawType === 'noise' || rawType === 'none'
        ? rawType
        : 'none';
    return {
      axis,
      type,
      t_start: numOr(e.t_start, 0.0),
      t_end: numOr(e.t_end, 0.0),
      magnitude: numOr(e.magnitude, type === 'stuck' ? 0.0 : 25.0),
    };
  });

  const normalized = {
    schema_version: 1,
    id: typeof s.id === 'string' && s.id.trim() ? s.id.trim() : d.id,
    name: typeof s.name === 'string' && s.name.trim() ? s.name.trim() : d.name,
    description: typeof s.description === 'string' ? s.description : d.description,
    orbit: {
      alt_km: posNumOr(o.alt_km, d.orbit.alt_km, 100.0),
      inc_deg: numOr(o.inc_deg, d.orbit.inc_deg),
      raan_deg: numOr(o.raan_deg, d.orbit.raan_deg),
      gmst0_deg: numOr(o.gmst0_deg, d.orbit.gmst0_deg),
      eps_deg: numOr(o.eps_deg, d.orbit.eps_deg),
      sun_eci: sunEci,
      igrf_year: numOr(o.igrf_year, d.orbit.igrf_year),
      dt_s: posNumOr(o.dt_s, d.orbit.dt_s, 0.01),
      duration_s: posNumOr(o.duration_s, d.orbit.duration_s, 10.0),
      rho_atm_override: rhoOverride,
    },
    spacecraft: {
      class: spacecraftClass,
      J_diag_kgm2: [...inertia.J_diag],
      J_offdiag_kgm2: [...inertia.J_offdiag],
      sat_area_m2: Math.max(0.0, numOr(sc.sat_area_m2, d.spacecraft.sat_area_m2)),
      r_cp_m: vec3Or(sc.r_cp_m, d.spacecraft.r_cp_m),
      C_D: Math.max(0.0, numOr(sc.C_D, d.spacecraft.C_D)),
      q_refl: Math.max(0.0, numOr(sc.q_refl, d.spacecraft.q_refl)),
      m_residual_Am2: vec3Or(sc.m_residual_Am2, d.spacecraft.m_residual_Am2),
      NT_const_Nm: numOr(sc.NT_const_Nm, d.spacecraft.NT_const_Nm),
      disturbances_enabled:
        sc.disturbances_enabled !== undefined
          ? Boolean(sc.disturbances_enabled)
          : d.spacecraft.disturbances_enabled,
    },
    initial: {
      n_seed: Math.round(numOr(init.n_seed, d.initial.n_seed)),
      open_loop_euler_deg: vec3Or(init.open_loop_euler_deg, d.initial.open_loop_euler_deg),
      open_loop_w_deg_s: vec3Or(init.open_loop_w_deg_s, d.initial.open_loop_w_deg_s),
      ctrl_euler_deg: vec3Or(init.ctrl_euler_deg, d.initial.ctrl_euler_deg),
      ctrl_w_deg_s: vec3Or(init.ctrl_w_deg_s, d.initial.ctrl_w_deg_s),
      live_euler_deg: vec3Or(init.live_euler_deg, d.initial.live_euler_deg),
      live_w_deg_s: vec3Or(init.live_w_deg_s, d.initial.live_w_deg_s),
      live_mode: liveMode,
      h_rw_init_mNms: vec3Or(init.h_rw_init_mNms, d.initial.h_rw_init_mNms),
    },
    sensors: {
      rng_seed: Math.round(numOr(sens.rng_seed, d.sensors.rng_seed)),
      mag_bias_uT: vec3Or(sens.mag_bias_uT, d.sensors.mag_bias_uT),
      mag_sigma_uT: posNumOr(sens.mag_sigma_uT, d.sensors.mag_sigma_uT, 1.0e-4),
      mag_bias_dc: vec3Or(sens.mag_bias_dc, d.sensors.mag_bias_dc),
      mag_sigma_dc: posNumOr(sens.mag_sigma_dc, d.sensors.mag_sigma_dc, 1.0e-6),
      sun_sigma_deg: posNumOr(sens.sun_sigma_deg, d.sensors.sun_sigma_deg, 1.0e-4),
      gyro_bias_deg_s: vec3Or(sens.gyro_bias_deg_s, d.sensors.gyro_bias_deg_s),
      gyro_sigma_arw_rad_s: Math.max(0.0, numOr(sens.gyro_sigma_arw_rad_s, d.sensors.gyro_sigma_arw_rad_s)),
      gyro_sigma_rrw: Math.max(0.0, numOr(sens.gyro_sigma_rrw, d.sensors.gyro_sigma_rrw)),
      st_boresight_b: normalizeUnitVec3(
        vec3Or(sens.st_boresight_b, d.sensors.st_boresight_b),
        d.sensors.st_boresight_b
      ),
      st_sigma_xy_arcsec: posNumOr(sens.st_sigma_xy_arcsec, d.sensors.st_sigma_xy_arcsec, 0.01),
      st_sigma_z_arcsec: posNumOr(sens.st_sigma_z_arcsec, d.sensors.st_sigma_z_arcsec, 0.01),
      st_rate_hz: posNumOr(sens.st_rate_hz, d.sensors.st_rate_hz, 0.05),
      st_sun_koz_deg: Math.max(0.0, numOr(sens.st_sun_koz_deg, d.sensors.st_sun_koz_deg)),
      st_earth_koz_deg: Math.max(0.0, numOr(sens.st_earth_koz_deg, d.sensors.st_earth_koz_deg)),
      st_rate_max_deg_s: posNumOr(sens.st_rate_max_deg_s, d.sensors.st_rate_max_deg_s, 0.05),
    },
    faults: {
      enabled: flt.enabled !== undefined ? Boolean(flt.enabled) : d.faults.enabled,
      schedule,
    },
    actuators: {
      mtq_m_max_Am2: posNumOr(act.mtq_m_max_Am2, d.actuators.mtq_m_max_Am2, 1.0e-4),
      rw_T_max_mNm: posNumOr(act.rw_T_max_mNm, d.actuators.rw_T_max_mNm, 1.0e-4),
      rw_h_max_mNms: posNumOr(act.rw_h_max_mNms, d.actuators.rw_h_max_mNms, 1.0e-4),
    },
    control_estimation: {
      t_switch_s: Math.max(0.0, numOr(ce.t_switch_s, d.control_estimation.t_switch_s)),
      bdot_gain: Math.max(0.0, numOr(ce.bdot_gain, d.control_estimation.bdot_gain)),
      pd_kp: Math.max(0.0, numOr(ce.pd_kp, d.control_estimation.pd_kp)),
      pd_kd: Math.max(0.0, numOr(ce.pd_kd, d.control_estimation.pd_kd)),
      dump_gain: Math.max(0.0, numOr(ce.dump_gain, d.control_estimation.dump_gain)),
      slew_w_max_deg_s: posNumOr(ce.slew_w_max_deg_s, d.control_estimation.slew_w_max_deg_s, 0.05),
      rate_limit_enabled:
        ce.rate_limit_enabled !== undefined
          ? Boolean(ce.rate_limit_enabled)
          : d.control_estimation.rate_limit_enabled,
      mekf_init_err_deg: vec3Or(ce.mekf_init_err_deg, d.control_estimation.mekf_init_err_deg),
      fdi_enabled: ce.fdi_enabled !== undefined ? Boolean(ce.fdi_enabled) : d.control_estimation.fdi_enabled,
      fdi_axis_z_thresh: posNumOr(ce.fdi_axis_z_thresh, d.control_estimation.fdi_axis_z_thresh, 0.5),
      fdi_r_inflate: posNumOr(ce.fdi_r_inflate, d.control_estimation.fdi_r_inflate, 1.0),
    },
    propulsion: {
      type: propType,
      m_dry_kg: posNumOr(prop.m_dry_kg, dp.m_dry_kg, 0.05),
      m_prop_kg: Math.max(0.0, numOr(prop.m_prop_kg, dp.m_prop_kg)),
      chem_thrust_N: posNumOr(prop.chem_thrust_N, dp.chem_thrust_N, 1.0e-5),
      chem_isp_s: posNumOr(prop.chem_isp_s, dp.chem_isp_s, 10.0),
      elec_thrust_N: posNumOr(prop.elec_thrust_N, dp.elec_thrust_N, 1.0e-6),
      elec_isp_s: posNumOr(prop.elec_isp_s, dp.elec_isp_s, 100.0),
      nozzle_dir_b: nozzleDir,
      r_thr_offset_m: vec3Or(prop.r_thr_offset_m, dp.r_thr_offset_m),
      burn_align_tol_deg: posNumOr(prop.burn_align_tol_deg, dp.burn_align_tol_deg, 0.1),
      j2_j3_j4_enabled:
        prop.j2_j3_j4_enabled !== undefined
          ? Boolean(prop.j2_j3_j4_enabled)
          : dp.j2_j3_j4_enabled,
      reentry_alt_km: posNumOr(prop.reentry_alt_km, dp.reentry_alt_km, 70.0),
    },
  };

  if (Array.isArray(init.target_euler_deg) && init.target_euler_deg.length >= 3) {
    normalized.initial.target_euler_deg = vec3Or(init.target_euler_deg, [0.0, 0.0, 0.0]);
  }

  return normalized;
}

const RHO_300_KM = 5.0e-13 * Math.exp((512.0 - 300.0) / 60.0);
const RHO_150_KM = RHO_300_KM * Math.exp((300.0 - 150.0) / 30.0);

/**
 * Continuous piecewise exponential thermosphere/mesosphere density model [kg/m^3].
 * Anchored to 5.0e-13 kg/m^3 at 512 km:
 *   - h >= 300 km: scale height H = 60 km (exact match to Phase 1-6 MATLAB model)
 *   - 150 <= h < 300 km: scale height H = 30 km
 *   - h < 150 km: scale height H = 15 km (realistic sharp atmospheric braking on re-entry)
 */
export function computeNominalAtmDensity(alt_km) {
  const h = Math.max(60.0, alt_km);
  if (h >= 300.0) {
    return 5.0e-13 * Math.exp(-(h - 512.0) / 60.0);
  }
  if (h >= 150.0) {
    return RHO_300_KM * Math.exp(-(h - 300.0) / 30.0);
  }
  return RHO_150_KM * Math.exp(-(h - 150.0) / 15.0);
}

function computeLiveAtmDensity(alt_km, params) {
  const scale = params && Number.isFinite(params.rho_override_scale) ? params.rho_override_scale : 1.0;
  return computeNominalAtmDensity(alt_km) * scale;
}

/**
 * Computes all derived physical, orbital, inertia, sensor, and actuator parameters
 * from a Scenario JSON — matched identically to MATLAB `load_scenario.m`.
 */
export function deriveScenarioParams(scenJson = null) {
  const scen = normalizeScenario(scenJson);
  const o = scen.orbit;
  const sc = scen.spacecraft;
  const sens = scen.sensors;
  const act = scen.actuators;
  const ce = scen.control_estimation;
  const prop = scen.propulsion;

  const alt_km = o.alt_km;
  const r0_km = R_E_KM + alt_km;
  const R_E_m = R_E_KM * 1000.0;
  const r0_m = r0_km * 1000.0;
  const w0 = Math.sqrt(MU / (r0_m * r0_m * r0_m));
  const T_orb_s = (2.0 * Math.PI) / w0;
  const v_orb = w0 * r0_m;
  const B0_T = ME / (r0_m * r0_m * r0_m);
  const gg_coeff = (3.0 * MU) / (r0_m * r0_m * r0_m);

  const inc_rad = o.inc_deg * DEG2RAD;
  const raan_rad = o.raan_deg * DEG2RAD;
  const gmst0_rad = o.gmst0_deg * DEG2RAD;
  const eps_rad = o.eps_deg * DEG2RAD;

  const earth_half_cone_deg = Math.asin(Math.min(1.0, R_E_KM / r0_km)) * RAD2DEG;
  const st_earth_excl_deg = earth_half_cone_deg + sens.st_earth_koz_deg;

  const rho_atm =
    o.rho_atm_override !== null && o.rho_atm_override > 0.0
      ? o.rho_atm_override
      : computeNominalAtmDensity(alt_km);
  const rho_override_scale =
    o.rho_atm_override !== null && o.rho_atm_override > 0.0
      ? o.rho_atm_override / Math.max(computeNominalAtmDensity(alt_km), 1.0e-30)
      : 1.0;

  const aero_force = 0.5 * rho_atm * v_orb * v_orb * sc.C_D * sc.sat_area_m2;
  const srp_force = P_SUN * (1.0 + sc.q_refl) * sc.sat_area_m2;

  const inertia = buildSpdInertia(sc.J_diag_kgm2, sc.J_offdiag_kgm2);

  const dt_s = o.dt_s;
  const sun_stride = Math.max(1, Math.round(1.0 / dt_s));
  const st_stride = Math.max(1, Math.round(1.0 / (dt_s * sens.st_rate_hz)));
  const history_stride = Math.max(1, Math.round(0.5 / dt_s));

  return {
    scen,
    dt_s,
    R_E_km: R_E_KM,
    alt_km,
    r0_km,
    R_E_m,
    r0_m,
    w0,
    T_orb_s,
    v_orb,
    B0_T,
    gg_coeff,
    inc_deg: o.inc_deg,
    inc_rad,
    c_inc: Math.cos(inc_rad),
    s_inc: Math.sin(inc_rad),
    raan_deg: o.raan_deg,
    raan_rad,
    c_raan: Math.cos(raan_rad),
    s_raan: Math.sin(raan_rad),
    gmst0_deg: o.gmst0_deg,
    gmst0_rad,
    eps_deg: o.eps_deg,
    eps_rad,
    c_ep: Math.cos(eps_rad),
    s_ep: Math.sin(eps_rad),
    sun_eci: [...o.sun_eci],
    rho_atm,
    aero_force,
    srp_force,
    spacecraft_class: sc.class,
    J_diag: inertia.J_diag,
    J_offdiag: inertia.J_offdiag,
    J_mat: inertia.J_mat,
    J_inv: inertia.J_inv,
    J_min: inertia.J_min,
    r_cp: [...sc.r_cp_m],
    m_residual: [...sc.m_residual_Am2],
    bm_true_init: [...sens.mag_bias_uT],
    bg_true_init: [
      sens.gyro_bias_deg_s[0] * DEG2RAD,
      sens.gyro_bias_deg_s[1] * DEG2RAD,
      sens.gyro_bias_deg_s[2] * DEG2RAD,
    ],
    sigma_m_uT: sens.mag_sigma_uT,
    sigma_sun_rad: sens.sun_sigma_deg * DEG2RAD,
    gyro_sigma_arw: sens.gyro_sigma_arw_rad_s,
    gyro_sigma_rrw: sens.gyro_sigma_rrw,
    st_boresight_b: [...sens.st_boresight_b],
    st_sigma_xy_rad: (sens.st_sigma_xy_arcsec / 3600.0) * DEG2RAD,
    st_sigma_z_rad: (sens.st_sigma_z_arcsec / 3600.0) * DEG2RAD,
    st_sun_koz_deg: sens.st_sun_koz_deg,
    st_earth_koz_deg: sens.st_earth_koz_deg,
    earth_half_cone_deg,
    st_earth_excl_deg,
    st_rate_max_deg_s: sens.st_rate_max_deg_s,
    sun_stride,
    st_stride,
    history_stride,
    mtq_m_max: act.mtq_m_max_Am2,
    rw_T_max: act.rw_T_max_mNm * 1.0e-3,
    rw_h_max: act.rw_h_max_mNms * 1.0e-3,
    t_switch_s: ce.t_switch_s,
    slew_w_max_deg_s: ce.slew_w_max_deg_s,
    slew_w_max_rad_s: ce.slew_w_max_deg_s * DEG2RAD,
    fdi_z_thresh: ce.fdi_axis_z_thresh,
    fdi_r_inflate: ce.fdi_r_inflate,
    fault_schedule: scen.faults.schedule,
    // Phase 7 Propulsion & 6-DoF Orbital Mechanics parameters
    rho_override_scale,
    sat_area_m2: sc.sat_area_m2,
    C_D: sc.C_D,
    q_refl: sc.q_refl,
    prop_type: prop.type,
    m_dry_kg: prop.m_dry_kg,
    m_prop0_kg: prop.m_prop_kg,
    m_wet0_kg: prop.m_dry_kg + prop.m_prop_kg,
    chem_thrust_N: prop.chem_thrust_N,
    chem_isp_s: prop.chem_isp_s,
    elec_thrust_N: prop.elec_thrust_N,
    elec_isp_s: prop.elec_isp_s,
    nozzle_dir_b: [...prop.nozzle_dir_b],
    thrust_dir_b: [-prop.nozzle_dir_b[0], -prop.nozzle_dir_b[1], -prop.nozzle_dir_b[2]],
    r_thr_offset_m: [...prop.r_thr_offset_m],
    burn_align_tol_deg: prop.burn_align_tol_deg,
    j2_j3_j4_enabled: Boolean(prop.j2_j3_j4_enabled),
    reentry_alt_km: prop.reentry_alt_km,
  };
}

const DEFAULT_DERIVED = deriveScenarioParams(DEFAULT_SCENARIO);

// ============================================================================
// Seeded PRNG (Mulberry32 + Box-Muller Gaussian) for deterministic physics
// ============================================================================
class SeededRng {
  constructor(seed = 20260401) {
    this._state = seed >>> 0;
    this._hasSpare = false;
    this._spare = 0.0;
  }

  uniform() {
    let t = (this._state += 0x6d2b79f5);
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296.0;
  }

  randn() {
    if (this._hasSpare) {
      this._hasSpare = false;
      return this._spare;
    }
    let u1 = 0.0;
    while (u1 <= 1e-12) {
      u1 = this.uniform();
    }
    const u2 = this.uniform();
    const r = Math.sqrt(-2.0 * Math.log(u1));
    const theta = 2.0 * Math.PI * u2;
    this._spare = r * Math.sin(theta);
    this._hasSpare = true;
    return r * Math.cos(theta);
  }
}

// ============================================================================
// Exact Quaternion, DCM & 3D Vector Math (Matched to MATLAB fsw_adcs_step.m)
// ============================================================================
function clamp(x, lo, hi) {
  return x > hi ? hi : x < lo ? lo : x;
}

function cross3(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

export function quatNormalize(q) {
  const nrm = Math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (nrm > 1.0e-12) {
    const inv = 1.0 / nrm;
    return [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv];
  }
  return [1.0, 0.0, 0.0, 0.0];
}

export function quatConj(q) {
  return [q[0], -q[1], -q[2], -q[3]];
}

export function quatMul(qa, qb) {
  return [
    qa[0] * qb[0] - qa[1] * qb[1] - qa[2] * qb[2] - qa[3] * qb[3],
    qa[0] * qb[1] + qa[1] * qb[0] + qa[2] * qb[3] - qa[3] * qb[2],
    qa[0] * qb[2] - qa[1] * qb[3] + qa[2] * qb[0] + qa[3] * qb[1],
    qa[0] * qb[3] + qa[1] * qb[2] - qa[2] * qb[1] + qa[3] * qb[0],
  ];
}

export function rotvecToQuat(dtheta) {
  const ang2 = dtheta[0] * dtheta[0] + dtheta[1] * dtheta[1] + dtheta[2] * dtheta[2];
  if (ang2 > 1.0e-16) {
    const ang = Math.sqrt(ang2);
    const halfAng = 0.5 * ang;
    const scale = Math.sin(halfAng) / ang;
    return [Math.cos(halfAng), scale * dtheta[0], scale * dtheta[1], scale * dtheta[2]];
  }
  const scale = 0.5 - ang2 / 48.0;
  return [1.0 - 0.125 * ang2, scale * dtheta[0], scale * dtheta[1], scale * dtheta[2]];
}

/**
 * Passive Orbit->Body DCM A(q) as 9-element row-major array [a11,a12,a13, a21,a22,a23, a31,a32,a33].
 */
export function quatToDcm(q) {
  const q1 = q[0];
  const q2 = q[1];
  const q3 = q[2];
  const q4 = q[3];
  return [
    q1 * q1 + q2 * q2 - q3 * q3 - q4 * q4,
    2.0 * (q2 * q3 + q1 * q4),
    2.0 * (q2 * q4 - q1 * q3),
    2.0 * (q2 * q3 - q1 * q4),
    q1 * q1 - q2 * q2 + q3 * q3 - q4 * q4,
    2.0 * (q3 * q4 + q1 * q2),
    2.0 * (q2 * q4 + q1 * q3),
    2.0 * (q3 * q4 - q1 * q2),
    q1 * q1 - q2 * q2 - q3 * q3 + q4 * q4,
  ];
}

function dcmMulVec(A, v) {
  return [
    A[0] * v[0] + A[1] * v[1] + A[2] * v[2],
    A[3] * v[0] + A[4] * v[1] + A[5] * v[2],
    A[6] * v[0] + A[7] * v[1] + A[8] * v[2],
  ];
}

/**
 * 3-2-1 (ZYX) Euler angles [rad] (Roll phi, Pitch theta, Yaw psi) -> scalar-first unit quaternion.
 * Matches adcs/adcs_active_control.m lines 396-407 exactly.
 */
export function eulerZyxToQuat(phi, theta, psi) {
  const c1 = Math.cos(0.5 * phi);
  const s1 = Math.sin(0.5 * phi);
  const c2 = Math.cos(0.5 * theta);
  const s2 = Math.sin(0.5 * theta);
  const c3 = Math.cos(0.5 * psi);
  const s3 = Math.sin(0.5 * psi);
  return quatNormalize([
    c1 * c2 * c3 + s1 * s2 * s3,
    s1 * c2 * c3 - c1 * s2 * s3,
    c1 * s2 * c3 + s1 * c2 * s3,
    c1 * c2 * s3 - s1 * s2 * c3,
  ]);
}

function dcmToEulerZyxDeg(A) {
  const sTh = clamp(-A[2], -1.0, 1.0);
  const theta = Math.asin(sTh);
  let phi;
  let psi;
  if (Math.abs(A[2]) < 1.0 - 1.0e-12) {
    phi = Math.atan2(A[5], A[8]);
    psi = Math.atan2(A[1], A[0]);
  } else {
    psi = 0.0;
    phi = A[2] < 0.0 ? Math.atan2(A[3], A[4]) : Math.atan2(-A[3], A[4]);
  }
  return [phi * RAD2DEG, theta * RAD2DEG, psi * RAD2DEG];
}

export function quatAngleErrDeg(qa, qb) {
  const qe = quatMul(quatConj(qa), qb);
  const qv = Math.sqrt(qe[1] * qe[1] + qe[2] * qe[2] + qe[3] * qe[3]);
  return RAD2DEG * 2.0 * Math.atan2(qv, Math.abs(qe[0]));
}

/**
 * Converts passive Orbit->Body DCM A (row-major 9-element array) into a
 * scalar-first unit quaternion q = [qs, qx, qy, qz] using Shepperd's method.
 * Exact inverse of quatToDcm(q).
 */
export function dcmToQuat(A) {
  const tr = A[0] + A[4] + A[8];
  let q1, q2, q3, q4;
  if (tr > 0.0) {
    const s = 2.0 * Math.sqrt(Math.max(1.0e-16, 1.0 + tr));
    q1 = 0.25 * s;
    q2 = (A[5] - A[7]) / s;
    q3 = (A[6] - A[2]) / s;
    q4 = (A[1] - A[3]) / s;
  } else if (A[0] > A[4] && A[0] > A[8]) {
    const s = 2.0 * Math.sqrt(Math.max(1.0e-16, 1.0 + A[0] - A[4] - A[8]));
    q1 = (A[5] - A[7]) / s;
    q2 = 0.25 * s;
    q3 = (A[1] + A[3]) / s;
    q4 = (A[6] + A[2]) / s;
  } else if (A[4] > A[8]) {
    const s = 2.0 * Math.sqrt(Math.max(1.0e-16, 1.0 + A[4] - A[0] - A[8]));
    q1 = (A[6] - A[2]) / s;
    q2 = (A[1] + A[3]) / s;
    q3 = 0.25 * s;
    q4 = (A[5] + A[7]) / s;
  } else {
    const s = 2.0 * Math.sqrt(Math.max(1.0e-16, 1.0 + A[8] - A[0] - A[4]));
    q1 = (A[1] - A[3]) / s;
    q2 = (A[6] + A[2]) / s;
    q3 = (A[5] + A[7]) / s;
    q4 = 0.25 * s;
  }
  const q = quatNormalize([q1, q2, q3, q4]);
  return q[0] < 0.0 ? [-q[0], -q[1], -q[2], -q[3]] : q;
}

/**
 * Builds the passive Orbit->Body target quaternion aligning +X_B (thruster axis)
 * with unit vector u_burn_orb in the LVLH Orbit frame, keeping +Z_B closest to
 * Nadir (+Z_o = [0, 0, 1]) so the zenith Star Tracker stays clear of Earth's limb.
 */
export function computeBurnTargetQuat(uBurnOrb) {
  const bx = normalizeUnitVec3(uBurnOrb, [1.0, 0.0, 0.0]);
  let zRef = [0.0, 0.0, 1.0];
  if (Math.abs(bx[2]) > 0.99) {
    zRef = [0.0, 1.0, 0.0];
  }
  const by = normalizeUnitVec3(cross3(zRef, bx), [0.0, 1.0, 0.0]);
  const bz = normalizeUnitVec3(cross3(bx, by), [0.0, 0.0, 1.0]);
  return dcmToQuat([
    bx[0], bx[1], bx[2],
    by[0], by[1], by[2],
    bz[0], bz[1], bz[2],
  ]);
}

// ============================================================================
// Exact Osculating Keplerian Elements & J2/J3/J4 Cowell Gravity Model
// ============================================================================

/**
 * Converts instantaneous ECI state (r_m [3], v_ms [3]) to exact osculating
 * Keplerian orbital elements and perifocal basis vectors (p_hat, q_hat).
 * Safely handles near-circular (e < 1e-7), equatorial, polar, and re-entry states.
 */
export function rvToKepler(r_m, v_ms) {
  const rx = r_m[0], ry = r_m[1], rz = r_m[2];
  const vx = v_ms[0], vy = v_ms[1], vz = v_ms[2];
  const r = Math.hypot(rx, ry, rz);
  const v = Math.hypot(vx, vy, vz);
  const rSafe = Math.max(r, 1.0e3);

  const h = [
    ry * vz - rz * vy,
    rz * vx - rx * vz,
    rx * vy - ry * vx,
  ];
  const hMag = Math.hypot(h[0], h[1], h[2]);
  const hSafe = Math.max(hMag, 1.0);

  const nx = -h[1];
  const ny = h[0];
  const nMag = Math.hypot(nx, ny);

  const rdotv = rx * vx + ry * vy + rz * vz;
  const c1 = (v * v) / MU - 1.0 / rSafe;
  const c2 = rdotv / MU;
  const eVec = [
    c1 * rx - c2 * vx,
    c1 * ry - c2 * vy,
    c1 * rz - c2 * vz,
  ];
  const ecc = Math.hypot(eVec[0], eVec[1], eVec[2]);

  const energy = 0.5 * v * v - MU / rSafe;
  const p_m = (hMag * hMag) / MU;
  let sma_m;
  if (Math.abs(energy) > 1.0e-9) {
    sma_m = -MU / (2.0 * energy);
  } else {
    sma_m = 1.0e12;
  }

  const inc_rad = Math.acos(clamp(h[2] / hSafe, -1.0, 1.0));
  let raan_rad = 0.0;
  if (nMag > 1.0e-9) {
    raan_rad = Math.acos(clamp(nx / nMag, -1.0, 1.0));
    if (ny < 0.0) {
      raan_rad = 2.0 * Math.PI - raan_rad;
    }
  }

  let argp_rad = 0.0;
  let nu_rad = 0.0;
  const w_hat = [h[0] / hSafe, h[1] / hSafe, h[2] / hSafe];
  let p_hat;

  if (ecc >= 1.0e-7) {
    p_hat = [eVec[0] / ecc, eVec[1] / ecc, eVec[2] / ecc];
    if (nMag > 1.0e-9) {
      argp_rad = Math.acos(clamp((nx * eVec[0] + ny * eVec[1]) / (nMag * ecc), -1.0, 1.0));
      if (eVec[2] < 0.0) {
        argp_rad = 2.0 * Math.PI - argp_rad;
      }
    } else {
      argp_rad = Math.atan2(eVec[1], eVec[0]);
      if (argp_rad < 0.0) argp_rad += 2.0 * Math.PI;
    }
    nu_rad = Math.acos(clamp((eVec[0] * rx + eVec[1] * ry + eVec[2] * rz) / (ecc * rSafe), -1.0, 1.0));
    if (rdotv < 0.0) {
      nu_rad = 2.0 * Math.PI - nu_rad;
    }
  } else {
    argp_rad = 0.0;
    if (nMag > 1.0e-9) {
      p_hat = [nx / nMag, ny / nMag, 0.0];
      nu_rad = Math.acos(clamp((nx * rx + ny * ry) / (nMag * rSafe), -1.0, 1.0));
      if (rz < 0.0) {
        nu_rad = 2.0 * Math.PI - nu_rad;
      }
    } else {
      p_hat = [1.0, 0.0, 0.0];
      nu_rad = Math.atan2(ry, rx);
      if (nu_rad < 0.0) nu_rad += 2.0 * Math.PI;
    }
  }
  const q_hat = normalizeUnitVec3(cross3(w_hat, p_hat), [0.0, 1.0, 0.0]);

  const alt_km = (rSafe - R_E_M) * 1.0e-3;
  let apogee_km;
  let perigee_km;
  let r_apo_m;
  let r_peri_m;
  let T_orb_s;
  if (sma_m > 0.0 && ecc < 0.995) {
    r_apo_m = sma_m * (1.0 + ecc);
    r_peri_m = sma_m * (1.0 - ecc);
    apogee_km = (r_apo_m - R_E_M) * 1.0e-3;
    perigee_km = (r_peri_m - R_E_M) * 1.0e-3;
    T_orb_s = 2.0 * Math.PI * Math.sqrt((sma_m * sma_m * sma_m) / MU);
  } else {
    r_peri_m = p_m / (1.0 + ecc);
    r_apo_m = Math.max(rSafe * 2.0, r_peri_m * 2.0);
    perigee_km = (r_peri_m - R_E_M) * 1.0e-3;
    apogee_km = (r_apo_m - R_E_M) * 1.0e-3;
    T_orb_s = 5690.0;
  }

  return {
    sma_km: sma_m * 1.0e-3,
    sma_m,
    p_m,
    ecc,
    inc_deg: inc_rad * RAD2DEG,
    raan_deg: raan_rad * RAD2DEG,
    argp_deg: argp_rad * RAD2DEG,
    nu_deg: nu_rad * RAD2DEG,
    apogee_km,
    perigee_km,
    r_apo_m,
    r_peri_m,
    alt_km,
    T_orb_s,
    p_hat,
    q_hat,
    w_hat,
  };
}

/**
 * Exact Cartesian Two-Body + Zonal Harmonics (J2, J3, J4) ECI gravitational acceleration [m/s^2].
 */
export function computeGravityJ234(r, j2Enabled = true) {
  const rx = r[0], ry = r[1], rz = r[2];
  const r2 = rx * rx + ry * ry + rz * rz;
  const rMag = Math.sqrt(Math.max(r2, 1.0e6));
  const invR = 1.0 / rMag;
  const invR2 = invR * invR;
  const muInvR3 = MU * invR2 * invR;

  // Two-body central gravity
  let ax = -muInvR3 * rx;
  let ay = -muInvR3 * ry;
  let az = -muInvR3 * rz;

  if (!j2Enabled) {
    return [ax, ay, az];
  }

  const s = rz * invR;
  const s2 = s * s;
  const s4 = s2 * s2;
  const reOverR = R_E_M * invR;
  const re2OverR2 = reOverR * reOverR;

  // J2 zonal harmonic
  const cJ2 = -1.5 * J2_ZONAL * muInvR3 * re2OverR2;
  const fJ2xy = 1.0 - 5.0 * s2;
  const fJ2z = 3.0 - 5.0 * s2;
  ax += cJ2 * rx * fJ2xy;
  ay += cJ2 * ry * fJ2xy;
  az += cJ2 * rz * fJ2z;

  // J3 zonal harmonic
  const re3OverR3 = re2OverR2 * reOverR;
  const cJ3xy = -2.5 * J3_ZONAL * muInvR3 * re3OverR3 * s * (3.0 - 7.0 * s2);
  const cJ3z = 0.5 * J3_ZONAL * muInvR3 * re3OverR3 * rMag * (3.0 - 30.0 * s2 + 35.0 * s4);
  ax += cJ3xy * rx;
  ay += cJ3xy * ry;
  az += cJ3z;

  // J4 zonal harmonic
  const re4OverR4 = re2OverR2 * re2OverR2;
  const cJ4xy = 1.875 * J4_ZONAL * muInvR3 * re4OverR4 * (1.0 - 14.0 * s2 + 21.0 * s4);
  const cJ4z = 0.625 * J4_ZONAL * muInvR3 * re4OverR4 * (15.0 - 70.0 * s2 + 63.0 * s4);
  ax += cJ4xy * rx;
  ay += cJ4xy * ry;
  az += cJ4z * rz;

  return [ax, ay, az];
}

// ============================================================================
// Column-Major 9x9 & 3x3 Linear Algebra Helpers (Exact MATLAB Parity)
// ============================================================================
// Column-major index for 9x9 matrix: M(row, col) -> M[row + col * 9]
function symmetrize9(P) {
  for (let c = 0; c < 9; c++) {
    for (let r = c + 1; r < 9; r++) {
      const avg = 0.5 * (P[r + c * 9] + P[c + r * 9]);
      P[r + c * 9] = avg;
      P[c + r * 9] = avg;
    }
  }
}

/**
 * Solves 3x3 linear system A * x = b using Gaussian elimination with partial pivoting.
 * A is 9-element row-major [a00, a01, a02, a10, a11, a12, a20, a21, a22].
 */
function solve3x3(A, b) {
  const m00 = A[0], m01 = A[1], m02 = A[2];
  const m10 = A[3], m11 = A[4], m12 = A[5];
  const m20 = A[6], m21 = A[7], m22 = A[8];

  const M = [
    [m00, m01, m02, b[0]],
    [m10, m11, m12, b[1]],
    [m20, m21, m22, b[2]],
  ];

  for (let col = 0; col < 3; col++) {
    let piv = col;
    let maxAbs = Math.abs(M[col][col]);
    for (let r = col + 1; r < 3; r++) {
      const a = Math.abs(M[r][col]);
      if (a > maxAbs) {
        maxAbs = a;
        piv = r;
      }
    }
    if (piv !== col) {
      const tmp = M[col];
      M[col] = M[piv];
      M[piv] = tmp;
    }
    const diag = M[col][col];
    if (Math.abs(diag) < 1.0e-30) {
      return [0.0, 0.0, 0.0];
    }
    for (let r = col + 1; r < 3; r++) {
      const factor = M[r][col] / diag;
      for (let k = col + 1; k < 4; k++) {
        M[r][k] -= factor * M[col][k];
      }
    }
  }

  const x = [0.0, 0.0, 0.0];
  for (let r = 2; r >= 0; r--) {
    let sum = M[r][3];
    for (let k = r + 1; k < 3; k++) {
      sum -= M[r][k] * x[k];
    }
    x[r] = sum / M[r][r];
  }
  return x;
}

/**
 * Computes K = PHt / S (9x3 matrix stored row-major [9*3]) where S is symmetric 3x3
 * (row-major [9]) and PHt is 9x3 (row-major [27]).
 * Since S is symmetric, row i of K satisfies S * K_row_i^T = PHt_row_i^T.
 */
function mrdivide9x3By3x3Sym(PHt, S) {
  const K = new Float64Array(27);
  for (let r = 0; r < 9; r++) {
    const off = r * 3;
    const sol = solve3x3(S, [PHt[off], PHt[off + 1], PHt[off + 2]]);
    K[off] = sol[0];
    K[off + 1] = sol[1];
    K[off + 2] = sol[2];
  }
  return K;
}

/**
 * Performs one Joseph-form 3-measurement MEKF update on (P [9x9 col-major]):
 *   S = 0.5*(H*P*H' + (H*P*H')') + R + reg*I3
 *   K = (P*H') / S
 *   dx = K * nu
 *   P_next = 0.5*((I - K*H)*P*(I - K*H)' + K*R*K' + transpose)
 * H is 3x9 row-major [27], R is 3x3 diagonal [r0, r1, r2].
 */
function computeInnovationCov(P, H, Rdiag, reg) {
  // PHt = P * H' (9x3 row-major)
  const PHt = new Float64Array(27);
  for (let i = 0; i < 9; i++) {
    for (let j = 0; j < 3; j++) {
      let s = 0.0;
      const hOff = j * 9;
      for (let k = 0; k < 9; k++) {
        s += P[i + k * 9] * H[hOff + k];
      }
      PHt[i * 3 + j] = s;
    }
  }
  // S = H * PHt + R
  const S = new Float64Array(9);
  for (let i = 0; i < 3; i++) {
    const hOff = i * 9;
    for (let j = 0; j < 3; j++) {
      let s = 0.0;
      for (let k = 0; k < 9; k++) {
        s += H[hOff + k] * PHt[k * 3 + j];
      }
      S[i * 3 + j] = s;
    }
  }
  // Symmetrize + R + reg*I3
  S[0] += Rdiag[0] + reg;
  S[4] += Rdiag[1] + reg;
  S[8] += Rdiag[2] + reg;
  const s01 = 0.5 * (S[1] + S[3]);
  const s02 = 0.5 * (S[2] + S[6]);
  const s12 = 0.5 * (S[5] + S[7]);
  S[1] = s01; S[3] = s01;
  S[2] = s02; S[6] = s02;
  S[5] = s12; S[7] = s12;

  return { PHt, S };
}

function applyJosephUpdate(P, H, K, Rdiag) {
  // IKH = I9 - K * H (9x9 col-major)
  const IKH = new Float64Array(81);
  for (let c = 0; c < 9; c++) {
    for (let r = 0; r < 9; r++) {
      const kOff = r * 3;
      const kh = K[kOff] * H[c] + K[kOff + 1] * H[9 + c] + K[kOff + 2] * H[18 + c];
      IKH[r + c * 9] = (r === c ? 1.0 : 0.0) - kh;
    }
  }
  // T = IKH * P (9x9 col-major)
  const T = new Float64Array(81);
  for (let c = 0; c < 9; c++) {
    const pCol = c * 9;
    for (let r = 0; r < 9; r++) {
      let s = 0.0;
      for (let k = 0; k < 9; k++) {
        s += IKH[r + k * 9] * P[k + pCol];
      }
      T[r + pCol] = s;
    }
  }
  // P_new = T * IKH' + K * R * K' (9x9 col-major)
  const Pnew = new Float64Array(81);
  for (let c = 0; c < 9; c++) {
    const kcOff = c * 3;
    const kr0 = K[kcOff] * Rdiag[0];
    const kr1 = K[kcOff + 1] * Rdiag[1];
    const kr2 = K[kcOff + 2] * Rdiag[2];
    for (let r = 0; r < 9; r++) {
      let s = 0.0;
      for (let k = 0; k < 9; k++) {
        s += T[r + k * 9] * IKH[c + k * 9];
      }
      const krOff = r * 3;
      s += K[krOff] * kr0 + K[krOff + 1] * kr1 + K[krOff + 2] * kr2;
      Pnew[r + c * 9] = s;
    }
  }
  symmetrize9(Pnew);
  return Pnew;
}

// ============================================================================
// Pure-Functional Float64 JS Port of advanced_adcs/fsw_adcs_step.m
// Exact 136-double input / 103-double output contract matching ANSI C99 SIL!
// ============================================================================
export function fswStepJS(args) {
  const t_s = args[0];
  const dt = args[1];

  const q_prev = [args[2], args[3], args[4], args[5]];
  let q_cur = quatNormalize(q_prev);
  const bg_cur = [args[6], args[7], args[8]];
  const bm_cur = [args[9], args[10], args[11]];

  let P = new Float64Array(81);
  for (let i = 0; i < 81; i++) {
    P[i] = args[12 + i];
  }
  symmetrize9(P);

  const B_meas_uT = [args[93], args[94], args[95]];
  const H_orb_uT = [args[96], args[97], args[98]];
  const sun_meas = [args[99], args[100], args[101]];
  const sun_orb = [args[102], args[103], args[104]];
  const sun_valid = args[105];
  const q_st_meas = [args[106], args[107], args[108], args[109]];
  const st_valid = args[110];
  const w_gyro_meas = [args[111], args[112], args[113]];
  const h_rw_meas = [args[114], args[115], args[116]];
  const mode_cmd = args[117];
  const J_diag = [args[118], args[119], args[120]];
  const w_orbit = args[121];
  const t_switch_s = args[122];
  const sigma_m_uT = args[123];
  const sigma_sun_rad = args[124];
  const sigma_st_xy_rad = args[125];
  const sigma_st_z_rad = args[126];
  const fdi_z_thresh = args[127];
  const fdi_r_inflate = args[128];
  const bdot_gain = args[129];
  const pd_kp = args[130];
  const pd_kd = args[131];
  const dump_gain = args[132];
  const rw_T_max = args[133];
  const rw_h_max = args[134];
  const mtq_m_max = args[135];

  // 1. Exact 3D LVLH Time Update
  const w_bi_pred = [
    w_gyro_meas[0] - bg_cur[0],
    w_gyro_meas[1] - bg_cur[1],
    w_gyro_meas[2] - bg_cur[2],
  ];
  const A_prev = quatToDcm(q_cur);
  // Column 2 of A_prev is [A_prev[1], A_prev[4], A_prev[7]]
  const w_bo_pred = [
    w_bi_pred[0] + w_orbit * A_prev[1],
    w_bi_pred[1] + w_orbit * A_prev[4],
    w_bi_pred[2] + w_orbit * A_prev[7],
  ];

  q_cur = quatNormalize(
    quatMul(q_cur, rotvecToQuat([w_bo_pred[0] * dt, w_bo_pred[1] * dt, w_bo_pred[2] * dt]))
  );

  // 2nd-order discrete state transition matrix F = I9 + Adt + 0.5*(Adt*Adt)
  // A_c(1:3, 1:3) = -skew3(w_bi_pred), A_c(1:3, 4:6) = -I3
  const wx = w_bi_pred[0] * dt;
  const wy = w_bi_pred[1] * dt;
  const wz = w_bi_pred[2] * dt;

  // Adt in column-major 9x9
  const Adt = new Float64Array(81);
  // -skew3(w)*dt:
  // [  0,   wz, -wy ]
  // [ -wz,   0,  wx ]
  // [  wy, -wx,   0 ]
  Adt[0 + 1 * 9] = wz;
  Adt[0 + 2 * 9] = -wy;
  Adt[1 + 0 * 9] = -wz;
  Adt[1 + 2 * 9] = wx;
  Adt[2 + 0 * 9] = wy;
  Adt[2 + 1 * 9] = -wx;
  Adt[0 + 3 * 9] = -dt;
  Adt[1 + 4 * 9] = -dt;
  Adt[2 + 5 * 9] = -dt;

  const F = new Float64Array(81);
  for (let i = 0; i < 9; i++) {
    F[i + i * 9] = 1.0;
  }
  for (let c = 0; c < 9; c++) {
    for (let r = 0; r < 9; r++) {
      let sq = 0.0;
      for (let k = 0; k < 9; k++) {
        sq += Adt[r + k * 9] * Adt[k + c * 9];
      }
      F[r + c * 9] += Adt[r + c * 9] + 0.5 * sq;
    }
  }

  // P = F * P * F' + Q_d
  const FP = new Float64Array(81);
  for (let c = 0; c < 9; c++) {
    const pCol = c * 9;
    for (let r = 0; r < 9; r++) {
      let s = 0.0;
      for (let k = 0; k < 9; k++) {
        s += F[r + k * 9] * P[k + pCol];
      }
      FP[r + pCol] = s;
    }
  }
  const Ppred = new Float64Array(81);
  for (let c = 0; c < 9; c++) {
    for (let r = 0; r < 9; r++) {
      let s = 0.0;
      for (let k = 0; k < 9; k++) {
        s += FP[r + k * 9] * F[c + k * 9];
      }
      Ppred[r + c * 9] = s;
    }
  }

  const dt2 = dt * dt;
  const dt3 = dt2 * dt;
  const q11 = MEKF_Q_G * dt + (1.0 / 3.0) * MEKF_Q_BG * dt3;
  const q12 = -0.5 * MEKF_Q_BG * dt2;
  const q22 = MEKF_Q_BG * dt;
  const q33 = MEKF_Q_BM * dt;
  for (let i = 0; i < 3; i++) {
    Ppred[i + i * 9] += q11;
    Ppred[i + (i + 3) * 9] += q12;
    Ppred[i + 3 + i * 9] += q12;
    Ppred[i + 3 + (i + 3) * 9] += q22;
    Ppred[i + 6 + (i + 6) * 9] += q33;
  }
  symmetrize9(Ppred);
  P = Ppred;

  // 2. Digital Sun Sensor Measurement Update
  if (sun_valid > 0.5) {
    const sn_meas = Math.sqrt(
      sun_meas[0] * sun_meas[0] + sun_meas[1] * sun_meas[1] + sun_meas[2] * sun_meas[2]
    );
    const sn_orb = Math.sqrt(
      sun_orb[0] * sun_orb[0] + sun_orb[1] * sun_orb[1] + sun_orb[2] * sun_orb[2]
    );
    if (sn_meas > 0.1 && sn_orb > 0.1) {
      const s_meas_u = [sun_meas[0] / sn_meas, sun_meas[1] / sn_meas, sun_meas[2] / sn_meas];
      const s_orb_u = [sun_orb[0] / sn_orb, sun_orb[1] / sn_orb, sun_orb[2] / sn_orb];

      const A_sun = quatToDcm(q_cur);
      const y_s = dcmMulVec(A_sun, s_orb_u);
      const nu_s = [s_meas_u[0] - y_s[0], s_meas_u[1] - y_s[1], s_meas_u[2] - y_s[2]];

      const H_s = new Float64Array(27);
      // H_s(1:3, 1:3) = skew3(y_s)
      H_s[1] = -y_s[2]; H_s[2] = y_s[1];
      H_s[9] = y_s[2];  H_s[11] = -y_s[0];
      H_s[18] = -y_s[1]; H_s[19] = y_s[0];

      const rs = sigma_sun_rad * sigma_sun_rad;
      const R_s = [rs, rs, rs];
      const { PHt, S } = computeInnovationCov(P, H_s, R_s, 1.0e-18);
      const K_s = mrdivide9x3By3x3Sym(PHt, S);

      const dx_s = new Float64Array(9);
      for (let r = 0; r < 9; r++) {
        const off = r * 3;
        dx_s[r] = K_s[off] * nu_s[0] + K_s[off + 1] * nu_s[1] + K_s[off + 2] * nu_s[2];
      }

      q_cur = quatNormalize(quatMul(q_cur, rotvecToQuat([dx_s[0], dx_s[1], dx_s[2]])));
      bg_cur[0] += dx_s[3]; bg_cur[1] += dx_s[4]; bg_cur[2] += dx_s[5];
      bm_cur[0] += dx_s[6]; bm_cur[1] += dx_s[7]; bm_cur[2] += dx_s[8];

      P = applyJosephUpdate(P, H_s, K_s, R_s);
    }
  }

  // 3. Star Tracker Measurement Update
  if (st_valid > 0.5) {
    const qst_norm = Math.sqrt(
      q_st_meas[0] * q_st_meas[0] +
      q_st_meas[1] * q_st_meas[1] +
      q_st_meas[2] * q_st_meas[2] +
      q_st_meas[3] * q_st_meas[3]
    );
    if (qst_norm > 0.1) {
      const invN = 1.0 / qst_norm;
      const q_st_u = [
        q_st_meas[0] * invN,
        q_st_meas[1] * invN,
        q_st_meas[2] * invN,
        q_st_meas[3] * invN,
      ];
      let q_err = quatMul(quatConj(q_cur), q_st_u);
      if (q_err[0] < 0.0) {
        q_err = [-q_err[0], -q_err[1], -q_err[2], -q_err[3]];
      }
      const nu_st = [2.0 * q_err[1], 2.0 * q_err[2], 2.0 * q_err[3]];

      const H_st = new Float64Array(27);
      H_st[0] = 1.0;
      H_st[10] = 1.0;
      H_st[20] = 1.0;

      const R_st = [
        sigma_st_xy_rad * sigma_st_xy_rad,
        sigma_st_xy_rad * sigma_st_xy_rad,
        sigma_st_z_rad * sigma_st_z_rad,
      ];
      const { PHt, S } = computeInnovationCov(P, H_st, R_st, 1.0e-18);
      const K_st = mrdivide9x3By3x3Sym(PHt, S);

      const dx_st = new Float64Array(9);
      for (let r = 0; r < 9; r++) {
        const off = r * 3;
        dx_st[r] = K_st[off] * nu_st[0] + K_st[off + 1] * nu_st[1] + K_st[off + 2] * nu_st[2];
      }

      q_cur = quatNormalize(quatMul(q_cur, rotvecToQuat([dx_st[0], dx_st[1], dx_st[2]])));
      bg_cur[0] += dx_st[3]; bg_cur[1] += dx_st[4]; bg_cur[2] += dx_st[5];
      bm_cur[0] += dx_st[6]; bm_cur[1] += dx_st[7]; bm_cur[2] += dx_st[8];

      P = applyJosephUpdate(P, H_st, K_st, R_st);
    }
  }

  // 4. Magnetometer Update with Chi-Square NIS & Per-Axis FDI Isolation
  const A_mag = quatToDcm(q_cur);
  const B_pred_body = dcmMulVec(A_mag, H_orb_uT);
  const nu_m = [
    B_meas_uT[0] - (B_pred_body[0] + bm_cur[0]),
    B_meas_uT[1] - (B_pred_body[1] + bm_cur[1]),
    B_meas_uT[2] - (B_pred_body[2] + bm_cur[2]),
  ];

  const H_m = new Float64Array(27);
  // H_m(1:3, 1:3) = skew3(B_pred_body), H_m(1:3, 7:9) = I3
  H_m[1] = -B_pred_body[2]; H_m[2] = B_pred_body[1]; H_m[6] = 1.0;
  H_m[9] = B_pred_body[2];  H_m[11] = -B_pred_body[0]; H_m[16] = 1.0;
  H_m[18] = -B_pred_body[1]; H_m[19] = B_pred_body[0]; H_m[26] = 1.0;

  const rm = sigma_m_uT * sigma_m_uT;
  const R_m = [rm, rm, rm];
  const { PHt: PHt_m, S: S_m } = computeInnovationCov(P, H_m, R_m, 1.0e-12);

  const Sinv_nu = solve3x3(S_m, nu_m);
  const nis_raw = nu_m[0] * Sinv_nu[0] + nu_m[1] * Sinv_nu[1] + nu_m[2] * Sinv_nu[2];
  const nis_mag = nis_raw < 0.0 ? 0.0 : nis_raw;

  const fault_flags = [0.0, 0.0, 0.0];
  const R_m_eff = [rm, rm, rm];
  let anyInflated = false;
  if (t_s >= 300.0) {
    for (let ax = 0; ax < 3; ax++) {
      let s_ii = S_m[ax * 3 + ax];
      if (s_ii < 1.0e-12) s_ii = 1.0e-12;
      const z_ax = Math.abs(nu_m[ax]) / Math.sqrt(s_ii);
      if (z_ax > fdi_z_thresh) {
        fault_flags[ax] = 1.0;
        R_m_eff[ax] = fdi_r_inflate * rm;
        anyInflated = true;
      }
    }
  }

  let S_m_eff = S_m;
  if (anyInflated) {
    S_m_eff = new Float64Array(S_m);
    for (let ax = 0; ax < 3; ax++) {
      S_m_eff[ax * 3 + ax] += R_m_eff[ax] - rm;
    }
  }

  const K_m = mrdivide9x3By3x3Sym(PHt_m, S_m_eff);
  const dx_m = new Float64Array(9);
  for (let r = 0; r < 9; r++) {
    const off = r * 3;
    dx_m[r] = K_m[off] * nu_m[0] + K_m[off + 1] * nu_m[1] + K_m[off + 2] * nu_m[2];
  }

  q_cur = quatNormalize(quatMul(q_cur, rotvecToQuat([dx_m[0], dx_m[1], dx_m[2]])));
  bg_cur[0] += dx_m[3]; bg_cur[1] += dx_m[4]; bg_cur[2] += dx_m[5];
  bm_cur[0] += dx_m[6]; bm_cur[1] += dx_m[7]; bm_cur[2] += dx_m[8];

  P = applyJosephUpdate(P, H_m, K_m, R_m_eff);

  // 5. Finalize Posterior Outputs
  if (
    q_cur[0] * q_prev[0] +
    q_cur[1] * q_prev[1] +
    q_cur[2] * q_prev[2] +
    q_cur[3] * q_prev[3] <
    0.0
  ) {
    q_cur = [-q_cur[0], -q_cur[1], -q_cur[2], -q_cur[3]];
  }

  let p_att_trace = P[0] + P[10] + P[20];
  if (p_att_trace < 0.0) p_att_trace = 0.0;
  const att_err_cov_deg = RAD2DEG * Math.sqrt(p_att_trace);

  // 6. Autonomous Mode Manager & Fault-Tolerant Active Control
  let fsw_mode;
  if (mode_cmd > 0.5) {
    fsw_mode = mode_cmd;
  } else if (t_s < t_switch_s - 1.0e-9) {
    fsw_mode = 1.0;
  } else {
    fsw_mode = 2.0;
  }

  const A_hat = quatToDcm(q_cur);
  const w_bi_hat = [
    w_gyro_meas[0] - bg_cur[0],
    w_gyro_meas[1] - bg_cur[1],
    w_gyro_meas[2] - bg_cur[2],
  ];

  let B_b_T;
  if (fault_flags[0] > 0.5 || fault_flags[1] > 0.5 || fault_flags[2] > 0.5) {
    const B_mod = dcmMulVec(A_hat, H_orb_uT);
    B_b_T = [B_mod[0] * 1.0e-6, B_mod[1] * 1.0e-6, B_mod[2] * 1.0e-6];
  } else {
    B_b_T = [
      (B_meas_uT[0] - bm_cur[0]) * 1.0e-6,
      (B_meas_uT[1] - bm_cur[1]) * 1.0e-6,
      (B_meas_uT[2] - bm_cur[2]) * 1.0e-6,
    ];
  }

  let B2 = B_b_T[0] * B_b_T[0] + B_b_T[1] * B_b_T[1] + B_b_T[2] * B_b_T[2];
  if (B2 < 1.0e-12) B2 = 1.0e-12;

  const T_rw_cmd = [0.0, 0.0, 0.0];
  const m_mtq_cmd = [0.0, 0.0, 0.0];

  if (fsw_mode < 1.5) {
    // Mode 1: B-Dot Magnetorquer Detumbling
    const jMin = Math.min(J_diag[0], J_diag[1], J_diag[2]);
    const k_cap = 3.0 * w_orbit * jMin;
    const k_eff = bdot_gain < k_cap ? bdot_gain : k_cap;
    const cWB = cross3(w_bi_hat, B_b_T);
    const scale = k_eff / B2;
    m_mtq_cmd[0] = clamp(scale * cWB[0], -mtq_m_max, mtq_m_max);
    m_mtq_cmd[1] = clamp(scale * cWB[1], -mtq_m_max, mtq_m_max);
    m_mtq_cmd[2] = clamp(scale * cWB[2], -mtq_m_max, mtq_m_max);
  } else {
    // Mode 2: 3-Axis Nadir Pointing Quaternion PD (RW) + MTQ Momentum Dumping
    const sgn = q_cur[0] >= 0.0 ? 1.0 : -1.0;
    const e_q = [sgn * q_cur[1], sgn * q_cur[2], sgn * q_cur[3]];
    const w_bo_est = [
      w_bi_hat[0] + w_orbit * A_hat[1],
      w_bi_hat[1] + w_orbit * A_hat[4],
      w_bi_hat[2] + w_orbit * A_hat[7],
    ];
    const H_tot = [
      J_diag[0] * w_bi_hat[0] + h_rw_meas[0],
      J_diag[1] * w_bi_hat[1] + h_rw_meas[1],
      J_diag[2] * w_bi_hat[2] + h_rw_meas[2],
    ];
    const gyro_term = cross3(w_bi_hat, H_tot);
    for (let ax = 0; ax < 3; ax++) {
      const T_ctrl_des = -pd_kp * e_q[ax] - pd_kd * w_bo_est[ax] + gyro_term[ax];
      let trw = clamp(-T_ctrl_des, -rw_T_max, rw_T_max);
      if (
        (h_rw_meas[ax] >= rw_h_max && trw > 0.0) ||
        (h_rw_meas[ax] <= -rw_h_max && trw < 0.0)
      ) {
        trw = 0.0;
      }
      T_rw_cmd[ax] = trw;
    }
    const cHB = cross3(h_rw_meas, B_b_T);
    const dScale = dump_gain / B2;
    m_mtq_cmd[0] = clamp(dScale * cHB[0], -mtq_m_max, mtq_m_max);
    m_mtq_cmd[1] = clamp(dScale * cHB[1], -mtq_m_max, mtq_m_max);
    m_mtq_cmd[2] = clamp(dScale * cHB[2], -mtq_m_max, mtq_m_max);
  }

  // Pack exact 103-double output array matching C99 SIL
  const out = new Float64Array(103);
  out[0] = q_cur[0]; out[1] = q_cur[1]; out[2] = q_cur[2]; out[3] = q_cur[3];
  out[4] = bg_cur[0]; out[5] = bg_cur[1]; out[6] = bg_cur[2];
  out[7] = bm_cur[0]; out[8] = bm_cur[1]; out[9] = bm_cur[2];
  for (let i = 0; i < 81; i++) {
    out[10 + i] = P[i];
  }
  out[91] = fsw_mode;
  out[92] = T_rw_cmd[0]; out[93] = T_rw_cmd[1]; out[94] = T_rw_cmd[2];
  out[95] = m_mtq_cmd[0]; out[96] = m_mtq_cmd[1]; out[97] = m_mtq_cmd[2];
  out[98] = nis_mag;
  out[99] = fault_flags[0]; out[100] = fault_flags[1]; out[101] = fault_flags[2];
  out[102] = att_err_cov_deg;

  return out;
}

// ============================================================================
// Orbital Environment Evaluator (Exact adcs_space_environment + P4 Dipole)
// ============================================================================
export function evaluateOrbitEnvironment(tOrb, orbitParams = DEFAULT_DERIVED) {
  const p = orbitParams || DEFAULT_DERIVED;
  const u = p.w0 * tOrb;
  const cu = Math.cos(u);
  const su = Math.sin(u);

  const rHat = [
    p.c_raan * cu - p.s_raan * p.c_inc * su,
    p.s_raan * cu + p.c_raan * p.c_inc * su,
    p.s_inc * su,
  ];
  const vHat = [
    -p.c_raan * su - p.s_raan * p.c_inc * cu,
    -p.s_raan * su + p.c_raan * p.c_inc * cu,
    p.s_inc * cu,
  ];
  const hHat = [p.s_raan * p.s_inc, -p.c_raan * p.s_inc, p.c_inc];

  const o_x = vHat;
  const o_y = [-hHat[0], -hHat[1], -hHat[2]];
  const o_z = [-rHat[0], -rHat[1], -rHat[2]];

  const rx = p.r0_m * rHat[0];
  const ry = p.r0_m * rHat[1];
  const rz = p.r0_m * rHat[2];
  const r_eci_km = [p.r0_km * rHat[0], p.r0_km * rHat[1], p.r0_km * rHat[2]];

  const gmst_rad = p.gmst0_rad + WE * tOrb;
  const cg = Math.cos(gmst_rad);
  const sg = Math.sin(gmst_rad);
  const ecefX = cg * rx + sg * ry;
  const ecefY = -sg * rx + cg * ry;
  const ecefZ = rz;

  const lat_deg = Math.asin(clamp(ecefZ / p.r0_m, -1.0, 1.0)) * RAD2DEG;
  const lon_deg = Math.atan2(ecefY, ecefX) * RAD2DEG;

  // Cylindrical Earth shadow (eclipse) model
  const sunEci = p.sun_eci;
  const projSun = sunEci[0] * rx + sunEci[1] * ry + sunEci[2] * rz;
  const px = rx - sunEci[0] * projSun;
  const py = ry - sunEci[1] * projSun;
  const pz = rz - sunEci[2] * projSun;
  const perpDist = Math.hypot(px, py, pz);
  const in_eclipse = projSun < 0.0 && perpDist < p.R_E_m;

  // Sun unit vector in Orbit Frame
  const sun_orb = [
    o_x[0] * sunEci[0] + o_x[1] * sunEci[1] + o_x[2] * sunEci[2],
    o_y[0] * sunEci[0] + o_y[1] * sunEci[1] + o_y[2] * sunEci[2],
    o_z[0] * sunEci[0] + o_z[1] * sunEci[1] + o_z[2] * sunEci[2],
  ];

  // P4 Tilted Magnetic Dipole in Orbit Frame [T] and [uT]
  const cWet = Math.cos(WE * tOrb);
  const sWet = Math.sin(WE * tOrb);
  const common = p.c_ep * p.s_inc - p.s_ep * p.c_inc * cWet;
  const H1 = p.B0_T * (cu * common - su * (p.s_ep * sWet));
  const H2 = -p.B0_T * (p.c_ep * p.c_inc + p.s_ep * p.s_inc * cWet);
  const H3 = 2.0 * p.B0_T * (su * common + cu * (p.s_ep * sWet));

  const H_orb_T = [H1, H2, H3];
  const H_orb_uT = [H1 * 1.0e6, H2 * 1.0e6, H3 * 1.0e6];
  const B_mag_uT = Math.hypot(H_orb_uT[0], H_orb_uT[1], H_orb_uT[2]);
  const invB = B_mag_uT > 1.0e-12 ? 1.0 / B_mag_uT : 0.0;
  const B_orb_unit = [H_orb_uT[0] * invB, H_orb_uT[1] * invB, H_orb_uT[2] * invB];

  return {
    tOrb,
    gmst_rad,
    r_eci_km,
    o_x,
    o_y,
    o_z,
    lat_deg,
    lon_deg,
    in_eclipse,
    sun_orb,
    H_orb_T,
    H_orb_uT,
    B_mag_uT,
    B_orb_unit,
    w_orb: p.w0,
    alt_km: p.alt_km,
    rho_atm: p.rho_atm,
    gg_coeff: p.gg_coeff,
    aero_force: p.aero_force,
    earth_half_cone_deg: p.earth_half_cone_deg,
    st_earth_excl_deg: p.st_earth_excl_deg,
  };
}

/**
 * Initializes exact circular ECI position & velocity [m, m/s] from orbital time tOrb.
 */
function initCircularStateFromOrbitalTime(tOrb, p) {
  const u = p.w0 * tOrb;
  const cu = Math.cos(u);
  const su = Math.sin(u);
  const rHat = [
    p.c_raan * cu - p.s_raan * p.c_inc * su,
    p.s_raan * cu + p.c_raan * p.c_inc * su,
    p.s_inc * su,
  ];
  const vHat = [
    -p.c_raan * su - p.s_raan * p.c_inc * cu,
    -p.s_raan * su + p.c_raan * p.c_inc * cu,
    p.s_inc * cu,
  ];
  return {
    r_eci: [p.r0_m * rHat[0], p.r0_m * rHat[1], p.r0_m * rHat[2]],
    v_eci: [p.v_orb * vHat[0], p.v_orb * vHat[1], p.v_orb * vHat[2]],
  };
}

/**
 * Evaluates full orbital environment (live LVLH frame, live w_orb, eclipse,
 * co-rotating atmosphere density, live 3D tilted dipole magnetic field, and
 * ground track) directly from instantaneous 6-DoF ECI state (r_m, v_ms).
 * Reproduces evaluateOrbitEnvironment() to machine precision on circular orbits.
 */
export function evaluateOrbitEnvironmentFromState(r_m, v_ms, tOrb, orbitParams = DEFAULT_DERIVED) {
  const p = orbitParams || DEFAULT_DERIVED;
  const rx = r_m[0], ry = r_m[1], rz = r_m[2];
  const vx = v_ms[0], vy = v_ms[1], vz = v_ms[2];

  const rMag = Math.max(Math.hypot(rx, ry, rz), 1.0e3);
  const invR = 1.0 / rMag;
  const rHat = [rx * invR, ry * invR, rz * invR];

  // Live LVLH Orbit frame: o_z = -r/|r| (Nadir), o_y = -h/|h| (-Normal), o_x = o_y x o_z (Along-track)
  const hx = ry * vz - rz * vy;
  const hy = rz * vx - rx * vz;
  const hz = rx * vy - ry * vx;
  const hMag = Math.max(Math.hypot(hx, hy, hz), 1.0);
  const invH = 1.0 / hMag;

  const o_z = [-rHat[0], -rHat[1], -rHat[2]];
  const o_y = [-hx * invH, -hy * invH, -hz * invH];
  const o_x_raw = cross3(o_y, o_z);
  const oxNrm = Math.hypot(o_x_raw[0], o_x_raw[1], o_x_raw[2]) || 1.0;
  const o_x = [o_x_raw[0] / oxNrm, o_x_raw[1] / oxNrm, o_x_raw[2] / oxNrm];

  const w_orb = hMag * invR * invR;
  const alt_km = (rMag - R_E_M) * 1.0e-3;
  const r_eci_km = [rx * 1.0e-3, ry * 1.0e-3, rz * 1.0e-3];

  // ECEF ground track
  const gmst_rad = p.gmst0_rad + WE * tOrb;
  const cg = Math.cos(gmst_rad);
  const sg = Math.sin(gmst_rad);
  const ecefX = cg * rx + sg * ry;
  const ecefY = -sg * rx + cg * ry;
  const ecefZ = rz;
  const lat_deg = Math.asin(clamp(ecefZ * invR, -1.0, 1.0)) * RAD2DEG;
  const lon_deg = Math.atan2(ecefY, ecefX) * RAD2DEG;

  // Cylindrical Earth shadow (eclipse) check
  const sunEci = p.sun_eci;
  const projSun = sunEci[0] * rx + sunEci[1] * ry + sunEci[2] * rz;
  const px = rx - sunEci[0] * projSun;
  const py = ry - sunEci[1] * projSun;
  const pz = rz - sunEci[2] * projSun;
  const in_eclipse = projSun < 0.0 && Math.hypot(px, py, pz) < p.R_E_m;

  // Sun unit vector in live LVLH Orbit Frame
  const sun_orb = [
    o_x[0] * sunEci[0] + o_x[1] * sunEci[1] + o_x[2] * sunEci[2],
    o_y[0] * sunEci[0] + o_y[1] * sunEci[1] + o_y[2] * sunEci[2],
    o_z[0] * sunEci[0] + o_z[1] * sunEci[1] + o_z[2] * sunEci[2],
  ];

  // Live 3D Tilted Magnetic Dipole in ECI projected to live LVLH Orbit Frame
  // Matches P4 dipole formula identically at circular reference orbit and scales as 1/r^3
  const dipPhase = WE * tOrb + p.raan_rad;
  const mx = p.s_ep * Math.sin(dipPhase);
  const my = -p.s_ep * Math.cos(dipPhase);
  const mz = p.c_ep;
  const mDotR = mx * rHat[0] + my * rHat[1] + mz * rHat[2];
  const B_r_T = ME * invR * invR * invR;
  const bxEci = B_r_T * (mx - 3.0 * mDotR * rHat[0]);
  const byEci = B_r_T * (my - 3.0 * mDotR * rHat[1]);
  const bzEci = B_r_T * (mz - 3.0 * mDotR * rHat[2]);

  const H1 = o_x[0] * bxEci + o_x[1] * byEci + o_x[2] * bzEci;
  const H2 = o_y[0] * bxEci + o_y[1] * byEci + o_y[2] * bzEci;
  const H3 = o_z[0] * bxEci + o_z[1] * byEci + o_z[2] * bzEci;

  const H_orb_T = [H1, H2, H3];
  const H_orb_uT = [H1 * 1.0e6, H2 * 1.0e6, H3 * 1.0e6];
  const B_mag_uT = Math.hypot(H_orb_uT[0], H_orb_uT[1], H_orb_uT[2]);
  const invB = B_mag_uT > 1.0e-12 ? 1.0 / B_mag_uT : 0.0;
  const B_orb_unit = [H_orb_uT[0] * invB, H_orb_uT[1] * invB, H_orb_uT[2] * invB];

  // Live velocity direction in Orbit frame & co-rotating drag / gravity-gradient
  const vRelX = vx + WE_ROT * ry;
  const vRelY = vy - WE_ROT * rx;
  const vRelZ = vz;
  const vRelMag = Math.hypot(vRelX, vRelY, vRelZ);
  const rho_atm = computeLiveAtmDensity(alt_km, p);
  const aero_force = 0.5 * rho_atm * vRelMag * vRelMag * p.C_D * p.sat_area_m2;
  const gg_coeff = (3.0 * MU) * invR * invR * invR;

  const vMag = Math.max(Math.hypot(vx, vy, vz), 1.0);
  const vHatEci = [vx / vMag, vy / vMag, vz / vMag];
  const v_hat_orb = normalizeUnitVec3([
    o_x[0] * vHatEci[0] + o_x[1] * vHatEci[1] + o_x[2] * vHatEci[2],
    o_y[0] * vHatEci[0] + o_y[1] * vHatEci[1] + o_y[2] * vHatEci[2],
    o_z[0] * vHatEci[0] + o_z[1] * vHatEci[1] + o_z[2] * vHatEci[2],
  ], [1.0, 0.0, 0.0]);

  const earth_half_cone_deg = Math.asin(clamp(p.R_E_m * invR, -1.0, 1.0)) * RAD2DEG;
  const st_earth_excl_deg = earth_half_cone_deg + p.st_earth_koz_deg;

  return {
    tOrb,
    gmst_rad,
    r_eci_km,
    o_x,
    o_y,
    o_z,
    v_hat_orb,
    lat_deg,
    lon_deg,
    in_eclipse,
    sun_orb,
    H_orb_T,
    H_orb_uT,
    B_mag_uT,
    B_orb_unit,
    w_orb,
    alt_km,
    rho_atm,
    gg_coeff,
    aero_force,
    earth_half_cone_deg,
    st_earth_excl_deg,
  };
}

// ============================================================================
// LiveCubeSatEngine — Real-Time Closed-Loop CubeSat Physics & FSW Simulator
// ============================================================================
export class LiveCubeSatEngine {
  constructor(options = {}) {
    this.apiBase = typeof options.apiBase === 'string' ? options.apiBase : '';

    this.controls = {
      adcsMode: 'nadir', // 'free' | 'bdot' | 'nadir' | 'custom'
      targetEulerDeg: [0.0, 0.0, 0.0], // [roll, pitch, yaw] deg in [-90, +90]
      rateLimitEnabled: true, // ST-safe rate limit
      kp: 2.2e-4,
      kd: 1.2e-3,
      bdotGain: 2.0e-5,
      dumpGain: 1.5e-3,
      disturbancesEnabled: true,
      faults: { x: 'none', y: 'none', z: 'none' },
      scheduledFaultsEnabled: true,
      fdiEnabled: true,
      starTrackerMode: 'auto', // 'auto' | 'blind'
      useC99Sil: false,
    };

    // Phase 7 Autonomous 6-DoF Propulsion & Orbital GNC Controls
    this.propControls = {
      engineType: 'chemical', // 'chemical' | 'electric'
      maneuver: 'none', // 'none' | 'hohmann' | 'deorbit' | 'plane_change' | 'spiral' | 'manual_prograde' | 'manual_retrograde' | 'manual_normal'
      j2Enabled: true,
    };

    this._rng = new SeededRng(20260401);
    this._accumDt = 0.0;
    this._asyncBusy = false;
    this._silFailCount = 0;

    // Preallocated 136-double FSW argument vector
    this._fswArgs = new Float64Array(136);

    // Initialize parametric scenario state (backwards compatible with no args)
    this._p = deriveScenarioParams(options.scenario || DEFAULT_SCENARIO);
    this.scenario = this._p.scen;

    if (options.scenario) {
      this.applyScenario(options.scenario);
    } else {
      this._syncControlsFromScenario();
      this.reset(options.preset || 'nadir_acq');
    }
  }

  _syncControlsFromScenario() {
    const s = this.scenario;
    const ce = s.control_estimation;
    this.controls.adcsMode = s.initial.live_mode;
    this.controls.targetEulerDeg = Array.isArray(s.initial.target_euler_deg)
      ? [
          clamp(s.initial.target_euler_deg[0], -90, 90),
          clamp(s.initial.target_euler_deg[1], -90, 90),
          clamp(s.initial.target_euler_deg[2], -90, 90),
        ]
      : [0.0, 0.0, 0.0];
    this.controls.kp = ce.pd_kp;
    this.controls.kd = ce.pd_kd;
    this.controls.bdotGain = ce.bdot_gain;
    this.controls.dumpGain = ce.dump_gain;
    this.controls.rateLimitEnabled = Boolean(ce.rate_limit_enabled);
    this.controls.fdiEnabled = Boolean(ce.fdi_enabled);
    this.controls.disturbancesEnabled = Boolean(s.spacecraft.disturbances_enabled);
    this.controls.scheduledFaultsEnabled = Boolean(s.faults.enabled);
    this.controls.faults = { x: 'none', y: 'none', z: 'none' };
    this.controls.starTrackerMode = 'auto';

    // Sync propulsion settings from scenario
    const prop = s.propulsion || PROPULSION_CLASS_DEFAULTS['1U'];
    this.propControls.engineType = prop.type === 'electric' ? 'electric' : 'chemical';
    this.propControls.j2Enabled = Boolean(prop.j2_j3_j4_enabled);
    this.propControls.maneuver = 'none';
  }

  /**
   * Dynamically applies any Schema-v1 scenario JSON to the live physics & FSW engine,
   * recomputes all physical auto-derivations & 3x3 SPD inertia inverse, syncs cockpit
   * controls, and resets simulation to the scenario's initial state.
   */
  applyScenario(scenJson) {
    this._p = deriveScenarioParams(scenJson || DEFAULT_SCENARIO);
    this.scenario = this._p.scen;
    this._syncControlsFromScenario();
    return this.reset('scenario');
  }

  /**
   * Returns a complete Schema-v1 JSON object reflecting the active scenario plus
   * any live cockpit tweaks, ready for POST /api/scenarios or file download.
   */
  exportScenario(customId, customName) {
    const out = normalizeScenario(this.scenario);
    if (typeof customId === 'string' && customId.trim()) {
      out.id = customId.trim();
    }
    if (typeof customName === 'string' && customName.trim()) {
      out.name = customName.trim();
    }
    out.schema_version = 1;
    out.spacecraft.disturbances_enabled = Boolean(this.controls.disturbancesEnabled);
    out.initial.live_mode = this.controls.adcsMode;
    out.initial.target_euler_deg = [...this.controls.targetEulerDeg];
    out.faults.enabled = Boolean(this.controls.scheduledFaultsEnabled);
    out.control_estimation.pd_kp = this.controls.kp;
    out.control_estimation.pd_kd = this.controls.kd;
    out.control_estimation.bdot_gain = this.controls.bdotGain;
    out.control_estimation.dump_gain = this.controls.dumpGain;
    out.control_estimation.rate_limit_enabled = Boolean(this.controls.rateLimitEnabled);
    out.control_estimation.fdi_enabled = Boolean(this.controls.fdiEnabled);
    out.propulsion.type = this.propControls.engineType === 'electric' ? 'electric' : 'chemical';
    out.propulsion.j2_j3_j4_enabled = Boolean(this.propControls.j2Enabled);
    return out;
  }

  getScenario() {
    return normalizeScenario(this.scenario);
  }

  getDerivedParams() {
    const p = this._p;
    return {
      R_E_km: p.R_E_km,
      alt_km: p.alt_km,
      r0_km: p.r0_km,
      w0: p.w0,
      T_orb_s: p.T_orb_s,
      v_orb: p.v_orb,
      rho_atm: p.rho_atm,
      earth_half_cone_deg: p.earth_half_cone_deg,
      st_earth_excl_deg: p.st_earth_excl_deg,
      spacecraft_class: p.spacecraft_class,
      J_diag: [...p.J_diag],
      J_offdiag: [...p.J_offdiag],
      m_dry_kg: p.m_dry_kg,
      m_prop_kg: p.m_prop0_kg,
      chem_thrust_N: p.chem_thrust_N,
      chem_isp_s: p.chem_isp_s,
      elec_thrust_N: p.elec_thrust_N,
      elec_isp_s: p.elec_isp_s,
      burn_align_tol_deg: p.burn_align_tol_deg,
      j2_j3_j4_enabled: p.j2_j3_j4_enabled,
      reentry_alt_km: p.reentry_alt_km,
    };
  }

  /**
   * Samples one full closed LEO orbit ring in Three.js ECI units (1 unit = 1000 km)
   * with per-point eclipse flags for dynamic 3D orbit ring & umbra redraws.
   */
  getOrbitGeometrySamples(numPts = 180) {
    const n = Math.max(16, Math.min(1440, Math.round(Number(numPts) || 180)));
    const p = this._p;
    const scale = 1.0 / 1000.0;
    const r_eci_units = new Array(n + 1);
    const in_eclipse = new Array(n + 1);

    for (let i = 0; i <= n; i++) {
      const tSample = (i / n) * p.T_orb_s;
      const env = evaluateOrbitEnvironment(tSample, p);
      r_eci_units[i] = [
        env.r_eci_km[0] * scale,
        env.r_eci_km[1] * scale,
        env.r_eci_km[2] * scale,
      ];
      in_eclipse[i] = env.in_eclipse ? 1 : 0;
    }

    return {
      r_eci_units,
      in_eclipse,
      sun_eci: [...p.sun_eci],
      R_E_units: p.R_E_km * scale,
      r0_units: p.r0_km * scale,
      eps_rad: p.eps_rad,
      eps_deg: p.eps_deg,
      alt_km: p.alt_km,
      inc_deg: p.inc_deg,
      raan_deg: p.raan_deg,
      T_orb_s: p.T_orb_s,
    };
  }

  /**
   * Samples the live osculating 3D Keplerian orbit ring around Earth in Three.js
   * ECI units (1 unit = 1000 km), plus eclipse flags, Apogee/Perigee 3D markers,
   * and optional Target Orbit ring for real-time morphing during burns.
   */
  getLiveOsculatingOrbit(numPts = 160) {
    const n = Math.max(24, Math.min(720, Math.round(Number(numPts) || 160)));
    const p = this._p;
    const k = this._kepler || rvToKepler(this.r_eci, this.v_eci);
    const scale = 1.0e-6; // meters -> 1000 km Three.js ECI units
    const r_eci_units = new Array(n + 1);
    const in_eclipse = new Array(n + 1);

    const eccClamped = Math.min(k.ecc, 0.96);
    const p_m = Math.max(k.p_m, R_E_M * 0.5);
    const ph = k.p_hat;
    const qh = k.q_hat;
    const sunEci = p.sun_eci;

    for (let i = 0; i <= n; i++) {
      const nu = (i / n) * 2.0 * Math.PI;
      const cn = Math.cos(nu);
      const sn = Math.sin(nu);
      const rNu = p_m / Math.max(0.04, 1.0 + eccClamped * cn);
      const rx = rNu * (cn * ph[0] + sn * qh[0]);
      const ry = rNu * (cn * ph[1] + sn * qh[1]);
      const rz = rNu * (cn * ph[2] + sn * qh[2]);

      r_eci_units[i] = [rx * scale, ry * scale, rz * scale];

      const projSun = sunEci[0] * rx + sunEci[1] * ry + sunEci[2] * rz;
      const px = rx - sunEci[0] * projSun;
      const py = ry - sunEci[1] * projSun;
      const pz = rz - sunEci[2] * projSun;
      in_eclipse[i] = projSun < 0.0 && Math.hypot(px, py, pz) < p.R_E_m ? 1 : 0;
    }

    const rApoUnits = k.r_apo_m * scale;
    const rPeriUnits = k.r_peri_m * scale;
    const apogee_eci_units = [-rApoUnits * ph[0], -rApoUnits * ph[1], -rApoUnits * ph[2]];
    const perigee_eci_units = [rPeriUnits * ph[0], rPeriUnits * ph[1], rPeriUnits * ph[2]];

    const target_r_units =
      this._targetAltKm !== null && Number.isFinite(this._targetAltKm)
        ? (R_E_KM + this._targetAltKm) * 1.0e-3
        : null;

    let target_orbit_units = null;
    if (target_r_units !== null) {
      target_orbit_units = new Array(n + 1);
      for (let i = 0; i <= n; i++) {
        const ang = (i / n) * 2.0 * Math.PI;
        const ca = Math.cos(ang);
        const sa = Math.sin(ang);
        target_orbit_units[i] = [
          target_r_units * (ca * ph[0] + sa * qh[0]),
          target_r_units * (ca * ph[1] + sa * qh[1]),
          target_r_units * (ca * ph[2] + sa * qh[2]),
        ];
      }
    }

    return {
      r_eci_units,
      in_eclipse,
      apogee_eci_units,
      perigee_eci_units,
      target_r_units,
      target_orbit_units,
      sun_eci: [...p.sun_eci],
      R_E_units: R_E_KM * 1.0e-3,
      eps_rad: p.eps_rad,
      apogee_km: k.apogee_km,
      perigee_km: k.perigee_km,
      ecc: k.ecc,
      inc_deg: k.inc_deg,
      raan_deg: k.raan_deg,
      sma_km: k.sma_km,
    };
  }

  /**
   * Returns array of up to ~300 flown ECI positions (in 1000 km Three.js units).
   */
  getFlownTrail() {
    if (!Array.isArray(this._flownTrail) || this._flownTrail.length === 0) {
      return [];
    }
    const cur = [
      this.r_eci[0] * 1.0e-6,
      this.r_eci[1] * 1.0e-6,
      this.r_eci[2] * 1.0e-6,
    ];
    const last = this._flownTrail[this._flownTrail.length - 1];
    const d2 =
      (cur[0] - last[0]) * (cur[0] - last[0]) +
      (cur[1] - last[1]) * (cur[1] - last[1]) +
      (cur[2] - last[2]) * (cur[2] - last[2]);
    if (d2 > 1.0e-8) {
      return [...this._flownTrail, cur];
    }
    return [...this._flownTrail];
  }

  _findEclipseOrbitalTime() {
    const p = this._p;
    // Preserve exact verified 2350 s eclipse point for default 1U 512 km orbit
    if (
      Math.abs(p.alt_km - 512.0) < 1.0e-3 &&
      Math.abs(p.inc_deg - 83.0) < 1.0e-3 &&
      Math.abs(p.raan_deg - 25.0) < 1.0e-3
    ) {
      const envCheck = evaluateOrbitEnvironment(2350.0, p);
      if (envCheck.in_eclipse) {
        return 2350.0;
      }
    }
    const samples = 180;
    let firstEcl = -1;
    let lastEcl = -1;
    let minSunProj = Infinity;
    let minSunT = 0.5 * p.T_orb_s;

    for (let i = 0; i < samples; i++) {
      const tS = (i / samples) * p.T_orb_s;
      const env = evaluateOrbitEnvironment(tS, p);
      if (env.in_eclipse) {
        if (firstEcl < 0) firstEcl = i;
        lastEcl = i;
      }
      const proj =
        p.sun_eci[0] * env.r_eci_km[0] +
        p.sun_eci[1] * env.r_eci_km[1] +
        p.sun_eci[2] * env.r_eci_km[2];
      if (proj < minSunProj) {
        minSunProj = proj;
        minSunT = tS;
      }
    }
    if (firstEcl >= 0) {
      const midIdx = 0.5 * (firstEcl + lastEcl);
      return (midIdx / samples) * p.T_orb_s;
    }
    return minSunT;
  }

  _findSunlitOrbitalTime() {
    const p = this._p;
    const baseT = 1200.0;
    if (!evaluateOrbitEnvironment(baseT, p).in_eclipse) {
      return baseT;
    }
    for (let k = 1; k <= 16; k++) {
      const cand = (baseT + (k / 16) * p.T_orb_s) % p.T_orb_s;
      if (!evaluateOrbitEnvironment(cand, p).in_eclipse) {
        return cand;
      }
    }
    return baseT;
  }

  // --------------------------------------------------------------------------
  // Convenience Control Setters
  // --------------------------------------------------------------------------
  setMode(mode) {
    if (mode === 'free' || mode === 'bdot' || mode === 'nadir' || mode === 'custom') {
      this.controls.adcsMode = mode;
      this._refreshSnapshotOnly();
    }
  }

  setTargetEulerDeg(rollDeg, pitchDeg, yawDeg) {
    this.controls.targetEulerDeg = [
      clamp(Number(rollDeg) || 0, -90, 90),
      clamp(Number(pitchDeg) || 0, -90, 90),
      clamp(Number(yawDeg) || 0, -90, 90),
    ];
    this._refreshSnapshotOnly();
  }

  setFault(axis, type) {
    const key = typeof axis === 'number' ? ['x', 'y', 'z'][axis] : String(axis).toLowerCase();
    if (key !== 'x' && key !== 'y' && key !== 'z') return;
    if (type !== 'none' && type !== 'bias' && type !== 'stuck' && type !== 'noise') return;
    this.controls.faults[key] = type;
    if (type !== 'stuck') {
      const idx = key === 'x' ? 0 : key === 'y' ? 1 : 2;
      this._stuckLatched[idx] = false;
    }
  }

  clearFaults() {
    this.controls.faults = { x: 'none', y: 'none', z: 'none' };
    this._stuckLatched = [false, false, false];
  }

  setScheduledFaultsEnabled(enabled) {
    this.controls.scheduledFaultsEnabled = Boolean(enabled);
  }

  setFdiEnabled(enabled) {
    this.controls.fdiEnabled = Boolean(enabled);
  }

  setUseC99Sil(enabled) {
    this.controls.useC99Sil = Boolean(enabled);
    this._silFailCount = 0;
  }

  // --------------------------------------------------------------------------
  // Phase 7 Propulsion & Autonomous 6-DoF Orbital GNC Controls
  // --------------------------------------------------------------------------
  setPropulsionType(type) {
    const raw = typeof type === 'string' ? type.trim().toLowerCase() : 'chemical';
    const next =
      raw === 'electric' || raw === 'ion' || raw === 'elec' ? 'electric' : 'chemical';
    this.propControls.engineType = next;
    this._updateOrbitalGNC();
    this._refreshSnapshotOnly();
    return this._snapshot;
  }

  setJ2Enabled(enabled) {
    this.propControls.j2Enabled = Boolean(enabled);
    this._refreshSnapshotOnly();
    return this._snapshot;
  }

  startManeuver(name, opts = {}) {
    const valid = new Set([
      'none',
      'hohmann',
      'deorbit',
      'plane_change',
      'spiral',
      'manual_prograde',
      'manual_retrograde',
      'manual_normal',
    ]);
    const raw = typeof name === 'string' ? name.trim().toLowerCase() : 'none';
    const maneuver = valid.has(raw) ? raw : 'none';

    this.propControls.maneuver = maneuver;
    this._burnIntErr = [0.0, 0.0, 0.0];
    this._coastStartT = this.t;
    this._targetAltKm = null;
    this._targetPerigeeKm = null;
    this._targetDeltaIncDeg = null;
    this._targetIncDeg = null;

    if (maneuver === 'none') {
      this._maneuverPhase = 'idle';
      this._gncOverrideActive = false;
      this.throttle = 0.0;
      this.thrust_N = 0.0;
      this.burn_align_err_deg = 0.0;
      this.gnc_state = this.reentry_active ? 'REENTRY' : 'IDLE';
      this._refreshSnapshotOnly();
      return this._snapshot;
    }

    // Ensure ADCS is in an active pointing mode so RWs slew to the burn attitude
    if (this.controls.adcsMode === 'free' || this.controls.adcsMode === 'bdot') {
      this.controls.adcsMode = 'nadir';
    }

    const k = this._kepler || rvToKepler(this.r_eci, this.v_eci);

    if (maneuver === 'hohmann') {
      const curAlt = k.alt_km;
      if (Number.isFinite(Number(opts.targetAltKm))) {
        this._targetAltKm = Math.max(curAlt + 5.0, Number(opts.targetAltKm));
      } else if (Number.isFinite(Number(opts.deltaAltKm))) {
        this._targetAltKm = Math.max(curAlt + 5.0, curAlt + Number(opts.deltaAltKm));
      } else if (Math.abs(curAlt - 512.0) < 2.0) {
        this._targetAltKm = 650.0;
      } else {
        this._targetAltKm = Math.round((curAlt + 138.0) * 10.0) / 10.0;
      }
      this._maneuverPhase = 'burn1';
    } else if (maneuver === 'deorbit') {
      this._targetPerigeeKm = Number.isFinite(Number(opts.targetPerigeeKm))
        ? clamp(Number(opts.targetPerigeeKm), 75.0, this._p.reentry_alt_km - 5.0)
        : Math.max(85.0, this._p.reentry_alt_km - 30.0);
      this._maneuverPhase = 'burn1';
    } else if (maneuver === 'plane_change') {
      const dInc = Number.isFinite(Number(opts.deltaIncDeg)) ? Number(opts.deltaIncDeg) : 1.0;
      this._targetDeltaIncDeg = dInc;
      this._targetIncDeg = clamp(k.inc_deg + dInc, 0.5, 179.5);
      this._maneuverPhase = 'active';
    } else if (maneuver === 'spiral') {
      if (opts.engineType) {
        this.setPropulsionType(opts.engineType);
      } else if (!opts.keepEngine) {
        this.propControls.engineType = 'electric';
      }
      this._maneuverPhase = 'active';
    } else {
      // manual_prograde | manual_retrograde | manual_normal
      this._maneuverPhase = 'active';
    }

    this._updateOrbitalGNC();
    this._refreshSnapshotOnly();
    return this._snapshot;
  }

  refuel() {
    this.m_prop_kg = this._p.m_prop0_kg;
    if (this.gnc_state === 'FUEL_EMPTY') {
      this.gnc_state = this.propControls.maneuver === 'none' ? 'IDLE' : 'SLEW_TO_BURN';
    }
    this._updateOrbitalGNC();
    this._refreshSnapshotOnly();
    return this._snapshot;
  }

  jumpToEquatorialNode() {
    // Rotates instantaneous orbital state smoothly along current osculating ellipse
    // to the ascending equatorial node (z = 0, vz > 0) for immediate plane-change demo
    const k = this._kepler || rvToKepler(this.r_eci, this.v_eci);
    const p = this._p;
    const nuNode = ((2.0 * Math.PI - k.argp_deg * DEG2RAD) % (2.0 * Math.PI) + 2.0 * Math.PI) % (2.0 * Math.PI);
    const cn = Math.cos(nuNode);
    const sn = Math.sin(nuNode);
    const rNu = k.p_m / Math.max(0.05, 1.0 + k.ecc * cn);
    const vFac = Math.sqrt(MU / Math.max(k.p_m, 1.0e5));
    const ph = k.p_hat;
    const qh = k.q_hat;
    this.r_eci = [
      rNu * (cn * ph[0] + sn * qh[0]),
      rNu * (cn * ph[1] + sn * qh[1]),
      rNu * (cn * ph[2] + sn * qh[2]),
    ];
    this.v_eci = [
      vFac * (-sn * ph[0] + (k.ecc + cn) * qh[0]),
      vFac * (-sn * ph[1] + (k.ecc + cn) * qh[1]),
      vFac * (-sn * ph[2] + (k.ecc + cn) * qh[2]),
    ];
    this._kepler = rvToKepler(this.r_eci, this.v_eci);
    this._env = evaluateOrbitEnvironmentFromState(this.r_eci, this.v_eci, this.t + this._orbitPhaseOffset, p);
    this._prevRdotV = this.r_eci[0] * this.v_eci[0] + this.r_eci[1] * this.v_eci[1] + this.r_eci[2] * this.v_eci[2];
    this._flownTrail = [[this.r_eci[0] * 1.0e-6, this.r_eci[1] * 1.0e-6, this.r_eci[2] * 1.0e-6]];
    this._evalStarTrackerStatus(this._env);
    this._updateOrbitalGNC();
    this._refreshSnapshotOnly();
    return this._snapshot;
  }

  // --------------------------------------------------------------------------
  // Presets & Interactive Actions
  // --------------------------------------------------------------------------
  reset(preset = 'nadir_acq') {
    const p = this._p;
    const init = this.scenario.initial;
    const seedOffset = (this.scenario.sensors.rng_seed - 42) | 0;
    this._rng = new SeededRng((20260401 + seedOffset) >>> 0);
    this._accumDt = 0.0;
    this._stepCount = 0;
    this._elapsedSinceReset = 0.0;

    // True biases from active scenario
    this.bm_true = [...p.bm_true_init];
    this.bg_true = [...p.bg_true_init];

    // Fault latches
    this._stuckLatched = [false, false, false];
    this._stuckValue = [0.0, 0.0, 0.0];
    this._lastGoodB = [0.0, 0.0, 0.0];

    // Reset manual faults on preset reset
    this.controls.faults = { x: 'none', y: 'none', z: 'none' };
    if (preset !== 'scenario') {
      this.controls.targetEulerDeg = [0.0, 0.0, 0.0];
    }

    // Reset SIL diagnostics
    this.fsw_backend = this.controls.useC99Sil ? 'C99 SIL' : 'JS';
    this.c99_us = 0.0;
    this.sil_diff_max = 0.0;
    this._silFailCount = 0;

    // Reset actuators & diagnostics
    const hInit = init.h_rw_init_mNms || [0.0, 0.0, 0.0];
    this.h_rw = [
      clamp(hInit[0] * 1.0e-3, -p.rw_h_max, p.rw_h_max),
      clamp(hInit[1] * 1.0e-3, -p.rw_h_max, p.rw_h_max),
      clamp(hInit[2] * 1.0e-3, -p.rw_h_max, p.rw_h_max),
    ];
    this.T_rw_cmd = [0.0, 0.0, 0.0];
    this.m_mtq_cmd = [0.0, 0.0, 0.0];
    this.nis_mag = 0.0;
    this.fault_flags = [0, 0, 0];
    this.att_err_cov_deg = 10.0;

    // Reset MEKF covariance matrix P (9x9 column-major)
    this.P = new Float64Array(81);

    if (preset === 'tumble') {
      this.t = 0.0;
      this._orbitPhaseOffset = 0.0;
      const eDeg = init.ctrl_euler_deg;
      const wDeg = init.ctrl_w_deg_s;
      this.q_true = eulerZyxToQuat(eDeg[0] * DEG2RAD, eDeg[1] * DEG2RAD, eDeg[2] * DEG2RAD);
      this.w_bi = [wDeg[0] * DEG2RAD, wDeg[1] * DEG2RAD, wDeg[2] * DEG2RAD];
      this.controls.adcsMode = 'bdot';

      const qInitErr = eulerZyxToQuat(6.0 * DEG2RAD, -4.0 * DEG2RAD, 8.0 * DEG2RAD);
      this.q_hat = quatNormalize(quatMul(this.q_true, qInitErr));
      this.bg_hat = [0.0, 0.0, 0.0];
      this.bm_hat = [0.0, 0.0, 0.0];
      this._initCovariance(15.0, 0.005, 10.0);
    } else if (preset === 'eclipse') {
      const tEcl = this._findEclipseOrbitalTime();
      this.t = Math.round(tEcl * 10.0) / 10.0;
      this._orbitPhaseOffset = 0.0;
      this.q_true = eulerZyxToQuat(20.0 * DEG2RAD, -15.0 * DEG2RAD, 25.0 * DEG2RAD);
      this.w_bi = [0.8 * DEG2RAD, -0.6 * DEG2RAD, 0.5 * DEG2RAD];
      this.controls.adcsMode = 'nadir';

      const qInitErr = eulerZyxToQuat(3.0 * DEG2RAD, -2.0 * DEG2RAD, 3.0 * DEG2RAD);
      this.q_hat = quatNormalize(quatMul(this.q_true, qInitErr));
      this.bg_hat = [0.0, 0.0, 0.0];
      this.bm_hat = [0.0, 0.0, 0.0];
      this._initCovariance(10.0, 0.004, 10.0);
    } else {
      // 'scenario' or default 'nadir_acq': Sunlit daylight orbit with active scenario initial state
      this.t = 0.0;
      this._orbitPhaseOffset = this._findSunlitOrbitalTime();
      const eDeg = init.live_euler_deg;
      const wDeg = init.live_w_deg_s;
      this.q_true = eulerZyxToQuat(eDeg[0] * DEG2RAD, eDeg[1] * DEG2RAD, eDeg[2] * DEG2RAD);
      this.w_bi = [wDeg[0] * DEG2RAD, wDeg[1] * DEG2RAD, wDeg[2] * DEG2RAD];
      this.controls.adcsMode = preset === 'scenario' ? init.live_mode : 'nadir';

      const qInitErr = eulerZyxToQuat(4.0 * DEG2RAD, -3.0 * DEG2RAD, 5.0 * DEG2RAD);
      this.q_hat = quatNormalize(quatMul(this.q_true, qInitErr));
      this.bg_hat = [0.0, 0.0, 0.0];
      this.bm_hat = [0.0, 0.0, 0.0];
      this._initCovariance(10.0, 0.004, 10.0);
    }

    // Reset Phase 7 6-DoF propulsion & GNC state
    this.m_prop_kg = p.m_prop0_kg;
    this.dv_used_m_s = 0.0;
    this.throttle = 0.0;
    this.thrust_N = 0.0;
    this.gnc_state = 'IDLE';
    this.burn_align_err_deg = 0.0;
    this.reentry_active = false;
    this.propControls.maneuver = 'none';
    this._maneuverPhase = 'idle';
    this._gncOverrideActive = false;
    this._q_burn_target = [1.0, 0.0, 0.0, 0.0];
    this._targetAltKm = null;
    this._targetPerigeeKm = null;
    this._targetDeltaIncDeg = null;
    this._targetIncDeg = null;
    this._coastStartT = 0.0;
    this._burnIntErr = [0.0, 0.0, 0.0];

    // Initialize true 6-DoF ECI orbital state (r_eci [m], v_eci [m/s]) cleanly from circular orbit
    const initOrb = initCircularStateFromOrbitalTime(this.t + this._orbitPhaseOffset, p);
    this.r_eci = initOrb.r_eci;
    this.v_eci = initOrb.v_eci;
    this._prevRdotV =
      this.r_eci[0] * this.v_eci[0] +
      this.r_eci[1] * this.v_eci[1] +
      this.r_eci[2] * this.v_eci[2];
    this._kepler = rvToKepler(this.r_eci, this.v_eci);
    this._flownTrail = [
      [this.r_eci[0] * 1.0e-6, this.r_eci[1] * 1.0e-6, this.r_eci[2] * 1.0e-6],
    ];

    // Evaluate initial environment & Star Tracker optical state from 6-DoF ECI state
    this._env = evaluateOrbitEnvironmentFromState(
      this.r_eci,
      this.v_eci,
      this.t + this._orbitPhaseOffset,
      p
    );
    this._evalStarTrackerStatus(this._env);

    // Seed lastGoodB from initial attitude
    const A0 = quatToDcm(this.q_true);
    const B0 = dcmMulVec(A0, this._env.H_orb_uT);
    this._lastGoodB = [
      B0[0] + this.bm_true[0],
      B0[1] + this.bm_true[1],
      B0[2] + this.bm_true[2],
    ];

    // Initialize history ring buffer with t0 point
    this._history = [];
    this._snapshot = this._buildSnapshot();
    this._recordHistorySample();
    return this._snapshot;
  }

  _initCovariance(attDeg, bgRadS, bmUT) {
    this.P.fill(0.0);
    const pAtt = (attDeg * DEG2RAD) ** 2;
    const pBg = bgRadS * bgRadS;
    const pBm = bmUT * bmUT;
    for (let i = 0; i < 3; i++) {
      this.P[i + i * 9] = pAtt;
      this.P[i + 3 + (i + 3) * 9] = pBg;
      this.P[i + 6 + (i + 6) * 9] = pBm;
    }
    this.att_err_cov_deg = RAD2DEG * Math.sqrt(3.0 * pAtt);
  }

  kickTumble() {
    // Random ~6.0 deg/s tumble impulse
    const rx = this._rng.randn();
    const ry = this._rng.randn();
    const rz = this._rng.randn();
    const nrm = Math.hypot(rx, ry, rz) || 1.0;
    const mag = 6.0 * DEG2RAD;
    this.w_bi[0] += (rx / nrm) * mag;
    this.w_bi[1] += (ry / nrm) * mag;
    this.w_bi[2] += (rz / nrm) * mag;
    this._evalStarTrackerStatus(this._env);
    this._refreshSnapshotOnly();
    return this._snapshot;
  }

  impulseKick() {
    // Short micrometeoroid disturbance kick (~2.5 deg/s)
    const rx = this._rng.randn();
    const ry = this._rng.randn();
    const rz = this._rng.randn();
    const nrm = Math.hypot(rx, ry, rz) || 1.0;
    const mag = 2.5 * DEG2RAD;
    this.w_bi[0] += (rx / nrm) * mag;
    this.w_bi[1] += (ry / nrm) * mag;
    this.w_bi[2] += (rz / nrm) * mag;
    this._evalStarTrackerStatus(this._env);
    this._refreshSnapshotOnly();
    return this._snapshot;
  }

  jumpToEclipse() {
    // Smoothly move 6-DoF orbital state into Earth's 3D shadow umbra for the active scenario
    // without breaking the rolling telemetry chart's continuous mission clock!
    const p = this._p;
    const tEcl = this._findEclipseOrbitalTime();
    this._orbitPhaseOffset = tEcl - this.t;
    const orb = initCircularStateFromOrbitalTime(tEcl, p);
    this.r_eci = orb.r_eci;
    this.v_eci = orb.v_eci;
    this._prevRdotV =
      this.r_eci[0] * this.v_eci[0] +
      this.r_eci[1] * this.v_eci[1] +
      this.r_eci[2] * this.v_eci[2];
    this._kepler = rvToKepler(this.r_eci, this.v_eci);
    this._flownTrail = [
      [this.r_eci[0] * 1.0e-6, this.r_eci[1] * 1.0e-6, this.r_eci[2] * 1.0e-6],
    ];
    this._env = evaluateOrbitEnvironmentFromState(this.r_eci, this.v_eci, tEcl, p);
    this._evalStarTrackerStatus(this._env);
    this._updateOrbitalGNC();
    this._refreshSnapshotOnly();
    return this._snapshot;
  }

  // --------------------------------------------------------------------------
  // Star Tracker Blinding & Sensor Sampling
  // --------------------------------------------------------------------------
  _evalStarTrackerStatus(env) {
    const p = this._p;
    const A = quatToDcm(this.q_true);
    // Transform Star Tracker boresight (default -Z_B [0,0,-1]) Body->Orbit via A^T
    const bOrb = dcmTransposeMulVec(A, p.st_boresight_b);
    const bx = bOrb[0];
    const by = bOrb[1];
    const bz = bOrb[2];

    const cosSun = clamp(bx * env.sun_orb[0] + by * env.sun_orb[1] + bz * env.sun_orb[2], -1.0, 1.0);
    const angSunDeg = Math.acos(cosSun) * RAD2DEG;
    const cosNadir = clamp(bz, -1.0, 1.0);
    const angNadirDeg = Math.acos(cosNadir) * RAD2DEG;
    const wNormDegS = Math.hypot(this.w_bi[0], this.w_bi[1], this.w_bi[2]) * RAD2DEG;

    const isForcedBlind = this.controls.starTrackerMode === 'blind';
    const isSunBlind = !env.in_eclipse && angSunDeg < p.st_sun_koz_deg;
    const earthExclDeg =
      env && Number.isFinite(env.st_earth_excl_deg) ? env.st_earth_excl_deg : p.st_earth_excl_deg;
    const isEarthBlind = angNadirDeg < earthExclDeg;
    const isRateBlind = wNormDegS > p.st_rate_max_deg_s;

    this.st_valid = !(isForcedBlind || isSunBlind || isEarthBlind || isRateBlind);
    if (isForcedBlind) {
      this.st_blind_reason = 'FORCED';
    } else if (isRateBlind) {
      this.st_blind_reason = `RATE > ${p.st_rate_max_deg_s.toFixed(1)}°/s`;
    } else if (isEarthBlind) {
      this.st_blind_reason = 'EARTH LIMB';
    } else if (isSunBlind) {
      this.st_blind_reason = 'SUN KOZ';
    } else {
      this.st_blind_reason = '';
    }
  }

  _getEffectiveAxisFault(ax) {
    const key = ax === 0 ? 'x' : ax === 1 ? 'y' : 'z';
    const manual = this.controls.faults[key];
    if (manual && manual !== 'none') {
      const mag = manual === 'bias' ? FAULT_BIAS_UT : manual === 'noise' ? FAULT_NOISE_STD_UT : 0.0;
      return { type: manual, magnitude: mag };
    }
    if (this.controls.scheduledFaultsEnabled && Array.isArray(this._p.fault_schedule)) {
      for (let i = 0; i < this._p.fault_schedule.length; i++) {
        const entry = this._p.fault_schedule[i];
        if (
          entry.axis === ax + 1 &&
          entry.type !== 'none' &&
          this.t >= entry.t_start &&
          this.t <= entry.t_end
        ) {
          const fallbackMag =
            entry.type === 'bias' ? FAULT_BIAS_UT : entry.type === 'noise' ? FAULT_NOISE_STD_UT : 0.0;
          const mag = Number.isFinite(entry.magnitude) && (entry.type === 'stuck' || entry.magnitude > 0)
            ? entry.magnitude
            : fallbackMag;
          return { type: entry.type, magnitude: mag };
        }
      }
    }
    return { type: 'none', magnitude: 0.0 };
  }

  _hasAnyInjectedFault() {
    for (let ax = 0; ax < 3; ax++) {
      if (this._getEffectiveAxisFault(ax).type !== 'none') {
        return true;
      }
    }
    return false;
  }

  _sampleSensors(env) {
    const p = this._p;
    const A_true = quatToDcm(this.q_true);

    // 1. MEMS 3-Axis Gyroscope
    const rrwStep = p.gyro_sigma_rrw * Math.sqrt(p.dt_s);
    const w_gyro_meas = [0.0, 0.0, 0.0];
    for (let i = 0; i < 3; i++) {
      this.bg_true[i] += rrwStep * this._rng.randn();
      w_gyro_meas[i] = this.w_bi[i] + this.bg_true[i] + p.gyro_sigma_arw * this._rng.randn();
    }

    // 2. 3-Axis Magnetometer + Live Manual or Scheduled Fault Injection
    const B_body_true_uT = dcmMulVec(A_true, env.H_orb_uT);
    const B_meas_uT = [0.0, 0.0, 0.0];
    for (let ax = 0; ax < 3; ax++) {
      const f = this._getEffectiveAxisFault(ax);
      const bNom = B_body_true_uT[ax] + this.bm_true[ax] + p.sigma_m_uT * this._rng.randn();
      if (f.type === 'bias') {
        B_meas_uT[ax] = bNom + f.magnitude;
        this._stuckLatched[ax] = false;
      } else if (f.type === 'stuck') {
        if (!this._stuckLatched[ax]) {
          this._stuckValue[ax] = this._lastGoodB[ax];
          this._stuckLatched[ax] = true;
        }
        B_meas_uT[ax] = this._stuckValue[ax];
      } else if (f.type === 'noise') {
        B_meas_uT[ax] = B_body_true_uT[ax] + this.bm_true[ax] + f.magnitude * this._rng.randn();
        this._stuckLatched[ax] = false;
      } else {
        B_meas_uT[ax] = bNom;
        this._lastGoodB[ax] = bNom;
        this._stuckLatched[ax] = false;
      }
    }

    // 3. Digital Sun Sensor (1 Hz outside eclipse)
    let sun_valid = 0.0;
    let sun_meas = [0.0, 0.0, 0.0];
    if (!env.in_eclipse && this._stepCount % p.sun_stride === 0) {
      const sb = dcmMulVec(A_true, env.sun_orb);
      const nv = [
        p.sigma_sun_rad * this._rng.randn(),
        p.sigma_sun_rad * this._rng.randn(),
        p.sigma_sun_rad * this._rng.randn(),
      ];
      const c = cross3(nv, sb);
      const raw = [sb[0] + c[0], sb[1] + c[1], sb[2] + c[2]];
      const nrm = Math.hypot(raw[0], raw[1], raw[2]) || 1.0;
      sun_meas = [raw[0] / nrm, raw[1] / nrm, raw[2] / nrm];
      sun_valid = 1.0;
    }

    // 4. Star Tracker (configurable Hz when all 3 KOZ & rate rules clear)
    this._evalStarTrackerStatus(env);
    let st_valid = 0.0;
    let q_st_meas = [1.0, 0.0, 0.0, 0.0];
    if (this.st_valid && this._stepCount % p.st_stride === 0) {
      const nxy1 = p.st_sigma_xy_rad * this._rng.randn();
      const nxy2 = p.st_sigma_xy_rad * this._rng.randn();
      const nz = p.st_sigma_z_rad * this._rng.randn();
      const dq = quatNormalize([1.0, 0.5 * nxy1, 0.5 * nxy2, 0.5 * nz]);
      let qm = quatNormalize(quatMul(this.q_true, dq));
      if (
        qm[0] * this.q_true[0] +
        qm[1] * this.q_true[1] +
        qm[2] * this.q_true[2] +
        qm[3] * this.q_true[3] <
        0.0
      ) {
        qm = [-qm[0], -qm[1], -qm[2], -qm[3]];
      }
      q_st_meas = qm;
      st_valid = 1.0;
    }

    return { w_gyro_meas, B_meas_uT, sun_meas, sun_valid, q_st_meas, st_valid };
  }

  // --------------------------------------------------------------------------
  // Pack Exact 136-Double FSW Arguments & Apply Output + Control Overrides
  // --------------------------------------------------------------------------
  _packFswArgs(env, sens) {
    const p = this._p;
    const a = this._fswArgs;
    // Enable FSW's internal t_s >= 300.0 FDI gate immediately once initial 2 s transient
    // clears (or immediately on fault), while keeping exact JS == C99 input parity!
    const fdiGateActive = this._elapsedSinceReset >= 2.0 || this._hasAnyInjectedFault();
    const t_fsw = fdiGateActive ? Math.max(this.t, 300.0) : this.t;
    const fdi_z_thresh = this.controls.fdiEnabled ? p.fdi_z_thresh : 1.0e9;
    const mode_cmd = this.controls.adcsMode === 'bdot' ? 1.0 : 2.0;

    a[0] = t_fsw;
    a[1] = p.dt_s;
    a[2] = this.q_hat[0]; a[3] = this.q_hat[1]; a[4] = this.q_hat[2]; a[5] = this.q_hat[3];
    a[6] = this.bg_hat[0]; a[7] = this.bg_hat[1]; a[8] = this.bg_hat[2];
    a[9] = this.bm_hat[0]; a[10] = this.bm_hat[1]; a[11] = this.bm_hat[2];
    for (let i = 0; i < 81; i++) {
      a[12 + i] = this.P[i];
    }
    a[93] = sens.B_meas_uT[0]; a[94] = sens.B_meas_uT[1]; a[95] = sens.B_meas_uT[2];
    a[96] = env.H_orb_uT[0];   a[97] = env.H_orb_uT[1];   a[98] = env.H_orb_uT[2];
    a[99] = sens.sun_meas[0];  a[100] = sens.sun_meas[1]; a[101] = sens.sun_meas[2];
    a[102] = env.sun_orb[0];   a[103] = env.sun_orb[1];   a[104] = env.sun_orb[2];
    a[105] = sens.sun_valid;
    a[106] = sens.q_st_meas[0]; a[107] = sens.q_st_meas[1];
    a[108] = sens.q_st_meas[2]; a[109] = sens.q_st_meas[3];
    a[110] = sens.st_valid;
    a[111] = sens.w_gyro_meas[0]; a[112] = sens.w_gyro_meas[1]; a[113] = sens.w_gyro_meas[2];
    a[114] = this.h_rw[0]; a[115] = this.h_rw[1]; a[116] = this.h_rw[2];
    a[117] = mode_cmd;
    a[118] = p.J_diag[0]; a[119] = p.J_diag[1]; a[120] = p.J_diag[2];
    a[121] = env && Number.isFinite(env.w_orb) ? env.w_orb : p.w0;
    a[122] = p.t_switch_s;
    a[123] = p.sigma_m_uT;
    a[124] = p.sigma_sun_rad;
    a[125] = p.st_sigma_xy_rad;
    a[126] = p.st_sigma_z_rad;
    a[127] = fdi_z_thresh;
    a[128] = p.fdi_r_inflate;
    a[129] = this.controls.bdotGain;
    a[130] = this.controls.kp;
    a[131] = this.controls.kd;
    a[132] = this.controls.dumpGain;
    a[133] = p.rw_T_max;
    a[134] = p.rw_h_max;
    a[135] = p.mtq_m_max;
    return a;
  }

  _getTargetQuaternion() {
    if (this._gncOverrideActive && Array.isArray(this._q_burn_target)) {
      return this._q_burn_target;
    }
    if (this.controls.adcsMode === 'custom') {
      const e = this.controls.targetEulerDeg;
      return eulerZyxToQuat(e[0] * DEG2RAD, e[1] * DEG2RAD, e[2] * DEG2RAD);
    }
    return [1.0, 0.0, 0.0, 0.0];
  }

  /**
   * Autonomous 6-DoF Orbital GNC State Machine:
   * Determines desired burn axis u_burn_orb, computes q_burn_target, enforces
   * strict < burn_align_tol_deg (2.0 deg) ADCS alignment gate, and manages
   * Hohmann, Deorbit, Plane Change, Electric Spiral, and Manual burn modes.
   */
  _updateOrbitalGNC() {
    const p = this._p;
    const env = this._env;
    const k = this._kepler || rvToKepler(this.r_eci, this.v_eci);

    if (k.alt_km < p.reentry_alt_km) {
      this.reentry_active = true;
    }

    if (this.reentry_active) {
      this.gnc_state = 'REENTRY';
      this.throttle = 0.0;
      this.thrust_N = 0.0;
      this._gncOverrideActive = false;
      this.burn_align_err_deg = 0.0;
      return;
    }

    const maneuver = this.propControls.maneuver;
    if (maneuver === 'none') {
      this.gnc_state = 'IDLE';
      this.throttle = 0.0;
      this.thrust_N = 0.0;
      this._gncOverrideActive = false;
      this.burn_align_err_deg = 0.0;
      return;
    }

    const isElec = this.propControls.engineType === 'electric';
    const F_active = isElec ? p.elec_thrust_N : p.chem_thrust_N;
    const m_wet = p.m_dry_kg + Math.max(0.0, this.m_prop_kg);
    const vOrb = env && env.v_hat_orb ? env.v_hat_orb : [1.0, 0.0, 0.0];

    let burnRequested = false;
    let u_burn_orb = [1.0, 0.0, 0.0];
    let nonBurnState = 'COAST';

    if (maneuver === 'hohmann') {
      const targetAlt = this._targetAltKm !== null ? this._targetAltKm : p.alt_km + 138.0;
      if (this._maneuverPhase === 'burn1') {
        if (k.apogee_km >= targetAlt - 0.5) {
          this._maneuverPhase = 'coast_apo';
          this._coastStartT = this.t;
          burnRequested = false;
          nonBurnState = 'COAST';
        } else {
          u_burn_orb = vOrb;
          burnRequested = true;
        }
      } else if (this._maneuverPhase === 'coast_apo') {
        const rApo = Math.max(k.r_apo_m, R_E_M + 100.0e3);
        const rTgt = R_E_M + targetAlt * 1000.0;
        const vApo = Math.sqrt(Math.max(1.0, MU * (2.0 / rApo - 1.0 / Math.max(k.sma_m, rApo * 0.5))));
        const vCirc = Math.sqrt(MU / rTgt);
        const dv2Est = Math.max(0.0, vCirc - vApo);
        const tBurn2Est = (m_wet * dv2Est) / Math.max(F_active, 1.0e-6);
        const wNow = env && Number.isFinite(env.w_orb) ? env.w_orb : p.w0;
        const leadDeg = clamp(0.5 * tBurn2Est * wNow * RAD2DEG + 1.5, 4.5, 22.0);

        const coastDt = this.t - this._coastStartT;
        const distToApoDeg = Math.abs(k.nu_deg - 180.0);
        const rdotv =
          this.r_eci[0] * this.v_eci[0] +
          this.r_eci[1] * this.v_eci[1] +
          this.r_eci[2] * this.v_eci[2];
        const crossedApo = coastDt > 0.20 * k.T_orb_s && this._prevRdotV > 0.0 && rdotv <= 0.0;

        if ((coastDt > 0.15 * k.T_orb_s && distToApoDeg <= leadDeg) || crossedApo) {
          this._maneuverPhase = 'burn2';
          u_burn_orb = vOrb;
          burnRequested = true;
        } else {
          burnRequested = false;
          nonBurnState = 'COAST';
        }
      } else if (this._maneuverPhase === 'burn2') {
        if (k.perigee_km >= targetAlt - 1.5 || k.sma_km >= R_E_KM + targetAlt) {
          this._maneuverPhase = 'done';
          burnRequested = false;
          nonBurnState = 'COMPLETE';
        } else {
          u_burn_orb = vOrb;
          burnRequested = true;
        }
      } else {
        burnRequested = false;
        nonBurnState = 'COMPLETE';
      }
    } else if (maneuver === 'deorbit') {
      const targetPeri = this._targetPerigeeKm !== null ? this._targetPerigeeKm : 90.0;
      if (this._maneuverPhase === 'burn1') {
        if (k.perigee_km <= targetPeri) {
          this._maneuverPhase = 'coast_reentry';
          burnRequested = false;
          nonBurnState = 'COAST';
        } else {
          u_burn_orb = [-vOrb[0], -vOrb[1], -vOrb[2]];
          burnRequested = true;
        }
      } else {
        burnRequested = false;
        nonBurnState = 'COAST';
      }
    } else if (maneuver === 'plane_change') {
      const dInc = this._targetDeltaIncDeg !== null ? this._targetDeltaIncDeg : 1.0;
      const targetInc = this._targetIncDeg !== null ? this._targetIncDeg : p.inc_deg + dInc;
      const reached =
        dInc >= 0.0 ? k.inc_deg >= targetInc - 0.02 : k.inc_deg <= targetInc + 0.02;
      if (reached || this._maneuverPhase === 'done') {
        this._maneuverPhase = 'done';
        burnRequested = false;
        nonBurnState = 'COMPLETE';
      } else {
        const rMag = Math.max(Math.hypot(this.r_eci[0], this.r_eci[1], this.r_eci[2]), 1.0e3);
        const latAbsDeg = Math.abs(Math.asin(clamp(this.r_eci[2] / rMag, -1.0, 1.0)) * RAD2DEG);
        if (latAbsDeg <= 25.0) {
          // +h_hat (-o_y = [0,-1,0]) at ascending node (vz >= 0), -h_hat ([0,+1,0]) at descending node
          const nodeSign = (this.v_eci[2] >= 0.0 ? 1.0 : -1.0) * (dInc >= 0.0 ? 1.0 : -1.0);
          u_burn_orb = [0.0, -nodeSign, 0.0];
          burnRequested = true;
        } else {
          burnRequested = false;
          nonBurnState = 'COAST';
        }
      }
    } else if (maneuver === 'spiral' || maneuver === 'manual_prograde') {
      u_burn_orb = vOrb;
      burnRequested = true;
    } else if (maneuver === 'manual_retrograde') {
      u_burn_orb = [-vOrb[0], -vOrb[1], -vOrb[2]];
      burnRequested = true;
    } else if (maneuver === 'manual_normal') {
      u_burn_orb = [0.0, -1.0, 0.0];
      burnRequested = true;
    }

    if (!burnRequested) {
      this.gnc_state = nonBurnState;
      this.throttle = 0.0;
      this.thrust_N = 0.0;
      this._gncOverrideActive = false;
      this.burn_align_err_deg = 0.0;
      this._burnIntErr = [0.0, 0.0, 0.0];
      return;
    }

    if (this.m_prop_kg <= 1.0e-7) {
      this.gnc_state = 'FUEL_EMPTY';
      this.throttle = 0.0;
      this.thrust_N = 0.0;
      this._gncOverrideActive = false;
      this.burn_align_err_deg = 0.0;
      this._burnIntErr = [0.0, 0.0, 0.0];
      return;
    }

    this._gncOverrideActive = true;
    this._q_burn_target = computeBurnTargetQuat(u_burn_orb);

    // Exact alignment error between thruster force vector (+X_B) and desired burn vector
    const A_true = quatToDcm(this.q_true);
    const u_thr_orb = dcmTransposeMulVec(A_true, p.thrust_dir_b);
    const cosAlign = clamp(
      u_thr_orb[0] * u_burn_orb[0] +
        u_thr_orb[1] * u_burn_orb[1] +
        u_thr_orb[2] * u_burn_orb[2],
      -1.0,
      1.0
    );
    this.burn_align_err_deg = Math.acos(cosAlign) * RAD2DEG;

    if (this.burn_align_err_deg <= p.burn_align_tol_deg && this.controls.adcsMode !== 'free') {
      this.gnc_state = 'BURN_ACTIVE';
      this.throttle = 1.0;
      this.thrust_N = F_active;
    } else {
      this.gnc_state = 'SLEW_TO_BURN';
      this.throttle = 0.0;
      this.thrust_N = 0.0;
    }
  }

  _applyFswOutput(out, sens) {
    const p = this._p;
    this.q_hat = [out[0], out[1], out[2], out[3]];
    this.bg_hat = [out[4], out[5], out[6]];
    this.bm_hat = [out[7], out[8], out[9]];
    for (let i = 0; i < 81; i++) {
      this.P[i] = out[10 + i];
    }
    this.nis_mag = out[98];
    this.fault_flags = [out[99] > 0.5 ? 1 : 0, out[100] > 0.5 ? 1 : 0, out[101] > 0.5 ? 1 : 0];
    this.att_err_cov_deg = out[102];

    const mode = this.controls.adcsMode;
    if (mode === 'free') {
      this.T_rw_cmd = [0.0, 0.0, 0.0];
      this.m_mtq_cmd = [0.0, 0.0, 0.0];
      return;
    }

    if (mode === 'bdot') {
      this.T_rw_cmd = [out[92], out[93], out[94]];
      this.m_mtq_cmd = [out[95], out[96], out[97]];
      return;
    }

    // Nadir or Custom R/P/Y mode (or active Orbital GNC burn pointing):
    // Use FSW's fault-tolerant MTQ momentum dumping command directly
    this.m_mtq_cmd = [out[95], out[96], out[97]];

    if (mode === 'nadir' && !this.controls.rateLimitEnabled && !this._gncOverrideActive) {
      // Exact direct FSW (JS / ANSI C99) RW command
      this.T_rw_cmd = [out[92], out[93], out[94]];
      return;
    }

    // Custom target, GNC burn target, and/or Star Tracker-safe rate-limited slew law
    const q_target = this._getTargetQuaternion();
    const q_e = quatMul(quatConj(q_target), this.q_hat);
    const sgn = q_e[0] >= 0.0 ? 1.0 : -1.0;
    const e_q = [sgn * q_e[1], sgn * q_e[2], sgn * q_e[3]];

    const A_hat = quatToDcm(this.q_hat);
    const w_orb_now = this._env && Number.isFinite(this._env.w_orb) ? this._env.w_orb : p.w0;
    const w_bi_hat = [
      sens.w_gyro_meas[0] - this.bg_hat[0],
      sens.w_gyro_meas[1] - this.bg_hat[1],
      sens.w_gyro_meas[2] - this.bg_hat[2],
    ];
    const w_bo_est = [
      w_bi_hat[0] + w_orb_now * A_hat[1],
      w_bi_hat[1] + w_orb_now * A_hat[4],
      w_bi_hat[2] + w_orb_now * A_hat[7],
    ];
    const propFrac = p.m_prop0_kg > 1.0e-9 ? clamp(this.m_prop_kg / p.m_prop0_kg, 0.0, 1.0) : 0.0;
    const jScale = 0.80 + 0.20 * propFrac;
    const Jw_hat = mat3MulVec(p.J_mat, w_bi_hat);
    const H_tot = [
      jScale * Jw_hat[0] + this.h_rw[0],
      jScale * Jw_hat[1] + this.h_rw[1],
      jScale * Jw_hat[2] + this.h_rw[2],
    ];
    const gyro_term = cross3(w_bi_hat, H_tot);

    const kp = this.controls.kp;
    const kd = Math.max(1.0e-6, this.controls.kd);
    const T_rw = [0.0, 0.0, 0.0];

    if (this._gncOverrideActive && this.burn_align_err_deg <= 5.0) {
      // Powered-Flight High-Authority Attitude Hold + Integral CG-Offset Rejection
      // Actively counters thruster CG-offset torque (e.g. 0.75 mN*m @ 0.50 N) to keep < 0.5 deg error
      const jRatio = Math.max(p.J_diag[0], p.J_diag[1], p.J_diag[2]) / 2.1e-3;
      const kp_burn = Math.max(kp, 0.08 * jRatio);
      const kd_burn = Math.max(kd, 0.020 * jRatio);
      const ki_burn = 0.045 * jRatio;
      const intClamp = (0.90 * p.rw_T_max) / Math.max(ki_burn, 1.0e-9);

      for (let ax = 0; ax < 3; ax++) {
        if (this.throttle > 0.0) {
          this._burnIntErr[ax] = clamp(
            this._burnIntErr[ax] + e_q[ax] * p.dt_s,
            -intClamp,
            intClamp
          );
        } else {
          this._burnIntErr[ax] *= 0.90;
        }
        const T_ctrl_des =
          -kp_burn * e_q[ax] - kd_burn * w_bo_est[ax] - ki_burn * this._burnIntErr[ax] + gyro_term[ax];
        let trw = clamp(-T_ctrl_des, -p.rw_T_max, p.rw_T_max);
        if (
          (this.h_rw[ax] >= p.rw_h_max && trw > 0.0) ||
          (this.h_rw[ax] <= -p.rw_h_max && trw < 0.0)
        ) {
          trw = 0.0;
        }
        T_rw[ax] = trw;
      }
    } else if (this.controls.rateLimitEnabled) {
      // Critically-damped ST-safe rate-limited slew law
      const kp_rate = (2.0 * kp) / kd;
      for (let ax = 0; ax < 3; ax++) {
        this._burnIntErr[ax] *= 0.90;
        const w_ref = clamp(-kp_rate * e_q[ax], -p.slew_w_max_rad_s, p.slew_w_max_rad_s);
        const T_ctrl_des = -kd * (w_bo_est[ax] - w_ref) + gyro_term[ax];
        let trw = clamp(-T_ctrl_des, -p.rw_T_max, p.rw_T_max);
        if (
          (this.h_rw[ax] >= p.rw_h_max && trw > 0.0) ||
          (this.h_rw[ax] <= -p.rw_h_max && trw < 0.0)
        ) {
          trw = 0.0;
        }
        T_rw[ax] = trw;
      }
    } else {
      // Exact quaternion PD + gyroscopic decoupling toward q_target
      for (let ax = 0; ax < 3; ax++) {
        this._burnIntErr[ax] *= 0.90;
        const T_ctrl_des = -kp * e_q[ax] - kd * w_bo_est[ax] + gyro_term[ax];
        let trw = clamp(-T_ctrl_des, -p.rw_T_max, p.rw_T_max);
        if (
          (this.h_rw[ax] >= p.rw_h_max && trw > 0.0) ||
          (this.h_rw[ax] <= -p.rw_h_max && trw < 0.0)
        ) {
          trw = 0.0;
        }
        T_rw[ax] = trw;
      }
    }
    this.T_rw_cmd = T_rw;
  }

  // --------------------------------------------------------------------------
  // Coupled 6-DoF Cowell ECI Orbital + Variable-Mass Rigid-Body + RW RK4 Plant
  // --------------------------------------------------------------------------
  _eval6DoFDerivatives(r, v, m_prop, q, w_bi, h_rw, tOrb, T_rw_cmd, m_mtq_cmd, throttle) {
    const p = this._p;
    const rx = r[0], ry = r[1], rz = r[2];
    const vx = v[0], vy = v[1], vz = v[2];
    const rMag = Math.max(Math.hypot(rx, ry, rz), 1.0e3);
    const invR = 1.0 / rMag;
    const rHat = [rx * invR, ry * invR, rz * invR];
    const alt_km = (rMag - R_E_M) * 1.0e-3;

    // Live LVLH Orbit frame: o_z = -r/|r|, o_y = -h/|h|, o_x = o_y x o_z
    const hx = ry * vz - rz * vy;
    const hy = rz * vx - rx * vz;
    const hz = rx * vy - ry * vx;
    const hMag = Math.max(Math.hypot(hx, hy, hz), 1.0);
    const invH = 1.0 / hMag;
    const o_z = [-rHat[0], -rHat[1], -rHat[2]];
    const o_y = [-hx * invH, -hy * invH, -hz * invH];
    const oxRaw = cross3(o_y, o_z);
    const oxNrm = Math.hypot(oxRaw[0], oxRaw[1], oxRaw[2]) || 1.0;
    const o_x = [oxRaw[0] / oxNrm, oxRaw[1] / oxNrm, oxRaw[2] / oxNrm];
    const w_orb = hMag * invR * invR;

    // Mass & dynamic inertia J(m) = J_dry + (m_prop / m_prop0) * J_prop
    const mPropSafe = Math.max(0.0, m_prop);
    const m_wet = p.m_dry_kg + mPropSafe;
    const invM = 1.0 / Math.max(m_wet, 0.05);
    const propFrac = p.m_prop0_kg > 1.0e-9 ? clamp(mPropSafe / p.m_prop0_kg, 0.0, 1.0) : 0.0;
    const jScale = 0.80 + 0.20 * propFrac;
    const invJScale = 1.0 / jScale;

    // Cylindrical Earth shadow (eclipse) check
    const sunEci = p.sun_eci;
    const projSun = sunEci[0] * rx + sunEci[1] * ry + sunEci[2] * rz;
    const px = rx - sunEci[0] * projSun;
    const py = ry - sunEci[1] * projSun;
    const pz = rz - sunEci[2] * projSun;
    const in_eclipse = projSun < 0.0 && Math.hypot(px, py, pz) < p.R_E_m;

    // 1. Cowell ECI Gravitational Acceleration (Two-Body + Exact J2, J3, J4)
    const a_grav = computeGravityJ234(r, this.propControls.j2Enabled);
    let ax = a_grav[0];
    let ay = a_grav[1];
    let az = a_grav[2];

    // 2. Co-rotating Atmospheric Drag Acceleration
    const vRelX = vx + WE_ROT * ry;
    const vRelY = vy - WE_ROT * rx;
    const vRelZ = vz;
    const vRelMag = Math.hypot(vRelX, vRelY, vRelZ);
    const rho_atm = computeLiveAtmDensity(alt_km, p);
    const aero_force = 0.5 * rho_atm * vRelMag * vRelMag * p.C_D * p.sat_area_m2;
    if (this.controls.disturbancesEnabled || alt_km < p.reentry_alt_km) {
      const dragCoeff = -0.5 * rho_atm * (p.C_D * p.sat_area_m2 * invM) * vRelMag;
      ax += dragCoeff * vRelX;
      ay += dragCoeff * vRelY;
      az += dragCoeff * vRelZ;
    }

    // 3. Eclipse-Gated Solar Radiation Pressure Acceleration
    if (this.controls.disturbancesEnabled && !in_eclipse) {
      const srpAccel = p.srp_force * invM;
      ax -= srpAccel * sunEci[0];
      ay -= srpAccel * sunEci[1];
      az -= srpAccel * sunEci[2];
    }

    // 4. Attitude DCM & Coupled Propulsion (Thrust, Tsiolkovsky m_dot, CG-offset torque)
    const qn = quatNormalize(q);
    const A = quatToDcm(qn);

    let F_N = 0.0;
    let m_dot = 0.0;
    let dv_dot = 0.0;
    let T_thr0 = 0.0;
    let T_thr1 = 0.0;
    let T_thr2 = 0.0;

    if (throttle > 0.0 && mPropSafe > 1.0e-7) {
      const isElec = this.propControls.engineType === 'electric';
      const F_max = isElec ? p.elec_thrust_N : p.chem_thrust_N;
      const Isp = isElec ? p.elec_isp_s : p.chem_isp_s;
      F_N = throttle * F_max;

      const u_thr_orb = dcmTransposeMulVec(A, p.thrust_dir_b);
      const u_thr_eci = [
        o_x[0] * u_thr_orb[0] + o_y[0] * u_thr_orb[1] + o_z[0] * u_thr_orb[2],
        o_x[1] * u_thr_orb[0] + o_y[1] * u_thr_orb[1] + o_z[1] * u_thr_orb[2],
        o_x[2] * u_thr_orb[0] + o_y[2] * u_thr_orb[1] + o_z[2] * u_thr_orb[2],
      ];
      const aThrMag = F_N * invM;
      ax += aThrMag * u_thr_eci[0];
      ay += aThrMag * u_thr_eci[1];
      az += aThrMag * u_thr_eci[2];

      m_dot = -F_N / (Isp * G0);
      dv_dot = aThrMag;

      // Thruster CG-offset disturbance torque: T_thr_b = cross(r_thr_offset_m, F_b)
      const F_b = [F_N * p.thrust_dir_b[0], F_N * p.thrust_dir_b[1], F_N * p.thrust_dir_b[2]];
      const T_thr_raw = cross3(p.r_thr_offset_m, F_b);
      T_thr0 = T_thr_raw[0];
      T_thr1 = T_thr_raw[1];
      T_thr2 = T_thr_raw[2];

      // Automatic TVC micro-gimbal trim when powered-flight ADCS is active and RW momentum
      // climbs past 60% saturation (smoothly holds wheels at ~70-75% without saturating)
      if (this.controls.adcsMode !== 'free') {
        const tRaw = [T_thr0, T_thr1, T_thr2];
        for (let idx = 0; idx < 3; idx++) {
          if (h_rw[idx] * tRaw[idx] > 0.0) {
            const satFrac = Math.abs(h_rw[idx]) / p.rw_h_max;
            if (satFrac > 0.60) {
              const trimBlend = clamp((satFrac - 0.60) / 0.15, 0.0, 1.0);
              tRaw[idx] *= 1.0 - trimBlend;
            }
          }
        }
        T_thr0 = tRaw[0];
        T_thr1 = tRaw[1];
        T_thr2 = tRaw[2];
      }
    }

    // 5. Live 3D Tilted Magnetic Dipole in Body Frame [T]
    const dipPhase = WE * tOrb + p.raan_rad;
    const mx = p.s_ep * Math.sin(dipPhase);
    const my = -p.s_ep * Math.cos(dipPhase);
    const mz = p.c_ep;
    const mDotR = mx * rHat[0] + my * rHat[1] + mz * rHat[2];
    const B_r_T = ME * invR * invR * invR;
    const bxEci = B_r_T * (mx - 3.0 * mDotR * rHat[0]);
    const byEci = B_r_T * (my - 3.0 * mDotR * rHat[1]);
    const bzEci = B_r_T * (mz - 3.0 * mDotR * rHat[2]);
    const H_orb_T = [
      o_x[0] * bxEci + o_x[1] * byEci + o_x[2] * bzEci,
      o_y[0] * bxEci + o_y[1] * byEci + o_y[2] * bzEci,
      o_z[0] * bxEci + o_z[1] * byEci + o_z[2] * bzEci,
    ];
    const B_b = dcmMulVec(A, H_orb_T);
    const T_mtq = cross3(m_mtq_cmd, B_b);

    // 6. Live Environmental Disturbance Torques (GG + Aero + SRP + Residual Dipole)
    let T_dist0 = 0.0;
    let T_dist1 = 0.0;
    let T_dist2 = 0.0;
    if (this.controls.disturbancesEnabled) {
      const gg_coeff = (3.0 * MU) * invR * invR * invR;
      const n_b = [A[2], A[5], A[8]];
      const Jn_base = mat3MulVec(p.J_mat, n_b);
      const T_gg = cross3(n_b, [jScale * Jn_base[0], jScale * Jn_base[1], jScale * Jn_base[2]]);

      const v_b = [-aero_force * A[0], -aero_force * A[3], -aero_force * A[6]];
      const T_aero = cross3(p.r_cp, v_b);

      let T_srp = [0.0, 0.0, 0.0];
      if (!in_eclipse) {
        const sun_orb = [
          o_x[0] * sunEci[0] + o_x[1] * sunEci[1] + o_x[2] * sunEci[2],
          o_y[0] * sunEci[0] + o_y[1] * sunEci[1] + o_y[2] * sunEci[2],
          o_z[0] * sunEci[0] + o_z[1] * sunEci[1] + o_z[2] * sunEci[2],
        ];
        const s_b = dcmMulVec(A, sun_orb);
        T_srp = cross3(p.r_cp, [-p.srp_force * s_b[0], -p.srp_force * s_b[1], -p.srp_force * s_b[2]]);
      }

      const T_res = cross3(p.m_residual, B_b);

      T_dist0 = gg_coeff * T_gg[0] + T_aero[0] + T_srp[0] + T_res[0];
      T_dist1 = gg_coeff * T_gg[1] + T_aero[1] + T_srp[1] + T_res[1];
      T_dist2 = gg_coeff * T_gg[2] + T_aero[2] + T_srp[2] + T_res[2];
    }

    // 7. Exact 3D LVLH Body-to-Orbit Kinematics & Rigid-Body + RW Euler Equations
    const w_bo = [
      w_bi[0] + w_orb * A[1],
      w_bi[1] + w_orb * A[4],
      w_bi[2] + w_orb * A[7],
    ];

    const T_rw = [
      (h_rw[0] >= p.rw_h_max && T_rw_cmd[0] > 0.0) || (h_rw[0] <= -p.rw_h_max && T_rw_cmd[0] < 0.0) ? 0.0 : T_rw_cmd[0],
      (h_rw[1] >= p.rw_h_max && T_rw_cmd[1] > 0.0) || (h_rw[1] <= -p.rw_h_max && T_rw_cmd[1] < 0.0) ? 0.0 : T_rw_cmd[1],
      (h_rw[2] >= p.rw_h_max && T_rw_cmd[2] > 0.0) || (h_rw[2] <= -p.rw_h_max && T_rw_cmd[2] < 0.0) ? 0.0 : T_rw_cmd[2],
    ];

    const Jw_base = mat3MulVec(p.J_mat, w_bi);
    const H_tot = [
      jScale * Jw_base[0] + h_rw[0],
      jScale * Jw_base[1] + h_rw[1],
      jScale * Jw_base[2] + h_rw[2],
    ];
    const gyro = cross3(w_bi, H_tot);

    const q1 = qn[0], q2 = qn[1], q3 = qn[2], q4 = qn[3];
    const q_dot = [
      -0.5 * (q2 * w_bo[0] + q3 * w_bo[1] + q4 * w_bo[2]),
      0.5 * (q1 * w_bo[0] + q3 * w_bo[2] - q4 * w_bo[1]),
      0.5 * (q1 * w_bo[1] + q4 * w_bo[0] - q2 * w_bo[2]),
      0.5 * (q1 * w_bo[2] + q2 * w_bo[1] - q3 * w_bo[0]),
    ];

    const tauNet = [
      T_mtq[0] + T_dist0 + T_thr0 - T_rw[0] - gyro[0],
      T_mtq[1] + T_dist1 + T_thr1 - T_rw[1] - gyro[1],
      T_mtq[2] + T_dist2 + T_thr2 - T_rw[2] - gyro[2],
    ];
    const w_dot_base = mat3MulVec(p.J_inv, tauNet);
    const w_dot = [
      invJScale * w_dot_base[0],
      invJScale * w_dot_base[1],
      invJScale * w_dot_base[2],
    ];

    return {
      r_dot: [vx, vy, vz],
      v_dot: [ax, ay, az],
      m_dot,
      dv_dot,
      q_dot,
      w_dot,
      h_dot: T_rw,
    };
  }

  _integrate6DoFRK4() {
    const p = this._p;
    const dt = p.dt_s;
    const halfDt = 0.5 * dt;
    const sixthDt = dt / 6.0;
    const tOrb0 = this.t + this._orbitPhaseOffset;

    const r0 = this.r_eci;
    const v0 = this.v_eci;
    const m0 = this.m_prop_kg;
    const q0 = this.q_true;
    const w0 = this.w_bi;
    const h0 = this.h_rw;
    const T_rw = this.T_rw_cmd;
    const m_mtq = this.m_mtq_cmd;
    const thr = this.throttle;

    // Track pre-step r.v for apogee crossing detection
    this._prevRdotV = r0[0] * v0[0] + r0[1] * v0[1] + r0[2] * v0[2];

    const k1 = this._eval6DoFDerivatives(r0, v0, m0, q0, w0, h0, tOrb0, T_rw, m_mtq, thr);

    const r2 = [r0[0] + halfDt * k1.r_dot[0], r0[1] + halfDt * k1.r_dot[1], r0[2] + halfDt * k1.r_dot[2]];
    const v2 = [v0[0] + halfDt * k1.v_dot[0], v0[1] + halfDt * k1.v_dot[1], v0[2] + halfDt * k1.v_dot[2]];
    const m2 = Math.max(0.0, m0 + halfDt * k1.m_dot);
    const q2 = [q0[0] + halfDt * k1.q_dot[0], q0[1] + halfDt * k1.q_dot[1], q0[2] + halfDt * k1.q_dot[2], q0[3] + halfDt * k1.q_dot[3]];
    const w2 = [w0[0] + halfDt * k1.w_dot[0], w0[1] + halfDt * k1.w_dot[1], w0[2] + halfDt * k1.w_dot[2]];
    const h2 = [
      clamp(h0[0] + halfDt * k1.h_dot[0], -p.rw_h_max, p.rw_h_max),
      clamp(h0[1] + halfDt * k1.h_dot[1], -p.rw_h_max, p.rw_h_max),
      clamp(h0[2] + halfDt * k1.h_dot[2], -p.rw_h_max, p.rw_h_max),
    ];
    const k2 = this._eval6DoFDerivatives(r2, v2, m2, q2, w2, h2, tOrb0 + halfDt, T_rw, m_mtq, thr);

    const r3 = [r0[0] + halfDt * k2.r_dot[0], r0[1] + halfDt * k2.r_dot[1], r0[2] + halfDt * k2.r_dot[2]];
    const v3 = [v0[0] + halfDt * k2.v_dot[0], v0[1] + halfDt * k2.v_dot[1], v0[2] + halfDt * k2.v_dot[2]];
    const m3 = Math.max(0.0, m0 + halfDt * k2.m_dot);
    const q3 = [q0[0] + halfDt * k2.q_dot[0], q0[1] + halfDt * k2.q_dot[1], q0[2] + halfDt * k2.q_dot[2], q0[3] + halfDt * k2.q_dot[3]];
    const w3 = [w0[0] + halfDt * k2.w_dot[0], w0[1] + halfDt * k2.w_dot[1], w0[2] + halfDt * k2.w_dot[2]];
    const h3 = [
      clamp(h0[0] + halfDt * k2.h_dot[0], -p.rw_h_max, p.rw_h_max),
      clamp(h0[1] + halfDt * k2.h_dot[1], -p.rw_h_max, p.rw_h_max),
      clamp(h0[2] + halfDt * k2.h_dot[2], -p.rw_h_max, p.rw_h_max),
    ];
    const k3 = this._eval6DoFDerivatives(r3, v3, m3, q3, w3, h3, tOrb0 + halfDt, T_rw, m_mtq, thr);

    const r4 = [r0[0] + dt * k3.r_dot[0], r0[1] + dt * k3.r_dot[1], r0[2] + dt * k3.r_dot[2]];
    const v4 = [v0[0] + dt * k3.v_dot[0], v0[1] + dt * k3.v_dot[1], v0[2] + dt * k3.v_dot[2]];
    const m4 = Math.max(0.0, m0 + dt * k3.m_dot);
    const q4 = [q0[0] + dt * k3.q_dot[0], q0[1] + dt * k3.q_dot[1], q0[2] + dt * k3.q_dot[2], q0[3] + dt * k3.q_dot[3]];
    const w4 = [w0[0] + dt * k3.w_dot[0], w0[1] + dt * k3.w_dot[1], w0[2] + dt * k3.w_dot[2]];
    const h4 = [
      clamp(h0[0] + dt * k3.h_dot[0], -p.rw_h_max, p.rw_h_max),
      clamp(h0[1] + dt * k3.h_dot[1], -p.rw_h_max, p.rw_h_max),
      clamp(h0[2] + dt * k3.h_dot[2], -p.rw_h_max, p.rw_h_max),
    ];
    const k4 = this._eval6DoFDerivatives(r4, v4, m4, q4, w4, h4, tOrb0 + dt, T_rw, m_mtq, thr);

    // Advance ECI position & velocity
    const rNext = [
      r0[0] + sixthDt * (k1.r_dot[0] + 2.0 * k2.r_dot[0] + 2.0 * k3.r_dot[0] + k4.r_dot[0]),
      r0[1] + sixthDt * (k1.r_dot[1] + 2.0 * k2.r_dot[1] + 2.0 * k3.r_dot[1] + k4.r_dot[1]),
      r0[2] + sixthDt * (k1.r_dot[2] + 2.0 * k2.r_dot[2] + 2.0 * k3.r_dot[2] + k4.r_dot[2]),
    ];
    const vNext = [
      v0[0] + sixthDt * (k1.v_dot[0] + 2.0 * k2.v_dot[0] + 2.0 * k3.v_dot[0] + k4.v_dot[0]),
      v0[1] + sixthDt * (k1.v_dot[1] + 2.0 * k2.v_dot[1] + 2.0 * k3.v_dot[1] + k4.v_dot[1]),
      v0[2] + sixthDt * (k1.v_dot[2] + 2.0 * k2.v_dot[2] + 2.0 * k3.v_dot[2] + k4.v_dot[2]),
    ];

    // Re-entry detection & 65 km safety floor so deep re-entry never produces NaNs
    const rNextMag = Math.max(Math.hypot(rNext[0], rNext[1], rNext[2]), 1.0e3);
    const altNextKm = (rNextMag - R_E_M) * 1.0e-3;
    if (altNextKm < p.reentry_alt_km) {
      this.reentry_active = true;
    }
    if (altNextKm < REENTRY_FLOOR_KM) {
      const floorR = R_E_M + REENTRY_FLOOR_KM * 1000.0;
      const rUnit = [rNext[0] / rNextMag, rNext[1] / rNextMag, rNext[2] / rNextMag];
      rNext[0] = rUnit[0] * floorR;
      rNext[1] = rUnit[1] * floorR;
      rNext[2] = rUnit[2] * floorR;
      const vr = vNext[0] * rUnit[0] + vNext[1] * rUnit[1] + vNext[2] * rUnit[2];
      if (vr < 0.0) {
        vNext[0] -= vr * rUnit[0];
        vNext[1] -= vr * rUnit[1];
        vNext[2] -= vr * rUnit[2];
      }
      // Keep minimum tangential glide velocity so LVLH frame stays well-conditioned
      const vFloorMag = Math.hypot(vNext[0], vNext[1], vNext[2]);
      if (vFloorMag > 1500.0) {
        vNext[0] *= 0.998;
        vNext[1] *= 0.998;
        vNext[2] *= 0.998;
      }
    }

    this.r_eci = rNext;
    this.v_eci = vNext;

    // Advance propellant mass & cumulative Delta-V
    const mNext = m0 + sixthDt * (k1.m_dot + 2.0 * k2.m_dot + 2.0 * k3.m_dot + k4.m_dot);
    this.m_prop_kg = Math.max(0.0, mNext);
    this.dv_used_m_s += sixthDt * (k1.dv_dot + 2.0 * k2.dv_dot + 2.0 * k3.dv_dot + k4.dv_dot);

    // Advance attitude quaternion, body rate & RW momentum
    let qNext = quatNormalize([
      q0[0] + sixthDt * (k1.q_dot[0] + 2.0 * k2.q_dot[0] + 2.0 * k3.q_dot[0] + k4.q_dot[0]),
      q0[1] + sixthDt * (k1.q_dot[1] + 2.0 * k2.q_dot[1] + 2.0 * k3.q_dot[1] + k4.q_dot[1]),
      q0[2] + sixthDt * (k1.q_dot[2] + 2.0 * k2.q_dot[2] + 2.0 * k3.q_dot[2] + k4.q_dot[2]),
      q0[3] + sixthDt * (k1.q_dot[3] + 2.0 * k2.q_dot[3] + 2.0 * k3.q_dot[3] + k4.q_dot[3]),
    ]);
    if (qNext[0] * q0[0] + qNext[1] * q0[1] + qNext[2] * q0[2] + qNext[3] * q0[3] < 0.0) {
      qNext = [-qNext[0], -qNext[1], -qNext[2], -qNext[3]];
    }

    this.q_true = qNext;
    this.w_bi = [
      w0[0] + sixthDt * (k1.w_dot[0] + 2.0 * k2.w_dot[0] + 2.0 * k3.w_dot[0] + k4.w_dot[0]),
      w0[1] + sixthDt * (k1.w_dot[1] + 2.0 * k2.w_dot[1] + 2.0 * k3.w_dot[1] + k4.w_dot[1]),
      w0[2] + sixthDt * (k1.w_dot[2] + 2.0 * k2.w_dot[2] + 2.0 * k3.w_dot[2] + k4.w_dot[2]),
    ];
    this.h_rw = [
      clamp(h0[0] + sixthDt * (k1.h_dot[0] + 2.0 * k2.h_dot[0] + 2.0 * k3.h_dot[0] + k4.h_dot[0]), -p.rw_h_max, p.rw_h_max),
      clamp(h0[1] + sixthDt * (k1.h_dot[1] + 2.0 * k2.h_dot[1] + 2.0 * k3.h_dot[1] + k4.h_dot[1]), -p.rw_h_max, p.rw_h_max),
      clamp(h0[2] + sixthDt * (k1.h_dot[2] + 2.0 * k2.h_dot[2] + 2.0 * k3.h_dot[2] + k4.h_dot[2]), -p.rw_h_max, p.rw_h_max),
    ];

    // Recompute live osculating Keplerian elements & flown trail
    this._kepler = rvToKepler(this.r_eci, this.v_eci);
    const curUnits = [this.r_eci[0] * 1.0e-6, this.r_eci[1] * 1.0e-6, this.r_eci[2] * 1.0e-6];
    if (this._flownTrail.length === 0) {
      this._flownTrail.push(curUnits);
    } else {
      const last = this._flownTrail[this._flownTrail.length - 1];
      const dx = curUnits[0] - last[0];
      const dy = curUnits[1] - last[1];
      const dz = curUnits[2] - last[2];
      // Record a trail vertex roughly every 140 km (~18 s -> 300 pts ≈ 1 full orbit)
      if (dx * dx + dy * dy + dz * dz >= 0.14 * 0.14) {
        this._flownTrail.push(curUnits);
        if (this._flownTrail.length > 300) {
          this._flownTrail.shift();
        }
      }
    }

    return evaluateOrbitEnvironmentFromState(this.r_eci, this.v_eci, tOrb0 + dt, p);
  }

  _finishStep(env1) {
    const p = this._p;
    this.t = Math.round((this.t + p.dt_s) * 1000.0) / 1000.0;
    this._elapsedSinceReset = Math.round((this._elapsedSinceReset + p.dt_s) * 1000.0) / 1000.0;
    this._stepCount += 1;
    this._env = env1;
    this._evalStarTrackerStatus(env1);
    this._updateOrbitalGNC();
    this._snapshot = this._buildSnapshot();
    if (this._stepCount % p.history_stride === 0) {
      this._recordHistorySample();
    }
    return this._snapshot;
  }

  // --------------------------------------------------------------------------
  // Single Step (Sync JS & Async C99 SIL) + Frame Driver
  // --------------------------------------------------------------------------
  stepOnce() {
    const env0 = this._env;
    const sens = this._sampleSensors(env0);
    const args = this._packFswArgs(env0, sens);
    const jsOut = fswStepJS(args);

    this.fsw_backend = 'JS';
    this._updateOrbitalGNC();
    this._applyFswOutput(jsOut, sens);

    const env1 = this._integrate6DoFRK4();
    return this._finishStep(env1);
  }

  async _callC99Sil(args) {
    if (typeof fetch !== 'function') return null;
    try {
      const resp = await fetch(`${this.apiBase}/api/fsw_step`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ args: Array.from(args) }),
      });
      if (!resp.ok) return null;
      const data = await resp.json();
      if (!data || !data.ok || !Array.isArray(data.out) || data.out.length !== 103) {
        return null;
      }
      return { out: data.out, c_us: Number(data.c_us) || 0.0 };
    } catch {
      return null;
    }
  }

  async stepOnceAsync() {
    if (!this.controls.useC99Sil) {
      return this.stepOnce();
    }

    const p = this._p;
    const env0 = this._env;
    const sens = this._sampleSensors(env0);
    const args = this._packFswArgs(env0, sens);

    // Run JS reference in parallel so we compute live bit-level |JS - C99| agreement
    const jsOut = fswStepJS(args);
    const cRes = await this._callC99Sil(args);

    if (cRes) {
      this._silFailCount = 0;
      this.fsw_backend = 'C99 SIL';
      this.c99_us = cRes.c_us;

      // Max absolute difference across primary FSW state & actuator outputs
      // (q_hat[0..3], bg_hat[4..6], bm_hat[7..9], T_rw_cmd[92..94], m_mtq_cmd[95..97])
      let maxDiff = 0.0;
      for (let i = 0; i < 10; i++) {
        const d = Math.abs(jsOut[i] - cRes.out[i]);
        if (d > maxDiff) maxDiff = d;
      }
      for (let i = 92; i < 98; i++) {
        const d = Math.abs(jsOut[i] - cRes.out[i]);
        if (d > maxDiff) maxDiff = d;
      }
      this.sil_diff_max = maxDiff;
      this._updateOrbitalGNC();
      this._applyFswOutput(cRes.out, sens);
    } else {
      // Graceful automatic fallback to JS if server is unreachable
      this._silFailCount += 1;
      this.fsw_backend = 'JS';
      this._updateOrbitalGNC();
      this._applyFswOutput(jsOut, sens);
    }

    const env1 = this._integrate6DoFRK4();
    return this._finishStep(env1);
  }

  /**
   * Advances simulation time smoothly for a render frame.
   * Synchronous fast-path in JS mode; non-overlapping async path in C99 SIL mode
   * so 60 FPS WebGL rendering is never blocked.
   */
  async stepFrame(simDtToAdvance, maxSteps = 80) {
    if (!Number.isFinite(simDtToAdvance) || simDtToAdvance <= 0.0) {
      return this._snapshot;
    }

    const dt = this._p.dt_s;

    // Cap accumulated time so tab-switches never spiral
    const maxAccum = maxSteps * dt;
    this._accumDt = Math.min(this._accumDt + simDtToAdvance, maxAccum);

    const stepsToRun = Math.min(maxSteps, Math.floor(this._accumDt / dt));
    if (stepsToRun <= 0) {
      return this._snapshot;
    }

    if (!this.controls.useC99Sil) {
      this._accumDt -= stepsToRun * dt;
      for (let s = 0; s < stepsToRun; s++) {
        this.stepOnce();
      }
      return this._snapshot;
    }

    // Non-reentrant guard for async C99 SIL bridge
    if (this._asyncBusy) {
      return this._snapshot;
    }
    this._asyncBusy = true;
    this._accumDt -= stepsToRun * dt;
    try {
      // In C99 SIL mode, cap per-frame round-trips so UI stays silky 60 FPS
      const cSteps = Math.min(stepsToRun, 12);
      for (let s = 0; s < cSteps; s++) {
        await this.stepOnceAsync();
      }
    } finally {
      this._asyncBusy = false;
    }
    return this._snapshot;
  }

  async getSilStatus() {
    if (typeof fetch !== 'function') {
      return { available: false, binary: 'embedded/fsw_sil_daemon', c99_loc: 1757, malloc_count: 0 };
    }
    try {
      const resp = await fetch(`${this.apiBase}/api/sil_status`);
      if (!resp.ok) return { available: false };
      return await resp.json();
    } catch {
      return { available: false };
    }
  }

  // --------------------------------------------------------------------------
  // Telemetry Snapshot & Rolling 300 s Ring Buffer
  // --------------------------------------------------------------------------
  _refreshSnapshotOnly() {
    this._snapshot = this._buildSnapshot();
  }

  _buildSnapshot() {
    const p = this._p;
    const env = this._env;
    const k = this._kepler || rvToKepler(this.r_eci, this.v_eci);
    const q_target = this._getTargetQuaternion();
    const w_norm_deg_s = Math.hypot(this.w_bi[0], this.w_bi[1], this.w_bi[2]) * RAD2DEG;
    const att_err_deg = quatAngleErrDeg(this.q_true, this.q_hat);
    const target_err_deg = quatAngleErrDeg(this.q_true, q_target);
    const A_true = quatToDcm(this.q_true);

    const isElec = this.propControls.engineType === 'electric';
    const Isp = isElec ? p.elec_isp_s : p.chem_isp_s;
    const m_prop = Math.max(0.0, this.m_prop_kg);
    const m_kg = p.m_dry_kg + m_prop;
    const fuel_pct = p.m_prop0_kg > 1.0e-9 ? clamp((m_prop / p.m_prop0_kg) * 100.0, 0.0, 100.0) : 0.0;
    const dv_rem_m_s = m_prop > 1.0e-9 ? Isp * G0 * Math.log(m_kg / p.m_dry_kg) : 0.0;

    return {
      t: this.t,
      orbit_t: env.tOrb,
      gmst_rad: env.gmst_rad,
      r_eci_km: [...env.r_eci_km],
      v_eci_km_s: [this.v_eci[0] * 1.0e-3, this.v_eci[1] * 1.0e-3, this.v_eci[2] * 1.0e-3],
      o_x: [...env.o_x],
      o_y: [...env.o_y],
      o_z: [...env.o_z],
      lat_deg: env.lat_deg,
      lon_deg: env.lon_deg,
      in_eclipse: env.in_eclipse,
      B_orb_unit: [...env.B_orb_unit],
      B_mag_uT: env.B_mag_uT,
      sun_orb: [...env.sun_orb],
      q_true: [...this.q_true],
      q_hat: [...this.q_hat],
      q_target: [...q_target],
      euler_deg: dcmToEulerZyxDeg(A_true),
      w_bi_rad_s: [...this.w_bi],
      w_norm_deg_s,
      att_err_deg,
      target_err_deg,
      att_err_cov_deg: this.att_err_cov_deg,
      bm_hat_uT: [...this.bm_hat],
      bm_true_uT: [...this.bm_true],
      bg_hat_deg_s: [
        this.bg_hat[0] * RAD2DEG,
        this.bg_hat[1] * RAD2DEG,
        this.bg_hat[2] * RAD2DEG,
      ],
      m_mtq_Am2: [...this.m_mtq_cmd],
      T_rw_mNm: [
        this.T_rw_cmd[0] * 1.0e3,
        this.T_rw_cmd[1] * 1.0e3,
        this.T_rw_cmd[2] * 1.0e3,
      ],
      h_rw_mNms: [
        this.h_rw[0] * 1.0e3,
        this.h_rw[1] * 1.0e3,
        this.h_rw[2] * 1.0e3,
      ],
      nis_mag: this.nis_mag,
      fault_flags: [...this.fault_flags],
      st_valid: this.st_valid,
      st_blind_reason: this.st_blind_reason,
      fsw_backend: this.fsw_backend,
      c99_us: this.c99_us,
      sil_diff_max: this.sil_diff_max,
      active_mode: this.controls.adcsMode,
      // Dynamic scenario & live 6-DoF orbital metadata
      spacecraft_class: p.spacecraft_class,
      alt_km: k.alt_km,
      inc_deg: k.inc_deg,
      raan_deg: k.raan_deg,
      scenario_id: this.scenario.id,
      scenario_name: this.scenario.name,
      rho_atm: env.rho_atm,
      w0: env.w_orb,
      rw_T_max_mNm: p.rw_T_max * 1.0e3,
      rw_h_max_mNms: p.rw_h_max * 1.0e3,
      mtq_m_max_Am2: p.mtq_m_max,
      earth_half_cone_deg: env.earth_half_cone_deg,
      st_earth_excl_deg: env.st_earth_excl_deg,
      // Phase 7 6-DoF Osculating Elements, Propulsion & Autonomous GNC Telemetry
      apogee_km: k.apogee_km,
      perigee_km: k.perigee_km,
      sma_km: k.sma_km,
      ecc: k.ecc,
      argp_deg: k.argp_deg,
      nu_deg: k.nu_deg,
      T_orb_s: k.T_orb_s,
      m_kg,
      m_prop_kg: m_prop,
      m_prop_max_kg: p.m_prop0_kg,
      fuel_pct,
      dv_used_m_s: this.dv_used_m_s,
      dv_rem_m_s,
      thrust_N: this.thrust_N,
      throttle: this.throttle,
      propulsion_type: this.propControls.engineType,
      gnc_state: this.gnc_state,
      maneuver_mode: this.propControls.maneuver,
      burn_align_err_deg: this.burn_align_err_deg,
      burn_align_tol_deg: p.burn_align_tol_deg,
      target_alt_km: this._targetAltKm,
      reentry_active: this.reentry_active,
      j2_j3_j4_enabled: this.propControls.j2Enabled,
    };
  }

  _recordHistorySample() {
    const s = this._snapshot;
    const hNorm = Math.hypot(s.h_rw_mNms[0], s.h_rw_mNms[1], s.h_rw_mNms[2]);
    this._history.push({
      t: s.t,
      att_err_deg: s.att_err_deg,
      target_err_deg: s.target_err_deg,
      w_norm_deg_s: s.w_norm_deg_s,
      bm_hat: [s.bm_hat_uT[0], s.bm_hat_uT[1], s.bm_hat_uT[2]],
      h_rw_norm: hNorm,
      nis_mag: s.nis_mag,
      in_eclipse: s.in_eclipse,
      st_valid: s.st_valid,
      any_fault: s.fault_flags[0] > 0 || s.fault_flags[1] > 0 || s.fault_flags[2] > 0,
      alt_km: s.alt_km,
      apogee_km: s.apogee_km,
      perigee_km: s.perigee_km,
      dv_used_m_s: s.dv_used_m_s,
      throttle: s.throttle,
    });

    // Enforce rolling 300 s window (max 601 points)
    const minT = s.t - HISTORY_WINDOW_S;
    while (
      this._history.length > HISTORY_MAX_LEN ||
      (this._history.length > 1 && this._history[0].t < minT - 1.0e-6)
    ) {
      this._history.shift();
    }
  }

  getSnapshot() {
    return this._snapshot;
  }

  getHistory() {
    return this._history;
  }
}
